"""Rolling LiDAR submap and IMU heading anchor used in the field replay study."""

import math
import time

import numpy as np
from scipy.spatial import cKDTree

from imu import HEADING_LAG_S, LIDAR_X, LIDAR_YAW, gyro_vertical_cum, imu_heading


DEFAULT = dict(
    submap_m=10.0, voxel=0.05, rebuild_m=0.4, rebuild_s=2.0, max_scans=600,
    store_m=0.04, store_deg=0.3, store_s=1.0,   # a scan enters the submap store after this much motion or time
    rmin=0.3, rmax=20.0, cov='cell', knn=10, nb_r=0.35, min_nb=4, iso_sd=0.06, sig_r=0.03, info_scale=0.25,
    iters=12, cauchy=2.0, min_corr=60,
    imu='dash',               # 'dash' (IMU prior only) | 'bias' (+ IMU drift-rate state) | 'rva' (anchored) | 'none'
    rva_sigma_deg=0.05,       # 'rva': sigma of the absolute rotation-vector anchor per scan (11/21: IMU-scan disagreement 0.042 deg)
    guard_win_s=5.0, guard_abs_deg=0.5, guard_rel=0.05,   # 'rva': rotation vector vs gyro disturbance guard
    imu_sigma_scale=1.0,      # multiplies the dashboard sigma of the IMU turn
    q_bias=1.3e-10,           # rad^2/s^3: drift-rate random walk ((0.005 deg/s)^2 per 60 s)
    bias0_sd_dps=0.01,        # deg/s
    meas_floor_deg=0.02,      # floor of the per-scan heading measurement sigma
    sig_f=0.02,               # m per scan: forward constant-velocity prior
    sig_l=0.02,               # m per scan: sideways constant-velocity prior when nhc=0
    nhc=0, sig_nhc=0.005, nhc_turn=0.5,   # m, + m per rad of predicted turn
    alpha='auto',             # forward axis of the vehicle in the laser frame: 'auto', 'config' (-179.08) or degrees
    deskew=0,                 # 0 off, +1 or -1: sweep time direction against the beam index
    ang_fix=0,                # 1: beam angles with the true bin spacing 360/3240 deg instead of the published
                              #    (max-min)/(N-1) = 360/3239 deg (driver off-by-one: 3240 bins x increment = 360.11 deg)
)


def rot(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


class Submap:
    def __init__(self, P):
        self.P = P
        self.tree = None

    def build(self, pts):
        P = self.P
        v = P['voxel']
        k = np.floor(pts / v).astype(np.int64)
        key = (k[:, 0] + (1 << 30)) * (1 << 31) + (k[:, 1] + (1 << 30))
        _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
        m = np.column_stack((np.bincount(inv, pts[:, 0]), np.bincount(inv, pts[:, 1]))) / cnt[:, None]
        if P['cov'] == 'cell':
            return self._build_cell(m)
        tree = cKDTree(m)
        d, j = tree.query(m, k=P['knn'], distance_upper_bound=P['nb_r'], workers=1)
        valid = j < len(m)
        pad = np.vstack((m, [[np.nan, np.nan]]))
        nb = pad[j]
        n = valid.sum(1)
        mean = np.nansum(nb, axis=1) / np.maximum(n, 1)[:, None]
        dlt = np.where(valid[..., None], nb - mean[:, None, :], 0.)
        cov = np.einsum('nki,nkj->nij', dlt, dlt) / np.maximum(n, 1)[:, None, None]
        good = n >= P['min_nb']
        cov = cov[good] + np.eye(2) * P['sig_r'] ** 2
        det = cov[:, 0, 0] * cov[:, 1, 1] - cov[:, 0, 1] ** 2
        inv2 = np.empty_like(cov)
        inv2[:, 0, 0] = cov[:, 1, 1] / det
        inv2[:, 1, 1] = cov[:, 0, 0] / det
        inv2[:, 0, 1] = inv2[:, 1, 0] = -cov[:, 0, 1] / det
        self.pts = m[good]
        self.omega = inv2
        self.tree = cKDTree(self.pts)
        return len(self.pts)

    def _build_cell(self, m):
        """Covariance of the voxel points in two staggered grids of nb_r cells; each point takes the cell (of the
        two that contain it) with the more line-like spread. O(N), no neighbour search."""
        P = self.P
        c = P['nb_r']
        best_cov = None
        best_score = None
        for off in (0., 0.5):
            k = np.floor(m / c + off).astype(np.int64)
            key = (k[:, 0] + (1 << 30)) * (1 << 31) + (k[:, 1] + (1 << 30))
            _, inv, n = np.unique(key, return_inverse=True, return_counts=True)
            sx, sy = np.bincount(inv, m[:, 0]), np.bincount(inv, m[:, 1])
            sxx, syy, sxy = np.bincount(inv, m[:, 0] ** 2), np.bincount(inv, m[:, 1] ** 2), np.bincount(inv, m[:, 0] * m[:, 1])
            mx, my = sx / n, sy / n
            cxx, cyy, cxy = sxx / n - mx ** 2, syy / n - my ** 2, sxy / n - mx * my
            cov = np.stack((np.stack((cxx, cxy), -1), np.stack((cxy, cyy), -1)), -2)[inv]
            nn = n[inv]
            tr = cov[:, 0, 0] + cov[:, 1, 1]
            det = cov[:, 0, 0] * cov[:, 1, 1] - cov[:, 0, 1] ** 2
            lam_small = 0.5 * tr - np.sqrt(np.maximum(0.25 * tr ** 2 - det, 0.))
            score = np.where(nn >= P['min_nb'], lam_small, 1e6)
            cov = np.where((nn >= P['min_nb'])[:, None, None], cov, np.eye(2) * P['iso_sd'] ** 2)
            if best_cov is None:
                best_cov, best_score = cov, score
            else:
                better = score < best_score
                best_cov[better] = cov[better]
                best_score = np.where(better, score, best_score)
        good = np.isfinite(best_score)
        cov = best_cov[good] + np.eye(2) * P['sig_r'] ** 2
        det = cov[:, 0, 0] * cov[:, 1, 1] - cov[:, 0, 1] ** 2
        inv2 = np.empty_like(cov)
        inv2[:, 0, 0] = cov[:, 1, 1] / det
        inv2[:, 1, 1] = cov[:, 0, 0] / det
        inv2[:, 0, 1] = inv2[:, 1, 0] = -cov[:, 0, 1] / det
        self.pts = m[good]
        self.omega = inv2
        self.tree = cKDTree(self.pts)
        return len(self.pts)


def scan_points(beams, ang, P):
    b = beams
    ok = np.isfinite(b) & (b >= P['rmin']) & (b <= P['rmax'])
    idx = np.nonzero(ok)[0]
    return np.column_stack((b[ok] * np.cos(ang[ok]), b[ok] * np.sin(ang[ok]))), idx


class Localizer:
    def __init__(self, P, n_beams):
        self.P = P
        self.sub = Submap(P)
        self.n_beams = n_beams

    def run(self, scans, imu):
        P = self.P
        ang = scans['ang']
        if P['ang_fix']:
            ang = ang[0] + (ang - ang[0]) * (3239. / 3240.)
        stamp = scans['stamp']
        N = len(stamp)
        st, hd, ep = imu_heading(imu)
        period = float(np.median(np.diff(stamp)))
        tq = stamp + period * 0.5 + HEADING_LAG_S
        j = np.searchsorted(st, tq)
        have = (j > 0) & (j < len(st))
        jj = np.clip(j, 1, len(st) - 1)
        have &= (tq - st[jj - 1] <= 0.12) & (st[jj] - tq <= 0.12) & (ep[jj] == ep[jj - 1])
        head = np.interp(tq, st, hd)
        epoch = ep[jj]
        disturbed = np.zeros(N, bool)
        if P['imu'] == 'rva' and 'w' in imu:
            gst, gcum = gyro_vertical_cum(imu)
            W = P['guard_win_s']
            g1_, g0_ = np.interp(tq, gst, gcum), np.interp(tq - W, gst, gcum)
            h0_ = np.interp(tq - W, st, hd)
            j0 = np.clip(np.searchsorted(st, tq - W), 1, len(st) - 1)
            same = (ep[j0] == epoch) & (tq - W >= st[0])
            dg_ = g1_ - g0_
            disturbed = same & (np.abs((head - h0_) - dg_) > math.radians(P['guard_abs_deg']) + P['guard_rel'] * np.abs(dg_))
        sa2 = math.radians(P['rva_sigma_deg']) ** 2
        anchor = None
        Pth = 0.
        anchor_out = np.zeros(N, bool)
        pose = np.zeros((N, 3))
        ok = np.zeros(N, bool)
        cost = np.zeros(N)
        ncorr = np.zeros(N, int)
        rmse = np.full(N, np.nan)
        msig = np.full(N, np.nan)
        bias_out = np.zeros(N)
        kind = np.zeros(N, int)        # 0 matched, 1 predicted (match failed), 2 first, 3 no points
        alpha_out = np.full(N, np.nan)
        store_pts, store_s = [], []
        x = np.zeros(3)
        v_body = np.zeros(2)            # laser-frame velocity, m/s
        s_path = 0.
        last_build_s, last_build_t = -1e9, -1e9
        b = 0.
        Pk = np.diag([0., math.radians(P['bias0_sd_dps']) ** 2])
        c_base = rot(-LIDAR_YAW) @ np.array([-LIDAR_X, 0.])     # base point in the laser frame (11/20 geometry)
        alpha = None if P['alpha'] == 'auto' else -LIDAR_YAW if P['alpha'] == 'config' else math.radians(float(P['alpha']))
        last_store = (0., 0., -1e9)
        fails = 0
        crab = []
        prev_t = None
        prev_h = None
        frac = np.arange(self.n_beams) / self.n_beams - 0.5
        for k in range(N):
            tick = time.perf_counter()
            q, bidx = scan_points(scans['beams'][k], ang, P)
            if len(q) < 80:
                pose[k] = x
                kind[k] = 3
                cost[k] = (time.perf_counter() - tick) * 1000
                continue
            if prev_t is None:
                x = np.zeros(3)
                ok[k] = True
                kind[k] = 2
                pose[k] = x
                store_pts.append(q.copy())
                store_s.append(0.)
                prev_t = stamp[k]
                prev_h = (head[k], epoch[k]) if have[k] else None
                if have[k] and not disturbed[k]:
                    anchor = (-head[k], epoch[k])
                cost[k] = (time.perf_counter() - tick) * 1000
                continue
            dt = stamp[k] - prev_t
            # ---- heading prediction from the IMU orientation
            if have[k] and prev_h is not None and prev_h[1] == epoch[k] and 0 < dt <= 1.0:
                dh = head[k] - prev_h[0]
                sig_w = (math.radians(.005) + math.radians(.01) * dt + .02 * abs(dh))
                sig_w = min(sig_w, math.radians(.35 + .3 * min(dt, 10))) * P['imu_sigma_scale']
                imu_ok = True
            else:
                dh = 0.
                sig_w = math.radians(.35 + .3 * min(dt, 10)) * 5
                imu_ok = False
            if P['imu'] == 'none':
                sig_w = math.radians(2.)
            if P['imu'] == 'bias':
                F = np.array([[1., -dt], [0., 1.]])
                Pk = F @ Pk @ F.T + np.diag([sig_w ** 2, P['q_bias'] * dt])
                th_pred = x[2] + dh - b * dt
                sig_th = math.sqrt(Pk[0, 0])
            elif P['imu'] == 'rva':
                th_inc = x[2] + dh
                var_inc = Pth + sig_w ** 2
                use_anchor = False
                if disturbed[k]:
                    anchor = None
                elif have[k]:
                    if anchor is None or anchor[1] != epoch[k]:
                        anchor = (th_inc - head[k], epoch[k])        # (re)anchor with continuity
                    else:
                        use_anchor = True
                if use_anchor:
                    th_abs = head[k] + anchor[0]
                    ii, ia = 1. / var_inc, 1. / sa2
                    th_pred = (ii * th_inc + ia * th_abs) / (ii + ia)
                    var_pred = 1. / (ii + ia)
                else:
                    th_pred, var_pred = th_inc, var_inc
                sig_th = math.sqrt(var_pred)
                anchor_out[k] = use_anchor
            else:
                th_pred = x[2] + dh
                sig_th = sig_w
            mid_pred = x[2] + 0.5 * (th_pred - x[2])
            p_pred = x[:2] + rot(mid_pred) @ (v_body * dt)
            x0 = x.copy()
            # ---- deskew to the sweep middle with the predicted motion
            if P['deskew']:
                tau = P['deskew'] * frac[bidx] * period
                om = (th_pred - x[2]) / max(dt, 1e-3)
                ca, sa = np.cos(om * tau), np.sin(om * tau)
                q = np.column_stack((ca * q[:, 0] - sa * q[:, 1], sa * q[:, 0] + ca * q[:, 1])) + np.outer(tau, v_body)
            # ---- submap
            if self.sub.tree is None or s_path - last_build_s >= P['rebuild_m'] or stamp[k] - last_build_t >= P['rebuild_s']:
                lo = s_path - P['submap_m']
                sel = [i for i in range(max(0, len(store_s) - P['max_scans']), len(store_s)) if store_s[i] >= lo]
                self.sub.build(np.vstack([store_pts[i] for i in sel]))
                last_build_s, last_build_t = s_path, stamp[k]
            # ---- motion-prior geometry
            use_nhc = P['nhc'] and alpha is not None
            a_ref = alpha if alpha is not None else -LIDAR_YAW
            sig_nhc = P['sig_nhc'] + P['nhc_turn'] * abs(th_pred - x[2])
            prev_base = x[:2] + rot(x[2]) @ c_base
            vf_pred = float(np.dot(rot(a_ref) @ np.array([1., 0.]), v_body)) * dt
            vl_pred = float(np.dot(rot(a_ref) @ np.array([0., 1.]), v_body)) * dt
            sub = self.sub
            xs = np.array([p_pred[0], p_pred[1], th_pred])
            success = False
            for it in range(P['iters']):
                R = rot(xs[2])
                rq = q @ R.T
                moved = rq + xs[:2]
                corr = 0.6 if it < 4 else 0.4 if it < 8 else 0.25
                d, jn = sub.tree.query(moved, distance_upper_bound=corr, workers=1)
                val = jn < len(sub.pts)
                if val.sum() < P['min_corr']:
                    break
                e = moved[val] - sub.pts[jn[val]]
                Om = sub.omega[jn[val]]
                o00, o01, o11 = Om[:, 0, 0], Om[:, 0, 1], Om[:, 1, 1]
                e0, e1 = e[:, 0], e[:, 1]
                u0, u1 = o00 * e0 + o01 * e1, o01 * e0 + o11 * e1
                m2 = e0 * u0 + e1 * u1
                w = P['info_scale'] / (1. + m2 / P['cauchy'] ** 2)
                rx, ry = rq[val, 0], rq[val, 1]
                a00, a01, a11 = w * o00, w * o01, w * o11
                h02 = -a00 * ry + a01 * rx
                h12 = -a01 * ry + a11 * rx
                H = np.array([[a00.sum(), a01.sum(), h02.sum()],
                              [a01.sum(), a11.sum(), h12.sum()],
                              [h02.sum(), h12.sum(), (a00 * ry * ry - 2 * a01 * rx * ry + a11 * rx * rx).sum()]])
                g = np.array([(w * u0).sum(), (w * u1).sum(), (w * (-ry * u0 + rx * u1)).sum()])
                w = w / P['info_scale']
                Hs = H.copy()
                # motion priors (vehicle frame at the mid-step heading)
                th_m = 0.5 * (x0[2] + xs[2])
                uf = np.array([math.cos(th_m + a_ref), math.sin(th_m + a_ref)])
                ul = np.array([-uf[1], uf[0]])
                Rc = R @ c_base
                dP = xs[:2] + Rc - prev_base
                dRc = np.array([-Rc[1], Rc[0]])
                ef = float(uf @ dP) - vf_pred
                jf = np.array([uf[0], uf[1], 0.5 * float(ul @ dP) + float(uf @ dRc)])
                el = float(ul @ dP) - (0. if use_nhc else vl_pred)
                jl = np.array([ul[0], ul[1], -0.5 * float(uf @ dP) + float(ul @ dRc)])
                sl = sig_nhc if use_nhc else P['sig_l']
                for ee, jj_, ss in ((ef, jf, P['sig_f']), (el, jl, sl)):
                    H += np.outer(jj_, jj_) / ss ** 2
                    g += jj_ * ee / ss ** 2
                    Hs += np.outer(jj_, jj_) / ss ** 2
                H[2, 2] += 1. / sig_th ** 2
                g[2] += (xs[2] - th_pred) / sig_th ** 2
                try:
                    delta = -np.linalg.solve(H, g)
                except np.linalg.LinAlgError:
                    break
                xs = xs + delta
                if np.hypot(delta[0], delta[1]) < 1e-4 and abs(delta[2]) < 1e-5:
                    success = True
                    break
            else:
                success = True
            if success:
                n_ok = int(val.sum())
                dth = xs[2] - th_pred
                if n_ok < P['min_corr'] or np.hypot(*(xs[:2] - p_pred)) > 0.5 + 0.5 * dt or abs(dth) > max(math.radians(3), 6 * sig_th):
                    success = False
            if success:
                # heading information of the scan (+ motion terms), marginal over x, y
                Hxy = Hs[:2, :2]
                Jth = Hs[2, 2] - Hs[2, :2] @ np.linalg.solve(Hxy, Hs[:2, 2])
                Rm = max(1. / max(Jth, 1e-12), math.radians(P['meas_floor_deg']) ** 2)
                msig[k] = math.degrees(math.sqrt(Rm))
                if P['imu'] == 'bias':
                    # Kalman update with the scan heading measurement z (consistent with the joint solve)
                    z = xs[2] + (xs[2] - th_pred) * (1. / Pk[0, 0]) / (1. / Rm)
                    S = Pk[0, 0] + Rm
                    K = Pk[:, 0] / S
                    innov = z - th_pred
                    b = b + K[1] * innov
                    th_post = th_pred + K[0] * innov
                    Pk = Pk - np.outer(K, K) * S
                    xs[2] = th_post
                if P['imu'] == 'rva':
                    Pth = 1. / (1. / var_pred + 1. / Rm)
                x_new = xs
                ok[k] = True
                ncorr[k] = n_ok
                r = e[w > 0.5]
                rmse[k] = float(np.sqrt(np.mean(np.sum(r ** 2, 1)))) if len(r) else np.nan
            else:
                x_new = np.array([p_pred[0], p_pred[1], th_pred])
                kind[k] = 1
                if P['imu'] == 'rva':
                    Pth = var_pred
            # ---- velocity (laser frame), crab angle for the forward axis
            mid = 0.5 * (x[2] + x_new[2])
            step = rot(mid).T @ (x_new[:2] - x[:2])
            if 0 < dt < 0.5:
                v_new = step / dt
                v_body = 0.5 * v_body + 0.5 * v_new if np.linalg.norm(v_body) > 0 else v_new
                if ok[k] and np.linalg.norm(v_new) > 0.12 and abs(x_new[2] - x[2]) / dt < math.radians(3):
                    crab.append(math.atan2(v_new[1], v_new[0]))
                    if P['alpha'] == 'auto' and len(crab) >= 30:
                        cc = np.array(crab[-600:])
                        alpha = math.atan2(np.median(np.sin(cc)), np.median(np.cos(cc)))
            s_path += float(np.hypot(*(x_new[:2] - x[:2])))
            x = x_new
            pose[k] = x
            bias_out[k] = b
            alpha_out[k] = math.degrees(alpha) if alpha is not None else np.nan
            fails = 0 if ok[k] else fails + 1
            if (ok[k] or fails >= 10) and (s_path - last_store[0] >= P['store_m'] or abs(x[2] - last_store[1]) >= math.radians(P['store_deg'])
                          or stamp[k] - last_store[2] >= P['store_s']):
                store_pts.append(q @ rot(x[2]).T + x[:2])
                store_s.append(s_path)
                last_store = (s_path, x[2], stamp[k])
            prev_t = stamp[k]
            prev_h = (head[k], epoch[k]) if have[k] else None
            cost[k] = (time.perf_counter() - tick) * 1000
        return dict(pose=pose, ok=ok, cost_ms=cost, ncorr=ncorr, rmse=rmse, meas_sig_deg=msig, bias=bias_out, kind=kind,
                    alpha_deg=alpha_out, stamp=stamp, imu_have=have, anchor=anchor_out, disturbed=disturbed,
                    rv_head=head, imu_epoch=epoch)
