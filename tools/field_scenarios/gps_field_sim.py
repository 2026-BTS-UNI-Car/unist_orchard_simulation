#!/usr/bin/env python3
"""Virtual GNSS on the field scenarios (gps_sim_1201): the fast SIM (T1 rig) of tools/field_scenarios/field_sim.py on
the 2026-11-20 orchard rows, with the virtual receiver of sim/ubts/steering/gnss_sim.py fed into the rig and the
executor's GNSS layer in mode 'weak_constraint' (geofence + bounded RTK lateral correction, gnss_rtk.py).

자리값 기반 SIM 결과 (placeholder-based SIM results), never field performance.

Use the same restored scenario inputs as field_sim.py.

GNSS reference frame: the SIM world (raster x, y) rotated by FRAME_ROT_DEG plus a made-up offset FRAME_OFFSET_M. No
real-world location or receiver recording.

Conditions (GPS):
  G0   no GNSS packets, executor gnss_mode off (the field_sim run itself)
  G1   single-point receiver only (2 Hz, reported accuracy about 6 m, bias / walk / white noise of the general model),
       gnss_mode weak_constraint: the RTK gate rejects every fix (fix type), only the general layer and its fence act
  G2   RTK FIXED all the way (5 Hz, 0.1 s latency, gnss_sim FIXED model: cm-level), weak_constraint
  G3   G2 + canopy blockage along the row: FIXED -> FLOAT -> (none) -> (single) -> FIXED episodes and short silent
       dropouts at positions drawn per (world, seed) (canopy_schedule), weak_constraint
  G2J  G2 + one wrong FIXED solution: the fixes are moved 0.18 m sideways (left of the row, below the RTK jump gate
       0.25 m) for 4 m of path (apple s 20-24 m, pear s 18-22 m), where the correction is normally active
Blockage windows and the step are positions along the row (world s), not times: the same trees block the same place
for every start and controller of a (world, seed).
"""
import copy
import argparse
import hashlib
import json
import math
import os
import sys
import time
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(tempfile.gettempdir(), 'ubts-gps-sim')
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import field_sim as F  # noqa: E402
import field_data as FD  # noqa: E402
import numpy as np  # noqa: E402


RESULT_KIND = '자리값 기반 SIM 결과'
SCHEMA = 'gps_sim_1201.run.v1'
FRAME_ROT_DEG = 57.                    # made-up rotation of the synthetic GNSS frame against the SIM world
FRAME_OFFSET_M = [812., -455.]         # made-up offset (local metres; not a real coordinate)
SLIP_PF = .032                         # Pf lateral slip sd [m/s] (data/steer_models.json); x2 = profile range top
PEAR_GAP_S = (32.3, 36.3)              # left-row gap of pear row 1 (README_KO 1, world s)
GPS_NAMES = ('G0', 'G1', 'G2', 'G3', 'G2J')
WORLD_NUM = {'apple': 1, 'pear': 2}
CANOPY = dict(first_fixed_m=(0., 8.), float_m=(1.5, 4.), none_p=.5, none_m=(.5, 1.5), single_p=.4,
              single_m=(1., 3.), fixed_mean_m=10., fixed_min_m=3., dropout_spacing_m=15., dropout_m=(.2, .6))
JUMP = dict(lat_m=.18, s0={'apple': 20., 'pear': 18.}, length_m=4.)
RTK_RX = dict(rate_hz=5., phase_ms=30, latency_s=.1)
SINGLE_RX = dict(rate_hz=2., phase_ms=230, latency_s=.3, hacc_m=6.)
EXEC_GNSS = dict(gnss_mode='weak_constraint')               # every other gnss_* / gnss_rtk_* key at its default


# --- receiver schedules ------------------------------------------------------------------------------------------------
def canopy_schedule(world, seed, s_from=-3., s_to=None):
    """Canopy blockage along the row (placeholder model, world s metres) for (world, seed): RTK windows
    [[s0, s1, type]] and silent dropouts [[s0, s1]]. Outside the windows the solution is FIXED."""
    s_to = (46. if world == 'apple' else 42.) if s_to is None else s_to
    c = CANOPY
    rng = np.random.default_rng([12011, WORLD_NUM[world], int(seed)])
    s = s_from + rng.uniform(*c['first_fixed_m'])
    win = []
    while s < s_to:
        f = rng.uniform(*c['float_m'])
        win.append([round(s, 3), round(s + f, 3), 'float'])
        s += f
        if rng.random() < c['none_p']:
            n = rng.uniform(*c['none_m'])
            win.append([round(s, 3), round(s + n, 3), 'none'])
            s += n
        if rng.random() < c['single_p']:
            g = rng.uniform(*c['single_m'])
            win.append([round(s, 3), round(s + g, 3), 'single'])
            s += g
        s += max(c['fixed_min_m'], rng.exponential(c['fixed_mean_m']))
    drops = []
    s = s_from + rng.exponential(c['dropout_spacing_m'])
    while s < s_to:
        L = rng.uniform(*c['dropout_m'])
        drops.append([round(s, 3), round(s + L, 3)])
        s += L + rng.exponential(c['dropout_spacing_m'])
    return win, drops


def gps_setup(name, world, seed):
    """(rig gnss spec or None, executor overrides, position schedule or None) of a GPS condition."""
    frame = dict(frame_rotation_deg=FRAME_ROT_DEG, frame_offset_m=list(FRAME_OFFSET_M))
    if name == 'G0':
        return dict(name=name, rig=None, executor={}, schedule=None)
    if name == 'G1':
        rig = dict(SINGLE_RX, rtk=dict(default_type='single'), **frame)
        return dict(name=name, rig=rig, executor=dict(EXEC_GNSS), schedule=None)
    rig = dict(RTK_RX, hacc_m=SINGLE_RX['hacc_m'], rtk=dict(default_type='fixed'), **frame)
    if name == 'G2':
        return dict(name=name, rig=rig, executor=dict(EXEC_GNSS), schedule=None)
    if name == 'G2J':
        s0 = JUMP['s0'][world]
        sched = dict(rtk_s=[], dropouts_s=[], jumps_s=[dict(s0=s0, s1=s0 + JUMP['length_m'], lat_m=JUMP['lat_m'])])
        return dict(name=name, rig=rig, executor=dict(EXEC_GNSS), schedule=sched)
    if name != 'G3':
        raise ValueError('GPS condition: %s' % ', '.join(GPS_NAMES))
    win, drops = canopy_schedule(world, seed)
    sched = dict(rtk_s=win, dropouts_s=drops, jumps_s=[])
    return dict(name=name, rig=rig, executor=dict(EXEC_GNSS), schedule=sched)


def pos_gnss_class():
    """GnssEmulator whose RTK windows, dropouts and jumps are positions along the row (world s of the TRUE base pose),
    not SIM times. The noise streams and every other rule are the emulator's own."""
    if 'pos' in _C:
        return _C['pos']
    from steering import gnss_sim as GS

    class PosGnss(GS.GnssEmulator):
        def __init__(self, spec, seed, antenna, world, schedule):
            super().__init__(spec, seed, antenna)
            self.world = world
            self._s = None
            self.schedule = schedule
            self._rtk_win = None
            if self.rtk is not None:
                self.rtk['windows'] = [list(w) for w in schedule.get('rtk_s') or []]
                self._rtk_win = self.rtk['windows']
            self.v['dropouts'] = [list(w) for w in schedule.get('dropouts_s') or []]
            self._drop_win = self.v['dropouts']
            self.jumps_s = list(schedule.get('jumps_s') or [])
            # row normal (left) of the straight row line in the SIM world, mapped into the receiver frame: a step of
            # lat_m metres moves the fix sideways across the row
            poly = world.config.polyline
            phi = math.atan2(poly[-1][1] - poly[0][1], poly[-1][0] - poly[0][0])
            nx, ny = -math.sin(phi), math.cos(phi)
            c, s = self.rot
            self.normal = (c * nx - s * ny, s * nx + c * ny)

        def _window(self, items, t):
            if items is self._rtk_win or items is self._drop_win:
                return super()._window(items, -1e9 if self._s is None else self._s)
            return super()._window(items, t)

        def sample(self, t_s, base_x, base_y, base_yaw):
            t_ms = int(round(t_s * 1000.))
            if t_ms % self.period_ms != self.phase_ms:
                return None
            self._s = float(self.world.to_field(float(base_x), float(base_y), float(base_yaw))[0])
            fix = super().sample(t_s, base_x, base_y, base_yaw)
            if fix is not None and fix.get('fix_ok'):
                for j in self.jumps_s:
                    if float(j['s0']) <= self._s < float(j['s1']):
                        fix['east_m'] = round(fix['east_m'] + float(j['lat_m']) * self.normal[0], 4)
                        fix['north_m'] = round(fix['north_m'] + float(j['lat_m']) * self.normal[1], 4)
                        self.counts['jumped'] += 1
                        self.jump_stamps.append(round(t_s, 3))
                        break
            return fix

    _C['pos'] = PosGnss
    return PosGnss


_C = {}


# --- conditions ----------------------------------------------------------------------------------------------------------
def make_cond(item):
    st = item['start']
    if st['kind'] == 'field':
        return F.orchard_field_cond(st['go'], row_len_m=item.get('row_len'))
    return F.orchard_cond(item['world'], st['h0'], st['lat0'], row_len_m=item.get('row_len'))


def build(cond, model, controller, speed, seed, tuning_dir, extra_perturb=None, foliage_as='branch', gps=None):
    """field_sim.build with the virtual GNSS: rig GNSS spec, position schedule, executor GNSS keys. With gps None or
    G0 nothing differs from field_sim.build (checked bit for bit: check/)."""
    from steering import t1_rig as TR
    from steering.scene_spec import WorldSpec
    from row_executor import sim_in_loop_steer as S
    kind = cond['world']
    model = model or F.default_model(kind)
    profile, prof_ov = F.make_profile(model, kind, extra_perturb)
    _, _, _, _, factor = F.model_parts(model, kind)
    dt = F.scenarios()['orchard_1120']['drive_table']
    drive = dict(points=dt['points'], factor=factor, source=dt['source'])
    s, d, yaw = cond['start_pose']
    rc = dict(seed=int(seed), stream_key='%s_%s' % (cond['family'], cond['key']),
              world=WorldSpec.from_dict(F.world_spec(kind, cond['direction'])),
              start_pose=(s, d, math.radians(yaw)), start_steer_rad=math.radians(cond['start_steer_deg']),
              profile=profile, drive_table=dict(points=drive['points'], factor=drive.get('factor', 1.),
                                                source=str(drive.get('source', ''))[:200]))
    if gps is not None and gps.get('rig') is not None:
        rc['gnss'] = gps['rig']
    rig_cfg = TR.RigConfig(**rc)
    rig_cls = F.rig_class()
    rig = rig_cls.__new__(rig_cls)
    rig.foliage_as = foliage_as
    rig.__init__(rig_cfg)
    try:
        if gps is not None and gps.get('schedule') is not None:
            antenna = profile.value('gnss_antenna_pose_in_base')
            rig.gnss_sim = pos_gnss_class()(rig_cfg.gnss, TR.stream_seed(rig.seed, rig.stream_key, TR.PURPOSES['gnss']),
                                            (float(antenna['x']), float(antenna['y'])), rig.world, gps['schedule'])
        ex = dict(cond['executor'])
        if gps is not None:
            ex.update(gps.get('executor') or {})
        tuning = dict(cond['tuning'], **F.speed_tuning(speed, kind))
        ex['tuning_file'] = F.tuning_file(tuning, ex, tuning_dir or os.path.join(F._tmp_root(), 'tuning'))
        if isinstance(ex.get('prior_speed_table'), list):
            ex['prior_speed_table'] = tuple(tuple(p) for p in ex['prior_speed_table'])
        cfg = S.steer_executor_config(rig, ex)
        ctrl = dict(kind='row_follow', wheelbase_m=F.WHEELBASE_M)
        ctrl.update(F.controller_overrides(controller, kind))
        facade = F.facade_class()(rig, cfg, ctrl, (), False, 0, operator=True)
        facade.row_len_m = cond.get('row_len_m')
    except BaseException:
        rig.close()
        raise
    info = dict(world=kind, key=cond['key'], model=model, controller=controller, controller_values=ctrl, speed=speed,
                seed=int(seed), start=cond['start'], start_pose=cond['start_pose'],
                start_steer_deg=cond['start_steer_deg'], row_len_m=cond.get('row_len_m'), profile_id=F.PROFILE_ID,
                profile_overrides=prof_ov, foliage_as=foliage_as)
    return info, rig, facade


# --- metrics -------------------------------------------------------------------------------------------------------------
def _trapz(y, x):
    if len(x) < 2:
        return 0.
    return float(np.sum(.5 * (y[1:] + y[:-1]) * np.diff(x)))


def drive_window(tk, tr):
    T = np.nan_to_num(tk['T'])
    drive = (tk['active'] > 0) & (T > 0)
    if not drive.any():
        return None
    t0, t1 = tk['t'][drive][0], tk['t'][drive][-1]
    m = (tr['t'] >= t0) & (tr['t'] <= t1) & np.isfinite(tr['s'])
    if m.sum() < 5:
        return None
    ss, d = tr['s'][m], tr['d'][m]
    sp = np.concatenate(([0.], np.cumsum(np.hypot(np.diff(ss), np.diff(d)))))
    return dict(t0=float(t0), t1=float(t1), m=m, t=tr['t'][m], s_world=ss, d=d, s_path=sp)


def gnss_rows(ticks):
    return [(float(r['t']), r['gnss']) for r in ticks if isinstance(r.get('gnss'), dict)]


def extra_metrics(tk, tr, ticks, world):
    """Truth metrics beyond field_sim.evaluate, the RTK correction statistics and the estimator bias (SIM truth is
    evaluation only)."""
    out = {}
    w = drive_window(tk, tr)
    if w is None:
        return out
    sp, d, sw, t = w['s_path'], w['d'], w['s_world'], w['t']
    ad = np.abs(d)
    end = sp[-1]
    sel = (sp >= 6.) & (sp <= end - 1.)
    if sel.sum() > 20:
        x, y = sp[sel], ad[sel]
        out.update(lat_max_after6m_m=float(y.max()), frac10_after6m=float(np.mean(y < .10)),
                   E_after6m_m=_trapz(y, x) / max(x[-1] - x[0], 1e-9), lat_mean_after6m_m=float(np.mean(d[sel])),
                   lat_rms_after6m_m=float(np.sqrt(np.mean(d[sel] ** 2))))
    out['E_all_m'] = _trapz(ad, sp) / max(end, 1e-9)
    out['s_world_first'] = float(sw[0])
    out['s_world_last'] = float(sw[-1])
    # segment of the pear gap (world s)
    if world == 'pear':
        g = (sw >= PEAR_GAP_S[0]) & (sw <= PEAR_GAP_S[1])
        if g.sum() > 5:
            out.update(gap_mean_abs_m=float(np.mean(ad[g])), gap_max_abs_m=float(np.max(ad[g])),
                       gap_mean_m=float(np.mean(d[g])), gap_samples=int(g.sum()))
    # estimator lateral vs truth at the ticks of the drive window (executor sign vs field d)
    tt = tk['t']
    dm = (tt >= w['t0']) & (tt <= w['t1']) & np.isfinite(tk['lat'])
    if dm.sum() > 20:
        dtrue = np.interp(tt[dm], t, d)
        strue = np.interp(tt[dm], t, sw)
        est = tk['lat'][dm]
        out['est_lat_corr'] = float(np.corrcoef(est, dtrue)[0, 1]) if np.std(est) > 0 and np.std(dtrue) > 0 else None
        out['est_minus_true_mean_m'] = float(np.mean(est - dtrue))
        out['est_minus_true_rms_m'] = float(np.sqrt(np.mean((est - dtrue) ** 2)))
        if world == 'pear':
            g = (strue >= PEAR_GAP_S[0]) & (strue <= PEAR_GAP_S[1])
            if g.sum() > 3:
                out['gap_est_minus_true_mean_m'] = float(np.mean(est[g] - dtrue[g]))
    # RTK block
    rows = gnss_rows(ticks)
    if rows:
        rt = [(tq, g.get('rtk')) for tq, g in rows if isinstance(g.get('rtk'), dict)]
        inside = [(tq, b) for tq, b in rt if w['t0'] <= tq <= w['t1']]
        if inside:
            u = np.array([float(b.get('correction_m') or 0.) for _, b in inside])
            tq = np.array([tq for tq, _ in inside])
            sq = np.interp(tq, t, sp)
            swq = np.interp(tq, t, sw)
            states = {}
            for _, b in inside:
                states[b.get('state')] = states.get(b.get('state'), 0) + 1
            act = np.flatnonzero(np.abs(u) >= .005)
            last = rt[-1][1]
            steps = np.abs(np.diff(u))
            dts = np.diff(tq)
            out['rtk'] = dict(ticks=int(len(u)), mean_abs_u_m=float(np.mean(np.abs(u))), max_abs_u_m=float(np.max(np.abs(u))),
                              frac_u_ge_5mm=float(np.mean(np.abs(u) >= .005)), frac_u_ge_2cm=float(np.mean(np.abs(u) >= .02)),
                              first_u_path_m=None if not len(act) else float(sq[act[0]]),
                              max_step_over_rate_m=float(np.max(steps - .05 * dts)) if len(steps) else 0.,
                              state_ticks=states, frame=last.get('frame'), counts=last.get('counts'),
                              line=last.get('line'), max_abs_correction_m=last.get('max_abs_correction_m'))
            if world == 'pear':
                g = (swq >= PEAR_GAP_S[0]) & (swq <= PEAR_GAP_S[1])
                if g.sum():
                    out['rtk'].update(gap_mean_u_m=float(np.mean(u[g])), gap_mean_abs_u_m=float(np.mean(np.abs(u[g]))))
        last = rows[-1][1]
        out['gnss_layer'] = dict(mode=last.get('mode'), counts=last.get('counts'), flags=last.get('flags'),
                                 fence_tripped=last.get('fence_tripped'), aligned=last.get('aligned'),
                                 max_disagreement_m=max((g.get('disagreement_m') or 0. for _, g in rows), default=None))
    return out


def commands_digest(ticks, until_t=None):
    cmd = [(r['t'], r.get('T'), r.get('S'), r.get('L'), r.get('R'))
           for r in ticks if until_t is None or r['t'] < until_t]
    return hashlib.sha256(json.dumps(cmd, separators=(',', ':'), default=str).encode('utf-8')).hexdigest()


def compact_trace(tk, tr, ticks):
    """Small per-run trace for figures: truth at 10 Hz (t, s_world, d), ticks at 20 Hz (t, executor lat, u)."""
    k = np.arange(0, len(tr['t']), 5)
    rows = {float(r['t']): float(((r.get('gnss') or {}).get('rtk') or {}).get('correction_m') or 0.) for r in ticks}
    u = np.array([rows.get(float(t), 0.) for t in tk['t']])
    return dict(tr_t=tr['t'][k].astype(np.float32), tr_s=tr['s'][k].astype(np.float32),
                tr_d=tr['d'][k].astype(np.float32), tk_t=tk['t'].astype(np.float32),
                tk_lat=tk['lat'].astype(np.float32), tk_T=tk['T'].astype(np.float32), tk_u=u.astype(np.float32),
                tk_active=tk['active'].astype(np.int8))


# --- one run -------------------------------------------------------------------------------------------------------------
def item_id(item):
    keep = {k: item[k] for k in ('world', 'start', 'row_len', 'controller', 'seed', 'model', 'slip', 'gps')}
    return hashlib.sha256(json.dumps(keep, sort_keys=True).encode('utf-8')).hexdigest()[:16]


def run_item(item, trace_dir=None, tuning_dir=None, keep_arrays=False):
    """One run of the matrix (item: world, start, row_len, controller, seed, model, slip, gps, group)."""
    started = time.perf_counter()
    cond = make_cond(item)
    gps = gps_setup(item['gps'], item['world'], item['seed'])
    slip = float(item.get('slip', 1))
    extra = None if slip == 1. else dict(lateral_slip_sd=SLIP_PF * slip)
    info, rig, facade = build(cond, item.get('model', 'Pf'), item['controller'], 'field', item['seed'],
                              tuning_dir or os.path.join(ROOT, 'matrix', 'tuning'), extra, gps=gps)
    try:
        dur = float(cond.get('duration_s') or 300.)
        stop_note = F._run_facade(facade, dur)
        summary = facade.summary()
        arrays = facade.trace_arrays()
        tk = F.tick_arrays(facade.log.records)
        tr = F.truth_arrays(rig, arrays)
        ticks = [r for r in facade.log.records if r.get('k') == 'tick']
        receiver = rig.gnss_report()
    finally:
        rig.close()
    metrics = F.evaluate(tk, tr, summary, cond.get('row_len_m'))
    metrics.update(extra_metrics(tk, tr, ticks, item['world']))
    first_u_t = None
    for r in ticks:
        if abs(float((((r.get('gnss') or {}).get('rtk') or {}).get('correction_m')) or 0.)) > 0.:
            first_u_t = float(r['t'])
            break
    end = dict(end_reason=summary.get('end_reason'), end_note=summary.get('end_note'),
               ended_at_s=summary.get('ended_at_s'), runner_state=summary.get('runner_state'),
               runner_reason=summary.get('runner_reason'), host_latches=summary.get('host_latches'),
               stop_note=stop_note, sim_s=round(float(tr['t'][-1]), 2) if len(tr['t']) else None)
    res = dict(schema=SCHEMA, result_kind=RESULT_KIND, id=item.get('id') or item_id(item), item=item,
               key=cond['key'], metrics=metrics, end=end,
               receiver=None if receiver is None else dict(counts=receiver['counts'],
                                                           jump_stamps=receiver['jump_stamps'][:20]),
               schedule=gps.get('schedule'),
               commands_sha256=commands_digest(ticks), first_u_t=first_u_t,
               commands_sha256_before_u=commands_digest(ticks, first_u_t) if first_u_t is not None else None,
               wall_s=round(time.perf_counter() - started, 1))
    if trace_dir:
        os.makedirs(trace_dir, exist_ok=True)
        np.savez_compressed(os.path.join(trace_dir, '%s.npz' % res['id']), **compact_trace(tk, tr, ticks))
    if keep_arrays:
        res['_tk'], res['_tr'], res['_ticks'] = tk, tr, ticks
    return res


def plain(v):
    if isinstance(v, np.floating):
        return float(v)
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.ndarray):
        return v.tolist()
    return str(v)


def dumps(obj, indent=None):
    return json.dumps(obj, ensure_ascii=False, default=plain, indent=indent)


def write_bytes(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'wb') as fh:
        fh.write(text.encode('utf-8'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', required=True, choices=('apple', 'pear'))
    parser.add_argument('--gps', required=True, choices=GPS_NAMES)
    parser.add_argument('--controller', default='base', choices=('base', 'final'))
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--heading', type=float, default=0.0)
    parser.add_argument('--lateral', type=float, default=0.0)
    parser.add_argument('--trace-dir')
    args = parser.parse_args()
    item = dict(world=args.world, gps=args.gps, controller=args.controller, seed=args.seed,
                start=dict(kind='turned', h0=args.heading, lat0=args.lateral),
                row_len=44.0 if args.world == 'apple' else 40.0, model='Pf', slip=1)
    with tempfile.TemporaryDirectory(prefix='ubts-gnss-tuning-') as temporary:
        print(dumps(run_item(item, trace_dir=args.trace_dir, tuning_dir=temporary), indent=2))


if __name__ == '__main__':
    main()
