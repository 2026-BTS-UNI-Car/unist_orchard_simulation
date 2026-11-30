"""Orchard world spec -> 5 cm 2D raster at LiDAR height for closed_loop.raster_corridor (11/20 apple row 2, pear row 1).

자리값 기반 SIM 세계 (placeholder-based SIM world): the spec (data/<id>_spec.json) holds what was taped, what was derived
from the 11/20 field LiDAR accumulation and what is assumed; the raster drawn from it is not physical truth.
The published rasters are data/<id>_classes.pgm.gz (SHA-256 in data/<id>_meta.json); make_gz_worlds.py and field_sim.py
read them, and make_gz_worlds.py draws them again with draw() (layer labels per cell) and refuses a difference.

check (default): draw every world again from its spec with the meta seed and compare with the published classes raster
  (no file written). python -I -B tools/field_scenarios/rasterise.py check [apple] [pear]
write: draw and write the files below into --out (a folder outside the repository), e.g. with another --seed:
  python -I -B tools/field_scenarios/rasterise.py write --out <folder> [apple] [pear] [--seed N]
  <id>.pgm / <id>.yaml   map_server trinary map (negate 0): occupied 0 (every reflecting class), free 254, border
                         128 (Cartographer no-data = UNOBSERVED in raster_corridor). Viewable by any map tool.
  <id>_classes.pgm       the raster_corridor class index per cell (0 free, 2 unobserved, 3 occupied = hard,
                         5 added_branch = foliage: reflects rays, footprint contact counts as soft 'branch' contact)
  <id>_meta.json         RasterCorridorConfig fields (polyline, s_origin, end s, line ends, 1 m row d profile, units),
                         frame (s_min, d_min), drawing parameters, sha256 of every file, class counts.
Raster-local metres: x = s - s_min, y = d - d_min (row 0 = lowest y, as RasterMap expects). Travel = +x.
Apple near lines: every cell of the field reflectance layer is drawn occupied with probability min(1, gain p) from a
fixed seed (deterministic); cells within 0.05 m of the line axis are hard (the thin line), the others foliage. Neighbour
hedges reuse that pattern moved to their axis (assumed). Pear: trunks as hard discs / capsules.
"""
import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import field_data as FD  # noqa: E402

IDS = {'apple': 'apple_row2', 'pear': 'pear_row1'}
WORLD_KEYS = {'apple': ('261120', 'c92'), 'pear': ('261120', 'c81')}     # pseudo record / corridor ids (W2 syntax)
RES = .05
FREE, UNCERTAIN, UNOBSERVED, OCCUPIED, ADDED_HARD, ADDED_BRANCH, UNCERTAIN_OCC = range(7)
D_HALF = 12.5
SEED = 1120


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


class Canvas:
    def __init__(self, s_min, s_max, d_min, d_max, seed):
        self.s_min, self.d_min = s_min, d_min
        self.nx = int(round((s_max - s_min) / RES))
        self.ny = int(round((d_max - d_min) / RES))
        self.cls = np.full((self.ny, self.nx), FREE, dtype=np.uint8)
        self.seed = int(seed)
        self.rng = np.random.default_rng(seed)
        self.xc = s_min + (np.arange(self.nx) + .5) * RES          # cell centre s
        self.yc = d_min + (np.arange(self.ny) + .5) * RES          # cell centre d

    def stream(self, layer):
        """Independent random stream of one drawing layer (seed, layer id)."""
        self.rng = np.random.default_rng([self.seed, int(layer)])

    def _box(self, s0, s1, d0, d1):
        c0 = max(0, int(math.floor((min(s0, s1) - self.s_min) / RES)))
        c1 = min(self.nx, int(math.floor((max(s0, s1) - self.s_min) / RES)) + 1)
        r0 = max(0, int(math.floor((min(d0, d1) - self.d_min) / RES)))
        r1 = min(self.ny, int(math.floor((max(d0, d1) - self.d_min) / RES)) + 1)
        return r0, r1, c0, c1

    def put(self, mask_rows, mask_cols, value, fill):
        """Set cells (index arrays) to value with probability fill (never overwrite a hard cell with foliage)."""
        if not len(mask_rows):
            return 0
        keep = self.rng.random(len(mask_rows)) < fill if fill < 1. else np.ones(len(mask_rows), bool)
        r, c = mask_rows[keep], mask_cols[keep]
        if value == ADDED_BRANCH:
            ok = self.cls[r, c] != OCCUPIED
            r, c = r[ok], c[ok]
        self.cls[r, c] = value
        return int(len(r))

    def rect(self, s0, s1, d0, d1, value, fill):
        """Cells whose centre lies in [s0, s1) x [min(d), max(d)]."""
        r0, r1, c0, c1 = self._box(s0, s1, d0, d1)
        if r1 <= r0 or c1 <= c0:
            return 0
        rr, cc = np.mgrid[r0:r1, c0:c1]
        rr, cc = rr.ravel(), cc.ravel()
        s, d = self.xc[cc], self.yc[rr]
        lo, hi = min(d0, d1), max(d0, d1)
        m = (s >= s0) & (s < s1) & (d >= lo) & (d <= hi)
        return self.put(rr[m], cc[m], value, fill)

    def capsule(self, s0, d0, s1, d1, radius, value, fill=1.):
        """Cells whose centre lies within radius of the segment (s0, d0)-(s1, d1); a disc when the ends coincide.
        A disc smaller than a cell still marks the cell holding its centre."""
        pad = radius + RES
        r0, r1, c0, c1 = self._box(min(s0, s1) - pad, max(s0, s1) + pad, min(d0, d1) - pad, max(d0, d1) + pad)
        rr, cc = np.mgrid[r0:r1, c0:c1]
        rr, cc = rr.ravel(), cc.ravel()
        s, d = self.xc[cc], self.yc[rr]
        vs, vd = s1 - s0, d1 - d0
        L2 = vs * vs + vd * vd
        t = np.clip(((s - s0) * vs + (d - d0) * vd) / L2, 0., 1.) if L2 > 0 else np.zeros_like(s)
        dist = np.hypot(s - (s0 + t * vs), d - (d0 + t * vd))
        m = dist <= radius
        if not m.any():
            k = int(np.argmin(dist))
            m[k] = True
        return self.put(rr[m], cc[m], value, fill)

    def line_cells(self, s_pts, d_pts, value, fill):
        """One cell per 5 cm column along a polyline d(s) (a thin line)."""
        s = np.arange(min(s_pts), max(s_pts) + 1e-9, RES / 2)
        d = np.interp(s, s_pts, d_pts)
        c = np.floor((s - self.s_min) / RES).astype(int)
        r = np.floor((d - self.d_min) / RES).astype(int)
        ok = (c >= 0) & (c < self.nx) & (r >= 0) & (r < self.ny)
        cells = np.unique(np.column_stack((r[ok], c[ok])), axis=0)
        return self.put(cells[:, 0], cells[:, 1], value, fill)


def extent(spec):
    s_vals = []
    for L in spec['lines'].values():
        e = L['extent']
        s_vals += [e.get('s_first', e.get('s_first_observed')), e['s_last']]
        if 'assumed_continuation' in L:
            s_vals.append(L['assumed_continuation']['s_to'])
    for it in spec['structures']['rows']:
        if it.get('draw', True):
            s_vals += it['s_range_m']
    for n in spec['neighbour_lines']:
        s_vals += [n['s_first'], n['s_last']]
    return math.floor(min(s_vals) - 3.), math.ceil(max(s_vals) + 3.)


def axis_of(L):
    """(s array, d array) of the line axis."""
    a = L['axis']
    if 'd_profile_m' in a:
        p = np.array(a['d_profile_m'], dtype=float)
        return p[:, 0], p[:, 1]
    f = a['d_fit_m']
    s = np.array([-30., 130.])
    return s, f['d_at_s0'] + f['slope_per_10m'] * s / 10.


def read_layer(spec):
    """Foliage reflectance layer of the spec: p[s index, d index] and its frame."""
    lay = spec['foliage_reflectance_layer']
    raw = FD.read_bytes(lay['file'])
    if lay.get('sha256') and sha(raw) != lay['sha256']:
        raise ValueError('reflectance layer differs from the spec')
    pos, tokens = 0, []
    while len(tokens) < 4:                                    # P5, width, height, maxval (comments skipped)
        while raw[pos:pos + 1] in (b' ', b'\n', b'\r', b'\t'):
            pos += 1
        if raw[pos:pos + 1] == b'#':
            pos = raw.index(b'\n', pos) + 1
            continue
        end = pos
        while raw[end:end + 1] not in (b' ', b'\n', b'\r', b'\t'):
            end += 1
        tokens.append(raw[pos:end])
        pos = end
    w, h = int(tokens[1]), int(tokens[2])
    img = np.frombuffer(raw[pos + 1:pos + 1 + w * h], dtype=np.uint8).reshape(h, w)
    p = img[::-1].T.astype(np.float32) / 250.                 # [s, d]
    fr = lay['frame']
    return p, float(fr['s0']), float(fr['d0']), float(fr['cell_m'])


def draw_layer_band(cv, p, ls0, ld0, s_lo, s_hi, d_axis_fn, d_src_lo, d_src_hi, gain, fol_val, hard_within,
                    s_shift=0., d_move=0.):
    """Draw cells of the layer with |d| in [d_src_lo, d_src_hi] (signed range) and s in [s_lo, s_hi]: occupied with
    probability min(1, gain p); hard within hard_within of the source axis. s_shift / d_move: copy the pattern to
    another place (s_target = s_src + s_shift wrapped into the source range, d_target = d_src + d_move)."""
    ns, nd = p.shape
    d_c = ld0 + (np.arange(nd) + .5) * RES
    cols = np.flatnonzero((d_c >= min(d_src_lo, d_src_hi)) & (d_c <= max(d_src_lo, d_src_hi)))
    s_c = ls0 + (np.arange(ns) + .5) * RES
    rows = np.flatnonzero((s_c >= s_lo) & (s_c <= s_hi))
    if not len(rows) or not len(cols):
        return 0
    sub = p[np.ix_(rows, cols)]
    ii, jj = np.nonzero(sub > 0)
    prob = np.minimum(1., gain * sub[ii, jj])
    keep = cv.rng.random(len(ii)) < prob
    ii, jj = ii[keep], jj[keep]
    s_src, d_src = s_c[rows][ii], d_c[cols][jj]
    hard = np.abs(d_src - d_axis_fn(s_src)) <= hard_within
    if s_shift:
        span = s_hi - s_lo
        s_t = s_lo + np.mod(s_src - s_lo + s_shift, span)
    else:
        s_t = s_src
    d_t = d_src + d_move
    c = np.floor((s_t - cv.s_min) / RES + 1e-6).astype(int)
    r = np.floor((d_t - cv.d_min) / RES + 1e-6).astype(int)
    ok = (c >= 0) & (c < cv.nx) & (r >= 0) & (r < cv.ny)
    n = 0
    for mask, val in ((hard & ok, OCCUPIED), (~hard & ok, fol_val)):
        rr, cc = r[mask], c[mask]
        if val != OCCUPIED:
            free = cv.cls[rr, cc] != OCCUPIED
            rr, cc = rr[free], cc[free]
        cv.cls[rr, cc] = val
        n += len(rr)
    return n


def draw(spec, foliage_as='branch', seed=SEED, calib=None):
    cal = dict(spec['sensor_calibration'], **(calib or {}))
    fol_val = ADDED_BRANCH if foliage_as == 'branch' else OCCUPIED
    s_min, s_max = extent(spec)
    cv = Canvas(s_min, s_max, -D_HALF, D_HALF, seed)
    counts = {}
    kind = spec['kind']
    params = dict(foliage_as=foliage_as, seed=seed)
    # --- hard objects first (foliage never overwrites hard cells)
    for side, L in spec['lines'].items():
        if kind == 'apple':
            for s, d, r, _ in L['posts']['rows']:
                counts['posts_' + side] = counts.get('posts_' + side, 0) + cv.capsule(s, d, s, d, r, OCCUPIED)
        else:
            off = float(cal['trunk_face_offset_m'])
            scale = float(cal['trunk_radius_scale'])
            sign = 1. if side == 'left' else -1.
            n = 0
            for kind_, s0, s1, d, r, face, *_ in L['trunks']['rows']:
                r2_ = max(.03, r * scale)
                dc = sign * (face + off + r2_)
                # cell quantisation: cells whose centre is within the radius are drawn; their squares reach about
                # half a cell further, so the drawn radius is reduced by a quarter cell (min 0.02 m)
                n += cv.capsule(s0, dc, s1, dc, max(.02, r2_ - RES / 4), OCCUPIED)
            counts['trunks_' + side] = n
            ac = L['assumed_continuation']
            s_ax, d_ax = axis_of(L)
            n = 0
            for s in np.arange(ac['s_from'], ac['s_to'] - 1e-9, -ac['spacing_m']):
                dd = float(np.interp(s, s_ax, d_ax))
                n += cv.capsule(s, dd, s, dd, max(.02, ac['radius_m'] * scale - RES / 4), OCCUPIED)
            counts['assumed_continuation_' + side] = n
            params.update(trunk_face_offset_m=off, trunk_radius_scale=scale)
    for nb in spec['neighbour_lines']:
        if 'trunks' in nb:
            n = 0
            for kind_, s0, s1, d, r, *_ in nb['trunks']['rows']:
                n += cv.capsule(s0, d, s1, d, max(.02, r - RES / 4), OCCUPIED)
            counts['trunks_' + nb['role']] = n
    for k, it in enumerate(spec['structures']['rows']):
        if not it.get('draw', True):
            continue
        cv.stream(1000 + k)
        cells = np.array([[a, b, 1. if pp is None else pp] for a, b, pp in it['cells_sdp']], dtype=float)
        c = np.floor((cells[:, 0] - cv.s_min) / RES + 1e-6).astype(int)
        r = np.floor((cells[:, 1] - cv.d_min) / RES + 1e-6).astype(int)
        ok = (c >= 0) & (c < cv.nx) & (r >= 0) & (r < cv.ny)
        ok &= cv.rng.random(len(c)) < cells[:, 2]
        cv.cls[r[ok], c[ok]] = OCCUPIED
        counts['structure_%d' % k] = int(ok.sum())
    # --- apple: near lines from the field reflectance layer, neighbour hedges from the same pattern moved
    if kind == 'apple':
        gain = float(cal['foliage_reflectance_gain'])
        params.update(foliage_reflectance_gain=gain)
        p, ls0, ld0, _ = read_layer(spec)
        lay = spec['foliage_reflectance_layer']
        lo, hi = lay['drawn_band_abs_d_m']
        hw = float(lay['axis_line_hard_within_m'])
        axes = {}
        for side, L in spec['lines'].items():
            sign = 1. if side == 'left' else -1.
            s_ax, d_ax = axis_of(L)
            fn = (lambda s, s_ax=s_ax, d_ax=d_ax: np.interp(s, s_ax, d_ax))
            axes[side] = (fn, float(np.median(d_ax)), L['extent'])
            e = L['extent']
            cv.stream(1 if side == 'left' else 2)
            counts['near_' + side] = draw_layer_band(cv, p, ls0, ld0, e['s_first'] - .25, e['s_last'] + .25, fn,
                                                     sign * lo, sign * hi, gain, fol_val, hw)
        for nb in spec['neighbour_lines']:
            if 'visible_face' not in nb or nb.get('view_limit'):
                continue
            side = 'left' if nb['axis_d_m'] > 0 else 'right'
            fn, ax_med, e = axes[side]
            sign = 1. if side == 'left' else -1.
            move = nb['axis_d_m'] - ax_med
            # the pattern of the near line between its ends, wrapped 7.3 m along s, clipped to the neighbour extent
            cv.stream(10 + spec['neighbour_lines'].index(nb))
            n = draw_layer_band(cv, p, ls0, ld0, max(e['s_first'], nb['s_first']), min(e['s_last'], nb['s_last']),
                                fn, sign * lo, sign * hi, gain, fol_val, hw, s_shift=7.3, d_move=move)
            counts['neighbour_' + nb['role']] = n
        # outer faces (seen only near abeam): a thin porous face at the observed positions
        for nb in spec['neighbour_lines']:
            if 'visible_face' in nb and nb.get('view_limit'):
                n = 0
                cv.stream(20 + spec['neighbour_lines'].index(nb))
                for s0, d_face in nb['visible_face']['rows']:
                    sign = 1. if d_face > 0 else -1.
                    n += cv.rect(s0, s0 + .5, d_face, d_face + sign * .3, fol_val, .25)
                counts['outer_face_' + nb['role']] = n
    # border: unobserved ring (rays leaving the modelled box end without a return)
    cv.cls[[0, -1], :] = UNOBSERVED
    cv.cls[:, [0, -1]] = UNOBSERVED
    return cv, counts, params


def row_profiles(cv, spec):
    """1 m windows over the row: median d of the reflecting cells within 0.75 m of each line axis (the catalogue's
    'row centre d'), and support units = centroids of 8-connected components (after a 1-cell dilation) of the hard
    cells of each band."""
    from scipy import ndimage
    refl = np.isin(cv.cls, (OCCUPIED, ADDED_HARD, ADDED_BRANCH))
    ends = [spec['lines'][s]['extent'] for s in ('left', 'right')]
    s_first = max(e.get('s_first', e.get('s_first_observed')) for e in ends)
    s_first = max(s_first, -1.)
    s_last = max(e['s_last'] for e in ends)
    prof_s = np.arange(math.floor(s_first), math.ceil(s_last) + 1e-9, 1.)
    out = {}
    units = {}
    for side in ('left', 'right'):
        s_ax, d_ax = axis_of(spec['lines'][side])
        vals = []
        for s in prof_s:
            c0, c1 = int((s - .5 - cv.s_min) / RES), int((s + .5 - cv.s_min) / RES)
            axd = float(np.interp(s, s_ax, d_ax))
            r0, r1 = int((axd - .75 - cv.d_min) / RES), int((axd + .75 - cv.d_min) / RES) + 1
            rr, cc = np.nonzero(refl[r0:r1, max(c0, 0):c1])
            vals.append(float(np.median(cv.yc[rr + r0])) if len(rr) else axd)
        out[side] = vals
        # hard units in the band
        hard = cv.cls == OCCUPIED
        band = np.zeros_like(hard)
        for c in range(cv.nx):
            axd = float(np.interp(cv.xc[c], s_ax, d_ax))
            r0, r1 = int((axd - .75 - cv.d_min) / RES), int((axd + .75 - cv.d_min) / RES) + 1
            band[max(r0, 0):r1, c] = True
        m = hard & band
        lab, n = ndimage.label(ndimage.binary_dilation(m, structure=np.ones((3, 3), bool)),
                               structure=np.ones((3, 3), bool))
        lab = np.where(m, lab, 0)
        u = []
        for k, sl in enumerate(ndimage.find_objects(lab), start=1):
            if sl is None:
                continue
            rr, cc = np.nonzero(lab[sl] == k)
            if not len(rr):
                continue
            u.append((round(float(cv.xc[cc + sl[1].start].mean()), 2), round(float(cv.yc[rr + sl[0].start].mean()), 3)))
        units[side] = sorted(u)
    return prof_s, out, units


def pgm_bytes(pixels, comment):
    h, w = pixels.shape
    header = ('P5\n# %s\n%d %d\n255\n' % (comment, w, h)).encode('ascii')
    return header + pixels[::-1].astype(np.uint8).tobytes()        # PGM row 0 = top = highest y


def _write(out_dir, name, raw):
    with open(os.path.join(out_dir, name), 'wb') as fh:
        fh.write(raw)


def build(kind, out_dir=None, seed=SEED, calib=None, foliage_as='branch'):
    """Draw one world from data/<id>_spec.json. out_dir None: nothing is written (returns cv, spec, None); else the
    four files of the module docstring are written there (a folder outside the repository)."""
    spec_raw, spec = FD.orchard_spec_raw(kind)
    cv, counts, params = draw(spec, foliage_as=foliage_as, seed=seed, calib=calib)
    if out_dir is None:
        return cv, spec, None
    os.makedirs(out_dir, exist_ok=True)
    name = IDS[kind]
    trin = np.full(cv.cls.shape, 254, dtype=np.uint8)
    trin[np.isin(cv.cls, (OCCUPIED, ADDED_HARD, ADDED_BRANCH))] = 0
    trin[cv.cls == UNOBSERVED] = 128
    pgm_raw = pgm_bytes(trin, 'UBTS orchard world %s (SIM, not physical truth)' % name)
    cls_raw = pgm_bytes(cv.cls, 'raster_corridor class index per cell (0 free 2 unobserved 3 occupied 5 added_branch)')
    _write(out_dir, name + '.pgm', pgm_raw)
    _write(out_dir, name + '_classes.pgm', cls_raw)
    yaml_txt = ('image: %s.pgm\nresolution: %.2f\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n'
                'free_thresh: 0.196\nmode: trinary\n' % (name, RES))
    yaml_raw = yaml_txt.encode('ascii')
    _write(out_dir, name + '.yaml', yaml_raw)
    prof_s, prof, units = row_profiles(cv, spec)
    s0_poly = cv.s_min + 1.
    s1_poly = cv.s_min + cv.nx * RES - 1.
    xs = np.arange(s0_poly, s1_poly + 1e-9, .25) - cv.s_min
    y0 = -cv.d_min
    polyline = [[round(float(x), 3), round(float(y0), 3)] for x in xs]
    ends = spec['line_ends']
    width = float(np.median(np.array(prof['left']) - np.array(prof['right'])))
    record, corridor = WORLD_KEYS[kind]
    config = dict(record=record, corridor_id=corridor, direction='fwd', scenario='orchard_%s_fwd' % name,
                  polyline=polyline, s_origin_m=round(-s0_poly, 3),
                  end_s_m=round(max(ends['left_s_m'], ends['right_s_m']), 3),
                  line_end_s_m=[ends['left_s_m'], ends['right_s_m']], profile_s_m=[round(float(v), 2) for v in prof_s],
                  left_row_d_m=[round(v, 3) for v in prof['left']], right_row_d_m=[round(v, 3) for v in prof['right']],
                  left_units=units['left'], right_units=units['right'], row_width_m=round(width, 3), band_m=.75,
                  headland_depth_m=3., pgm_sha256=sha(cls_raw), yaml_sha256=sha(yaml_raw),
                  occupied_thresh=None, catalogue_sha256='orchard_spec:' + sha(spec_raw), modifiers=[], seed=0)
    counts_cls = {n: int((cv.cls == v).sum()) for n, v in (('free', FREE), ('unobserved', UNOBSERVED),
                                                             ('occupied', OCCUPIED), ('added_branch', ADDED_BRANCH))}
    meta = dict(schema='ubts.orchard_world_raster.v1', id=spec['id'], kind=kind, label=spec['label'],
                frame=dict(s_min=cv.s_min, d_min=cv.d_min, resolution_m=RES, width=cv.nx, height=cv.ny,
                           note='raster-local x = s - s_min, y = d - d_min; field s = 0 at x = -s_min'),
                files=dict(pgm=name + '.pgm', classes=name + '_classes.pgm', yaml=name + '.yaml',
                           spec=name + '_spec.json'),
                sha256=dict(pgm=sha(pgm_raw), classes=sha(cls_raw), yaml=sha(yaml_raw), spec=sha(spec_raw)),
                drawing=params, cells_drawn=counts, class_counts=counts_cls,
                corridor_config=config,
                world_spec=dict(kind='W2', record=record, corridor_id=corridor, direction='fwd'),
                notes=['travel direction fwd only (+s, as driven on 2026-11-20)',
                       'units: centroids of hard-cell components per line band (posts, wire dots, trunks); used only '
                       'by the optional gap / remove_trunks modifiers, which clear OCCUPIED cells only',
                       'foliage cells are ADDED_BRANCH (reflect rays; footprint contact = soft branch contact); '
                       'field_sim.orchard_world(kind, foliage_as="hard") makes them OCCUPIED'])
    _write(out_dir, name + '_meta.json', json.dumps(meta, ensure_ascii=False, indent=1).encode('utf-8'))
    return cv, spec, meta


def check(kind):
    """Draw the world again with the meta seed and compare with the published classes raster (data/)."""
    meta = FD.orchard_meta(kind)
    cv, _, _ = build(kind, None, seed=int(meta['drawing']['seed']),
                     calib=None, foliage_as=meta['drawing'].get('foliage_as', 'branch'))
    raw = pgm_bytes(cv.cls, 'raster_corridor class index per cell (0 free 2 unobserved 3 occupied 5 added_branch)')
    return dict(world=IDS[kind], shape=list(cv.cls.shape), same=sha(raw) == meta['sha256']['classes'],
                sha256=sha(raw), published_sha256=meta['sha256']['classes'])


def main(argv=None):
    p = argparse.ArgumentParser(prog='rasterise', description=__doc__.splitlines()[0])
    p.add_argument('cmd', choices=('check', 'write'))
    p.add_argument('kinds', nargs='*', help='apple and / or pear (default both)')
    p.add_argument('--out', default=None, help='write: output folder outside the repository')
    p.add_argument('--seed', type=int, default=SEED)
    args = p.parse_args(argv)
    sys.stdout.reconfigure(encoding='utf-8')
    kinds = args.kinds or ['apple', 'pear']
    if any(k not in IDS for k in kinds):
        p.error('worlds: apple, pear')
    ok = True
    for kind in kinds:
        if args.cmd == 'check':
            r = check(kind)
            ok = ok and r['same']
            print(json.dumps(r), flush=True)
            continue
        out = FD.output_folder(args.out, 'UBTS_FIELD_RASTER_OUT', 'redrawn rasters')
        cv, spec, meta = build(kind, out, seed=args.seed)
        cfg = meta['corridor_config']
        print(kind, cv.cls.shape, meta['class_counts'], 'width', cfg['row_width_m'], 'end', cfg['end_s_m'],
              cfg['line_end_s_m'], 'units', len(cfg['left_units']), len(cfg['right_units']), meta['drawing'],
              '->', out, flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
