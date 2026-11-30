#!/usr/bin/env python3
"""Fast-SIM (T1 rig) scenarios of the field worlds: the 2026-11-19 indoor corridor and the 2026-11-20 orchard rows
(apple row 2, pear row 1), straight / field starts and turned starts, with the fitted steering models.

자리값 기반 SIM 결과 (placeholder-based SIM results), never field performance. The worlds are 2D rasters derived from
the field LiDAR records (data/), the steering models are SIM placeholders fitted in the SIM (data/steer_models.json).

What runs (one process, one SIM clock, deterministic for the same condition, model, seed, platform and native build):
the repository's T1 rig (sim/ubts/steering/t1_rig.py) with the REAL executor loop, Runner, estimator and row_follow
controller (tools/row_executor/sim_in_loop_steer.py), the bridge core and the native SMOOTH r5 firmware session with
the L1 steering actuator / potentiometer model; only the world is the field raster (FieldRig._make_world). This is the
harness of the 11/27-29 centre study (corridor_sim.py, orchard_sim.py of <runs>/centre_study_1127) without its
diagnostic instrumentation: the same profile, drive table, executor configuration, tuning file, operator start and
stream key, so a study condition gives the same run here.

Conditions (data/scenarios.json):
  corridor  a field run ('0133' ... '0235': its map-localised start pose, first steering angle, the run's tuning and
            executor settings, typed row length, the 40 % duty cap before 02:00) or a turned start from (s0, lat0, h0)
            with the settings of the 02:33 run, the guard heading 30 deg and no typed row length (the corridor study's
            E2 starts)
  apple / pear   a field start of 11/20 (--field 16:26 ...: first-tick estimates, the run's typed row length) or a turned
            start (--h0 deg, --lat0 m, --s0 m): 11/20 tuning and executor settings, the 'field' speed law by default
  grid      the 24 turned starts per orchard world of the study (grid 18, small 4, field-like 2), or the 50 corridor
            starts of the corridor study (E2: h0 +-5..25 deg x lat0 -0.6..0.6 m)
Steering models: ground (corridor 11/19 fit; default in the corridor), Pf / Pf_slow / Pf_fast (orchard 11/20 fits; Pf
is the default in the orchard). Controllers: base (the existing geometry: L 2.5 / 4.0 m, k_psi 1; in the orchard with
the 11/20 speed-input settings), final (+ the acquisition schedule chosen in the corridor study), field (no override:
the run's own tuning file only).

Metrics (SIM truth, evaluation only; the executor never sees truth): first entry (|d| < 0.20 m and |heading| < 4 deg,
no hold), strict settle (|d| < 0.10 m and |heading| < 2 deg held for 2 m), loose settle (0.15 m / 3 deg), distances
along the truth path from the first drive tick, lateral / heading RMS after 6 m and after 20 m, end reason, host
latches (guards), executor / truth distance ratio.

CLI (repository root; env UBTS_STEER_BUILD_DIR = a folder outside the repository for the native build, UBTS_STEER_CXX =
the g++ of Windows):
  python -I -B tools/field_scenarios/field_sim.py list
  python -I -B tools/field_scenarios/field_sim.py run --world pear --h0 10 --lat0 0.5 --model Pf --controller final
        [--seed 0] [--speed field|sim] [--row-len 40] [--s0 0] [--duration S] [--out <folder outside the repository>]
  python -I -B tools/field_scenarios/field_sim.py run --world apple --field 16:35 --model Pf --controller base
  python -I -B tools/field_scenarios/field_sim.py run --world apple --grid-start A_F1635_R44 --controller final
  python -I -B tools/field_scenarios/field_sim.py run --world corridor --corridor-run 0233 --controller field
  python -I -B tools/field_scenarios/field_sim.py run --world corridor --h0 20 --lat0 0.3 --controller final
  python -I -B tools/field_scenarios/field_sim.py grid --world pear --model Pf --controller base final --seeds 0
        --out <folder> [--workers 2]          (resumable: results.jsonl, one line per run)
--row-len 0 = no typed row length (no distance backstop). The stream key of the random streams is <family>_<key> as in
the study (orchard_P_h+10.0_l+0.50, corridor_0233, corridor_G_h+20_l+0.3), so the same condition and seed repeat.
"""
import argparse
import copy
import hashlib
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import field_data as FD  # noqa: E402

REPO = FD.REPO
for _p in (os.path.join(REPO, 'tools', 'row_executor'), os.path.join(REPO, 'tools'), os.path.join(REPO, 'sim', 'ubts')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
sys.dont_write_bytecode = True

import numpy as np  # noqa: E402

SCHEMA = 'ubts.field_scenarios.fast_sim_run.v1'
RESULT_KIND = '자리값 기반 SIM 결과'
PROFILE_ID = 'front_steer_v2_1_field_20261117'
WHEELBASE_M = .657
WORLD_KEYS = {'apple': ('261120', 'c92'), 'pear': ('261120', 'c81'), 'corridor': ('111901', 'c91')}
KIND_OF_KEY = {v: k for k, v in WORLD_KEYS.items()}
FORWARD_X0, REVERSE_X0 = 0., 22.            # corridor: field s = 0 at x = 0 (fwd runs), at x = 22 (reverse run 0235)
BACKSTOP_MARGIN_M = 2.
# executor config keys of the field logs that are host / hardware settings (never given to the SIM executor)
EXEC_EXCLUDE = {'motor_output_enabled', 'require_native_navigation', 'bind_host', 'bind_port', 'socket_path',
                'steer_bridge_kind', 'steer_esp32_mark_deg', 'steer_esp32_cal', 'steer_esp32_require_fw_watchdog',
                'steer_esp32_cal_tolerance_counts', 'tuning_file', 'vehicle_profile', 'mode',
                'bench_pattern', 'bench_ack', 'body_mask', 'beam_grid_angle_min_rad', 'beam_grid_increment_rad',
                'beam_grid_count', 'steer_allow_sim', 'steer_cal_id', 'schema', 'profile', 'start_mode',
                'calib_motor_output_enabled', 'tuning_values'}
GUARD_NAMES = ('steering_ineffective', 'steering_not_following', 'steering_authority_insufficient', 'guard_heading',
               'guard_lateral', 'overspeed', 'speed_cap_below_min', 'drive_no_response_repeat', 'corridor_lost',
               'corridor_not_acquired', 'steering_feedback_stale', 'steering_feedback_invalid', 'obstacle_ahead')
NORMAL_ENDS = ('row_distance_backstop', 'row_end')
ENTRY = (4., .20)                     # first entry: |heading| deg, |d| m (no hold)
STRICT = (2., .10)                    # strict settle, held for HOLD_M
LOOSE = (3., .15)
HOLD_M = 2.
CAPS = ('cruise', 'scan', 'blind', 'map', 'stop', 'curvature', 'lateral', 'steer', 'quality', 'fresh', 'end')
_CACHE = {}


# --- data ------------------------------------------------------------------------------------------------------------
def scenarios():
    if 'scen' not in _CACHE:
        _CACHE['scen'] = FD.scenarios()
    return _CACHE['scen']


def steer_models():
    if 'models' not in _CACHE:
        _CACHE['models'] = FD.steer_models()
    return _CACHE['models']


# --- worlds ----------------------------------------------------------------------------------------------------------
def orchard_world(kind, foliage_as='branch'):
    """(RasterCorridorConfig, RasterCorridorWorld) of an orchard row from the published raster (data/, checked against
    the meta SHA-256). Field frame: s along the row from the median 11/20 start (+s = travel), d left +.
    foliage_as 'hard' makes the foliage cells OCCUPIED (default: ADDED_BRANCH, soft contact)."""
    from closed_loop import raster_corridor as RC
    m = FD.orchard_meta(kind)
    raw = FD.orchard_classes_raw(kind)
    pixels, header = RC.parse_pgm(raw)
    classes = pixels[::-1].copy()                     # PGM top row = highest y; RasterMap row 0 = lowest y
    if foliage_as == 'hard':
        classes[classes == RC.ADDED_BRANCH] = RC.OCCUPIED
    elif foliage_as != 'branch':
        raise ValueError("foliage_as must be 'branch' or 'hard'")
    info = dict(record=m['world_spec']['record'], source='ORCHARD_20261120_FIELD_LIDAR_ACCUMULATION_SPEC_RASTER_NOT_'
                                                         'PHYSICAL_TRUTH',
                pgm_file=m['files']['classes'], yaml_file=m['files']['yaml'], pgm_sha256=m['sha256']['classes'],
                yaml_sha256=m['sha256']['yaml'], pgm_bytes=len(raw), width=header['width'], height=header['height'],
                resolution_m=m['frame']['resolution_m'], occupied_thresh=.65, free_thresh=.196, negate=0,
                unobserved_pixel_value=RC.PGM_NO_DATA, sensing_model=RC.SENSING_MODEL, foliage_as=foliage_as)
    rmap = RC.RasterMap(classes, m['frame']['resolution_m'], info, origin_xy=(0., 0.))
    rmap.info['class_counts'] = rmap.class_counts()
    c = dict(m['corridor_config'])
    for key in ('polyline', 'left_units', 'right_units'):
        c[key] = tuple(tuple(p) for p in c[key])
    for key in ('line_end_s_m', 'profile_s_m', 'left_row_d_m', 'right_row_d_m', 'modifiers'):
        c[key] = tuple(c[key])
    config = RC.RasterCorridorConfig(**c)
    frame = RC.CurvilinearFrame(config.polyline, config.s_origin_m)
    rmap.classes.flags.writeable = False
    world = RC.RasterCorridorWorld(config, rmap, frame, [], [])
    world.exact_box = (0., 0., rmap.shape[1] * rmap.resolution, rmap.shape[0] * rmap.resolution)
    return config, world


def corridor_map():
    """(RasterMap, origin xy) of the 11/19 corridor raster (data/corridor_1119.pgm.gz + .yaml)."""
    if 'corridor_map' not in _CACHE:
        from closed_loop import raster_corridor as RC
        raw, yraw = FD.corridor_raw()
        doc = RC.parse_map_yaml(yraw.decode('utf-8'))
        pixels, header = RC.parse_pgm(raw)
        classes = RC.class_lut(float(doc['occupied_thresh']), float(doc['free_thresh']))[pixels[::-1]]
        info = dict(record='corridor_20261119', source='REBUILT_FROM_RECORDED_SCANS_20261119_NOT_PHYSICAL_TRUTH',
                    pgm_file='corridor_1119.pgm', yaml_file='corridor_1119.yaml', pgm_sha256=RC.sha256_bytes(raw),
                    yaml_sha256=RC.sha256_bytes(yraw), pgm_bytes=len(raw), width=header['width'],
                    height=header['height'], resolution_m=float(doc['resolution']),
                    yaml_occupied_thresh=float(doc['occupied_thresh']), occupied_thresh=float(doc['occupied_thresh']),
                    free_thresh=float(doc['free_thresh']), negate=int(doc['negate']),
                    unobserved_pixel_value=RC.PGM_NO_DATA, sensing_model=RC.SENSING_MODEL)
        rmap = RC.RasterMap(classes, doc['resolution'], info, origin_xy=doc['origin'][:2])
        rmap.classes[[0, -1], :] = RC.UNOBSERVED       # border ring: no data
        rmap.classes[:, [0, -1]] = RC.UNOBSERVED
        rmap.classes.flags.writeable = False
        _CACHE['corridor_map'] = (rmap, tuple(float(v) for v in doc['origin'][:2]))
    return _CACHE['corridor_map']


def corridor_world(direction='fwd'):
    """RasterCorridorWorld on the corridor raster; the centre line is y = 0 of the corridor frame."""
    from closed_loop import raster_corridor as RC
    rmap, (ox, oy) = corridor_map()
    xa, xb = -7., 29.
    if direction == 'fwd':
        poly = ((xa - ox, -oy), (xb - ox, -oy))
        s_origin = FORWARD_X0 - xa
        end_s = 23.2 - FORWARD_X0
    else:
        poly = ((xb - ox, -oy), (xa - ox, -oy))
        s_origin = xb - REVERSE_X0
        end_s = REVERSE_X0 + 1.1
    config = RC.RasterCorridorConfig(
        record='corridor_20261119', corridor_id='corridor_1119', direction=direction,
        scenario='corridor_1119_%s' % direction, polyline=poly, s_origin_m=s_origin, end_s_m=end_s,
        line_end_s_m=(end_s, end_s), profile_s_m=(), left_row_d_m=(), right_row_d_m=(), row_width_m=3.1, band_m=.3,
        headland_depth_m=3., pgm_sha256=rmap.info['pgm_sha256'], yaml_sha256=rmap.info['yaml_sha256'],
        catalogue_sha256='corridor_1119', modifiers=())
    frame = RC.CurvilinearFrame(config.polyline, config.s_origin_m)
    world = RC.RasterCorridorWorld(config, rmap, frame, [], [])
    world.exact_box = (0., 0., rmap.shape[1] * rmap.resolution, rmap.shape[0] * rmap.resolution)
    return world


def world_spec(kind, direction='fwd'):
    record, corridor = WORLD_KEYS[kind]
    return dict(kind='W2', record=record, corridor_id=corridor, direction=direction)


# --- rig and operator -------------------------------------------------------------------------------------------------
def rig_class():
    """T1Rig whose W2 worlds 261120/c92 (apple), 261120/c81 (pear) and 111901/c91 (corridor) are the field rasters."""
    if 'rig' in _CACHE:
        return _CACHE['rig']
    from steering import t1_rig as TR
    from closed_loop import raster_corridor as RC

    class FieldRig(TR.T1Rig):
        foliage_as = 'branch'

        def _make_world(self, spec):
            if spec is None or spec.kind == 'W0':
                return super()._make_world(spec)
            kind = KIND_OF_KEY.get((spec.record, spec.corridor_id))
            if kind is None or spec.allow_sealed or spec.modifiers:
                raise TR.RigError('FieldRig opens only the field rasters (%s), without modifiers'
                                  % ', '.join('%s/%s' % k for k in KIND_OF_KEY))
            if kind != 'corridor' and spec.direction != 'fwd':
                raise TR.RigError('the orchard rows run fwd only (as driven on 2026-11-20)')
            lidar_seed = TR.stream_seed(self.seed, self.stream_key, TR.PURPOSES['lidar_noise'])
            noise = float(self.profile.value('lidar_noise_sd_m'))
            world = corridor_world(spec.direction) if kind == 'corridor' else orchard_world(kind, self.foliage_as)[1]
            caster, lidar = RC.make_raster_lidar(world, lidar_seed, noise_sd=noise)
            return world, 'W2', caster, lidar

    _CACHE['rig'] = FieldRig
    return FieldRig


def facade_class():
    """SteerExecutorInTheLoop whose operator 'start' carries the typed row length (the backstop: row_len - 2 m)."""
    if 'facade' in _CACHE:
        return _CACHE['facade']
    from row_executor import sim_in_loop_steer as S

    class FieldFacade(S.SteerExecutorInTheLoop):
        row_len_m = None

        def _operator(self, now):
            if self.operator and self.phase == 'start':
                if self.one_press and self.beating:
                    self.executor.operator_heartbeat(S.SESSION)
                self.future = self.executor.submit('start', row_len_m=self.row_len_m)
                self.phase = 'started'
                return
            return super()._operator(now)

    _CACHE['facade'] = FieldFacade
    return FieldFacade


# --- steering model ---------------------------------------------------------------------------------------------------
def model_parts(model, kind):
    """(preset profile overrides, model profile overrides, calibration residual deg or None, perturb, drive factor) of
    a steering model name (data/steer_models.json) for one world kind."""
    sm = steer_models()
    if model not in sm['models']:
        raise ValueError('unknown steering model %r (one of %s)' % (model, ', '.join(sm['models'])))
    m = sm['models'][model]
    preset = sm['actuator_presets'][m['actuator']]
    residual = m['calibration_residual_deg']
    if residual is None:
        residual = preset.get('calibration_residual_deg')
    factor = 1. if kind == 'corridor' else float(m['drive_factor'][kind])
    return copy.deepcopy(preset['profile']), copy.deepcopy(m['profile']), residual, copy.deepcopy(m['perturb']), factor


def make_profile(model, kind, extra_perturb=None):
    """(VehicleProfile, profile overrides) of a steering model on the base profile (data/steer_models.json applies_to).
    extra_perturb: {'lateral_slip_sd': m/s, 'curvature_wander_mean': deg/m, 'curvature_wander_sd': deg/m} on top."""
    from steering.vehicle_profile import PROFILES_DIR, load_profile
    base = load_profile(PROFILES_DIR / (PROFILE_ID + '.yaml'))
    ov, extra, residual, perturb, _ = model_parts(model, kind)
    if residual is not None:
        # the SIM's EEPROM calibration puts CAL CENTER at the true wheel angle pot_cal_residual_deg, so a zero offset
        # is absorbed by the calibration; the straight-ahead error is therefore the calibration residual
        ov['steer_zero_offset_deg'] = 0.
        ov['pot_cal_residual_deg'] = float(residual)
    ov.update(extra)
    perturb.update(extra_perturb or {})
    if perturb.get('curvature_wander_mean') is not None or perturb.get('curvature_wander_sd') is not None:
        cw = dict(base.value('curvature_wander'))
        if perturb.get('curvature_wander_mean') is not None:
            cw['mean_deg_per_m'] = float(perturb['curvature_wander_mean'])
        if perturb.get('curvature_wander_sd') is not None:
            cw['sd_deg_per_m'] = float(perturb['curvature_wander_sd'])
        ov['curvature_wander'] = cw
    if perturb.get('lateral_slip_sd') is not None:
        ov['lateral_slip_sd_m_s'] = float(perturb['lateral_slip_sd'])
    profile = base.with_overrides(ov, label='field_%s' % model, allow_out_of_range=True) if ov else base
    return profile, ov


# --- conditions -------------------------------------------------------------------------------------------------------
def default_duration(row_len_m):
    """SIM seconds: ALIGN + the backstop distance at 0.2 m/s + 30 s (a run itself ends 1 s after its end)."""
    dist = (row_len_m - BACKSTOP_MARGIN_M) if row_len_m else 40.
    return round(30. + max(dist, 5.) / .2, 0)


def orchard_settings():
    o = scenarios()['orchard_1120']
    from dataclasses import fields
    from row_executor import config as XC
    known = {f.name for f in fields(XC.ExecutorConfig)}
    ex = {k: v for k, v in o['executor'].items() if k not in EXEC_EXCLUDE and k in known and 'gnss' not in k}
    return copy.deepcopy(o['tuning']), ex


def turned_key(kind, h0, lat0, s0=0., row_len_m=None):
    k = '%s_h%+05.1f_l%+.2f' % (kind[0].upper(), float(h0), float(lat0))
    if s0:
        k += '_s%+.1f' % s0
    default = None if kind == 'corridor' else scenarios()['worlds'][kind]['typed_row_len_m']
    if row_len_m is not None and row_len_m != default:
        k += '_R%g' % row_len_m
    return k


def orchard_cond(kind, h0_deg, lat0_m, s0_m=0., row_len_m=None, key=None, start_steer_deg=0.):
    """A turned (or straight: h0 0, lat0 0) start in an orchard row: s0, lat0 (left +), executor heading error h0
    (+ = nose right); the rig yaw is -h0. row_len_m None = the typed length of 11/20 (100 / 40 m), 0 = none."""
    if kind not in ('apple', 'pear'):
        raise ValueError('orchard world: apple or pear')
    tuning, ex = orchard_settings()
    rl = scenarios()['worlds'][kind]['typed_row_len_m'] if row_len_m is None else float(row_len_m)
    rl = None if rl is not None and rl <= 0. else rl
    return dict(key=key or turned_key(kind, h0_deg, lat0_m, s0_m, row_len_m), family='orchard', world=kind,
                direction='fwd', start_pose=[round(float(s0_m), 4), round(float(lat0_m), 4), round(-float(h0_deg), 4)],
                start_steer_deg=float(start_steer_deg), row_len_m=rl, duration_s=default_duration(rl), tuning=tuning,
                executor=ex, duty_cap_pct=None,
                start=dict(kind='turned', h0_deg=float(h0_deg), lat0_m=float(lat0_m), s0_m=float(s0_m)))


def orchard_field_cond(go_kst, row_len_m=None, key=None):
    """The start of an 11/20 run (first-tick executor estimates; s from the world registration, 0 when not registered)
    with the run's typed row length (or row_len_m). Key 'F<hhmm>' as the field-fit runs of the study (the field-like
    starts of the turned grid have their own keys: grid_cond)."""
    r = scenarios()['orchard_1120']['field_runs'][go_kst]
    s0 = r['start_s_m'] if r['start_s_m'] is not None else 0.
    rl = r['row_len_m'] if row_len_m is None else row_len_m
    c = orchard_cond(r['world'], r['start_head_deg'], r['start_lat_m'], s0, rl,
                     key=key or 'F%s' % go_kst.replace(':', ''))
    c['start'] = dict(kind='field_start', go_kst=go_kst, h0_deg=r['start_head_deg'], lat0_m=r['start_lat_m'],
                      s0_m=s0, s0_source=r['start_s_source'])
    return c


def corridor_turned_key(h0, lat0, s0=0., run_key='0233'):
    """'G_h+20_l+0.3' (the corridor study's E2 key) when h0 is whole and lat0 has one decimal, else the general key."""
    if float(h0) == int(h0) and abs(round(lat0, 1) - lat0) < 1e-9 and not s0 and run_key == '0233':
        return 'G_h%+03d_l%+.1f' % (int(h0), lat0)
    return turned_key('corridor', h0, lat0, s0) + ('' if run_key == '0233' else '_%s' % run_key)


def corridor_cond(run_key='0233', h0_deg=None, lat0_m=None, s0_m=0., row_len_m=None):
    """A corridor field run (its start pose and settings; row_len_m: None = the field's typed length, 0 = none), or
    with h0 / lat0 a turned start (s0, lat0, -h0) with the settings of that run, the guard heading of
    scenarios.json corridor_turned (30 deg) and no typed row length (the end wall stops the run)."""
    cr = scenarios()['corridor_1119']
    r = cr['runs'][run_key]
    tuning = dict(cr['tuning_base'], **r['tuning_changes'])
    ex = {k: v for k, v in cr['executor_sessions'][r['session']].items() if k not in EXEC_EXCLUDE}
    c = dict(key=run_key, family='corridor', world='corridor', direction=r['direction'], start_pose=list(r['start_pose']),
             start_steer_deg=float(r['start_steer_deg']), row_len_m=r['row_len_m'], duration_s=110., tuning=tuning,
             executor=ex, duty_cap_pct=r['duty_cap_pct'], start=dict(kind='field_start', run=run_key, field=r['field']))
    if h0_deg is not None or lat0_m is not None:
        if r['direction'] != 'fwd':
            raise ValueError('turned corridor starts use a forward run (not %s)' % run_key)
        ct = scenarios()['corridor_turned']
        h0, lat0 = float(h0_deg or 0.), float(lat0_m or 0.)
        c.update(key=corridor_turned_key(h0, lat0, s0_m, run_key),
                 start_pose=[round(float(s0_m), 4), round(lat0, 4), round(-h0, 4)],
                 start_steer_deg=float(ct['start_steer_deg']), row_len_m=ct['row_len_m'], duty_cap_pct=None,
                 executor=dict(ex, guard_heading_deg=float(ct['guard_heading_deg'])),
                 start=dict(kind='turned', h0_deg=h0, lat0_m=lat0, s0_m=float(s0_m), settings_of=run_key))
    if row_len_m is not None:
        c['row_len_m'] = None if float(row_len_m) <= 0. else float(row_len_m)
    return c


def turned_grid(kind):
    """The 24 starts of an orchard world of the study, or the 50 corridor starts (E2): [(group, cond)]."""
    if kind == 'corridor':
        g = scenarios()['corridor_turned']['study_grid']
        return [('grid', corridor_cond('0233', h0, lat0)) for h0 in g['h0_deg'] for lat0 in g['lat0_m']]
    g = scenarios()['turned_grid']
    rl = g['row_len_m'][kind]
    out = []
    for h0 in g['h0_deg']:
        for lat0 in g['lat0_m']:
            out.append(('grid', orchard_cond(kind, h0, lat0, row_len_m=rl)))
    for h0, lat0 in g['small']:
        out.append(('small', orchard_cond(kind, h0, lat0, row_len_m=rl)))
    for go in g['field_like'][kind]:
        r = scenarios()['orchard_1120']['field_runs'][go]
        s0 = r['start_s_m'] if r['start_s_m'] is not None else 0.
        key = '%s_F%s%s' % (kind[0].upper(), go.replace(':', ''), '' if rl == r['row_len_m'] else '_R%g' % rl)
        c = orchard_cond(kind, r['start_head_deg'], r['start_lat_m'], s0, rl, key=key)
        c['start'].update(kind='field_like', go_kst=go)
        out.append(('field_like', c))
    return out


def grid_cond(kind, key):
    """The start of turned_grid(kind) with this key (e.g. 'P_h+10.0_l+0.50', 'A_F1635_R44', 'G_h+20_l+0.3')."""
    for _, c in turned_grid(kind):
        if c['key'] == key:
            return c
    raise ValueError('no start %r in the %s grid (keys: %s)' % (key, kind, ', '.join(
        c['key'] for _, c in turned_grid(kind))))


def controller_overrides(name, kind):
    """Controller values on top of the row_follow defaults: 'field' none (the run's tuning file only), 'base' / 'final'
    of data/scenarios.json controllers.<corridor | orchard>."""
    if name == 'field':
        return {}
    if name not in ('base', 'final'):
        raise ValueError('controller: field, base or final')
    return copy.deepcopy(scenarios()['controllers']['corridor' if kind == 'corridor' else 'orchard'][name])


def speed_tuning(speed, kind):
    """Tuning values of the speed law: 'field' (orchard: loop_fixed_s matched to the 11/20 tau) or 'sim' (none)."""
    if kind == 'corridor' or speed == 'sim':
        return {}
    if speed != 'field':
        raise ValueError("speed: 'field' or 'sim'")
    law = scenarios()['orchard_1120']['speed_law']['field']['tuning']
    return {k: v[kind] for k, v in law.items()}


# --- tuning file ------------------------------------------------------------------------------------------------------
def tuning_file(tuning, execu, folder):
    """A field tuning file (schema ubts.field_tuning.v1) with the controller values of `tuning` and the locked
    executor-config values of `execu`, written once per content into folder (outside the repository); the executor
    loop loads it as on the car."""
    from row_executor import field_tuning as T
    vals = T.defaults()
    for key in T.KEYS:
        tgt = key.target
        if tgt[0] in ('controller', 'lock_controller') and tgt[1] in tuning:
            v = tuning[tgt[1]]
            vals[key.name] = [list(x) for x in v] if key.kind == 'table' else v
        elif tgt[0] == 'config' and tgt[1] in execu and execu[tgt[1]] is not None:
            vals[key.name] = execu[tgt[1]]
    if 'speed_scale' in tuning:
        vals['speed_scale'], vals['surface_scale'], vals['battery_scale'] = float(tuning['speed_scale']), 1., 1.
    text = T.dumps(vals, preset='field_scenarios', note='tools/field_scenarios field_sim.py: field run tuning')
    T.loads(text)
    digest = hashlib.sha256(text.encode('utf-8')).hexdigest()[:16]
    path = os.path.join(folder, 'tuning_%s.json' % digest)
    if not os.path.exists(path):
        os.makedirs(folder, exist_ok=True)
        tmp = path + '.%d.tmp' % os.getpid()
        with open(tmp, 'wb') as fh:
            fh.write(text.encode('utf-8'))
        try:
            os.replace(tmp, path)
        except OSError:
            pass
    return path


# --- episode ----------------------------------------------------------------------------------------------------------
def default_model(kind):
    return 'ground' if kind == 'corridor' else 'Pf'


def build(cond, model=None, controller='base', speed='field', seed=0, tuning_dir=None, extra_perturb=None,
          foliage_as='branch'):
    """(info, rig, facade) of one episode (not run yet). model None = default_model(world)."""
    from steering import t1_rig as TR
    from steering.scene_spec import WorldSpec
    from row_executor import sim_in_loop_steer as S
    kind = cond['world']
    model = model or default_model(kind)
    profile, prof_ov = make_profile(model, kind, extra_perturb)
    _, _, _, _, factor = model_parts(model, kind)
    if kind == 'corridor':
        drive = dict(scenarios()['corridor_1119']['drive_table'])
    else:
        dt = scenarios()['orchard_1120']['drive_table']
        drive = dict(points=dt['points'], factor=factor, source=dt['source'])
    s, d, yaw = cond['start_pose']
    rig_cfg = TR.RigConfig(seed=int(seed), stream_key='%s_%s' % (cond['family'], cond['key']),
                           world=WorldSpec.from_dict(world_spec(kind, cond['direction'])),
                           start_pose=(s, d, math.radians(yaw)), start_steer_rad=math.radians(cond['start_steer_deg']),
                           profile=profile, drive_table=dict(points=drive['points'], factor=drive.get('factor', 1.),
                                                            source=str(drive.get('source', ''))[:200]))
    rig_cls = rig_class()
    rig = rig_cls.__new__(rig_cls)
    rig.foliage_as = foliage_as
    rig.__init__(rig_cfg)
    try:
        ex = dict(cond['executor'])
        tuning = dict(cond['tuning'], **speed_tuning(speed, kind))
        ex['tuning_file'] = tuning_file(tuning, ex, tuning_dir or os.path.join(_tmp_root(), 'tuning'))
        if isinstance(ex.get('prior_speed_table'), list):
            ex['prior_speed_table'] = tuple(tuple(p) for p in ex['prior_speed_table'])
        cfg = S.steer_executor_config(rig, ex)
        ctrl = dict(kind='row_follow', wheelbase_m=WHEELBASE_M)
        ctrl.update(controller_overrides(controller, kind))
        facade = facade_class()(rig, cfg, ctrl, (), False, 0, operator=True)
        facade.row_len_m = cond.get('row_len_m')
    except BaseException:
        rig.close()
        raise
    cap = cond.get('duty_cap_pct')
    if cap is not None:
        plant = rig.plant
        orig = plant.apply_pins

        def apply_pins(duty_pct, drive_en, event, _cap=float(cap)):
            return orig(max(-_cap, min(_cap, float(duty_pct))), drive_en, event)
        plant.apply_pins = apply_pins
    info = dict(world=kind, key=cond['key'], model=model, controller=controller, controller_values=ctrl, speed=speed,
                seed=int(seed), start=cond['start'], start_pose=cond['start_pose'],
                start_steer_deg=cond['start_steer_deg'], row_len_m=cond.get('row_len_m'), duty_cap_pct=cap,
                drive=dict(drive, source=str(drive.get('source', ''))[:200]), profile_id=PROFILE_ID,
                profile_overrides=prof_ov, foliage_as=foliage_as)
    return info, rig, facade


def _tmp_root():
    import tempfile
    return os.path.join(tempfile.gettempdir(), 'ubts_field_scenarios')


def _run_facade(facade, dur, pause_stop_s=20.):
    """facade.run in 10 s chunks; stops 1 s after the run ended, or once the runner has been PAUSED for pause_stop_s
    after it was ACTIVE (a pause needs an operator press; the episode is then over)."""
    from row_executor import core as XCORE
    t = 0.
    paused_since = None
    while t < dur - 1e-9:
        t = min(dur, t + 10.)
        facade.run(t, 1.)
        if facade.ended_at is not None:
            return 'ended'
        st = facade.executor.runner.state
        if facade.first_active_at is not None and st == XCORE.PAUSED:
            paused_since = facade.rig.now if paused_since is None else paused_since
            if facade.rig.now - paused_since >= pause_stop_s:
                return 'stopped_paused_%gs' % pause_stop_s
        else:
            paused_since = None
    return 'duration'


def tick_arrays(records):
    """Executor tick arrays (its own estimates): t, T (duty command), S (steering command mrad), meas, lat, head,
    width, dist, v, corridor, active, look, vt, cap_code."""
    ticks = [r for r in records if r.get('k') == 'tick']
    out = {k: [] for k in ('t', 'T', 'S', 'meas', 'lat', 'head', 'width', 'dist', 'v', 'corridor', 'active', 'look',
                           'vt', 'cap_code')}
    for r in ticks:
        st, sr = r.get('steer') or {}, r.get('sr') or {}
        out['t'].append(r['t'])
        for k in ('T', 'S', 'lat', 'head', 'width', 'dist', 'v'):
            v = r.get(k)
            out[k].append(np.nan if v is None or isinstance(v, bool) else float(v))
        out['meas'].append(np.nan if st.get('meas') is None else float(st['meas']))
        out['corridor'].append(1. if r.get('corridor') is True else 0.)
        out['active'].append(1. if r.get('state') == 'ACTIVE' else 0.)
        out['look'].append(np.nan if sr.get('look') is None else float(sr['look']))
        out['vt'].append(np.nan if sr.get('vt') is None else float(sr['vt']))
        out['cap_code'].append(CAPS.index(sr['cap']) if sr.get('cap') in CAPS else -1)
    return {k: np.asarray(v, dtype=float) for k, v in out.items()}


def truth_arrays(rig, arrays):
    """SIM truth (evaluation only) at 20 ms: field frame s, d (left +), h (yaw vs the row axis, nose left +), raster
    x, y, speed, true wheel angle and the measured angle the bridge reports [mrad], command, applied duty."""
    world = rig.world
    t = arrays['t_s']
    k = np.arange(0, len(t), 2)
    xs, ys, yaws = arrays['truth_x_m'][k], arrays['truth_y_m'][k], arrays['truth_yaw_rad'][k]
    sd = np.array([world.to_field(float(x), float(y), float(a)) for x, y, a in zip(xs, ys, yaws)])
    return dict(t=t[k], s=sd[:, 0], d=sd[:, 1], h=sd[:, 2], x=xs, y=ys, v=arrays['truth_v_m_s'][k],
                delta=arrays['truth_delta_eq_rad'][k] * 1000., meas=arrays['steer_measured_rad'][k] * 1000.,
                cmd=arrays['cmd_steer_target_mrad'][k], duty=arrays['drive_applied_pct'][k])


# --- metrics ----------------------------------------------------------------------------------------------------------
def settle(s, good, hold_m=HOLD_M):
    """First s[i] with good[i] from which good holds until s >= s[i] + hold_m (None when never)."""
    n = len(s)
    i = 0
    while i < n:
        if good[i]:
            j = i
            while j < n and good[j]:
                if s[j] - s[i] >= hold_m:
                    return float(s[i])
                j += 1
            i = j + 1
        else:
            i += 1
    return None


def evaluate(tk, tr, summary, row_len_m):
    """Truth metrics of one run (module docstring)."""
    T = np.nan_to_num(tk['T'])
    drive = (tk['active'] > 0) & (T > 0)
    latches = [str(a[0]) for a in (summary.get('host_latches') or [])]
    reason = summary.get('end_reason')
    guards = {}
    for n in latches + ([reason] if reason in GUARD_NAMES and reason not in latches else []):
        guards[n] = guards.get(n, 0) + 1
    out = dict(end_reason=reason, guards=guards, pauses=summary.get('pauses'),
               guard_violations=summary.get('guard_violations'))
    if not drive.any():
        out['fail'] = 'not_driven'
        return out
    t0, t1 = tk['t'][drive][0], tk['t'][drive][-1]
    m = (tr['t'] >= t0) & (tr['t'] <= t1) & np.isfinite(tr['s'])
    t, ss, d, hr = tr['t'][m], tr['s'][m], tr['d'][m], tr['h'][m]
    if len(t) < 5:
        out['fail'] = 'too_short'
        return out
    s = np.concatenate(([0.], np.cumsum(np.hypot(np.diff(ss), np.diff(d)))))
    h = -np.degrees(np.angle(np.exp(1j * hr)))          # the executor's heading-error sign (+ = nose right)
    out.update(h0_deg=float(h[0]), lat0_m=float(d[0]), driven_m=float(s[-1]), drive_s=float(t1 - t0))
    ent = np.flatnonzero((np.abs(d) < ENTRY[1]) & (np.abs(h) < ENTRY[0]))
    out['first_entry_m'] = float(s[ent[0]]) if len(ent) else None
    out['first_entry_s'] = float(t[ent[0]] - t0) if len(ent) else None
    for name, (htol, ltol) in (('strict', STRICT), ('loose', LOOSE)):
        st = settle(s, (np.abs(h) < htol) & (np.abs(d) < ltol))
        out['%s_settle_m' % name] = st
        out['%s_settle_s' % name] = None if st is None else float(t[int(np.searchsorted(s, st))] - t0)
    for a in (6., 20.):
        sel = (s >= a) & (s <= s[-1] - 1.)
        out['lat_rms_after%dm_m' % a] = float(np.sqrt(np.mean(d[sel] ** 2))) if sel.sum() > 20 else None
        out['head_rms_after%dm_deg' % a] = float(np.sqrt(np.mean(h[sel] ** 2))) if sel.sum() > 20 else None
    out['lat_abs_max_m'] = float(np.max(np.abs(d)))
    out['head_abs_max_deg'] = float(np.max(np.abs(h)))
    dd = tk['dist'][drive]
    dd = dd[np.isfinite(dd)]
    path = float(np.sum(np.hypot(np.diff(tr['x'][m]), np.diff(tr['y'][m]))))
    out['dist_est_over_true'] = float((dd[-1] - dd[0]) / path) if len(dd) > 2 and path > 1. else None
    Sd = tk['S'][drive]
    Sd = Sd[np.isfinite(Sd)]
    if len(Sd) > 5:
        out['steer_rms_mrad'] = float(np.sqrt(np.mean(Sd ** 2)))
        out['steer_tv_per_m'] = float(np.sum(np.abs(np.diff(Sd)))) / max(out['driven_m'], 1e-6)
    fail = None
    if latches:
        fail = 'latch:' + ','.join(latches)[:80]
    elif summary.get('guard_violations'):
        fail = 'guard_violation'
    elif reason is None:
        fail = ('paused_' + str(summary.get('runner_reason'))) if summary.get('runner_state') == 'PAUSED' else \
            'not_ended'
    elif reason not in NORMAL_ENDS and reason != 'obstacle_ahead':
        fail = str(reason)
    elif row_len_m and reason in NORMAL_ENDS and out['driven_m'] < .9 * (row_len_m - BACKSTOP_MARGIN_M - 1.):
        fail = 'early_' + reason
    out['fail'] = fail
    return out


def run_episode(cond, model=None, controller='base', speed='field', seed=0, out_dir=None, duration_s=None,
                extra_perturb=None, foliage_as='branch'):
    """One episode. Returns the result dict (metrics = SIM truth); with out_dir also RUN.json and TICKS.npz there
    (tk_* executor ticks, tr_* truth at 20 ms)."""
    started = time.perf_counter()
    tdir = os.path.join(out_dir, 'tuning') if out_dir else None
    info, rig, facade = build(cond, model, controller, speed, seed, tdir, extra_perturb, foliage_as)
    try:
        dur = float(duration_s or cond.get('duration_s') or 300.)
        stop_note = _run_facade(facade, dur)
        summary = facade.summary()
        arrays = facade.trace_arrays()
        tk = tick_arrays(facade.log.records)
        tr = truth_arrays(rig, arrays)
    finally:
        rig.close()
    metrics = evaluate(tk, tr, summary, cond.get('row_len_m'))
    end = dict(end_reason=summary.get('end_reason'), end_note=summary.get('end_note'),
               ended_at_s=summary.get('ended_at_s'), first_active_at_s=summary.get('first_active_at_s'),
               runner_state=summary.get('runner_state'), runner_reason=summary.get('runner_reason'),
               host_latches=summary.get('host_latches'), events=(summary.get('events') or [])[:60],
               stop_note=stop_note, sim_s=round(float(tr['t'][-1]), 2) if len(tr['t']) else None)
    res = dict(schema=SCHEMA, result_kind=RESULT_KIND, world=info['world'], key=info['key'], model=info['model'],
               controller=controller, speed=speed, seed=int(seed), metrics=metrics, end=end, meta=info,
               wall_s=round(time.perf_counter() - started, 1))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        _write_json(os.path.join(out_dir, 'RUN.json'), res)
        np.savez_compressed(os.path.join(out_dir, 'TICKS.npz'), **{'tk_' + k: v for k, v in tk.items()},
                            **{'tr_' + k: v for k, v in tr.items()})
    return res


# --- matrix -----------------------------------------------------------------------------------------------------------
def item_id(item):
    c = item['cond']
    raw = json.dumps(dict(k=c['key'], w=c['world'], sp=c['start_pose'], rl=c.get('row_len_m'), m=item['model'],
                          c=item['controller'], sp_law=item['speed'], s=item['seed']), sort_keys=True)
    return hashlib.sha256(raw.encode('utf-8')).hexdigest()[:16]


def _job(item):
    try:
        res = run_episode(item['cond'], item['model'], item['controller'], item['speed'], item['seed'],
                          item.get('out_dir'))
        res.update(id=item['id'], group=item.get('group'))
        return res
    except Exception as exc:                          # noqa: BLE001  (one failed run is a result line, not a crash)
        import traceback
        return dict(id=item['id'], key=item['cond']['key'], world=item['cond']['world'], model=item['model'],
                    controller=item['controller'], seed=item['seed'], error=repr(exc),
                    traceback=traceback.format_exc()[-3000:])


def run_matrix(items, out_jsonl, workers=1):
    """Run items with at most 4 processes; one result line per run appended to out_jsonl as it finishes; ids already
    in the file (without an error) are skipped (resumable)."""
    done = set()
    if os.path.exists(out_jsonl):
        with open(out_jsonl, 'rb') as fh:
            for line in fh:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if 'error' not in r:
                    done.add(r['id'])
    todo = [it for it in items if it['id'] not in done]
    print('matrix: %d items, %d to run -> %s (자리값 기반 SIM 결과)' % (len(items), len(todo), out_jsonl), flush=True)
    if not todo:
        return
    from concurrent.futures import ProcessPoolExecutor, as_completed
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=max(1, min(4, int(workers)))) as pool:
        futs = [pool.submit(_job, it) for it in todo]
        for n, fu in enumerate(as_completed(futs), start=1):
            r = fu.result()
            with open(out_jsonl, 'ab') as fh:
                fh.write((json.dumps(r, ensure_ascii=False, default=_plain) + '\n').encode('utf-8'))
            print('%4d/%d %6.0fs %s' % (n, len(todo), time.time() - t0, summary_line(r)), flush=True)


def summary_line(r):
    if 'error' in r:
        return '%s %s %s/%s s%s ERROR %s' % (r.get('world'), r.get('key'), r.get('model'), r.get('controller'),
                                             r.get('seed'), r['error'][:200])
    m = r['metrics']

    def f(v, pat='%.2f'):
        return '-' if v is None else pat % v
    return ('%s %s model %s controller %s speed %s seed %s: first entry %s m, strict settle %s m, loose %s m, driven %s '
            'm, end %s, fail %s, wall %s s' % (r['world'], r['key'], r['model'], r['controller'], r['speed'], r['seed'],
                                              f(m.get('first_entry_m')), f(m.get('strict_settle_m')),
                                              f(m.get('loose_settle_m')), f(m.get('driven_m')), m.get('end_reason'),
                                              m.get('fail'), r.get('wall_s')))


def _plain(v):
    if isinstance(v, np.floating):
        return float(v)
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.ndarray):
        return v.tolist()
    return str(v)


def _write_json(path, obj):
    with open(path, 'wb') as fh:
        fh.write((json.dumps(obj, indent=1, ensure_ascii=False, default=_plain) + '\n').encode('utf-8'))


# --- CLI --------------------------------------------------------------------------------------------------------------
def _cond_from_args(a):
    if a.grid_start:
        return grid_cond(a.world, a.grid_start)
    if a.world == 'corridor':
        if a.field:
            raise SystemExit('--field is for the orchard worlds; the corridor uses --corridor-run')
        return corridor_cond(a.corridor_run, a.h0, a.lat0, a.s0, a.row_len)
    if a.field:
        return orchard_field_cond(a.field, a.row_len)
    return orchard_cond(a.world, a.h0 or 0., a.lat0 or 0., a.s0, a.row_len)


def cmd_list(_a):
    sc, sm = scenarios(), steer_models()
    print('자리값 기반 SIM 결과 · 조향 모형과 조건은 모두 SIM 자리값 (data/steer_models.json, data/scenarios.json)')
    print('worlds: apple (apple_row2, 100 m), pear (pear_row1, 40 m), corridor (corridor_1119)')
    for name, m in sm['models'].items():
        print('model %-8s actuator %s, residual %s deg, profile %s, drive factor %s' % (
            name, m['actuator'], m['calibration_residual_deg'], json.dumps(m['profile']), json.dumps(m['drive_factor'])))
    for fam in ('orchard', 'corridor'):
        print('controllers (%s): field (no override), base %s, final %s' % (
            fam, json.dumps(sc['controllers'][fam]['base']), json.dumps(sc['controllers'][fam]['final'])))
    for k, r in sc['corridor_1119']['runs'].items():
        print('corridor run %s %s start %s steer0 %.2f deg row_len %s cap %s field end %s %.2f m' % (
            k, r['direction'], r['start_pose'], r['start_steer_deg'], r['row_len_m'], r['duty_cap_pct'],
            r['field']['end_reason'], r['field']['end_distance_m']))
    for k, r in sc['orchard_1120']['field_runs'].items():
        print('orchard run %s %s s0 %s lat0 %+.3f m h0 %+.1f deg row_len %s' % (k, r['world'], r['start_s_m'],
                                                                                r['start_lat_m'], r['start_head_deg'],
                                                                                r['row_len_m']))
    g = sc['turned_grid']
    print('turned grid per orchard world: h0 %s x lat0 %s + small %s + field-like %s; row length %s' % (
        g['h0_deg'], g['lat0_m'], g['small'], g['field_like'], g['row_len_m']))
    g = sc['corridor_turned']['study_grid']
    print('corridor turned grid: h0 %s x lat0 %s (02:33 settings, guard heading %g deg)' % (
        g['h0_deg'], g['lat0_m'], sc['corridor_turned']['guard_heading_deg']))
    return 0


def cmd_run(a):
    cond = _cond_from_args(a)
    out = FD.output_folder(a.out, 'UBTS_FIELD_SIM_OUT', 'the run files') if a.out else None
    res = run_episode(cond, a.model, a.controller, a.speed, a.seed, out, a.duration)
    print(summary_line(res), flush=True)
    print(json.dumps(res['metrics'], ensure_ascii=False, default=_plain), flush=True)
    if out:
        print('files: %s (RUN.json, TICKS.npz)' % out, flush=True)
    return 0


def cmd_grid(a):
    out = FD.output_folder(a.out, 'UBTS_FIELD_SIM_OUT', 'the matrix files')
    a.model = a.model or default_model(a.world)
    items = []
    for group, cond in turned_grid(a.world):
        for ctrl in a.controller:
            for seed in a.seeds:
                it = dict(cond=cond, model=a.model, controller=ctrl, speed=a.speed, seed=int(seed), group=group)
                it['id'] = item_id(it)
                if a.save_runs:
                    it['out_dir'] = os.path.join(out, 'runs', '%s_%s_%s_s%d_%s' % (ctrl, a.model, cond['key'], seed,
                                                                                   it['id'][:6]))
                items.append(it)
    os.makedirs(out, exist_ok=True)
    run_matrix(items, os.path.join(out, 'results.jsonl'), a.workers)
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(prog='field_sim', description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest='cmd', required=True)
    sub.add_parser('list')
    r = sub.add_parser('run')
    r.add_argument('--world', choices=('apple', 'pear', 'corridor'), required=True)
    r.add_argument('--field', default=None, help='orchard: an 11/20 run (16:26 ...)')
    r.add_argument('--corridor-run', default='0233', help='corridor: a field run (0133 ... 0235); with --h0 / --lat0 '
                                                          'the settings of that run for a turned start')
    r.add_argument('--grid-start', default=None, help='a start of the turned grid by its key (A_F1635_R44, '
                                                       'P_h+10.0_l+0.50, G_h+20_l+0.3, ...)')
    r.add_argument('--h0', type=float, default=None, help='start heading error, executor sign (+ = nose right) [deg]')
    r.add_argument('--lat0', type=float, default=None, help='start lateral offset, left + [m]')
    r.add_argument('--s0', type=float, default=0.)
    r.add_argument('--row-len', type=float, default=None, help='typed row length [m] (backstop = row length - 2 m; '
                                                               '0 = none)')
    r.add_argument('--duration', type=float, default=None, help='SIM seconds (default from the row length)')
    g = sub.add_parser('grid')
    g.add_argument('--world', choices=('apple', 'pear', 'corridor'), required=True)
    g.add_argument('--seeds', type=int, nargs='+', default=[0])
    g.add_argument('--workers', type=int, default=1)
    g.add_argument('--save-runs', action='store_true', help='also RUN.json / TICKS.npz per run under <out>/runs')
    for c in (r, g):
        c.add_argument('--model', default=None, help='steering model: ground, Pf, Pf_slow, Pf_fast (default: ground '
                                                     'in the corridor, Pf in the orchard)')
        c.add_argument('--speed', choices=('field', 'sim'), default='field')
        c.add_argument('--out', default=None, help='folder outside the repository')
    r.add_argument('--controller', choices=('field', 'base', 'final'), default='base')
    r.add_argument('--seed', type=int, default=0)
    g.add_argument('--controller', choices=('field', 'base', 'final'), nargs='+', default=['base', 'final'])
    a = p.parse_args(argv)
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except (AttributeError, ValueError):
        pass
    if a.cmd == 'grid' and not a.out:
        p.error('grid needs --out (a folder outside the repository)')
    if a.cmd in ('run', 'grid') and not os.environ.get('UBTS_STEER_BUILD_DIR'):
        p.error('set UBTS_STEER_BUILD_DIR to a folder outside the repository for the native build (and on Windows '
                'UBTS_STEER_CXX to g++)')
    return {'list': cmd_list, 'run': cmd_run, 'grid': cmd_grid}[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main())
