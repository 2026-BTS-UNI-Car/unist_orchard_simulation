"""Acquisition schedule of the row-following controller (closed_loop/steer_control.py acquire_*; centre_study_1127).

Synthetic snapshots and a toy closed loop written by the test (kinematic bicycle with a steering efficiency, a first-
order steering lag and a LiDAR speed that reads half the true speed, as in the 11/19 corridor); no plant, no SIM truth.
The defaults (acquire_lookahead_m 0) must give exactly the commands of the law before the schedule existed: the test
keeps a verbatim copy of that steering target (LegacyController) and compares every command, trim and telemetry value,
and it runs the whole controller module of BASE_COMMIT (the last commit before the schedule, read with git show; the
test is skipped without git or without that commit) against this one on random snapshot sequences.
The 2026-11-28 code review fixes are covered too: acquire_lookahead_m is 0 or at least the lookahead_base_m floor,
acquire_k_psi never lowers k_psi, the time floor acquire_release_s of the release (a stalled estimator distance
holds the level otherwise), the level in ALIGN, and the package default tuning file lists every key. Every number
is a test value.
"""
import importlib.util
import json
import math
import os
import random
import subprocess
import sys

import pytest

from closed_loop import steer_control as SC
from closed_loop.steer_control import RowFollowController, SteerFollowConfig

TABLE = ((20., .2), (40., .4), (60., .6))            # test table: 1 % duty = 0.01 m/s
WHEELBASE = .657
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BASE_COMMIT = '7f75664713f0c79fb12b7d6509611488d47f0b88'   # the last commit before the acquisition schedule
# the corridor study's final design (centre_study_1127; placeholder-based SIM settings, not a field result)
FINAL = dict(lookahead_base_m=1.5, lookahead_max_m=1.5, k_psi=2., acquire_lookahead_m=1., acquire_k_psi=2.,
             acquire_head_full_deg=3., acquire_lat_full_m=.10, acquire_e0=.33, acquire_release_m=1.5)
ACQUIRE_KEYS = ('acquire_lookahead_m', 'acquire_k_psi', 'acquire_head_full_deg', 'acquire_lat_full_m', 'acquire_e0',
                'acquire_release_m', 'acquire_release_s')


def config(**changes):
    values = dict(speed_table=TABLE, wheelbase_m=WHEELBASE)
    values.update(changes)
    return SteerFollowConfig(**values)


def tuning():
    """The executor's field tuning module (tools/row_executor/field_tuning.py)."""
    tools = os.path.join(REPO, 'tools')
    if tools not in sys.path:
        sys.path.insert(0, tools)
    from row_executor import field_tuning as T
    return T


class LegacyController(RowFollowController):
    """The steering target before the acquisition schedule (verbatim copy of the previous code)."""

    def _steer_target(self, s, speed, dt, driving):
        cfg = self.config
        lateral, heading = s.get('lateral_offset'), s.get('heading_error')
        if s.get('corridor_valid') is not True or not SC._finite(lateral) or not SC._finite(heading):
            return None, {}
        v = max(cfg.min_speed_m_s, speed if SC._finite(speed) else 0.)
        lookahead = max(cfg.lookahead_base_m, min(cfg.lookahead_max_m,
                                                 cfg.lookahead_base_m + cfg.lookahead_per_speed_s * v))
        y_l = -cfg.k_d * lateral + cfg.k_psi * lookahead * math.sin(heading)
        curvature = 2. * y_l / (lookahead * lookahead)
        limit = math.radians(cfg.steer_follow_limit_deg)
        raw = math.atan(cfg.wheelbase_m * curvature)
        yaw_rate = s.get('yaw_rate')
        if cfg.k_r > 0. and SC._finite(yaw_rate):
            raw += cfg.k_r * (v * curvature - yaw_rate) * cfg.wheelbase_m / v
        if driving and abs(raw + self.trim) < limit:
            bound = math.radians(cfg.trim_limit_deg)
            self.trim = max(-bound, min(bound, self.trim + cfg.trim_gain_rad_per_m_s * y_l * dt))
        self.demand = abs(raw + self.trim) / limit
        self.curvature = abs(math.tan(min(limit, abs(raw + self.trim)))) / cfg.wheelbase_m
        target = max(-limit, min(limit, raw + self.trim)) * 1000.
        return target, dict(lookahead_m=round(lookahead, 3), lookahead_y_m=round(y_l, 4),
                            curvature_1_m=round(curvature, 5), trim_mrad=round(self.trim * 1000., 2),
                            lookahead_error_deg=round(math.degrees(math.atan2(y_l, lookahead)), 3))


def episode(ctl, ticks=600, lateral=.35, heading_deg=-20., eta=.6, lag_s=.5, v_true=.3, lidar_scale=.5, stall=None,
            glitch_m=None, glitch_deg=4.):
    """Toy closed loop at 20 Hz from a turned start (heading_error -20 deg = nose left, 0.35 m left of the centre).
    stall=(start_m, end_m): the controller's distance_m does not grow while the true travel is inside it (an estimator
    distance stall); glitch_m: the corridor heading is glitch_deg wrong for one tick once the true travel reaches it.
    Returns per tick (state, reason, throttle, steer, trim, telemetry) and the (true distance, lateral, heading)
    trace."""
    y, th, delta, v, dist, still_s = lateral, -math.radians(heading_deg), 0., 0., 0., 2.
    held, out, trace = 0, [], []
    fed, glitched = 0., False
    for k in range(ticks):
        r = v * eta * math.tan(delta) / WHEELBASE
        heading = -th
        if glitch_m is not None and not glitched and v > 0. and dist >= glitch_m:
            heading += math.radians(glitch_deg)
            glitched = True
        s = dict(lidar_age_s=.08 + .05 * (k % 2), imu_age_s=.02, scan_count=10 + k // 2, speed=lidar_scale * v,
                 still=v < .02, still_s=still_s, corridor_valid=True, corridor_reason='tracked_full_candidate',
                 corridor_age_s=.1, heading_error=heading, lateral_offset=y, row_end_ahead_m=None,
                 front_clearance_m=math.inf, yaw_rate=r, steer_command_mrad=held, steer_measured_mrad=delta * 1000.,
                 distance_m=dist if stall is None else fed)
        c = ctl.step(k * .05, s)
        out.append((c.state, c.reason, c.throttle, c.steer_mrad, ctl.trim, ctl.telemetry()))
        if c.steer_mrad is not None:
            held = c.steer_mrad
        delta += (held / 1000. - delta) * (1. - math.exp(-.05 / lag_s))
        v += ((v_true if c.throttle > 0 else 0.) - v) * (1. - math.exp(-.05 / .5))
        still_s = still_s + .05 if v < .02 else 0.
        th += v * eta * math.tan(delta) / WHEELBASE * .05
        y += v * math.sin(th) * .05
        step = v * .05
        dist += step
        if stall is not None and not stall[0] <= dist < stall[1]:
            fed += step
        trace.append((dist, y, -th))
    return out, trace


def settle(trace, hold_m=2.):
    """First distance from which |lateral| < 0.10 m and |heading| < 2 deg hold for hold_m (None: never)."""
    for i, (d0, y, h) in enumerate(trace):
        if abs(y) < .1 and abs(math.degrees(h)) < 2.:
            for d, yy, hh in trace[i:]:
                if not (abs(yy) < .1 and abs(math.degrees(hh)) < 2.):
                    break
                if d - d0 >= hold_m:
                    return d0
    return None


@pytest.mark.parametrize('changes', [
    dict(),                                                                  # the code defaults
    dict(lookahead_base_m=2.5, lookahead_max_m=4.),                          # the car's 11/19 late settings
    dict(lookahead_base_m=1., lookahead_max_m=1., k_psi=2.),                 # a short look-ahead
    dict(k_r=.5, speed_window_s=1.5),                                        # the yaw-rate hook and the path rate
])
def test_defaults_give_the_law_before_the_schedule_exactly(changes):
    new, trace_new = episode(RowFollowController(config(**changes)))
    old, trace_old = episode(LegacyController(config(**changes)))
    assert new == old                     # every command, trim value and telemetry dict, tick by tick
    assert trace_new == trace_old
    assert all('acquire_level' not in tel for *_, tel in new)


def test_the_other_acquire_keys_do_nothing_while_the_schedule_is_off():
    a = episode(RowFollowController(config()))
    b = episode(RowFollowController(config(acquire_k_psi=2.5, acquire_head_full_deg=8., acquire_lat_full_m=.3,
                                           acquire_e0=.6, acquire_release_m=4., acquire_release_s=5.)))
    assert a == b


# --- default off against the module of the commit before the schedule (random snapshot sequences) ---------------------
def base_module():
    """steer_control.py of BASE_COMMIT as the module closed_loop._base_steer_control (skips without git / commit)."""
    name = 'closed_loop._base_steer_control'
    if name in sys.modules:
        return sys.modules[name]
    try:
        out = subprocess.run(['git', '-c', 'core.autocrlf=false', 'show',
                              BASE_COMMIT + ':sim/ubts/closed_loop/steer_control.py'],
                             cwd=REPO, capture_output=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as exc:
        pytest.skip('git not available: %s' % exc)
    if out.returncode:
        pytest.skip('base commit not available (shallow clone or a package copy)')
    source = out.stdout
    assert b'acquire_lookahead_m' not in source                # the law before the schedule
    spec = importlib.util.spec_from_loader(name, loader=None)
    module = importlib.util.module_from_spec(spec)
    module.__package__ = 'closed_loop'                         # its relative import of actuator_prior
    sys.modules[name] = module                                 # the dataclass decorator looks the module up
    try:
        exec(compile(source, 'BASE_COMMIT:sim/ubts/closed_loop/steer_control.py', 'exec'), module.__dict__)
    except BaseException:
        sys.modules.pop(name, None)
        raise
    return module


def random_law(rng):
    base = rng.choice((.8, 1., 1.5, 2.5))
    return dict(speed_table=TABLE, wheelbase_m=rng.choice((WHEELBASE, .76)), lookahead_base_m=base,
                lookahead_max_m=base + rng.choice((0., .5, 1.5)), lookahead_per_speed_s=rng.choice((0., 1.25, 2.)),
                k_d=rng.choice((.5, 1., 2.)), k_psi=rng.choice((0., 1., 2., 3.)), k_r=rng.choice((0., 0., .5)),
                trim_gain_rad_per_m_s=rng.choice((0., .05, .2)), trim_limit_deg=rng.choice((0., 3., 5.)),
                steer_filter_s=rng.choice((0., .25)), speed_window_s=rng.choice((0., 0., 1.5)),
                speed_prior_floor=rng.choice((0., 0., .5)), overspeed_confirm_s=rng.choice((0., .3)))


def random_acquire(rng):
    """In-range values of every acquire key but acquire_lookahead_m (the schedule stays off)."""
    return dict(acquire_k_psi=rng.uniform(0., 3.), acquire_head_full_deg=rng.uniform(.5, 20.),
                acquire_lat_full_m=rng.uniform(.02, 1.), acquire_e0=rng.uniform(0., .9),
                acquire_release_m=rng.uniform(0., 10.), acquire_release_s=rng.uniform(0., 30.))


def random_snapshots(rng, ticks):
    """A fixed random snapshot sequence (open loop: both controllers see the same): corridor drop-outs, NaN / None
    errors, a distance that is missing, NaN, backwards, jumping or stalled, stale scans, a row end, obstacles."""
    y, h, dist, v = rng.uniform(-.6, .6), math.radians(rng.uniform(-25., 25.)), rng.uniform(0., 30.), 0.
    out = []
    for k in range(ticks):
        v = min(.45, v + .01) if k > 20 else 0.
        h += rng.gauss(0., .01) - .02 * h
        y += v * math.sin(h) * .05
        r = rng.random()
        if r < .03:
            d = None
        elif r < .05:
            d = float('nan')
        elif r < .07:
            d = dist - rng.uniform(0., 2.)
        elif r < .09:
            dist += rng.uniform(0., 5.)
            d = dist
        elif r < .20:
            d = dist
        else:
            dist += v * .05
            d = dist
        out.append(dict(lidar_age_s=.08 + .05 * (k % 2) + (.6 if rng.random() < .01 else 0.), imu_age_s=.02,
                        scan_count=10 + k // 2, speed=.5 * v if rng.random() > .02 else float('nan'), still=v < .02,
                        still_s=2. if v < .02 else 0., corridor_valid=rng.random() > .04,
                        corridor_reason=rng.choice(('tracked_full_candidate', 'one_side_left')), corridor_age_s=.1,
                        heading_error=h if rng.random() > .01 else float('nan'),
                        lateral_offset=y if rng.random() > .01 else None,
                        row_end_ahead_m=(60. - dist) if rng.random() > .5 else None,
                        front_clearance_m=rng.choice((math.inf, 5., 20.)), yaw_rate=rng.gauss(0., .05),
                        steer_command_mrad=0, steer_measured_mrad=rng.gauss(0., 5.), distance_m=d,
                        actuator_prior=dict(predicting=rng.random() < .02, fresh=True, speed_m_s=.3)))
    return out


def run_module(module, values, seq):
    ctl = module.RowFollowController(module.SteerFollowConfig(**values))
    rows = []
    for k, s in enumerate(seq):
        c = ctl.step(k * .05, dict(s))
        rows.append((repr(c), json.dumps(ctl.telemetry(), default=repr), repr(ctl.trim), ctl.current_phase(),
                     json.dumps(ctl.phase_events), repr(ctl.counts)))
    return rows


def test_default_off_equals_the_base_commit_on_random_snapshot_sequences():
    """acquire_lookahead_m 0 with any in-range value of the other acquire keys: command, telemetry bytes, trim, phase,
    phase events and counts equal the module of BASE_COMMIT at every tick."""
    base = base_module()
    rng = random.Random(20261128)
    driving = 0
    for number in range(60):
        law = random_law(rng)
        extra = random_acquire(rng) if number % 2 else {}
        seq = random_snapshots(rng, 300)
        old, new = run_module(base, law, seq), run_module(SC, dict(law, **extra), seq)
        for k, (a, b) in enumerate(zip(old, new)):
            assert a == b, (number, k, extra)
        driving += sum(1 for row in new if "state='FOLLOW'" in row[0] and 'throttle=0,' not in row[0])
    assert driving > 6000                 # the sequences really drive (not only ALIGN and holds)


# --- the level --------------------------------------------------------------------------------------------------------
def snap(**changes):
    values = dict(lidar_age_s=.08, imu_age_s=.02, scan_count=10, speed=0., still=True, still_s=2.,
                  corridor_valid=True, corridor_reason='tracked_full_candidate', corridor_age_s=.1, heading_error=0.,
                  lateral_offset=0., row_end_ahead_m=None, front_clearance_m=math.inf, yaw_rate=0.,
                  steer_command_mrad=0, steer_measured_mrad=0., distance_m=0.)
    values.update(changes)
    return values


def test_level_rises_at_once_and_falls_over_the_release_distance():
    ctl = RowFollowController(config(acquire_lookahead_m=1., acquire_k_psi=2.))      # acquire_release_s 0
    assert ctl._acquire_level(0., math.radians(-6.), 0.) == 1.               # |psi| 6 deg > 3 deg: full
    assert ctl._acquire_level(0., 0., .3) == pytest.approx(.8)               # centred: falls 0.3 m / 1.5 m
    assert ctl._acquire_level(0., 0., .3) == pytest.approx(.8)               # no distance gained: holds
    assert ctl._acquire_level(0., 0., None) == pytest.approx(.8)             # no distance at all: holds
    assert ctl._acquire_level(.2, 0., .45) == 1.                             # |d| 0.2 m > 0.10 m: back to full
    assert ctl._acquire_level(0., 0., 3.) == 0.                              # released
    mid = RowFollowController(config(acquire_lookahead_m=1.))                # e = 0.5 x the scale: a = (0.5-0.33)/0.67
    assert mid._acquire_level(.05, 0., 0.) == pytest.approx((.5 - .33) / .67)
    assert mid._acquire_level(0., math.radians(.9), 0.) == pytest.approx(.17 / .67)   # the first value is held
    quick = RowFollowController(config(acquire_lookahead_m=1., acquire_release_m=0.))
    quick._acquire_level(0., math.radians(-6.), 0.)
    assert quick._acquire_level(0., 0., 0.) == 0.                            # release 0: at once
    quick._acquire_level(0., math.radians(-6.), None)
    assert quick._acquire_level(0., 0., None) == 0.                          # ... also without any distance


def test_a_stalled_distance_holds_the_level_and_the_time_floor_releases_it():
    hold = RowFollowController(config(**FINAL))                              # acquire_release_s 0 (default)
    timed = RowFollowController(config(**dict(FINAL, acquire_release_s=2.)))
    for ctl in (hold, timed):
        assert ctl._acquire_level(0., math.radians(6.), 10., .05) == 1.
    held = [hold._acquire_level(0., 0., 10., .05) for _ in range(60)]        # centred, the distance stalls at 10 m
    released = [timed._acquire_level(0., 0., 10., .05) for _ in range(60)]
    assert held == [1.] * 60                                                  # no time floor: held for the whole stall
    assert released[19] == pytest.approx(.5)                                  # 20 x 0.05 s / 2 s
    assert released[39] == pytest.approx(0., abs=1e-9) and released[-1] == 0.
    assert timed._acquire_level(0., math.radians(6.), 10., .05) == 1.         # the attack is still at once
    blind = RowFollowController(config(**dict(FINAL, acquire_release_s=2.)))
    blind._acquire_level(0., math.radians(6.), None, 0.)
    assert blind._acquire_level(0., 0., None, .5) == pytest.approx(.75)      # no distance at all: the time floor
    floor = RowFollowController(config(**dict(FINAL, acquire_release_s=10.)))
    floor._acquire_level(0., math.radians(6.), 0., 0.)
    assert floor._acquire_level(0., 0., .3, .05) == pytest.approx(.8)        # distance faster than the floor: 0.3/1.5
    assert floor._acquire_level(0., 0., .3, .05) == pytest.approx(.795)      # stalled: 0.05 s / 10 s
    assert floor._acquire_level(0., 0., .3, 0.) == pytest.approx(.795)       # dt 0: no time
    assert floor._acquire_level(0., 0., .3, float('nan')) == pytest.approx(.795)
    assert floor._acquire_level(0., math.radians(1.5), .3, .05) == pytest.approx(.79)   # down to max(wanted, ...)


def test_toy_loop_stall_pins_the_level_without_the_time_floor():
    """The review case in the toy loop: the estimator distance stalls from 8 to 18 m of true travel and one corridor
    heading sample is 4 deg wrong at 9 m. Without the time floor the level stays 1 (L_d 1.0) to the end of the stall;
    with acquire_release_s 8 it is back to 0 within 8 s (2.4 m at 0.3 m/s). The settle before the stall is unchanged."""
    def levels(out, trace, lo, hi):
        return [tel['acquire_level'] for (*_, tel), (d, _, _) in zip(out, trace) if lo <= d < hi]

    out_h, trace_h = episode(RowFollowController(config(**FINAL)), ticks=1300, stall=(8., 18.), glitch_m=9.)
    out_t, trace_t = episode(RowFollowController(config(**dict(FINAL, acquire_release_s=8.))), ticks=1300,
                             stall=(8., 18.), glitch_m=9.)
    assert trace_h[-1][0] > 18.5 and trace_t[-1][0] > 18.5
    held, timed = levels(out_h, trace_h, 9.5, 18.), levels(out_t, trace_t, 12., 18.)
    assert held and min(held) == 1.
    assert timed and max(timed) == 0.
    assert levels(out_t, trace_t, 9.1, 9.5) and min(levels(out_t, trace_t, 9.1, 9.5)) > .75  # it decays, no jump
    s_h, s_t = settle(trace_h), settle(trace_t)
    assert s_h is not None and s_t is not None and abs(s_h - s_t) < .3


def test_level_in_align():
    """ALIGN (standstill): the level acts on the standstill target; there is no distance at standstill, so only the
    time floor lowers it once the error is gone."""
    far = dict(steer_command_mrad=0, steer_measured_mrad=-300.)               # the steering never reports aligned
    for release_s, after in ((0., 1.), (2., .5)):
        ctl = RowFollowController(config(**dict(FINAL, acquire_release_s=release_s)))
        ctl.step(0., snap(heading_error=math.radians(6.), **far))
        tel = ctl.telemetry()
        assert ctl.current_phase() == 'ALIGN' and tel['phase'] == 'ALIGN'
        assert tel['acquire_level'] == 1. and tel['lookahead_m'] == 1.
        for k in range(1, 21):                                                # centred, standstill, distance 0
            command = ctl.step(k * .05, snap(**far))
            assert command.throttle == 0
        tel = ctl.telemetry()
        assert ctl.current_phase() == 'ALIGN'
        assert tel['acquire_level'] == pytest.approx(after)
        assert tel['lookahead_m'] == pytest.approx(1.5 + (1. - 1.5) * after)


# --- the steering target ----------------------------------------------------------------------------------------------
def law(lateral, heading, lookahead, k_psi, wheelbase=WHEELBASE):
    y = -lateral + k_psi * lookahead * math.sin(heading)
    return math.atan(wheelbase * 2. * y / lookahead ** 2) * 1000.


def test_full_level_uses_the_acquire_lookahead_and_gain():
    cfg = config(trim_gain_rad_per_m_s=0., lookahead_base_m=2.5, lookahead_max_m=4., acquire_lookahead_m=1.,
                 acquire_k_psi=2.)
    ctl = RowFollowController(cfg)
    target, detail = ctl._steer_target(snap(lateral_offset=.05, heading_error=math.radians(4.)), .4, .05, False)
    assert detail['acquire_level'] == 1. and detail['lookahead_m'] == 1.
    assert target == pytest.approx(min(209.44, law(.05, math.radians(4.), 1., 2.)), abs=1e-6)
    calm = RowFollowController(cfg)                                          # small error: a = 0, the speed law
    target, detail = calm._steer_target(snap(lateral_offset=.01, heading_error=math.radians(.5)), .4, .05, False)
    assert detail['acquire_level'] == 0. and detail['lookahead_m'] == 3.
    assert target == pytest.approx(law(.01, math.radians(.5), 3., 1.), abs=1e-9)


def test_acquire_k_psi_never_lowers_k_psi():
    """Effective heading gain at a = 1: max(acquire_k_psi, k_psi). A value below k_psi (the default 1 with k_psi 2 on
    the screen) keeps k_psi; a value above raises it."""
    base = dict(trim_gain_rad_per_m_s=0., lookahead_base_m=1.5, lookahead_max_m=1.5, k_psi=2., acquire_lookahead_m=1.)
    s = snap(heading_error=math.radians(3.5))                                # e = 3.5 / 3 > 1: a = 1
    for acquire_k_psi, gain in ((0., 2.), (1., 2.), (2., 2.), (2.5, 2.5)):
        ctl = RowFollowController(config(**dict(base, acquire_k_psi=acquire_k_psi)))
        target, detail = ctl._steer_target(s, .4, .05, False)
        assert detail['acquire_level'] == 1. and detail['lookahead_m'] == 1.
        assert abs(target) < math.radians(12.) * 1000.                       # below the limit: the gain shows
        assert target == pytest.approx(law(0., math.radians(3.5), 1., gain), abs=1e-9)
    only = dict(FINAL)
    only.pop('acquire_k_psi')                     # the operator sets acquire_lookahead_m only (acquire_k_psi 1 < 2)
    assert episode(RowFollowController(config(**only)), ticks=800) == episode(RowFollowController(config(**FINAL)),
                                                                                ticks=800)


def test_schedule_settles_the_toy_loop_sooner_and_stays_inside_the_limit():
    """In the toy loop (not the SIM) the car's 2.5 / 4.0 settings weave (about 10 m between heading peaks) and settle
    late; the schedule (1.0 m / k_psi 2 while the error is large, 1.5 m / k_psi 2 when calm) settles sooner and never
    asks for more than the follow limit."""
    base = config(lookahead_base_m=2.5, lookahead_max_m=4.)
    sched = config(lookahead_base_m=1.5, lookahead_max_m=1.5, k_psi=2., acquire_lookahead_m=1., acquire_k_psi=2.)
    out_b, trace_b = episode(RowFollowController(base), ticks=800)
    out_s, trace_s = episode(RowFollowController(sched), ticks=800)
    s_b, s_s = settle(trace_b), settle(trace_s)
    assert s_s is not None and (s_b is None or s_s < s_b - 1.)
    assert max(abs(c[3]) for c in out_s if c[3] is not None) <= round(math.radians(12.) * 1000.) + 1
    assert any(tel.get('acquire_level') == 1. for *_, tel in out_s)
    assert any(tel.get('acquire_level') == 0. for *_, tel in out_s[-100:])


# --- values -----------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize('bad', [dict(acquire_lookahead_m=-1.), dict(acquire_lookahead_m=6.),
                                 dict(acquire_lookahead_m=.05), dict(acquire_lookahead_m=.5),
                                 dict(acquire_lookahead_m=.79), dict(acquire_lookahead_m=float('nan')),
                                 dict(acquire_k_psi=4.), dict(acquire_head_full_deg=0.), dict(acquire_lat_full_m=0.),
                                 dict(acquire_e0=1.), dict(acquire_release_m=-.1), dict(acquire_e0=float('nan')),
                                 dict(acquire_release_s=-.1), dict(acquire_release_s=30.5),
                                 dict(acquire_release_s=float('nan')), dict(acquire_release_s=float('inf'))])
def test_bad_values_are_refused(bad):
    with pytest.raises(ValueError):
        config(**bad)


@pytest.mark.parametrize('good', [dict(acquire_lookahead_m=0.), dict(acquire_lookahead_m=SC.ACQUIRE_LOOKAHEAD_MIN_M),
                                  dict(acquire_lookahead_m=5.), dict(acquire_release_s=0.),
                                  dict(acquire_release_s=30.), dict(acquire_k_psi=0., k_psi=3.)])
def test_edge_values_are_accepted(good):
    config(**good)


def test_field_tuning_has_the_keys_in_the_advanced_group():
    T = tuning()
    cfg = SteerFollowConfig()
    for name in ACQUIRE_KEYS:
        key = T.BY_NAME[name]
        assert key.group == 'advanced' and key.target == ('controller', name)
        assert key.default == getattr(cfg, name)
    assert T.BY_NAME['acquire_lookahead_m'].low == 0.
    assert (T.BY_NAME['acquire_release_s'].low, T.BY_NAME['acquire_release_s'].high) == (0., 30.)
    assert SC.ACQUIRE_LOOKAHEAD_MIN_M == T.BY_NAME['lookahead_base_m'].low


def test_field_tuning_refuses_a_short_acquire_lookahead_and_a_long_release_time():
    T = tuning()
    for bad in (.05, .3, .79):
        with pytest.raises(T.TuningError) as info:
            T.resolve({'acquire_lookahead_m': bad})
        assert any(p.startswith('acquire_lookahead_m: 0 (off) or at least 0.8') for p in info.value.problems)
    for bad in (-.1, 30.5):
        with pytest.raises(T.TuningError) as info:
            T.resolve({'acquire_release_s': bad})
        assert info.value.problems[0].startswith('acquire_release_s')
    for good in (0., .8, 3.):                     # what the file takes, the controller takes
        fields = T.controller_fields(T.resolve({'acquire_lookahead_m': good, 'acquire_release_s': 8.}))
        fields['speed_table'] = tuple(tuple(point) for point in fields['speed_table'])
        cfg = SteerFollowConfig(**fields)
        assert (cfg.acquire_lookahead_m, cfg.acquire_release_s) == (good, 8.)


def test_package_default_file_lists_every_key():
    """Every key is written in the package default file (the file an operator copies; precedent overspeed_confirm_s),
    with its default value, in the file's canonical form (field_tuning.dumps)."""
    T = tuning()
    with open(T.PACKAGE_FILE, 'rb') as fh:
        raw = fh.read()
    data = json.loads(raw.decode('utf-8'))
    for group in T.GROUPS:
        assert sorted(data['values'][group]) == sorted(k.name for k in T.KEYS if k.group == group), group
    for name in ACQUIRE_KEYS:
        assert data['values']['advanced'][name] == T.BY_NAME[name].default
    f = T.load()
    assert raw == T.dumps(f.values, preset=f.preset, note=f.note, presets=f.presets).encode('utf-8')
