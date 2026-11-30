"""Row-following controller of the front-wheel-steering vehicle (P8; design v1 6.2-6.4, design v2 V2-4 / V2-5).

One row: align at standstill, follow the inter-row centre line, stop at the row end. No turn, no next row.

Input: ONLY the estimator snapshot the executor's Runner hands the controller slot and the controller's own clock t
(seconds since the resume). Read keys: lidar_age_s, imu_age_s, scan_count, speed (and distance_m with speed_window_s > 0
or acquire_lookahead_m > 0, the estimator's LiDAR path distance), still / still_s, corridor_valid,
corridor_reason, corridor_age_s, heading_error, lateral_offset, row_end_ahead_m, front_clearance_m, odom_valid, the
estimator's actuator prior block (actuator_prior: only its 'predicting' flag), the map age hook (map_age_s, absent until
PC-07) and the steering fields of the front_steer Runner (steer_command_mrad, steer_measured_mrad). No plant, world or
truth value, no GNSS, no duty-derived distance (A13 role 'decision').

Output: SteerCommand(state, reason, throttle, steer_mrad) as the Runner expects (left / right repeat the throttle):
  'FOLLOW'          driving state. Phase ALIGN: throttle 0, the steering moves to the first target at standstill
                    (design 6.5 start alignment). Phase FOLLOW / APPROACH_END: throttle > 0.
  'STOP_REQUESTED'  throttle 0, steering held (steer_mrad None), pending ('hold', reason); then
  'HOLD'            reason, once the snapshot shows stillness for still_confirm_s. Stale input is a HOLD at once
                    (stale_lidar / stale_imu: the Runner's recoverable holds).
Hold reasons: row_end, obstacle_ahead, corridor_not_acquired, corridor_lost, speed_cap_below_min, overspeed, stale_lidar,
stale_imu. RECOVERABLE (SteerCommand.recoverable True): speed_cap_below_min, overspeed, stale_lidar, stale_imu - the
Runner pauses the run (a new go / press resumes it, design v2 V2-4 items 5-6); every other hold ends the run.

Steering (design 6.2 with the two gains of V2-5): lookahead L_d = clamp(base + per_speed x v, base, max); lookahead
point y_L = -k_d x lateral_offset + k_psi x L_d x sin(heading_error); curvature 2 y_L / L_d^2; steering angle
atan(wheelbase x curvature) + trim. The trim is a slow, bounded integral of y_L (a steering zero offset, a side pull).
The target is limited to steer_follow_limit_deg, low-pass filtered and slew limited to rate_margin x the executor
guard's slew limit, inside limit_margin x the equivalent soft limit. The yaw-rate inner loop gain k_r is a hook (0).
Acquisition schedule (acquire_lookahead_m, 2026-11-28 corridor centring study; 0 = off, bit-identical): with > 0 an
acquisition level a in [0, 1] = clip((e - acquire_e0) / (1 - acquire_e0)), e = max(|heading_error| /
acquire_head_full_deg, |lateral_offset| / acquire_lat_full_m), rises at once and falls by at most
max(estimator distance_m gained / acquire_release_m, dt / acquire_release_s) per steering target (acquire_release_m 0:
at once; acquire_release_s 0 = no time floor, so with a stalled, missing or falling distance the level holds);
L_d -> L_d + (acquire_lookahead_m - L_d) a and k_psi -> k_psi + (max(acquire_k_psi, k_psi) - k_psi) a (the trim, limit,
shaping and speed laws are unchanged and act on the scheduled target). acquire_lookahead_m is 0 or at least
ACQUIRE_LOOKAHEAD_MIN_M (the field floor of lookahead_base_m); acquire_k_psi below k_psi has no effect (the schedule
never lowers the gain). A short
look-ahead and a high heading gain while far from the centre line, the calmer setting near it (11/19 corridor SIM,
placeholder-based: acquire 1.0 m / k_psi 2, calm 1.5 m / k_psi 2). In ALIGN it acts on the standstill target too (no
distance at standstill: only the time floor lowers the level there). The time floor (2026-11-28 code review) bounds how
long one large error sample keeps the short look-ahead while the estimator distance stalls; it reads the controller
clock only, never a duty-derived distance.

Speed (V2-4, PC-10): v_ref = min of the caps below; duty = table^-1(v_ref / speed_scale) + PI(v_ref - LiDAR speed),
slewed; the duty never rises while the LiDAR speed is above v_ref (S1c: a table that is too low for the vehicle
kept the start ramp rising past the target, true speed 0.54 m/s with the vehicle 1.3 x the table). The binding cap's name is the limit reason (telemetry 'cap'; every cap's value in 'caps').
  cruise     cruise_speed_m_s inside [min_speed_m_s, max_speed_m_s] (the field tuning 'target speed')
  scan       d_scan / T_scan       T_scan: p90 of the scan stamp spacing over timing_window_s
  blind      d_blind / tau_loop    tau_loop: p90 of the scan age at its first tick + loop_fixed_s + the p90 of the
                                   controller step spacing beyond one 20 Hz tick (late or missed ticks: computation)
  map        d_map / A_map         hook (off): the local grid age of PC-07, only with a grid fusion gain > 0
  stop       the largest speed whose stopping distance + front_margin_m fits the front clearance
  curvature  sqrt(lateral_accel_max / |curvature of the steering target|)
  lateral    slower with a large lateral offset
  steer      slower with a large steering demand: from steer_slow_start of steer_follow_limit_deg to the limit
  quality    min speed while the corridor is one-sided, its last update is older than corridor_weak_age_s or the
             estimator predicts on the actuator prior (snapshot actuator_prior 'predicting')
  fresh      min speed while the newest scan is older than fresh_slow_age_s (before the stale stop)
  end        approach_speed_m_s inside approach_window_m (+ the stopping distance) of the stop point
A reference below min_speed_m_s stops the run (speed_cap_below_min): no creeping inside the drive deadband.
Overspeed (V2-4 item 6): a LiDAR speed above max_speed_m_s + overspeed_margin_m_s sets the duty to the table duty of the
minimum speed; for longer than overspeed_s it stops the run (overspeed, a pause).
overspeed_confirm_s (2026-11-20, 0 = off: the cut on the first tick above the line, bit-identical): with > 0 the duty cut
waits until the speed has stayed above the line for overspeed_confirm_s (< overspeed_s); until then the speed PI runs
(it never raises the duty while faster than the reference and lowers it at duty_fall_pct_s). The stop after overspeed_s,
counted from the first tick above the line, is unchanged. Measured cause (2026-11-18/19 corridor tick logs, 5 of 13
runs): a one-scan jump of the LiDAR speed when the along-track ICP match caught up (0.396 -> 0.650 -> 0.422 m/s while the
path distance gave 0.29 m/s) cut the duty 36 -> 16 % at once and the car stood 2-3 s while the duty rose at
duty_rise_pct_s. It relaxes a locked rule by at most overspeed_confirm_s: opt-in, for the operator to decide.
Speed input (speed_window_s, 2026-11-19 corridor field data; 0 = off, the LiDAR speed alone, bit-identical): the
estimator's LiDAR speed is the median of its last five per-scan ICP steps; in a uniform corridor (parallel walls, the end
beyond the ICP range) the along-track match sticks near its seed and catches up in 60-150 mm jumps, so that median read
about 0.5 x the true speed (measured: pooled 0.173 vs 0.337 m/s from the front-wall closing speed) while the path distance
stayed within 2-6 %. With speed_window_s > 0 every use of the speed here (the speed PI and its no-rise rule, the
overspeed rule, the row-end stopping distance, the lookahead) takes max(LiDAR speed, path rate), path rate = the
estimator's distance_m gained over the last speed_window_s (needs 0.8 x the window of samples). The max never reads a
lower speed than the LiDAR speed alone: the duty is never higher, the overspeed rule and the stopping distance never laxer.
speed_prior_floor (0 = off): the same max also takes speed_prior_floor x the actuator prior's speed (the duty -> speed
table at the APPLIED duty x the speed scale, snapshot actuator_prior speed_m_s, only while its status is fresh). For a
corridor where the LiDAR distance stalls too (the SIM's featureless W0 corridors: 2-5 m of 21.5 m) it bounds the duty
by the table. It reads a duty-derived speed in the decision path (design rule A13 lists only the prior's 'predicting'
flag as a controller input): opt-in, for the operator to decide; it can only lower the duty.
Row end (v1 6.4): the stop point is end_stop_offset_m before the estimator's row end (the front bumper at the last
trunk line); zero throttle when the remaining distance is within the stopping distance of the current speed.

Hooks that are OFF in this version (clearly separate): the local grid age cap (map_age_s None -> no map cap), a GNSS
geofence. Every number is a placeholder (자리값) until the steered
vehicle is measured; results with it are placeholder-based SIM results, not field performance. Standard library only.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, fields
import math

from .actuator_prior import DEFAULT_SPEED_TABLE, SpeedTable

DRIVING_STATES = ('FOLLOW',)
HOLD_REASONS = ('row_end', 'obstacle_ahead', 'corridor_not_acquired', 'corridor_lost', 'speed_cap_below_min',
                'overspeed', 'stale_lidar', 'stale_imu')
RECOVERABLE_HOLDS = ('speed_cap_below_min', 'overspeed', 'stale_lidar', 'stale_imu')
PHASES = ('ALIGN', 'FOLLOW', 'APPROACH_END', 'STOP', 'STOPPED')
CAPS = ('cruise', 'scan', 'blind', 'map', 'stop', 'curvature', 'lateral', 'steer', 'quality', 'fresh', 'end')
NOMINAL_TICK_S = .05                # the executor's 20 Hz tick
KIND = 'row_follow'
ACQUIRE_LOOKAHEAD_MIN_M = .8        # acquire_lookahead_m: 0 (off) or >= this (field_tuning lookahead_base_m floor)


@dataclass(frozen=True)
class SteerCommand:
    state: str
    reason: str
    throttle: int
    steer_mrad: object        # int mrad, or None: keep the held steering
    recoverable: bool = False  # HOLD only: True = the Runner pauses the run (RECOVERABLE_HOLDS), False = the run ends

    @property
    def left(self):
        return self.throttle

    @property
    def right(self):
        return self.throttle


@dataclass(frozen=True)
class SteerFollowConfig:
    # --- from the executor configuration (make_factory fills them; never above the executor guard) -----------------
    rate_deg_s: float = 24.
    rate_standstill_deg_s: float = 12.
    limit_left_mrad: float = 409.
    limit_right_mrad: float = 409.
    lidar_max_age_s: float = .45
    imu_max_age_s: float = .40
    duty_cap_pct: int = 75
    # --- steering (placeholders) -----------------------------------------------------------------------------------
    rate_margin: float = .75
    limit_margin: float = .90
    wheelbase_m: float = .76
    lookahead_base_m: float = 1.5
    lookahead_per_speed_s: float = 1.25
    lookahead_max_m: float = 3.
    k_d: float = 1.
    k_psi: float = 1.
    k_r: float = 0.                  # yaw-rate inner loop (hook, off)
    trim_gain_rad_per_m_s: float = .05
    trim_limit_deg: float = 3.
    steer_follow_limit_deg: float = 12.
    steer_filter_s: float = .25
    # acquisition schedule (opt-in, centre_study_1127; 0 = off, the law above unchanged): while the error is large the
    # look-ahead and the heading gain move toward these values (acquisition level a in [0, 1], fast attack, released
    # over acquire_release_m of estimator distance, optionally also over acquire_release_s of time); the 11/19
    # corridor SIM (자리값 기반) settled faster with it
    acquire_lookahead_m: float = 0.      # 0 = off; else >= ACQUIRE_LOOKAHEAD_MIN_M: look-ahead at a = 1 [m]
    acquire_k_psi: float = 1.            # heading gain at a = 1; never below k_psi (a smaller value has no effect)
    acquire_head_full_deg: float = 3.    # a = 1 from this heading error ...
    acquire_lat_full_m: float = .10      # ... or from this lateral offset (whichever is larger relative to its scale)
    acquire_e0: float = .33              # a = 0 below this fraction of both scales
    acquire_release_m: float = 1.5       # a falls by at most 1 per this estimator distance (0: at once)
    acquire_release_s: float = 0.        # > 0: ... and by at least 1 per this time (time floor; 0 = off) [s]
    align_tol_deg: float = 1.
    align_timeout_s: float = 4.
    # --- speed (placeholders) ----------------------------------------------------------------------------------------
    cruise_speed_m_s: float = .40
    min_speed_m_s: float = .20
    max_speed_m_s: float = .50
    approach_speed_m_s: float = .20
    approach_window_m: float = 1.5
    end_stop_offset_m: float = .61
    d_scan_m: float = .05
    d_blind_m: float = .15
    loop_fixed_s: float = .24        # tick wait 0.05 + step 0.06 + send wait 0.10 + link 0.03 (TIMING_BASELINE 8.1)
    timing_window_s: float = 2.
    front_margin_m: float = .35
    stop_onset_s: float = .25
    stop_decel_m_s2: float = 1.07
    lateral_slow_start_m: float = .15
    lateral_slow_full_m: float = .40
    corridor_weak_age_s: float = .6
    lateral_accel_max_m_s2: float = .3   # curvature cap (design v2 V2-4 v_curv)
    steer_slow_start: float = .8         # steering demand cap: from this fraction of steer_follow_limit_deg ...
    fresh_slow_age_s: float = .30        # newest scan older than this: min speed (stale stop at lidar_max_age_s)
    d_map_m: float = .20                 # map cap hook (only with a map age in the snapshot: PC-07, off)
    overspeed_margin_m_s: float = .05    # locked: LiDAR speed above max_speed + this ...
    overspeed_s: float = 1.              # ... for longer than this: stop (overspeed)
    overspeed_confirm_s: float = 0.      # > 0: the duty cut waits until the overspeed lasted this long (docstring)
    speed_table: tuple = DEFAULT_SPEED_TABLE
    speed_scale: float = 1.
    speed_kp_pct_s_per_m: float = 30.
    speed_ki_pct_per_m: float = 15.
    speed_integral_limit_pct: float = 15.
    duty_rise_pct_s: float = 5.
    duty_fall_pct_s: float = 15.
    duty_max_pct: int = 70
    speed_window_s: float = 0.           # > 0: speed input max(LiDAR speed, path rate over this window) (docstring)
    speed_prior_floor: float = 0.        # > 0: ... and max(..., this x the actuator prior speed) (docstring, opt-in)
    # --- holds ---------------------------------------------------------------------------------------------------------
    acquire_timeout_s: float = 6.
    corridor_lost_s: float = 1.
    still_confirm_s: float = .4

    def __post_init__(self):
        SpeedTable(self.speed_table)
        numbers = [getattr(self, f.name) for f in fields(self) if f.name != 'speed_table']
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in numbers):
            raise ValueError('steer_follow_invalid: every value must be a finite number')
        if not 0. < self.min_speed_m_s <= self.cruise_speed_m_s <= self.max_speed_m_s:
            raise ValueError('steer_follow_invalid: need 0 < min_speed <= cruise_speed <= max_speed')
        if not self.min_speed_m_s <= self.approach_speed_m_s <= self.max_speed_m_s:
            raise ValueError('steer_follow_invalid: approach_speed must be inside [min_speed, max_speed]')
        if not 0. < self.lookahead_base_m <= self.lookahead_max_m:
            raise ValueError('steer_follow_invalid: need 0 < lookahead_base <= lookahead_max')
        if not (0. < self.rate_margin <= 1. and 0. < self.limit_margin <= 1.):
            raise ValueError('steer_follow_invalid: rate_margin and limit_margin must be in (0, 1]')
        limit = math.degrees(self.limit_margin * min(self.limit_left_mrad, self.limit_right_mrad) / 1000.)
        if not 0. < self.steer_follow_limit_deg <= limit + 1e-9:
            raise ValueError('steer_follow_invalid: steer_follow_limit_deg must be inside the soft limit x limit_margin')
        if not (self.rate_deg_s > 0. and 0. < self.rate_standstill_deg_s <= self.rate_deg_s and self.wheelbase_m > 0.
                and self.trim_limit_deg >= 0. and self.trim_gain_rad_per_m_s >= 0. and self.steer_filter_s >= 0.
                and self.k_d >= 0. and self.k_psi >= 0. and self.k_r >= 0.):
            raise ValueError('steer_follow_invalid: steering rates, wheelbase, gains')
        if not (self.lateral_accel_max_m_s2 > 0. and 0. < self.steer_slow_start < 1. and self.d_map_m > 0.
                and 0. < self.fresh_slow_age_s < self.lidar_max_age_s and self.overspeed_margin_m_s >= 0.
                and self.overspeed_s > 0. and 0. <= self.overspeed_confirm_s < self.overspeed_s):
            raise ValueError('steer_follow_invalid: curvature, steering demand, freshness or overspeed settings')
        if not (0. <= self.speed_window_s <= 5. and 0. <= self.speed_prior_floor <= 1.):
            raise ValueError('steer_follow_invalid: speed_window_s must be in [0, 5], speed_prior_floor in [0, 1]')
        if not ((self.acquire_lookahead_m == 0. or ACQUIRE_LOOKAHEAD_MIN_M <= self.acquire_lookahead_m <= 5.)
                and 0. <= self.acquire_k_psi <= 3. and self.acquire_head_full_deg > 0. and self.acquire_lat_full_m > 0.
                and 0. <= self.acquire_e0 < 1. and self.acquire_release_m >= 0.
                and 0. <= self.acquire_release_s <= 30.):
            raise ValueError('steer_follow_invalid: acquisition schedule (acquire_lookahead_m 0 or in [%g, 5], '
                             'acquire_k_psi in [0, 3], full-scale values > 0, acquire_e0 in [0, 1), acquire_release_m '
                             '>= 0, acquire_release_s in [0, 30])' % ACQUIRE_LOOKAHEAD_MIN_M)
        if not (self.d_scan_m > 0. and self.d_blind_m > 0. and self.loop_fixed_s >= 0. and self.timing_window_s > 0.
                and self.stop_decel_m_s2 > 0. and self.stop_onset_s >= 0. and self.front_margin_m >= 0.
                and 0. <= self.lateral_slow_start_m < self.lateral_slow_full_m and self.speed_scale > 0.
                and self.duty_rise_pct_s > 0. and self.duty_fall_pct_s > 0.
                and 0 < self.duty_max_pct <= self.duty_cap_pct <= 100):
            raise ValueError('steer_follow_invalid: speed caps, stop model or duty limits')


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _p90(samples):
    values = sorted(v for _, v in samples)
    return values[min(len(values) - 1, int(math.ceil(.9 * len(values))) - 1)]


class RowFollowController:
    """One instance per resume (the Runner builds a new controller at every press). step(t, snapshot) -> SteerCommand."""

    def __init__(self, config=None):
        self.config = cfg = config or SteerFollowConfig()
        self.table = SpeedTable(cfg.speed_table)
        self.state, self.reason = 'FOLLOW', 'start'
        self.pending = None
        self.counts = dict(stops=0, holds=0)
        self.phase_events = []
        self._phase = None
        self._telemetry = {}
        self.steer = None                # shaped steering command [mrad, float]
        self.filtered = None             # low-pass state of the steering target [mrad]
        self.trim = 0.                   # [rad]
        self.last_t = None
        self.last_throttle = 0
        self.duty = 0.                   # slewed duty [%]
        self.integral = 0.               # speed PI integral [%]
        self.drive_t0 = None
        self.align_t0 = None
        self.invalid_since = None
        self.scan_seen = None            # (scan_count, scan stamp on the controller clock)
        self.scan_spacing = deque()      # (t, T_scan sample)
        self.scan_age = deque()          # (t, scan age at its first tick)
        self.step_spacing = deque()      # (t, controller step spacing)
        self.caps = {}
        self.bound = 'cruise'
        self.over_since = None           # overspeed start (controller clock)
        self.demand = 0.                 # |raw steering target| / steer_follow_limit of the last step
        self.curvature = 0.              # curvature of the last steering target [1/m]
        self.path = deque()              # speed_window_s > 0: (t, estimator distance_m) of the last window
        self.speeds = None               # speed input on: (LiDAR speed, path rate, speed used, prior floor) of this step
        self.acquire = None              # acquire_lookahead_m > 0: acquisition level a of the last steering target
        self.acquire_distance = None     # ... and the estimator distance it was computed at

    # --- the attributes the Runner and the SIM facades read ----------------------------------------------------------
    def current_phase(self):
        return self._phase or 'ALIGN'

    def telemetry(self):
        return dict(self._telemetry)

    def _set_phase(self, t, name):
        if name != self._phase:
            self._phase = name
            self.phase_events.append([round(float(t), 3), name])

    def _command(self, state, reason, throttle, steer):
        self.state, self.reason = state, reason
        self.last_throttle = int(throttle)
        return SteerCommand(state, reason, int(throttle), steer, state == 'HOLD' and reason in RECOVERABLE_HOLDS)

    # --- stops ---------------------------------------------------------------------------------------------------------
    def _stop(self, t, s, reason):
        if self.pending is None:
            self.pending = ('hold', reason)
            self.counts['stops'] += 1
            self._set_phase(t, 'STOP')
            self.duty = self.integral = 0.
        still_s = s.get('still_s')
        if s.get('still') is True and _finite(still_s) and still_s >= self.config.still_confirm_s:
            self.counts['holds'] += 1
            self._set_phase(t, 'STOPPED')
            self._telemetry = dict(self._telemetry, phase='STOPPED', stop_reason=reason)
            return self._command('HOLD', reason, 0, None)
        self._telemetry = dict(self._telemetry, phase='STOP', stop_reason=reason)
        return self._command('STOP_REQUESTED', 'stopping_' + reason, 0, None)

    def _stale(self, s):
        cfg = self.config
        lidar, imu = s.get('lidar_age_s'), s.get('imu_age_s')
        if not _finite(lidar) or lidar > cfg.lidar_max_age_s:
            return 'stale_lidar'
        if not _finite(imu) or imu > cfg.imu_max_age_s:
            return 'stale_imu'
        return None

    # --- timing of the loop (V2-4 item 3) ------------------------------------------------------------------------------
    def _timing(self, t, s, dt=0.):
        cfg = self.config
        if dt > 0.:
            self.step_spacing.append((t, dt))
        count, age = s.get('scan_count'), s.get('lidar_age_s')
        if isinstance(count, int) and _finite(age):
            stamp = t - age
            if self.scan_seen is None:
                self.scan_seen = (count, stamp)
            elif count > self.scan_seen[0]:
                spacing = (stamp - self.scan_seen[1]) / (count - self.scan_seen[0])
                if spacing > 0.:
                    self.scan_spacing.append((t, spacing))
                self.scan_age.append((t, max(0., age)))
                self.scan_seen = (count, stamp)
        for samples in (self.scan_spacing, self.scan_age, self.step_spacing):
            while samples and t - samples[0][0] > cfg.timing_window_s:
                samples.popleft()
        t_scan = _p90(self.scan_spacing) if self.scan_spacing else .10
        late = max(0., round(_p90(self.step_spacing) - NOMINAL_TICK_S, 6)) if self.step_spacing else 0.
        tau = (_p90(self.scan_age) if self.scan_age else .10) + cfg.loop_fixed_s + late
        return t_scan, tau

    def stopping_distance(self, speed, tau=0.):
        cfg = self.config
        v = max(0., speed)
        return v * (tau + cfg.stop_onset_s) + v * v / (2. * cfg.stop_decel_m_s2)

    def _speed_reference(self, s, t_scan, tau, remaining):
        """(v_ref, name of the binding cap, every cap)."""
        cfg = self.config
        caps = dict(cruise=min(cfg.max_speed_m_s, max(cfg.min_speed_m_s, cfg.cruise_speed_m_s)),
                    scan=cfg.d_scan_m / t_scan, blind=cfg.d_blind_m / tau)
        front = s.get('front_clearance_m')
        if _finite(front):
            room = front - cfg.front_margin_m
            if room <= 0.:
                caps['stop'] = 0.
            else:                        # v (tau + onset) + v^2 / 2a = room
                lag = tau + cfg.stop_onset_s
                a = cfg.stop_decel_m_s2
                caps['stop'] = -a * lag + math.sqrt(a * a * lag * lag + 2. * a * room)
        lateral = s.get('lateral_offset')
        if s.get('corridor_valid') is True and _finite(lateral):
            excess = (abs(lateral) - cfg.lateral_slow_start_m) / (cfg.lateral_slow_full_m - cfg.lateral_slow_start_m)
            caps['lateral'] = caps['cruise'] + (cfg.min_speed_m_s - caps['cruise']) * max(0., min(1., excess))
        age = s.get('corridor_age_s')
        prior = s.get('actuator_prior')
        predicting = isinstance(prior, dict) and prior.get('predicting') is True
        weak = (s.get('corridor_valid') is not True or 'one_side' in str(s.get('corridor_reason'))
                or (_finite(age) and age > cfg.corridor_weak_age_s) or predicting)
        if weak:
            caps['quality'] = cfg.min_speed_m_s
        map_age = s.get('map_age_s')             # hook: the local grid of PC-07 (absent: no map cap)
        if _finite(map_age) and map_age > 0.:
            caps['map'] = cfg.d_map_m / map_age
        if self.curvature > 1e-9:
            caps['curvature'] = math.sqrt(cfg.lateral_accel_max_m_s2 / self.curvature)
        if self.demand > cfg.steer_slow_start:
            excess = (self.demand - cfg.steer_slow_start) / (1. - cfg.steer_slow_start)
            caps['steer'] = caps['cruise'] + (cfg.min_speed_m_s - caps['cruise']) * max(0., min(1., excess))
        lidar_age = s.get('lidar_age_s')
        if _finite(lidar_age) and lidar_age > cfg.fresh_slow_age_s:
            caps['fresh'] = cfg.min_speed_m_s
        if remaining is not None and remaining <= cfg.approach_window_m + self.stopping_distance(caps['cruise'], tau):
            caps['end'] = cfg.approach_speed_m_s
        bound = min(caps, key=lambda name: (caps[name], CAPS.index(name)))
        return caps[bound], bound, caps

    # --- steering --------------------------------------------------------------------------------------------------------
    def _steer_target(self, s, speed, dt, driving):
        """Steering target [mrad] from the corridor (None without a usable corridor)."""
        cfg = self.config
        lateral, heading = s.get('lateral_offset'), s.get('heading_error')
        if s.get('corridor_valid') is not True or not _finite(lateral) or not _finite(heading):
            return None, {}
        v = max(cfg.min_speed_m_s, speed if _finite(speed) else 0.)
        lookahead = max(cfg.lookahead_base_m, min(cfg.lookahead_max_m,
                                                 cfg.lookahead_base_m + cfg.lookahead_per_speed_s * v))
        k_psi = cfg.k_psi
        if cfg.acquire_lookahead_m > 0.:                 # acquisition schedule (opt-in)
            level = self._acquire_level(lateral, heading, s.get('distance_m'), dt)
            lookahead = lookahead + (cfg.acquire_lookahead_m - lookahead) * level
            # never below k_psi: acquire_k_psi only raises the heading gain (an unset acquire_k_psi keeps k_psi)
            k_psi = cfg.k_psi + (max(cfg.acquire_k_psi, cfg.k_psi) - cfg.k_psi) * level
        y_l = -cfg.k_d * lateral + k_psi * lookahead * math.sin(heading)
        curvature = 2. * y_l / (lookahead * lookahead)
        limit = math.radians(cfg.steer_follow_limit_deg)
        raw = math.atan(cfg.wheelbase_m * curvature)
        yaw_rate = s.get('yaw_rate')
        if cfg.k_r > 0. and _finite(yaw_rate):          # hook (off by default): yaw-rate inner loop
            raw += cfg.k_r * (v * curvature - yaw_rate) * cfg.wheelbase_m / v
        if driving and abs(raw + self.trim) < limit:    # slow bounded trim; frozen while the target is at its limit
            bound = math.radians(cfg.trim_limit_deg)
            self.trim = max(-bound, min(bound, self.trim + cfg.trim_gain_rad_per_m_s * y_l * dt))
        self.demand = abs(raw + self.trim) / limit       # steering demand (> 1: beyond the follow limit)
        self.curvature = abs(math.tan(min(limit, abs(raw + self.trim)))) / cfg.wheelbase_m
        target = max(-limit, min(limit, raw + self.trim)) * 1000.
        detail = dict(lookahead_m=round(lookahead, 3), lookahead_y_m=round(y_l, 4),
                      curvature_1_m=round(curvature, 5), trim_mrad=round(self.trim * 1000., 2),
                      lookahead_error_deg=round(math.degrees(math.atan2(y_l, lookahead)), 3))
        if cfg.acquire_lookahead_m > 0.:
            detail['acquire_level'] = round(self.acquire, 3)
        return target, detail

    def _acquire_level(self, lateral, heading, distance, dt=0.):
        """Acquisition level a in [0, 1] (acquire_lookahead_m > 0): the larger of |heading| / acquire_head_full_deg and
        |lateral| / acquire_lat_full_m, mapped from acquire_e0 .. 1 to 0 .. 1 (the wanted level). The level rises to
        the wanted level at once; otherwise it falls toward it by at most `fall` per call:
          acquire_release_m > 0   fall = estimator distance gained since the last finite distance / acquire_release_m
                                  (a missing, stalled or falling distance gains 0)
          acquire_release_m 0     fall = 1: the wanted level at once, with or without a distance
          acquire_release_s > 0   fall = max(fall, dt / acquire_release_s): a time floor (dt = this step's controller
                                  clock interval), so a stalled distance holds the level for at most acquire_release_s
        With acquire_release_m > 0 and acquire_release_s 0 (the default), a level holds while the distance does not
        advance (standstill in ALIGN, an estimator distance stall, no distance in the snapshot)."""
        cfg = self.config
        error = max(abs(math.degrees(heading)) / cfg.acquire_head_full_deg, abs(lateral) / cfg.acquire_lat_full_m)
        wanted = min(1., max(0., (error - cfg.acquire_e0) / (1. - cfg.acquire_e0)))
        distance = float(distance) if _finite(distance) else None
        gained = 0. if distance is None or self.acquire_distance is None else max(0., distance - self.acquire_distance)
        if distance is not None:
            self.acquire_distance = distance
        if self.acquire is None:
            level = wanted
        else:
            fall = gained / cfg.acquire_release_m if cfg.acquire_release_m > 0. else 1.
            if cfg.acquire_release_s > 0. and _finite(dt) and dt > 0.:
                fall = max(fall, dt / cfg.acquire_release_s)
            level = max(wanted, self.acquire - fall)
        self.acquire = level
        return level

    def _shape(self, t, target_mrad, throttle, dt):
        """Low-pass, then slew limit (moving = this or the previous throttle is not 0: the guard / MCU rule)."""
        cfg = self.config
        if self.filtered is None or cfg.steer_filter_s <= 0.:
            self.filtered = float(target_mrad)
        else:
            self.filtered += (float(target_mrad) - self.filtered) * (1. - math.exp(-dt / cfg.steer_filter_s))
        lo, hi = -cfg.limit_margin * cfg.limit_right_mrad, cfg.limit_margin * cfg.limit_left_mrad
        wanted = max(lo, min(hi, self.filtered))
        moving = throttle != 0 or self.last_throttle != 0
        rate = math.radians(cfg.rate_deg_s if moving else cfg.rate_standstill_deg_s) * 1000. * cfg.rate_margin
        step = rate * dt
        self.steer = wanted if self.steer is None else self.steer + max(-step, min(step, wanted - self.steer))
        return int(round(self.steer))

    # --- throttle --------------------------------------------------------------------------------------------------------
    def _throttle(self, v_ref, speed, dt, over=False):
        cfg = self.config
        if over:
            # overspeed (V2-4 item 6): the table duty of the minimum speed at once (no slew, the integral cleared)
            duty = self.table.duty(min(cfg.min_speed_m_s / cfg.speed_scale, self.table.points[-1][1])) or 1.
            self.duty, self.integral = max(1., min(float(cfg.duty_max_pct), duty)), 0.
            return int(round(self.duty)), duty
        feedforward = self.table.duty(min(v_ref / cfg.speed_scale, self.table.points[-1][1]))
        feedforward = cfg.duty_max_pct if feedforward is None else feedforward
        error = v_ref - (speed if _finite(speed) else 0.)
        wanted = feedforward + cfg.speed_kp_pct_s_per_m * error + self.integral
        if self.duty <= 0.:                              # start: the duty of the minimum speed, then the slew
            start = self.table.duty(min(cfg.min_speed_m_s / cfg.speed_scale, self.table.points[-1][1]))
            self.duty = min(float(cfg.duty_max_pct), start or 0.)
        else:
            step = wanted - self.duty
            if error < 0. and step > 0.:
                step = 0.               # S1c: never raise the duty while faster than the reference (start ramp, table low)
            limited = max(-cfg.duty_fall_pct_s * dt, min(cfg.duty_rise_pct_s * dt, step))
            # no wind-up while limited; a lower duty asked for while the rise is held (faster than the reference) is
            # not wind-up either
            if (limited == step or error < 0.) and 0. < self.duty + limited < cfg.duty_max_pct:
                bound = cfg.speed_integral_limit_pct
                self.integral = max(-bound, min(bound, self.integral + cfg.speed_ki_pct_per_m * error * dt))
            self.duty = max(1., min(float(cfg.duty_max_pct), self.duty + limited))
        return int(round(self.duty)), feedforward

    def _path_rate(self, t, s):
        """Path rate [m/s]: the estimator distance gained over the last speed_window_s, None without 0.8 x the window
        of samples (speed_window_s > 0 only)."""
        window = self.config.speed_window_s
        distance = s.get('distance_m')
        if _finite(distance):
            self.path.append((t, float(distance)))
        while len(self.path) > 1 and t - self.path[1][0] >= window:
            self.path.popleft()
        if len(self.path) < 2:
            return None
        (t0, d0), (t1, d1) = self.path[0], self.path[-1]
        if t1 - t0 < .8 * window:
            return None
        return max(0., (d1 - d0) / (t1 - t0))

    # --- step ----------------------------------------------------------------------------------------------------------
    def step(self, t, s):
        t = float(t)
        cfg = self.config
        dt = 0. if self.last_t is None else max(0., t - self.last_t)
        self.last_t = t
        if self.steer is None:
            held = s.get('steer_command_mrad')
            held = s.get('steer_measured_mrad') if held is None else held
            self.steer = float(held) if _finite(held) else 0.
            self.filtered = self.steer
        if self.pending is not None:
            return self._stop(t, s, self.pending[1])
        stale = self._stale(s)
        if stale is not None:
            self.counts['holds'] += 1
            self._telemetry = dict(self._telemetry, phase='STOPPED', stop_reason=stale)
            return self._command('HOLD', stale, 0, None)
        t_scan, tau = self._timing(t, s, dt if self.drive_t0 is not None else 0.)
        speed = s.get('speed')
        speed = float(speed) if _finite(speed) else 0.
        if cfg.speed_window_s > 0. or cfg.speed_prior_floor > 0.:
            # speed input (docstring): never below the LiDAR speed
            rate = self._path_rate(t, s) if cfg.speed_window_s > 0. else None
            lidar = speed
            speed = lidar if rate is None else max(lidar, rate)
            prior = s.get('actuator_prior')
            floor = None
            if cfg.speed_prior_floor > 0. and isinstance(prior, dict) and prior.get('fresh') is True:
                table = prior.get('speed_m_s')
                if _finite(table) and table > 0.:
                    floor = cfg.speed_prior_floor * float(table)
                    speed = max(speed, floor)
            self.speeds = (lidar, rate, speed, floor)
        valid = s.get('corridor_valid') is True
        if self.drive_t0 is None:
            return self._align(t, s, dt, valid)
        if valid:
            self.invalid_since = None
        else:
            self.invalid_since = t if self.invalid_since is None else self.invalid_since
            if t - self.invalid_since > cfg.corridor_lost_s:
                return self._stop(t, s, 'corridor_lost')
        end = s.get('row_end_ahead_m') if valid else None
        remaining = end - cfg.end_stop_offset_m if _finite(end) else None
        if remaining is not None and remaining <= self.stopping_distance(speed):
            return self._stop(t, s, 'row_end')
        v_ref, bound, caps = self._speed_reference(s, t_scan, tau, remaining)
        self.caps, self.bound = caps, bound
        if bound == 'stop' and v_ref < cfg.min_speed_m_s:
            return self._stop(t, s, 'obstacle_ahead')
        if v_ref < cfg.min_speed_m_s - 1e-9:
            return self._stop(t, s, 'speed_cap_below_min')
        over = s.get('odom_valid', True) is not False and speed > cfg.max_speed_m_s + cfg.overspeed_margin_m_s
        if not over:
            self.over_since = None
        else:
            self.over_since = t if self.over_since is None else self.over_since
            if t - self.over_since > cfg.overspeed_s:
                return self._stop(t, s, 'overspeed')
        self._set_phase(t, 'APPROACH_END' if bound == 'end' else 'FOLLOW')
        # overspeed_confirm_s > 0 (docstring): the duty cut only once the overspeed has lasted that long
        cut = over and (cfg.overspeed_confirm_s <= 0. or t - self.over_since >= cfg.overspeed_confirm_s)
        throttle, feedforward = self._throttle(v_ref, speed, dt, cut)
        target, detail = self._steer_target(s, speed, dt, True)
        steer = self._shape(t, self.steer if target is None else target, throttle, dt)
        self._telemetry = dict(detail, phase=self._phase, target_speed_m_s=round(v_ref, 3), cap=bound,
                               caps={k: round(v, 3) for k, v in caps.items()}, tau_loop_s=round(tau, 3),
                               t_scan_s=round(t_scan, 3), steer_demand=round(self.demand, 3),
                               overspeed=self.over_since is not None, base_duty_pct=round(self.duty, 2),
                               duty_feedforward_pct=round(feedforward, 2), steer_mrad=steer,
                               end_remaining_m=None if remaining is None else round(remaining, 3))
        if self.speeds is not None:
            lidar, rate, used, floor = self.speeds
            self._telemetry.update(speed_lidar_m_s=round(lidar, 3), speed_path_m_s=None if rate is None
                                   else round(rate, 3), speed_used_m_s=round(used, 3),
                                   speed_prior_floor_m_s=None if floor is None else round(floor, 3))
        return self._command('FOLLOW', 'follow_' + bound, throttle, steer)

    def _align(self, t, s, dt, valid):
        """Standstill: wait for the corridor, move the steering to the first target, then start driving."""
        cfg = self.config
        self._set_phase(t, 'ALIGN')
        if not valid:
            if t > cfg.acquire_timeout_s:
                return self._stop(t, s, 'corridor_not_acquired')
            self._telemetry = dict(phase='ALIGN', waiting='corridor')
            return self._command('FOLLOW', 'align_wait_corridor', 0, int(round(self.steer)))
        self.align_t0 = t if self.align_t0 is None else self.align_t0
        target, detail = self._steer_target(s, cfg.min_speed_m_s, dt, False)
        if target is None:
            self._telemetry = dict(phase='ALIGN', waiting='corridor')
            return self._command('FOLLOW', 'align_wait_corridor', 0, int(round(self.steer)))
        steer = self._shape(t, target, 0, dt)
        measured = s.get('steer_measured_mrad')
        tol = math.radians(cfg.align_tol_deg) * 1000.
        aligned = abs(self.steer - target) <= tol and (not _finite(measured) or abs(measured - self.steer) <= 2. * tol)
        if aligned or t - self.align_t0 >= cfg.align_timeout_s:
            self.drive_t0 = t
        self._telemetry = dict(detail, phase='ALIGN', steer_mrad=steer)
        return self._command('FOLLOW', 'align', 0, steer)


def controller_config(spec, executor_cfg):
    """SteerFollowConfig from a JSON-able spec {'kind': 'row_follow', <SteerFollowConfig fields>...} and the executor
    configuration: the field tuning values the executor loaded (executor config tuning_values, design v2 V2-5; {} =
    the defaults above), then the spec's own fields on top (SIM experiments), then the executor's limits (slew and soft
    limits, freshness limits, duty cap: never above the executor's own)."""
    known = {f.name for f in fields(SteerFollowConfig)}
    tuning = dict(getattr(executor_cfg, 'tuning_values', None) or {})
    unknown = sorted(set(tuning) - known)
    if unknown:
        raise ValueError('unknown field tuning values: %s' % ', '.join(unknown))
    values = dict(tuning)
    values.update({k: v for k, v in dict(spec).items() if k != 'kind'})
    unknown = sorted(set(values) - known)
    if unknown:
        raise ValueError('unknown row_follow settings: %s' % ', '.join(unknown))
    if 'speed_table' in values:
        values['speed_table'] = tuple((float(d), float(v)) for d, v in values['speed_table'])
    values.update(rate_deg_s=float(executor_cfg.steer_rate_limit_deg_s),
                  rate_standstill_deg_s=float(executor_cfg.steer_rate_limit_standstill_deg_s),
                  limit_left_mrad=float(executor_cfg.steer_limit_left_mrad),
                  limit_right_mrad=float(executor_cfg.steer_limit_right_mrad),
                  lidar_max_age_s=float(executor_cfg.lidar_max_age_s),
                  imu_max_age_s=float(executor_cfg.imu_max_age_s), duty_cap_pct=int(executor_cfg.duty_cap_pct))
    return SteerFollowConfig(**values)


def make_factory(spec, executor_cfg):
    """A zero-argument controller factory (the Runner's controller_factory) for the spec; raises on a bad spec."""
    config = controller_config(spec, executor_cfg)
    return lambda: RowFollowController(config)
