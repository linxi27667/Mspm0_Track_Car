"""Offline 2D closed-loop track-car dynamics simulator and PID batch evaluator.

Zero third-party dependencies (Python standard library only).

Models the MSPM0G3507 track car at its native 5 ms control tick:
  * Differential two-wheel kinematics with first-order motor lag, deadzone,
    encoder quantization, and closed-loop wheel speed PI (aligned with
    APP/Src/app_encoder_motor.c and APP/Inc/motor_speed_logic.h).
  * 12-channel digital line sensor array sampled on a 10 ms complete-frame
    cadence (aligned with TASK/track_logic.h Track_ClassifyLine12).
  * Multi-element competition track: straight acceleration, continuous S-curve,
    cross intersection (0xFFF immunity), 90 deg CCW right-angle corner
    (APPROACH -> STOP -> PIVOT -> CAPTURE -> LINE_FOLLOW), brief line-loss
    gap recovery, and transient battery voltage sag disturbance.
  * Firmware-aligned SafetyGate (motor authorization, 50 ms frame expiry,
    600 ms line-loss timeout braking, IMU fault and yaw-runaway protection).
  * Batch PID sweep evaluator with RMSE, max lateral deviation, 90 deg corner
    time, line-loss recovery rate, and offline HTML+SVG report generation.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

# Support both `python host/closedloop_sim.py` and `import host.closedloop_sim`
_HOST_DIR = Path(__file__).resolve().parent
if str(_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(_HOST_DIR))

from param_schema import PARAMS  # noqa: E402
from protocol import clamp  # noqa: E402


# ============================================================
# Firmware Constants (aligned with APP/Inc/user_tuning.h & TASK/track.h)
# ============================================================

CONTROL_DT_S = 0.005                 # 5 ms main control tick
CONTROL_TICK_MS = 5
PATH_FISH_PERIOD_MS = 10             # 12-channel complete frame every 10 ms
PATH_FISH_TIMEOUT_MS = 50            # Safety frame expiration timeout

LINE_PID_ILIMIT = 50.0
LINE_PID_OLIMIT = 30.0
LINE_PID_DERIV_ALPHA = 0.6

LINE_RECOVERY_MAX_ERROR = 1.5
LINE_RECOVERY_KP = 1.5
LINE_RECOVERY_HEADING_KP = 0.30
LINE_RECOVERY_HEADING_KD = 0.06
LINE_RECOVERY_HEADING_LIMIT = 6.0
LINE_RECOVERY_TURN_LIMIT = 10.0
LINE_RECOVERY_SPEED = 12
LINE_LOST_RECOVERY_MS = 600

CURVE_ERROR_MAX = 2.5
SPEED_RAMP_STEP = 2
MOTOR_INNER_MIN = 24
MOTOR_SPEED_MAX = 100
MOTOR_SPEED_MIN = -100

RIGHT_ANGLE_TURN_LIMIT = 18.0
RIGHT_ANGLE_CONFIRM_FRAMES = 1
RIGHT_ANGLE_ARM_DELAY_MS = 200
RIGHT_ANGLE_RETRIGGER_DELAY_MS = 300
RIGHT_ANGLE_WHITE_RECENT_MS = 100
RIGHT_ANGLE_WHITE_FALLBACK_FRAMES = 2
RIGHT_ANGLE_TARGET_ANGLE_DEG = 90.0
RIGHT_ANGLE_APPROACH_SPEED = 28
RIGHT_ANGLE_APPROACH_FALLBACK_MS = 750
RIGHT_ANGLE_STOP_MS = 60
RIGHT_ANGLE_DONE_ERROR_DEG = 1.5
RIGHT_ANGLE_DONE_RATE_DEG_S = 6.0
RIGHT_ANGLE_DONE_FRAMES = 20
RIGHT_ANGLE_SEEK_MIN_TURN_DEG = 80.0
RIGHT_ANGLE_CAPTURE_SPEED = 18
RIGHT_ANGLE_CAPTURE_TURN_LIMIT = 8.0
RIGHT_ANGLE_CAPTURE_LINE_LIMIT = 3.0
RIGHT_ANGLE_CAPTURE_HEADING_KP = 0.20
RIGHT_ANGLE_CAPTURE_HEADING_KD = 0.04
RIGHT_ANGLE_CAPTURE_HEADING_LIMIT = 3.0
RIGHT_ANGLE_CAPTURE_CONFIRM_FRAMES = 3
RIGHT_ANGLE_CAPTURE_LINE_ERROR = 3.5
RIGHT_ANGLE_CAPTURE_MAX_ERROR_DEG = 12.0
RIGHT_ANGLE_CAPTURE_REPIVOT_ERROR_DEG = 25.0
RIGHT_ANGLE_TIMEOUT_MS = 3500

ROTATE_PID_KP = 0.80
ROTATE_PID_KD_RATE = 0.08
ROTATE_PID_MAX_SPEED = 24.0
ROTATE_PID_MIN_SPEED = 8
ROTATE_PID_COAST_OUTPUT = 4.0
ROTATE_PID_FINE_ZONE_DEG = 10.0
ROTATE_PID_BLEND_ZONE_DEG = 25.0
ROTATE_PID_FINE_MAX_SPEED = 9.0
ROTATE_PID_FINE_MIN_SPEED = 3
ROTATE_SPEED_SLEW_STEP = 1
ROTATE_WRONG_WAY_RATE_DEG_S = 15.0
ROTATE_WRONG_WAY_FRAMES = 20

MOTOR_SPEED_FILTER_ALPHA = 0.20
MOTOR_SPEED_START_THRESHOLD = 2.0
MOTOR_SPEED_MIN_DRIVE_PWM = 24
MOTOR_SPEED_PID_ILIMIT = 30.0
MOTOR_SPEED_PID_OLIMIT = 20.0
MOTOR_SPEED_PID_INTEGRAL_SEP = 15.0

YAW_RUNAWAY_RATE_DEG_S = 280.0
YAW_RUNAWAY_CONFIRM_FRAMES = 10      # 50 ms sustained spinout triggers safety trip


# ============================================================
# Firmware-Aligned Pure Logic Helpers (TASK/track_logic.h & safety_logic.h)
# ============================================================

LINE_NORMAL = "NORMAL"
LINE_LEFT_CORNER = "LEFT_CORNER"
LINE_RIGHT_CORNER = "RIGHT_CORNER"
LINE_LOST = "LOST"
LINE_INVALID = "INVALID"

STATE_IDLE = "ID"
STATE_LINE_FOLLOW = "LF"
STATE_RIGHT_ANGLE = "RA"
STATE_LINE_LOST = "LL"
STATE_FINISHED = "FN"

CORNER_APPROACH = "APPROACH"
CORNER_STOP = "STOP"
CORNER_PIVOT = "PIVOT"
CORNER_CAPTURE = "CAPTURE"

SAFETY_BOOT = "BOOT"
SAFETY_CALIBRATING = "CALIBRATING"
SAFETY_READY = "READY"
SAFETY_RUNNING = "RUNNING"
SAFETY_FINISHED = "FINISHED"
SAFETY_FAULT = "FAULT"

FAULT_NONE = "NONE"
FAULT_PATH_FISH_EXPIRED = "PATH_FISH_EXPIRED"
FAULT_PATH_FISH_NOT_READY = "PATH_FISH_NOT_READY"
FAULT_SENSOR_ABNORMAL = "SENSOR_ABNORMAL"
FAULT_MANUAL_STOP = "MANUAL_STOP"
FAULT_LINE_LOST_TIMEOUT = "LINE_LOST_TIMEOUT"
FAULT_YAW_PROTECTION = "YAW_PROTECTION"


def count_bits12(mask: int) -> int:
    return bin(mask & 0x0FFF).count("1")


def mask_is_contiguous12(mask: int) -> bool:
    mask &= 0x0FFF
    if mask == 0:
        return False
    while (mask & 1) == 0:
        mask >>= 1
    while (mask & 1) != 0:
        mask >>= 1
    return mask == 0


def compute_digital_line_error12(mask: int, fallback: float) -> float:
    mask &= 0x0FFF
    if mask == 0:
        return fallback
    weighted_sum = 0.0
    black_count = 0
    for i in range(12):
        if (mask & (1 << i)) == 0:
            continue
        weighted_sum += -3.5 + i * (7.0 / 11.0)
        black_count += 1
    return weighted_sum / black_count


def square_corner_evidence12(mask: int, min_black: int) -> bool:
    mask &= 0x0FFF
    return mask != 0 and mask != 0x0FFF and count_bits12(mask) >= min_black


@dataclass(frozen=True)
class LineObservation:
    line_type: str
    error: float
    black_count: int


def classify_line12(mask: int, fallback: float, corner_min_black: int) -> LineObservation:
    mask &= 0x0FFF
    black_count = count_bits12(mask)
    if mask == 0:
        return LineObservation(LINE_LOST, fallback, 0)
    if mask == 0x0FFF:
        return LineObservation(LINE_INVALID, fallback, 12)
    if square_corner_evidence12(mask, corner_min_black):
        return LineObservation(
            LINE_LEFT_CORNER,
            compute_digital_line_error12(mask, fallback),
            black_count,
        )
    if black_count <= 4 and mask_is_contiguous12(mask):
        return LineObservation(
            LINE_NORMAL,
            compute_digital_line_error12(mask, fallback),
            black_count,
        )
    return LineObservation(LINE_INVALID, fallback, black_count)


def clamp_turn(value: float, limit: float) -> float:
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


def limit_recovery_error(error: float, limit: float) -> float:
    mag = abs(limit)
    return max(-mag, min(mag, error))


def line_turn_with_gyro_damping(line_turn: float, gyro_rate: float, damping: float) -> float:
    return line_turn + gyro_rate * damping


def right_angle_pivot_turn(
    angle_error_deg: float,
    gyro_rate_deg_s: float,
    kp: float,
    kd_rate: float,
    limit: float,
) -> float:
    heading_output = kp * angle_error_deg - kd_rate * gyro_rate_deg_s
    return clamp_turn(-heading_output, limit)


def line_recovery_turn(
    last_line_error: float,
    heading_error_deg: float,
    gyro_rate_deg_s: float,
    line_kp: float = LINE_RECOVERY_KP,
    heading_kp: float = LINE_RECOVERY_HEADING_KP,
    heading_kd: float = LINE_RECOVERY_HEADING_KD,
    heading_limit: float = LINE_RECOVERY_HEADING_LIMIT,
    total_limit: float = LINE_RECOVERY_TURN_LIMIT,
) -> float:
    line_turn = line_kp * last_line_error
    heading_turn = right_angle_pivot_turn(
        heading_error_deg, gyro_rate_deg_s, heading_kp, heading_kd, heading_limit
    )
    return clamp_turn(line_turn + heading_turn, total_limit)


def capture_blend_turn(
    heading_turn: float,
    line_error: float,
    line_visible: bool,
    line_kp: float,
    line_limit: float,
    limit: float,
) -> float:
    line_turn = clamp_turn(line_kp * line_error, line_limit) if line_visible else 0.0
    return clamp_turn(heading_turn + line_turn, limit)


def capture_heading_priority(
    angle_error_deg: float,
    heading_turn: float,
    blended_turn: float,
    heading_deadband_deg: float,
) -> float:
    if abs(angle_error_deg) <= heading_deadband_deg:
        return blended_turn
    if (angle_error_deg > 0.0 and blended_turn >= 0.0) or (
        angle_error_deg < 0.0 and blended_turn <= 0.0
    ):
        return heading_turn
    return blended_turn


def rotate_speed_limit(
    error_abs_deg: float,
    fine_zone_deg: float = ROTATE_PID_FINE_ZONE_DEG,
    blend_zone_deg: float = ROTATE_PID_BLEND_ZONE_DEG,
    fine_max_speed: float = ROTATE_PID_FINE_MAX_SPEED,
    max_speed: float = ROTATE_PID_MAX_SPEED,
) -> float:
    if error_abs_deg <= fine_zone_deg:
        return fine_max_speed
    if blend_zone_deg <= fine_zone_deg or error_abs_deg >= blend_zone_deg:
        return max_speed
    ratio = (error_abs_deg - fine_zone_deg) / (blend_zone_deg - fine_zone_deg)
    return fine_max_speed + ratio * (max_speed - fine_max_speed)


def rotate_should_coast(
    angle_error_deg: float,
    gyro_rate_deg_s: float,
    output: float,
    coast_output: float,
) -> bool:
    moving_toward_target = (angle_error_deg * gyro_rate_deg_s) > 0.0
    return moving_toward_target and abs(output) < coast_output


def rotate_wrong_way(
    target_deg: float,
    gyro_rate_deg_s: float,
    minimum_rate_deg_s: float = ROTATE_WRONG_WAY_RATE_DEG_S,
) -> bool:
    return (
        minimum_rate_deg_s >= 0.0
        and abs(gyro_rate_deg_s) >= minimum_rate_deg_s
        and (target_deg * gyro_rate_deg_s) < 0.0
    )


def slew_command(current: int, target: int, step: int) -> int:
    if target == 0:
        return 0
    if step <= 0:
        return target
    if current < target:
        return min(target, current + step)
    if current > target:
        return max(target, current - step)
    return current


def motor_speed_low_pass(previous: float, sample: float, alpha: float) -> float:
    return previous + alpha * (sample - previous)


def motor_speed_constrain_pwm(target_speed: int, pwm: int, minimum_drive: int) -> int:
    if target_speed == 0:
        return 0
    if target_speed > 0:
        if pwm <= 0:
            return 0
        if minimum_drive > 0 and pwm < minimum_drive:
            pwm = minimum_drive
        return min(100, pwm)
    if pwm >= 0:
        return 0
    if minimum_drive > 0 and pwm > -minimum_drive:
        pwm = -minimum_drive
    return max(-100, pwm)


class FirmwarePID:
    """Exact Python replica of APP/Src/app_pid.c Pid_Compute."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        integral_limit: float,
        output_limit: float,
        integral_sep_threshold: float = 0.0,
        deriv_alpha: float = 0.0,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self.integral_sep_threshold = integral_sep_threshold
        self.deriv_alpha = deriv_alpha
        self.reset()

    def reset(self) -> None:
        self.error = 0.0
        self.last_error = 0.0
        self.integral = 0.0
        self.derivative = 0.0
        self.last_derivative = 0.0
        self.output = 0.0

    def compute(self, target: float, feedback: float) -> float:
        if not (math.isfinite(target) and math.isfinite(feedback)):
            self.reset()
            return 0.0

        self.error = target - feedback
        if self.integral_sep_threshold > 0.0 and abs(self.error) > self.integral_sep_threshold:
            pass
        else:
            self.integral += self.error
            if self.integral > self.integral_limit:
                self.integral = self.integral_limit
            elif self.integral < -self.integral_limit:
                self.integral = -self.integral_limit

        raw_deriv = self.error - self.last_error
        if self.deriv_alpha > 0.0:
            self.derivative = (
                self.deriv_alpha * self.last_derivative + (1.0 - self.deriv_alpha) * raw_deriv
            )
        else:
            self.derivative = raw_deriv

        out = self.kp * self.error + self.ki * self.integral + self.kd * self.derivative
        if out > self.output_limit:
            out = self.output_limit
        elif out < -self.output_limit:
            out = -self.output_limit

        self.output = out
        self.last_error = self.error
        self.last_derivative = self.derivative
        return out


# ============================================================
# Firmware-Aligned Safety Gate (APP/Src/app_safety.c + safety_logic.h)
# ============================================================

class SafetyGate:
    """Sole motor output authorization state machine aligned with app_safety.c."""

    def __init__(self, path_fish_timeout_ms: int = PATH_FISH_TIMEOUT_MS):
        self.path_fish_timeout_ms = path_fish_timeout_ms
        self.state = SAFETY_BOOT
        self.fault = FAULT_NONE
        self.path_fish_required = False
        self.path_fish_seen = False
        self.path_fish_ready = False
        self.complete_path_fish_frames = 0
        self.last_path_fish_tick = 0
        self.sensor_abnormal = False
        self.finished_at_ms = 0
        self.fault_events: list[dict[str, Any]] = []

    def notify_path_fish_frame(self, tick_ms: int, complete_frame: bool) -> None:
        self.last_path_fish_tick = tick_ms
        self.path_fish_seen = True
        if complete_frame:
            self.complete_path_fish_frames = min(255, self.complete_path_fish_frames + 1)
        else:
            self.complete_path_fish_frames = 0
        if not self.path_fish_ready and self.complete_path_fish_frames >= 2:
            self.path_fish_ready = True
            if self.state in (SAFETY_BOOT, SAFETY_CALIBRATING):
                self.state = SAFETY_READY

    def transition_to_calibrating(self) -> None:
        if self.state != SAFETY_FAULT:
            self.state = SAFETY_CALIBRATING

    def transition_to_running(self) -> bool:
        if self.state != SAFETY_READY or not self.path_fish_ready:
            return False
        self.state = SAFETY_RUNNING
        self.path_fish_required = True
        return True

    def transition_to_finished(self, now_ms: int) -> None:
        if self.state != SAFETY_FAULT:
            self.state = SAFETY_FINISHED
            self.finished_at_ms = now_ms
            self.path_fish_required = False

    def enter_fault(self, fault: str, now_ms: int, detail: str = "") -> None:
        if self.state == SAFETY_FAULT and self.fault == fault:
            return
        self.state = SAFETY_FAULT
        self.fault = fault
        self.fault_events.append({"ms": now_ms, "fault": fault, "detail": detail})

    def notify_sensor_abnormal(self, now_ms: int, detail: str = "sensor_abnormal") -> None:
        self.sensor_abnormal = True
        if self.state == SAFETY_RUNNING:
            self.enter_fault(FAULT_SENSOR_ABNORMAL, now_ms, detail)

    def notify_line_lost_timeout(self, now_ms: int) -> None:
        self.enter_fault(FAULT_LINE_LOST_TIMEOUT, now_ms, "line_recovery_timeout")

    def notify_yaw_protection(self, now_ms: int, detail: str) -> None:
        self.enter_fault(FAULT_YAW_PROTECTION, now_ms, detail)

    def clear_fault(self) -> None:
        if self.state != SAFETY_FAULT:
            return
        self.fault = FAULT_NONE
        self.sensor_abnormal = False
        self.path_fish_required = False
        self.state = SAFETY_READY if self.path_fish_ready else SAFETY_BOOT

    def allows_motor_output(self) -> bool:
        return self.state == SAFETY_RUNNING and self.fault == FAULT_NONE

    def control_tick(self, now_ms: int) -> bool:
        if self.state in (SAFETY_BOOT, SAFETY_CALIBRATING, SAFETY_FAULT, SAFETY_READY):
            return False
        if self.state == SAFETY_FINISHED:
            if (now_ms - self.finished_at_ms) >= 1000:
                self.state = SAFETY_READY if self.path_fish_ready else SAFETY_BOOT
            return False
        if self.state == SAFETY_RUNNING:
            if self.sensor_abnormal:
                self.enter_fault(FAULT_SENSOR_ABNORMAL, now_ms, "sensor_abnormal")
                return False
            if self.path_fish_required and (
                not self.path_fish_seen
                or (now_ms - self.last_path_fish_tick) > self.path_fish_timeout_ms
            ):
                self.enter_fault(FAULT_PATH_FISH_EXPIRED, now_ms, "path_fish_frame_expired")
                return False
            return True
        return False


# ============================================================
# 2D Competition Track Geometry & 12-Channel Sensor Sampling
# ============================================================

@dataclass(frozen=True)
class TrackPoint:
    x: float
    y: float
    s: float
    heading_rad: float
    segment: str
    tape_visible: bool = True


@dataclass(frozen=True)
class CrossbarFeature:
    x1: float
    y1: float
    x2: float
    y2: float
    half_width: float
    label: str


@dataclass(frozen=True)
class VoltageSagZone:
    s_start: float
    s_end: float
    voltage_ratio: float
    label: str


class CompetitionTrack:
    """2D polyline competition track with tape gaps, crossbar, and voltage sag."""

    def __init__(
        self,
        points: list[TrackPoint],
        tape_width_m: float = 0.020,
        crossbars: list[CrossbarFeature] | None = None,
        sag_zones: list[VoltageSagZone] | None = None,
        name: str = "competition_mixed_v1",
        start_x: float = 0.0,
        start_y: float = 0.012,
        start_heading_deg: float = -3.0,
    ):
        self.points = points
        self.tape_width_m = tape_width_m
        self.half_tape_m = tape_width_m * 0.5
        self.crossbars = crossbars or []
        self.sag_zones = sag_zones or []
        self.name = name
        self.start_x = start_x
        self.start_y = start_y
        self.start_heading_deg = start_heading_deg
        self.total_length_m = points[-1].s if points else 0.0

        # Precompute polyline segments + AABBs for fast point-to-segment distance queries
        self._segments: list[tuple[float, float, float, float, float, bool, int, float, float, float, float]] = []
        hw = self.half_tape_m
        for idx in range(len(points) - 1):
            p0 = points[idx]
            p1 = points[idx + 1]
            dx = p1.x - p0.x
            dy = p1.y - p0.y
            seg_len_sq = dx * dx + dy * dy
            if seg_len_sq <= 1e-12:
                continue
            min_x = (p0.x if dx >= 0 else p1.x) - hw
            max_x = (p1.x if dx >= 0 else p0.x) + hw
            min_y = (p0.y if dy >= 0 else p1.y) - hw
            max_y = (p1.y if dy >= 0 else p0.y) + hw
            self._segments.append(
                (p0.x, p0.y, dx, dy, seg_len_sq, p0.tape_visible and p1.tape_visible, idx, min_x, max_x, min_y, max_y)
            )

    def _dist_to_segment(
        self, px: float, py: float, x0: float, y0: float, dx: float, dy: float, len_sq: float
    ) -> tuple[float, float]:
        t = ((px - x0) * dx + (py - y0) * dy) / len_sq
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        qx = x0 + t * dx
        qy = y0 + t * dy
        return math.hypot(px - qx, py - qy), t

    def is_black_at(self, px: float, py: float, hint_idx: int | None = None) -> bool:
        """Return True if world point (px, py) lies on black track tape."""
        half_w = self.half_tape_m
        half_w_sq = half_w * half_w

        # Check crossbars first (very few items)
        for cb in self.crossbars:
            dx = cb.x2 - cb.x1
            dy = cb.y2 - cb.y1
            len_sq = dx * dx + dy * dy
            if len_sq > 1e-12:
                dist, _ = self._dist_to_segment(px, py, cb.x1, cb.y1, dx, dy, len_sq)
                if dist <= cb.half_width:
                    return True

        segs = self._segments
        n_seg = len(segs)
        if hint_idx is not None:
            lo = max(0, hint_idx - 20)
            hi = min(n_seg, hint_idx + 35)
        else:
            lo = 0
            hi = n_seg

        for i in range(lo, hi):
            x0, y0, dx, dy, len_sq, visible, _, min_x, max_x, min_y, max_y = segs[i]
            if not visible or px < min_x or px > max_x or py < min_y or py > max_y:
                continue
            t = ((px - x0) * dx + (py - y0) * dy) / len_sq
            if t < 0.0:
                t = 0.0
            elif t > 1.0:
                t = 1.0
            ex = px - (x0 + t * dx)
            ey = py - (y0 + t * dy)
            if ex * ex + ey * ey <= half_w_sq:
                return True
        return False

    def project(
        self, x: float, y: float, hint_idx: int | None = None
    ) -> tuple[float, float, int, str]:
        """Project (x, y) onto centerline: returns (s_m, signed_lat_err_m, seg_idx, segment_name)."""
        n_seg = len(self._segments)
        if hint_idx is not None:
            lo = max(0, hint_idx - 25)
            hi = min(n_seg, hint_idx + 60)
            search_range = range(lo, hi)
        else:
            search_range = range(n_seg)

        best_dist = math.inf
        best_s = 0.0
        best_signed = 0.0
        best_idx = 0
        best_seg_name = self.points[0].segment

        for i in search_range:
            x0, y0, dx, dy, len_sq, _, pt_idx, _, _, _, _ = self._segments[i]
            dist, t = self._dist_to_segment(x, y, x0, y0, dx, dy, len_sq)
            if dist < best_dist:
                best_dist = dist
                p0 = self.points[pt_idx]
                p1 = self.points[pt_idx + 1]
                best_s = p0.s + t * (p1.s - p0.s)
                # Signed lateral offset: positive when vehicle is to the LEFT of tangent
                seg_len = math.sqrt(len_sq)
                tx = dx / seg_len
                ty = dy / seg_len
                qx = x0 + t * dx
                qy = y0 + t * dy
                best_signed = -(y - qy) * tx + (x - qx) * ty
                # Flip sign so positive = right of centerline, matching sensor convention
                best_signed = -best_signed
                best_idx = i
                best_seg_name = p0.segment

        # Fallback full search if vehicle wandered far from local hint
        if hint_idx is not None and best_dist > 0.15:
            return self.project(x, y, hint_idx=None)

        return best_s, best_signed, best_idx, best_seg_name

    def voltage_ratio_at(self, s_m: float) -> float:
        ratio = 1.0
        for z in self.sag_zones:
            if z.s_start <= s_m <= z.s_end:
                ratio = min(ratio, z.voltage_ratio)
        return ratio


def build_competition_track(
    include_gap: bool = True,
    gap_length_m: float = 0.055,
    voltage_sag_ratio: float = 0.78,
) -> CompetitionTrack:
    """Build the 5-element competition benchmark track.

    Elements in order along the track:
      1. straight_accel     (0.00 m -> 0.85 m): straight acceleration + gyro damping
      2. s_curve            (0.85 m -> 2.49 m): C1-smooth continuous S-curve
      3. cross_intersection (2.49 m -> 3.09 m): perpendicular crossbar (0xFFF test)
      4. right_angle_90     (3.09 m -> 3.74 m): crisp 90 deg CCW left corner
      5. line_loss_and_sag  (3.74 m -> 4.64 m): brief tape dropout + 22% bus sag
    """
    raw: list[tuple[float, float, str, bool]] = []
    step = 0.01  # 10 mm centerline discretization

    # 1. Straight acceleration: (0.00, 0.00) -> (0.85, 0.00)
    n1 = 85
    for k in range(n1):
        raw.append((k * step, 0.0, "straight_accel", True))

    # 2. C1-smooth S-curve: x from 0.85 to 2.60 (dx = 1.75 m), y(u) = A*sin(2*pi*u)*sin(pi*u)
    x_s0 = 0.85
    dx_s = 1.75
    amp_s = 0.115
    n2 = 175
    for k in range(n2):
        u = k / n2
        x = x_s0 + u * dx_s
        y = amp_s * math.sin(2.0 * math.pi * u) * math.sin(math.pi * u)
        raw.append((x, y, "s_curve", True))

    # 3. Cross intersection lead-in (straight settling 0.55 m) + crossbar at x = 3.15 -> (3.45, 0.0)
    n3 = 85
    for k in range(n3):
        x = 2.60 + k * step
        raw.append((x, 0.0, "cross_intersection", True))

    # 4. 90 deg CCW corner: approach (3.45 -> 3.75, 0.0), vertex at (3.75, 0.0), exit to (3.75, 0.35)
    for k in range(30):
        raw.append((3.45 + k * step, 0.0, "right_angle_90", True))
    for k in range(36):
        raw.append((3.75, k * step, "right_angle_90", True))

    # 5. Post-corner straight with brief line-loss gap (y=0.50..0.555) followed by
    #    steady-speed voltage sag zone (y=0.80..1.18) and finish run-out (to y=1.45)
    gap_y_start = 0.50
    gap_y_end = gap_y_start + (gap_length_m if include_gap else 0.0)
    for k in range(36, 146):
        y = k * step
        visible = not (include_gap and gap_y_start <= y <= gap_y_end)
        raw.append((3.75, y, "line_loss_and_sag", visible))

    # Convert to TrackPoints with arc length and heading
    points: list[TrackPoint] = []
    s_acc = 0.0
    for i, (x, y, seg, vis) in enumerate(raw):
        if i > 0:
            px, py, _, _ = raw[i - 1]
            s_acc += math.hypot(x - px, y - py)
        if i < len(raw) - 1:
            nx, ny, _, _ = raw[i + 1]
            hdg = math.atan2(ny - y, nx - x)
        else:
            px, py, _, _ = raw[i - 1]
            hdg = math.atan2(y - py, x - px)
        points.append(TrackPoint(x=x, y=y, s=s_acc, heading_rad=hdg, segment=seg, tape_visible=vis))

    crossbars = [
        CrossbarFeature(
            x1=3.15,
            y1=-0.24,
            x2=3.15,
            y2=0.24,
            half_width=0.016,
            label="十字交叉横线",
        )
    ]

    # Locate arc-length window for the voltage sag zone (y in [0.82, 1.18] on final leg, after gap recovery)
    s_sag_start = next((p.s for p in points if p.segment == "line_loss_and_sag" and p.y >= 0.82), 4.4)
    s_sag_end = next((p.s for p in points if p.segment == "line_loss_and_sag" and p.y >= 1.18), 4.78)
    sag_zones = [
        VoltageSagZone(
            s_start=s_sag_start,
            s_end=s_sag_end,
            voltage_ratio=voltage_sag_ratio,
            label=f"电源压降 ({int(round(voltage_sag_ratio * 100))}% Vbat)",
        )
    ]

    return CompetitionTrack(
        points=points,
        tape_width_m=0.020,
        crossbars=crossbars,
        sag_zones=sag_zones,
        name="competition_mixed_v1",
        start_x=0.02,
        start_y=0.012,
        start_heading_deg=-3.0,
    )


# ============================================================
# Chassis Physics, Fault Injection & Closed-Loop Simulation
# ============================================================

@dataclass
class ChassisConfig:
    wheel_track_m: float = 0.150
    sensor_lookahead_m: float = 0.085
    sensor_pitch_m: float = 0.010          # 12 channels -> 110 mm span
    max_wheel_speed_mps: float = 0.58      # ~0.17 m/s at speed 30, aligned with real gear motor
    motor_tau_s: float = 0.055             # gear motor + chassis mechanical time constant
    sensor_delay_frames: int = 1           # 10 ms Path Fish I2C half-frame assembly latency
    encoder_counts_per_m: float = 2000.0   # 2.0 counts/mm
    left_scale_mismatch: float = 0.99      # slight real-world left/right asymmetry
    right_scale_mismatch: float = 1.01
    gyro_noise_deg_s: float = 0.0          # deterministic by default


@dataclass
class FaultInjection:
    """Optional fault injection scenario for closed-loop safety validation."""

    name: str = "none"
    imu_fail_at_ms: int | None = None
    path_fish_freeze_at_ms: int | None = None
    force_white_start_ms: int | None = None
    force_white_duration_ms: int = 0
    yaw_disturbance_at_ms: int | None = None
    yaw_disturbance_rate_deg_s: float = 0.0
    yaw_disturbance_duration_ms: int = 0
    start_without_safety_arm: bool = False


@dataclass
class TelemetrySample:
    t_s: float
    x_m: float
    y_m: float
    heading_deg: float
    gyro_z_deg_s: float
    lateral_err_mm: float
    sensor_error: float
    line_mask: int
    line_type: str
    track_state: str
    safety_state: str
    base_speed: float
    turn_output: float
    left_cmd: int
    right_cmd: int
    left_vel_mps: float
    right_vel_mps: float
    voltage_ratio: float
    segment: str


@dataclass
class SimulationMetrics:
    label: str
    params: dict[str, float]
    completed: bool
    abort_reason: str
    safety_state: str
    safety_fault: str
    brake_latency_ms: int | None
    final_left_pwm: int
    final_right_pwm: int
    lap_time_s: float
    distance_m: float
    progress_pct: float
    lateral_rmse_mm: float
    sensor_error_rmse: float
    max_deviation_mm: float
    corner_90_detected: bool
    corner_90_time_s: float | None
    cross_passed_cleanly: bool
    line_loss_events: int
    line_loss_recovered: int
    line_loss_recovery_rate: float
    saturation_rate: float
    steering_chatter: float
    voltage_sag_speed_drop_pct: float
    oscillation_zero_crossings: int
    composite_score: float


@dataclass
class SimulationResult:
    metrics: SimulationMetrics
    samples: list[TelemetrySample] = field(default_factory=list)
    events: list[dict[str, Any]] = field(default_factory=list)


def default_firmware_params() -> dict[str, float]:
    """Return exact firmware defaults sourced from host/param_schema.py."""
    return {name: float(info["default"]) for name, info in PARAMS.items()}


def normalize_params(overrides: dict[str, float] | None = None) -> dict[str, float]:
    """Merge overrides with firmware defaults and clamp via param_schema bounds."""
    params = default_firmware_params()
    if overrides:
        for k, v in overrides.items():
            if k in PARAMS:
                params[k] = float(clamp(k, float(v)))
    return params


def run_closedloop_simulation(
    params: dict[str, float] | None = None,
    *,
    label: str = "firmware_default",
    track: CompetitionTrack | None = None,
    chassis: ChassisConfig | None = None,
    fault: FaultInjection | None = None,
    max_sim_time_s: float = 45.0,
    record_stride: int = 4,  # record every 20 ms for compact reports
    use_speed_pid: bool = True,
    white_corner_fallback: bool = False,
    corner_confirm_frames: int = 6,
) -> SimulationResult:
    """Execute a deterministic 5 ms closed-loop simulation of the track car."""
    p = normalize_params(params)
    trk = track if track is not None else build_competition_track()
    ch = chassis if chassis is not None else ChassisConfig()
    flt = fault if fault is not None else FaultInjection()

    # Physical state
    x = trk.start_x
    y = trk.start_y
    theta = math.radians(trk.start_heading_deg)
    v_left = 0.0
    v_right = 0.0
    gyro_z = 0.0
    left_pos_counts = 0.0
    right_pos_counts = 0.0
    left_enc_prev = 0
    right_enc_prev = 0
    left_pwm = 0
    right_pwm = 0

    # Wheel speed PI state (aligned with app_encoder_motor.c)
    left_speed_pid = FirmwarePID(
        kp=p["MKP"],
        ki=p["MKI"],
        kd=p["MKD"],
        integral_limit=MOTOR_SPEED_PID_ILIMIT,
        output_limit=MOTOR_SPEED_PID_OLIMIT,
        integral_sep_threshold=MOTOR_SPEED_PID_INTEGRAL_SEP,
    )
    right_speed_pid = FirmwarePID(
        kp=p["MKP"],
        ki=p["MKI"],
        kd=p["MKD"],
        integral_limit=MOTOR_SPEED_PID_ILIMIT,
        output_limit=MOTOR_SPEED_PID_OLIMIT,
        integral_sep_threshold=MOTOR_SPEED_PID_INTEGRAL_SEP,
    )
    left_enc_filtered = 0.0
    right_enc_filtered = 0.0
    speed_pid_enabled = use_speed_pid

    # Track controller state (aligned with TASK/track.c)
    line_pid = FirmwarePID(
        kp=p["KP"],
        ki=p["KI"],
        kd=p["KD"],
        integral_limit=LINE_PID_ILIMIT,
        output_limit=LINE_PID_OLIMIT,
        deriv_alpha=LINE_PID_DERIV_ALPHA,
    )
    safety = SafetyGate(path_fish_timeout_ms=PATH_FISH_TIMEOUT_MS)

    track_state = STATE_IDLE
    line_type = LINE_NORMAL
    line_mask = 0x060
    line_error = 0.0
    base_speed = float(p["VBASE"])
    target_speed = float(p["VBASE"])
    turn_output = 0.0
    left_cmd = 0
    right_cmd = 0

    centered_history = 0
    centered_evidence_valid = False
    last_centered_at = 0
    tracking_started_at = 0
    last_corner_completed_at = 0
    right_angle_confirm = 0
    right_angle_count = 0
    line_lost_confirm = 0
    line_lost_started_at = 0
    line_heading_ref = math.degrees(theta)
    line_heading_ref_valid = True

    corner_phase = CORNER_APPROACH
    corner_entry_heading = 0.0
    corner_target_heading = 0.0
    corner_turn_sign = 1
    corner_started_at = 0
    corner_state_timer = 0
    corner_left_start = 0
    corner_right_start = 0
    corner_settle_confirm = 0
    capture_confirm = 0
    wrong_way_frames = 0
    yaw_runaway_frames = 0

    # Metrics accumulators
    events: list[dict[str, Any]] = []
    samples: list[TelemetrySample] = []
    lat_sq_sum = 0.0
    sensor_err_sq_sum = 0.0
    metric_frames = 0
    max_lat_mm = 0.0
    sat_frames = 0
    prev_lat_sign = 0
    zero_crossings = 0

    corner_enter_ms: int | None = None
    corner_time_s: float | None = None
    cross_seen_full_black = False
    cross_false_corner = False
    in_line_loss_episode = False
    line_loss_events = 0
    line_loss_recovered = 0
    pre_sag_speeds: list[float] = []
    sag_speeds: list[float] = []
    fault_injected_at_ms: int | None = None
    brake_latency_ms: int | None = None

    hint_idx: int | None = 0
    s_cur = 0.0
    completed = False
    abort_reason = ""
    sensor_delay_buf: list[int] = [0x060] * max(0, ch.sensor_delay_frames)
    turn_chatter_sum = 0.0
    turn_chatter_frames = 0
    prev_turn_out = 0.0

    # Startup handshake (align with app_safety.c: 2 complete Path Fish frames -> READY -> RUNNING)
    if not flt.start_without_safety_arm:
        safety.transition_to_calibrating()
        safety.notify_path_fish_frame(0, True)
        safety.notify_path_fish_frame(PATH_FISH_PERIOD_MS, True)
        if safety.transition_to_running():
            track_state = STATE_LINE_FOLLOW
            tracking_started_at = PATH_FISH_PERIOD_MS
            last_centered_at = PATH_FISH_PERIOD_MS
            events.append({"ms": PATH_FISH_PERIOD_MS, "event": "START", "detail": "safety_armed"})
    else:
        # Deliberately stay in BOOT (unarmed) and attempt to drive — SafetyGate must block output
        track_state = STATE_LINE_FOLLOW
        fault_injected_at_ms = 0
        events.append({"ms": 0, "event": "UNARMED_ATTEMPT", "detail": "safety_state=BOOT"})

    # Calibrated encoder counts/mm for exact wheel-axle corner approach
    counts_per_mm = ch.encoder_counts_per_m / 1000.0
    approach_target_mm = ch.sensor_lookahead_m * 1000.0
    # Calibration scale linking speed-unit (0..100) -> encoder counts per 5ms tick
    nom_counts_per_tick_at_100 = ch.max_wheel_speed_mps * CONTROL_DT_S * ch.encoder_counts_per_m
    scale_left = (nom_counts_per_tick_at_100 / 100.0) * ch.left_scale_mismatch
    scale_right = (nom_counts_per_tick_at_100 / 100.0) * ch.right_scale_mismatch

    def sample_sensor_mask(cur_x: float, cur_y: float, cur_theta: float, cur_hint: int | None) -> int:
        fx = math.cos(cur_theta)
        fy = math.sin(cur_theta)
        rx = math.sin(cur_theta)
        ry = -math.cos(cur_theta)
        bar_x = cur_x + ch.sensor_lookahead_m * fx
        bar_y = cur_y + ch.sensor_lookahead_m * fy
        mask = 0
        for i in range(12):
            off = (-5.5 + i) * ch.sensor_pitch_m
            px = bar_x + off * rx
            py = bar_y + off * ry
            if trk.is_black_at(px, py, cur_hint):
                mask |= 1 << i
        return mask

    def immediate_stop() -> None:
        nonlocal left_cmd, right_cmd, left_pwm, right_pwm, turn_output, speed_pid_enabled
        left_cmd = 0
        right_cmd = 0
        left_pwm = 0
        right_pwm = 0
        turn_output = 0.0
        speed_pid_enabled = False
        left_speed_pid.reset()
        right_speed_pid.reset()

    total_ticks = int(round(max_sim_time_s / CONTROL_DT_S))
    corner_min_black = max(5, min(12, int(round(p["RATHR"]))))

    for tick in range(total_ticks):
        now_ms = PATH_FISH_PERIOD_MS + tick * CONTROL_TICK_MS
        t_s = tick * CONTROL_DT_S

        # Project vehicle onto centerline
        s_cur, lat_err_m, hint_idx, seg_name = trk.project(x, y, hint_idx)
        lat_err_mm = lat_err_m * 1000.0
        v_ratio = trk.voltage_ratio_at(s_cur)

        # ---- Fault injections ----
        imu_healthy = True
        if flt.imu_fail_at_ms is not None and now_ms >= flt.imu_fail_at_ms:
            imu_healthy = False
            if fault_injected_at_ms is None:
                fault_injected_at_ms = now_ms
                events.append({"ms": now_ms, "event": "FAULT_INJECT", "detail": "imu_dropout"})

        path_fish_frozen = (
            flt.path_fish_freeze_at_ms is not None and now_ms >= flt.path_fish_freeze_at_ms
        )
        if path_fish_frozen and fault_injected_at_ms is None:
            fault_injected_at_ms = now_ms
            events.append({"ms": now_ms, "event": "FAULT_INJECT", "detail": "path_fish_freeze"})

        force_white = (
            flt.force_white_start_ms is not None
            and flt.force_white_start_ms <= now_ms < flt.force_white_start_ms + flt.force_white_duration_ms
        )
        if force_white and fault_injected_at_ms is None:
            fault_injected_at_ms = now_ms
            events.append({"ms": now_ms, "event": "FAULT_INJECT", "detail": "extended_line_loss"})

        injected_yaw_rate = 0.0
        if (
            flt.yaw_disturbance_at_ms is not None
            and flt.yaw_disturbance_at_ms
            <= now_ms
            < flt.yaw_disturbance_at_ms + flt.yaw_disturbance_duration_ms
        ):
            injected_yaw_rate = flt.yaw_disturbance_rate_deg_s
            if fault_injected_at_ms is None:
                fault_injected_at_ms = now_ms
                events.append({"ms": now_ms, "event": "FAULT_INJECT", "detail": "yaw_disturbance"})

        # ---- 10 ms Path Fish sensor frame arrival (with I2C half-frame pipeline latency) ----
        line_frame_fresh = False
        if (tick % (PATH_FISH_PERIOD_MS // CONTROL_TICK_MS) == 0) and not path_fish_frozen:
            line_frame_fresh = True
            sampled_now = 0x000 if force_white else sample_sensor_mask(x, y, theta, hint_idx)
            if sensor_delay_buf:
                sensor_delay_buf.append(sampled_now)
                raw_mask = sensor_delay_buf.pop(0)
            else:
                raw_mask = sampled_now
            safety.notify_path_fish_frame(now_ms, True)
        else:
            raw_mask = line_mask

        # ---- Safety tick (sole motor authorization authority) ----
        motor_allowed = safety.control_tick(now_ms)
        if not motor_allowed:
            immediate_stop()
            if fault_injected_at_ms is not None and brake_latency_ms is None:
                brake_latency_ms = max(0, now_ms - fault_injected_at_ms)
            if flt.start_without_safety_arm and tick >= 20:
                abort_reason = "safety_boot_locked"
                break
            if safety.state == SAFETY_FAULT:
                abort_reason = f"safety_fault:{safety.fault}"
                break

        # ---- IMU health & yaw runaway protection ----
        if not imu_healthy:
            gyro_z = 0.0
            immediate_stop()
            safety.notify_sensor_abnormal(now_ms, "imu_invalid")
            if fault_injected_at_ms is not None and brake_latency_ms is None:
                brake_latency_ms = max(0, now_ms - fault_injected_at_ms)
            abort_reason = f"safety_fault:{safety.fault}"
            events.append({"ms": now_ms, "event": "SAFETY_STOP", "detail": "imu_invalid"})
            break

        measured_gyro_z = gyro_z + injected_yaw_rate
        heading_deg = math.degrees(theta)

        if abs(measured_gyro_z) >= YAW_RUNAWAY_RATE_DEG_S:
            yaw_runaway_frames += 1
            if yaw_runaway_frames >= YAW_RUNAWAY_CONFIRM_FRAMES:
                immediate_stop()
                safety.notify_yaw_protection(now_ms, f"yaw_rate={measured_gyro_z:.1f}deg/s")
                if fault_injected_at_ms is not None and brake_latency_ms is None:
                    brake_latency_ms = max(0, now_ms - fault_injected_at_ms)
                abort_reason = f"safety_fault:{safety.fault}"
                events.append({"ms": now_ms, "event": "SAFETY_STOP", "detail": "yaw_runaway"})
                break
        else:
            yaw_runaway_frames = 0

        # ---- Line observation & state machine (aligned with TASK/track.c) ----
        obs = classify_line12(line_mask, line_error, corner_min_black)
        if line_frame_fresh:
            prev_line_type = line_type
            line_mask = raw_mask
            obs = classify_line12(line_mask, line_error, corner_min_black)
            line_type = obs.line_type

            if seg_name == "cross_intersection" and line_mask == 0x0FFF:
                cross_seen_full_black = True

            if track_state == STATE_LINE_FOLLOW and obs.line_type == LINE_NORMAL and prev_line_type != LINE_NORMAL:
                line_pid.reset()
            if obs.line_type == LINE_NORMAL:
                line_error = obs.error
                line_heading_ref = heading_deg
                line_heading_ref_valid = True
                if in_line_loss_episode:
                    in_line_loss_episode = False
                    line_loss_recovered += 1
                    events.append({"ms": now_ms, "event": "LINE_RECOVERED", "detail": f"s={s_cur:.2f}m"})

            if track_state == STATE_LINE_FOLLOW:
                # Continuous curvature speed modulation
                ratio = min(1.0, abs(line_error) / CURVE_ERROR_MAX)
                target_speed = p["VSTR"] + (p["VCUR"] - p["VSTR"]) * ratio
                if base_speed < target_speed:
                    base_speed = min(target_speed, base_speed + SPEED_RAMP_STEP)
                elif base_speed > target_speed:
                    base_speed = max(target_speed, base_speed - SPEED_RAMP_STEP)

                # Pattern detection
                centered_recent = centered_evidence_valid and (now_ms - last_centered_at) <= RIGHT_ANGLE_WHITE_RECENT_MS
                if obs.line_type == LINE_NORMAL:
                    centered_history = min(255, centered_history + 1) if abs(obs.error) <= 0.75 else 0
                    if centered_history >= 2:
                        last_centered_at = now_ms
                        centered_evidence_valid = True
                    elif not centered_recent:
                        centered_evidence_valid = False
                    right_angle_confirm = 0
                    line_lost_confirm = 0
                    line_lost_started_at = 0
                else:
                    centered_history = 0
                    if not centered_recent:
                        centered_evidence_valid = False

                    corner_armed = (now_ms - tracking_started_at) >= RIGHT_ANGLE_ARM_DELAY_MS and (
                        right_angle_count == 0
                        or (now_ms - last_corner_completed_at) >= RIGHT_ANGLE_RETRIGGER_DELAY_MS
                    )
                    if square_corner_evidence12(line_mask, corner_min_black):
                        if corner_armed and centered_recent:
                            right_angle_confirm += 1
                        else:
                            right_angle_confirm = 0
                        line_lost_confirm = 0
                        line_lost_started_at = 0
                        if right_angle_confirm >= max(1, corner_confirm_frames):
                            if seg_name == "cross_intersection":
                                cross_false_corner = True
                            track_state = STATE_RIGHT_ANGLE
                            corner_phase = CORNER_APPROACH
                            corner_turn_sign = 1
                            corner_entry_heading = heading_deg
                            corner_target_heading = heading_deg
                            corner_started_at = now_ms
                            corner_state_timer = now_ms
                            corner_left_start = int(round(left_pos_counts))
                            corner_right_start = int(round(right_pos_counts))
                            corner_settle_confirm = 0
                            capture_confirm = 0
                            wrong_way_frames = 0
                            right_angle_confirm = 0
                            centered_evidence_valid = False
                            corner_enter_ms = now_ms
                            events.append(
                                {"ms": now_ms, "event": "CORNER_ENTER", "detail": f"mask=0x{line_mask:03X}"}
                            )
                    else:
                        right_angle_confirm = 0
                        if obs.line_type == LINE_LOST:
                            line_lost_confirm += 1
                            if not in_line_loss_episode and not force_white:
                                in_line_loss_episode = True
                                line_loss_events += 1
                                events.append(
                                    {"ms": now_ms, "event": "LINE_LOST", "detail": f"s={s_cur:.2f}m"}
                                )
                            if (
                                white_corner_fallback
                                and centered_recent
                                and corner_armed
                                and line_lost_confirm >= RIGHT_ANGLE_WHITE_FALLBACK_FRAMES
                            ):
                                track_state = STATE_RIGHT_ANGLE
                                corner_phase = CORNER_APPROACH
                                corner_turn_sign = 1
                                corner_entry_heading = heading_deg
                                corner_started_at = now_ms
                                corner_state_timer = now_ms
                                corner_left_start = int(round(left_pos_counts))
                                corner_right_start = int(round(right_pos_counts))
                                corner_enter_ms = now_ms
                        else:
                            line_lost_confirm = 0

                        if track_state == STATE_LINE_FOLLOW:
                            if line_lost_started_at == 0:
                                line_lost_started_at = now_ms
                            elif (now_ms - line_lost_started_at) >= LINE_LOST_RECOVERY_MS:
                                immediate_stop()
                                safety.notify_line_lost_timeout(now_ms)
                                if fault_injected_at_ms is not None and brake_latency_ms is None:
                                    brake_latency_ms = max(0, now_ms - fault_injected_at_ms)
                                abort_reason = f"safety_fault:{safety.fault}"
                                events.append(
                                    {"ms": now_ms, "event": "SAFETY_STOP", "detail": "line_lost_timeout"}
                                )
                                break

        # ---- State execution ----
        pivot_turn = False
        capture_turn = False

        if track_state == STATE_LINE_FOLLOW:
            if line_frame_fresh:
                if line_type == LINE_NORMAL:
                    line_turn = line_pid.compute(line_error, 0.0)
                    turn_output = clamp_turn(
                        line_turn_with_gyro_damping(line_turn, measured_gyro_z, p["GDAMP"]),
                        RIGHT_ANGLE_TURN_LIMIT,
                    )
                else:
                    rec_err = limit_recovery_error(line_error, LINE_RECOVERY_MAX_ERROR)
                    hdg_err = (line_heading_ref - heading_deg) if line_heading_ref_valid else 0.0
                    turn_output = line_recovery_turn(rec_err, hdg_err, measured_gyro_z)
                    target_speed = float(LINE_RECOVERY_SPEED)
                    if base_speed > target_speed:
                        base_speed = max(target_speed, base_speed - SPEED_RAMP_STEP)

        elif track_state == STATE_RIGHT_ANGLE:
            l_delta = int(round(left_pos_counts)) - corner_left_start
            r_delta = int(round(right_pos_counts)) - corner_right_start
            avg_mm = 0.5 * (l_delta / counts_per_mm + r_delta / counts_per_mm)
            approach_done = (avg_mm >= approach_target_mm) or (
                (now_ms - corner_started_at) >= RIGHT_ANGLE_APPROACH_FALLBACK_MS
            )

            if corner_phase == CORNER_APPROACH and approach_done:
                corner_phase = CORNER_STOP
                corner_state_timer = now_ms
                base_speed = 0.0
                target_speed = 0.0
                turn_output = 0.0
                events.append({"ms": now_ms, "event": "CORNER_STOP", "detail": f"mm={avg_mm:.1f}"})

            if corner_phase == CORNER_STOP and (now_ms - corner_state_timer) >= RIGHT_ANGLE_STOP_MS:
                corner_entry_heading = heading_deg
                corner_target_heading = heading_deg + corner_turn_sign * RIGHT_ANGLE_TARGET_ANGLE_DEG
                corner_phase = CORNER_PIVOT
                corner_state_timer = now_ms
                corner_settle_confirm = 0
                events.append(
                    {"ms": now_ms, "event": "CORNER_PIVOT", "detail": f"target={corner_target_heading:.1f}deg"}
                )

            angle_error = corner_target_heading - heading_deg
            turn_progress = (heading_deg - corner_entry_heading) * corner_turn_sign

            if corner_phase == CORNER_PIVOT:
                if rotate_wrong_way(RIGHT_ANGLE_TARGET_ANGLE_DEG * corner_turn_sign, measured_gyro_z):
                    wrong_way_frames += 1
                    if wrong_way_frames >= ROTATE_WRONG_WAY_FRAMES:
                        immediate_stop()
                        safety.notify_yaw_protection(now_ms, "rotate_wrong_direction")
                        abort_reason = f"safety_fault:{safety.fault}"
                        events.append({"ms": now_ms, "event": "SAFETY_STOP", "detail": "wrong_way_pivot"})
                        break
                else:
                    wrong_way_frames = 0

                settled = (
                    abs(angle_error) <= RIGHT_ANGLE_DONE_ERROR_DEG
                    and abs(measured_gyro_z) <= RIGHT_ANGLE_DONE_RATE_DEG_S
                )
                corner_settle_confirm = min(255, corner_settle_confirm + 1) if settled else 0
                if (
                    turn_progress >= RIGHT_ANGLE_SEEK_MIN_TURN_DEG
                    or corner_settle_confirm >= RIGHT_ANGLE_DONE_FRAMES
                ):
                    corner_phase = CORNER_CAPTURE
                    corner_state_timer = now_ms
                    capture_confirm = 0
                    events.append(
                        {"ms": now_ms, "event": "CORNER_CAPTURE", "detail": f"prog={turn_progress:.1f}deg"}
                    )

            if corner_phase == CORNER_APPROACH:
                base_speed = float(RIGHT_ANGLE_APPROACH_SPEED)
                target_speed = base_speed
                turn_output = right_angle_pivot_turn(
                    corner_entry_heading - heading_deg,
                    measured_gyro_z,
                    ROTATE_PID_KP,
                    ROTATE_PID_KD_RATE,
                    RIGHT_ANGLE_CAPTURE_TURN_LIMIT,
                )
            elif corner_phase == CORNER_STOP:
                base_speed = 0.0
                target_speed = 0.0
                turn_output = 0.0
            elif corner_phase == CORNER_PIVOT:
                pivot_turn = True
                base_speed = 0.0
                target_speed = 0.0
                if abs(angle_error) <= RIGHT_ANGLE_DONE_ERROR_DEG:
                    left_cmd = 0
                    right_cmd = 0
                    turn_output = 0.0
                else:
                    err_abs = abs(angle_error)
                    if err_abs < ROTATE_PID_BLEND_ZONE_DEG:
                        spd_lim = rotate_speed_limit(err_abs)
                        min_spd = ROTATE_PID_FINE_MIN_SPEED
                    else:
                        spd_lim = ROTATE_PID_MAX_SPEED
                        min_spd = ROTATE_PID_MIN_SPEED
                    rot_out = clamp_turn(
                        ROTATE_PID_KP * angle_error - ROTATE_PID_KD_RATE * measured_gyro_z,
                        spd_lim,
                    )
                    turn_output = rot_out
                    if rotate_should_coast(angle_error, measured_gyro_z, rot_out, ROTATE_PID_COAST_OUTPUT):
                        left_cmd = 0
                        right_cmd = 0
                    else:
                        mag = max(min_spd, int(abs(rot_out)))
                        des_l = -mag if rot_out > 0.0 else mag
                        des_r = mag if rot_out > 0.0 else -mag
                        left_cmd = slew_command(left_cmd, des_l, ROTATE_SPEED_SLEW_STEP)
                        right_cmd = slew_command(right_cmd, des_r, ROTATE_SPEED_SLEW_STEP)
            else:
                capture_turn = True
                heading_turn = right_angle_pivot_turn(
                    angle_error,
                    measured_gyro_z,
                    RIGHT_ANGLE_CAPTURE_HEADING_KP,
                    RIGHT_ANGLE_CAPTURE_HEADING_KD,
                    RIGHT_ANGLE_CAPTURE_HEADING_LIMIT,
                )
                pose_valid = (
                    turn_progress >= RIGHT_ANGLE_SEEK_MIN_TURN_DEG
                    and abs(angle_error) <= RIGHT_ANGLE_CAPTURE_MAX_ERROR_DEG
                )
                blended = capture_blend_turn(
                    heading_turn,
                    obs.error,
                    pose_valid and obs.line_type == LINE_NORMAL,
                    p["KP"],
                    RIGHT_ANGLE_CAPTURE_LINE_LIMIT,
                    RIGHT_ANGLE_CAPTURE_TURN_LIMIT,
                )
                base_speed = float(RIGHT_ANGLE_CAPTURE_SPEED)
                target_speed = base_speed
                turn_output = capture_heading_priority(
                    angle_error, heading_turn, blended, RIGHT_ANGLE_DONE_ERROR_DEG
                )

                if line_frame_fresh:
                    valid_cap = pose_valid and obs.line_type == LINE_NORMAL and abs(obs.error) <= RIGHT_ANGLE_CAPTURE_LINE_ERROR
                    capture_confirm = min(255, capture_confirm + 1) if valid_cap else 0
                    if capture_confirm >= RIGHT_ANGLE_CAPTURE_CONFIRM_FRAMES:
                        track_state = STATE_LINE_FOLLOW
                        line_error = obs.error
                        line_pid.reset()
                        right_angle_count += 1
                        last_corner_completed_at = now_ms
                        line_heading_ref = heading_deg
                        line_heading_ref_valid = True
                        if corner_enter_ms is not None and corner_time_s is None:
                            corner_time_s = (now_ms - corner_enter_ms) / 1000.0
                        events.append(
                            {
                                "ms": now_ms,
                                "event": "CORNER_DONE",
                                "detail": f"time={corner_time_s or 0.0:.2f}s err={angle_error:.1f}deg",
                            }
                        )

        # ---- Differential motor command mixing ----
        if safety.allows_motor_output() and track_state not in (STATE_IDLE, STATE_FINISHED):
            if not pivot_turn:
                left_cmd = int(round(base_speed + turn_output))
                right_cmd = int(round(base_speed - turn_output))
                if not speed_pid_enabled and not capture_turn and (left_cmd != 0 or right_cmd != 0):
                    left_cmd = max(MOTOR_INNER_MIN, left_cmd)
                    right_cmd = max(MOTOR_INNER_MIN, right_cmd)
            left_cmd = max(MOTOR_SPEED_MIN, min(MOTOR_SPEED_MAX, left_cmd))
            right_cmd = max(MOTOR_SPEED_MIN, min(MOTOR_SPEED_MAX, right_cmd))
        else:
            immediate_stop()

        # ---- 5 ms Wheel Speed PI Loop (app_encoder_motor.c) ----
        cur_left_enc = int(round(left_pos_counts))
        cur_right_enc = int(round(right_pos_counts))
        left_delta_enc = cur_left_enc - left_enc_prev
        right_delta_enc = cur_right_enc - right_enc_prev
        left_enc_prev = cur_left_enc
        right_enc_prev = cur_right_enc

        if speed_pid_enabled and safety.allows_motor_output():
            left_enc_filtered = motor_speed_low_pass(
                left_enc_filtered, float(left_delta_enc), MOTOR_SPEED_FILTER_ALPHA
            )
            right_enc_filtered = motor_speed_low_pass(
                right_enc_filtered, float(right_delta_enc), MOTOR_SPEED_FILTER_ALPHA
            )
            if left_cmd == 0:
                left_speed_pid.reset()
                left_pwm = 0
            else:
                act_l = left_enc_filtered / scale_left
                corr_l = left_speed_pid.compute(float(left_cmd), act_l)
                min_drv_l = MOTOR_SPEED_MIN_DRIVE_PWM if abs(act_l) < MOTOR_SPEED_START_THRESHOLD else 0
                left_pwm = motor_speed_constrain_pwm(left_cmd, int(left_cmd + corr_l), min_drv_l)

            if right_cmd == 0:
                right_speed_pid.reset()
                right_pwm = 0
            else:
                act_r = right_enc_filtered / scale_right
                corr_r = right_speed_pid.compute(float(right_cmd), act_r)
                min_drv_r = MOTOR_SPEED_MIN_DRIVE_PWM if abs(act_r) < MOTOR_SPEED_START_THRESHOLD else 0
                right_pwm = motor_speed_constrain_pwm(right_cmd, int(right_cmd + corr_r), min_drv_r)
        elif safety.allows_motor_output():
            left_pwm = left_cmd
            right_pwm = right_cmd
        else:
            left_pwm = 0
            right_pwm = 0

        # ---- Motor & Differential Kinematics Physics Integration ----
        # Effective wheel steady-state speed scales with PWM and bus voltage ratio
        v_target_l = (left_pwm / 100.0) * ch.max_wheel_speed_mps * v_ratio * ch.left_scale_mismatch
        v_target_r = (right_pwm / 100.0) * ch.max_wheel_speed_mps * v_ratio * ch.right_scale_mismatch
        alpha_m = CONTROL_DT_S / (ch.motor_tau_s + CONTROL_DT_S)
        v_left += alpha_m * (v_target_l - v_left)
        v_right += alpha_m * (v_target_r - v_right)

        v_lin = 0.5 * (v_left + v_right)
        omega_rad_s = (v_right - v_left) / ch.wheel_track_m
        gyro_z = math.degrees(omega_rad_s)

        x += v_lin * math.cos(theta) * CONTROL_DT_S
        y += v_lin * math.sin(theta) * CONTROL_DT_S
        theta += omega_rad_s * CONTROL_DT_S

        left_pos_counts += v_left * CONTROL_DT_S * ch.encoder_counts_per_m
        right_pos_counts += v_right * CONTROL_DT_S * ch.encoder_counts_per_m

        # ---- Collect metrics ----
        if track_state == STATE_LINE_FOLLOW:
            lat_sq_sum += lat_err_mm * lat_err_mm
            sensor_err_sq_sum += line_error * line_error
            metric_frames += 1
            if abs(lat_err_mm) > max_lat_mm:
                max_lat_mm = abs(lat_err_mm)
            if abs(turn_output) >= RIGHT_ANGLE_TURN_LIMIT - 0.1:
                sat_frames += 1
            if line_frame_fresh:
                turn_chatter_sum += abs(turn_output - prev_turn_out)
                turn_chatter_frames += 1
                prev_turn_out = turn_output
            if abs(lat_err_mm) > 2.5:
                cur_sign = 1 if lat_err_mm > 0 else -1
                if prev_lat_sign != 0 and cur_sign != prev_lat_sign:
                    zero_crossings += 1
                prev_lat_sign = cur_sign

        if seg_name == "line_loss_and_sag" and track_state == STATE_LINE_FOLLOW and line_type == LINE_NORMAL:
            if v_ratio < 0.95:
                sag_speeds.append(v_lin)
        elif seg_name == "straight_accel" and s_cur > 0.35 and track_state == STATE_LINE_FOLLOW:
            pre_sag_speeds.append(v_lin)

        # Record telemetry sample for report
        if tick % max(1, record_stride) == 0:
            samples.append(
                TelemetrySample(
                    t_s=round(t_s, 3),
                    x_m=round(x, 4),
                    y_m=round(y, 4),
                    heading_deg=round(math.degrees(theta), 2),
                    gyro_z_deg_s=round(measured_gyro_z, 2),
                    lateral_err_mm=round(lat_err_mm, 2),
                    sensor_error=round(line_error, 3),
                    line_mask=line_mask,
                    line_type=line_type,
                    track_state=track_state,
                    safety_state=safety.state,
                    base_speed=round(base_speed, 2),
                    turn_output=round(turn_output, 2),
                    left_cmd=left_cmd,
                    right_cmd=right_cmd,
                    left_vel_mps=round(v_left, 3),
                    right_vel_mps=round(v_right, 3),
                    voltage_ratio=round(v_ratio, 3),
                    segment=seg_name,
                )
            )

        # ---- Termination checks ----
        # Finish gate sits 0.15 m before tape end so the 85 mm lookahead sensor never runs off-tape
        if s_cur >= trk.total_length_m - 0.15:
            completed = True
            safety.transition_to_finished(now_ms)
            immediate_stop()
            track_state = STATE_FINISHED
            events.append({"ms": now_ms, "event": "FINISH", "detail": f"t={t_s:.2f}s"})
            break

        if abs(lat_err_m) > 0.32 and track_state != STATE_RIGHT_ANGLE:
            immediate_stop()
            abort_reason = "off_track"
            events.append({"ms": now_ms, "event": "ABORT", "detail": "off_track"})
            break

    if not completed and not abort_reason:
        abort_reason = "sim_timeout"

    lap_time_s = samples[-1].t_s if samples else 0.0
    if completed:
        lap_time_s = round(tick * CONTROL_DT_S, 3)

    rmse_mm = math.sqrt(lat_sq_sum / metric_frames) if metric_frames > 0 else 999.0
    sensor_rmse = math.sqrt(sensor_err_sq_sum / metric_frames) if metric_frames > 0 else 3.5
    sat_rate = (sat_frames / metric_frames) if metric_frames > 0 else 0.0
    recovery_rate = (line_loss_recovered / line_loss_events) if line_loss_events > 0 else 1.0

    if pre_sag_speeds and sag_speeds:
        avg_pre = sum(pre_sag_speeds) / len(pre_sag_speeds)
        avg_sag = sum(sag_speeds) / len(sag_speeds)
        sag_drop_pct = max(0.0, (avg_pre - avg_sag) / max(avg_pre, 1e-6) * 100.0)
    else:
        sag_drop_pct = 0.0

    avg_chatter = (turn_chatter_sum / turn_chatter_frames) if turn_chatter_frames > 0 else 0.0

    # Lower score is better; incomplete runs get heavy penalty
    score = (
        (0.0 if completed else 1000.0)
        + rmse_mm * 2.5
        + max_lat_mm * 0.4
        + lap_time_s * 1.5
        + (corner_time_s if corner_time_s is not None else 10.0) * 2.0
        + sat_rate * 40.0
        + avg_chatter * 18.0
        + (1.0 - recovery_rate) * 50.0
    )

    metrics = SimulationMetrics(
        label=label,
        params=dict(p),
        completed=completed,
        abort_reason=abort_reason,
        safety_state=safety.state,
        safety_fault=safety.fault,
        brake_latency_ms=brake_latency_ms,
        final_left_pwm=left_pwm,
        final_right_pwm=right_pwm,
        lap_time_s=round(lap_time_s, 3),
        distance_m=round(s_cur, 3),
        progress_pct=round(min(100.0, (s_cur / max(trk.total_length_m, 1e-6)) * 100.0), 1),
        lateral_rmse_mm=round(rmse_mm, 2),
        sensor_error_rmse=round(sensor_rmse, 3),
        max_deviation_mm=round(max_lat_mm, 2),
        corner_90_detected=(corner_enter_ms is not None),
        corner_90_time_s=round(corner_time_s, 3) if corner_time_s is not None else None,
        cross_passed_cleanly=(cross_seen_full_black and not cross_false_corner),
        line_loss_events=line_loss_events,
        line_loss_recovered=line_loss_recovered,
        line_loss_recovery_rate=round(recovery_rate, 3),
        saturation_rate=round(sat_rate, 4),
        steering_chatter=round(avg_chatter, 3),
        voltage_sag_speed_drop_pct=round(sag_drop_pct, 1),
        oscillation_zero_crossings=zero_crossings,
        composite_score=round(score, 2),
    )
    return SimulationResult(metrics=metrics, samples=samples, events=events)


# ============================================================
# Batch PID Parameter Sweep & Safety Fault Injection Matrix
# ============================================================

DEFAULT_SWEEP_PRESETS: list[tuple[str, dict[str, float]]] = [
    (
        "firmware_default",
        {},  # exact user_tuning.h defaults (KP=3.5, KD=1.5, GDAMP=0.25, VSTR=30, VCUR=24)
    ),
    (
        "tuned_balanced",
        {"KP": 5.5, "KI": 0.0, "KD": 1.8, "GDAMP": 0.16, "VBASE": 30, "VSTR": 36, "VCUR": 27},
    ),
    (
        "aggressive_fast",
        {"KP": 6.4, "KI": 0.0, "KD": 2.2, "GDAMP": 0.14, "VBASE": 32, "VSTR": 42, "VCUR": 31},
    ),
    (
        "underdamped_high_kp",
        {"KP": 32.0, "KI": 0.0, "KD": 0.0, "GDAMP": 0.0, "VBASE": 30, "VSTR": 36, "VCUR": 30},
    ),
    (
        "overdamped_sluggish",
        {"KP": 2.9, "KI": 0.0, "KD": 2.6, "GDAMP": 0.34, "VBASE": 24, "VSTR": 28, "VCUR": 22},
    ),
]


def run_pid_sweep(
    presets: list[tuple[str, dict[str, float]]] | None = None,
    track: CompetitionTrack | None = None,
) -> list[SimulationResult]:
    """Run batch closed-loop evaluations across multiple PID parameter sets."""
    trk = track if track is not None else build_competition_track()
    candidates = presets if presets is not None else DEFAULT_SWEEP_PRESETS
    results = [
        run_closedloop_simulation(overrides, label=name, track=trk)
        for name, overrides in candidates
    ]
    results.sort(key=lambda r: r.metrics.composite_score)
    return results


def run_safety_fault_matrix(track: CompetitionTrack | None = None) -> list[dict[str, Any]]:
    """Run deterministic safety fault injection checks aligned with app_safety.c."""
    trk = track if track is not None else build_competition_track()
    scenarios = [
        (
            "boot_unarmed_lockout",
            "未进入 RUNNING 运动授权态直接尝试驱动（BOOT/READY 电机强制零输出）",
            FaultInjection(name="boot_unarmed_lockout", start_without_safety_arm=True),
            lambda m: (not m.completed)
            and m.safety_state in (SAFETY_BOOT, SAFETY_READY)
            and m.final_left_pwm == 0
            and m.final_right_pwm == 0
            and m.distance_m <= 0.05,
        ),
        (
            "line_lost_600ms_timeout",
            "连续全白丢线 900 ms（超过 USER_LINE_LOST_RECOVERY_MS=600 ms）",
            FaultInjection(name="line_lost_600ms_timeout", force_white_start_ms=1000, force_white_duration_ms=900),
            lambda m: m.safety_state == SAFETY_FAULT
            and m.safety_fault == FAULT_LINE_LOST_TIMEOUT
            and m.final_left_pwm == 0
            and m.final_right_pwm == 0
            and (m.brake_latency_ms is not None and 580 <= m.brake_latency_ms <= 630),
        ),
        (
            "path_fish_frame_expired",
            "鱼眼 I2C 冻结断帧（超过 50 ms Safety 过期门限）",
            FaultInjection(name="path_fish_frame_expired", path_fish_freeze_at_ms=1200),
            lambda m: m.safety_state == SAFETY_FAULT
            and m.safety_fault == FAULT_PATH_FISH_EXPIRED
            and m.final_left_pwm == 0
            and m.final_right_pwm == 0
            and (m.brake_latency_ms is not None and m.brake_latency_ms <= 65),
        ),
        (
            "imu_dropout_immediate_stop",
            "运行中 IMU 陀螺仪失效（当拍 5 ms 内立即切断 PWM）",
            FaultInjection(name="imu_dropout_immediate_stop", imu_fail_at_ms=1500),
            lambda m: m.safety_state == SAFETY_FAULT
            and m.safety_fault == FAULT_SENSOR_ABNORMAL
            and m.final_left_pwm == 0
            and m.final_right_pwm == 0
            and (m.brake_latency_ms is not None and m.brake_latency_ms <= 5),
        ),
        (
            "yaw_runaway_protection",
            "注入 520 deg/s 失控偏航扰动（50 ms 持续确认后偏航保护停车）",
            FaultInjection(
                name="yaw_runaway_protection",
                yaw_disturbance_at_ms=1800,
                yaw_disturbance_rate_deg_s=520.0,
                yaw_disturbance_duration_ms=200,
            ),
            lambda m: m.safety_state == SAFETY_FAULT
            and m.safety_fault == FAULT_YAW_PROTECTION
            and m.final_left_pwm == 0
            and m.final_right_pwm == 0
            and (m.brake_latency_ms is not None and m.brake_latency_ms <= 60),
        ),
    ]

    report_rows: list[dict[str, Any]] = []
    for name, desc, flt, verifier in scenarios:
        res = run_closedloop_simulation({}, label=name, track=trk, fault=flt, max_sim_time_s=6.0)
        m = res.metrics
        passed = bool(verifier(m))
        report_rows.append(
            {
                "scenario": name,
                "description": desc,
                "passed": passed,
                "safety_state": m.safety_state,
                "safety_fault": m.safety_fault,
                "brake_latency_ms": m.brake_latency_ms,
                "final_pwm": [m.final_left_pwm, m.final_right_pwm],
            }
        )
    return report_rows


# ============================================================
# CLI Entry Point
# ============================================================

def _print_summary(sweep: list[SimulationResult], faults: list[dict[str, Any]]) -> None:
    print("=" * 92)
    print("Mspm0_Track_Car · 2D Closed-Loop Simulation & PID Parameter Sweep")
    print("=" * 92)
    header = (
        f"{'Preset':<20} {'Done':<5} {'RMSE(mm)':>8} {'MaxDev':>7} {'Lap(s)':>7} "
        f"{'90°(s)':>7} {'Recov':>6} {'Chatter':>7} {'SagDip':>7} {'Score':>7}"
    )
    print(header)
    print("-" * 100)
    for res in sweep:
        m = res.metrics
        c90 = f"{m.corner_90_time_s:.2f}" if m.corner_90_time_s is not None else "N/A"
        print(
            f"{m.label:<20} {'YES' if m.completed else 'NO':<5} "
            f"{m.lateral_rmse_mm:>8.2f} {m.max_deviation_mm:>7.2f} {m.lap_time_s:>7.2f} "
            f"{c90:>7} {m.line_loss_recovery_rate * 100:>5.0f}% "
            f"{m.steering_chatter:>7.2f} {m.voltage_sag_speed_drop_pct:>6.1f}% {m.composite_score:>7.2f}"
        )
    print("-" * 92)
    passed = sum(1 for row in faults if row["passed"])
    print(f"Safety Fault Injection Matrix: {passed}/{len(faults)} PASSED")
    for row in faults:
        tag = "PASS" if row["passed"] else "FAIL"
        lat = f"{row['brake_latency_ms']} ms" if row["brake_latency_ms"] is not None else "-"
        print(
            f"  [{tag}] {row['scenario']:<26} state={row['safety_state']:<7} "
            f"fault={row['safety_fault']:<18} brake={lat:<7} pwm={row['final_pwm']}"
        )
    print("=" * 92)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="MSPM0G3507 2D closed-loop track-car simulator & offline PID batch evaluator"
    )
    parser.add_argument(
        "--html-out",
        type=Path,
        default=None,
        help="Output path for the zero-CDN offline HTML+SVG report",
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        default=None,
        help="Optional output path for structured JSON metrics",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress console table output",
    )
    args = parser.parse_args(argv)

    track = build_competition_track()
    sweep = run_pid_sweep(track=track)
    faults = run_safety_fault_matrix(track=track)

    if not args.quiet:
        _print_summary(sweep, faults)

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "track": {
                "name": track.name,
                "total_length_m": round(track.total_length_m, 3),
                "control_dt_ms": CONTROL_TICK_MS,
            },
            "sweep": [asdict(r.metrics) for r in sweep],
            "fault_matrix": faults,
        }
        args.json_out.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    if args.html_out is not None:
        from closedloop_report import render_closedloop_html

        args.html_out.parent.mkdir(parents=True, exist_ok=True)
        html_text = render_closedloop_html(track, sweep, faults)
        args.html_out.write_text(html_text, encoding="utf-8")
        if not args.quiet:
            print(f"Offline HTML+SVG report written to: {args.html_out}")

    all_faults_ok = all(row["passed"] for row in faults)
    any_completed = any(r.metrics.completed for r in sweep)
    return 0 if (all_faults_ok and any_completed) else 1


if __name__ == "__main__":
    raise SystemExit(main())
