"""Regression & C-parity tests for the offline 2D closed-loop track-car simulator."""

from __future__ import annotations

import json
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HOST = ROOT / "host"
if str(HOST) not in sys.path:
    sys.path.insert(0, str(HOST))

import closedloop_report  # noqa: E402
import closedloop_sim as sim  # noqa: E402
from param_schema import PARAMS  # noqa: E402


def _compile_and_run_c(source: str, extra_sources: list[Path] | None = None) -> subprocess.CompletedProcess:
    with tempfile.TemporaryDirectory(prefix="closedloop_c_parity_") as tmpdir:
        tmp_c = Path(tmpdir) / "parity_check.c"
        exe = Path(tmpdir) / "parity_check.exe"
        tmp_c.write_text(source, encoding="utf-8")
        cmd = [
            "gcc",
            "-std=c99",
            "-Wall",
            "-Wextra",
            "-I",
            str(ROOT),
            "-I",
            str(ROOT / "APP" / "Inc"),
            "-I",
            str(ROOT / "BSP" / "Inc"),
            "-I",
            str(ROOT / "TASK"),
            str(tmp_c),
        ]
        if extra_sources:
            cmd.extend(str(p) for p in extra_sources)
        cmd.extend(["-o", str(exe), "-lm"])
        comp = subprocess.run(
            cmd,
            check=False,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            cwd=ROOT,
        )
        if comp.returncode != 0:
            return comp
        return subprocess.run(
            [str(exe)],
            check=False,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            cwd=ROOT,
        )


class FirmwareCParityTests(unittest.TestCase):
    """Cross-verify simulator control helpers against real C firmware headers/sources."""

    def test_track_logic_and_pid_match_c_firmware_outputs(self):
        c_src = r"""
        #include <stdio.h>
        #include "TASK/track_logic.h"
        #include "APP/Inc/motor_speed_logic.h"
        #include "APP/Inc/safety_logic.h"
        #include "APP/Inc/app_pid.h"

        int main(void) {
            uint16_t masks[] = {0x000u, 0x060u, 0x00Cu, 0x300u, 0x03Fu, 0xFFFu, 0x801u};
            for (int i = 0; i < 7; ++i) {
                track_line_observation_t obs = Track_ClassifyLine12(masks[i], -1.25f, 6u);
                printf("OBS %u %d %.6f %u\n",
                       (unsigned)masks[i], (int)obs.type, obs.error, (unsigned)obs.black_count);
            }
            printf("DAMP %.6f\n", Track_LineTurn_WithGyroDamping(4.2f, -18.5f, 0.25f));
            printf("PIVOT %.6f\n", Track_RightAngle_PivotTurn(22.0f, 15.0f, 0.80f, 0.08f, 18.0f));
            printf("RECOV %.6f\n", Track_LineRecoveryTurn(1.5f, -8.0f, 4.0f, 1.5f, 0.30f, 0.06f, 6.0f, 10.0f));
            printf("PWM %d %d %d\n",
                   (int)Motor_Speed_ConstrainPwm(20, 12, 24),
                   (int)Motor_Speed_ConstrainPwm(-20, -10, 24),
                   (int)Motor_Speed_ConstrainPwm(0, 50, 24));

            bsp_pid_t pid;
            Pid_Init(&pid, 3.5f, 0.1f, 1.5f, 50.0f, 30.0f);
            pid.deriv_alpha = 0.6f;
            float targets[] = {1.2f, 0.8f, -0.4f, -0.9f};
            for (int i = 0; i < 4; ++i) {
                float out = Pid_Compute(&pid, targets[i], 0.0f);
                printf("PID %d %.6f\n", i, out);
            }

            safety_health_t h = {true, true, false, 100u};
            printf("SAFE %d %d\n",
                   (int)Safety_Logic_Check(150u, &h, 50u),
                   (int)Safety_Logic_Check(151u, &h, 50u));
            return 0;
        }
        """
        res = _compile_and_run_c(c_src, extra_sources=[ROOT / "APP" / "Src" / "app_pid.c"])
        self.assertEqual(res.returncode, 0, res.stderr + res.stdout)

        type_map = {
            0: sim.LINE_NORMAL,
            1: sim.LINE_LEFT_CORNER,
            2: sim.LINE_RIGHT_CORNER,
            3: sim.LINE_LOST,
            4: sim.LINE_INVALID,
        }
        pid = sim.FirmwarePID(3.5, 0.1, 1.5, 50.0, 30.0, deriv_alpha=0.6)
        pid_targets = [1.2, 0.8, -0.4, -0.9]

        for line in res.stdout.strip().splitlines():
            toks = line.split()
            tag = toks[0]
            if tag == "OBS":
                mask = int(toks[1])
                c_type = type_map[int(toks[2])]
                c_err = float(toks[3])
                c_bc = int(toks[4])
                py_obs = sim.classify_line12(mask, -1.25, 6)
                self.assertEqual(py_obs.line_type, c_type)
                self.assertAlmostEqual(py_obs.error, c_err, places=4)
                self.assertEqual(py_obs.black_count, c_bc)
            elif tag == "DAMP":
                self.assertAlmostEqual(
                    sim.line_turn_with_gyro_damping(4.2, -18.5, 0.25), float(toks[1]), places=4
                )
            elif tag == "PIVOT":
                self.assertAlmostEqual(
                    sim.right_angle_pivot_turn(22.0, 15.0, 0.80, 0.08, 18.0), float(toks[1]), places=4
                )
            elif tag == "RECOV":
                self.assertAlmostEqual(
                    sim.line_recovery_turn(1.5, -8.0, 4.0), float(toks[1]), places=4
                )
            elif tag == "PWM":
                self.assertEqual(sim.motor_speed_constrain_pwm(20, 12, 24), int(toks[1]))
                self.assertEqual(sim.motor_speed_constrain_pwm(-20, -10, 24), int(toks[2]))
                self.assertEqual(sim.motor_speed_constrain_pwm(0, 50, 24), int(toks[3]))
            elif tag == "PID":
                idx = int(toks[1])
                self.assertAlmostEqual(pid.compute(pid_targets[idx], 0.0), float(toks[2]), places=4)
            elif tag == "SAFE":
                self.assertEqual(int(toks[1]), 0)  # 150-100 == 50 OK
                self.assertEqual(int(toks[2]), 1)  # 151-100 > 50 EXPIRED


class TrackGeometryAndSensorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.track = sim.build_competition_track()

    def test_track_contains_all_five_competition_elements(self):
        segments = {p.segment for p in self.track.points}
        self.assertEqual(
            segments,
            {"straight_accel", "s_curve", "cross_intersection", "right_angle_90", "line_loss_and_sag"},
        )
        self.assertGreater(self.track.total_length_m, 4.5)
        self.assertTrue(any(not p.tape_visible for p in self.track.points))
        self.assertGreaterEqual(len(self.track.crossbars), 1)
        self.assertGreaterEqual(len(self.track.sag_zones), 1)

    def test_crossbar_produces_full_black_mask_on_centered_sensor_bar(self):
        # Sensor bar centered at (3.15, 0.0) facing +x sits directly on vertical crossbar
        cb = self.track.crossbars[0]
        hits = 0
        for i in range(12):
            y_off = -(-5.5 + i) * 0.010
            if self.track.is_black_at(cb.x1, y_off):
                hits += 1
        self.assertEqual(hits, 12)

    def test_voltage_sag_zone_reduces_ratio_inside_window_only(self):
        z = self.track.sag_zones[0]
        self.assertEqual(self.track.voltage_ratio_at(0.2), 1.0)
        self.assertLess(self.track.voltage_ratio_at(0.5 * (z.s_start + z.s_end)), 0.85)
        self.assertEqual(self.track.voltage_ratio_at(z.s_end + 0.1), 1.0)


class SafetyGateUnitTests(unittest.TestCase):
    def test_lifecycle_and_fault_recovery(self):
        gate = sim.SafetyGate(path_fish_timeout_ms=50)
        self.assertEqual(gate.state, sim.SAFETY_BOOT)
        self.assertFalse(gate.allows_motor_output())
        self.assertFalse(gate.transition_to_running())

        gate.notify_path_fish_frame(0, True)
        self.assertEqual(gate.state, sim.SAFETY_BOOT)
        gate.notify_path_fish_frame(10, True)
        self.assertEqual(gate.state, sim.SAFETY_READY)
        self.assertFalse(gate.allows_motor_output())

        self.assertTrue(gate.transition_to_running())
        self.assertTrue(gate.control_tick(55))
        self.assertTrue(gate.allows_motor_output())

        # Frame expires at 10 + 51 = 61 ms
        self.assertFalse(gate.control_tick(61))
        self.assertEqual(gate.state, sim.SAFETY_FAULT)
        self.assertEqual(gate.fault, sim.FAULT_PATH_FISH_EXPIRED)
        self.assertFalse(gate.allows_motor_output())

        # Manual clear returns to READY, still cutting motor until explicit start
        gate.clear_fault()
        self.assertEqual(gate.state, sim.SAFETY_READY)
        self.assertEqual(gate.fault, sim.FAULT_NONE)
        self.assertFalse(gate.allows_motor_output())

    def test_finished_hold_transitions_back_to_ready_after_1000ms(self):
        gate = sim.SafetyGate()
        gate.notify_path_fish_frame(0, True)
        gate.notify_path_fish_frame(10, True)
        gate.transition_to_running()
        gate.transition_to_finished(1000)
        self.assertEqual(gate.state, sim.SAFETY_FINISHED)
        self.assertFalse(gate.control_tick(1999))
        self.assertEqual(gate.state, sim.SAFETY_FINISHED)
        self.assertFalse(gate.control_tick(2000))
        self.assertEqual(gate.state, sim.SAFETY_READY)


class ClosedLoopDynamicsAndSweepTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.track = sim.build_competition_track()
        cls.sweep = sim.run_pid_sweep(track=cls.track)
        cls.by_label = {r.metrics.label: r for r in cls.sweep}
        cls.faults = sim.run_safety_fault_matrix(track=cls.track)

    def test_firmware_default_completes_all_track_elements(self):
        m = self.by_label["firmware_default"].metrics
        self.assertTrue(m.completed, f"firmware_default failed: {m.abort_reason}")
        self.assertTrue(m.cross_passed_cleanly)
        self.assertTrue(m.corner_90_detected)
        self.assertIsNotNone(m.corner_90_time_s)
        self.assertGreater(m.corner_90_time_s, 0.5)
        self.assertLess(m.corner_90_time_s, 3.5)
        self.assertGreaterEqual(m.line_loss_events, 1)
        self.assertAlmostEqual(m.line_loss_recovery_rate, 1.0, places=3)
        self.assertEqual(m.final_left_pwm, 0)
        self.assertEqual(m.final_right_pwm, 0)

    def test_tuned_presets_improve_over_conservative_default(self):
        fw = self.by_label["firmware_default"].metrics
        bal = self.by_label["tuned_balanced"].metrics
        fast = self.by_label["aggressive_fast"].metrics
        slow = self.by_label["overdamped_sluggish"].metrics
        osc = self.by_label["underdamped_high_kp"].metrics

        self.assertTrue(bal.completed and fast.completed and slow.completed and osc.completed)
        self.assertLess(bal.lateral_rmse_mm, fw.lateral_rmse_mm)
        self.assertLess(bal.lap_time_s, fw.lap_time_s)
        self.assertLess(fast.lap_time_s, bal.lap_time_s)
        self.assertGreater(slow.lateral_rmse_mm, fw.lateral_rmse_mm)
        self.assertGreater(osc.steering_chatter, bal.steering_chatter * 2.0)

    def test_speed_pi_mitigates_voltage_sag_compared_to_open_loop(self):
        # Evaluate on tuned speed profile (VCUR=30 > MOTOR_INNER_MIN=24) so open-loop completes cleanly
        # and the comparison isolates wheel-speed PI voltage-sag rejection.
        sag_params = {"KP": 5.5, "KD": 1.8, "GDAMP": 0.16, "VBASE": 32, "VSTR": 36, "VCUR": 30}
        closed = sim.run_closedloop_simulation(sag_params, label="cl", track=self.track, use_speed_pid=True)
        open_lp = sim.run_closedloop_simulation(sag_params, label="ol", track=self.track, use_speed_pid=False)
        self.assertTrue(closed.metrics.completed, f"closed failed: {closed.metrics.abort_reason}")
        self.assertTrue(open_lp.metrics.completed, f"open_loop failed: {open_lp.metrics.abort_reason}")
        self.assertLess(
            closed.metrics.voltage_sag_speed_drop_pct,
            open_lp.metrics.voltage_sag_speed_drop_pct,
        )

    def test_param_normalization_matches_schema_bounds(self):
        defaults = sim.default_firmware_params()
        for name, info in PARAMS.items():
            self.assertAlmostEqual(defaults[name], float(info["default"]), places=6)
        clamped = sim.normalize_params({"KP": 999.0, "GDAMP": -5.0, "VSTR": 200})
        self.assertAlmostEqual(clamped["KP"], float(PARAMS["KP"]["max"]))
        self.assertAlmostEqual(clamped["GDAMP"], float(PARAMS["GDAMP"]["min"]))
        self.assertAlmostEqual(clamped["VSTR"], float(PARAMS["VSTR"]["max"]))

    def test_deterministic_repeatability(self):
        r1 = sim.run_closedloop_simulation({"KP": 5.5, "KD": 1.8}, label="det", track=self.track)
        r2 = sim.run_closedloop_simulation({"KP": 5.5, "KD": 1.8}, label="det", track=self.track)
        self.assertEqual(r1.metrics, r2.metrics)

    def test_all_safety_fault_injections_pass(self):
        self.assertEqual(len(self.faults), 5)
        for row in self.faults:
            with self.subTest(scenario=row["scenario"]):
                self.assertTrue(row["passed"], f"fault scenario failed: {row}")
                self.assertEqual(row["final_pwm"], [0, 0])

    def test_offline_html_svg_report_and_cli_zero_cdn(self):
        with tempfile.TemporaryDirectory(prefix="closedloop_report_") as tmpdir:
            html_path = Path(tmpdir) / "report.html"
            json_path = Path(tmpdir) / "metrics.json"
            rc = sim.main(
                ["--html-out", str(html_path), "--json-out", str(json_path), "--quiet"]
            )
            self.assertEqual(rc, 0)
            self.assertTrue(html_path.exists())
            self.assertTrue(json_path.exists())

            html_text = html_path.read_text(encoding="utf-8")
            self.assertIn("<!DOCTYPE html>", html_text)
            self.assertGreaterEqual(html_text.count("<svg"), 3)
            for label in ("firmware_default", "tuned_balanced", "aggressive_fast", "underdamped_high_kp", "overdamped_sluggish"):
                self.assertIn(label, html_text)
            for elem in ("直线加速", "连续 S 弯", "十字交叉", "90° 直角弯", "短时丢线"):
                self.assertIn(elem, html_text)
            for fault in ("boot_unarmed_lockout", "line_lost_600ms_timeout", "path_fish_frame_expired", "imu_dropout_immediate_stop", "yaw_runaway_protection"):
                self.assertIn(fault, html_text)

            # Strict zero-CDN check: no external http/https resource links
            self.assertIsNone(re.search(r'https?://', html_text, re.IGNORECASE))
            self.assertNotIn("<script", html_text.lower())

            data = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(len(data["sweep"]), 5)
            self.assertEqual(len(data["fault_matrix"]), 5)
            self.assertTrue(all(f["passed"] for f in data["fault_matrix"]))


if __name__ == "__main__":
    unittest.main()
