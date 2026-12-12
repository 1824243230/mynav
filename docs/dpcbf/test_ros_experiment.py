"""Offline checks for ros_experiment.py. No ROS master or message packages needed."""

import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace

if __package__:
    from .ros_experiment import (ArrivalMonitor, clearance, coverage, diagnostics,
                                 endpoint_errors, rolling_passage, spline_xy, travel)
else:
    from ros_experiment import (ArrivalMonitor, clearance, coverage, diagnostics,
                                endpoint_errors, rolling_passage, spline_xy, travel)


def obstacle(x, y, vx=0.0, vy=0.0, radius=0.35):
    return SimpleNamespace(x=x, y=y, vx=vx, vy=vy, radius=radius)


class ClearanceTests(unittest.TestCase):
    def test_negative_margin_between_safe_odometry_samples(self):
        # The two centers coincide at t=1. Neither endpoint is in collision.
        path = [(0, 0, 0), (2, 2, 0)]
        frames = [(0, [obstacle(1, 1, vy=-1)])]
        result = clearance(path, frames, 0.35, 1.05, 2)
        self.assertAlmostEqual(result["closest"], 0.0)
        self.assertAlmostEqual(result["min_margin"], -0.735)
        self.assertAlmostEqual(result["obstacle_coverage_s"], 2.0)

    def test_coverage_clips_to_trial_and_excludes_stale_gaps(self):
        path = [(10, 0, 0), (10.5, 0, 0), (11, 0, 0)]
        # The extrapolated target would reach the car at t=10.6, after expiry.
        frames = [(9.9, []), (10.1, [obstacle(1, 0, vx=-2)]), (10.8, [])]
        result = clearance(path, frames, 0.1, 1.0, 0.3)
        self.assertAlmostEqual(result["obstacle_coverage_s"], 0.6)
        self.assertAlmostEqual(result["closest"], 0.4)
        self.assertAlmostEqual(result["min_margin"], -0.05)

    def test_larger_object_controls_margin_even_if_farther_away(self):
        path = [(0, 0, 0), (1, 1, 0)]
        frames = [(0, [obstacle(1, 0, vx=1, radius=0.1),
                       obstacle(0, 1.2, vx=1, radius=0.6)])]
        result = clearance(path, frames, 0.3, 1.1, 1)
        self.assertEqual(result["max_visible"], 2)
        self.assertAlmostEqual(result["closest"], 1.0)
        self.assertAlmostEqual(result["min_margin"], 0.21)

    def test_live_empty_snapshots_differ_from_missing_data(self):
        path = [(0, 0, 0), (1, 1, 0)]
        live = clearance(path, [(0, []), (0.5, [])], 0.35, 1.05, 0.5)
        missing = clearance(path, [], 0.35, 1.05, 0.5)
        self.assertEqual(live["obstacle_coverage_s"], 1.0)
        self.assertEqual(missing["obstacle_coverage_s"], 0.0)
        self.assertIsNone(live["min_margin"])
        self.assertIsNone(missing["min_margin"])

    def test_stopped_and_hold_cover_independent_parts_of_an_odometry_step(self):
        # Measured speed reaches 0.05 at t=11. Hold ends while the vehicle
        # is still moving. The relative position is (11.25 - t, 0).
        path = [(10, 2, 3, 0.1), (12, 2.1, 3, 0.0)]
        frames = [(10, [obstacle(3.25, 3, vx=-0.95, radius=0.25)])]
        holds = [(10.6, True), (10.9, False)]
        result = clearance(path, frames, 0.25, 1.0, 2, holds)
        self.assertAlmostEqual(result["negative_margin_s"], 1.0)
        self.assertAlmostEqual(result["stopped_negative_margin_s"], 0.75)
        self.assertAlmostEqual(result["hold_negative_margin_s"], 0.15)
        self.assertAlmostEqual(result["hold_min_margin"], -0.15)
        self.assertAlmostEqual(result["stopped_min_margin"], -0.5)
        event = result["worst_event"]
        self.assertTrue(event["stopped"])
        self.assertFalse(event["hold"])
        self.assertAlmostEqual(event["time_s"], 1.25)
        self.assertAlmostEqual(event["robot_speed"], 0.0375)
        self.assertAlmostEqual(event["robot_xy"][0], 2.0625)
        self.assertAlmostEqual(event["obstacle_xy"][0], 2.0625)
        self.assertEqual(event["obstacle_velocity"], [-0.95, 0])
        self.assertEqual(event["obstacle_radius"], 0.25)
        self.assertTrue(result["hold_worst_event"]["hold"])
        self.assertFalse(result["hold_worst_event"]["stopped"])

    def test_simultaneous_violations_are_not_double_counted(self):
        path = [(4, 0, 0, 0), (5, 0, 0, 0), (6, 0, 0, 0)]
        # Two overlapping violations [4.25, 5.25] and [4.75, 5.75].
        frames = [(4, [obstacle(0.75, 0, vx=-1, radius=0.25),
                       obstacle(1.25, 0, vx=-1, radius=0.25)])]
        result = clearance(path, frames, 0.25, 1.0, 2, [(3, True), (5, True)])
        for key in ("negative_margin_s", "stopped_negative_margin_s", "hold_negative_margin_s"):
            self.assertAlmostEqual(result[key], 1.5)
        self.assertIsNone(result["post_arrival_worst_event"])

    def test_constant_gap_between_physical_and_inflated_radii(self):
        path = [(0, 0, 0, 0.05), (1, 0, 0, 0.05)]
        result = clearance(path, [(0, [obstacle(0.72, 0)])], 0.35, 1.05, 0.4)
        self.assertAlmostEqual(result["stopped_min_margin"], -0.015)
        self.assertAlmostEqual(result["stopped_worst_event"]["physical_gap"], 0.02)
        self.assertAlmostEqual(result["stopped_negative_margin_s"], 0.4)
        self.assertIsNone(result["hold_min_margin"])


class ArrivalMonitorTests(unittest.TestCase):
    def test_default_stops_after_one_continuous_second(self):
        monitor = ArrivalMonitor(1, 2, 0)
        self.assertFalse(monitor.update(1, 1, 2, 0, 0))
        self.assertFalse(monitor.update(1.4, 1, 2, 0, 0.2))
        self.assertFalse(monitor.update(1.5, 1, 2, 0, 0))
        self.assertFalse(monitor.update(2.4, 1, 2, 0, 0))
        self.assertTrue(monitor.update(2.5, 1, 2, 0, 0))
        self.assertEqual(monitor.arrival, 2.5)

    def test_arrival_does_not_hide_a_later_collision(self):
        monitor = ArrivalMonitor(1, 2, 2)
        path = [(t, 1, 2, 0, 0) for t in (10, 11, 12, 13)]
        self.assertEqual([monitor.update(*row) for row in path], [False, False, False, True])
        self.assertEqual(monitor.arrival, 11)
        frames = [(10, [obstacle(1, 0, vy=1)])]
        before = clearance(path[:2], frames, 0.35, 1, 3)
        self.assertGreater(before["min_margin"], 0)
        full = clearance(path, frames, 0.35, 1, 3, arrival=monitor.arrival)
        self.assertAlmostEqual(full["min_margin"], -0.7)
        self.assertAlmostEqual(full["post_arrival_min_margin"], -0.7)
        self.assertAlmostEqual(full["post_arrival_negative_margin_s"], 1.4)
        self.assertAlmostEqual(full["post_arrival_worst_event"]["time_s"], 2)
        self.assertTrue(full["worst_event"]["post_arrival"])

    def test_extra_observation_keeps_first_arrival_when_vehicle_moves(self):
        monitor = ArrivalMonitor(1, 2, 3)
        for stamp in (10, 11):
            self.assertFalse(monitor.update(stamp, 1, 2, 0, 0))
        self.assertFalse(monitor.update(13, 2, 2, 1, 0))
        self.assertIsNone(monitor.stopped_since)
        self.assertTrue(monitor.update(14, 2, 2, 0, 0))
        self.assertEqual(monitor.arrival, 11)
        for invalid in (-1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                ArrivalMonitor(1, 2, invalid)


def stamp(seconds):
    return SimpleNamespace(to_sec=lambda: seconds)


def curve(traj_id=7, offset=0):
    # Cubic control points reproducing x=t, y=t² for 0<=t<=3. The spans
    # have lengths 1 and 2 and the absolute start differs from knot zero.
    points = [(0, 0), (1/3, 0), (4/3, 1), (7/3, 5), (3, 9)]
    return SimpleNamespace(traj_id=traj_id, order=3, start_time=stamp(10),
                           knots=[-1, -1, -1, -1, 0, 2, 2, 2, 2],
                           pos_pts=[SimpleNamespace(x=x+offset, y=y) for x, y in points])


def plan(start, horizon, x, y, traj_id=7):
    return SimpleNamespace(traj_id=traj_id, header=SimpleNamespace(stamp=stamp(start)),
                           horizon=horizon, predicted_end=SimpleNamespace(x=x, y=y))


class EndpointTests(unittest.TestCase):
    def test_nonuniform_cubic_at_knot_both_spans_and_clamped_ends(self):
        for stamp_s, t in [(9, 0), (10.5, 0.5), (11, 1), (11.5, 1.5), (13, 3), (14, 3)]:
            with self.subTest(stamp=stamp_s):
                x, y = spline_xy(curve(), stamp_s)
                self.assertAlmostEqual(x, t)
                self.assertAlmostEqual(y, t*t)

    def test_paired_errors_use_matching_trajectory_and_interpolated_ground_truth(self):
        path = [(11.47, 1.2, 2.55), (11.53, 1.8, 2.95), (11.96, 2.9, 4), (12, 3, 4)]
        forecasts = [plan(10, 1.5, 1.2, 2.75), plan(10, 2, 3, 4)]
        # A later replan must not replace the original nominal forecast.
        curves = [(10, curve()), (11.3, curve(traj_id=8, offset=100))]
        result = endpoint_errors(path, forecasts, curves)
        self.assertEqual(result["endpoint_pairs"], 2)
        self.assertAlmostEqual(result["nominal_mean_error_m"], 0.75)
        self.assertAlmostEqual(result["predicted_mean_error_m"], 0.15)

    def test_skip_gaps_missing_trajectories_and_out_of_range_forecasts(self):
        path = [(11, 0, 0), (11.5, 0, 0), (11.56, 0, 0)]
        forecasts = [plan(10, t, 0, 0) for t in (0.9, 1.2, 2.0)]
        forecasts.append(plan(10, 1.53, 0, 0, traj_id=99))
        result = endpoint_errors(path, forecasts, [(10, curve())])
        self.assertEqual(result["endpoint_pairs"], 0)
        self.assertIsNone(result["nominal_mean_error_m"])
        self.assertIsNone(result["predicted_mean_error_m"])


class DiagnosticTests(unittest.TestCase):
    def test_clipped_durations_duplicate_hold_messages_and_finite_minima(self):
        nominal = SimpleNamespace(reason="nominal", active=False, braking=False, cost=0,
                                  margin=math.inf, budget_margin=math.inf,
                                  applied_margin=math.inf, min_h=math.inf)
        correction = SimpleNamespace(reason="corrected", active=True, braking=False, cost=3,
                                     margin=0.8, budget_margin=-0.3, applied_margin=0, min_h=-0.2)
        hold = SimpleNamespace(reason="hold", active=True, braking=True, cost=math.inf,
                               margin=math.nan, budget_margin=math.nan,
                               applied_margin=math.nan, min_h=math.nan)
        # Reports expire after 0.1 s. Unobserved intervals are [0.18,0.24]
        # and [0.34,0.39]. The hold topic stays latched across these gaps.
        reports = [(-0.04, nominal), (0.03, correction), (0.08, correction),
                   (0.24, hold), (0.39, nominal), (0.41, hold)]
        holds = [(-1, True), (0.03, True), (0.12, False), (0.25, True), (0.28, True)]
        result = diagnostics(0, 0.4, reports, holds)
        for reason, duration in {"nominal": 0.04, "corrected": 0.15, "hold": 0.1}.items():
            self.assertAlmostEqual(result["reason_seconds"][reason], duration)
        self.assertAlmostEqual(result["status_gap_seconds"], 0.11)
        self.assertAlmostEqual(result["active_seconds"], 0.25)
        self.assertAlmostEqual(result["braking_seconds"], 0.1)
        self.assertAlmostEqual(result["correction_cost_integral"], 0.45)
        self.assertEqual(result["hold_count"], 2)
        self.assertAlmostEqual(result["hold_seconds"], 0.27)
        self.assertEqual(result["min_dpcbf_margin"], 0.8)
        self.assertEqual(result["min_budget_margin"], -0.3)
        self.assertEqual(result["min_applied_margin"], 0)
        self.assertEqual(result["min_h"], -0.2)

    def test_no_reports_indicates_missing_coverage(self):
        result = diagnostics(12, 14, [], [])
        self.assertEqual(result["status_gap_seconds"], 2)
        self.assertEqual(result["reason_seconds"], {})
        self.assertIsNone(result["min_dpcbf_margin"])
        self.assertEqual(result["hold_count"], 0)


class TravelTests(unittest.TestCase):
    def test_stops_follow_active_goal(self):
        # A stop spanning two different distant goals still counts once.
        goals = [(0, 5, 0, 0), (2.2, 8, 0, 0), (3, 0, 0, 0)]
        path = [(t, 0, 0, v, 0) for t, v in
                [(0, 0), (1, 0), (1.2, .2), (2, .05), (3, .05), (5, 0)]]
        result = travel(path, goals, 4.5)
        self.assertEqual(result["stop_count"], 1)
        self.assertAlmostEqual(result["startup_s"], 1.1)
        self.assertAlmostEqual(result["stop_s"], 1.)
        self.assertAlmostEqual(result["creep_s"], .95)
        # Crossing into the goal circle removes 0.35 s at the end.
        result = travel([(0, -1, 0, .3), (1, -1, 0, .05), (2, 0, 0, .05)],
                        [(0, 0, 0, 0)], None)
        self.assertAlmostEqual(result["stop_s"], .65)

    def test_stop_boundaries_and_rearming(self):
        def count(times):
            return travel([(t, 0, 0, v) for t, v in times], [(0, 5, 0, 0)], None)["stop_count"]
        for duration, expected in ((.49, 0), (.499999999, 0), (.5, 1)):
            self.assertEqual(count([(0, .21), (.2, .05), (.2 + duration, .05)]), expected)
        for top, expected in ((.1, 1), (.11, 2)):
            self.assertEqual(count([(0, .3), (.1, .05), (1, .05), (1.1, top),
                                    (1.4, top), (1.5, .05), (2, .05)]), expected)

    def test_unobserved_crossing_rejects_trial(self):
        path = [(i / 10, 0, 0) for i in range(11)]
        self.assertEqual(coverage(path, [(0, []), (.5, [])], .5)["gaps_ns"], [])
        epoch = 1_700_000_000
        self.assertFalse(coverage([(epoch+t, x, y) for t, x, y in path],
                                  [(epoch, []), (epoch+.500000001, [])], .5)["coverage_ns"])
        self.assertEqual(coverage(path, [(0, []), (.500000001, [])], .5)["gaps_ns"],
                         [[500000000, 500000001]])
        self.assertEqual(coverage(path, [(.1, [])], .7)["gaps_ns"],
                         [[0, 100000000], [800000000, 1000000000]])
        self.assertEqual(coverage(path[:3] + path[4:], [(0, [])], 1)["gaps_ns"],
                         [[200000000, 400000000]])

    def test_invalid_snapshot_cuts_off_previous_and_invalid_odometry_splits_edges(self):
        path = [(10+i/10, 0., 0.) for i in range(11)]
        for bad in (None, [obstacle(0, 0, radius=-1)], [obstacle(0, 0, vx=math.nan)]):
            frames = [(10., []), (10.3, bad), (10.6, []), (10.9, [])]
            self.assertEqual(coverage(path, frames, 1.)["gaps_ns"],
                             [[10300000000, 10600000000]])
            self.assertAlmostEqual(clearance(path, frames, .35, 1.05, 1.)["obstacle_coverage_s"], .7)
        path[4]=(10.4,math.nan,0.)
        self.assertEqual(coverage(path, [(10., [])], 1.)["gaps_ns"],
                         [[10300000000, 10500000000]])


class RollingTests(unittest.TestCase):
    def setUp(self):
        # Start the obstacle clock 1 s after reporting starts. Neither the
        # car nor the obstacle reaches the crossing on a sampling tick.
        self.path, self.frames = [], []
        for i in range(341):
            t = i / 20
            moving = max(0., t - 1.)
            dx = min(9., .7 * moving)
            speed = .7 if 1 <= t and dx < 9 else 0.
            self.path.append((100 + t, -45 + dx, 0., speed, 0.))
            angle = min(math.pi, moving * 1.25 / 3)
            obj = obstacle(-41.2, -3 * math.cos(angle), vy=1.25 * math.sin(angle))
            self.frames.append((100 + t, [obj]))

    def evaluate(self, holds=(), **overrides):
        report = clearance(self.path, self.frames, .35, 1.05, .3)
        report.update(coverage(self.path, self.frames, .3))
        report.update(travel(self.path, [(100, -36, 0, 0)], 115))
        report.update(robot_radius=.35, safety_scale=1.05, hold_events=holds)
        report.update(overrides)
        return rolling_passage(self.path, self.frames, report, 1.)

    def test_roll_behind_crossing(self):
        result = self.evaluate(holds=[(113.9, True)])
        self.assertTrue(result["ok"], result)
        self.assertAlmostEqual(result["motion_s"], 1.)
        self.assertAlmostEqual(result["nominal_crossing_s"], 4.8)
        self.assertAlmostEqual(result["obstacle_crossing_s"], 1 + 3*math.pi/2.5, places=5)
        self.assertLess(result["obstacle_entry_s"], result["nominal_crossing_s"])
        self.assertGreater(result["obstacle_exit_s"], result["nominal_crossing_s"])
        self.assertAlmostEqual(result["vehicle_crossing_s"], 1 + 3.8/.7)
        self.assertGreater(result["pass_margin_m"], 0)
        self.assertTrue(result["passed_behind"])
        self.assertTrue(result["nominal_conflict"])

    def test_reject_no_nominal_conflict_or_earlier_pass(self):
        for _, objects in self.frames:
            objects[0].x = -39.
        result = self.evaluate()
        self.assertFalse(result["ok"])
        self.assertFalse(result["nominal_conflict"])
        # Crossing early, reversing, then passing behind cannot win.
        for _, objects in self.frames:
            objects[0].x = -41.2
        self.path[50] = (102.5, -41., 0., 1., 0.)
        result = self.evaluate()
        self.assertLess(result["vehicle_crossing_s"], result["obstacle_crossing_s"])
        self.assertFalse(result["passed_behind"])
        self.assertFalse(result["ok"])

    def test_reject_hold_stop_intrusion_or_incomplete_sweep(self):
        for change in (dict(holds=[(103, True), (103.1, False)]), dict(stop_count=1),
                       dict(min_margin=-.01), dict(negative_margin_s=.001)):
            with self.subTest(change=change):
                self.assertFalse(self.evaluate(**change)["ok"])
        self.frames[95][1].clear()
        self.assertFalse(self.evaluate()["ok"])
        del self.frames[92:98]  # 50 ms unobserved despite over 99% coverage
        self.assertFalse(self.evaluate()["ok"])


class ComparisonTests(unittest.TestCase):
    here = Path(__file__).resolve().parent
    schedule = json.loads((here / "rviz_goals.json").read_text())

    def trial(self, stops, arrival):
        end = 80 if arrival is None else arrival + 12
        arrived = arrival is not None
        return dict(stop_version=1, scenario="replay", traffic_level=4, traffic_forecast=True,
                    bicycle=True, watch_parked=True, enable_tcbs=False, yaw_weight=100.,
                    traffic_scale=1., robot_radius=.35, safety_scale=1.05, timeout=.3,
                    schedule=self.schedule, goals_sent=self.schedule, start=0, end=end,
                    elapsed=end, goal=self.schedule[-1][1:3], arrival_s=arrival,
                    arrived=arrived, arrival_monitor_s=12, monitored_s=12 if arrived else 0,
                    monitor_complete=arrived, ok=arrived, exit_code=0 if arrived else 1,
                    stop_count=stops, stop_s=stops, creep_s=3., startup_s=.5, hold_count=0,
                    hold_seconds=0, hold_events=[], reason_seconds={"nominal": end},
                    status_count=100, bspline_count=3, time_plans=3, obstacle_frames=800,
                    min_margin=.15, negative_margin_s=0., coverage_ns=[[0, end*10**9]],
                    obstacle_coverage_s=end,
                    stopped_min_margin=.2, stopped_negative_margin_s=0.,
                    hold_min_margin=None, hold_negative_margin_s=0.,
                    post_arrival_min_margin=.3 if arrived else None, post_arrival_negative_margin_s=0.,
                    gaps_ns=[], planning=dict(events={"HORIZON":1}),
                    deadline_checks=[dict(action="commit", cause="HORIZON", deadline=1., issued=1.)])

    def group(self, counts=(2, 2, 2, 1, 1), times=(60, 60, 60, 60, 60)):
        self.batch=getattr(self, "batch", 0)+1
        return dict(version=1, scenario_sha256="a"*64, source_sha256="f"*64,
                    trials=[dict(self.trial(n, t), log=f"{self.batch}_{i}.log")
                            for i, (n, t) in enumerate(zip(counts, times))])

    def check(self, expected, after, before=None):
        before = before or self.group((2,)*5)
        before["source_sha256"] = "b"*64
        with tempfile.TemporaryDirectory() as tmp:
            paths = [Path(tmp) / name for name in ("before", "after")]
            for path, data in zip(paths, (before, after)):
                path.write_text(json.dumps(data))
            run = subprocess.run([sys.executable, self.here / "compare_stops.py", *paths],
                                 capture_output=True, text=True, timeout=10)
        self.assertEqual(run.returncode, expected, run.stdout + run.stderr)
        report = json.loads(run.stdout)
        self.assertEqual(report["ok"], expected == 0)
        return report

    def test_creep_and_timeout_cannot_win(self):
        self.check(0, self.group())
        self.check(1, self.group((2, 2, 2, 2, 1)))
        self.check(1, self.group(times=(64,)*5))
        self.check(1, self.group(times=(60, 60, 60, 60, None)))
        before = self.group((2,)*5, (60, 60, 60, None, None))
        self.check(1, self.group(times=(60, 60, 60, None, None)), before)
        after = self.group(times=(63, 60, 65, None, 60))
        report = self.check(0, after, before)
        self.assertEqual(report["after"]["median_s"], 63)
        self.assertEqual(report["after"]["on_time"], 4)
        after["trials"][0]["creep_s"] += .01
        self.check(1, after, before)
        zero = self.group((0,)*5)
        report = self.check(0, zero, self.group((0,)*5))
        self.assertIsNone(report["stop_reduction"])
        self.assertFalse(report["has_baseline_stops"])
        self.check(1, self.group(), zero)

    def test_unobserved_intervals_do_not_round_up(self):
        end = 80*10**9
        for a, b in ((0, 1), (5*10**9, 5*10**9+10**8), (end-1, end)):
            after = self.group(times=(None, 60, 60, 60, 60))
            trial = after["trials"][0]
            trial["gaps_ns"] = [[a, b]]
            trial["coverage_ns"] = [[u, v] for u, v in [(0, a), (b, end)] if v > u]
            self.assertIn(str([a, b]), self.check(2, after)["error"])
            trial["gaps_ns"] = []
            self.check(2, after)

    def test_reject_malformed_and_incomplete_replays(self):
        repeated = self.group()
        for trial in repeated["trials"]:
            trial["log"] = "reused.log"
        self.check(2, repeated)
        late = self.group()
        late["trials"][0]["goals_sent"] = [[60, *g[1:]] for g in self.schedule]
        self.check(2, late)
        self.check(2, self.group(times=(47, 60, 60, 60, 60)))
        for bad in ({"stop_s":59.}, {"startup_s":70.}):
            invalid = self.group()
            invalid["trials"][0].update(bad)
            self.check(2, invalid)
        for change in (dict(version=0), dict(trials=[]), dict(scenario_sha256="0"*64)):
            self.check(2, {**self.group(), **change})
        for change in (dict(stop_version=0), dict(bspline_count=0), dict(status_count=0),
                       dict(goals_sent=self.schedule[:-1]), dict(traffic_forecast=False),
                       dict(exit_code=9), dict(monitor_complete=False), dict(monitored_s=11),
                       dict(deadline_checks=[]), dict(min_margin=math.nan)):
            after = self.group()
            after["trials"][-1].update(change)
            self.check(2, after)
        before = self.group()
        del before["trials"][2]["stop_s"]
        self.check(2, self.group(), before)
        after = self.group()
        del after["trials"][1]["deadline_checks"]
        self.check(2, after)
        before, after = self.group((2,)*5), self.group()
        for t in before["trials"] + after["trials"]:
            t["robot_radius"] = None
        self.check(2, after, before)
        after = self.group()
        after["trials"][1]["stop_s"] = .2
        self.check(2, after)

    def test_missing_trial_and_partial_evidence(self):
        before, after = self.group((2,)*5), self.group()
        after["trials"][0]["log"] = before["trials"][2]["log"]
        self.check(2, after, before)
        del after["trials"][0]["log"]
        self.check(2, after, before)
        for change in (dict(hold_count=1), dict(hold_seconds=1.), dict(obstacle_coverage_s=71.5),
                       dict(post_arrival_min_margin=-2, post_arrival_negative_margin_s=1),
                       dict(stopped_min_margin=-.01), dict(hold_negative_margin_s=.1),
                       dict(planning=dict(events={"HORIZON":2})),
                       dict(planning=dict(events={"APPROACH":1}))):
            missing = self.group()
            missing["trials"][0].update(change)
            self.check(2, missing)

    def test_reject_intrusions_and_late_actions(self):
        for change in (dict(min_margin=-.0001, exit_code=1, ok=False),
                       dict(negative_margin_s=.0001)):
            after = self.group()
            after["trials"][2].update(change)
            self.check(1, after)
        for action in ("hold", "commit", "continue"):
            after = self.group()
            after["trials"][2]["deadline_checks"][0].update(
                action=action, deadline=2., issued=2.000000001)
            self.check(1, after)


if __name__ == "__main__":
    unittest.main()
