"""Check the exact trajectories fed to DPCBF without a running ROS master."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import yaml
from rospy import Time

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "scripts"))
from crossing_demo import CrossingDemo, Patrol


class PatrolTests(unittest.TestCase):
    def test_position_velocity_and_turnaround(self):
        track = Patrol((1, 2), (4, 6), speed=1.5, radius=0.3, delay=2, pause=1)
        self.assertEqual(track.sample(1), (1, 2, 0, 0))
        self.assertEqual(track.sample(2 + track.duration + 0.5), (4, 6, 0, 0))
        for leg in range(3):
            t = 2 + leg * track.leg + track.duration / 2
            x, y, vx, vy = track.sample(t)
            self.assertAlmostEqual(x, 2.5)
            self.assertAlmostEqual(y, 4.0)
            self.assertAlmostEqual(math.hypot(vx, vy), 1.5)
            self.assertAlmostEqual(vx, (-1)**leg * 0.9)
            h = 0.0001
            for k, speed in enumerate((vx, vy)):
                self.assertAlmostEqual((track.sample(t+h)[k] - track.sample(t-h)[k]) / (2*h), speed)

    def test_mixed_traffic(self):
        specs = yaml.safe_load((PACKAGE / "config/demo.yaml").read_text())["tracks"]
        self.assertGreaterEqual(len(specs), 10)
        self.assertGreaterEqual(len({s["speed"] for s in specs}), 6)
        self.assertTrue(any(s["start"][1] < 0 < s["end"][1] for s in specs))
        self.assertTrue(any(s["start"][1] > 0 > s["end"][1] for s in specs))
        tracks = [Patrol(**s) for s in specs]
        self.assertTrue(all(track.sample(0)[2:] == (0, 0) for track in tracks))
        peak_moving = 0
        for tick in range(601):
            frame = [track.sample(tick / 10) for track in tracks]
            peak_moving = max(peak_moving, sum(math.hypot(vx, vy) > 0.05 for _, _, vx, vy in frame))
            for i, (x, y, _, _) in enumerate(frame):
                for j, (ox, oy, _, _) in enumerate(frame[:i]):
                    self.assertGreater(math.hypot(x-ox, y-oy), tracks[i].radius + tracks[j].radius)
        self.assertEqual(peak_moving, len(tracks))

    def test_invalid_route(self):
        for end, speed in [((0, 0), 1), ((0, 1), 0), ((0, 1), math.nan)]:
            with self.assertRaises(ValueError):
                Patrol((0, 0), end, speed, 0.25)


class ForecastTests(unittest.TestCase):
    def setUp(self):
        mocked = patch("crossing_demo.rospy")
        self.ros = mocked.start()
        self.addCleanup(mocked.stop)
        self.params = {
            "~tracks": yaml.safe_load((PACKAGE / "config/demo.yaml").read_text())["tracks"],
            "~speed_scale": 1.7,
        }
        self.ros.get_param.side_effect = self.params.get
        self.ros.Publisher.side_effect = lambda *args, **kwargs: Mock()
        self.ros.Duration.side_effect = float
        self.ros.Time.now.return_value = Time(20)

    def test_preview_matches_live_frames_through_turnaround(self):
        demo = CrossingDemo()
        demo.origin = (10., -5., 0., 1.)  # +90 degrees
        demo.start = Time(15)
        demo.forecast.get_num_connections.return_value = 1
        demo.publish_forecast(None)
        msg = demo.forecast.publish.call_args[0][0]
        self.assertEqual((msg.header.frame_id, msg.header.stamp), ("world", Time(20)))
        self.assertEqual((msg.step, msg.count), (0.1, len(demo.tracks)))
        self.assertEqual(len(msg.samples), 66 * msg.count)
        for k in range(66):
            self.ros.Time.now.return_value = Time(20, k * 100000000)
            demo.publish(None)
            live = demo.publisher.publish.call_args[0][0]
            for i, obs in enumerate(live.obstacles):
                expected = msg.samples[k * msg.count + i]
                for field in ("x", "y", "radius", "vx", "vy"):
                    self.assertAlmostEqual(getattr(expected, field), getattr(obs, field))
        self.assertLess(msg.samples[0].vx, 0)
        self.assertGreater(msg.samples[-msg.count].vx, 0)

    def test_skip_forecast_before_motion_or_without_subscribers(self):
        demo = CrossingDemo()
        self.assertEqual([call[0][0] for call in self.ros.Timer.call_args_list], [1. / 30, 0.2])
        demo.origin = (0., 0., 1., 0.)
        demo.publish(None)
        self.assertEqual(len(demo.publisher.publish.call_args[0][0].obstacles), len(demo.tracks))
        demo.forecast.get_num_connections.return_value = 1
        demo.publish_forecast(None)
        demo.start = Time(19)
        demo.forecast.get_num_connections.return_value = 0
        demo.publish_forecast(None)
        demo.forecast.publish.assert_not_called()

    def test_disabled_preserves_live_timer_and_publisher(self):
        self.params["~publish_forecast"] = False
        demo = CrossingDemo()
        self.ros.Timer.assert_called_once_with(1. / 30, demo.publish, reset=True)
        self.assertEqual(self.ros.Publisher.call_count, 1)
        self.assertEqual(self.ros.Publisher.call_args[0][0], "/dynamic/obstacles")
