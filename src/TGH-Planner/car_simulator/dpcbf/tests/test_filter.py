#!/usr/bin/env python3
"""Exercise both command paths with live ROS messages and no simulator."""

import time
import unittest

import rospy
import rostest
from car_msgs.msg import CarCmd
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from dpcbf.msg import FilterStatus, Obstacle, ObstacleArray


class FilterTest(unittest.TestCase):
    def setUp(self):
        self.odom_pub = rospy.Publisher("/car_odom", Odometry, queue_size=1)
        self.obs_pub = rospy.Publisher("/dynamic/obstacles", ObstacleArray, queue_size=1)
        self.car_pub = rospy.Publisher("/dpcbf/nominal_car_cmd", CarCmd, queue_size=1)
        self.vel_pub = rospy.Publisher("/dpcbf/nominal_cmd_vel", Twist, queue_size=1)
        self.hold_pub = rospy.Publisher("/planning/dynamic_hold", Bool, queue_size=1, latch=True)
        self.outputs = {}
        self.car_sub = rospy.Subscriber("/car/cmd", CarCmd, self.record, "car", queue_size=1)
        self.vel_sub = rospy.Subscriber("/cmd_vel", Twist, self.record, "vel", queue_size=1)
        self.status_subs = [
            rospy.Subscriber(f"/test/{model}_status", FilterStatus, self.record, model, queue_size=1)
            for model in ("bicycle", "twist")
        ]

        self.odom = Odometry()
        self.odom.header.frame_id = "world"
        self.odom.pose.pose.orientation.w = 1.0
        self.odom.twist.twist.linear.x = 1.0
        self.car = CarCmd(a=0.4, delta=0.02)
        self.car.header.frame_id = "world"
        self.vel = Twist()
        self.vel.linear.x = 1.0
        self.vel.angular.z = 0.1

    def record(self, msg, key):
        self.outputs[key] = msg

    def expect(self, label, obstacles, matches, frame="world", reason=None):
        # Require repeated fresh pairs so a queued response cannot pass a new case.
        self.outputs.clear()
        hits = 0
        last = None
        deadline = time.monotonic() + 5.0
        rate = rospy.Rate(50)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            now = rospy.Time.now()
            self.odom.header.stamp = self.car.header.stamp = now
            self.odom_pub.publish(self.odom)
            if obstacles is not None:
                snapshot = ObstacleArray(obstacles=obstacles)
                snapshot.header.stamp = now
                snapshot.header.frame_id = frame
                self.obs_pub.publish(snapshot)
            self.car_pub.publish(self.car)
            self.vel_pub.publish(self.vel)
            rate.sleep()
            if "car" in self.outputs and "vel" in self.outputs:
                car, vel = self.outputs.pop("car"), self.outputs.pop("vel")
                last = (car.a, car.delta, vel.linear.x, vel.angular.z)
                reported = all(key in self.outputs and self.outputs[key].reason == reason
                               for key in ("bicycle", "twist"))
                hits = hits + 1 if matches(*last) and (not reason or reported) else 0
                if hits >= 3:
                    return
        self.fail(f"{label}: last (a, delta, v, omega) = {last}")

    def test_commands(self):
        def nominal(a, delta, v, omega):
            return (abs(a - 0.4) < 1e-6 and abs(delta - 0.02) < 1e-6
                    and abs(v - 1.0) < 1e-6 and abs(omega - 0.1) < 1e-6)

        def stop(a, delta, v, omega):
            return a < 0 and v == 0 and omega == 0

        self.expect("clear", [], nominal, reason="nominal")
        self.hold_pub.publish(Bool(data=True))
        self.expect("hold even with acceleration request", [], stop, reason="hold")
        self.hold_pub.publish(Bool(data=False))
        self.expect("release", [], nominal, reason="nominal")
        approaching = Obstacle(x=3.0, radius=0.35, vx=-0.2)
        self.expect("head-on QP", [approaching],
                    lambda a, d, v, w: -1.5 < a < -0.5 and 0.98 < v < 1, reason="corrected")
        for key in ("bicycle", "twist"):
            report = self.outputs[key]
            self.assertTrue(report.feasible)
            self.assertGreater(report.cost, 0.0)
            self.assertGreater(report.margin, 0.0)
            self.assertLessEqual(report.budget_margin, report.margin)
            self.assertAlmostEqual(report.applied_margin, 0, places=6)
        self.expect("infeasible", [Obstacle(x=1.6, radius=0.35, vx=-0.5)], stop, reason="infeasible")
        for key in ("bicycle", "twist"):
            report = self.outputs[key]
            self.assertFalse(report.feasible)
            self.assertTrue(report.braking)
            self.assertLess(report.margin, 0.0)
        self.expect("overlap", [Obstacle(x=0.5, radius=0.35)], stop, reason="overlap")
        self.expect("invalid radius", [Obstacle(x=10, radius=-1)], stop)
        self.expect("cleared", [], nominal)
        self.expect("stream timeout", None, stop, reason="stale_obstacles")
        self.expect("stream resumed", [], nominal)
        self.expect("wrong frame", [], stop, frame="base_link")
        self.expect("frame restored", [], nominal)

        self.vel.linear.x = 0.1
        self.expect("retain stronger slowdown", [Obstacle(x=15, radius=0.35)],
                    lambda a, d, v, w: abs(v - 0.1) < 1e-6)
        self.odom.twist.twist.linear.x = self.vel.linear.x = -1.0
        self.car.a = -0.4
        self.expect("reverse braking", [Obstacle(x=-3.0, radius=0.35, vx=0.2)],
                    lambda a, d, v, w: 0.5 < a < 1.5 and -1 < v < -0.98)

        self.odom.twist.twist.linear.x = self.vel.linear.x = 0.0
        self.vel.angular.z = -0.5
        self.expect("rotate in place", [], lambda a, d, v, w: v == 0 and abs(w + 0.5) < 1e-6)
        # The follower stops publishing. The last rotation must not be held.
        time.sleep(0.25)
        self.assertEqual(self.outputs["vel"].angular.z, 0.0)


if __name__ == "__main__":
    rospy.init_node("test_filter")
    rostest.rosrun("dpcbf", "filter", FilterTest)
