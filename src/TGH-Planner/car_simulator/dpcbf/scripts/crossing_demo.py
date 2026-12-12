#!/usr/bin/env python3
"""Reproducible multi-speed obstacle traffic in the initial vehicle frame."""

import math

import rospy
from nav_msgs.msg import Odometry

from dpcbf.msg import Forecast, Obstacle, ObstacleArray


class Patrol:
    """Move back and forth, braking to rest at each end before changing direction."""

    def __init__(self, start, end, speed, radius, delay=0.0, pause=0.0):
        self.x, self.y = start
        self.dx, self.dy = end[0] - self.x, end[1] - self.y
        length = math.hypot(self.dx, self.dy)
        if (not all(math.isfinite(n) for n in (*start, *end, speed, radius, delay, pause))
                or min(length, speed, radius) <= 0 or min(delay, pause) < 0):
            raise ValueError("Expected a nonzero path, positive speed/radius and nonnegative waits")
        self.radius = radius
        self.delay = delay
        self.rate = 2.0 * speed / length
        self.duration = math.pi / self.rate
        self.leg = self.duration + pause

    def sample(self, elapsed):
        # Differentiate the same half-cosine used for position. Absolute time
        # keeps position and velocity consistent if timer callbacks are skipped.
        leg, t = divmod(max(0.0, elapsed - self.delay), self.leg)
        if t >= self.duration:
            fraction, rate = 1.0, 0.0
        else:
            phase = self.rate * t
            fraction = 0.5 * (1.0 - math.cos(phase))
            rate = 0.5 * self.rate * math.sin(phase)
        if leg % 2:
            fraction, rate = 1.0 - fraction, -rate
        return (self.x + self.dx * fraction, self.y + self.dy * fraction,
                self.dx * rate, self.dy * rate)


class CrossingDemo:
    def __init__(self):
        specs = rospy.get_param("~tracks")
        count = rospy.get_param("~count", 0)
        self.speed_scale = rospy.get_param("~speed_scale", 1.0)
        if not specs or not 0 <= count <= len(specs):
            raise ValueError("count must be 0 (all) or between 1 and %d" % len(specs))
        if not math.isfinite(self.speed_scale) or self.speed_scale <= 0:
            raise ValueError("speed_scale must be positive and finite")
        self.tracks = [Patrol(**spec) for spec in specs[:count or len(specs)]]
        self.origin = None
        self.start = None
        self.publisher = rospy.Publisher("/dynamic/obstacles", ObstacleArray, queue_size=1)
        self.odom = rospy.Subscriber("/car_odom", Odometry, self.on_odom, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / 30), self.publish, reset=True)
        # Keep the larger preview off the live obstacle timer and discard queued stale previews.
        if rospy.get_param("~publish_forecast", True):
            self.forecast = rospy.Publisher("/dynamic/forecast", Forecast, queue_size=1)
            self.forecast_timer = rospy.Timer(rospy.Duration(0.2), self.publish_forecast, reset=True)
        rospy.loginfo("DPCBF demo: %d obstacles, speed scale %.2f", len(self.tracks), self.speed_scale)

    def on_odom(self, msg):
        if self.start is not None or msg.header.frame_id.lstrip("/") != "world":
            return
        v = msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        if self.origin is None and speed < 0.05:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            self.origin = (p.x, p.y, math.cos(yaw), math.sin(yaw))
        elif self.origin is not None and speed >= 0.1:
            self.start = rospy.Time.now()

    def samples(self, elapsed):
        ox, oy, c, s = self.origin
        for track in self.tracks:
            x, y, vx, vy = track.sample(elapsed * self.speed_scale)
            yield Obstacle(x=ox + c * x - s * y, y=oy + s * x + c * y, radius=track.radius,
                           vx=(c * vx - s * vy) * self.speed_scale,
                           vy=(s * vx + c * vy) * self.speed_scale)

    def publish(self, _event):
        msg = ObstacleArray()
        msg.header.frame_id = "world"
        msg.header.stamp = rospy.Time.now()
        start = self.start
        if self.origin is not None:
            elapsed = 0.0 if start is None else (msg.header.stamp - start).to_sec()
            msg.obstacles.extend(self.samples(elapsed))
        self.publisher.publish(msg)

    def publish_forecast(self, _event):
        start = self.start
        if start is None or not self.forecast.get_num_connections():
            return
        msg = Forecast(step=0.1, count=len(self.tracks))
        msg.header.frame_id = "world"
        msg.header.stamp = rospy.Time.now()
        elapsed = (msg.header.stamp - start).to_sec()
        for k in range(66):  # 0.0 through 6.5 seconds, inclusive
            msg.samples.extend(self.samples(elapsed + k * msg.step))
        self.forecast.publish(msg)


if __name__ == "__main__":
    rospy.init_node("dpcbf_crossing_demo")
    CrossingDemo()
    rospy.spin()
