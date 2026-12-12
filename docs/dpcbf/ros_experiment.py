#!/usr/bin/env python3
"""Send world goals to a running TGH simulation and print one JSON report.

Set GOAL_X, GOAL_Y, GOAL_YAW (radians), SIM_LIMIT and WALL_LIMIT (seconds)
as needed. OBSTACLES_TOPIC and LIDAR_TOPIC override the default sensor topics.
Set LIDAR_TOPIC='' for a run without the simulated lidar.
ARRIVAL_MONITOR_S extends observation after the first confirmed arrival.
It defaults to 0. SIM_LIMIT applies to reaching the goal, WALL_LIMIT to the run.
GOAL_SEQUENCE points to a JSON array of [offset_s, x, y, yaw] rows. When
set, arrival is measured at the last goal and clearance across the entire run.
"""

import bisect
from collections import Counter
import json
import math
import os
import sys
import threading
import time


def union_seconds(intervals):
    """Total time inside any protection circle, counting overlaps only once."""
    total = end = 0.0
    for left, right in sorted(intervals):
        total += max(0.0, right - max(end, left))
        end = max(end, right)
    return total


def valid_frame(objects):
    return objects is not None and all(
        o.radius > 0 and math.isfinite(o.x+o.y+o.vx+o.vy+o.radius) for o in objects)


def clearance(path, frames, robot_radius, scale, timeout, holds=(), arrival=None):
    """Check each odometry segment against each target at its own timestamp.

    Within one snapshot interval, interpolate the vehicle between odometry
    samples and propagate each obstacle at its measured velocity. Minimize
    squared distance on that segment. No index matching across frames.
    """
    times = [row[0] for row in path]
    # These states overlap: the car can still be braking during a hold, and
    # can be stopped outside a hold. Compare both, including after arrival.
    hold_times = [stamp for stamp, _ in holds]
    summary = {}
    for prefix in ("", "stopped_", "hold_", "post_arrival_"):
        summary[prefix + "min_margin"] = None
        summary[prefix + "negative_margin_s"] = 0.0
        summary[prefix + "worst_event"] = None
    closest = math.inf
    covered = 0.0
    max_count = 0
    for index, (stamp, objects) in enumerate(frames):
        following = frames[index + 1][0] if index + 1 < len(frames) else times[-1]
        begin = max(times[0], stamp)
        end = min(times[-1], following, stamp + timeout)
        if end < begin or not valid_frame(objects):
            continue
        covered += end - begin
        max_count = max(max_count, len(objects))
        j = max(0, min(len(path) - 2, bisect.bisect_right(times, begin) - 1))
        while j + 1 < len(path) and times[j] <= end:
            t, x, y = path[j][:3]
            next_t, next_x, next_y = path[j + 1][:3]
            j += 1
            if next_t <= t or not all(math.isfinite(v) for row in path[j-1:j+1] for v in row):
                continue
            left, right = max(t, begin), min(next_t, end)
            vx = (next_x - x) / (next_t - t)
            vy = (next_y - y) / (next_t - t)
            # Split where measured speed crosses 0.05 m/s, hold changes, or
            # post-arrival observation begins, even between odometry ticks.
            speed = path[j-1][3] if len(path[j-1]) > 3 else math.hypot(vx, vy)
            next_speed = path[j][3] if len(path[j]) > 3 else speed
            rate = (next_speed - speed) / (next_t - t)
            cuts = [left, right]
            if rate:
                change = t + (0.05 - speed) / rate
                if left < change < right:
                    cuts.append(change)
            if arrival is not None and left < arrival < right:
                cuts.append(arrival)
            cuts.extend(hold_times[bisect.bisect_right(hold_times, left):
                                   bisect.bisect_left(hold_times, right)])
            cuts.sort()
            for lo, hi in zip(cuts, cuts[1:]):
                mid = 0.5 * (lo + hi)
                stopped = speed + rate * (mid - t) <= 0.05
                k = bisect.bisect_right(hold_times, mid) - 1
                held = k >= 0 and holds[k][1]
                after = arrival is not None and mid >= arrival
                groups = [""]
                if stopped:
                    groups.append("stopped_")
                if held:
                    groups.append("hold_")
                if after:
                    groups.append("post_arrival_")
                violations = []
                for slot, obj in enumerate(objects):
                    dx = x + vx * (lo - t) - obj.x - obj.vx * (lo - stamp)
                    dy = y + vy * (lo - t) - obj.y - obj.vy * (lo - stamp)
                    ax, ay = vx - obj.vx, vy - obj.vy
                    speed_sq = ax * ax + ay * ay
                    center = -(dx * ax + dy * ay) / speed_sq if speed_sq else 0.0
                    tau = max(0.0, min(hi - lo, center))
                    distance = math.hypot(dx + tau * ax, dy + tau * ay)
                    closest = min(closest, distance)
                    radius = robot_radius + obj.radius
                    gap = distance - scale * radius
                    if gap < 0:
                        # Roots of ||relative_position + relative_velocity*t||² = R².
                        if speed_sq < 1e-18:
                            violations.append((0.0, hi - lo))
                        else:
                            cross_sq = (dx * ay - dy * ax)**2 / speed_sq
                            half = math.sqrt(max(0.0, (scale * radius)**2 - cross_sq) / speed_sq)
                            violations.append((max(0.0, center - half), min(hi - lo, center + half)))
                    for group in groups:
                        previous = summary[group + "min_margin"]
                        if previous is not None and previous <= gap:
                            continue
                        when = lo + tau
                        summary[group + "min_margin"] = gap
                        summary[group + "worst_event"] = dict(
                            time_s=when - times[0], margin=gap, physical_gap=distance - radius,
                            robot_xy=[x + vx * (when - t), y + vy * (when - t)],
                            robot_speed=speed + rate * (when - t),
                            stopped=stopped, hold=held, post_arrival=after,
                            # The slot identifies this snapshot only, not a track ID.
                            snapshot_s=stamp - times[0], obstacle_slot=slot,
                            obstacle_xy=[obj.x + obj.vx * (when - stamp),
                                         obj.y + obj.vy * (when - stamp)],
                            obstacle_velocity=[obj.vx, obj.vy], obstacle_radius=obj.radius)
                if violations:
                    duration = union_seconds(violations)
                    for group in groups:
                        summary[group + "negative_margin_s"] += duration
    summary.update(closest=closest if math.isfinite(closest) else None,
                   max_visible=max_count, obstacle_coverage_s=covered)
    return summary


def intervals(samples, start, end, ttl=math.inf):
    """Yield the part of each held sample that was valid during the trial."""
    for i, (stamp, value) in enumerate(samples):
        following = samples[i + 1][0] if i + 1 < len(samples) else end
        duration = min(end, stamp + ttl, following) - max(start, stamp)
        if duration > 0:
            yield value, duration


def spline_xy(curve, stamp):
    """Nominal XY at an absolute ROS time, including non-uniform retimings."""
    k, knots, points = curve.order, curve.knots, curve.pos_pts
    t = stamp - curve.start_time.to_sec() + knots[k]
    t = max(knots[k], min(knots[len(points)], t))
    i = min(len(points)-1, bisect.bisect_right(knots, t)-1)
    work = [(p.x, p.y) for p in points[i-k:i+1]]
    for r in range(1, k+1):
        for j in range(k, r-1, -1):
            left, right = knots[i-k+j], knots[i+j+1-r]
            alpha = (t-left)/(right-left) if right > left else 0.
            work[j] = tuple((1-alpha)*a + alpha*b for a, b in zip(work[j-1], work[j]))
    return work[k]


def endpoint_errors(path, decisions, curves):
    """Paired forecasts against the actual future, even if the plan changes."""
    by_id = {msg.traj_id: msg for _, msg in curves}
    times = [row[0] for row in path]
    errors = []
    for plan in decisions:
        stamp = plan.header.stamp.to_sec() + plan.horizon
        i = bisect.bisect_left(times, stamp)
        if i == 0 or i >= len(times) or plan.traj_id not in by_id:
            continue
        dt = times[i]-times[i-1]
        if dt <= 0 or dt > 0.1:
            continue
        frac = (stamp-times[i-1])/dt
        xy = tuple(a+(b-a)*frac for a, b in zip(path[i-1][1:3], path[i][1:3]))
        nominal = spline_xy(by_id[plan.traj_id], stamp)
        forecast = (plan.predicted_end.x, plan.predicted_end.y)
        errors.append((math.dist(xy, nominal), math.dist(xy, forecast)))
    return dict(endpoint_pairs=len(errors),
                nominal_mean_error_m=sum(e[0] for e in errors)/len(errors) if errors else None,
                predicted_mean_error_m=sum(e[1] for e in errors)/len(errors) if errors else None)


def diagnostics(start, end, statuses, holds):
    reasons = Counter()
    active_time = cost = braking = held = 0.0
    hold_count = 0
    was_held = False
    for on, duration in intervals(holds, start, end):
        if on:
            held += duration
            hold_count += int(not was_held)
        was_held = on
    minima = {}
    for report, duration in intervals(statuses, start, end, 0.1):
        reasons[report.reason] += duration
        if report.active:
            active_time += duration
        if report.braking:
            braking += duration
        if math.isfinite(report.cost):
            cost += duration * report.cost
        for field in ("margin", "budget_margin", "applied_margin", "min_h"):
            value = getattr(report, field)
            if math.isfinite(value):
                minima[field] = min(value, minima.get(field, math.inf))
    return dict(reason_seconds=dict(reasons), active_seconds=active_time,
                status_gap_seconds=max(0.0, end - start - sum(reasons.values())),
                braking_seconds=braking, correction_cost_integral=cost,
                hold_count=hold_count, hold_seconds=held,
                min_dpcbf_margin=minima.get("margin"),
                min_budget_margin=minima.get("budget_margin"),
                min_applied_margin=minima.get("applied_margin"), min_h=minima.get("min_h"))


class ArrivalMonitor:
    """Continue recording from first arrival, even if the vehicle moves again."""

    def __init__(self, x, y, duration):
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("ARRIVAL_MONITOR_S must be finite and nonnegative")
        self.x, self.y = x, y
        self.duration = duration
        self.stopped_since = None
        self.arrival = None
        self.complete = False

    def update(self, stamp, px, py, speed, turn):
        if math.hypot(px - self.x, py - self.y) <= 0.35 and speed <= 0.05 and turn <= 0.1:
            if self.stopped_since is None:
                self.stopped_since = stamp
            if self.arrival is None and stamp - self.stopped_since >= 1.0:
                self.arrival = stamp
        else:
            self.stopped_since = None
        self.complete = self.arrival is not None and stamp >= self.arrival + self.duration
        return self.complete


def coverage(path, frames, timeout):
    """Intersection of usable odometry edges and live snapshot intervals, in ns."""
    def ns(t):
        return round(t * 1_000_000_000)

    times = [ns(row[0]) for row in path]
    start, end = times[0], times[-1]
    # Keep the original seconds-based report usable with wall-clock sensors.
    # Only certify ns intervals on ROS simulation clocks precise to 1 ns.
    if max(abs(path[0][0]), abs(path[-1][0])) >= 2**22:
        return dict(coverage_ns=[], gaps_ns=[[start, end]])
    if any(b < a for a, b in zip(times, times[1:])):
        raise ValueError("odometry clock reversed")
    usable = [all(math.isfinite(v) for v in row) for row in path]
    missing = [[a, b] for i, (a, b) in enumerate(zip(times, times[1:]))
               if b - a > 100_000_000 or not (usable[i] and usable[i+1])]
    cursor = start
    for i, (stamp, objects) in enumerate(frames):
        left = ns(stamp)
        following = ns(frames[i+1][0]) if i+1 < len(frames) else end
        if following < left and i+1 < len(frames):
            raise ValueError("snapshot clock reversed")
        if not valid_frame(objects) or left >= end:
            continue
        right = min(following, left+ns(timeout), end)
        if right <= max(left, start):
            continue
        if left > cursor:
            missing.append([cursor, left])
        cursor = max(cursor, right)
        if cursor >= end:
            break
    if cursor < end:
        missing.append([cursor, end])
    gaps = []
    for a, b in sorted(missing):
        if gaps and gaps[-1][1] >= a:
            gaps[-1][1] = max(gaps[-1][1], b)
        else:
            gaps.append([a, b])
    cursor = start
    valid = []
    for a, b in gaps:
        if cursor < a:
            valid.append([cursor, a])
        cursor = b
    if cursor < end:
        valid.append([cursor, end])
    return dict(coverage_ns=valid, gaps_ns=gaps)


def travel(path, goals, arrival):
    """Integrate speed bands outside the active goal. No hold commands required."""
    start = path[0][0]
    end = path[-1][0] if arrival is None else arrival
    sent = [row[0] for row in goals]
    started = None
    armed = True
    slow = moving = creep = stopped = 0.
    count = 0
    for a, b in zip(path, path[1:]):
        t, x, y, speed = a[:4]
        dt, dx, dy, dv = (v-u for u, v in zip(a[:4], b[:4]))
        if t >= end:
            break
        if dt <= 0 or not sent or b[0] <= sent[0]:
            continue
        left, right = max(0., (sent[0]-t)/dt), min(1., (end-t)/dt)
        cuts = {left, right}
        if dv:
            cuts.update((v-speed)/dv for v in (.05, .10, .20) if left < (v-speed)/dv < right)
        for stamp, gx, gy, *_ in goals:
            if left < (stamp-t)/dt < right:
                cuts.add((stamp-t)/dt)
            # Exact intersections of this odometry edge with each goal circle.
            aa = dx*dx + dy*dy
            bb = dx*(x-gx) + dy*(y-gy)
            disc = bb*bb - aa*((x-gx)**2 + (y-gy)**2 - .35**2)
            if aa and disc >= 0:
                for sign in (-1, 1):
                    u = (-bb + sign*math.sqrt(disc))/aa
                    if left < u < right:
                        cuts.add(u)
        edges = sorted(cuts)
        for lo, hi in zip(edges, edges[1:]):
            mid, seconds = (lo + hi)/2, (hi-lo)*dt
            idx = bisect.bisect_right(sent, t+dt*mid)-1
            gx, gy = goals[idx][1:3]
            away = math.hypot(x+dx*mid-gx, y+dy*mid-gy) > .35
            v = speed + mid*dv
            if v > .10:
                if started is None:
                    started = t + dt*lo
                moving += seconds
                if moving >= .20-1e-12:
                    armed = True
            else:
                moving = 0.
            if away and .05 < v <= .20:
                creep += seconds
            if away and v <= .05 and started is not None:
                if slow >= .50-1e-12:
                    stopped += seconds
                elif slow + seconds >= .50-1e-12:
                    stopped += slow + seconds
                    if armed:
                        count += 1
                        armed = False
                slow += seconds
            else:
                slow = 0.
    return dict(stop_count=count, stop_s=stopped, creep_s=creep,
                startup_s=(end if started is None else started)-start)


def rolling_passage(path, frames, report, nominal_speed):
    """Check the single +Y crossing of the straight +X route from live samples."""
    start, end = path[0][0], path[-1][0]
    if report["gaps_ns"]:
        return dict(ok=False, error="incomplete sweep")
    samples = [(t, objects) for t, objects in frames if start <= t <= end]
    if not samples or any(not valid_frame(objects) or len(objects) != 1 for _, objects in samples):
        return dict(ok=False, error="expected a single observed crossing target")
    target = samples[0][1][0]
    if any(obj.x != target.x or obj.radius != target.radius for _, (obj,) in samples):
        return dict(ok=False, error="crossing line or target radius changed")
    # The demo starts its clock on the first such odometry tick. Use its
    # measured position, excluding any wait between goal dispatch and motion.
    motion = next((row for row in path if row[3] >= .10), None)
    if motion is None or nominal_speed <= 0:
        return dict(ok=False, error="missing motion or nominal speed")
    nominal = motion[0] + (target.x - motion[1]) / nominal_speed
    radius = report["safety_scale"] * (report["robot_radius"] + target.radius)
    track = [(t, obj.y) for t, (obj,) in samples]

    def first_at(rows, axis, value):
        for a, b in zip(rows, rows[1:]):
            if a[axis] < value <= b[axis]:
                u = (value - a[axis]) / (b[axis] - a[axis])
                return tuple(x + u * (y-x) for x, y in zip(a, b))
        return None

    entry, crossing, leave = (first_at(track, 1, path[0][2] + offset)
                              for offset in (-radius, 0., radius))
    car = first_at(path, 1, target.x)
    clear = first_at(path, 1, target.x + radius)
    at_pass = first_at(track, 0, car[0]) if car else None
    if not all((entry, crossing, leave, car, clear, at_pass)):
        return dict(ok=False, error="incomplete crossing observations")
    conflict = entry[0] < nominal < leave[0]
    margin = at_pass[1] - car[2] - radius
    behind = car[0] > leave[0] and margin >= 0
    held = any(on for on, _ in intervals(report["hold_events"], motion[0], clear[0]))
    ok = (conflict and behind and not held and report["stop_count"] == 0
          and report["min_margin"] is not None and report["min_margin"] >= 0
          and report["negative_margin_s"] == 0)
    return dict(ok=ok, crossing_x_m=target.x, protection_radius_m=radius,
                motion_s=motion[0]-start, nominal_speed_mps=nominal_speed,
                nominal_crossing_s=nominal-start, obstacle_entry_s=entry[0]-start,
                obstacle_crossing_s=crossing[0]-start, obstacle_exit_s=leave[0]-start,
                vehicle_crossing_s=car[0]-start, vehicle_clear_s=clear[0]-start,
                vehicle_y_m=car[2], obstacle_y_at_pass_m=at_pass[1], pass_margin_m=margin,
                nominal_conflict=conflict, passed_behind=behind, hold_before_clear=held)


def experiment():
    import rospy
    from dpcbf.msg import FilterStatus, ObstacleArray
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from plan_manage.msg import Bspline, TimePlan
    from std_msgs.msg import Bool

    x = float(os.getenv("GOAL_X", "-26"))
    y = float(os.getenv("GOAL_Y", "0"))
    yaw = float(os.getenv("GOAL_YAW", "0"))
    schedule = [(0, x, y, yaw)]
    if os.getenv("GOAL_SEQUENCE"):
        with open(os.environ["GOAL_SEQUENCE"]) as file:
            schedule = json.load(file)
        _, x, y, yaw = schedule[-1]
    monitor = ArrivalMonitor(x, y, float(os.getenv("ARRIVAL_MONITOR_S", "0")))
    sim_limit = float(os.getenv("SIM_LIMIT", "60"))
    wall_limit = float(os.getenv("WALL_LIMIT", "180"))
    obs_topic = os.getenv("OBSTACLES_TOPIC", "/dynamic/obstacles")
    lidar_topic = os.getenv("LIDAR_TOPIC", "/jackal/velodyne/velodyne_points")
    rospy.init_node("dpcbf_experiment", anonymous=True)
    goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
    lock = threading.Lock()
    path, frames, statuses, holds, splines = [], [], [], [], []
    decisions = []
    counts = Counter()

    def record(msg, topic):
        with lock:
            counts[topic] += 1
            if topic == "/car_odom":
                p, twist = msg.pose.pose.position, msg.twist.twist
                speed = math.hypot(twist.linear.x, twist.linear.y)
                path.append((msg.header.stamp.to_sec(), p.x, p.y, speed, abs(twist.angular.z)))
            elif topic == obs_topic:
                stamp = msg.header.stamp.to_sec()
                valid = stamp > 0 and msg.header.frame_id in ("world", "/world")
                frames.append((stamp if stamp > 0 else rospy.get_time(),
                               msg.obstacles if valid else None))
            elif topic == "/dpcbf/status":
                statuses.append((msg.header.stamp.to_sec(), msg))
            elif topic == "/planning/dynamic_hold":
                holds.append((rospy.get_time(), msg.data))
            elif topic == "/planning/time_plan":
                decisions.append(msg)
            elif topic == "/planning/bspline":
                splines.append((rospy.get_time(), msg))

    topics = [("/car_odom", Odometry), (obs_topic, ObstacleArray),
              ("/dpcbf/status", FilterStatus), ("/planning/dynamic_hold", Bool),
              ("/planning/time_plan", TimePlan), ("/planning/bspline", Bspline)]
    if lidar_topic:
        topics.append((lidar_topic, rospy.AnyMsg))
    subscriptions = [rospy.Subscriber(topic, kind, record, topic,
                                      queue_size=1 if topic == lidar_topic else 100)
                     for topic, kind in topics]
    deadline = time.monotonic() + 45
    while not (goal.get_num_connections() and path and frames and
               (not lidar_topic or counts[lidar_topic] >= 8)):
        if rospy.is_shutdown() or time.monotonic() > deadline:
            raise RuntimeError(f"missing initial inputs: {dict(counts)}")
        time.sleep(0.1)
    time.sleep(1)
    radius = rospy.get_param("/dpcbf/robot_radius", 0.35)
    scale = rospy.get_param("/dpcbf/safety_scale", 1.05)
    timeout = rospy.get_param("/dpcbf/timeout", 0.3)
    with lock:
        begin = len(path) - 1
        start = path[begin][0]
    sent = 0
    goals = []
    deadline = time.monotonic() + wall_limit
    index = begin
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        while sent < len(schedule) and rospy.get_time() - start >= schedule[sent][0]:
            _, gx, gy, heading = schedule[sent]
            target = PoseStamped()
            target.header.frame_id = "world"
            target.header.stamp = rospy.Time.now()
            target.pose.position.x, target.pose.position.y = gx, gy
            target.pose.orientation.z = math.sin(heading / 2)
            target.pose.orientation.w = math.cos(heading / 2)
            goal.publish(target)
            goals.append((target.header.stamp.to_sec(), gx, gy, heading))
            sent += 1
        with lock:
            updates = path[index:]
        for row in updates:
            index += 1
            if sent == len(schedule) and row[0] >= goals[-1][0] and monitor.update(*row):
                break
        if monitor.complete or (monitor.arrival is None and path[index - 1][0] - start >= sim_limit):
            break
        time.sleep(0.02)
    with lock:
        segment = path[begin:max(begin + 1, index)]
        snapshots = sorted(frames, key=lambda frame: frame[0])
        reports = sorted(statuses, key=lambda row: row[0])
        holds_copy, plans, committed = holds[:], splines[:], decisions[:]
    for sub in subscriptions:
        sub.unregister()
    end, px, py, speed, turn = segment[-1]
    arrived = monitor.arrival is not None
    stopped_since = monitor.stopped_since
    summary = dict(start=start, end=end, elapsed=end - start, arrived=arrived,
                   arrival_s=monitor.arrival - start if arrived else None,
                   arrival_monitor_s=monitor.duration,
                   monitored_s=end - monitor.arrival if arrived else 0.0,
                   monitor_complete=monitor.complete,
                   goal=[x, y], final_xy=[px, py], goal_error=math.hypot(px - x, py - y),
                   final_speed=speed, final_yaw_rate=turn,
                   settled_seconds=end - stopped_since if stopped_since is not None else 0,
                   max_abs_y=max(abs(row[2]) for row in segment),
                   bspline_count=sum(start <= stamp <= end for stamp, _ in plans),
                   waiting_s=sum(b[0]-a[0] for a, b in zip(segment, segment[1:])
                                 if a[3] <= 0.05 and math.hypot(a[1]-x, a[2]-y) > 0.35),
                   status_count=sum(start <= stamp <= end for stamp, _ in reports),
                   obstacle_frames=sum(start <= stamp <= end for stamp, _ in snapshots))
    summary.update(clearance(segment, snapshots, radius, scale, timeout, holds_copy,
                             monitor.arrival if monitor.duration else None))
    summary.update(diagnostics(start, end, reports, holds_copy))
    summary.update(coverage(segment, snapshots, timeout))
    summary.update(travel(segment, goals, monitor.arrival))
    summary.update(stop_version=1, goals_sent=goals, schedule=schedule,
                   robot_radius=radius, safety_scale=scale, timeout=timeout,
                   hold_events=[row for row in holds_copy if start <= row[0] <= end])
    committed = [item for item in committed if start <= item.header.stamp.to_sec() <= end]
    summary.update(endpoint_errors(segment, committed, plans))
    times = sorted(item.solve_ms for item in committed)
    level = rospy.get_param("/fast_planner_node/traffic/level", 0)
    summary.update(traffic_level=level, time_plans=len(times),
                   traffic_forecast=rospy.get_param("/fast_planner_node/traffic/use_forecast", False),
                   watch_parked=rospy.get_param("/fast_planner_node/traffic/watch_parked", False),
                   scenario=os.getenv("TRAFFIC_SCENARIO", "external"),
                   bicycle=rospy.get_param("/dpcbf/bicycle", True),
                   traffic_scale=rospy.get_param("/dpcbf_crossing_demo/speed_scale", 1.0),
                   enable_tcbs=rospy.get_param(
                       "/fast_planner_node/risk_aware_path_selector/enable_tcbs", False),
                   clearance_plans=sum(d.path_id == 0 for d in committed),
                   yaw_weight=rospy.get_param("/dpcbf/yaw_rate_weight", 1.0),
                   speed_scales=dict(Counter(str(round(d.speed_scale, 3)) for d in committed)),
                   p95_ms=times[math.ceil(0.95*len(times))-1] if times else None,
                   p99_ms=times[math.ceil(0.99*len(times))-1] if times else None)
    summary["ok"] = bool(monitor.complete and summary["status_count"] and summary["bspline_count"]
                         and summary["obstacle_frames"] and (level == 0 or times)
                         and summary["obstacle_coverage_s"] >= 0.99 * (end-start)
                         and summary["min_margin"] is not None and summary["min_margin"] >= 0)
    if summary["scenario"] == "rolling":
        nominal = rospy.get_param("/fast_planner_node/risk_aware_graph/nominal_speed", 1.)
        summary["rolling"] = rolling_passage(segment, snapshots, summary, nominal)
        summary["ok"] = summary["ok"] and summary["rolling"]["ok"]
    return summary


if __name__ == "__main__":
    try:
        result = experiment()
        print(json.dumps(result, sort_keys=True, allow_nan=False))
    except Exception as error:
        print(json.dumps({"ok": False, "error": str(error)}))
        sys.exit(1)
    sys.exit(0 if result["ok"] else 1)
