#!/usr/bin/env python3
"""Compare two version-1 groups of five replay trials without importing ROS."""
import json
from collections import Counter
import math
from pathlib import Path
import re
from statistics import median
import sys


PARAMETERS = ("traffic_forecast", "bicycle", "watch_parked", "enable_tcbs",
              "traffic_scale", "robot_radius", "safety_scale", "timeout", "yaw_weight")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    require(type(value) in (float, int) and math.isfinite(value), f"invalid number {value!r}")
    return value


def trial(t, parameters, schedule, candidate):
    require(type(t["stop_version"]) is int and t["stop_version"] == 1 and
            t["scenario"] == "replay" and t["traffic_level"] == 4,
            "expected a version-1 replay at level 4")
    for key, value in parameters.items():
        if key in ("traffic_forecast", "bicycle", "watch_parked", "enable_tcbs"):
            require(type(t[key]) is bool, f"invalid {key}")
        else:
            number(t[key])
        require(t[key] == value, f"different launch parameter {key}")
    start, end = number(t["start"]), number(t["end"])
    require(start < end and abs(end-start-number(t["elapsed"])) < 1e-9, "invalid trial times")
    # A 1 ns hole must not disappear when converting coverage to a percentage.
    require(t["gaps_ns"] == [], f"unobserved intervals (ns) {t['gaps_ns']}")
    require(t["coverage_ns"] == [[round(start*1e9), round(end*1e9)]],
            f"incomplete sweep (ns) {t['coverage_ns']}")
    require(abs(number(t["obstacle_coverage_s"])-t["elapsed"]) < 1e-9,
            "inconsistent coverage duration")
    require(t["schedule"] == schedule and len(t["goals_sent"]) == 6 and
            t["goal"] == schedule[-1][1:3], "missing or different goals")
    last = start
    for actual, target in zip(t["goals_sent"], schedule):
        stamp = number(actual[0])
        # The replay publisher polls every 20 ms. Reject a missed time slot,
        # even if the requested coordinates still match the six goals.
        require(last <= stamp <= end and -1e-9 <= stamp-start-target[0] <= .1 and
                actual[1:] == target[1:], "goal timing or coordinates changed")
        last = stamp
    for key in ("bspline_count", "time_plans", "status_count", "obstacle_frames"):
        require(type(t[key]) is int and t[key] > 0, f"missing observations for {key}")
    for key in ("hold_count", "stop_count"):
        require(type(t[key]) is int and t[key] >= 0, f"invalid {key}")
    for key in ("hold_seconds", "stop_s", "creep_s", "startup_s", "negative_margin_s"):
        require(0 <= number(t[key]) <= t["elapsed"]+1e-9, f"invalid {key}")
    require(t["stop_s"] >= t["stop_count"]*(.5-1e-9), "stop durations shorter than stop count")
    require(isinstance(t["hold_events"], list), "invalid hold records")
    events = t["hold_events"]
    previous, was_held, count, seconds = start, False, 0, 0.
    for i, (stamp, held) in enumerate(events):
        require(previous <= number(stamp) <= end and type(held) is bool, "invalid hold record")
        previous = stamp
        following = number(events[i+1][0]) if i+1 < len(events) else end
        if following > stamp:
            count += int(held and not was_held)
            seconds += following-stamp if held else 0.
            was_held = held
    require(count == t["hold_count"] and abs(seconds-t["hold_seconds"]) < 1e-9,
            "inconsistent hold records")
    require(t["arrival_monitor_s"] == 12, "changed monitoring time")
    # Subintervals overlap. None means that state had no observed obstacle.
    for prefix in ("stopped_", "hold_", "post_arrival_"):
        margin = t[prefix+"min_margin"]
        intrusion = number(t[prefix+"negative_margin_s"])
        require(0 <= intrusion <= t["negative_margin_s"]+1e-9 and
                (margin is None or number(margin) >= number(t["min_margin"])-1e-9) and
                (intrusion == 0 or (margin is not None and margin < 0)),
                f"inconsistent {prefix}clearance records")
    arrival = t["arrival_s"]
    journey = t["elapsed"] if arrival is None else number(arrival)
    require(t["stop_s"]+t["creep_s"] <= journey+1e-9 and t["startup_s"] <= journey+1e-9,
            "motion durations exceed journey")
    if arrival is None:
        require(t["arrived"] is False and t["monitor_complete"] is False and
                t["elapsed"] >= 80 and t["monitored_s"] == 0, "early termination")
    else:
        require(t["arrived"] is True and t["monitor_complete"] is True and
                t["post_arrival_negative_margin_s"] <= number(t["monitored_s"])+1e-9 and
                last+1 <= start+number(arrival)+1e-9 and number(t["monitored_s"]) >= 12-1e-9 and
                abs(arrival+t["monitored_s"]-t["elapsed"]) < 1e-9, "incomplete arrival record")
    require(type(t["ok"]) is bool and type(t["exit_code"]) is int and
            t["exit_code"] == int(not t["ok"]) and not (t["ok"] and arrival is None),
            "unexpected experiment exit")
    late = []
    if candidate:
        require(isinstance(t["deadline_checks"], list) and t["deadline_checks"],
                "missing deadline evidence")
        actions = Counter(check["cause"] for check in t["deadline_checks"])
        triggers = {cause:t["planning"]["events"].get(cause, 0)
                    for cause in ("HORIZON", "APPROACH", "CONTINUE")}
        require(all(type(n) is int and n >= 0 for n in triggers.values()) and
                actions == Counter({k:v for k,v in triggers.items() if v}),
                "incomplete or inconsistent deadline records")
        for check in t["deadline_checks"]:
            require(check["action"] in ("hold", "commit", "continue"), "invalid deadline action")
            issued = number(check["issued"])
            require(start <= issued <= end, "action outside observation period")
            if issued > number(check["deadline"]):
                late.append(check)
    return dict(stop_count=t["stop_count"], stop_s=t["stop_s"], creep_s=t["creep_s"],
                startup_s=t["startup_s"], on_time=arrival is not None and arrival <= 80,
                arrival_s=arrival, scored_s=min(80, arrival if arrival is not None else 80),
                min_margin=number(t["min_margin"]), negative_margin_s=t["negative_margin_s"],
                hold_count=t["hold_count"], hold_seconds=t["hold_seconds"],
                infeasible_s=number(t["reason_seconds"].get("infeasible", 0.)),
                late_actions=late, planning=t.get("planning"), exit_code=t["exit_code"])


def compare(before, after):
    schedule = json.loads(Path(__file__).with_name("rviz_goals.json").read_text())
    for group in (before, after):
        require(type(group["version"]) is int and group["version"] == 1 and
                isinstance(group["trials"], list) and len(group["trials"]) == 5,
                "expected five version-1 trials")
        for field in ("source_sha256", "scenario_sha256"):
            require(re.fullmatch("[0-9a-f]{64}", group[field]), f"invalid {field}")
    require(before["scenario_sha256"] == after["scenario_sha256"], "different scenarios")
    names = [t.get("log") for group in (before, after) for t in group["trials"]]
    require(all(isinstance(name, str) and name.strip() and Path(name).name == name
                for name in names) and len(set(names)) == 10, "missing or repeated trial log")
    params = {k: before["trials"][0][k] for k in PARAMETERS}
    result = dict(parameters=params, scenario_sha256=before["scenario_sha256"])
    for label, group in (("before", before), ("after", after)):
        rows = []
        for index, t in enumerate(group["trials"], 1):
            try:
                rows.append(trial(t, params, schedule, label == "after"))
            except (KeyError, ValueError, TypeError, IndexError, AttributeError) as exc:
                raise ValueError(f"{label} trial {index}: {exc}") from exc
        result[label] = dict(source_sha256=group["source_sha256"], trials=rows,
                             stop_count=sum(r["stop_count"] for r in rows),
                             stop_s=math.fsum(r["stop_s"] for r in rows),
                             creep_s=math.fsum(r["creep_s"] for r in rows),
                             on_time=sum(r["on_time"] for r in rows),
                             median_s=median(r["scored_s"] for r in rows),
                             min_margin=min(r["min_margin"] for r in rows))
    a, b = result["before"], result["after"]
    result["has_baseline_stops"] = a["stop_count"] > 0
    result["stop_reduction"] = (1-b["stop_count"]/a["stop_count"] if a["stop_count"] else None)
    result["checks"] = dict(
        stops=b["stop_count"]*5 <= a["stop_count"]*4,
        creep=b["creep_s"] <= a["creep_s"],
        arrivals=b["on_time"] >= max(4, a["on_time"]),
        duration=b["median_s"] <= 1.05*a["median_s"],
        clearance=all(r["min_margin"] >= 0 and r["negative_margin_s"] == 0 for r in b["trials"]),
        deadlines=not any(r["late_actions"] for r in b["trials"]),
        exits=all(r["exit_code"] == 0 or r["arrival_s"] is None for r in b["trials"]))
    result["ok"] = all(result["checks"].values())
    return result


if __name__ == "__main__":
    try:
        require(len(sys.argv) == 3, "usage: compare_stops.py BEFORE.json AFTER.json")
        report = compare(*(json.loads(Path(name).read_text()) for name in sys.argv[1:]))
        print(json.dumps(report, sort_keys=True, allow_nan=False, indent=2))
        sys.exit(0 if report["ok"] else 1)
    except (OSError, KeyError, TypeError, ValueError, OverflowError, IndexError) as error:
        print(json.dumps(dict(ok=False, error=str(error))))
        sys.exit(2)
