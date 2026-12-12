"""Run in the matching build tree. Inputs are log paths plus shell exit codes."""
import argparse
import hashlib
import json
import math
import re
from collections import Counter
from pathlib import Path


def digest(paths):
    sha = hashlib.sha256()
    for path in sorted(paths):
        sha.update(str(path).encode())
        sha.update(path.read_bytes())
    return sha.hexdigest()


def source():
    paths = [p for p in Path('src/TGH-Planner').rglob('*') if p.suffix in {'.cpp', '.h', '.hpp', '.cc'} and 'test' not in p.parts]
    return digest(paths)


def record(path, code):
    sample = json.loads(path.with_suffix('.json').read_text())
    sample.update(log=path.name, exit_code=code)
    log = path.read_text(errors='replace')
    checks = []
    successes, fails, rejected, reasons = [], [], [], Counter()
    routes, holds = [], []
    switches = reversals = None
    cause = "START"
    in_trial = False
    for line in log.splitlines():
        # FSM lines on stdout have no clock. Associate them with the most
        # recent ROS stamp, so shutdown activity does not extend the trial.
        stamp = re.search(r"\[[\d.]+, ([\d.]+)\]:", line)
        if stamp:
            in_trial = sample["start"] <= float(stamp.group(1)) <= sample["end"]
        if not in_trial and "[Rolling]" not in line:
            continue
        match = re.search(r"\[Traffic\] switches=(\d+) reversals=(\d+)", line)
        if match:
            switches, reversals = map(int, match.groups())
        if "[Traffic] brake and hold" in line:
            holds.append(cause)
        match = re.search(r"\[Traffic\] failed=\w+ wall_ms=([\d.]+)", line)
        if match:
            rejected.append(float(match.group(1)))
        match = re.search(r'\[Rolling\] (\w+) deadline=([\d.]+) issued=([\d.]+) wall_ms=([\d.]+)', line)
        if match:
            action, deadline, issued, wall = match.groups()
            if sample["start"] <= float(issued) <= sample["end"]:
                entry = dict(action=action, issued=float(issued), deadline=float(deadline),
                             wall_ms=float(wall))
                entry.update(re.findall(r"(cause|reason)=(\w+)", line))
                checks.append(entry)
                if action != "commit":
                    fails.append(float(wall))
        match = re.search(r'\[Traffic\] trajectory=\d+ path=(\d+).*wall_ms=([\d.]+)', line)
        if match:
            route, wall = match.groups()
            successes.append(float(wall))
            if route != "0" and (not routes or routes[-1] != route):
                routes.append(route)
        match = re.search(r'\[([A-Z_]+)\]: from', line)
        if match:
            event = match.group(1)
            reasons[event] += 1
            if ' to REPLAN_TRAJ' in line or event == 'TRIG':
                cause = event
            if holds and event in ('END_CLEARANCE', 'GOAL_BRAKE', 'YIELD',
                                   'REVERSE_GOAL', 'BLOCKED_GOAL', 'TRAFFIC_STALE'):
                holds[-1] = event
    def p95(times):
        return sorted(times)[math.ceil(len(times)*.95)-1] if times else None
    sample.update(deadline_checks=checks, planning=dict(events=dict(reasons),
        hold_context=holds, topology_switches=switches, topology_reversals=reversals,
        rejected_p95_ms=p95(rejected), rejected_count=len(rejected),
        success_p95_ms=p95(successes), rolling_failure_p95_ms=p95(fails),
        path_id_changes=max(0, len(routes)-1),
        path_id_returns=sum(i==j for i,j in zip(routes,routes[2:]))))
    return sample


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('group', choices=('before', 'after', 'scenarios'))
    parser.add_argument('runs', nargs='+', metavar='LOG:EXIT_CODE')
    args = parser.parse_args()
    folder = Path("docs/dpcbf")
    spec = digest([folder/'rviz_goals.json', Path('src/TGH-Planner/car_simulator/dpcbf/config/demo.yaml'),
                   Path('src/TGH-Planner/TGH_Planner/plan_manage/config/traffic.yaml')])
    trials = [record(Path(path), int(code)) for path,code in
              (a.rsplit(':', 1) for a in args.runs)]
    if args.group == 'before':
        for t in trials:
            t["planning"]["rejected_count"] = None  # No rejection timer in this baseline.
    if len(set(t['log'] for t in trials)) != len(trials):
        parser.error("duplicate trial")
    data = dict(version=1, source_sha256=source(), scenario_sha256=spec,trials=trials)
    if args.group == 'scenarios':
        data['scenario_files_sha256'] = {
            name: digest([folder/(name+'.yaml')])
            for name in ('rolling', 'paired', 'blocked', 'waiting', 'parked')
        }
    dest = folder/'results'/('stops_'+args.group+'.json')
    dest.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    print(dest, data["source_sha256"], len(trials), sum(t['stop_count'] for t in trials), sum(t['creep_s'] for t in trials))
    if any(t['stop_version'] != 1 or t['gaps_ns'] or
           t['coverage_ns'] != [[round(t['start']*1e9), round(t['end']*1e9)]]
           for t in trials):
        raise SystemExit("observation coverage incomplete")
    if args.group == 'scenarios':
        expected = [('rolling', True, True, False), ('paired', True, True, False),
                    ('blocked', True, True, False), ('waiting', True, True, False),
                    ('parked', True, True, False), ('waiting', False, True, False),
                    ('demo', True, True, True), ('demo', True, False, False)]
        actual = [(t['scenario'], t['traffic_forecast'], t['bicycle'], t['enable_tcbs'])
                  for t in trials]
        if actual != expected or not trials[0]['rolling']['ok'] or any(
                t['exit_code'] or not t['ok'] or not t['arrived'] or
                t['traffic_level'] != 4 or not t['monitor_complete'] or
                t['min_margin'] < 0 or t['negative_margin_s'] or
                any(c['issued'] > c['deadline'] for c in t['deadline_checks'])
                for t in trials):
            raise SystemExit("scenario regression failed")
