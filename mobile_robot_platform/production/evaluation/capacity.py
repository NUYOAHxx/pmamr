"""Evaluate equal-work fleet trials using the existing synchronized acceptance replay."""
import json
from math import isfinite
from statistics import median
from vehicle_core.course import require, digest, read_json
from evaluation.verify import evaluate


def measure(root, trial, cycles):
    require(digest(root/'fleet.json')==trial['manifest'],'车队输入已改变')
    result = evaluate(root)
    require(result['status']=='passed', result.get('reason') or '同步验收未通过')
    saved = read_json(root/'evaluation.json')
    # JSON serializes measured centre tuples as lists.
    comparable = json.loads(json.dumps(result, allow_nan=False))
    require(saved == comparable, '验收记录与复算不一致')
    robots=result['robots']
    require(len(robots)==trial['count']==len(trial['routes']),'车队规模不一致')
    clearance=[]
    for i,route in enumerate(trial['routes'],1):
        proof=robots[f'robot{i:02}']
        actual=[(v['target'],v['cycle']) for v in proof['visits'] if v['status']=='passed']
        expected=[(key,k) for k in range(1,cycles+1) for key in [*route['ids'],'返回起点']]
        require(actual==expected,'巡回工作量不一致')
        clearance.append(proof['diagnostics']['min_clearance_mm'])
    seconds=result['elapsed_s']
    require(isfinite(seconds) and seconds>0 and all(isfinite(v) and v>=0 for v in clearance),'缺少有效时间或净距')
    return dict(seconds=seconds, clearance=min(clearance),
                waiting=sum(v['yield_ns'] for v in result['traffic'].values())/1e9)


def compare(trials, workload, repeats, demand):
    """Require complete repeats. Budget choice uses worst observed throughput."""
    groups=[]
    for n in sorted({v['count'] for v in trials}):
        rows=[v for v in trials if v['count']==n]
        if (len(rows)!=repeats or {v['repeat'] for v in rows}!=set(range(1,repeats+1))
                or any(v['status']!='passed' for v in rows)):
            continue
        durations=[v['seconds'] for v in rows]
        throughput=3600*workload/max(durations)
        groups.append(dict(count=n,seconds=median(durations),throughput=throughput,
                           clearance=min(v['clearance'] for v in rows),
                           waiting=median(v['waiting'] for v in rows),
                           meets=throughput>=demand,per_vehicle=throughput/n))
    done=all(t['status'] in ('failed','invalid','passed','halted') for t in trials)
    candidates=[r for r in groups if r['meets']]
    winner=None
    if done and candidates and not any(t['status']=='invalid' for t in trials):
        winner=(candidates[0] if demand else max(candidates,key=lambda r:r['throughput']))['count']
    return dict(groups=groups,winner=winner,done=done)
