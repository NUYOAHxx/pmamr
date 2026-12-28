"""Rank comparable, fully accepted variants from an exported batch snapshot."""
from collections import Counter, defaultdict
from math import ceil, isfinite


POLICIES = {"speed":"效率优先","precision":"精度优先","clearance":"净距优先","balanced":"综合平衡"}


def prioritize(ranked, policy):
    if policy not in POLICIES:
        raise ValueError("未知选型偏好")
    if policy == 'speed':
        return sorted(ranked,key=lambda r:(r['load'],r['seconds'],r['error'],r['yaw'],r['variant']))
    if policy == 'precision':
        return sorted(ranked,key=lambda r:(r['load'],r['error'],r['yaw'],r['seconds'],r['variant']))
    available = [r for r in ranked if r.get('clearance') is not None]
    if policy == 'clearance':
        return sorted(available,key=lambda r:(r['load'],-r['clearance'],r['seconds'],r['error'],r['variant']))
    # Min-max utilities compare only identical loads. Constant metrics do not affect order.
    scored=[]
    for load in sorted({r['load'] for r in available}):
        group=[dict(r,score=0.) for r in available if r['load']==load]
        for key,weight in [('seconds',35),('clearance',35),('error',20),('yaw',10)]:
            values=[r[key] for r in group]
            lo,hi=min(values),max(values)
            for r in group:
                distance=(r[key]-lo if key=='clearance' else hi-r[key])
                r['score']+=weight*(distance/(hi-lo) if hi!=lo else 1.)
        scored.extend(group)
    return sorted(scored,key=lambda r:(r['load'],-r['score'],r['seconds'],r['variant']))


def rank(records, roster, policy='speed'):
    if not records or len(records) != len(roster):
        return []
    by_run = {r["run"]: r for r in records}
    if len(by_run) != len(records) or set(by_run) != {r["run"] for r in roster}:
        return []
    groups = defaultdict(list)
    for row in roster:
        result = by_run[row["run"]]
        if not row["variant"] or any(result[k] != row[k] for k in ("variant", "target", "model")):
            return []
        if result["status"] not in ("passed", "failed", "rejected"):
            return []
        groups[row["variant"]].append(row)
    coverage = None
    ranked = []
    for variant, rows in groups.items():
        counts = Counter((r["target"], r["repeat"]) for r in rows)
        if max(counts.values()) != 1 or (coverage is not None and coverage != counts):
            return []
        coverage = counts
        first = rows[0]
        keys = ("model", "planner", "controller", "body_length_mm", "body_width_mm", "height_mm", "load_profile")
        if not all(isinstance(first[k],str) and 0<len(first[k])<=512 for k in ("variant","model","load_profile","planner","controller")):
            return []
        if not all(type(first[k]) in (float,int) and 0 < first[k] <= 100000 for k in keys[3:6]):
            return []
        if any(r[k] != first[k] for k in keys for r in rows):
            return []
        values = [by_run[r["run"]] for r in rows]
        if any(r["status"] != "passed" or planned.get("rejected") for r,planned in zip(values, rows, strict=True)):
            continue
        def p95(key, values=values):
            numbers = sorted(abs(float(r[key])) for r in values)
            if not all(isfinite(n) for n in numbers):
                raise ValueError("缺少验收指标")
            return numbers[ceil(.95 * len(numbers))-1]
        if any(not isinstance(r.get(k), (int, float)) for r in values
               for k in ("sim_s", "position_error_mm", "shortest_yaw_error_deg")):
            return []
        if any(float(r["sim_s"]) <= 0 for r in values):
            return []
        margins=[v.get('min_clearance_mm') for v in values]
        clearance=min(margins) if all(type(v) in (int,float) and isfinite(v) and v>=0 for v in margins) else None
        ranked.append(dict(clearance=clearance,variant=variant, model=first["model"], size=[first[k] for k in keys[3:6]],
                           load=first["load_profile"], nav=first["planner"]+" / "+first["controller"],
                           count=len(rows), seconds=p95("sim_s"), error=p95("position_error_mm"),
                           yaw=p95("shortest_yaw_error_deg")))
    return prioritize(ranked,policy)


def finalists(records, roster, limit, policy='speed'):
    """Choose up to limit variants per distinct load, without pooling payloads."""
    result = set()
    counts = Counter()
    for item in rank(records, roster,policy):
        load = item["load"]
        if counts[load] < limit:
            result.add(item["variant"])
            counts[load] += 1
    return result
