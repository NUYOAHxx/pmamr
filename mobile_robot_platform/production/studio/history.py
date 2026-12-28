"""Read local RUN summaries only. Never open paths named by a result or re-run verification."""

import csv
import io
import json
import math
import os
import stat
from collections import Counter
from contextlib import contextmanager
from pathlib import Path

from .preflight import USED

_JSON_LIMIT = 2 * 1024 * 1024
_CSV_LIMIT = 8 * 1024 * 1024
_MAX_ENTRIES = 4096
_MAX_RECORDS = 50000
_MAX_ROWS = 5000
_ERRORS = ("position_error_mm", "shortest_yaw_error_deg", "sim_s")
_VERDICTS = {"passed", "failed", "invalid"}
_STATUSES = _VERDICTS | {
    "prepared",
    "pending",
    "incomplete",
    "halted",
    "recorded",
    "screened",
    "rejected",
}


@contextmanager
def _directory(path, parent_fd=None):
    # Anchor each component separately; a rename cannot redirect subsequent opens.
    fd = None
    try:
        for part in path.parts or (".",):
            if part == "..":
                raise ValueError("不允许上级目录")
            child = os.open(
                part,
                os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW,
                dir_fd=parent_fd if fd is None else fd,
            )
            if fd is not None:
                os.close(fd)
            fd = child
        yield fd
    except (OSError, csv.Error, RecursionError, OverflowError, TypeError, KeyError, IndexError, AttributeError) as exc:
        raise ValueError("无法读取历史试验") from exc
    finally:
        if fd is not None:
            os.close(fd)


def _text(value):
    if isinstance(value, str):
        return value[:512].encode("utf-8", "replace").decode("utf-8")
    return ""


def _number(value):
    if value is None or value == "":
        return ""
    if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        raise TypeError("指标不是数字")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("指标不是有限值")
    return number


def _integer(value):
    if len(value) > 64:
        raise ValueError("整数过长")
    return int(value)


def _object(value):
    if not isinstance(value, dict):
        raise TypeError("需要 JSON 对象")
    return value


class _Run:
    def __init__(self, fd, name, detail, comparison=False):
        self.comparison = comparison
        self.fd = fd
        name.encode("utf-8")  # Reject undecodable filenames rather than returning an unusable ID.
        self.name = name
        self.detail = detail
        self.batch_proofs = {}
        self.proof = {}
        self.metrics = {}
        self.rows = []
        self.counts = Counter()
        self.total = 0

    def has(self, filename):
        try:
            return stat.S_ISREG(os.stat(filename, dir_fd=self.fd, follow_symlinks=False).st_mode)
        except FileNotFoundError:
            return False

    def read(self, filename, limit):
        fd = os.open(filename, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=self.fd)
        with os.fdopen(fd, "rb") as stream:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
                raise ValueError("不是普通文件或文件过大")
            data = stream.read(limit + 1)
            if len(data) > limit:
                raise ValueError("文件过大")
            return data.decode("utf-8-sig")

    def data(self, filename, expected=dict):
        value = json.loads(
            self.read(filename, _CSV_LIMIT if filename in ("mission.json","evaluation.json") else _JSON_LIMIT),
            parse_constant=_number,
            parse_float=_number,
            parse_int=_integer,
        )
        if not isinstance(value, expected):
            raise TypeError("历史文件结构错误")
        return value

    def add(self, source, status, *, run="", model="", target="", reason=""):
        if self.total >= _MAX_RECORDS:
            raise ValueError("记录过多")
        if not isinstance(status, str) or status not in _STATUSES:
            status = "invalid"
        values = {key: _number(source.get(key)) for key in _ERRORS}
        self.total += 1
        self.counts[status] += 1
        if self.detail and len(self.rows) < _MAX_ROWS:
            self.rows.append(
                dict(
                    run=_text(run or source.get("run")),
                    **({"min_clearance_mm":_number(source.get("min_clearance_mm"))}
                       if self.comparison and source.get("min_clearance_mm") not in ("",None) else {}),
                    **({k: _text(source.get(k)) for k in ("variant", "planner", "controller")}
                       if self.comparison else {}),
                    model=_text(source.get("model") or source.get("vehicle") or model),
                    target=_text(source.get("target") or target),
                    status=status,
                    reason=_text(
                        reason
                        or source.get("reason")
                        or source.get("isaac_fault")
                        or source.get("ros_fault")
                        or source.get("fault")
                    ),
                    **values,
                )
            )

    def batch(self):
        screen = self.has("screen.json")
        prepared = self.has("batch.json")
        modes = set()
        snapshot = self.has("results.csv")
        if snapshot:
            rows = csv.DictReader(
                io.StringIO(self.read("results.csv", _CSV_LIMIT), newline=""), strict=True
            )
            fields = rows.fieldnames or []
            if (
                not {"run", "status"} <= set(fields)
                or len(fields) > 256
                or len(set(fields)) != len(fields)
            ):
                raise ValueError("结果表头错误")
            # screen_mode is also populated in closed-loop batches. Only the
            # screening flag/actual verdicts identify an exported screen CSV.
            screen = screen or "screened" in fields
        else:
            rows = self.data("screen.json" if screen else "batch.json", list)
        for row in rows:
            mode = _object(row).get("screen_mode")
            if mode in ("2D", "USD AABB"):
                modes.add(mode)
            if snapshot:
                if None in row or None in row.values():
                    raise ValueError("结果列数错误")
                if self.detail and len(self.rows)<_MAX_ROWS and row["status"] in ("failed","invalid","rejected"):
                    from evaluation.diagnosis import batch_proof
                    self.batch_proofs[len(self.rows)] = batch_proof(row)
                self.add(row, row["status"])
            elif row.get("rejected"):
                self.add(row, "rejected", reason=row["rejected"])
            else:
                self.add(row, "screened" if row.get("screened") is True else "pending")
        screen = screen or "screened" in self.counts
        if not self.total or (screen and "passed" in self.counts):
            raise ValueError("空结果或预筛状态冲突")
        kind = "screen" if screen else "batch"
        self.metrics["记录数（条）"] = self.total
        if screen:
            self.metrics["预筛候选（条）"] = self.counts["screened"]
            if modes:
                self.metrics["预筛模式"] = " / ".join(sorted(modes))
        for status in ("halted", "invalid", "failed", "incomplete"):
            if self.counts[status]:
                return kind, status
        if self.counts["pending"] or self.counts["prepared"]:
            fresh = prepared and set(self.counts) <= {"prepared", "pending", "rejected"}
            return kind, "prepared" if fresh and not self.has("kit.lock") else "pending"
        # A table is a snapshot, not a batch-level acceptance verdict.
        return kind, "screened" if screen else "recorded"

    def mission(self):
        state = self.data("mission.json")
        tasks, done, rounds = (state.get(key, []) for key in ("tasks", "done", "rounds"))
        if not all(isinstance(value, list) for value in (tasks, done, rounds)):
            raise ValueError("任务文件结构错误")
        self.metrics.update({"任务（项）": len(tasks), "已完成（项）": len(done)})
        if tasks and all("comparison" in t for t in tasks):
            legs = {key: leg["run"] for leg in rounds for key in leg["jobs"].values()}
            measurements = {key: values for leg in rounds for key, values in leg.get("measurements", {}).items()}
            completed = set(done)
            stopped = self.has("halt.json")
            started = self.has("kit.lock")
            for task in tasks:
                name = task["eligible"][0]
                robot = state["robots"][name]
                comp = task["comparison"]
                key = task["id"]
                status = "prepared"
                if key in completed:
                    status = "recorded"
                elif key in legs and started:
                    status = "halted" if stopped else "pending"
                values = {k: measurements.get(key, {}).get(k) for k in _ERRORS}
                self.add({**robot.get("navigation", {}), **values}, status, run=f"{name} · {legs.get(key, '待调度')}",
                         model=robot["vehicle"]["model"], target=f"第 {comp['repeat']} 圈 · {comp['target']['id']}")
        else:
            for leg in rounds:
                status = "recorded" if _object(leg).get("evaluation_sha256") else "pending"
                self.add(leg, status)
        if (
            self.has("complete.json")
            and self.data("complete.json").get("done") == done
            and len(done) == len(tasks)
        ):
            return "recorded"
        return "pending" if done or self.has("kit.lock") else "prepared"

    def physics(self):
        if not self.has("bench_result.json"):
            return "pending" if self.has("physx.jsonl") else "prepared"
        result = self.data("bench_result.json")
        status = result.get("status")
        if status not in ("recorded", "failed"):
            status = "invalid"
        self.add(result, status, run=self.name)
        for key, label in [
            ("travel_m", "行程（m）"),
            ("displacement_m", "净位移（m）"),
            ("test_travel_m", "测试阶段行程（m）"),
            ("max_offset_m", "落地后最大水平偏移（m）"),
            ("peak_tracking_error_m", "跟踪误差峰值（m）"),
            ("peak_wheel_slip_m_s", "轮滑速度峰值（m/s）"),
        ]:
            if result.get(key) is not None:
                self.metrics[label] = _number(result[key])
        return status

    def trial(self, halt):
        evaluated = self.has("evaluation.json")
        fleet = self.has("fleet.json")
        if evaluated:
            result = self.data("evaluation.json")
            status = _text(result.get("status"))
            if status not in _VERDICTS:
                status = "invalid"
        elif self.has("isaac_result.json"):
            result = self.data("isaac_result.json")
            status = "failed" if result.get("status") == "failed" or result.get("fault") else "pending"
        elif halt is not None:
            result, status = halt, "halted"
        elif fleet or self.has("manifest.json"):
            result = {}
            marker = next((f for f in USED if self.has(f)), None)
            status = "pending" if marker else "prepared"
            if marker:
                self.metrics["运行状态"] = f"已有 {marker}，请核对仿真状态，不能重复挂载"
        else:
            raise ValueError("不是历史试验目录")
        self.proof = result
        if self.detail:
            for name,item in (_object(result.get("robots",{})).items() if fleet else [("",result)]):
                item = _object(item)
                motion = _object(_object(item.get("diagnostics") or {}).get("motion") or {})
                last = _object(item.get("last_drive") or {})
                if last and status=="failed":
                    key = name+" " if name else ""
                    self.metrics[key+"中断阶段"] = _text(last.get("phase"))
                    self.metrics[key+"中断前轮速里程计与刚体速度差（m/s）"] = _number(last.get("velocity_gap_m_s"))
                for key,label in (("wheel_error_p95_rad_s","轮速跟踪误差 P95（rad/s）"),
                                  ("steering_error_peak_rad","最大舵角偏差（rad）"),
                                  ("odometry_error_p95_m_s","轮式里程计与刚体速度差 P95（m/s）"),
                                  ("yaw_rate_error_p95_rad_s","偏航角速度差 P95（rad/s）")):
                    if key in motion:
                        self.metrics[(name+" " if name else "")+label] = _number(motion[key])
        if self.detail and not fleet and self.has("ros_trial.json"):
            try:
                trial = self.data("ros_trial.json")
                audit = _object(trial.get('navigation_readback') or {})
                state = {'matched': '抽查一致', 'partial': '未完全核对', 'mismatch': '不一致，已拦截',
                         'unavailable': '无法复现冻结配置'}.get(audit.get('status'), '无读回记录')
                self.metrics['Nav2 启动参数'] = f"{state} · 已核对 {audit.get('checked', 0)} 项"
                for key, diff in list(_object(audit.get('differences', {})).items())[:8]:
                    self.metrics['参数偏差 ' + key] = f"冻结 {diff.get('expected')} · 节点 {diff.get('actual')}"
                changes = trial.get('travel_changes', [])
                reasons = Counter(row.get("reason") for row in changes if row.get("controller") == "Maneuver")
                if changes:
                    self.metrics["全向机动请求"] = (f"{sum(reasons.values())} 次，弯道 {reasons['bend']} 次，"
                                                  f"前方净距不足 {reasons['obstacle']} 次")
            except (ValueError, TypeError, OSError, AttributeError, OverflowError):
                self.metrics["行驶策略"] = "无法读取切换记录"
        if fleet or "robots" in result:
            roster = self.data("fleet.json") if fleet else {}
            robots = _object(result.get("robots", {}))
            members, patrols = {}, {}
            if self.detail and self.has("studio.json"):
                try:
                    meta = self.data("studio.json")
                    members = _object(meta.get("members", {}))
                    patrols = _object(meta.get("patrols", {}))
                except (TypeError, ValueError, OSError):
                    pass
            for name in sorted(roster.keys() | robots.keys()):
                proof = _object(robots.get(name, {}))
                traffic = _object(result.get("traffic", {})).get(name)
                if self.detail and isinstance(traffic, dict):
                    self.metrics[name+" 导航让行（s）"] = round(traffic["yield_ns"]/1e9, 3)
                    self.metrics[name+" 巡回待发（s）"] = round(traffic["reservation_ns"]/1e9, 3)
                    self.metrics[name+" 退让次数"] = _number(traffic["retreats"])
                info = members.get(name)
                if self.comparison and isinstance(info, dict):
                    proof = {**proof, **{k: _text(info.get(k)) for k in ("model","planner","controller")}}
                visits = proof.get("visits", [])
                plan = patrols.get(name, [])
                if visits or plan:
                    self.metrics["调度方式"] = "异步巡回"
                    if plan and visits and len(plan) != len(visits):
                        status = "invalid"
                    for i, item in enumerate(visits or plan, 1):
                        label = f"{i} · 第 {item['cycle']} 圈 · {item['target']}"
                        fields = {k: proof.get(k) for k in ("model", "vehicle", "planner", "controller")}
                        item_status = item["status"] if visits else ("incomplete" if evaluated else status)
                        self.add({**fields, **item, "target": label}, item_status, run=name)
                else:
                    self.add(proof, proof.get("status", "pending" if evaluated else status), run=name)
            if status == "passed" and (
                not robots
                or self.counts["passed"] != self.total
                or (roster and roster.keys() != robots.keys())
            ):
                status = "invalid"
            self.metrics["车辆（台）"] = len(roster.keys() | robots.keys())
            return "fleet", status
        case = self.data("case.json") if self.has("case.json") else {}
        model = _object(case.get("vehicle", {})).get("model")
        target = _object(case.get("comparison", {})).get("target", {})
        self.add(result, status, run=self.name, model=model, target=_object(target).get("id"))
        for key, label in [
            ("position_error_mm", "位置误差（mm）"),
            ("shortest_yaw_error_deg", "航向误差（°）"),
            ("sim_s", "仿真时长（s）"),
            ("collision_count", "碰撞（次）"),
            ("settled_seconds", "稳定时长（s）"),
        ]:
            if result.get(key) is not None:
                self.metrics[label] = _number(result[key])
        return "single", status

    def parse(self):
        halt = self.data("halt.json") if self.has("halt.json") else None
        if any(self.has(file) for file in ("results.csv", "screen.json", "batch.json")):
            kind, status = self.batch()
        elif self.has("mission.json"):
            kind, status = "mission", self.mission()
        elif self.has("dynamics.json") or self.has("bench_result.json"):
            kind, status = "physics", self.physics()
            if self.has("dynamics.json"):
                cfg = self.data("dynamics.json").get("supplier")
                if cfg:
                    kind = "supplier"
                    self.metrics["原车文件"] = Path(cfg["robot"]).name
                    self.metrics["试验方式"] = "静置" if cfg["mode"]=="settle" else "轮速驱动"
                    self.metrics["设定时长（s）"] = cfg["duration"]
                    from math import degrees
                    x,y,yaw = cfg["start_map"]
                    self.metrics["地图起点"] = f"{x:.3f} m / {y:.3f} m / {degrees(yaw):.1f}°"
                    self.metrics["车头校正"] = f'{cfg["rotation"]}°'
                    if cfg["rates"]:
                        self.metrics["关节目标（rad/s）"] = "、".join(f"{k} {v}" for k,v in cfg["rates"].items())
        else:
            kind, status = self.trial(halt)
        if self.detail and kind in ("mission", "fleet", "single", "batch") and self.has("studio.json"):
            try:
                meta = self.data("studio.json")
                draft = meta.get("draft") or (meta.get("drafts") or [{}])[0]
                if _text(draft.get('name')):
                    self.metrics['试验来源'] = _text(draft.get('name')) + (
                        f" · v{meta['revision']}" if type(meta.get('revision')) is int else '')

                members = (draft.get("fleet_plan") or {}).get("profiles") if kind == "fleet" else None
                profiles = members or meta.get("drafts") or [draft]
                files = [f"{i} · " + ("原车关节驱动 · " if (v.get("robot_plan") or {}).get("physical") else "等效驱动 · ") + _text((v.get("robot_plan") or {}).get("name"))
                         for i,v in enumerate(profiles,1) if v.get("vehicle_source") == "supplier"]
                dynamic = [str(i) for i,v in enumerate(profiles,1)
                           if v.get("vehicle_source")!="supplier" and v.get("design_physics") is not None]
                if dynamic:
                    self.metrics["自建 PhysX 机构"] = ("车号 " if members else "方案 " if meta.get("drafts") else "车辆 ")+"、".join(dynamic)
                if files:
                    label = "车号" if members else "方案" if meta.get("drafts") else "车辆"
                    self.metrics["厂商车辆"] = label + " " + "、".join(files)
            except (ValueError, OSError, TypeError, AttributeError):
                pass
        if status == "prepared":
            marker = next((f for f in USED if self.has(f)), None)
            if marker:
                status = "pending"
                self.metrics["运行状态"] = f"已有 {marker}，请核对仿真状态，不能重复挂载"
        if halt is not None:
            status = "halted"
            self.metrics["中止原因"] = _text(halt.get("reason"))
        summary = {"id": self.name, "kind": kind, "status": status, "mtime": os.fstat(self.fd).st_mtime}
        if self.detail:
            summary.update(
                metrics=self.metrics, rows=self.rows, counts=dict(self.counts), total=self.total
            )
        if self.detail and kind in ('screen','batch') and self.has('sensor_layouts.json'):
            try:
                items = self.data('sensor_layouts.json',list)
                summary['sensor_layouts'] = [dict(variant=_text(item['variant']),label=_text(item['label']),
                    height_mm=_number(item['height_mm']),roof_blocked_deg=_number(item['roof_blocked_deg']),
                    directions={_text(k):_number(v) for k,v in _object(item['directions']).items()})
                    for item in items[:96]]
            except (ValueError, KeyError, TypeError, OSError, OverflowError):
                summary['metrics']['传感器布局']='附加布局记录无效，请复核原试验'
        if self.detail and kind == "fleet" and self.has("supply.json"):
            from vehicle_core.supply import STEPS
            try:
                events = self.data("supply.json",list)
                summary["supply"] = [dict(label=_text(e["label"]) if i==6 else STEPS[i][1], source=_text(e["source"]), stamp_ns=_number(e["stamp_ns"]))
                                     for i,e in enumerate(events) if e["action"] == STEPS[i][0] or (i==6 and e["action"]=="alternate")]
            except (KeyError, IndexError, ValueError, TypeError, OSError):
                summary["supply"] = []
        if self.detail and self.comparison and kind=="screen" and self.has("screen.json"):
            from evaluation.selection import screen_overview
            try:
                summary.update(screen_overview(self.data("screen.json",list)))
            except (KeyError,TypeError,ValueError,OverflowError,OSError):
                pass
        if self.detail and self.comparison and kind == "batch" and status in ("failed","recorded") and self.has("batch.json"):
            from evaluation.ranking import rank
            try:
                roster=self.data("batch.json", list)
                if any('previous_run' in row for row in roster):
                    summary["metrics"]["选型范围"]="复测子集，仅对照记录，不参与全场推荐"
                else:
                    summary["ranking"] = rank(self.rows, roster)
            except (KeyError, TypeError, ValueError, OverflowError, OSError):
                summary["ranking"] = []
        if self.detail:
            from evaluation.diagnosis import diagnose
            summary["diagnosis"] = diagnose(summary,self.proof,self.batch_proofs)
        return summary


def read_run(root: Path, *, comparison=False) -> dict:
    """Read one RUN; the caller selects the allowed root. Never descend into it."""
    with _directory(root) as fd:
        return _Run(fd, root.name or root.absolute().name, True, comparison).parse()


def list_runs(parent: Path) -> list[dict]:
    """Index direct child RUNs only, ignoring unreadable or malformed siblings."""
    runs = []
    with _directory(parent) as fd, os.scandir(fd) as entries:
        for index, entry in enumerate(entries):
            if index >= _MAX_ENTRIES:
                raise ValueError("共享目录条目过多")
            try:
                if entry.is_dir(follow_symlinks=False):
                    with _directory(Path(entry.name), fd) as child:
                        runs.append(_Run(child, entry.name, False).parse())
            except (OSError, ValueError):
                continue
    return sorted(runs, key=lambda item: (-item["mtime"], item["id"]))


def trial_audit(root):
    """Read bounded, recorded evidence only. Do not reopen any USD paths from the record."""
    with _directory(root) as fd:
        record = _Run(fd, root.name, True)
        failure = record.has('isaac_preflight_failure.json')
        name = 'isaac_preflight_failure.json' if failure else 'isaac_preflight.json'
        evidence = _object(json.loads(record.read(name, _CSV_LIMIT))) if record.has(name) else {}
        result = record.data('evaluation.json') if record.has('evaluation.json') else {}
        case = record.data('case.json') if record.has('case.json') else {}
    colliders = _object(evidence.get('colliders') or {})
    geometry = _object(colliders.get('geometry', {}))
    boxes, shapes, observed = 0, [], set()
    probes = []
    for item in evidence.get('probes', []):
        if _object(item).get('probe') != 'overlap':
            continue
        hits = [_text(hit) for hit in item['hits']]
        observed.update(hits)
        extents = item.get('half_extents_m') or []
        probes.append(dict(root=_text(item.get('expected_root')), hits=hits,
                           size_mm=[round(2000*_number(v), 3) for v in extents]))
    audited = {path for paths in _object(colliders.get('obstacles', {})).values() for path in paths}
    for path, row in geometry.items():
        kind, approx = _text(_object(row).get('type')), _text(row.get('approximation'))
        box = kind == 'Cube' or approx == 'boundingCube'
        enabled = row.get('enabled') is True
        boxes += int(box and enabled)
        sources = {k: [_text(v) for v in layers] for k,layers in _object(row.get('sources', {})).items()
                   if k in ('enabled', 'approximation') and isinstance(layers,list)}
        shapes.append(dict(path=_text(path), kind=kind, approximation=approx, enabled=enabled,
                           box=box, sources=sources, obstacle=path in audited, hit=path in observed))
    checks = []
    target = _object(_object(case.get('comparison') or {}).get('target') or {})
    for visit in result.get('visits') or [result]:
        docking = _object(_object(visit).get('docking') or {})
        if not docking and 'station_map' not in target:
            continue
        check = _object(docking.get('interface') or {})
        limits = _object(check.get('limits') or target.get('interface') or {})
        worst = _object(check.get('worst') or {})
        checks.append(dict(target=_text(visit.get('target') or target.get('id')), source=_text(limits.get('source')),
                           status=_text(check.get('status')) or ('pending' if limits else 'unconfigured'),
                           gap=_number(docking.get('gap_error_mm')), gap_limit=_number(docking.get('gap_limit_mm')),
                           matched=docking.get('matched') is True, gap_passed=docking.get('within_tolerance') is True,
                           measurements=[dict(key=k, value=_number(worst.get(k)), limit=_number(limits.get(k)))
                                         for k in ('normal_mm','tangent_mm','yaw_deg')]))
    installed = _object(_object(case.get('vehicle') or {}).get('design') or {}).get('mounted_navigation') is True
    pair = _object(result.get('mounted_navigation') or {})
    return dict(mounted=installed, scan_pairs=_number(pair.get('frames')), matched=pair.get('subscribers_matched') is True,
                failure=failure, reason=_text(evidence.get('reason')), boxes=boxes, shapes=shapes,
                probes=probes, missing=sorted(audited-observed), unexpected=sorted(observed-audited), checks=checks)


def replay_member(root, member):
    import re

    with _directory(root) as fd:
        record = _Run(fd, root.name, True)
        if record.has("batch.json") and re.fullmatch(r"r[0-9]{5}", member):
            rows = json.loads(record.read("batch.json", _CSV_LIMIT))
            if isinstance(rows, list) and any(isinstance(r, dict) and r.get("run") == member for r in rows):
                return root / member
        if record.has("fleet.json") and re.fullmatch(r"[a-z][a-z0-9_]*", member):
            if member in record.data("fleet.json"):
                return root / member
    raise ValueError("找不到对应批次或车队成员")


def replay_model(root, store=None, parent=None):
    with _directory(root) as fd:
        record = _Run(fd, root.name, True)
        if not record.has("case.json"):
            return None
        case = record.data("case.json")
        model = _object(case.get("vehicle_model", {}))
        if not model:
            return None
        wheels = model.get("wheels", [])
        if not isinstance(wheels, list) or len(wheels) > 16:
            raise ValueError("轮组信息异常")
        def values(obj, keys):
            return {k: float(_number(obj[k])) for k in keys.split()}

        body = values(model, "length width height center_x center_y")
        body["wheels"] = [values(_object(w), "x y radius width yaw") for w in wheels]
        body["payload"] = [float(_number(n)) for n in model.get("payload", [])[:5]]
        if store is None:
            return body
        from vehicle_core import course, model as models
        from vehicle_core.visual import _wheel_geometry
        from . import mechanics

        body["floor"] = float(_number(case.get("floor_z_m", 0)))
        if record.has("manifest.json"):
            expected = record.data("manifest.json").get("inputs_sha256", {}).get("usd")
            if expected and parent:
                generated = store.runs / ".studio-scenes" / parent.name / "FAB.usda"
                if (generated.is_file() and generated.resolve() == generated
                        and course.digest(generated) == expected):
                    body["scene"] = "generated-" + parent.name + "?sha=" + expected
            for key in store.sources:
                try:
                    path, raw = store.source(key)
                    usd = (path.parent / raw["usd"]).resolve()
                    if expected and usd.is_file() and course.digest(usd) == expected:
                        body["scene"] = key
                        break
                except (OSError, ValueError, KeyError):
                    continue
        try:
            selection = case["vehicle"]
            if selection["model"] not in models.MODELS:
                return body
            v = models.load_model(selection)
            if json.loads(json.dumps(v.snapshot())) != model:
                return body
            body["assembly"] = mechanics.assembly_data(selection)
            for wheel, info in zip(v.wheels, body["wheels"], strict=True):
                fork, rotating = _wheel_geometry(v, wheel)
                info.update(sign=wheel.motor_sign, fork=[wheel.name+"/"+p.name for p in fork],
                            spinning=[wheel.name+"/"+p.name for p in rotating])
        except (ValueError, KeyError, TypeError, IndexError, AttributeError, OSError):
            pass
        return body


def replay(root):
    from vehicle_core.model import raw_pose
    from evaluation.diagnosis import enrich_frame

    frames = []
    with _directory(root) as fd:
        try:
            log = os.open("raw_gt.jsonl", os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)
        except FileNotFoundError:
            return []
        with os.fdopen(log, "rb") as stream:
            info = os.fstat(log)
            if not stat.S_ISREG(info.st_mode) or info.st_size > 256 * 1024**2:
                raise ValueError("仅支持 256 MiB 以内的单车日志")
            stride = 1
            previous = 0
            last_event = None
            retained = 0
            for i, line in enumerate(stream):
                try:
                    row = json.loads(line)
                    pose = raw_pose(row)
                    wheels = row.get("wheel_rad_s", [])
                    steer = row.get("steer_rad", [])
                    spins = row.get("wheel_position_rad", [])
                    count = row.get("collision_count", 0)
                    values = [pose.x, pose.y, pose.yaw, row["stamp_ns"], count, *wheels, *steer, *spins]
                    if len(values) > 69 or not all(math.isfinite(v) for v in values):
                        raise ValueError()
                    frame = dict(x=pose.x, y=pose.y, yaw=pose.yaw, time=row["stamp_ns"]/1e9,
                                 spins=spins, wheels=wheels, steer=steer, hit=count > previous, fault=_text(row.get("fault")))
                    enrich_frame(row, frame)
                    if row.get('wait_reason'):
                        frame['wait'] = _text(row['wait_reason'])
                    previous = count
                    event = (frame.get("phase"),frame.get("visit"),frame.get("wait"),frame["fault"])
                    if event != last_event and retained < 1500:
                        frame["_transition"] = True
                        retained += 1
                    last_event = event
                    if i % stride == 0 or frame["hit"] or frame.get("_transition"):
                        frames.append(frame)
                    if len(frames) >= 4000:
                        frames = [f for n, f in enumerate(frames) if n % 2 == 0 or f["hit"] or f.get("_transition")]
                        if len(frames) > 3500:
                            raise ValueError("碰撞事件过多")
                        stride *= 2
                except (ValueError, KeyError, TypeError, AttributeError) as exc:
                    raise ValueError(f"第 {i+1} 帧数据异常或日志仍在写入") from exc
            if frames and frames[-1] is not frame:
                frames.append(frame)
    for frame in frames:
        frame.pop("_transition",None)
    return frames


def timeline(root):
    """Aggregate original samples before any replay decimation, on the common simulation clock."""
    from evaluation.diagnosis import PHASE
    spans = []
    previous = None
    collisions = 0
    with _directory(root) as fd:
        try:
            log = os.open('raw_gt.jsonl', os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)
        except FileNotFoundError:
            return []
        with os.fdopen(log, 'rb') as stream:
            info = os.fstat(log)
            if not stat.S_ISREG(info.st_mode) or info.st_size > 256 * 1024**2:
                raise ValueError('仅支持 256 MiB 以内的单车日志')
            for i, line in enumerate(stream, 1):
                try:
                    row = json.loads(line)
                    stamp = row['stamp_ns']
                    if type(stamp) is not int or not 0 <= stamp < 2**63 or (previous is not None and stamp < previous):
                        raise ValueError()
                    count = row.get('collision_count', 0)
                    if type(count) is not int or count < 0:
                        raise ValueError()
                    phase = _text(row.get('phase')) or '未标注'
                    visit = row.get('visit')
                    wait = _text(row.get('wait_reason'))
                    fault = _text(row.get('fault'))
                    label = PHASE.get(phase, phase)
                    if type(visit) is int and 0 <= visit < 250:
                        label = f'第 {visit + 1} 段 · {label}'
                    kind = 'fault' if fault else 'wait' if wait else 'phase'
                    if fault or wait:
                        label += ' · ' + (fault or wait)
                    if spans:
                        spans[-1]['end'] = stamp / 1e9
                    if not spans or spans[-1]['label'] != label or spans[-1]['kind'] != kind or count > collisions:
                        if len(spans) >= 5000:
                            raise ValueError('阶段变化超过 5000 次，请检查日志')
                        spans.append(dict(start=stamp / 1e9, end=stamp / 1e9, label=label,
                                          kind=kind, hits=max(0, count - collisions)))
                    previous, collisions = stamp, count
                except (ValueError, TypeError, KeyError) as exc:
                    raise ValueError(f'第 {i} 帧时间或状态异常，无法统计时间轴') from exc
    return spans
