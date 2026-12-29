"""Two-robot replenishment with explicit operator acknowledgements and measured stops."""
from copy import deepcopy
import hashlib
import json
from typing import Literal, Protocol, TypedDict

from vehicle_core.course import require, write_json
from vehicle_core.model import Pose
from vehicle_core.traffic import overlap

A, B = "robot01", "robot02"
# Each confirmation unlocks at most one navigation leg. The final clearance is automatic.
STEPS = [
    ("request", "A 请求补料", 0),
    ("pickup", "B 确认取料", 1),
    ("ready", "A 确认就绪", 2),
    ("admit", "授权 B 进入交接位", 2),
    ("deliver", "B 确认交付", 3),
    ("receive", "A 确认收料", 3),
    ("reserve", "确认待命位可用并预约", 3),
    ("clear", "已退出交接位，释放工位并放行 A", 4),
]
RELEASE = [1, 2, 4, 7]
RECEIPT_CONTRACT = "mrp.supply.receipt.v1"


class ReceiptReply(TypedDict):
    contract: str
    request_id: str
    source: str
    action: str


class ReceiptAdapter(Protocol):
    """One synchronous business reply per challenge. Never a motion or clearance channel.

    External transports must supply their own authenticated integration. The
    rehearsal runner does not authorize external sources or accept credentials.
    """
    source: Literal["simulated", "operator", "external"]

    def confirm(self, request: dict) -> ReceiptReply: ...


def receipt_request(index, completed, *, standby=None, previous=None):
    """Build a JSON-compatible prompt for the simulator, never a clearance signal."""
    require(type(index) is int and 0 <= index < len(STEPS)-1, "清场只能由实测确认")
    action, label, stop = STEPS[index]
    require(type(completed) is int and completed == stop, "回执尚未获准或已过期")
    choices = [action]
    if action == "reserve" and standby:
        choices.append("alternate")
    return dict(action=action, label=label, choices=choices, completed=completed,
                previous=deepcopy(previous), standby=standby, source="simulated")


def challenge(index, completed, *, batch, draft_key, source, previous, standby):
    """Correlation only, not authentication. Bind the exact previous stop and batch."""
    require(source in ("simulated", "operator"), "预演未接入外部实物回执")
    require(isinstance(batch, str) and len(batch) == 32 and all(c in "0123456789abcdef" for c in batch),
            "回执批次无效")
    request = receipt_request(index, completed, previous=previous, standby=standby)
    request.update(contract=RECEIPT_CONTRACT, batch=batch, draft_key=draft_key, source=source, sequence=index+1)
    encoded = json.dumps(request, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()
    request["request_id"] = hashlib.sha256(encoded).hexdigest()
    return request


def receipt_reply(request, action) -> ReceiptReply:
    return dict(contract=RECEIPT_CONTRACT, request_id=request["request_id"], source=request["source"], action=action)


def check_reply(request, reply):
    require(type(reply) is dict and all(type(v) is str for v in reply.values())
            and reply.get("action") in request["choices"]
            and reply == receipt_reply(request, reply["action"]),
            "模拟回执或人工回执无效、过期或来源不符，禁止发车")
    return reply["action"]


class SimulatedReceipts:
    """Callable adapter for rehearsals. The gate owns timestamps, provenance and clearance."""
    source = "simulated"

    def __init__(self, *, alternate=False):
        require(type(alternate) is bool, "备用位选项必须是布尔值")
        self.alternate = alternate

    def __call__(self, request):
        action = request["action"]
        require(request.get("source") == "simulated" and
                any(key == action and stop == request["completed"] for key, _, stop in STEPS[:-1]),
                "只能模拟获准的业务回执")
        choice = "alternate" if self.alternate and action == "reserve" else action
        require(choice in request["choices"], "备用待命位未配置或回执无效")
        return choice

    def confirm(self, request):
        return receipt_reply(request, self(request))


def validate(settings, models):
    require(set(settings) == {A, B} and all(row["fleet"].get("supply") is True for row in settings.values()),
            "双车补料需要 A、B 两辆车")
    visits = settings[B]["fleet"]["patrol"]
    require(len(settings[A]["fleet"]["patrol"]) == 1 and len(visits) == 4 and
            len({v["comparison"]["target"]["id"] for v in visits}) == 4, "请分别选择取料、等候、交接和待命工位")
    gap = max(.03, settings[A]["clearance_m"]["vehicle"])
    a = models[A].envelope_pose(models[A].base(Pose(*settings[A]["start_center_map"])))
    boxes = [models[B].envelope_pose(models[B].base(Pose(*v["goal_center_map"]))) for v in visits]
    extra = settings[B]["fleet"].get("standby")
    if extra:
        alternative = models[B].envelope_pose(models[B].base(Pose(*extra["goal_center_map"])))
        resume = models[A].envelope_pose(models[A].base(Pose(*settings[A]["goal_center_map"])))
        require(not any(overlap(alternative, box, gap) for box in [a, resume, *boxes]),
                "备用待命位与作业位置或补料工位重叠")
    require(not any(overlap(a, b, gap) for b in boxes), "B 的工位与 A 的作业位置重叠")
    require(not any(overlap(boxes[2], boxes[i], gap) for i in (0, 1, 3)), "取料、等候与待命位必须在交接位外")


class Supply:
    def __init__(self, channels):
        self.channels = channels
        self.log = channels[B].folder.parent / "supply.json"
        require(not self.log.exists(), "补料记录已存在，请重新准备试验")
        self.events = []
        self.stamp = None
        self.arrived = -1

    def status(self):
        n = len(self.events)
        key, label, stop = STEPS[n] if n < len(STEPS) else ("", "A 已获准恢复作业", 4)
        extra = self.channels[B].group.get("standby")
        stations = [v["comparison"]["target"]["id"] for v in self.channels[B].group["patrol"]]
        if getattr(self.channels[B],"alternate",False):
            stations[3] = extra["comparison"]["target"]["id"]
        return dict(standby=extra["comparison"]["target"]["id"] if extra else None, events=self.events, label=label, occupied=4 <= n < 8,
                    action=key if 0 <= stop == self.arrived and n < 7 else "",
                    stations=stations)

    def confirm(self, key):
        if key=="alternate":
            require(self.status()["action"]=="reserve" and self.status()["standby"], "备用位尚未获准")
            b = self.channels[B]
            extra = b.group["standby"]
            goal = b.model.base(Pose(*extra["goal_center_map"]))
            self.record(alternate=True)
            b.destinations[3] = b.model.envelope_pose(goal)
            b.scene.case.settings.update(extra)
            b.scene.goal = b.scene.world_from_map.compose(goal)
            b.alternate = True
            return
        require(key and key == self.status()["action"], "尚未到站或回执已失效，请刷新")
        self.record()

    def record(self, alternate=False):
        key, label, _ = STEPS[len(self.events)]
        if key=="reserve":
            key = "alternate" if alternate else key
            label = "预约待命位 · " + (self.status()["standby"] if alternate else self.status()["stations"][3])
        events = self.events + [dict(action=key, label=label, stamp_ns=self.stamp,
                                     source="measured" if key == "clear" else "operator")]
        write_json(self.log, events)
        self.events = events

    def update(self, stamp, gap):
        self.stamp = stamp
        b = self.channels[B]
        ctrl = b.control
        self.arrived = ctrl.visit if ctrl.phase == "ready" and not b.released else -1
        if ctrl.visit == 3 and ctrl.phase == "done" and b.arrival is not None and len(self.events) == 7:
            box = b.model.envelope_pose(b.scene.case.map_from_world.compose(b.previous))
            require(not overlap(box, b.destinations[2], max(.03, gap)), "B 尚未完全退出交接位")
            self.record()
        n = len(self.events)
        return {A} if n == 8 else ({B} if n >= RELEASE[ctrl.visit] else set())


def verify(events, frames, settings, models, *, simulated=False):
    """Check each release against the recorded fleet clock and the previous measured arrival."""
    require(type(simulated) is bool, "补料回执模式无效")
    receipt_source = "simulated" if simulated else "operator"
    validate(settings, models)
    require(len(events) == len(STEPS), "补料回执不完整")
    stamps = [e["stamp_ns"] for e in events]
    require(stamps == sorted(stamps) and all(type(t) is int for t in stamps), "补料时序不一致")
    for i, (key, _, stop) in enumerate(STEPS):
        event = events[i]
        if key=="reserve" and frames.get("alternate"):
            require("standby" in settings[B]["fleet"],"未预检的待命位")
            key="alternate"
        require(event["action"] == key and event["source"] == ("measured" if key=="clear" else receipt_source),
                "补料回执顺序错误")
        if stop:
            require(frames["arrival"][stop-1] <= stamps[i], "补料确认早于停靠")
    for i, step in enumerate(RELEASE):
        require(frames["dispatch"][i] > stamps[step-1], "B 未获授权即发车")
    require(frames["first"] <= stamps[0] and frames["resume"] >= stamps[-1], "A 提前恢复作业")
    model = models[B]
    h2 = settings[B]["fleet"]["patrol"][2]["goal_center_map"]
    box = model.envelope_pose(model.base(Pose(*h2)))
    require(not overlap(box, frames["parked"], max(.03, settings[A]["clearance_m"]["vehicle"])),
            "待命车辆仍占用交接位")
