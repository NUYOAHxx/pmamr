"""Select trusted source files. Only the Isaac extension opens robot descriptions."""
import asyncio
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Literal

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

from vehicle_core import course, launcher
from vehicle_core.model import Pose
from . import scenes
from .projects import Draft, FAB
from isaac_runtime.supplier import FORMATS, validate


def choose():
    title = "选择交给 Isaac Sim 加载的可信车辆根文件"
    if sys.platform == "darwin":
        command = ["osascript","-e",f'POSIX path of (choose file with prompt "{title}")']
    elif shutil.which("zenity"):
        command = ["zenity","--file-selection","--title="+title,
                   "--file-filter=Robot | *.urdf *.usd *.usda *.usdc *.usdz"]
    elif shutil.which("kdialog"):
        command = ["kdialog","--getopenfilename",str(Path.home()),"*.urdf *.usd *.usda *.usdc *.usdz",title]
    else:
        raise ValueError("未找到文件选择器，可安装 zenity 或用 --robot 指定可信模型")
    try:
        result = subprocess.run(command,capture_output=True,text=True,timeout=150)
    except subprocess.TimeoutExpired as exc:
        raise ValueError("选择模型超时") from exc
    course.require(result.returncode==0 and result.stdout.strip(),"未选择模型")
    return Path(result.stdout.rstrip("\n"))


class Request(BaseModel):
    model_config = ConfigDict(extra="forbid",allow_inf_nan=False)
    draft: Draft
    key: str
    mode: Literal["settle","drive"]
    duration: float = Field(ge=1,le=30)
    rotation: Literal[0,90,180,270] = 0
    rates: dict[str,float] = Field(default_factory=dict,max_length=32)


def mount(app, store, robots):
    approved = store.robots
    lock = asyncio.Lock()

    def approve(file):
        path = Path(file).expanduser().resolve(strict=True)
        course.require(path.is_file() and path.suffix.lower() in FORMATS,"请选择 URDF 或 USD 系列车辆文件")
        key = store.approve_robot(path)
        return dict(key=key,name=path.name,folder=path.parent.name)

    for file in robots:
        approve(file)

    @app.get("/api/robots")
    def catalog():
        return [dict(key=k,name=p.name,folder=p.parent.name) for k,p in list(approved.items()) if p.is_file() and not p.is_symlink()]

    @app.post("/api/robots/pick")
    async def pick():
        if lock.locked():
            raise HTTPException(409,"正在选择模型")
        async with lock:
            return approve(await asyncio.to_thread(choose))

    @app.post("/api/robots/prepare")
    def prepare(req: Request):
        plan = req.draft.robot_plan
        course.require(req.draft.vehicle_source=="supplier" and plan and plan.key==req.key
                       and plan.rotation==req.rotation,"车辆来源或朝向已变更，请返回车辆设计核对")
        model = approved.get(req.key)
        course.require(model and model.is_file() and not model.is_symlink() and model.name==plan.name,"请重新选择车辆文件")
        root = launcher.destination(store.runs)
        d = req.draft
        path, raw = store.scene(d.source,d.layout,store.runs/".studio-scenes"/root.name)
        if d.anchors is not None:
            course.require(store.sources[d.source][0]!=FAB, "合成布局使用自动配准")
            scenes.apply_registration(raw,d.anchors)
        grid,_ = store.raster(path,raw)
        course.require(grid.at(*grid.coordinates(*d.start[:2]))==0,"起点不在地图空闲区，请修改起点")
        usd = course.asset(path.parent,raw["usd"],(".usd",".usda",".usdc"))
        course.require(model!=usd,"请选择独立的车辆文件，不能使用厂房自身")
        pose = Pose(*raw["map_from_world"]).inverse().compose(Pose(*d.start))
        data = dict(usd=str(usd),scene_sha256=course.digest(usd),robot=str(model),
                    robot_sha256=course.digest(model),start_map=d.start,
                    start_world=[pose.x,pose.y,pose.yaw],floor=raw["floor_z_m"],
                    anchors=raw["registration_anchors"],map_from_world=raw["map_from_world"],
                    physics_scene=raw["physics_scene_prim"],
                    **req.model_dump(exclude={"draft","key"}))
        validate(data)
        root.mkdir(mode=0o700)
        course.write_json(root/"dynamics.json",dict(usd=str(usd),supplier=data))
        return dict(id=root.name)
