"""Local USD approval and bounded conversion. No client-provided filesystem paths."""

import asyncio
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from fastapi import HTTPException, Request
from fastapi.responses import FileResponse
from starlette.background import BackgroundTask

from vehicle_core.course import require

SUFFIXES = {".usd", ".usda", ".usdc", ".usdz"}


async def communicate_usd(proc, payload, request, cancelled=None):
    """The preview and slicer share one slot. Release it promptly on disconnect."""
    try:
        async with asyncio.timeout(300):
            async with asyncio.TaskGroup() as tasks:
                job = tasks.create_task(proc.communicate(payload))
                while not job.done():
                    await asyncio.wait([job], timeout=0.1 if cancelled else 0.5)
                    if not job.done() and ((cancelled and cancelled.is_set()) or await request.is_disconnected()):
                        job.cancel()
                        break
            if job.cancelled():
                raise HTTPException(499, "已取消 USD 处理")
    finally:
        if proc.returncode is None:
            try:
                proc.kill()
            except ProcessLookupError:
                pass
            await proc.wait()


def pick_file():
    if sys.platform == "darwin":
        command = [
            "/usr/bin/osascript",
            "-e",
            'POSIX path of (choose file with prompt "选择可信 USD 根场景（只读，保留引用目录）")',
        ]
    elif shutil.which("zenity"):
        command = [
            "zenity",
            "--file-selection",
            "--title=选择可信 USD 根场景",
            "--file-filter=USD | *.usd *.usda *.usdc *.usdz",
        ]
    elif shutil.which("kdialog"):
        command = ["kdialog", "--getopenfilename", str(Path.home()), "*.usd *.usda *.usdc *.usdz"]
    else:
        raise ValueError("当前主机没有原生文件选择器，请用 --usd 指定可信根文件后启动。")
    try:
        result = subprocess.run(command, timeout=120, capture_output=True, text=True, check=False)
    except subprocess.TimeoutExpired as exc:
        raise ValueError("等待文件选择超时") from exc
    if result.returncode:
        raise ValueError("已取消选择或无法打开文件选择器。请重新选择场景文件。")
    return Path(result.stdout.rstrip("\n"))


def mount(app, store, files):
    approved = {}
    picker = asyncio.Lock()
    worker = asyncio.Lock()
    from . import usd_slice
    usd_slice.mount(app, store, approved, worker)

    def approve(path):
        path = path.expanduser().resolve(strict=True)
        require(
            path.is_file() and path.suffix.lower() in SUFFIXES, "请选择 USD、USDA、USDC 或 USDZ 根文件"
        )
        key = "file-" + hashlib.sha256(str(path).encode()).hexdigest()[:24]
        approved[key] = path
        return {"key": key, "name": path.name, "folder": path.parent.name}

    for file in files:
        approve(file)

    @app.get("/api/usd")
    def library():
        return [{"key": k, "name": p.name, "folder": p.parent.name} for k, p in list(approved.items())]

    @app.post("/api/usd/pick")
    async def choose():
        if picker.locked():
            raise HTTPException(409, "请先完成上一次文件选择")
        async with picker:
            return approve(await asyncio.to_thread(pick_file))

    @app.get("/api/usd/{key}")
    async def read(key: str, request: Request, detail: str = "full",
                   x: float | None = None, y: float | None = None, width: int | None = None):
        region = None
        if detail in ("standard", "local"):
            require(x is not None and y is not None and abs(x) <= 1e9 and abs(y) <= 1e9
                    and width in (5, 10, 20, 40, 80), "无效的分区参数")
            region = [x, y, width]
        else:
            require(detail in ("auto", "overview", "full") and x is y is width is None, "无效的预览方式")
        anchors = []
        machines = []
        if key.startswith("generated-"):
            import re
            from vehicle_core.course import digest
            name = key.removeprefix("generated-")
            require(re.fullmatch(r"r-[a-f0-9]{10}",name), "无效的试验标识")
            path = store.runs / ".studio-scenes" / name / "FAB.usda"
            require(path.resolve() == path and path.is_file(), "找不到生成的 FAB 场景")
            require(request.query_params.get("sha") == digest(path), "生成场景与试验记录不符")
        elif key in approved:
            path = approved[key]
            require(path.resolve(strict=True) == path and path.is_file(), "根文件路径已更改，请重新选择")
        else:
            course, raw = store.source(key)
            path = (course.parent / raw["usd"]).resolve(strict=True)
            require(path.suffix.lower() in SUFFIXES and path.is_file(), "场景不是可读的 USD 根文件")
            machines = raw.get("coverage", {}).get("machine_roots", [])
            anchors = [p["prim"] for p in raw.get("registration_anchors", [])]
        async with worker:
            tmp = tempfile.TemporaryDirectory(prefix="studio-usd-")
            out = Path(tmp.name) / "scene.bin"
            try:
                with (out.parent / "diagnostics").open("w+b") as log:
                    proc = await asyncio.create_subprocess_exec(
                        sys.executable,
                        "-I",
                        "-B",
                        str(Path(__file__).with_name("usd_stage.py")),
                        str(path),
                        str(out),
                        detail,
                        stdin=asyncio.subprocess.PIPE,
                        stdout=asyncio.subprocess.DEVNULL,
                        stderr=log,
                    )
                    try:
                        payload = json.dumps(dict(anchors=anchors, machines=machines, region=region)).encode()
                        await communicate_usd(proc, payload, request)
                    except TimeoutError as exc:
                        raise ValueError("场景组合超过 5 分钟，请分区加载") from exc
                    if proc.returncode:
                        log.seek(max(0, log.tell() - 1200))
                        detail = log.read().decode(errors="replace").strip()
                        if "ModuleNotFoundError" in detail:
                            raise ValueError(
                                "当前 Python 环境缺少 OpenUSD 依赖，请安装新版 studio/requirements.txt"
                            )
                        raise ValueError("USD 读取失败，请核对根文件与引用。" + detail)
                return FileResponse(
                    out, media_type="application/octet-stream", background=BackgroundTask(tmp.cleanup)
                )
            except BaseException:
                tmp.cleanup()
                raise
