import argparse
import os
import signal
import subprocess
import threading
import webbrowser
from pathlib import Path

import uvicorn

from .server import WEB, create_app

ROOT = Path(__file__).resolve().parents[1]


def default_usd():
    # 本库 assets 优先（2026-12-25 起与旧栈 assets 解耦，各自持副本）；旧位置保留兜底
    for p in (ROOT / "assets/pm_demo_ze_v6_mrp.usd", ROOT.parent / "assets/pm_demo_ze_v6_mrp.usd"):
        if p.is_file():
            return p
    return ROOT / "assets/pm_demo_ze_v6_mrp.usd"


DEFAULT_USD = default_usd()
DEFAULT_COURSE = Path(__file__).resolve().parents[1] / "configs/fab-site.course.json"


def scene_paths(values, default):
    paths = values or ([default] if default.is_file() else [])
    return list(dict.fromkeys(p.expanduser().resolve() for p in paths))


def main():
    cli = argparse.ArgumentParser(description="MRP Studio · 移动机器人设计、仿真与选型平台")
    cli.add_argument("--home", type=Path, default=Path.home() / ".mrp/studio")
    cli.add_argument("--runs", type=Path, help="试验目录，依次使用 --runs、MRP_RUNS、项目 runs（源码部署）或 home/runs")
    cli.add_argument(
        "--course", type=Path, action="append", default=[], help="额外的受信单车配置，可重复"
    )
    cli.add_argument(
        "--history", type=Path, action="append", default=[], help="额外只读历史父目录，可重复"
    )
    cli.add_argument(
        "--usd", type=Path, action="append", default=[], help="只读加载可信 USD 根文件，可重复，无需地图"
    )
    cli.add_argument("--robot",type=Path,action="append",default=[],help="可选的可信原车模型，可重复")
    cli.add_argument("--isaac-sim", type=Path, help="可选的本机 isaac-sim.sh 可执行文件，供手动启动")
    cli.add_argument("--port", type=int, default=8765)
    cli.add_argument("--frontend-port", type=int, default=5173, help="开发模式的页面端口，默认 5173")
    cli.add_argument("--open", action="store_true", help="同时打开浏览器")
    cli.add_argument("--dev", action="store_true", help="使用前端源码，热更新，不生成部署文件")
    args = cli.parse_args()
    args.usd = scene_paths(args.usd, DEFAULT_USD)
    args.course = scene_paths(args.course, DEFAULT_COURSE)
    if not args.dev and not (WEB / "index.html").is_file():
        cli.error("请先在 studio/frontend 执行 npm ci 和 npm run build，或安装已构建的离线前端。")
    home = args.home.expanduser().resolve()
    if not args.runs and os.environ.get('MRP_RUNS'):
        args.runs = Path(os.environ['MRP_RUNS'])
    if not args.runs and ((ROOT / 'ros2_ws').is_dir() or (ROOT / 'runs').is_dir()):
        args.runs = ROOT / 'runs'
    runs = (args.runs or home / 'runs').expanduser().resolve()
    print(f'Studio runs: {runs} · ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID") or "98"}', flush=True)
    app = create_app(
        home, runs, args.course, args.history, args.usd, args.robot,
        launcher=args.isaac_sim,
    )
    if args.dev:
        vite = WEB.parent / "node_modules/.bin/vite"
        if not vite.is_file():
            cli.error("请先在 studio/frontend 执行 npm ci")
        config = uvicorn.Config(app, host="127.0.0.1", port=args.port, proxy_headers=False)
        with config.bind_socket() as sock:
            env = dict(os.environ, MRP_STUDIO_API_PORT=str(sock.getsockname()[1]))
            command = [str(vite), "--port", str(args.frontend_port), "--strictPort"]
            if args.open:
                command.append("--open")
            server = uvicorn.Server(config)
            with subprocess.Popen(command, cwd=WEB.parent, env=env) as frontend:
                # Stop the paired API if Vite fails to bind or exits independently.
                def watch_frontend():
                    frontend.wait()
                    server.should_exit = True

                threading.Thread(target=watch_frontend, daemon=True).start()

                # Uvicorn replays SIGTERM after shutdown. Unwind through finally
                # instead of leaving the Vite proxy bound to a dead API.
                def stop(signum, frame):
                    raise SystemExit(128 + signum)

                previous = signal.signal(signal.SIGTERM, stop)
                try:
                    server.run(sockets=[sock])
                    if frontend.poll() not in (None, 0, -2, -15):
                        cli.error(
                            "前端启动或运行失败。若端口已占用，请用 --frontend-port 指定其他端口。"
                        )
                finally:
                    frontend.terminate()
                    signal.signal(signal.SIGTERM, previous)
    else:
        if args.open:
            threading.Timer(1, webbrowser.open, (f"http://127.0.0.1:{args.port}/",)).start()
        uvicorn.run(app, host="127.0.0.1", port=args.port, proxy_headers=False)


if __name__ == "__main__":
    main()
