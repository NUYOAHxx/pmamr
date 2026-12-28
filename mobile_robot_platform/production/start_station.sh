#!/usr/bin/env bash
# mobile-next 容器 station 启动（口径固化）：容器 UID + 域 98 + 会话 X11。
# 消除手敲漂移：容器默认域是 28（fab 遗留）/DISPLAY :1 不存在，必须显式覆盖。
# 用法: ./start_station.sh [--rviz true|false]  （默认 false；true 时 station 自带
# observer RViz + 地图中继，随趟自动切换）
# 前置: 桌面会话终端运行（DISPLAY 需指向当前会话，xrdp 多会话下每次登录号会变）。
set -euo pipefail
cd "$(dirname "$0")"
# 库根：ros2_ws/PYTHONPATH 从这里定位，不从 RUNS 父目录反推——现场把 runs 放库外时后者会静默失效
ROOT="$(pwd -P)"
: "${NAME:?请设置站点容器名 NAME}"
: "${RUNS:=${MRP_RUNS:-$PWD/runs}}"
: "${ROS_DOMAIN_ID:=98}"
STATION_UID="${STATION_UID:-$(id -u)}"
RUNS="$(CDPATH= cd -- "$RUNS" && pwd -P)" || { echo "runs 目录不可用: $RUNS" >&2; exit 1; }

: "${DISPLAY:?请在桌面会话的终端里运行（DISPLAY 未设置）}"
XAUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"
[ -f "$XAUTH_FILE" ] || { echo "找不到 $XAUTH_FILE" >&2; exit 1; }

# 参数校验：未知参数直接拒绝，不静默降级到默认值
(( $# <= 2 )) || { echo "参数过多" >&2; exit 2; }
RVIZ=false
case "${1:-}" in
    "") (( $# == 0 )) || exit 2 ;;
    --rviz) RVIZ="${2-true}" ;;
    *) echo "未知参数: $1（用法: $0 [--rviz true|false]）" >&2; exit 2 ;;
esac
case "$RVIZ" in
    true|false) ;;
    *) echo "--rviz 只接受 true|false，收到: $RVIZ" >&2; exit 2 ;;
esac

# 只杀 mobile-next 的旧 station；fab 栈 station（--runs .../next_fab）不动
docker exec -u "$STATION_UID" "$NAME" python3 -c '
import os, select, signal, sys
from pathlib import Path

def matches(argv, runs):
    if not argv or Path(argv[0]).name not in ("python3", "python"):
        return False
    args = argv[2:] if argv[1:2] == ["-B"] else argv[1:]
    return (args[:4] == ["-m", "vehicle_core.station", "--runs", runs]
            and args[4:] in ([], ["--rviz", "true"], ["--rviz", "false"]))

# 先固定进程身份，再核对同 UID 的 NUL 分隔参数，避免 PID 复用和路径前缀误杀。
for proc in Path("/proc").glob("[0-9]*"):
    try:
        if proc.stat().st_uid != os.getuid():
            continue
        fd = os.pidfd_open(int(proc.name))
        try:
            argv = os.fsdecode((proc / "cmdline").read_bytes()).rstrip("\0").split("\0")
            if matches(argv, sys.argv[1]):
                signal.pidfd_send_signal(fd, signal.SIGTERM)
                poll = select.poll()
                poll.register(fd, select.POLLIN)
                if not poll.poll(5000):
                    sys.exit("旧 station 未退出，取消启动")
        finally:
            os.close(fd)
    except (FileNotFoundError, ProcessLookupError):
        continue' "$RUNS"

# Create the cookie as the station user, never world-readable even during copy.
AUTH=$(docker exec -i -u "$STATION_UID" "$NAME" python3 -c '
import shutil, sys, tempfile
with tempfile.NamedTemporaryFile(prefix="xauth_", delete=False) as out:
    shutil.copyfileobj(sys.stdin.buffer, out)
    print(out.name)' < "$XAUTH_FILE")

docker exec -d -u "$STATION_UID" -w "$ROOT" -e "DISPLAY=$DISPLAY" -e "XAUTHORITY=$AUTH" \
  -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" -e "MRP_STATION_SESSION=${AUTH##*/}" "$NAME" bash -ec '
  RUNS_DIR="$1"; REPO_ROOT="$2"; RVIZ="$3"
  TEMP_HOME="$(mktemp -d)"
  readonly TEMP_HOME
  export HOME="$TEMP_HOME"
  # 临时 HOME 会被 RViz 写入 .cache/.config，退出时整棵清掉，不用 rmdir 哨兵
  trap '\''rm -f -- "$XAUTHORITY"; rm -rf -- "$TEMP_HOME"'\'' EXIT
  source /opt/ros/jazzy/setup.bash
  source "$REPO_ROOT/ros2_ws/install/setup.bash"
  export PYTHONPATH="$REPO_ROOT:$PYTHONPATH"
  python3 -B -m vehicle_core.station --runs "$RUNS_DIR" --rviz "$RVIZ" > /tmp/station_mobile.log 2>&1' station "$RUNS" "$ROOT" "$RVIZ"

python3 - "$RUNS" "${AUTH##*/}" <<'PY'
import json, sys, time
from pathlib import Path

TIMEOUT_S = 10    # 等待心跳出现的总预算
FRESHNESS_S = 10  # 心跳时间戳允许的最大陈旧度

parent = Path(sys.argv[1]).resolve()
deadline = time.monotonic() + TIMEOUT_S
while time.monotonic() < deadline:
    try:
        d = json.loads((parent / '.mrp-station.json').read_text())
        if (isinstance(d, dict) and d.get('display') is True
                and isinstance(d.get('rviz'), bool) and isinstance(d.get('packages'), list)
                and all(isinstance(pkg, str) for pkg in d['packages'])
                and 'mrp_bringup' in d['packages']
                and d.get('session') == sys.argv[2] and d.get('parent') == str(parent)
                and 0 <= time.time() - d['time'] < FRESHNESS_S):
            print(f'station 心跳正常 rviz={d["rviz"]} display={d["display"]} packages={len(d["packages"])}')
            print('OK')
            break
    except (FileNotFoundError, ValueError, KeyError, TypeError, OverflowError):
        pass  # 文件未出现/写一半/字段缺失：都视为还没就绪，继续等
    time.sleep(.25)
else:
    sys.exit('station 心跳未更新')
PY
