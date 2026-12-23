#!/usr/bin/env bash
# mobile-next 容器 station 启动（口径固化）：容器 UID + 域 98 + 会话 X11。
# 消除手敲漂移：容器默认域是 28（fab 遗留）/DISPLAY :1 不存在，必须显式覆盖。
# 用法: ./start_station.sh [--rviz true|false]  （默认 false；true 时 station 自带
# observer RViz + 地图中继，随趟自动切换）
# 前置: 桌面会话终端运行（DISPLAY 需指向当前会话，xrdp 多会话下每次登录号会变）。
set -euo pipefail
cd "$(dirname "$0")"
: "${NAME:?请设置站点容器名 NAME}"
: "${RUNS:=${MRP_RUNS:-$PWD/runs}}"
: "${ROS_DOMAIN_ID:=98}"
STATION_UID="${STATION_UID:-$(id -u)}"
RUNS="$(cd "$RUNS" && pwd -P)" || exit 1

: "${DISPLAY:?请在桌面会话的终端里运行（DISPLAY 未设置）}"
XAUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"
[ -f "$XAUTH_FILE" ] || { echo "找不到 $XAUTH_FILE"; exit 1; }
RVIZ=false
[ "${1:-}" = "--rviz" ] && RVIZ="${2:-true}"

# 只杀 mobile-next 的旧 station；fab 栈 station（--runs .../next_fab）不动
docker exec -u "$STATION_UID" "$NAME" python3 -c '
import re, subprocess, sys
pattern = r"vehicle_core[.]station --runs " + re.escape(sys.argv[1]) + r"( |$)"
result = subprocess.run(["pkill", "-f", pattern])
if result.returncode not in (0, 1):
    sys.exit(result.returncode)' "$RUNS"
# Create the cookie as the station user, never world-readable even during copy.
AUTH=$(docker exec -i -u "$STATION_UID" "$NAME" python3 -c '
import shutil, sys, tempfile
with tempfile.NamedTemporaryFile(prefix="xauth_", delete=False) as out:
    shutil.copyfileobj(sys.stdin.buffer, out)
    print(out.name)' < "$XAUTH_FILE")

docker exec -d -u "$STATION_UID" -w "$RUNS/.." -e "DISPLAY=$DISPLAY" -e "XAUTHORITY=$AUTH" \
  -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" -e "MRP_STATION_SESSION=${AUTH##*/}" "$NAME" bash -ec '
  export HOME="$(mktemp -d)"
  trap '\''rm -f -- "$XAUTHORITY"; rmdir -- "$HOME" 2>/dev/null || true'\'' EXIT
  source /opt/ros/jazzy/setup.bash
  source "$1/../ros2_ws/install/setup.bash"
  export PYTHONPATH="$1/..:$PYTHONPATH"
  python3 -B -m vehicle_core.station --runs "$1" --rviz "$2" > /tmp/station_mobile.log 2>&1' station "$RUNS" "$RVIZ"
python3 - "$RUNS" "${AUTH##*/}" <<'PY'
import json, sys, time
from pathlib import Path
parent = Path(sys.argv[1]).resolve()
deadline = time.monotonic() + 10
while time.monotonic() < deadline:
    try:
        d = json.loads((parent / '.mrp-station.json').read_text())
        if (d.get('session') == sys.argv[2] and d.get('parent') == str(parent)
                and 0 <= time.time() - d['time'] < 10):
            print(f'station 心跳正常 rviz={d["rviz"]} display={d["display"]} packages={len(d["packages"])}')
            print('OK')
            break
    except (FileNotFoundError, json.JSONDecodeError):
        pass
    time.sleep(.25)
else:
    sys.exit('station 心跳未更新')
PY
