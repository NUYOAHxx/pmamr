#!/usr/bin/env bash
# MRP Studio 启动（口径固化，防手敲漂移）：
# - ROS 域 98（Kit↔容器 station 约定，engine.py 兜底同值）
# - MRP_FONT：Kit 中文字形旗标依赖它（start_kit.sh 同款 Noto CJK）
# - MRP_PLANAR_*：平面导航台在 station 容器内跑 nav2_planar（需 Jazzy rclpy）
# - DISPLAY 取自当前 gnome-shell 会话（xrdp 多会话下登录号会变）
# - systemd-run 独立 scope：进程不从属启动者的 cgroup——12-24 实锤，从
#   Orca/终端会话拉起的 Studio 会随该会话回收 ~4.5h 后连带全灭（无 OOM 无日志）
# 用法: ./start_studio.sh
set -euo pipefail
cd "$(dirname "$0")"

ME="$(id -un)"
PORT=8603
studio_ready() {
    local pid
    pid=$(systemctl --user show mrp-studio --property=MainPID --value) || return 1
    [[ "$pid" =~ ^[1-9][0-9]*$ ]] || return 1
    ss -ltnHp "sport = :$PORT" | grep -F "pid=$pid," >/dev/null || return 1
    python3 - "$PORT" <<'PY'
import http.client, json, sys
try:
    client = http.client.HTTPConnection("127.0.0.1", int(sys.argv[1]), timeout=2)
    client.request("GET", "/api/start", headers={"x-mrp-studio": "1"})
    response = client.getresponse()
    data = json.load(response) if response.status == 200 else None
    if not (isinstance(data, dict) and data.get("api_version") == 32
            and isinstance(data.get("templates"), list) and data["templates"]
            and isinstance(data["templates"][0], dict) and data["templates"][0].get("site") is True
            and isinstance(data.get("projects"), list)):
        sys.exit(1)
except (OSError, http.client.HTTPException, ValueError):
    sys.exit(1)
PY
}

if systemctl --user is-active --quiet mrp-studio; then
    studio_ready || { echo "已有 Studio 单元，请检查接口版本 32 和现场地图，更新后重启服务" >&2; exit 1; }
    echo "已有 Studio 在跑，接口正常"
    exit 0
fi
if ss -ltnH "sport = :$PORT" | grep . >/dev/null; then
    echo "端口 $PORT 已被其他进程占用" >&2
    exit 1
fi
: "${ROS_DOMAIN_ID:=98}"
: "${MRP_RUNS:=$PWD/runs}"
: "${MRP_FONT:=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc}"
: "${MRP_PLANAR_CONTAINER:=hpxia-scene-amr-nav2}"
: "${MRP_PLANAR_ROOT:=$PWD}"
# MRP_USD：面板默认场景，本库副本优先（解耦口径同 start_kit.sh），旧栈兜底；engine.py
# 拉 Kit 时经 env 透传，必须在下方 --setenv 行列出（unit 是干净环境）
if [[ -z "${MRP_USD:-}" ]]; then
    MRP_USD=$PWD/assets/pm_demo_ze_v6_mrp.usd
    [[ -f "$MRP_USD" ]] || MRP_USD=$PWD/../assets/pm_demo_ze_v6_mrp.usd
fi
: "${MRP_USD_CONTAINER:=$MRP_PLANAR_CONTAINER}"   # 默认随 PLANAR，单一真相来源；可单独覆盖
: "${ISAAC_SIM:=/nfs/temp/robotshare/isaac-sim/isaac-sim.sh}"
# DISPLAY 已有值（桌面终端）优先；否则从 gnome-shell 会话环境捞——多会话时是任选一个，best-effort
: "${DISPLAY:=$(tr '\0' '\n' </proc/"$(pgrep -u "$ME" -x gnome-shell | head -1)"/environ 2>/dev/null | grep ^DISPLAY= | cut -d= -f2)}"

[[ -n "$DISPLAY" ]] || { echo "无法确定 DISPLAY：请在桌面会话终端运行，或显式 export DISPLAY" >&2; exit 1; }
[[ -f "$MRP_FONT" ]] || { echo "找不到字体: $MRP_FONT（可设 MRP_FONT 覆盖）" >&2; exit 1; }
[[ -e "$ISAAC_SIM" ]] || { echo "找不到 Isaac Sim: $ISAAC_SIM（NFS 未挂载？可设 ISAAC_SIM 覆盖）" >&2; exit 1; }

# 注意：systemd-run 的 unit 是干净环境，只有下面 --setenv 列出的变量会传入。
# 新增变量必须加 --setenv 行，在 shell 里 export 无效。
systemctl --user reset-failed mrp-studio 2>/dev/null || true
systemd-run --user --unit=mrp-studio --collect \
    --working-directory="$PWD" \
    --setenv=DISPLAY="$DISPLAY" --setenv=ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
    --setenv=MRP_FONT="$MRP_FONT" --setenv=MRP_RUNS="$MRP_RUNS" \
    --setenv=MRP_PLANAR_CONTAINER="$MRP_PLANAR_CONTAINER" \
    --setenv=MRP_PLANAR_ROOT="$MRP_PLANAR_ROOT" \
    --setenv=MRP_USD_CONTAINER="$MRP_USD_CONTAINER" \
    --setenv=MRP_USD="$MRP_USD" \
    /usr/bin/python3 -m studio --port "$PORT" --isaac-sim "$ISAAC_SIM"
# 就绪探测：NFS 冷启动 import 可慢于 3s，循环探测而非固定 sleep；ss 过滤器精确匹配端口
for _ in {1..15}; do
    if studio_ready; then
        echo "OK: Studio :$PORT (systemd 独立单元 mrp-studio, DISPLAY=$DISPLAY)"
        exit 0
    fi
    sleep 1
done
echo "启动失败，看: journalctl --user -u mrp-studio" >&2
exit 1
