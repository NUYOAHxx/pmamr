#!/usr/bin/env bash
# 启动 Full Kit 面板（宿主机）。字体旗标必须存在：Kit 字形图集在 glyph manager
# 启动时一次性烘焙，运行期设置无效；customRegionFiles 把面板中文补进 Noto 图集。
# 用法: ./start_kit.sh   （需 ISAAC_ROOT；MRP_USD/MRP_RUNS/MRP_FONT 可覆盖）
# 前置: 与 start_studio.sh/start_station.sh 同一套域 98 + runs 目录口径。
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT/.."

load_config() {
    : "${ISAAC_ROOT:?请设置仿真器安装目录 ISAAC_ROOT}"
    : "${ROS_DOMAIN_ID:=98}"
    # 场景 USD：仅当用户未显式设置时才选默认——本库副本优先（2026-12-25 与旧栈
    # assets 解耦，两份各自独立、不同步），本库缺失时兜底仓库根 assets（旧栈副本，
    # cd 后 $PWD=仓库根）。用户显式给的路径即使暂缺也保留，由 preflight 报真路径
    if [[ -z "${MRP_USD:-}" ]]; then
        if [[ -f "$ROOT/assets/pm_demo_ze_v6_mrp.usd" ]]; then
            MRP_USD="$ROOT/assets/pm_demo_ze_v6_mrp.usd"
        else
            MRP_USD="$PWD/assets/pm_demo_ze_v6_mrp.usd"
        fi
    fi
    : "${MRP_RUNS:=$ROOT/runs}"
    : "${MRP_FONT:=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc}"
    readonly REGION="$ROOT/exts/mrp.fullkit/fonts/cjk_region.txt"
    export ROS_DOMAIN_ID MRP_USD MRP_RUNS MRP_FONT
}

require_file() {  # require_file <路径> <提示>
    [[ -f "$1" ]] || { echo "找不到 $2: $1" >&2; exit 1; }
}

preflight() {
    require_file "$MRP_USD"  "场景 USD"
    require_file "$MRP_FONT" "字体文件"
    require_file "$REGION"   "字形区域文件"
    mkdir -p "$MRP_RUNS"
}

load_config
preflight

exec "$ISAAC_ROOT/isaac-sim.sh" \
    --ext-folder "$ROOT/exts" --enable mrp.fullkit \
    --/app/font/file="$MRP_FONT" \
    --/app/font/customFontPath="$MRP_FONT" \
    --/app/font/customRegionFiles/0="$REGION"
