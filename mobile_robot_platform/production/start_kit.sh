#!/usr/bin/env bash
# 启动 Full Kit 面板（宿主机）。字体旗标必须存在：Kit 字形图集在 glyph manager
# 启动时一次性烘焙，运行期设置无效；customRegionFiles 把面板中文补进 Noto 图集。
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT/.."

: "${ISAAC_ROOT:?请设置仿真器安装目录 ISAAC_ROOT}"
: "${ROS_DOMAIN_ID:=98}"
if [[ -f "$ROOT/assets/pm_demo_ze_v6_mrp.usd" ]]; then
    : "${MRP_USD:=$ROOT/assets/pm_demo_ze_v6_mrp.usd}"
fi
: "${MRP_USD:=$PWD/assets/pm_demo_ze_v6_mrp.usd}"
: "${MRP_RUNS:=$ROOT/runs}"
export ROS_DOMAIN_ID MRP_USD MRP_RUNS

FONT_TTC=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
REGION="$ROOT/exts/mrp.fullkit/fonts/cjk_region.txt"
export MRP_FONT="${MRP_FONT:-$FONT_TTC}"

exec "$ISAAC_ROOT/isaac-sim.sh" \
    --ext-folder "$ROOT/exts" --enable mrp.fullkit \
    --/app/font/file="$MRP_FONT" \
    --/app/font/customFontPath="$MRP_FONT" \
    --/app/font/customRegionFiles/0="$REGION"
