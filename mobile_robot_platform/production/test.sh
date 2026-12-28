#!/usr/bin/env bash
# 全量测试一键脚本（权威口径）：容器内 tests/ + studio/tests/。
# 用法: ./test.sh [pytest 附加参数透传]
#   ./test.sh                          # 全量
#   ./test.sh tests/test_motion_core.py  # 指定文件
#   ./test.sh -k nmpc                  # 按关键字
set -euo pipefail
cd "$(dirname "$0")"
: "${MRP_CONTAINER:=hpxia-scene-amr-nav2}"
exec docker exec -u "${STATION_UID:-$(id -u)}" -w "$(pwd -P)" "$MRP_CONTAINER" \
    python3 -m pytest --rootdir=. -o 'testpaths=tests studio/tests' -q --ignore-glob='*/t-*' "$@"
