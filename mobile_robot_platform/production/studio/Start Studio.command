#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
python=${MRP_STUDIO_PYTHON:-"$HOME/.mrp/studio-venv/bin/python"}
if [ -x "$python" ] && [ -x studio/frontend/node_modules/.bin/vite ] && [ -f studio/frontend/vite.config.mjs ]; then
  exec "$python" -B -m studio --dev --open "$@"
fi
if [ ! -x "$python" ] || [ ! -f studio/frontend/dist/index.html ]; then
  printf '%s\n' '尚未完成安装，请按照 studio/README.md 准备 Python 环境与前端。'
  exit 1
fi
exec "$python" -B -m studio --open "$@"
