#!/usr/bin/env bash
# Linux 用户服务。最后一次注销后能否常驻由本机 systemd 用户会话策略决定。
# 可选：MRP_STUDIO_PYTHON、MRP_STUDIO_PORT、ISAAC_SIM、MRP_PLANAR_CONTAINER 等。
set -euo pipefail
cd -- "$(dirname -- "$0")"
unit=mrp-studio.service
port=${MRP_STUDIO_PORT:-8765}
[[ $port =~ ^[1-9][0-9]{0,4}$ ]] && ((port <= 65535)) || { printf 'Studio 端口无效\n' >&2; exit 2; }
python=${MRP_STUDIO_PYTHON:-${VIRTUAL_ENV:-$HOME/.mrp/studio-venv}/bin/python}
if [[ ! -x $python && -z ${MRP_STUDIO_PYTHON:-} ]]; then python=$(command -v python3); fi
[[ $python == /* && -x $python ]] || { printf '请设置 MRP_STUDIO_PYTHON 为解释器绝对路径\n' >&2; exit 2; }
if systemctl --user is-active --quiet "$unit"; then
    printf '已有 Studio 服务，请先检查 systemctl --user status %s\n' "$unit" >&2
    exit 1
fi
# Do not mistake a different instance's response for this launch.
"$python" -c 'import socket,sys; s=socket.socket(); s.bind(("127.0.0.1",int(sys.argv[1])))' "$port"
args=(--port "$port")
if [[ -n ${ISAAC_SIM:-} ]]; then args+=(--isaac-sim "$ISAAC_SIM"); fi
env_args=()
if [[ -n ${MRP_PLANAR_CONTAINER:-} ]]; then : "${MRP_PLANAR_ROOT:=$PWD}"; fi
for key in DISPLAY WAYLAND_DISPLAY XAUTHORITY ROS_DOMAIN_ID MRP_FONT MRP_PLANAR_CONTAINER MRP_PLANAR_ROOT MRP_PLANAR_PYTHON MRP_RUNS; do
    if [[ -n ${!key:-} ]]; then env_args+=("--setenv=$key=${!key}"); fi
done
systemd-run --user --unit="$unit" --collect --service-type=exec --working-directory="$PWD" \
    "${env_args[@]}" "$python" -m studio "${args[@]}"
url="http://127.0.0.1:$port"
for ((n=0; n<30; n++)); do
    systemctl --user is-active --quiet "$unit" || break
    if "$python" -c 'import json,sys,urllib.request as u
with u.build_opener(u.ProxyHandler({})).open(sys.argv[1],timeout=2) as r:
    sys.exit("templates" not in json.load(r))' "$url/api/start" 2>/dev/null; then
        printf 'Studio API 就绪：%s\n' "$url"
        exit 0
    fi
    sleep 1
done
printf '未确认 Studio 就绪，请检查 journalctl --user -u %s\n' "$unit" >&2
exit 1
