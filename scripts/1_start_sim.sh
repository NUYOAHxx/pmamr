#!/usr/bin/env bash
# ============================================================================
# 1 号：宿主机启动 Isaac Sim（kit 直启）+ 场景装配扩展
#
# 用法:
#   scripts/1_start_sim.sh              # 带窗口（人工观察）
#   scripts/1_start_sim.sh headless     # 无窗口，GPU 专注渲染（压测）
#   scripts/1_start_sim.sh keyboard     # WASD 直控（与 headless 互斥）
#
# 为什么 kit 直启而非 SimulationApp:
#   SimulationApp 的 Python 主线程 update 循环与 ROS2 桥存在 OmniGraph 调度器
#   竞态（垃圾函数指针 segfault，~75% 复现）。kit C++ 主循环无此问题
#   （2026-11-26：SimApp 崩 14+ 次 vs kit 11/11 稳定）。
#
# DDS 链路（与 0 号容器配对）:
#   ROS_DOMAIN_ID=28 · 容器侧 UDP-only · 宿主侧 SHM+UDP 默认
#   域选型史: 28→88→28（88 被 root fake_clock_pub 污染，2026-12-07 回迁）
# ============================================================================
set -euo pipefail

# ── 常量 ────────────────────────────────────────────────────────────────────
readonly KIT="/nfs/temp/robotshare/isaac-sim/kit/kit"
readonly APP="/nfs/temp/robotshare/isaac-sim/apps/isaacsim.exp.full.kit"
readonly EXT_SCENE="pm_scene_amr.fab.scene"
readonly EXT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/isaac_kit_ext"

# ── 输出工具（放在最前：后面所有函数都会调用） ─────────────────────────────
info() { printf '[sim] %s\n' "$1"; }
die()  { printf '[sim] ❌ %s\n' "$1" >&2; exit 1; }

# ── 环境 ────────────────────────────────────────────────────────────────────
export ROS_DOMAIN_ID=28
export PYTHONUNBUFFERED=1

# setup_ros_env.sh 引用 $ROS_DISTRO 等未设变量 → set -u 下会崩，临时放行
set +u; source /nfs/temp/robotshare/isaac-sim/setup_ros_env.sh; set -u

# ── 守卫 ────────────────────────────────────────────────────────────────────
# 只拦本项目的 kit（共享机有他人常年挂着的 kit）
# ⚠️ 必须用 if 而非 `grep -q && die`：set -e 下函数末尾的失败短路列表会让
# 整个函数返回非零、脚本当场退出（遍历最后一个 pid 非本项目时的常态）
guard_no_duplicate() {
    local pid
    for pid in $(pgrep -f 'isaacsim.exp.full.kit' 2>/dev/null || true); do
        [[ "$pid" == "$$" ]] && continue
        if tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null \
            | grep -q "$EXT_SCENE"; then
            die "本项目 kit 已在运行 (pid ${pid})，先停掉旧实例"
        fi
    done
}

# 反复 kill 残留 /dev/shm/fastrtps_* 段 → SHM 端口锁冲突
# （2026-12-07 实测：本用户残留还有 sem.fastrtps_portXXXX_mutex，一并清）
cleanup_stale_shm() {
    find /dev/shm -maxdepth 1 -user "$(id -un)" \
        \( -name 'fastrtps*' -o -name 'sem.fastrtps*' \) -delete 2>/dev/null || true
}

# ── 参数 ────────────────────────────────────────────────────────────────────
HEADLESS=0
KEYBOARD=0
EXTRA_ARGS=()
PASSTHROUGH=()

parse_args() {
    while (( $# )); do
        case "$1" in
            headless)
                if (( ! HEADLESS )); then
                    HEADLESS=1
                    EXTRA_ARGS+=( "--/app/window/enabled=false" )
                    info "无窗口模式"
                fi
                shift
                ;;
            keyboard)
                if (( ! KEYBOARD )); then
                    KEYBOARD=1
                    export PM_AMR_KEYBOARD=1
                    info "键盘直控（点击窗口后 WASD）"
                fi
                shift
                ;;
            --)
                # 之后所有参数原样透传给 kit（官方命令行设置，
                # 如 --/app/asyncRendering=true），脚本不解析不校验
                shift
                PASSTHROUGH=("$@")
                break
                ;;
            *)
                die "未知参数: $1（支持: headless | keyboard | -- <kit 原生参数透传>）"
                ;;
        esac
    done

    # 同上：(( 0 )) 返回 1，若用 `(( )) && die` 会令函数末态非零、set -e 退出
    if (( KEYBOARD && HEADLESS )); then
        die "headless 与 keyboard 互斥：无窗口时 WASD 无处注入"
    fi
}

# ── main ────────────────────────────────────────────────────────────────────
# 前置：二进制 & 扩展目录必须存在，否则 exec 报原始 "No such file"
[[ -x "$KIT" ]]     || die "kit 二进制不存在: $KIT"
[[ -f "$APP" ]]     || die "kit 应用不存在: $APP"
[[ -d "$EXT_DIR" ]] || die "扩展目录不存在: $EXT_DIR"

guard_no_duplicate
cleanup_stale_shm
parse_args "$@"

exec "$KIT" "$APP" \
    --enable isaacsim.ros2.bridge \
    --ext-folder "$EXT_DIR" \
    ${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"} \
    ${PASSTHROUGH[@]+"${PASSTHROUGH[@]}"} \
    --enable "$EXT_SCENE"
