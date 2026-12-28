# 内网部署：Studio 与二维导航试验场

本包为程序源码、配置、预构建网页，不是系统镜像。提供 ZIP 和内容等价的自解包 TXT，二选一。不要覆盖旧工程或把旧 runs 目录混入新版本。离线主机需预置匹配的 Python 依赖、ROS 2 Jazzy / Nav2 插件；包内没有 wheels、容器镜像、字体、仿真器、外部 USD、现场地图或历史运行数据。

## 当前发布物

使用仓库 production/dist 根目录的 production-offline.zip 或 production-copy.txt，各自带 .sha256。子目录为旧版本。复制包使用 XZ 和 Base32768，须保存为未经编辑的 UTF-8 纯文本。可下载[离线复制页](tools/offline_copy.html)到发布机，在本地浏览器选择 TXT，核对摘要、复制全文并粘贴检查。若编辑器自动添加末尾换行，外部摘要会不匹配。请先核对来源和摘要，再执行解包。复制步骤及 ASCII 备选见 [GUIDE.md](GUIDE.md#4-内网迁移清单)。多车原始记录单独保存在 fleet-evidence-gt25.zip，运行无需它。

## 安装

在新目录中校验 `sha256sum -c production-copy.txt.sha256` 后执行 `python3 -I production-copy.txt ./production`，或校验 ZIP 后 `unzip production-offline.zip`。进入 `production` 执行：

```bash
sha256sum -c SHA256SUMS
python3 -m venv .venv
.venv/bin/python -m pip install --no-index --find-links="$WHEELHOUSE" -r studio/requirements.txt
mkdir -p runs
```

WHEELHOUSE 指向现场为目标 Linux、CPU 和 Python 版本准备的离线依赖目录；已有匹配环境可复用。不需要 npm。若使用源码仓库而非发布包，需先在 studio/frontend 执行 npm ci 和 npm run build。

## 启动

推荐在独立 Jazzy 容器中运行二维工作进程，容器内以只读方式挂载同一份 production，例如 `/check`；预先安装 `tools/NAV2_JAZZY_CHECK.md` 列出的软件包。使用正在运行的隔离容器，不与实车共享网络或 ROS 域。试验工作进程使用本地发现、域 87；不要将这个域用于生产。仅在可信本地账户运行 Studio，无需给网页提供 Docker 套接字。

```bash
export MRP_PLANAR_CONTAINER=nav-jazzy-check-01  # 替换为实际容器名
export MRP_PLANAR_ROOT=/check
.venv/bin/python -m studio --runs "$PWD/runs" --port 8765
```

也可取消设置 MRP_PLANAR_CONTAINER，先 source /opt/ros/jazzy/setup.bash，再运行 Studio；默认用 /usr/bin/python3 调用试验工作进程，必要时设置 MRP_PLANAR_PYTHON。打开 http://127.0.0.1:8765，车辆设计 → 场景与任务 → 导航预演。参数调整 → 到达与停车可选原生 RPP 实验；标准工况从预演工具打开。先试单次直线，再扩大到四工况。保留 Studio home/planar 下的日志和轨迹。中止后不要将未完成项计为通过。

在同一套 Jazzy 环境从 production 执行 `python3 -m tools.check_nav2_jazzy --all`，然后执行 `python3 -m tools.planar_matrix /tmp/new-test --model differential --precision`（使用新输出目录）。矩阵候选默认目标容差 50 mm，项目预演沿用草稿；矩阵候选和草稿是两个参数来源，不修改既有项目。开启追加精停时，导航交接达标且停稳后才开始修正。3 mm / 3° 仅用于关闭精停的单车普通单点。全队点到点最终按每车中心 0.01 mm / 0.01° 和停稳至少 0.5 秒验收。不同底盘使用标准轮组运动学，不能替代三维仿真或实车验收。

## 原生导航与多车回归

二维工作进程的 Python 还需 NumPy（Ubuntu 的 python3-numpy）。必须同步整个目录，包括 `tools/planar_fleet.py`、`tools/planar_routes.py`、`tools/planar_peer_guard.py`、`tools/planar_project.py` 和 `vehicle_core/reservations.py`，不要混用旧容器里的 `/check`。原生试验不依赖 mrp_terminal。100 Hz RPP 转弯参数为理想反馈实验，需核对控制周期与里程计，不要当作实车参数；首次部署请串行试跑。具体命令及判据见 `tools/NAV2_JAZZY_CHECK.md`。

同步预演支持 2–4 辆点到点任务。全队精停独立于单车设置，默认关闭。跟踪前核对实际路径占用，冲突车辆按优先级和驻车位置等待，双车交换终点前需指定通道外退让位。更新容器与 Studio 并重启服务后，用 `python3 -m tools.check_planar --sources-only` 比对源码，再重新编译预演。详见[多车验证](docs/studio/fleet-audit.md)。当前不支持多车循环、自动交通区或一般死锁恢复。不能把二维预约结果作为现场通行许可。

## 现场联合仿真（可选）

按 GUIDE.md 重新构建 ros2_ws；站点与 Studio/Kit 使用同一 runs 绝对路径、ROS_DOMAIN_ID（默认 98）。设置 ISAAC_ROOT、MRP_USD、MRP_FONT 后运行 ./start_kit.sh。站点容器需以相同路径挂载项目，在有 X11 会话的终端设置 NAME 和 STATION_UID（默认当前 UID），再运行 ./start_station.sh。该脚本会重启对应 runs 的 station，请先结束已有试验。现场模板 configs/fab-site.course.json 的路径相对配置文件，需另行提供对应 USD 和地图并核对坐标与碰撞体。资产缺失时使用内置 FAB；不可将其视为现场验收。回退时停止新服务，使用旧目录和旧 Studio home 重新启动。
