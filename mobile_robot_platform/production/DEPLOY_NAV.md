# 内网部署：Studio 与二维导航试验场

本包包含程序源码、配置、预构建网页和默认地图 `maps/fab_map_true.yaml`、`maps/fab_map_true.pgm`。离线主机需预置匹配的 Python 依赖、ROS 2 Jazzy 和 Nav2 插件。包内没有 wheels、容器镜像、字体、仿真器、外部 USD 或历史运行原始数据。不要覆盖旧工程或混入旧 runs 目录。

## 只能复制粘贴时

1. 在发送机核对 `dist/production-parts.zip.sha256`，解压 `dist/production-parts.zip`。这是复制工具和分片集合。无需把 ZIP 或 HTML 传入内网。也可直接使用仓库的 `dist/production-parts/`。
2. 用浏览器打开其中的 `offline_copy.html`，选择同目录全部文件。待核对通过，先复制索引，在内网空目录保存为 `00-index.txt`，UTF-8 无 BOM、LF、一个末尾换行。先执行 `sha256sum 00-index.txt`，与可信的分片目录 SHA256SUMS 核对，匹配后再运行索引。
3. 在内网创建 `inbox.txt`，每次用页面按钮复制一片，连编号追加粘贴到文件末尾。保存为 UTF-8 纯文本，不向 shell 粘贴数据。默认数据块不超过 512 KiB。内网只需 Python 3.9+ 和标准库 lzma。

```bash
python3 -I 00-index.txt --check
# 缺片或坏片按提示补贴，再检查。全部通过后执行
python3 -I 00-index.txt ./production
```

程序先按索引重建并核对 production-copy.txt，再解出 production 目录。也可按原名逐个保存原始分片后使用同样的命令。更小分片、ASCII 备选和重新打包见 [GUIDE.md](GUIDE.md#4-内网迁移清单)。

## 其他传输方式

完整 TXT 使用 XZ 和 Base32768。校验 `sha256sum -c production-copy.txt.sha256` 后执行 `python3 -I production-copy.txt ./production`。可以直接传文件时，校验 `sha256sum -c production-offline.zip.sha256` 后执行 `unzip production-offline.zip`。两种方式均需新目录。多车原始记录另存于 dist/fleet-evidence-site25.zip，历史合成场为 dist/fleet-evidence-gt25.zip，运行无需它。

## 安装

任选一种方式还原完成后，进入 `production` 执行以下命令。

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

在同一套 Jazzy 环境从 production 执行 `python3 -m tools.check_nav2_jazzy --all`，然后执行 `python3 -m tools.planar_matrix /tmp/new-test --model differential --precision`（使用新输出目录）。矩阵候选默认目标容差 50 mm，项目预演沿用草稿；矩阵候选和草稿是两个参数来源，不修改既有项目。开启追加精停时，导航交接达标且停稳后才开始修正。关闭精停的单车普通单点按 1 mm / 1° 验收，旧 point-3mm-v1 记录仍按 3 mm / 3° 复核。全队点到点最终按每车中心 0.01 mm / 0.01° 和停稳至少 0.5 秒验收。不同底盘使用标准轮组运动学，不能替代三维仿真或实车验收。

## 确认版本和地图

在新目录执行 `sha256sum -c SHA256SUMS`。核对网页与后端来自同一包，`/api/start` 返回版本 32，首模板为 fab_map_true。服务已在运行时先结束任务，再停旧服务、更新网页、工作进程和挂载路径并重启。旧浏览器标签页需重新加载。直接启动的示例端口为 8765，Linux 用户单元脚本默认 8603，开发服务器端口另定。版本号仅表示接口兼容，源码仍需单独比对。

内置地图为 1502 × 974 格，25 mm/格，默认静态净距 100 mm。默认终点已移至 (5, 6, 0)，旧现场模板终点不满足新地图的净距。迁移时保留旧项目及其配置和资源的独立备份。场景标识含绝对路径及配置摘要，原现场模板或目录已变化时，应在新模板中复制任务并重新验证，勿改写冻结记录。

## 原生导航与多车回归

二维工作进程的 Python 还需 NumPy（Ubuntu 的 python3-numpy）。必须同步整个目录，包括 `tools/planar_fleet.py`、`tools/planar_routes.py`、`tools/planar_peer_guard.py`、`tools/planar_project.py` 和 `vehicle_core/reservations.py`，不要混用旧容器里的 `/check`。原生试验不依赖 mrp_terminal。100 Hz RPP 转弯参数为理想反馈实验，需核对控制周期与里程计，不要当作实车参数；首次部署请串行试跑。具体命令及判据见 `tools/NAV2_JAZZY_CHECK.md`。

同步预演支持 2–4 辆点到点任务。全队精停独立于单车设置，默认关闭。跟踪前核对实际路径占用，冲突车辆按优先级和驻车位置等待，双车交换终点前需指定通道外退让位。更新容器与 Studio 并重启服务后，用 `python3 -m tools.check_planar --sources-only` 比对源码，再重新编译预演。详见[新图数据与命令](docs/studio/site-map-review.md)和[历史合成场多车验证](docs/studio/archive/fleet-audit.md)。当前不支持多车循环、自动交通区或一般死锁恢复。不能把二维预约结果作为现场通行许可。

## 现场联合仿真（可选）

按 GUIDE.md 重新构建 ros2_ws；站点与 Studio/Kit 使用同一 runs 绝对路径、ROS_DOMAIN_ID（默认 98）。设置 ISAAC_ROOT、MRP_USD、MRP_FONT 后运行 ./start_kit.sh。站点容器需以相同路径挂载项目，在有 X11 会话的终端设置 NAME 和 STATION_UID（默认当前 UID），再运行 ./start_station.sh。该脚本会重启对应 runs 的 station，请先结束已有试验。现场模板 configs/fab-site.course.json 的路径相对配置文件，须另配 assets/pm_demo_ze_v6_mrp.usd，核对随包地图与该 USD 的坐标、碰撞体、设备及切片高度带。缺少 USD 时仅支持二维地图预演，正式准备会拦截。合成 FAB 供显式对照。回退时停止新服务，使用旧目录和旧 Studio home 重新启动。
