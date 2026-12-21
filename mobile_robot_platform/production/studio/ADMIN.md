# Studio 服务配置与维护

仅在可信单用户环境运行，服务监听 `127.0.0.1`。使用前核对场景资产和数据目录权限。

## 从源码安装与测试

从包含 `studio/` 的项目根目录执行。使用独立的 Python 3.11 或 3.12；不要安装到 Kit、ROS 的环境或把虚拟环境放进源码树。构建前端使用 Node 22.12+ 和 npm，**运行已构建的前端不需要 Node**。

```bash
python3.11 -m venv "$HOME/.mrp/studio-venv"
PY="$HOME/.mrp/studio-venv/bin/python"
"$PY" -m pip install -r studio/requirements.txt
npm --prefix studio/frontend ci
"$PY" -B -m studio --dev --open
```

安装开发依赖后可在独立临时目录运行测试，不需要启动 Isaac：

```bash
PY="$HOME/.mrp/studio-venv/bin/python"
"$PY" -m pip install -r studio/requirements-dev.txt
"$PY" -B -m unittest discover -s studio/tests -q
```

## 现场配置

前端与后端请配套更新。当前 API 版本为 30，USD 几何格式为 2。更新后重启服务并刷新浏览器。

若 `production/assets/pm_demo_ze_v6_mrp.usd` 或 `production/configs/fab-site.course.json` 存在，启动时会自动载入对应的默认资源。显式指定 `--usd` 或 `--course` 会覆盖同类默认值。两项都可重复指定，同一实际路径只加载一次。

下列为示例路径，请替换为实际值。`--course` 和 `--history` 均可重复。只传入可信资源；共享目录仅允许试验人员写入。

```bash
"$HOME/.mrp/studio-venv/bin/python" -B -m studio --open \
  --course /work/mrp/input/course.json \
  --runs /work/mrp/runs --history /work/mrp/previous-runs
```

- `--course` 必须是原始单车单点文件（含起终点、配准、地图和覆盖配置），不是批次、任务清单或冻结的 `case.json`。启动后在「项目与资源」选择相应场景。项目绑定配置文件路径和内容摘要，不复制资产。源 JSON 变更后需重启并新建项目。地图、USD 及依赖变化也应重新加载、复核和准备。
- `--home` 默认为 `~/.mrp/studio`，项目库是 `studio.sqlite3`。每次保存项目都会保留版本快照。升级时为现有项目和回收站项目登记当前版本。未传 `--runs` 时，输出到 `--home` 下的 `runs/`，与原始数据分离。`--history` 传历史父目录，不是单个试验目录。
- Studio 每 3 秒读取 `.mrp-station.json`，要求 Jazzy、同路径和 6 秒内有效心跳。它不是 Kit 或 Nav2 连接证明。目录长度检查也不代替目录挂载、读写和 socket 测试。

## 原车文件选择

Studio 可通过系统文件选择器指定可信模型。Linux 桌面使用 zenity 或 kdialog。也可以启动时重复传入 `--robot /path/to/vehicle.usd` 预先登记根文件。登记只提供选择项，不会预加载。已登记的文件路径保存在 Studio 项目数据库中，项目使用文件标识引用原车，不复制文件。模型及依赖必须在 Studio 与 Isaac Sim 均可访问的相同路径。请仅使用受信任资产，不运行来历不明的插件。

同步更新 Studio 与 Full Kit 扩展及 isaac_runtime/supplier.py。URDF 需要启用 [Isaac Sim 5.1 URDF Importer](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.asset.importer.urdf/docs/index.html)。导入生成的 USD 放在该试验的 imported 目录。场景和模型根文件按摘要复核，外部依赖需自行保持版本稳定。模型加载时间较长时，等待运行页复核状态，避免重复操作。

## 仿真服务

双车补料需同步更新仿真扩展、调度模块、导航工作空间和验收模块。启动前请核对版本一致性，避免旧组件忽略协同放行条件。

在同一 Linux 宿主、同一用户、同一临时目录命名空间运行 Studio 与 Full Kit。仅在可信文件系统启用，ROS station 仍在容器中。启动 Kit 前显式设置 `MRP_STUDIO=1`、`MRP_RUNS=/work/mrp/runs`，启用含桥接代码的 `mrp.fullkit`；Studio 也传 `--runs /work/mrp/runs`。默认不监听。每个目录只允许一个 Kit 桥接实例。不要把旧版扩展与新版 Studio 混用。

- 需要回到旧面板时，先结束任务，取消 `MRP_STUDIO` 再重启扩展。桥接启动失败不会偷偷恢复旧窗口。巡回任务支持 Web 挂载；运行时临时追加任务仍沿用原流程。

## 首次联调

- 使用 FAB 单车确认打开场景、ROS 请求、人工启动、停稳与独立验收。核对 Kit 取帧、窗口共享和停止。
- 使用两组导航参数和一个工位，确认预筛记录不能挂载，正式批次可以挂载。检查暂停、继续和中止。
- 用两个不重叠的起点准备车队，核对两车命名空间、任务、交通区、运行状态及成员回放。
- 用通过的单车证据准备 PhysX，确认未发 ROS 请求，核查 bench_result.json 与结果页。

验收轮次、登记试验和人工记录与项目使用同一个 SQLite 数据库。保留数据库和对应试验目录才能再次复核。导出的验收 JSON 仅作结果快照，不能恢复原始轨迹。


## 可选的引擎启动与 RViz2 控制

在图形桌面会话中，从 production 目录启动。请按实际安装位置替换脚本路径。

```bash
MRP_SCENE_TIMEOUT=1200 python -B -m studio --runs /work/mrp/runs --isaac-sim /opt/isaacsim/isaac-sim.sh --open
```

点击「启动 Isaac Sim」后，Studio 仅运行管理员在命令行指定的可执行文件，自动传入 `--ext-folder <production>/exts --enable mrp.fullkit`，并设置 `MRP_STUDIO=1` 和 `MRP_RUNS`。启动日志在数据目录 `isaac-startup.log`，每次启动覆盖。已有桥接或本服务启动的进程存活时不会再次启动。外部启动但桥接尚未建立的进程无法识别，请等待连接。退出 Studio 不关闭引擎。未传启动路径时仍可手动启动并连接。

`MRP_SCENE_TIMEOUT` 控制场景命令排队及 Kit 打开场景的等待上限，默认 600 秒，接受 1 至 86400 的整数。手动启动 Kit 时需在 Studio 和 Kit 两侧配置。状态探测保持 2 秒短超时，超时后继续核对，不自动重试挂载。场景加载超时会取消后续自动挂载，不强制终止引擎。

ROS station 需同步更新并重新启动一次。安装 `rviz2`，配置 `DISPLAY` 或 `WAYLAND_DISPLAY` 和图形访问权限。共享目录 `.mrp-rviz.json` 保存下一次导航试验的开关，缺失时沿用 `--rviz true|false`。心跳报告的是启动策略，不代表窗口已经显示。

### 主机资源采样

展开顶部状态面板后，每约 3 秒查询一次 Studio 所在主机的资源。CPU 使用率来自 Linux `/proc/stat` 两次采样的差值，内存按 `MemTotal - MemAvailable` 计算。NVIDIA 显卡通过 `nvidia-smi` 读取各卡利用率及显存，单次超时 1.5 秒。缺失工具或读数不支持时显示不可用。数据反映主机整体负载，无法单独归因到仿真进程。

### 后台队列与原生相机

- 同步更新 Studio 后端、前端（API 31）、Kit 桥接模块和 `mrp.fullkit`，在试验结束后重启相关服务。Studio 进程运行期间约每 2 秒核对一次活动队列。重启后仅继续核对同一 Kit 会话中已确认的试验，未确认的场景指令不会重发。最终评价最多等待 10 分钟。每个运行目录使用一个 Studio 服务管理队列。
- 原生预览在 Kit 中按需使用 `omni.replicator.core` RGB annotator 和独立 Render Product。每路 640 × 360，浏览器收到 JPEG 后间隔 250 ms 再请求。各路独立采样，未做帧同步。最多同时保留 4 个原生渲染产品，4 秒没有请求时释放，切换场景、试验释放和扩展关闭时清理。不要将预览帧用于计时验收。
