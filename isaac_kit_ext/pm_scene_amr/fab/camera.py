# -*- coding: utf-8 -*-
"""
GUI 观察相机：ChaseCam 跟随 + 固定俯视 + 第二视口停靠俯视。
纯观察功能：任何异常只一次性告警，不影响压测主流程。
"""
import math
from .config import (
    CHASE_CAM_DISTANCE,
    CHASE_CAM_FOCAL_MM,
    CHASE_CAM_HEIGHT,
    CHASE_CAM_PATH,
    TOP_CAM_PATH,
    TOP_CAM_POS,
    _log,
)
from .robot import art_pose_xy_yaw


def _lookat_quat_d(eye, target):
    """
    相机四元数：视线（本地 -Z）eye -> target，上方向取世界 +Z。
    官方轮子 SetLookAt + 求逆 + 抽四元数，与旧手写 Shepperd 逐位等价（2026-12-08 离线比对）。
    勿改回欧拉角 Rz·Ry——相机会横躺，画面滚转 ~90°（2026-12-03 用户实测视角歪了根因）。
    """
    from pxr import Gf

    m = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0.0, 0.0, 1.0)).GetInverse()
    q = m.ExtractRotationQuat()
    return Gf.Quatd(q.real, q.imaginary)


class ChaseCam:
    """
    车后跟随相机：逐帧摆到车头反方向（车后 CHASE_CAM_DISTANCE m、高 CHASE_CAM_HEIGHT m），
    看向车顶附近。视口绑定逐帧重试（装配期视口窗口可能尚未就绪，2026-12-03）。
    """

    def __init__(self, stage):
        from pxr import UsdGeom, Gf
        import carb.settings

        cam = UsdGeom.Camera.Define(stage, CHASE_CAM_PATH)
        cam.GetFocalLengthAttr().Set(CHASE_CAM_FOCAL_MM)
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 200.0))

        xform = UsdGeom.Xformable(cam)
        self._translate_op = xform.AddTranslateOp()
        # 本构建 AddOrientOp 签名是 (precision, opSuffix, isInverseOp)，无 precise 关键字
        # （传了 ArgumentError 炸装配）；Float 精度只收 GfQuatf，逐帧写 GfQuatd 必须显式 Double（2026-12-03 实测）
        self._orient_op = xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)

        gui = carb.settings.get_settings().get("/app/window/enabled")
        # True = 无需再试（headless / 已绑定 / 已放弃）
        self._bind_done = not gui
        self._err_logged = False

        status_str = "等待绑定视口" if gui else "headless，未绑定视口"
        _log(
            f"跟随相机已创建（{status_str}，"
            f"车后 {CHASE_CAM_DISTANCE}m / 高 {CHASE_CAM_HEIGHT}m）"
        )

    def update(self, ctx):
        """逐帧更新：ctx 为 r1 的 RobotCtx（相机只跟随 r1）"""
        if self._translate_op is None or ctx is None or ctx.art is None:
            return
        try:
            from pxr import Gf

            px, py, yaw = art_pose_xy_yaw(ctx.art)
            d, h = CHASE_CAM_DISTANCE, CHASE_CAM_HEIGHT
            cx, cy, cz = px - d * math.cos(yaw), py - d * math.sin(yaw), h

            self._translate_op.Set(Gf.Vec3d(cx, cy, cz))
            self._orient_op.Set(
                _lookat_quat_d(Gf.Vec3d(cx, cy, cz), Gf.Vec3d(px, py, 0.3))
            )

            if not self._bind_done:
                self._bind_to_viewport()
        except Exception as e:
            if not self._err_logged:
                _log(f"⚠️ 跟随相机更新失败（仅告警一次）: {e}")
                self._err_logged = True

    def _bind_to_viewport(self):
        """
        主视口切到跟随相机，成功/放弃时置 _bind_done。
        按窗口名寻址（get_viewport_from_window_name），不用 get_active_viewport_window——
        后者跟随用户焦点，多视口时会绑错。未就绪返回 None -> 下帧再试。
        """
        try:
            import omni.kit.viewport.utility as vp_util

            vapi = vp_util.get_viewport_from_window_name()
            if vapi is None:
                return

            if hasattr(vapi, "set_active_camera"):
                vapi.set_active_camera(CHASE_CAM_PATH)
            else:
                vapi.active_camera = CHASE_CAM_PATH

            self._bind_done = True
            _log(
                f"✅ 主视口已切到跟随相机 {CHASE_CAM_PATH}（想自由观察："
                f"视口左上相机下拉切回 Perspective）"
            )
        except Exception as e:
            _log(f"⚠️ 跟随相机视口绑定异常（不再重试，可手动选相机）: {e}")
            self._bind_done = True


def init_top_cam(stage):
    """固定俯视相机：默认朝向即 -Z 视线朝正下方。不绑视口不逐帧更新。"""
    from pxr import UsdGeom, Gf

    cam = UsdGeom.Camera.Define(stage, TOP_CAM_PATH)
    cam.GetFocalLengthAttr().Set(CHASE_CAM_FOCAL_MM)
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 100.0))
    UsdGeom.Xformable(cam).AddTranslateOp().Set(Gf.Vec3d(*TOP_CAM_POS))
    _log(f"俯视相机已创建 {TOP_CAM_PATH}（{TOP_CAM_POS}，视口相机下拉切换）")


class TopCamViewport2:
    """
    第二视口 Viewport 2：等主视口就绪后创建、创建即绑 TopCam、停靠主视口右侧。
    停靠用 kit 主窗口启动布局同款官方轮子（omni.kit.mainwindow _dock_windows：
    Workspace.get_window 拿主视口对象 + dock_in(对象, RIGHT, 0.5)）。
    dock_in 无返回值，逐帧轮询 docked 确认；40 帧未靠上走官方 deferred_dock_in 兜底，
    ~2s 仍未靠上降级浮动告警。窗口刚建帧 dock 树未就绪，故创建与停靠分两帧走
    （2026-12-08 实测：同帧停靠必浮窗）。headless 自动跳过。自包含，与 ChaseCam 无时序耦合。
    """

    def __init__(self):
        import carb.settings

        gui = carb.settings.get_settings().get("/app/window/enabled")
        self._done = not gui
        self._err_logged = False
        self._win = None        # Viewport 2（停靠确认轮询用）
        self._main = None       # 主视口窗口对象（dock_in 目标，可能拿不到）
        self._dock_wait = 0     # 停靠确认已等帧数

    def update(self):
        if self._done:
            return
        try:
            import omni.ui as ui
            import omni.kit.viewport.utility as vp_util

            if self._win is None:
                if vp_util.get_viewport_from_window_name() is None:
                    return  # 主视口未就绪（GUI 早期），下帧再试

                main = ui.Workspace.get_window("Viewport")  # kit 启动停靠同款寻址
                win = vp_util.create_viewport_window(
                    name="Viewport 2",
                    width=640,
                    height=480,
                    camera_path=TOP_CAM_PATH,
                )
                if win is None:
                    raise RuntimeError("create_viewport_window 返回 None")

                self._win, self._main = win, main
                return  # 停靠从下帧走（dock 树未就绪）

            if not self._win.docked:
                self._dock_wait += 1
                if self._dock_wait == 1:
                    if self._main is not None:
                        self._win.dock_in(self._main, ui.DockPosition.RIGHT, 0.5)
                    else:
                        # 拿不到窗口对象：退回按标题停靠
                        self._win.dock_in_window("Viewport", ui.DockPosition.RIGHT, 0.5)
                elif self._dock_wait == 40:
                    self._win.deferred_dock_in("Viewport")
                elif self._dock_wait > 120:
                    # ~2s@60fps 仍未靠上：降级浮动
                    self._done = True
                    _log("⚠️ Viewport 2 停靠未生效（降级浮动，可手动拖到主窗口边缘停靠）")
                return

            self._done = True
            _log(f"✅ Viewport 2 已停靠主视口右侧并绑俯视相机 {TOP_CAM_PATH}")
        except Exception as e:
            if not self._err_logged:
                _log(
                    f"⚠️ Viewport 2 创建/停靠失败（不再重试，可手动 "
                    f"Window>Viewport 打开并选 {TOP_CAM_PATH}）: {e}"
                )
                self._err_logged = True
            self._done = True
