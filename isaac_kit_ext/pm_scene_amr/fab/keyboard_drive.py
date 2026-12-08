# -*- coding: utf-8 -*-
"""
窗口 WASD 直控（優化版）。
支援精準按鍵攔截、視窗失焦防暴衝保護與內建 Deadman 逾時煞停。
"""

import time
from .config import KB_VX_SPEED, KB_WZ_SPEED, _log


class KeyboardDrive:
    # 預設 Deadman 逾時時間（秒）：超過此時間無新按鍵事件則自動歸零速度
    DEADMAN_TIMEOUT = 1.5

    def __init__(self):
        import carb.input
        import omni.appwindow

        self._cin = carb.input
        self.iface = self._cin.acquire_input_interface()
        self.app_window = omni.appwindow.get_default_app_window()
        self.kb = self.app_window.get_keyboard()
        self.sub = self.iface.subscribe_to_keyboard_events(self.kb, self._on_event)

        # 定義要攔截並處理的控制鍵集合（可依需求加入方向鍵或空白鍵煞車）
        self.control_keys = {
            self._cin.KeyboardInput.W,
            self._cin.KeyboardInput.A,
            self._cin.KeyboardInput.S,
            self._cin.KeyboardInput.D,
        }

        self.keys = set()
        self.last_evt_t = time.monotonic()

        _log(
            f"⌨️ 键盘直控已启用：点击 Isaac 窗口后按住 WASD 驾驶"
            f"（线 {KB_VX_SPEED} m/s / 角 {KB_WZ_SPEED} rad/s，/cmd_vel 已忽略）"
        )

    def _on_event(self, event):
        # 1. 若不是我們關注的控制鍵，直接回傳 False 放行給 Isaac 其他功能
        if event.input not in self.control_keys:
            return False

        t = event.type
        if t == self._cin.KeyboardEventType.KEY_PRESS:
            self.keys.add(event.input)
            self.last_evt_t = time.monotonic()
        elif t == self._cin.KeyboardEventType.KEY_RELEASE:
            self.keys.discard(event.input)
            self.last_evt_t = time.monotonic()

        # 2. 僅消費 WASD 事件
        return True

    def get_velocity(self):
        """
        供逐幀主迴圈呼叫，回傳 (vx, wz)。
        包含視窗失焦保護與 Deadman 逾時煞車。
        """
        # 防暴衝檢查 1：若視窗失去焦點，強制清空按鍵狀態並煞停
        if not self.app_window.is_focused():
            if self.keys:
                self.keys.clear()
            return 0.0, 0.0

        # 防暴衝檢查 2：若無按鍵，或距離上次按鍵事件超過 DEADMAN_TIMEOUT
        if not self.keys or (time.monotonic() - self.last_evt_t > self.DEADMAN_TIMEOUT):
            return 0.0, 0.0

        vx = 0.0
        wz = 0.0

        # 計算線速度（同時按 W 和 S 會互相抵銷為 0）
        if self._cin.KeyboardInput.W in self.keys:
            vx += KB_VX_SPEED
        if self._cin.KeyboardInput.S in self.keys:
            vx -= KB_VX_SPEED

        # 計算角速度（ROS 標準：A 為左轉正值，D 為右轉負值）
        if self._cin.KeyboardInput.A in self.keys:
            wz += KB_WZ_SPEED
        if self._cin.KeyboardInput.D in self.keys:
            wz -= KB_WZ_SPEED

        return vx, wz

    def teardown(self):
        self.keys.clear()
        try:
            self.iface.unsubscribe_to_keyboard_events(self.kb, self.sub)
        except Exception:
            pass
