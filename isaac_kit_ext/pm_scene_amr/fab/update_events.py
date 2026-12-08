# -*- coding: utf-8 -*-
"""Kit 5.1 / Isaac Sim 5.1 更新事件订阅（Events 2.0）"""

import carb.eventdispatcher
import omni.kit.app

# 使用官方全局更新事件常量，避免硬编码错误
UPDATE_EVENT_NAME = getattr(
    omni.kit.app, "GLOBAL_EVENT_UPDATE", "runloop:main:update"
)

# 尝试获取 Python 执行阶段末尾的 order，缺失时退回默认顺序 0
UPDATE_ORDER = getattr(
    omni.kit.app, "UPDATE_ORDER_PYTHON_EXEC_END_UPDATE", 0
)


def observe_update(name: str, callback):
    """订阅 Kit 主循环 update 事件，返回 ObserverGuard（引用失效即自动注销）。

    注意：callback 接收一个 carb.eventdispatcher.Event 参数（如 e['dt']）。
    """
    return carb.eventdispatcher.get_eventdispatcher().observe_event(
        event_name=UPDATE_EVENT_NAME,
        on_event=callback,
        order=UPDATE_ORDER,
        observer_name=name,
    )
