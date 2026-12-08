# -*- coding: utf-8 -*-
"""
擦碰检测：官方接触事件推送单通道（subscribe_contact_report_events）。
原为 逐帧轮询发布 + 事件影子 双通道：影子与轮询并行跑真实压测、按 sim_t+impulse 逐条 diff（27=27 完全一致），
等价性成立后换芯——事件推送为 唯一发布通道，轮询 tick_polling 删除（要回退看 git 历史）。
状态全部落在 RobotCtx：was_in_contact 上升沿 + last_col_pub 冷却。
"""

import time
from omni.physx import get_physx_simulation_interface
from omni.physx.bindings._physx import ContactEventType
from pxr import PhysicsSchemaTools

from .config import (
    COLLISION_COOLDOWN_SEC,
    COLLISION_IMPULSE_MIN,
    CONTACT_EVENT_LOG_N,
    _log,
)


def _preprocess_headers(contact_headers, contact_data):
    """
    CONTACT_FOUND/PERSIST 过滤 + intToSdfPath 转换 + 同 header 冲量峰值。
    预处理集中在这里：intToSdfPath 与冲量扫描每 header 只做一次、全程 try 包裹——
    contact 数据异常（actor 销毁瞬间等）若在裸循环里，一炸就注销逐帧观察者、碰撞检测陪葬。
    r1/多机循环退化为纯字符串匹配，9 台车不再重复转换。
    """
    hdrs = []
    dropped = 0
    for h in contact_headers:
        if h.type not in (ContactEventType.CONTACT_FOUND, ContactEventType.CONTACT_PERSIST):
            continue
        try:
            c0 = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
            c1 = str(PhysicsSchemaTools.intToSdfPath(h.collider1))

            # 冲量在 ContactData 条目上（ContactEventHeader 无 impulse 字段）；
            # omni.physx 107.3 的 impulse 是 carb Float3 向量（非标量），
            # 当作标量 float() 会抛 TypeError——曾因此把所有 header 静默丢弃、擦碰检测全灭。
            # 取向量模长；同帧多接触取 max，上升沿语义不变
            imp_max = 0.0
            pos_str = ""
            for k in range(h.num_contact_data):
                cd = contact_data[h.contact_data_offset + k]
                _imp = cd.impulse  # carb Float3 向量（omni.physx 107.3）
                imp = float((_imp.x**2 + _imp.y**2 + _imp.z**2) ** 0.5)
                if imp > imp_max:
                    imp_max = imp

                # 接触点坐标（首点即可，定性 撞的是什么/撞在哪 用）——
                # 没有对象/位置记录就只能靠 impulse 反推，实测被证伪
                if not pos_str:
                    try:
                        p = cd.position
                        pos_str = f"({float(p.x):.2f},{float(p.y):.2f},{float(p.z):.2f})"
                    except Exception:
                        pos_str = ""
        except Exception:
            dropped += 1  # 单条 header 坏不拖垮整帧，但必须有痕迹（见下）
            continue

        hdrs.append((c0, c1, imp_max, pos_str))

    if dropped and not _preprocess_headers.warned:
        _preprocess_headers.warned = True
        _log(
            f"⚠️ 接触 header 解析失败 {dropped} 条（持续异常=碰撞检测停摆，仅告警一次）"
        )
    return hdrs


_preprocess_headers.warned = False


def _judge_contact(hdrs, proxy_path, car_proxies=frozenset()):
    """
    按代理盒归属判定是否在接触，返回 (in_contact, 最大冲量, 车车接触, 其他方路径, 接触点)。
    车车接触单列（实测：低速轻推的冲量低于机台棱边防误报阈值会被滤掉、GUI 里明明撞了却计 0）——
    压测语义 擦碰任何东西都算，车-车真接触免阈值，车-机台仍用阈值防瞬时近零接触误报。
    对象路径/接触点随峰值的 header 走（日志必须记录撞的是什么）。
    """
    in_contact = False
    max_imp = 0.0
    car_car = False
    other = ""
    pos = ""

    for c0, c1, imp, pos_str in hdrs:
        if proxy_path in (c0, c1):
            in_contact = True
            # 首个匹配 header 即记录对象/接触点（车-车接触 impulse 恒 0.00，
            # 只按 更大冲量才更新 会让对象永远=未知）；
            # 出现更大冲量再切换为峰值 header 的对方
            if other == "" or imp > max_imp:
                max_imp = imp
                other = c1 if c0 == proxy_path else c0
                pos = pos_str
            if c0 in car_proxies and c1 in car_proxies:
                car_car = True

    return in_contact, max_imp, car_car, other, pos


def _sim_t():
    try:
        import omni.timeline
        return omni.timeline.get_timeline_interface().get_current_time()
    except Exception:
        return -1.0


# ---------------- 发布主通道：官方事件推送 ----------------

def subscribe_events(ext):
    """
    挂官方接触事件订阅。返回 carb.Subscription：引用持有型订阅句柄，
    必须存引用防 GC 静默退订；on_shutdown 置空即退订。
    """
    return get_physx_simulation_interface().subscribe_contact_report_events(
        lambda headers, datas: _on_contact_report_event(ext, headers, datas)
    )


def _on_contact_report_event(ext, contact_headers, contact_data):
    """
    官方接触事件推送（omni.physx subscribe_contact_report_events，5.1 官方 demo 同款，
    回调签名 (headers, datas) 与 get_contact_report 相同）。
    唯一发布通道：FOUND/PERSIST → 路径对 + 冲量峰值 → 按代理盒归属分发 r1/r2..rN，
    上升沿 + 冷却防抖 + 冲量阈值。
    首 CONTACT_EVENT_LOG_N 次回调打时间戳与 found/persist 条数（确认 PERSIST 下发频率：每物理步 vs 仅状态变化）。
    异常绝不外抛：回调炸了等于擦碰检测停摆（压测核心），限频告警保活。
    """
    # 暂停期清上升沿状态：暂停中发生的复位会拆掉既有接触，恢复后该接触以
    # PERSIST 重现、无上升沿——不清标志会漏报一次擦碰（语义自轮询通道平移）
    if ext._world is None or not ext._world.is_playing():
        for ctx in ext._robots.values():
            ctx.was_in_contact = False
        return

    try:
        ext._contact_evt_count += 1
        if ext._contact_evt_count <= CONTACT_EVENT_LOG_N:
            _nf = sum(1 for _h in contact_headers if _h.type == ContactEventType.CONTACT_FOUND)
            _np = sum(1 for _h in contact_headers if _h.type == ContactEventType.CONTACT_PERSIST)
            _log(
                f"[接触事件#{ext._contact_evt_count}] sim_t={_sim_t():.3f} "
                f"headers={len(contact_headers)} found={_nf} persist={_np}"
            )

        # 预处理（单条 header 坏不拖垮整批）
        hdrs = _preprocess_headers(contact_headers, contact_data)

        # r1 + 多机 r2..rN：同一份报告按代理盒归属分发
        _car_proxies = frozenset(c.proxy for c in ext._robots.values())
        for ctx in ext._robots.values():
            if ctx.col_pub is None:
                continue  # ROS 发布器未就绪（装配早期回调），跳过不计数

            in_contact, max_imp, car_car, other, pos = _judge_contact(
                hdrs, ctx.proxy, _car_proxies
            )

            # 冲量阈值：旧 ContactSensor 实现带 min_threshold=0.1N，毫米级间隙
            # 扫过机台棱边的瞬时近零接触不报。车-车接触免阈值（见 _judge_contact 注释）。
            # 冲量读不出时该 header 在 _preprocess_headers 已走 dropped 路径（一次性告警），不会到这里
            if in_contact and max_imp < COLLISION_IMPULSE_MIN and not car_car:
                in_contact = False

            if in_contact and not ctx.was_in_contact:
                now = time.monotonic()
                if now - ctx.last_col_pub >= COLLISION_COOLDOWN_SEC:
                    from std_msgs.msg import String
                    msg = String()
                    msg.data = (
                        f"COLLISION_DETECTED|impulse={max_imp:.2f}"
                        f"|other={other or '未知'}"
                    )
                    ctx.col_pub.publish(msg)
                    ctx.last_col_pub = now
                    _log(
                        f"[擦碰发布] {ctx.tag} episode "
                        f"sim_t={_sim_t():.3f} impulse={max_imp:.2f} "
                        f"对象={other or '未知'}{' 车车' if car_car else ''}"
                        f"{' 接触点=' + pos if pos else ''}"
                    )

            ctx.was_in_contact = in_contact

    except Exception as e:
        ext._contact_evt_fail += 1
        if ext._contact_evt_fail <= 3 or ext._contact_evt_fail % 300 == 0:
            _log(f"⚠️ 接触事件回调失败（第 {ext._contact_evt_fail} 次）: {e}")
