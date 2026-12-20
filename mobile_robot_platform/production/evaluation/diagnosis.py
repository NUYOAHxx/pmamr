"""Explain recorded simulation evidence without changing the verification verdict."""
from math import hypot, isfinite

# Match explicit codes first. Advice is a check to perform, never an inferred verdict.
RULES = (
    ("keepout|禁行区", "禁行区保护", "场景设计", "检查禁行区边界与载荷包络，核对起点、工位和可绕行通道。"),
    ("peer|车间净距|车间距", "车间安全距离", "场景设计", "检查两车相遇处的交叉口、通道方向和退让位，再核对车队优先级。"),
    ("static|空间不足|净距不足|footprint|clearance|collision|碰撞|overlap", "空间与避障", "场景设计", "核对障碍物、车体与载荷外廓，测量通道净宽和转弯空间。"),
    ("pullout|retreat|退让|工位互相占用|shared destination|持续阻塞", "交通阻塞与退让", "任务设计", "检查工位预约顺序和最终停车位，在通道外安排可驶入的退让位。"),
    ("insert_|exit_|turn_|depart_|gate_|docking|machine not confirmed|entry pose", "机台切入与退出", "场景设计", "核对绑定机台面、切入方向、停靠净距和退出后的转向空间。"),
    ("capture_missed|precision_timeout|acceptance tolerance|精停|settle", "精停与交接", "车辆设计", "对照接近点和实测停车位置，检查末段速度、对舵时间及车轮标定。"),
    ("navigation_timeout|goal_rejected|nav_aborted|navigatetopose|nav2|costmap|规划失败", "导航未完成", "任务设计", "检查目标可达性和代价地图，核对规划器、控制器及沿途交通等待。"),
    ("map differs|registration|anchor|配准|地图不一致", "地图与场景配准", "场景设计", "核对地图版本、单位、锚点和车头方向，重新配准后准备试验。"),
    ("steer|wheel|joint|articulation|驱动轮|舵角|原车|关节|physx", "驱动与物理反馈", "车辆设计", "对照指令与实测速度，检查轮径、关节映射、转向限位及轮地接触。"),
    ("disconnect|handshake|heartbeat|feedback|clock|stale|失联|断开|心跳|超时", "通信与时序", "仿真运行", "检查仿真时钟、导航服务和控制反馈，恢复连接后重新准备试验。"),
    ("mismatch|missing|sha256|snapshot|evidence|缺失|校验", "记录完整性", "试验与选型", "核对场景、配置与原始记录是否来自同一试验，保留原记录并重新准备。"),
)
PHASE = dict(idle="初始化", ready="等待放行", nav="导航", nav_stop="导航停稳", fine="精停",
             insert="切入", settle="停稳", exit="退出", turn="转向", depart="驶离", done="完成")
BAD = {'failed','invalid','halted','rejected'}


def text(v):
    return v[:512].encode('utf8','replace').decode() if isinstance(v,str) else ''


def number(v):
    return type(v) in (int,float) and abs(v)<1e15 and isfinite(v)


def obj(v):
    return v if isinstance(v,dict) else {}


def classify(reason,status):
    for tokens,title,page,action in RULES:
        if any(t in reason.lower() for t in tokens.split('|')):
            return title,page,action
    if status=='invalid':
        return '验收证据无效','试验与选型','核对原始记录和试验版本，缺少证据时请重新试验。'
    if status=='halted':
        return '试验已中止','仿真运行','核对中止记录和未完成任务，确认环境恢复后再安排试验。'
    return '原因待核实','仿真运行','核对运行日志和最后有效帧，缺少证据时不能确定故障原因。'


def location(row):
    marks = []
    pose = row.get('center_map')
    if isinstance(pose,(list,tuple)) and len(pose)>=2 and all(map(number,pose[:2])):
        marks.append(f'地图中心 ({pose[0]:.3f}, {pose[1]:.3f}) m')
    hits = row.get('hits')
    if isinstance(hits,list):
        marks.extend(text(x) for x in hits[:4] if text(x))
    phase = text(row.get('phase'))
    if phase:
        marks.insert(0,PHASE.get(phase,phase))
    stamp = row.get('stamp_ns')
    return marks, stamp/1e9 if type(stamp) is int and 0<=stamp<10**19 else None


def batch_proof(row):
    # Only read dedicated scalar CSV columns. Legacy string representations are opaque.
    proof = dict(failure_code=text(row.get('failure_code')))
    if text(row.get('block_kind')):
        block = dict(kind=row['block_kind'],phase=row.get('block_phase'),hits=[text(row.get('block_hits'))])
        try:
            block['stamp_ns'] = int(row['block_ns'])
            block['center_map'] = [float(row['block_x_m']),float(row['block_y_m'])]
        except (KeyError,TypeError,ValueError,OverflowError):
            pass
        proof['blocked'] = block
    return proof


def diagnose(summary, result, batch_proofs=None):
    """Return bounded, grouped findings; preserve timestamps in the simulation clock."""
    issues, observations = {}, []
    def add(row, proof, member, source):
        blocked = obj(proof.get('blocked'))
        last = obj(proof.get('last_drive'))
        event = blocked or obj(proof.get('last_sample')) or last
        status = row['status']
        if not event and isinstance(proof.get('final_center_map'),list):
            event = {'center_map':proof['final_center_map'],'stamp_ns':proof.get('stop_ns')}
        reason = text(summary['metrics'].get('中止原因')) if status=='halted' else ''
        reason = reason or text(row.get('reason')) or text(proof.get('reason')) or text(proof.get('fault'))
        evidence = list(dict.fromkeys(filter(None,[reason,text(proof.get('isaac_fault')),text(proof.get('ros_fault'))])))
        code = text(blocked.get('kind')) or text(proof.get('isolated_failure'))
        title,page,action = classify(code if blocked and code in ('peer','keepout','static') else ' '.join([code,*evidence]),status)
        from evaluation.selection import classify as category, LABELS
        group = text(proof.get('failure_code')) or category(dict(row,blocked={'kind':code},reason=reason))
        if group=='navigation' and title not in ('导航未完成','原因待核实'):
            group = ''
        if group=='navigation' and title=='原因待核实':
            page,action='任务设计','核对导航目标、障碍物和控制器反馈，确认是否长时间等待。'
        if status=='halted':
            title,page,action=classify('',status)
        if group in LABELS and group not in ('other','infrastructure') and not blocked:
            title = LABELS[group]
            if group in ('goal','start','corridor','entry','turn','braking','static','peer'):
                page,action='场景设计','检查起点和目标的停车包络、设备间距及转弯空间，再执行全队或单车预检。'
            elif group=='assembly':
                page,action='车辆设计','检查底盘轮距、轴距、车身尺寸和载荷外伸量。'
            elif group in ('tolerance','precision'):
                page,action='车辆设计','核对接近点和实测停车位置，检查末段速度、对舵时间及轮组标定。'
            elif group=='evidence':
                page,action='试验与选型','核对场景、配置和原始记录的版本。缺少证据时请重新试验。'
        # Subordinate faults can be broadcast to the fleet. Keep members separate.
        key = title, member if summary['kind']=='fleet' else ''
        if key in issues:
            issues[key]['count'] += 1
            return
        if len(issues)>=80:
            return
        marks,stamp = location(event)
        if type(event.get('visit')) is int:
            marks.append(f"第 {event['visit']+1} 段")
        if text(event.get('wait')):
            marks.append(text(event['wait']))
        if blocked:
            marks.insert(0,'保护拦停')
        elif event:
            marks.insert(0,'停车记录' if proof.get('final_center_map') else '最后记录')
        for k,label,unit in [('position_error_mm','位置误差','mm'),('shortest_yaw_error_deg','航向误差','°')]:
            if number(row.get(k)):
                marks.append(f'{label} {row[k]:.3f} {unit}')
        if number(last.get('velocity_gap_m_s')):
            marks.append(f"轮速里程计与刚体速度差 {last['velocity_gap_m_s']:.3f} m/s")
        target = text(row.get('target'))
        issues[key] = dict(replay=status!='rejected',title=title,page=page,action=action,member=member,target=target,source=source,
                           evidence=evidence,marks=marks,time=stamp,count=1)
    kind = summary['kind']
    robots = obj(result.get('robots'))
    covered=set()
    visits={}
    for i,row in enumerate(summary['rows']):
        if summary['kind']=='fleet':
            visits[row['run']]=visits.get(row['run'],0)+1
        if row['status'] not in BAD:
            continue
        member = row['run'] if kind in ('batch','fleet') else ''
        proof = obj(robots.get(member)) if kind=='fleet' else result if kind=='single' else {}
        if kind=='batch':
            proof=(batch_proofs or {}).get(i,{})
        if kind=='fleet':
            covered.add(member)
            results=proof.get('visits')
            if isinstance(results,list) and len(results)>=visits[member]:
                proof=obj(results[visits[member]-1])
        source = {'batch':'批次明细','screen':'预筛记录','mission':'任务记录','physics':'物理试验','supplier':'物理试验'}.get(kind,'运行记录')
        add(row,proof,member,source)
    if kind=='fleet':
        for member,proof in robots.items():
            if member not in covered and obj(proof).get('status') in BAD:
                add(dict(status=proof['status']),proof,text(member),'车辆中断记录')
    if summary['status'] in BAD and (not issues or (summary['status']=='halted' and not any(k[0]=='试验已中止' for k in issues))):
        reason = summary['metrics'].get('中止原因') or result.get('reason')
        add(dict(status=summary['status'],reason=reason), result,'','试验记录')
    for member,proof in (list(robots.items())[:9] if kind=='fleet' else [('',result)]):
        diag = obj(obj(proof).get('diagnostics'))
        for key,title in [('static','静态障碍'),('peer','其他车辆')]:
            value = diag.get(key+'_min_mm')
            if not number(value):
                continue
            marks,stamp = location(obj(diag.get(key+'_closest')))
            observations.append(dict(member=text(member),title=title+'最小净距',time=stamp,marks=marks,
                                     value='≥ '+f'{value:.1f} mm'))
        for key,title,unit in [('rtf','实时率',''),('frame_p95_ms','帧间隔 P95',' ms'),
                               ('command_age_sim_p95_ms','控制指令年龄 P95',' ms'),('wire_p95_ms','传输延迟 P95',' ms')]:
            if number(diag.get(key)):
                observations.append(dict(member=text(member),title=title,time=None,marks=[],value=f'{diag[key]:.3f}{unit}'))
    return dict(issues=sorted(issues.values(),key=lambda x:('保护拦停' not in x['marks'],-x['count'])),
                observations=observations)


def enrich_frame(row, frame):
    """Optional signals must not prevent playback of older trajectories."""
    phase = text(row.get('phase'))
    if phase:
        frame['phase'] = PHASE.get(phase,phase)
    for name,key in [('demand_vxyw','command'),('drive_vxyw','drive'),('measured_vxyw','speed')]:
        v = row.get(name)
        if isinstance(v,list) and len(v)==3 and all(map(number,v)):
            frame[key] = hypot(*v[:2])
            frame[key+'Yaw'] = v[2]
    if type(row.get('visit')) is int and 0<=row['visit']<250:
        frame['visit'] = row['visit']+1
    for key in ('static','peer'):
        v = obj(row.get('minimum_mm')).get(key)
        if number(v):
            frame[key] = v
