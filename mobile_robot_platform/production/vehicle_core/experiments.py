"""Expand measured vehicle specifications, payloads and compatible Nav2 pairs."""
from copy import deepcopy
from itertools import product
from vehicle_core.course import require
from vehicle_core.model import MODELS
from vehicle_core.nav_config import CONTROLLER_PACKAGES, DEFAULT_PLANNERS, PLANNER_PACKAGES, tuning, sweep_keys


def axis(values):
    require(isinstance(values,list) and len(values)==3 and all(type(x) is int for x in values),
            'dimension range requires integer [min,max,step] mm')
    low,high,step = values
    require(0 < low <= high and step > 0, 'bad size range')
    return range(low,high+1,step)


def choices(data, entries):
    base = list(data.get('variants', []))
    require(not any('_profile' in variant for variant in base), 'reserved profile key')
    if 'scan' in data:
        scan = data['scan']
        require(set(scan) == {'models','length_mm','width_mm','height_mm'}, 'invalid scan fields')
        models = scan['models']
        require(isinstance(models,list) and models and all(m in MODELS for m in models),
                'scan needs parameterized models')
        ranges = [axis(scan[k+'_mm']) for k in ('length','width','height')]
        points = data.get('refined_sizes',product(models,*ranges))
        for name,l,w,h in points:
            require(name in models and all(type(v) is int and a.start<=v<a.stop
                    for v,a in zip((l,w,h),ranges, strict=True)), 'refined size outside scan range')
            spec = data.get('site_search',{}).get('base_vehicles',{}).get(name,{'model':name})
            base.append(dict(id=f'{name}_{l}x{w}x{h}',vehicle=deepcopy(spec),dimensions_mm=[l,w,h]))
    if 'loads' in data:
        loads = entries(data['loads'])
        expanded = []
        for variant,profile in product(base,loads):
            require(set(profile)=={'id','load'} and 'load' not in variant['vehicle'],
                    'each profile needs id and load, with an unloaded base vehicle')
            current = deepcopy(variant)
            current['id'] += '__'+profile['id']
            current['_profile'] = profile['id']
            if profile['load'] is not None:
                require(current['vehicle']['model']!='carter', 'Carter payload requires separate calibration')
                current['vehicle']['load'] = profile['load']
            expanded.append(current)
        base = expanded
    if 'algorithms' in data:
        algorithms = data['algorithms']
        require(set(algorithms)=={'planners','controllers'}, 'expected planners and controllers')
        planners,controllers = algorithms['planners'],algorithms['controllers']
        require(isinstance(planners,list) and isinstance(controllers,list) and planners and controllers
                and set(planners)<=PLANNER_PACKAGES.keys() and set(controllers)<=CONTROLLER_PACKAGES.keys(),
                'unknown planners/controllers')
        expanded = []
        for variant,p,c in product(base,planners,controllers):
            require('navigation' not in variant, 'choose algorithms or individual navigation')
            if c=='rpp' and variant['vehicle']['model'] not in ('differential','carter'):
                continue
            if c=='nmpc' and variant['vehicle']['model'] != 'dual_steer':
                continue
            expanded.append(dict(variant,id=variant['id']+'__'+p+'_'+c,navigation=dict(planner=p,controller=c)))
        base = expanded
    base = entries(base)
    if 'only' in data:
        chosen = data['only']
        require(isinstance(chosen,list) and chosen and set(chosen)<={v['id'] for v in base},
                'only must list existing variant IDs')
        base = [v for v in base if v['id'] in chosen]
    return base


SENSOR_MOUNTS = ('low_front', 'low_rear', 'roof_lidar', 'front_camera', 'rear_camera', 'side_cameras')
SENSOR_FLAGS = SENSOR_MOUNTS + ('record_rgb', 'record_depth', 'scan_record')


def sensor_layouts(current):
    """Compare physical layouts once, even when only recording options differ."""
    require(isinstance(current, dict) and current.keys() <= set(SENSOR_FLAGS)
            and all(type(v) is bool for v in current.values()), '传感器布局需要有效的安装和记录开关')
    baseline = dict.fromkeys(SENSOR_FLAGS, False)
    pair = dict(baseline, low_front=True, low_rear=True)
    layouts = [('基线 · 无建模传感器', baseline), ('前后低位双扫描器', pair)]
    for i, (label, flags) in enumerate(layouts):
        if all(flags[k] == current.get(k, False) for k in SENSOR_MOUNTS):
            layouts[i] = (label + '（当前布局）', {**flags, **current})
            break
    else:
        layouts.append(('当前草稿布局', {**baseline, **current}))
    return layouts


def comparison_grid(model, size, planner, controller, plan, *, original=None, fixed=False, limit=96, tuning_values=None, slow=False):
    """Generate bounded dimension and algorithm combinations independently of any UI."""
    sweep = plan.get('sweep')
    sensors = plan.get('sensor_layouts')
    if sensors is not None:
        require(model in MODELS and not fixed, '传感器布局对比仅支持自研底盘')
        require(not plan['all'] and not plan['nav'] and not sweep and not plan.get('secondary')
                and all(lo == hi == 0 for lo, hi, _ in plan['axes']), '传感器布局对比须固定底盘、尺寸与导航参数')
    if sweep:
        require(not plan['all'] and not plan['nav'] and not plan.get('loads') and
                all(lo == hi == 0 for lo, hi, _ in plan['axes']), '单参数试验须固定车型、尺寸、载荷和算法')
        axes = [sweep] + ([plan['secondary']] if plan.get('secondary') else [])
        keys = {axis['key'] for axis in axes}
        require(len(keys) == len(axes), '两个扫描参数必须不同')
        adaptive = bool(keys & {'rpp_time_s','rpp_min_m','rpp_max_m'})
        require(not adaptive or 'rpp_lookahead_m' not in keys, '固定距离与自适应前视不能同时扫描')
        allowed = sweep_keys(planner, controller)
        caps = {'vx_samples': 15, 'yaw_samples': 13, 'batch_size': 512} if slow else {}
        for axis in axes:
            key, values = axis['key'], axis['values']
            require(key in allowed, '扫描参数与当前控制器不兼容')
            require(2 <= len(values) <= 16 and len(set(values)) == len(values), '请提供 2–16 个不同的扫描值')
            if key in caps:
                require(max(values) <= caps[key], f'低实时率模式下 {key} 上限为 {caps[key]}')
        rows = []
        for pair in product(*(axis['values'] for axis in axes)):
            if len(rows) >= limit:
                return dict(count_exceeded=True, rows=[])
            options = dict(tuning_values or {})
            options.update({axis['key']: value for axis,value in zip(axes,pair, strict=True)})
            if adaptive:
                options.pop('rpp_lookahead_m', None)
            tuning({'nav_tuning': options})
            rows.append(dict(model=model, planner=planner, controller=controller, size=size,
                             loaded=None, nav_tuning=options))
        return dict(count_exceeded=len(rows)>limit, rows=rows if len(rows)<=limit else [])
    dimensions = []
    for lo,hi,step in plan['axes']:
        require(0 <= hi-lo <= 5000 and step >= 1,'请核对上下限和步长')
        dimensions.append([lo+i*step for i in range(1+int((hi-lo)/step))])
    require(len(dimensions)==len(size)==3,'需要长宽高三个扫描范围')
    loads = [False,True] if plan.get('loads') and model!='original' and not fixed else [None]
    rows = []
    names = (plan.get('models') or list(MODELS)) if plan['all'] and not fixed else [model]
    require(len(names)==len(set(names)) and (names==[model] or set(names)<=MODELS.keys()),'车型选择无效')
    for name in names:
        actual = original if name=='original' else name
        require(actual in MODELS or actual=='carter','未知车型')
        data = {'variants':[dict(id='candidate',vehicle=dict(model=actual))]}
        if plan['nav']:
            data['algorithms'] = dict(planners=plan.get('planners') or list(DEFAULT_PLANNERS),
                                      controllers=plan.get('controllers') or list(CONTROLLER_PACKAGES))
        algorithms = choices(data,list)
        offsets = [[0]]*3 if fixed or name=='original' else dimensions
        for length,width,height,variant,loaded in product(*offsets,algorithms,loads):
            if len(rows)>=limit:
                return dict(count_exceeded=True,rows=[])
            nav = variant.get('navigation',dict(planner=planner,controller=controller))
            if nav['controller']=='rpp' and actual not in ('differential','carter'):
                continue
            if nav['controller']=='nmpc' and actual != 'dual_steer':
                continue
            rows.append(dict(model=name,**nav,loaded=loaded,size=[a+b for a,b in zip(size,(length,width,height), strict=True)]))
    require(rows,'未找到兼容组合，全向底盘请选择 DWB 或 MPPI')
    if sensors is not None:
        layouts = sensor_layouts(sensors)
        if len(rows) * len(layouts) > limit:
            return dict(count_exceeded=True, rows=[])
        rows = [dict(row, sensor_label=label, sensor_values=flags)
                for row in rows for label, flags in layouts]
    return dict(count_exceeded=False,rows=rows)


def capacity_cases(stations, available, minimum, maximum, cycles):
    """Compare the same ordered workload on prefixes of a staged fleet."""
    require(2 <= minimum < maximum <= min(9,available), '请选择至少两种车队规模，且不能超过已布置的车辆数')
    require(maximum <= len(stations) <= 24, '每台车至少分配一个工位，请增加工位或降低车辆数上限')
    require(len(stations)==len(set(stations)), '工位编号重复')
    require(1<=cycles<=10, '循环次数应为 1 至 10')
    return [dict(count=n, routes=[dict(ids=stations[i::n], cycles=cycles, return_home=True)
                                  for i in range(n)]) for n in range(minimum,maximum+1)]


def coverage(rows):
    """Group screen outcomes before assigning fresh IDs to shortlisted variants."""
    groups = {}
    for row in rows:
        g = groups.setdefault(row['variant'],dict(variant=row['variant'], passed=0,total=0, failures=[]))
        g['total']+=1
        if row.get('rejected'):
            g['failures'].append(dict(target=row['target'], reason=row['rejected']))
        else:
            g['passed']+=1
    return list(groups.values())
