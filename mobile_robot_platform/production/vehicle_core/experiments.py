"""Expand measured vehicle specifications, payloads and compatible Nav2 pairs."""
from copy import deepcopy
from itertools import product
from vehicle_core.course import require
from vehicle_core.model import MODELS
from vehicle_core.nav_config import CONTROLLER_PACKAGES, PLANNER_PACKAGES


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
                    for v,a in zip((l,w,h),ranges)), 'refined size outside scan range')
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
            expanded.append(dict(variant,id=variant['id']+'__'+p+'_'+c,navigation=dict(planner=p,controller=c)))
        base = expanded
    base = entries(base)
    if 'only' in data:
        chosen = data['only']
        require(isinstance(chosen,list) and chosen and set(chosen)<={v['id'] for v in base},
                'only must list existing variant IDs')
        base = [v for v in base if v['id'] in chosen]
    return base
