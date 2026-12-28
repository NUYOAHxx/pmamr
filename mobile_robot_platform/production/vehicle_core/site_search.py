"""Bind an offline size sweep to local, reviewed site assets and source models."""
from hashlib import sha256
from pathlib import Path
import json

from vehicle_core.course import asset, digest, map_assets, read_json, require
from vehicle_core.model import load_model, MODELS

EXAMPLE = Path(__file__).resolve().parents[1]/'scenes/FAB'


def search_hash(data):
    inputs = {k:v for k,v in data.items() if k not in ('course','site_signature')}
    return sha256(json.dumps(inputs,sort_keys=True,allow_nan=False).encode()).hexdigest()


def bind(config, data, source, common, screen):
    site = data['site_search']
    require(isinstance(site,dict) and set(site)=={'base_vehicles'} and 'scan' in data
            and 'variants' not in data, 'site search requires scan and base_vehicles')
    require(common.get('mode')=='production' and common.get('map_source')=='site'
            and 'comparison' not in common, 'use an editable production site course')
    require(common.get('clearance_m',{}).get('static',0)>=.10,
            'set clearance_m.static to at least 0.10 m in the site course')
    paths = dict(course=source,usd=asset(source.parent,common['usd'],('.usd','.usda','.usdc')),
                 **map_assets(common,source.parent))
    if 'height_profile' in common:
        paths['height_profile'] = asset(source.parent,common['height_profile'],('.json',))
    require(not any(EXAMPLE in p.parents for p in paths.values()),'use site assets, not the bundled FAB example')
    if 'targets_file' in data:
        require('targets' not in data,'choose targets or targets_file')
        path = asset(config.parent,data.pop('targets_file'),('.json',))
        paths['targets_file'] = path
        data['site_target_source'] = str(path)
        external = read_json(path)
        require(EXAMPLE not in path.parents and 'targets' in external and
                ('course' not in external or (path.parent/external['course']).resolve()==source),
                'target list belongs to another course')
        data['targets'] = external['targets']
    elif 'site_target_source' in data:
        require(not screen,'use targets_file for the original search')
        paths['targets_file'] = asset(config.parent,data['site_target_source'],('.json',))
    models = site['base_vehicles']
    require(isinstance(models,dict) and set(data['scan']['models'])<=models.keys()<=MODELS.keys(),
            'provide a site base vehicle for each scanned chassis')
    for name in data['scan']['models']:
        spec = models[name]
        require(spec.get('model')==name and load_model(spec).name==name,'site chassis name mismatch')
    require(data.get('targets'),'supply surveyed site targets')
    if 'targets_file' in paths:
        require(read_json(paths['targets_file'])['targets']==data['targets'],'site inputs changed: target list')
    if 'refine_mm' in data and screen:
        from vehicle_core.experiments import axis
        require(type(data['refine_mm']) is int and data['refine_mm']>0,'refine_mm must be a positive integer')
        ranges = [axis(data['scan'][k]) for k in ('length_mm','width_mm','height_mm')]
        if len(ranges[2])!=1 or not any(len(a)>1 and a.step>data['refine_mm'] for a in ranges[:2]):
            data.pop('refine_mm')
        elif any(k in data for k in ('variants','only','loads','algorithms')):
            raise ValueError('refine_mm needs a plain scan without load or algorithm combinations')
    if data.get('adaptive_entry'):
        require(all(t.get('side')=='front' and t.get('machine_root') and 'station_map' in t
                    for t in data['targets']), 'adaptive search needs front-facing surveyed station_map targets')
    hashes = {p:digest(p) for p in paths.values()}
    signature = {name:hashes[p] for name,p in paths.items()}
    if 'parent_site' in data:
        require(data['parent_site']==signature,'site changed after coarse scan, repeat coarse scan')
    signature['search'] = search_hash(data)
    if screen:
        require('site_signature' not in data, 'screen the original site scan, not its shortlist')
        data['site_signature'] = signature
    else:
        require(data.get('site_signature')==signature,
                'site inputs changed or not screened. Screen again and prepare finalists.json')
    return hashes


def shortlist(data, winners):
    """Bind a new selection to its exact scan settings including selected IDs."""
    result = dict(data,only=winners)
    if 'site_signature' in data:
        result['site_signature'] = dict(data['site_signature'],search=search_hash(result))
    return result


def refine(data, frontier, step):
    """Rescan neighborhoods of the non-dominated length/width pairs, at fixed height."""
    from vehicle_core.experiments import axis
    require(type(step) is int and step>0,'refinement step must be positive integer mm')
    require('scan' in data and not any(k in data for k in ('variants','only','loads','algorithms')),
            'refine a plain size scan before adding algorithm and load matrices')
    scan = data['scan']
    require(len(axis(scan['height_mm']))==1,'refine one measured height at a time')
    require(frontier,'no common candidate, expand the coarse scan toward smaller sizes')
    axes = [scan[k] for k in ('length_mm','width_mm')]
    require(any(hi>lo and step<stride for lo,hi,stride in axes),'choose a smaller refinement step')
    points = set()
    for row in frontier:
        neighborhoods = []
        for key,(low,high,stride) in zip(('length_mm','width_mm'),axes, strict=True):
            middle = round(row[key])
            lo,hi = max(low,middle-stride),min(high,middle+stride)
            neighborhoods.append(set(range(lo,hi+1,step))|{middle,hi})
        for length in neighborhoods[0]:
            for width in neighborhoods[1]:
                points.add((row['model'],length,width,scan['height_mm'][0]))
    return dict(data,refined_sizes=sorted(points))


def initialize(course, targets, output):
    """Create an editable search next to local inputs, without copying assets."""
    from os.path import relpath
    course, targets = course.resolve(strict=True),targets.resolve(strict=True)
    base = output.parent.resolve(strict=True)
    common, batch = read_json(course), read_json(targets)
    require(common.get('map_source')=='site' and common.get('mode')=='production',
            'choose a production site course')
    require(EXAMPLE not in course.parents and EXAMPLE not in targets.parents,'use local site inputs')
    require(batch.get('targets') and ('course' not in batch or
            (targets.parent/batch['course']).resolve()==course),'check target list and course')
    spec = read_json(Path(__file__).resolve().parents[1]/'configs/site-scan.example.json')
    spec.pop('targets')
    spec.update(course=relpath(course,base),targets_file=relpath(targets,base))
    models = {}
    for item in batch.get('variants',[]):
        vehicle = item['vehicle']
        name = vehicle['model']
        if name in MODELS:
            require(name not in models or models[name]==vehicle,'multiple different calibrations for '+name)
            models[name] = vehicle
    if not models:
        vehicle = common.get('vehicle',{})
        if vehicle.get('model') in MODELS:
            models[vehicle['model']] = vehicle
    require(models,'provide at least one calibrated parameterized site model')
    spec['site_search']['base_vehicles'] = models
    spec['scan']['models'] = list(models)
    if any(t.get('side')!='front' or 'station_map' not in t for t in batch['targets']):
        require(all('goal_center_map' in t for t in batch['targets']),
                'split front stations and center goals into separate comparisons')
        del spec['adaptive_entry'], spec['entry_distance_m']
    with output.open('x',encoding='utf8') as stream:
        json.dump(spec,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')
    return spec


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ('course','targets','out'):
        parser.add_argument('--'+flag,type=Path,required=True)
    args = parser.parse_args()
    spec = initialize(args.course,args.targets,args.out)
    print(args.out, spec['scan']['models'], 'station approach' if spec.get('adaptive_entry') else 'center goals only')
