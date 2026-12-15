"""Offline traffic geometry from a site occupancy grid. No edits to the source map."""
import argparse
from hashlib import sha256
from html import escape
from math import atan2, cos, hypot, sin, pi
from pathlib import Path

from vehicle_core.course import load_grid, map_assets, read_json, require, write_json, write_text
from vehicle_core.model import Pose, load_model
from vehicle_core.traffic import overlap, zone_box, validate_zones


def _sections(grid,axis,limit):
    """Scan cross sections bounded by known obstacles, never by unknown pixels."""
    w,h = (grid.width,grid.height) if not axis else (grid.height,grid.width)
    for i in range(w):
        line = grid.data[i::grid.width] if not axis else grid.data[i*w:(i+1)*w]
        start = None
        spans = []
        for j,value in enumerate(line):
            if value==1:
                if start is None and j and line[j-1]==101:
                    start = j
            elif start is not None:
                if value==101 and j-start<=limit:
                    spans.append((start,j))
                start = None
        yield spans


def _tracks(grid,axis,limit):
    active = []
    for i,spans in enumerate(_sections(grid,axis,limit)):
        new = []
        for lo,hi in spans:
            for j,track in enumerate(active):
                _,a,b = track[-1]
                if max(abs(lo-a),abs(hi-b))<=2 and min(b,hi)-max(a,lo)>.6*max(b-a,hi-lo):
                    new.append(active.pop(j))
                    break
            else:
                new.append([])
            new[-1].append((i,lo,hi))
        yield from active
        active = new
    yield from active


def detect(grid,models,gaps):
    require(models,'no vehicles for traffic analysis')
    res = grid.resolution
    widths = sorted(m.envelope[3]-m.envelope[1] for m in models)
    longest = max(m.envelope[2]-m.envelope[0] for m in models)
    single = widths[0]+2*gaps['static']
    passing = sum((widths*2 if len(widths)==1 else widths)[-2:])+2*gaps['static']+gaps['vehicle']
    lanes = []
    for axis in (0,1):
        for track in _tracks(grid,axis,1.5*passing/res+2):
            n = len(track)
            if n<3 or n*res<.7*longest:
                continue
            middle = (n-1)/2
            centers = [(a+b)/2 for _,a,b in track]
            avg = sum(centers)/n
            slope = sum((i-middle)*(v-avg) for i,v in enumerate(centers))/(n*(n*n-1)/12)
            if abs(slope)>(1.02 if axis==0 else .98):
                continue
            scale = hypot(1,slope)
            widths_m = [(b-a)*res/scale for _,a,b in track]
            width = min(widths_m)
            length = n*res*scale
            if not single<=width<passing or length<max(longest,1.2*width):
                continue
            deviation = max(abs(v-avg-slope*(i-middle)) for i,v in enumerate(centers))*res/scale
            if deviation>max(.12*width,1.5*res):
                continue
            x,y = (track[0][0]+n/2)*res,avg*res
            if axis:
                x,y = y,x
            x,y = x+grid.origin[0],y+grid.origin[1]
            heading = atan2(1,slope) if axis else atan2(slope,1)
            a,b = length/2,max(widths_m)/2+deviation
            if any(abs(cos(heading-p.yaw))>.95 and hypot(x-p.x,y-p.y)<min(a,old)*.5
                   for p,old,_ in lanes):
                continue
            lanes.append((Pose(x,y,heading),a,b))
    zones = {}
    mouths = []
    for i,(p,a,b) in enumerate(lanes):
        zones[f'auto_lane_{i+1}'] = dict(kind='lane_x',heading_rad=p.yaw,
            bounds=[p.x-a,p.y-b,p.x+a,p.y+b])
        for sign in (-1,1):
            mouths.append((p.compose(Pose(sign*a,0,0)),p.yaw,b,i))
    # Two perpendicular corridor mouths meeting in free space form a junction.
    for i,(p,t,b,k) in enumerate(mouths):
        for q,u,d,l in mouths[i+1:]:
            if k==l or abs(cos(t-u))>.35 or hypot(p.x-q.x,p.y-q.y)>1.6*(b+d):
                continue
            step = ((q.x-p.x)*sin(u)-(q.y-p.y)*cos(u))/sin(u-t)
            x,y = p.x+step*cos(t),p.y+step*sin(t)
            r = max(b,d)
            if abs(step)>2*r or hypot(x-q.x,y-q.y)>2*r or grid.at(*grid.coordinates(x,y))!=0:
                continue
            if any(z['kind']=='junction' and overlap(zone_box(z),(Pose(x,y,0),r,r)) for z in zones.values()):
                continue
            zones[f'auto_cross_{len(zones)+1}'] = dict(kind='junction',bounds=[x-r,y-r,x+r,y+r])
    return zones


def analyze(grid,models,gaps,manual):
    zones = dict(manual)
    validate_zones(zones,{})
    for name,z in detect(grid,list(models.values()),gaps).items():
        if any(overlap(zone_box(z),zone_box(m)) for m in zones.values()):
            continue
        candidate,index = name,2
        while candidate in zones:
            candidate = f'{name}_{index}'
            index += 1
        zones[candidate] = z
    validate_zones(zones,{})
    proposals = {}
    for name,m in models.items():
        poses = []
        for z in zones.values():
            if z['kind']=='junction':
                continue
            p,a,b = zone_box(z)
            if z['kind']=='lane_y':
                p,a,b = p.compose(Pose(0,0,pi/2)),b,a
            for end in (-1,1):
                for side in (-1,1):
                    goal = p.compose(Pose(end*(a+m.length/2+gaps['static']+.1),
                                          side*(b+m.width/2+gaps['vehicle']+.1),0))
                    box = m.envelope_pose(m.base(goal))
                    if (grid.footprint_free(goal,m,gaps['static']+.02)
                            and not any(overlap(box,zone_box(other),gaps['vehicle']) for other in zones.values())
                            and not any(hypot(goal.x-x,goal.y-y)<.35 for x,y,_ in poses)):
                        poses.append([goal.x,goal.y,goal.yaw])
        if poses:
            proposals[name] = poses
    return dict(zones=zones,suggested_pullouts=proposals,grid_sha256=sha256(grid.data).hexdigest())


def review(root,grid,analysis):
    write_json(root/'traffic.json',analysis)
    x,y = grid.origin[:2]
    r = grid.resolution
    draw = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {grid.width} {grid.height}">',
            '<rect width="100%" height="100%" fill="#dce4eb"/>',
            f'<g transform="translate(0 {grid.height}) scale(1 -1)">']
    import re
    for i in range(grid.height):
        for match in re.finditer(b'\x01+',grid.data[i*grid.width:(i+1)*grid.width]):
            draw.append(f'<rect x="{match.start()}" y="{i}" width="{len(match[0])}" height="1" fill="white"/>')
    for name,z in analysis['zones'].items():
        p,a,b = zone_box(z)
        corners = [p.compose(Pose(s*a,t*b,0)) for s,t in ((1,1),(-1,1),(-1,-1),(1,-1))]
        points = ' '.join(f'{(v.x-x)/r},{(v.y-y)/r}' for v in corners)
        color = '#f88a17' if z['kind']=='junction' else '#057fc0'
        draw.append(f'<polygon points="{points}" fill="{color}" fill-opacity=".45"><title>{escape(name)}</title></polygon>')
    for name,poses in analysis['suggested_pullouts'].items():
        for a,b,_ in poses:
            draw.append(f'<circle cx="{(a-x)/r}" cy="{(b-y)/r}" r="{.08/r}" fill="#009455"><title>{escape(name)}</title></circle>')
    write_text(root/'traffic.svg',''.join(draw)+'</g></svg>')


def preview(config,root):
    data = read_json(config)
    source = (config.parent/data['course']).resolve()
    common = read_json(source)
    files = map_assets(common,source.parent)
    grid = load_grid(files['map_yaml'],files.get('map_image',files.get('map_pgm')))
    rows = list(data['robots'].values()) if isinstance(data['robots'],dict) else data['robots']
    require(isinstance(rows,list) and rows and all(isinstance(row,dict) and
            isinstance(row.get('robot'),str) and 'vehicle' in row for row in rows),
            'fleet or mission config requires robots with robot and vehicle')
    models = {v['robot']:load_model(v['vehicle']) for v in rows}
    require(len(models)==len(rows),'duplicate robot')
    result = analyze(grid,models,common.get('clearance_m',dict(static=.01,vehicle=.01)),data.get('zones',{}))
    root.mkdir(mode=0o700)
    review(root,grid,result)
    return result


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--config',required=True,type=Path)
    cli.add_argument('--out',required=True,type=Path)
    args = cli.parse_args()
    print(len(preview(args.config,args.out)['zones']),'zones')
