"""Map-space layout checks and project-specific navigation restrictions."""
from math import ceil, floor, hypot
from itertools import combinations
from vehicle_core.course import require, vector, load_grid, map_assets
from vehicle_core.model import Pose, load_model
from vehicle_core.traffic import overlap
from vehicle_core.workbench import target_center


def restrictions(grid, areas):
    result = []
    ox,oy = grid.origin[:2]
    r = grid.resolution
    for bounds in areas:
        x,y,u,v = vector(list(bounds),4,'keepout')
        require(ox<=x<u<=ox+grid.width*r+1e-7 and oy<=y<v<=oy+grid.height*r+1e-7,
                '禁行区必须有面积且在地图范围内')
        result.append((max(0,floor((x-ox)/r)),max(0,floor((y-oy)/r)),
                       min(grid.width,ceil((u-ox)/r)),min(grid.height,ceil((v-oy)/r))))
    return result


def masked_cells(grid,areas):
    cells = bytearray(grid.data)
    w,h = grid.width,grid.height
    for x,y,u,v in restrictions(grid,areas):
        for j in range(y,v):
            cells[j*w+x:j*w+u] = bytes([101])*(u-x)
    return cells


def apply_keepouts(raw, base, folder, areas):
    """Never modify site maps. Nav2 and trial verification use identical trinary cells."""
    files = map_assets(raw,base)
    grid = load_grid(files['map_yaml'],files.get('map_image') or files['map_pgm'])
    cells = masked_cells(grid,areas)
    w,h = grid.width,grid.height
    raw.update(site_yaml=str(files['map_yaml']),site_image=str(files.get('map_image') or files['map_pgm']))
    folder.mkdir(parents=True,exist_ok=True)
    pgm,yaml = folder/'restricted.pgm',folder/'restricted.yaml'
    pixels = cells.translate(bytes.maketrans(bytes([0,1,101]),bytes([128,255,0])))
    with pgm.open('xb') as out:
        out.write(f'P5\n{w} {h}\n255\n'.encode())
        for j in reversed(range(h)):
            out.write(pixels[j*w:j*w+w])
    yaml.write_text(f'image: {pgm.name}\nmode: trinary\nresolution: {grid.resolution}\norigin: {grid.origin}\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    raw.pop('map_pgm',None)
    raw.update(map_source='site',map_yaml=str(yaml.resolve()),map_image=str(pgm.resolve()),keepouts=areas)


def keepout_hit(model, base, areas, margin=0.):
    box = model.envelope_pose(base)
    for i,(x,y,u,v) in enumerate(areas,1):
        if overlap(box,(Pose((x+u)/2,(y+v)/2,0),(u-x)/2,(v-y)/2),margin):
            return i
    return None


def inspect(grid, vehicles, stations, areas, gaps, bays=()):
    """Check actual oriented envelopes, including payload offsets, at all planned stops."""
    indices = restrictions(grid,areas)
    r = grid.resolution
    blocked = [(Pose(grid.origin[0]+(x+u)*r/2,grid.origin[1]+(y+v)*r/2,0),(u-x)*r/2,(v-y)*r/2)
               for x,y,u,v in indices]
    rows, starts, ends = [], [], []
    for job in vehicles:
        m = load_model(job['vehicle'])
        start = list(job['start'])
        notes = []
        def check(p,label,issues):
            pose = Pose(*p)
            box = m.envelope_pose(m.base(pose))
            if not grid.footprint_free(pose,m,gaps['static']):
                issues.append(label+' · 设备、未知区域或地图边界净距不足')
            if any(overlap(box,z,gaps['static']) for z in blocked):
                issues.append(label+' · 与禁行区冲突')
            return box
        starts.append(check(start,'起点',notes))
        for number, bay in enumerate(bays,1):
            check(bay, f'退让位 {number}', notes)
        centers = {s['id']:target_center(m,s) for s in stations}
        route = job.get('route')
        points = []
        if route:
            for key in route['ids']:
                if key not in centers:
                    notes.append('缺少工位 '+key)
                else:
                    points.append([key,centers[key]])
            if route.get('return_home'):
                points.append(['返回起点',start])
        elif job.get('reset') and centers:
            points = list(centers.items())
        else:
            points = [['目标',job['goal']]]
        previous = start
        end = starts[-1]
        for label,p in points:
            end = check(p,label,notes)
            if hypot(p[0]-previous[0],p[1]-previous[1])<=.2:
                notes.append(label+' · 相邻目标间距须大于 0.2 m')
            previous = start if job.get('reset') else p
        if route and route['cycles']>1 and points and hypot(previous[0]-points[0][1][0],previous[1]-points[0][1][1])<=.2:
            notes.append('跨圈目标重叠，请设置返回起点或增加工位')
        ends.append(end)
        # Unassigned stations are design feedback only. They do not block other routes.
        unused = {}
        assigned = {key for key, _ in points}
        for key, pose in centers.items():
            if key not in assigned:
                problems = []
                check(pose, key, problems)
                if problems:
                    unused[key] = problems
        rows.append(dict(centers=centers,points=points,notes=notes,unused=unused))
    for label,boxes in [('起点',starts),('最终停车位',ends)]:
        for i,j in combinations(range(len(rows)),2):
            if overlap(boxes[i],boxes[j],max(.03,gaps['vehicle'])):
                for a,b in ((i,j),(j,i)):
                    rows[a]['notes'].append(f'{label}与车 {b+1} 净距不足')
    return rows
