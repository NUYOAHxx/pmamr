"""Read-only observer data. Keep image payloads off the actuation socket."""
from struct import Struct
from vehicle_core.course import read_json, require

HEADER = Struct('<QII')


def publish_preview(folder, stamp, array):
    # Bounded RGB preview, original evidence retains native resolution.
    step = max(1,(array.shape[1]+639)//640,(array.shape[0]+359)//360)
    pixels = array[::step,::step,:3]
    h,w = pixels.shape[:2]
    draft = folder/'preview.tmp'
    draft.write_bytes(HEADER.pack(stamp,w,h)+pixels.tobytes())
    draft.replace(folder/'preview.rgb')


def preview(folder,after):
    path = folder/'native'/'preview.rgb'
    if not path.is_file():
        return None
    with path.open('rb') as stream:
        stamp,w,h = HEADER.unpack(stream.read(HEADER.size))
        if stamp <= after:
            return None
        require(0<w<=640 and 0<h<=360,'invalid preview dimensions')
        data = stream.read(w*h*3+1)
        require(len(data)==w*h*3,'truncated preview')
        return stamp,w,h,data


def targets(folder,case):
    if 'comparison' not in case.settings or not (folder.parent/'batch.json').is_file():
        return [('Goal',case.goal,'active')]
    from vehicle_core.batch import roster
    from vehicle_core.model import Pose
    comp = case.settings['comparison']
    result = []
    for row in roster(folder.parent):
        if ('rejected' in row or row['variant']!=comp['variant']
                or row.get('repeat',1)!=comp['repeat']):
            continue
        path = folder.parent/row['run']
        pose = Pose(*read_json(path/'case.json')['goal_center_map'])
        status = 'active' if folder==path else 'pending'
        if (path/'evaluated.json').exists():
            status = read_json(path/'evaluated.json')['status']
        result.append((row['target'],pose,status))
    return result
