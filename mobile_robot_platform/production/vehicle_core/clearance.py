"""First static contact along each body axis, using audited PhysX overlap queries."""
from vehicle_core.course import require, under
from vehicle_core.model import Pose, raw_pose

DIRECTIONS = {'front': (1, 0), 'left': (0, 1), 'right': (0, -1), 'rear': (-1, 0)}
RESOLUTION_M = .0001


def floor_matches(top, floor, trim):
    return -.002000001 <= top-floor <= max(.002, trim) + 1e-9


def chassis_probes(model, base, floor, trim, margin, overlap):
    """Keep the top fixed. The separate sill band still detects non-floor geometry."""
    center, hx, hy = model.envelope_pose(base)
    bottom = floor + model.bottom_z
    top = bottom + model.envelope_height
    split = min(top, max(bottom, floor + trim)) if trim else bottom
    hits = set()
    for lo, hi in ((split, top), (bottom, split)):
        if hi > lo:
            hits.update(overlap((center.x, center.y, (lo+hi)/2),
                                (hx+margin, hy+margin, (hi-lo)/2), center.yaw))
    return sorted(hits)


def validate_machines(coverage, obstacles):
    known = {path for paths in obstacles.values() for path in paths}
    for root in coverage.get('machine_roots', []):
        require(any(under(path, root) for path in known), f'machine has no audited collider: {root}')
    return known


def measure(settings, model, sample, obstacles, query):
    """Use nested boxes so a thin protrusion cannot fall between sampled rays."""
    coverage = settings['coverage']
    known = validate_machines(coverage, obstacles)
    machines = coverage.get('machine_roots', [])
    center, hx, hy = model.envelope_pose(raw_pose(sample))
    hz = model.envelope_height / 2
    z = settings['floor_z_m'] + model.bottom_z + hz
    limit = settings['measurement_range_m']
    margin = settings['clearance_m']['static']

    def probe(dx, dy, distance, padding=0.):
        mid = center.compose(Pose(dx*distance/2, dy*distance/2, 0.))
        half = (hx+abs(dx)*distance/2+padding, hy+abs(dy)*distance/2+padding, hz)
        hits = query((mid.x, mid.y, z), half, center.yaw)
        require(isinstance(hits, list) and all(isinstance(p, str) and p in known for p in hits),
                'unknown or invalid static collider in clearance probe')
        return hits

    contact = probe(0, 0, 0.)
    padded = probe(0, 0, 0., margin) if margin else contact
    result = dict(seq=sample['seq'], stamp_ns=sample['stamp_ns'], range_mm=limit*1000,
                  resolution_mm=RESOLUTION_M*1000, static_margin_mm=margin*1000,
                  envelope_overlap=bool(contact), contact_paths=contact, margin_hits=padded,
                  machine_filter=bool(machines), faces={})
    if contact:
        return result

    for face, (dx, dy) in DIRECTIONS.items():
        hits = probe(dx, dy, limit)
        details = dict(gap_mm=None, machine_gap_mm=None, paths=[], machines=[])
        result['faces'][face] = details
        if not hits:
            details['status'] = 'no_hit_in_range'
            continue
        low, high = 0., limit
        while high - low > RESOLUTION_M:
            mid = (low+high)/2
            observed = probe(dx, dy, mid)
            if observed:
                high, hits = mid, observed
            else:
                low = mid
        roots = sorted(root for root in machines if any(under(path, root) for path in hits))
        mixed = roots and any(not any(under(path, root) for root in roots) for path in hits)
        details.update(gap_mm=round(low*1000, 4), paths=hits, machines=roots,
                       status='ambiguous' if mixed else 'machine' if roots else
                       'other_static' if machines else 'unclassified_static')
        if roots and not mixed:
            details['machine_gap_mm'] = details['gap_mm']
    return result


def capture(settings, model, sample, obstacles, overlap):
    probes = []

    def record(xyz, half, yaw):
        hits = overlap(xyz, half, yaw)
        probes.append([list(xyz), list(half), yaw, hits])
        return hits

    report = measure(settings, model, sample, obstacles, record)
    return {'report': report, 'probes': probes}


def replay(settings, model, sample, obstacles, record):
    require(isinstance(record, dict) and isinstance(record['probes'], list), 'invalid arrival record')
    probes = iter(record['probes'])

    def read(xyz, half, yaw):
        row = next(probes, None)
        require(isinstance(row, list) and len(row) == 4 and
                all(isinstance(v, list) and len(v) == 3 for v in row[:2]) and
                all(abs(a-b) <= 1e-10 for a,b in zip((*xyz, *half, yaw), (*row[0], *row[1], row[2]), strict=True)),
                'missing or inconsistent envelope probe')
        return row[3]

    report = measure(settings, model, sample, obstacles, read)
    require(not list(probes) and report == record['report'], 'arrival clearance evidence mismatch')
    require(not report['envelope_overlap'] and not report['margin_hits'], 'unsafe final envelope')
    return report


def arrival_label(report):
    def value(face):
        item = report['faces'][face]
        if item['gap_mm'] is None:
            return '--'
        kind = 'M' if item['status'] == 'machine' else 'S'
        return f"{kind}{item['gap_mm']:.1f}"
    return '  '.join(f'{label}:{value(key)}' for label, key in zip('FLRB', DIRECTIONS, strict=True)) + ' mm'
