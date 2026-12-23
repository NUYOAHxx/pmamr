"""Compare two configured Jazzy captures without requiring ROS on the host."""
import argparse
import json
import re
from pathlib import Path


def index(data):
    if data['schema'] != 1:
        raise ValueError('Unsupported Nav2 catalog schema')
    rows = {}
    for row in data['records']:
        nav = row['navigation']
        key = '/'.join((row['model'], nav['planner'], nav['controller']))
        if key in rows:
            raise ValueError('Duplicate profile: '+key)
        rows[key] = row
    return rows


def normalized(value):
    if isinstance(value, list):
        return [normalized(item) for item in value]
    if isinstance(value, str):
        return re.sub(r'(^|/)probe_[a-f0-9]{10}/', r'\1{ns}/', value)
    return value


def compare(before, after):
    left, right = index(before), index(after)
    changes = {}
    for key in sorted(left.keys() & right.keys()):
        a, b = left[key], right[key]
        old, new = a['parameters'], b['parameters']
        delta = {}
        for name in sorted(old.keys() & new.keys()):
            fields = {}
            for field in ('type', 'read_only', 'value'):
                x, y = normalized(old[name][field]), normalized(new[name][field])
                if x != y:
                    fields[field] = [x, y]
            if fields:
                delta[name] = fields
        if delta or old.keys() != new.keys() or a['versions'] != b['versions']:
            changes[key] = dict(versions=[a['versions'], b['versions']], added=sorted(new.keys()-old.keys()),
                                removed=sorted(old.keys()-new.keys()), changed=delta)
    return dict(environments=[{k: d[k] for k in ('ros', 'architecture', 'overrides')} for d in (before, after)],
                added=sorted(right.keys()-left.keys()), removed=sorted(left.keys()-right.keys()), changes=changes)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before', type=Path)
    parser.add_argument('after', type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(json.loads(args.before.read_text()), json.loads(args.after.read_text())),
                     ensure_ascii=False, indent=2))
