"""Read-only local inventory. Never starts Kit, ROS, a network probe or a mission."""
import hashlib
import importlib.util
import json
import os
import platform
import shutil
from dataclasses import asdict
from pathlib import Path

from core.config import ROOT, load_manifest
from .geometry import check_geometry


def inventory():
    modules = {name:importlib.util.find_spec(name) is not None
               for name in ('isaacsim','rclpy','nav2_msgs','pxr')}
    data = dict(scope='local_inventory_only', system=platform.system(), cpu=platform.machine(),
                modules=modules, ros2_cli=bool(shutil.which('ros2')), ros_distro=os.getenv('ROS_DISTRO'),
                formal_trials=0, formal_status='not_run', formal_loader_supported=False,
                candidates=[], fixtures=[], sha256={})
    for path in sorted((ROOT/'config').rglob('*.json')):
        if path.is_symlink() or not path.resolve().is_relative_to(ROOT):
            raise ValueError('unsafe config path')
        obj=json.loads(path.read_text())
        if not isinstance(obj,dict) or 'schema_version' not in obj:
            continue
        name=str(path.relative_to(ROOT))
        if obj.get('dataset')!='fixture':
            data['candidates'].append(name)
            continue
        cfg=load_manifest(name)
        size=check_geometry(cfg.vehicle)
        entry=dict(manifest=name,drive=cfg.vehicle.drive,envelope_m=size,
                   map_cells=[cfg.scene.width,cfg.scene.height],
                   fixture_start_base=asdict(cfg.mission.start.base_pose),
                   fixture_goals=[dict(id=g.id,base=asdict(g.base_pose),center=asdict(g.center_pose))
                                  for g in cfg.mission.goals],usd_check='skipped_no_pxr')
        for f in [path,cfg.scene.usd,cfg.scene.map_yaml,cfg.scene.map_pgm,
                  *(ROOT/obj[k] for k in ('scene','mission','vehicle','profile','limits'))]:
            data['sha256'][str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
        if modules['pxr']:
            from pxr import Usd, UsdGeom, UsdPhysics
            from .vehicle_usd import build_stage, BASE
            scene=Usd.Stage.Open(str(cfg.scene.usd))
            stage=build_stage(cfg.vehicle)
            box=UsdPhysics.CollisionAPI(stage.GetPrimAtPath(BASE+'/center/envelope'))
            if (scene.GetCompositionErrors() or stage.GetCompositionErrors()
                    or UsdGeom.GetStageMetersPerUnit(scene)!=1 or UsdGeom.GetStageUpAxis(scene)!='Z'
                    or not box or not box.GetCollisionEnabledAttr().Get()):
                raise ValueError('fixture USD check failed: '+name)
            entry['usd_check']='fixture_scene_and_vehicle_opened_separately'
        data['fixtures'].append(entry)
    return data


if __name__ == '__main__':
    print(json.dumps(inventory(),indent=2,ensure_ascii=False))
