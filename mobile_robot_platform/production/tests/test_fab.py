import csv
from contextlib import ExitStack
from importlib.util import find_spec
import json
from math import pi, radians
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless

from test_production import ROOT
from vehicle_core.batch import prepare_batch, completion, retry
from vehicle_core.casters import layout as casters
from vehicle_core.course import read_json, write_json, digest, load_case
from vehicle_core.design import parts_for
from vehicle_core.fab import build, DEFAULT, layout, CELL
from vehicle_core.model import MODEL, MODELS, Pose, load_model, recorded_model
from vehicle_core.recorder import FrameLog
from vehicle_core.workbench import sized_vehicle, target_center

FAB = ROOT/'scenes/FAB'


def solid_guard(case):
    """Independent analytic check against FAB boxes and round ends at each integration tick."""
    from math import hypot
    from vehicle_core.traffic import overlap
    boxes = [(Pose(b.x/1000,b.y/1000,radians(b.yaw)),b.w/2000,b.h/2000,b.round_tip)
             for b in layout(read_json(DEFAULT))[2]]
    def check(base, travel, phase):
        pose,hx,hy = case.model.envelope_pose(base)
        hx += .10+travel
        hy += .10+travel
        inv = pose.inverse()
        for center,a,b,rounded in boxes:
            if abs(center.x-pose.x)+abs(center.y-pose.y)>2*(a+b+hx+hy):
                continue
            if rounded:
                p = inv.compose(center)
                hit = hypot(max(0,abs(p.x)-hx),max(0,abs(p.y)-hy)) <= a
            else:
                hit = overlap((pose,hx,hy),(center,a,b))
            if hit:
                raise AssertionError((phase,pose,center))
    return check


class Axles(TestCase):
    def test_front_drive_and_rotated_registration(self):
        self.assertEqual([round((w.x-MODEL.center_x)*1000) for w in MODEL.wheels],[120,120])
        self.assertEqual([round(x*1000) for x in MODEL.envelope],[-525,-255,285,255])
        self.assertEqual(len(casters(MODEL)),4)
        origin = MODEL.base(Pose(1,2,pi/2))
        self.assertAlmostEqual(origin.y,2.12)
        self.assertAlmostEqual(MODEL.center(origin).y,2)
        self.assertEqual(len(casters(MODELS['dual_steer'])),2)
        self.assertEqual([w.name for w in MODELS['dual_steer'].wheels],['FrontLeft','RearRight'])
        self.assertEqual([w.roller_hand for w in MODELS['mecanum'].wheels],[-1,1,1,-1])
        self.assertEqual([w.yaw for w in MODELS['orthogonal_omni'].wheels],[-pi/4,pi/4,pi/4,-pi/4])

    def test_recorded_rear_drive_keeps_old_offset_only_for_replay(self):
        old = load_model(dict(model='differential',overrides=dict(center_x=.12)))
        case = dict(vehicle=dict(model='differential'),vehicle_model=old.snapshot())
        self.assertEqual(recorded_model(case),old)
        self.assertEqual(load_model(case['vehicle']),MODEL)
        case['vehicle_model']['length'] = 1.
        with self.assertRaises(ValueError):
            recorded_model(case)

    def test_direct_overrides_cannot_bypass_mount_checks(self):
        for x in (.5,.02):
            with self.assertRaisesRegex(ValueError,'outside body|overlap'):
                load_model(dict(model='mecanum',overrides=dict(wheels=dict(
                    FrontLeft=dict(x=x),RearLeft=dict(x=-x)))))

    def test_all_size_candidates_have_complete_assemblies(self):
        for row in read_json(FAB/'sizes.json')['variants']:
            m = load_model(sized_vehicle(row['vehicle'],row['dimensions_mm']))
            self.assertTrue(parts_for(m),row['id'])


@skipUnless(find_spec('PIL'),'FAB PNG needs Pillow')
class Fabrication(TestCase):
    def test_rebuild_and_map_agree_with_every_solid(self):
        with TemporaryDirectory() as tmp:
            dest = Path(tmp)/'FAB'
            cfg = read_json(DEFAULT)
            build(cfg,dest)
            with self.assertRaises(FileExistsError):
                build(cfg,dest)
            case = load_case(dest/'course.json')
            self.assertEqual(case.grid.data,load_case(FAB/'course.json').grid.data)
            for f in dest.iterdir():
                if f.suffix!='.png':
                    self.assertEqual(f.read_bytes(),(FAB/f.name).read_bytes(),f.name)
            w,h,boxes,targets = layout(cfg)
            self.assertEqual(len(targets),12)
            self.assertEqual(len(boxes)+1,len(case.settings['coverage']['overlap_probes']))
            self.assertEqual((w,h),(case.grid.width*CELL,case.grid.height*CELL))
            self.assertEqual(targets,read_json(FAB/'faces.json')['targets'])
            patterns = []
            for i in range(3):
                parts = [b for b in boxes if b.group==f'NXP{i+1:02d}']
                self.assertEqual([b.yaw for b in parts if b.name.startswith('Claw')],[-60,0,60])
                patterns.append([(b.name,round(b.x-parts[0].x,6),b.y,b.w,b.h,b.yaw) for b in parts])
                for b in parts:
                    self.assertEqual(case.grid.at(*case.grid.coordinates(b.x/1000,b.y/1000)),100)
            self.assertEqual(patterns,[patterns[0]]*3)
            for i,t in enumerate(targets):
                x,y,yaw = target_center(MODEL,t)
                self.assertAlmostEqual(abs(yaw),radians([120,0,60,180][i%4]))
                self.assertTrue(case.grid.footprint_free(Pose(x,y,yaw),MODEL,.01))
                claw = next(b for b in boxes if '/FAB/'+b.group+'/'+b.name==t['machine_root'])
                local = Pose(claw.x/1000,claw.y/1000,radians(claw.yaw)).inverse()
                for side in (-1,1):
                    front = Pose(x,y,yaw).compose(Pose(MODEL.length/2,side*MODEL.width/2,0))
                    corner = local.compose(front)
                    self.assertAlmostEqual(abs(corner.x)-claw.w/2000,.12)
                    self.assertLess(abs(corner.y),claw.h/2000)

    def test_rod_screened_using_wheel_envelope(self):
        with (FAB/'fit.csv').open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows),144)
        steer = next(r for r in rows if r['variant'].startswith('dual_steer_810'))
        self.assertLess(float(steer['opposite_wall_mm']),float(rows[0]['opposite_wall_mm']))
        self.assertAlmostEqual(float(rows[0]['staging_opposite_mm']),114.90,places=2)
        narrow = layout(dict(read_json(DEFAULT),opening_deg=50))[3][0]
        self.assertAlmostEqual(narrow['station_map'][2],radians(130))

    def test_adaptive_entries_and_exit_motion_all_chassis(self):
        from test_slot import replay_bay
        from vehicle_core.course import verify_run
        with TemporaryDirectory(dir='/tmp') as temp:
            root = Path(temp)
            data = read_json(FAB/'sizes.json')
            data.update(course=str(FAB/'course.json'),targets=data['targets'][:1],
                        variants=data['variants'][::3])
            write_json(root/'test.json',data)
            rows = prepare_batch(root/'test.json',root/'batch')
            self.assertEqual(len(rows),4)
            for row in rows:
                self.assertNotIn('rejected',row)
                case = verify_run(root/'batch'/row['run'])
                self.assertEqual(case.settings['clearance_m']['static'],.10)
                self.assertEqual(bool(case.entry_lateral),case.model.holonomic)
                self.assertEqual(abs(case.turn),pi/2)
                if not case.model.holonomic:
                    self.assertLess(case.entry_distance,.25)
                result = replay_bay(case,solid_guard(case))
                self.assertTrue(result['exit_passed'] and result['turn_passed'] and result['depart_passed'])
                case.settings['comparison']['entry_plan']['turn_rad'] *= -1
                with self.assertRaisesRegex(ValueError,'frozen entry plan'):
                    load_case(FAB/'course.json',case.settings)

    def test_retry_failed_preserves_old_records(self):
        with TemporaryDirectory(dir='/tmp') as temp:
            root = Path(temp)/'a'
            rows = prepare_batch(FAB/'six.json',root)
            self.assertEqual(len(rows),6)
            for i,row in enumerate(rows):
                folder = root/row['run']
                (folder/'raw_gt.jsonl').write_text('sample')
                write_json(folder/'isaac_result.json',dict(status='done'))
                write_json(folder/'evaluation.json',dict(status='failed' if i==2 else 'passed',
                    case_sha256=digest(folder/'case.json'),raw_sha256=digest(folder/'raw_gt.jsonl'),arrival={'seq':1}))
                write_json(folder/'evaluated.json',completion(folder,row))
            with self.assertRaisesRegex(ValueError,'ineligible'):
                retry(root,Path(temp)/'wrong',failed_only=True,selected=['r00001'])
            self.assertFalse((Path(temp)/'wrong').exists())
            pending = retry(root,Path(temp)/'b',failed_only=True,selected=['r00003'])
            self.assertEqual([p['previous_run'] for p in pending],['r00003'])
            self.assertEqual(pending[0]['target'],'P03A')
            self.assertTrue((root/'r00003/evaluated.json').exists())
            self.assertFalse((Path(temp)/'b/r00001/evaluated.json').exists())


class Recorder(TestCase):
    def test_flush_in_order_and_surface_writer_failure(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'frames'
            with ExitStack() as stack:
                log = FrameLog(stack,path,True)
                for n in range(100):
                    log.append(dict(seq=n))
            self.assertEqual([json.loads(s)['seq'] for s in path.read_text().splitlines()],list(range(100)))
            with self.assertRaises(ValueError), ExitStack() as stack:
                log = FrameLog(stack,Path(tmp)/'bad',True)
                log.append(dict(seq=float('nan')))
