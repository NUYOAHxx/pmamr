from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

from test_production import Files, ROOT
from vehicle_core.batch import append_entry, completion, drive_batch, next_trial, prepare_batch, report, retry, roster
from vehicle_core.clearance import chassis_probes, floor_matches
from vehicle_core.course import load_case, read_json, verify_run, write_json
from vehicle_core.model import MODEL, MODELS, Pose, load_model
from vehicle_core.workbench import dimensions, docking_check, sized_vehicle, target_center
from isaac_runtime.hosted import HostedBatch


class Floor(TestCase):
    def test_raised_floor_and_sill(self):
        self.assertTrue(floor_matches(1.01, 1., .01))
        self.assertFalse(floor_matches(1.012, 1., .01))
        self.assertFalse(floor_matches(.99, 1., .01))
        self.assertFalse(floor_matches(1.01, 1., 0.))
        boxes = []
        def overlap(point, half, angle):
            boxes.append((point[2]-half[2], point[2]+half[2]))
            self.assertAlmostEqual(angle, pi/2)
            return ['/World/Bracket'] if boxes[-1][0] <= 1.005 <= boxes[-1][1] else []
        result = chassis_probes(MODEL, Pose(0.,0.,pi/2), 1., .01, .02, overlap)
        self.assertEqual(result, ['/World/Bracket'])
        self.assertAlmostEqual(boxes[0][0], 1.01)
        self.assertAlmostEqual(boxes[0][1], 1.612)
        self.assertAlmostEqual(boxes[1][0], 1.)
        self.assertAlmostEqual(boxes[1][1], 1.01)

    def test_zero_trim_single_query(self):
        overlap = Mock(return_value=[])
        chassis_probes(MODEL, Pose(0,0,0), 0., 0., 0., overlap)
        overlap.assert_called_once()


class Workbench(TestCase):
    def test_interface_rotation_side_and_worst_window(self):
        from vehicle_core.workbench import interface_check, docking_check
        from math import pi
        rule = dict(source='test v1',offset_x_mm=420,offset_y_mm=0,normal_mm=2,tangent_mm=1,yaw_deg=1,gap_error_mm=.5)
        target = dict(side='front', machine_root='/Machine', gap_mm=100, interface=rule)
        evidence = interface_check(target, (0,0,pi), [(0,0,-pi+.005),(0,0,pi)])
        self.assertEqual(evidence['exceeded'], ['tangent_mm'])
        self.assertAlmostEqual(evidence['worst']['tangent_mm'],2.1,places=3)
        target['side']='left'
        self.assertEqual(interface_check(target,(0,0,pi/2),[(.0015,0,pi/2)])['status'],'passed')
        self.assertFalse(docking_check(target,dict(faces=dict(left=dict(machines=['/Machine'],machine_gap_mm=101))))['within_tolerance'])
        self.assertEqual(interface_check({},(0,0,0),[(0,0,0)])['status'],'unconfigured')
        rule['source']=' '
        with self.assertRaises(ValueError):
            interface_check(target,(0,0,0),[(0,0,0)])

    def test_station_interface_can_fail_an_otherwise_valid_stop(self):
        from unittest.mock import patch
        from evaluation.verify import verify_stop, SETTLED_SECONDS, NANO
        from pathlib import Path
        rule = dict(source='fixture',offset_x_mm=420,offset_y_mm=0,normal_mm=1,tangent_mm=.5,yaw_deg=.1,gap_error_mm=1)
        target = dict(side='front',machine_root='/M',gap_mm=100,station_map=[0,0,0])
        case = dict(comparison=dict(target=target),goal_center_map=[0,0,0],measurement_range_m=3)
        sample = dict(phase='settle', phase_stamp_ns=0,drive_vxyw=[0,0,0],steer_rad_s=[0],wheel_rad_s=[0])
        samples = [dict(sample,seq=1,stamp_ns=0),dict(sample,seq=2,stamp_ns=int(SETTLED_SECONDS*NANO)),
                   dict(sample,seq=3,phase='done',arrival_sha256='fixture')]
        trial = dict(settle_phase_ns=0,settled_seq=2,events=[dict(seq=1),dict(seq=3)])
        args = (Path('.'),samples,case,trial,None,{'colliders':{'obstacles':{}}},0,False,'arrival.json')
        arrival=dict(faces=dict(front=dict(machines=['/M'],machine_gap_mm=100)))
        with patch('evaluation.verify.center_in_map',return_value=(0,.001,0)), patch('evaluation.verify.digest',return_value='fixture'), \
             patch('evaluation.verify.read_json',return_value={}), patch('evaluation.verify.replay',return_value=arrival):
            self.assertTrue(verify_stop(*args)[0])
            target['interface']=rule
            result=verify_stop(*args)
            self.assertFalse(result[0])
            self.assertEqual(result[8]['interface']['exceeded'],['tangent_mm'])

    def test_linkage_and_dimensions(self):
        for name, base in MODELS.items():
            selection = {'model':name}
            model = load_model(sized_vehicle(selection, [1008,612,780]))
            self.assertAlmostEqual(model.center_x, base.center_x*1.2)
            self.assertAlmostEqual(model.wheels[0].y, base.wheels[0].y*1.2)
            self.assertEqual(model.wheels[0].radius, base.wheels[0].radius)
            self.assertEqual(load_model(sized_vehicle(selection, [972,612,780], False)).wheels, base.wheels)
            self.assertAlmostEqual(dimensions(model)['body_width_mm'], 612.)
        with self.assertRaises(ValueError):
            sized_vehicle({'model':'dual_steer'}, [90,90,450])

    def test_docking_reference_covers_actual_envelope(self):
        for base in MODELS.values():
            for side in ('front','left','right','rear'):
                target = dict(id='A', station_map=[1.,-1.,pi/2], side=side, gap_mm=100, machine_root='/A')
                goal = Pose(*target_center(base, target))
                mid,hx,hy = base.envelope_pose(base.base(goal))
                p = mid.inverse().compose(Pose(*target['station_map']))
                expected = dict(front=(hx+.1,0), rear=(-hx-.1,0), left=(0,hy+.1), right=(0,-hy-.1))
                self.assertAlmostEqual(p.x, expected[side][0])
                self.assertAlmostEqual(p.y, expected[side][1])

    def test_wrong_machine_fails_even_at_correct_distance(self):
        target = dict(side='left', machine_root='/A', gap_mm=100)
        for machine, gap, ok in [('/A',102.,True),('/A',104.,False),('/B',100.,False),('/A',None,False)]:
            result = docking_check(target, dict(faces=dict(left=dict(machines=[machine], machine_gap_mm=gap))))
            self.assertEqual(result['within_tolerance'], ok)


class Batch(Files):
    def setUp(self):
        super().setUp()
        short = TemporaryDirectory(dir='/tmp')
        self.addCleanup(short.cleanup)
        self.run_dir = Path(short.name)/'r'

    def finish_first(self, rows):
        folder = self.run_dir/'r00001'
        result = dict(status='passed', arrival={'seq':1},
                      case_sha256=read_json(folder/'manifest.json')['case_sha256'])
        write_json(folder/'isaac_result.json', dict(status='done'))
        write_json(folder/'evaluation.json', result)
        write_json(folder/'evaluated.json', completion(folder, rows[0]))

    def test_retry_keeps_prior_evidence_and_skips_finished(self):
        rows = self.build()
        self.finish_first(rows)
        destination = self.run_dir.parent/'new'
        with self.assertRaises(ValueError):
            retry(self.run_dir, destination)
        write_json(self.run_dir/'halt.json', dict(reason='interrupted'))
        pending = retry(self.run_dir, destination)
        self.assertEqual(len(pending), 5)
        self.assertEqual(pending[0]['previous_run'], 'r00002')
        self.assertEqual(pending[0]['manifest'], rows[1]['manifest'])
        self.assertFalse((destination/'r00001/evaluated.json').exists())
        folder = self.run_dir/'r00001'
        result = read_json(folder/'evaluation.json')
        write_json(folder/'evaluation.json', dict(result, status='failed'))
        with self.assertRaisesRegex(ValueError,'changed batch evaluation'):
            next_trial(self.run_dir, rows)

    def build(self):
        data = read_json(ROOT/'configs/batch.example.json')
        data['course'] = self.course.name
        data['targets'] = [dict(id='one', goal_center_map=[.65,.15,0.]),
                           dict(id='two', goal_center_map=[1.,-.25,.3]),
                           dict(id='blocked', goal_center_map=[5.,2.,0.])]
        path = self.work/'batch-input.json'
        write_json(path,data)
        return prepare_batch(path,self.run_dir)

    def test_invalid_floor(self):
        for trim in (-.001,.12,True):
            self.settings['floor_clearance_m'] = trim
            with self.assertRaises(ValueError):
                load_case(self.course,self.settings)

    def test_long_socket_fails_before_creating_folder(self):
        self.run_dir = self.run_dir.parent/('x'*100)
        with self.assertRaisesRegex(ValueError,'Unix socket'):
            self.build()
        self.assertFalse(self.run_dir.exists())

    def test_add_entries_without_overwriting_scene(self):
        config = self.work/'compare.json'
        append_entry(config,'variants',dict(vehicle={'model':'mecanum'}, dimensions_mm=[810,510,650], linked=True))
        target = dict(id='station_1', goal_center_map=[0,0,0])
        append_entry(config,'targets',target)
        with self.assertRaises(ValueError):
            append_entry(config,'targets',target)
        self.assertEqual(read_json(config)['targets'], [target])
        with self.assertRaises(ValueError):
            append_entry(self.course,'targets',target)

    def test_matrix_reports_rejections_and_checks_manifest(self):
        rows = self.build()
        self.assertEqual(len(rows), 9)
        self.assertEqual(sum('rejected' in row for row in rows), 3)
        self.assertEqual(verify_run(self.run_dir/'r00004').model.length, .95)
        self.assertTrue((self.run_dir/'results.csv').is_file())
        self.assertEqual(report(self.run_dir)[2]['status'], 'rejected')
        (self.run_dir/'r00001/manifest.json').write_text('{}')
        with self.assertRaises(ValueError):
            roster(self.run_dir)

    def test_report_needs_batch_confirmation_and_preserves_sim_failure(self):
        self.build()
        write_json(self.run_dir/'r00001/evaluation.json', dict(status='passed'))
        write_json(self.run_dir/'r00002/isaac_result.json', dict(status='failed', fault='collision', collision_count=1))
        rows = report(self.run_dir)
        self.assertEqual(rows[0]['status'], 'incomplete')
        self.assertEqual(rows[1]['reason'], 'collision')
        self.assertEqual(rows[1]['collision_count'], 1)

    def test_container_orders_launch_and_stops_on_bad_evidence(self):
        rows = self.build()
        folder = self.run_dir/'r00001'
        write_json(folder/'isaac_result.json', dict(status='done'))
        passed = dict(status='passed', arrival={'seq':1}, case_sha256=read_json(folder/'manifest.json')['case_sha256'])
        with patch('vehicle_core.batch.wait_for'), patch('vehicle_core.batch.subprocess.run') as launch, \
                patch('evaluation.verify.evaluate', side_effect=[passed,
                                                                  dict(status='invalid')]):
            launch.return_value.returncode = 0
            with self.assertRaisesRegex(ValueError,'safely'):
                drive_batch(self.run_dir,'false')
            self.assertEqual(launch.call_count, 2)
            self.assertEqual(next_trial(self.run_dir, rows).name, 'r00002')

    def test_fullkit_waits_for_evidence_then_arms_next(self):
        rows = self.build()
        host = Mock()
        with patch('isaac_runtime.hosted.HostedRun') as runner:
            session = HostedBatch(host,self.run_dir)
            session.start_next()
            runner.return_value.closed = True
            runner.return_value.fault = None
            session.update()
            session.poll_at = 0
            session.update()
            self.assertEqual(runner.call_count,1)
            self.finish_first(rows)
            session.poll_at = 0
            runner.return_value.closed = False
            session.update()
            self.assertEqual(runner.call_count,2)
            self.assertEqual(session.folder.name,'r00002')
            session.close('cancelled')
            self.assertTrue((self.run_dir/'halt.json').exists())
