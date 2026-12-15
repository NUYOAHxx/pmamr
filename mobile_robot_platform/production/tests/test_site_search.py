from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from test_production import Files,ROOT
from vehicle_core.course import read_json,write_json,verify_run
from vehicle_core.batch import prepare_batch
from evaluation.comparison import standings
from evaluation.selection import classify
from evaluation.replay import viewer


class SiteSearch(Files):
    def setUp(self):
        super().setUp()
        tmp = TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name)
        self.settings.update(map_source='site',clearance_m=dict(static=.1,vehicle=.05),
                             start_center_map=[-.8,0.,0.])
        self.settings['coverage']['machine_roots'] = ['/World/Wall']
        write_json(self.course,self.settings)
        self.config = self.work/'site.json'
        self.spec = read_json(ROOT/'configs/site-scan.example.json')
        self.spec.pop('refine_mm')
        self.spec.update(course=self.course.name)
        self.spec['scan'].update(models=['differential'],length_mm=[810,810,1],width_mm=[510,510,1])
        self.spec['site_search']['base_vehicles']['differential']['overrides'] = dict(forward=.46)
        self.spec['targets'][0].update(machine_root='/World/Wall',station_map=[1.4,0.,0.])
        write_json(self.config,self.spec)

    def test_refinement_reuses_site_assets_and_preserves_limits(self):
        self.spec['scan']['length_mm'] = [810,830,20]
        self.spec['refine_mm'] = 10
        write_json(self.config,self.spec)
        progress = []
        prepare_batch(self.config,self.out/'c',screen=True,progress=lambda *x:progress.append(x))
        self.assertEqual(progress[-1],(2,2,'report'))
        fine = self.out/'c/refine.json'
        rows = prepare_batch(fine,self.out/'fine',screen=True)
        self.assertEqual({round(row['body_length_mm']) for row in rows},{810,820,830})
        self.assertFalse((self.out/'fine/refine.json').exists())
        prepare_batch(self.out/'fine/finalists.json',self.out/'tested')
        self.assertEqual(verify_run(self.out/'tested/r00001').model.forward,.46)
        self.settings['low_rtf']=True
        write_json(self.course,self.settings)
        with self.assertRaisesRegex(ValueError,'coarse scan'):
            prepare_batch(fine,self.out/'changed',screen=True)

    def test_parked_vehicle_blocks_only_one_direction(self):
        from vehicle_core.slot import search,departure,entry
        from vehicle_core.model import Pose, MODEL
        from unittest.mock import Mock
        grid = Mock()
        grid.footprint_free.return_value = True
        goal = Pose(0,0,0)
        start = Pose(-2,0,0)
        left = search(grid,MODEL,goal,.25,.1,start,.2)
        _,end = departure(MODEL,entry(goal,.25),left['turn_rad'])
        box = MODEL.envelope_pose(MODEL.base(end))
        right = search(grid,MODEL,goal,.25,.1,start,.2,[box],.05)
        self.assertEqual(left['turn_rad'],-right['turn_rad'])
        with self.assertRaisesRegex(ValueError,'parked'):
            search(grid,MODEL,goal,.25,.1,start,.2,[box],.05,'left')

    def test_site_only_and_stale_shortlist(self):
        with self.assertRaisesRegex(ValueError,'not screened'):
            prepare_batch(self.config,self.out/'unsafe')
        rows = prepare_batch(self.config,self.out/'s',screen=True)
        self.assertTrue(rows[0].get('screened'),rows)
        path = self.out/'s/finalists.json'
        self.assertEqual(read_json(path)['only'],['differential_810x510x650'])
        prepare_batch(path,self.out/'runs')
        case = verify_run(self.out/'runs/r00001')
        self.assertEqual(case.model.forward,.46)
        self.assertEqual(case.settings['comparison']['target']['machine_root'],'/World/Wall')
        self.assertTrue(case.turn)
        self.assertIn('runPick',(self.out/'s/results.html').read_text())
        self.settings['low_rtf']=True
        write_json(self.course,self.settings)
        with self.assertRaisesRegex(ValueError,'inputs changed'):
            prepare_batch(path,self.out/'old')
        self.assertFalse((self.out/'old').exists())

    def test_initialize_preserves_site_models_and_center_only_mode(self):
        from vehicle_core.site_search import initialize
        file = self.work/'points.json'
        vehicle = dict(model='mecanum',overrides=dict(forward=.37))
        write_json(file,dict(course=self.course.name,targets=[dict(id='t1',goal_center_map=[.7,.2,0])],
                             variants=[dict(id='sample',vehicle=vehicle)]))
        dest = self.out/'new.json'
        spec = initialize(self.course,file,dest)
        self.assertNotIn('adaptive_entry',spec)
        self.assertEqual(spec['site_search']['base_vehicles'],{'mecanum':vehicle})
        with self.assertRaises(FileExistsError):
            initialize(self.course,file,dest)
        spec['scan'].update(length_mm=[810,810,1],width_mm=[510,510,1])
        write_json(dest,spec)
        prepare_batch(dest,self.out/'coarse',screen=True)
        prepare_batch(self.out/'coarse/finalists.json',self.out/'run')
        self.assertEqual(verify_run(self.out/'run/r00001').model.forward,.37)

    def test_external_target_list_and_changed_targets(self):
        file = self.work/'targets.json'
        write_json(file,dict(targets=self.spec.pop('targets')))
        write_json(self.config,dict(self.spec,targets_file=file.name))
        prepare_batch(self.config,self.out/'s',screen=True)
        shortlist = self.out/'s/finalists.json'
        prepare_batch(shortlist,self.out/'runs')
        write_json(file,dict(targets=[]))
        with self.assertRaisesRegex(ValueError,'inputs changed'):
            prepare_batch(shortlist,self.out/'obsolete')

    def test_no_example_or_missing_calibration(self):
        for course,reason in [(str(ROOT/'scenes/FAB/course.json'),'bundled FAB'),(self.course.name,'base vehicle')]:
            self.spec['site_search']['base_vehicles']={}
            write_json(self.config,dict(self.spec,course=course))
            with self.assertRaisesRegex(ValueError,reason):
                prepare_batch(self.config,self.out/'x',screen=True)


class Review(TestCase):
    def test_partial_targets_excluded_and_boundary_not_composed(self):
        a = dict(model='mecanum',variant='a',target='p1',status='screened',body_length_mm=800,
                 body_width_mm=600,height_mm=650)
        b = dict(a,variant='b',body_length_mm=900,body_width_mm=510)
        rows = [a,b,dict(a,target='p2'),dict(b,target='p2'),dict(a,variant='missing',body_width_mm=900)]
        result = standings(rows)
        self.assertEqual({r['variant'] for r in result['screen_frontier']},{'a','b'})
        self.assertEqual(result['maxima'][0]['variant'],'a')
        self.assertEqual(len(result['station_maxima']),2)
        self.assertFalse(result['ranking'])

    def test_failure_labels_and_replay_escaping(self):
        self.assertEqual(classify(dict(status='failed',blocked={'kind':'fine_braking_static'})),'braking')
        self.assertEqual(classify(dict(status='failed',failed_phase='turn')),'rotation')
        self.assertEqual(classify(dict(status='rejected',reason='blocked relative sweep: no turn')),'turn')
        with TemporaryDirectory() as tmp:
            html = viewer(Path(tmp),[dict(run='r1',variant='</script>',status='failed')],
                          {'x':[dict(run='r1',frames=[[0,0,0,'insert',0]])]})
        self.assertEqual(html.count('</script>'),1)
