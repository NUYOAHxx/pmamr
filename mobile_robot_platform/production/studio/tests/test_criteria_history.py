"""site29/30 historical audit. No ROS, project setup, temporary output or worker."""
from collections import Counter
import csv
import math
import unittest

from studio import criteria_history as h


def artifact(name):
    with (h.OUTPUT / (name + '.csv')).open(encoding='utf-8-sig', newline='') as fp:
        return list(csv.DictReader(fp))


class CriteriaTests(unittest.TestCase):
    def test_base_offset_and_wrapped_yaw(self):
        pose = (1, 2, math.pi/2)
        self.assertEqual(h.center('differential', pose), (1., 1.88, math.pi/2))
        self.assertEqual(h.center('dual_steer', pose), pose)
        mm, angle = h.error((0, .003, math.radians(-179)), (0, 0, math.radians(179)))
        self.assertEqual(mm, 3)
        self.assertAlmostEqual(angle, 2)

    def test_checker_reserve_and_readback_tamper(self):
        ck = dict(plugin='nav2_controller::StoppedGoalChecker', stateful=False,
                  xy_goal_tolerance=.014, yaw_goal_tolerance=.05,
                  trans_stopped_velocity=.03, rot_stopped_velocity=.05)
        observed = {'controller_server.goal_checker.' + k:v for k, v in ck.items()}
        t = dict(checker=ck, navigation_readback=dict(status='matched', observed=observed),
                 tuning=dict(goal_xy_m=.05, path_xy_reserve_m=.036,
                             goal_yaw_rad=.08, path_yaw_reserve_rad=.03))
        limits = h.bands(t)
        self.assertEqual((limits['check_mm'], limits['nav_mm']), (14, 50))
        self.assertAlmostEqual(limits['check_deg'], 2.86478897565)
        self.assertAlmostEqual(limits['nav_deg'], 4.58366236105)
        observed['controller_server.goal_checker.xy_goal_tolerance'] = .05
        with self.assertRaisesRegex(ValueError, '读回'):
            h.bands(t)

    def test_no_rounding_at_boundary(self):
        self.assertEqual(h.outside((.005, -.01), .005, .01), '')
        self.assertEqual(h.outside((.005000000001, -.010000000001), .005, .01), 'DY')
        self.assertEqual(h.outside((.006, .0099), h.LIMIT_MM, h.LIMIT_DEG), '')

    def test_joint_hold_requires_actual_clock_and_lateral_stop(self):
        def frame(t):
            return [t, 1, 1, 1] + [0]*10
        frames = [frame(t) for t in (0, .25, .5)]
        self.assertEqual(h.joint_hold(frames), .5)
        frames[-1][0] = .499998432
        self.assertLess(h.joint_hold(frames), h.HOLD_S)
        frames[1][13] = .000001
        self.assertEqual(h.joint_hold(frames), 0)
        self.assertEqual(h.joint_hold([frame(0), frame(.250001)]), 0)
        self.assertIsNone(h.joint_hold([]))

    def test_precision_requires_stationary_tail_and_original_destination(self):
        pose = [.000006, 0, 0]
        fine = dict(start_base=[0]*3, samples=[pose], final_base=pose,
                    center_error_m=.000006, yaw_error_rad=0, corrected=True,
                    hold_samples=[[i, *pose, 0, 0, 0] for i in range(31)],
                    hold_s=.5, passed=True, failure=None)
        t = dict(precision=fine, model='mecanum', destination=[0]*3, samples=[[0]*4])
        self.assertEqual(h.final_check(t)['final_ok'], 1)
        t['destination'][0] = .08
        with self.assertRaisesRegex(ValueError, '原目标'):
            h.final_check(t)
        t['destination'][0] = 0
        fine['hold_samples'][14][4] = .001
        with self.assertRaisesRegex(ValueError, '停稳帧'):
            h.final_check(t)

    def test_reject_untrusted_path_and_bad_digest(self):
        with self.assertRaises(ValueError):
            h.raw(29, '../unrelated')
        with self.assertRaisesRegex(ValueError, '历史证据不符'):
            h.load(h.DOCS/'site30/frozen.json', '0'*64)


class HistoryEvidence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.all_rows = {site:artifact(f'rows{site}') for site in h.ROOTS}
        cls.lookup = {(r['table'], int(r['row'])): r for a in cls.all_rows.values() for r in a}
        cls.actions = {(r['table'], int(r['row'])):r for r in artifact('actions')}

    def test_coverage_including_multiline_logs_and_projections(self):
        inputs = artifact('inputs')
        self.assertEqual(len(inputs), 20)
        self.assertEqual(sum(int(r['records']) for r in inputs), 3317)
        for site in h.ROOTS:
            rows = self.all_rows[site] + artifact(f'refs{site}')
            expected = Counter()
            for r in inputs:
                if int(r['site']) != site:
                    continue
                file = h.DOCS/f'site{site}'/(r['table']+'.csv')
                self.assertEqual(h.digest(file), r['sha256'])
                expected.update((r['table'], str(t['row']), t['line']) for t in h.records(file))
            self.assertEqual(Counter((r['table'], r['row'], r['line']) for r in rows), expected)
        self.assertEqual(self.lookup['matrix', 59]['line'], '59-67')
        self.assertEqual(self.lookup['matrix', 392]['line'], '486')
        for path in h.OUTPUT.iterdir():
            self.assertLess(path.stat().st_size, 500*1024)

    def test_native_return_vs_navigation_on_both_frames(self):
        self.assertEqual(len(self.actions), 756)
        bad = {k for k,r in self.actions.items() if r['nav'] == '0'}
        self.assertEqual(Counter(k[0] for k in bad), dict(matrix=11, retries=4, tours=3, routes=4, heartbeat=2))
        self.assertEqual(bad, {k for k,r in self.actions.items() if r['return_delta'] or r['stop_delta']})
        self.assertEqual(sum(bool(r['checker_delta']) for r in self.actions.values()), 5)
        for k, a, b in [(('matrix', 4), 'Y', ''), (('matrix', 171), '', 'Y'),
                        (('matrix', 92), 'D', 'D'), (('routes', 159), 'Y', 'Y')]:
            r = self.actions[k]
            self.assertEqual((r['return_delta'], r['stop_delta']), (a, b))
            self.assertEqual(self.lookup[k]['metric'], '导航末帧')
        self.assertAlmostEqual(float(self.actions['routes', 159]['end_mm']), 9.401475376)
        self.assertAlmostEqual(float(self.lookup['routes', 159]['center_mm']), 74.394265218)

    def test_yaw_four_degree_and_five_micron_examples(self):
        used = [r for r in self.lookup.values() if r['yaw4']]
        self.assertEqual(Counter((r['outcome'], r['handoff']) for r in used),
                         {('通过','0'):256, ('通过','1'):19, ('失败','0'):10})
        self.assertEqual({k for k,r in self.lookup.items() if r['yaw4'] and r['outcome']=='失败'},
                         {('matrix', i) for i in (92,115,120,171,264,392)} |
                         {('retries',15), ('heartbeat',16), ('routes',159), ('routes',371)})
        narrow = [r for r in self.lookup.values() if r['check_mm']=='0.005']
        self.assertEqual((len(narrow), sum(r['outcome']=='通过' for r in narrow)), (142,108))
        contrast = [r for r in narrow if r['final_ok']=='1' and float(r['center_mm']) > .005]
        self.assertEqual(len(contrast), 12)
        self.assertEqual(sum(r['corrected']=='0' for r in contrast), 7)
        self.assertTrue(all(float(r['end_mm']) <= .005 < float(r['center_mm']) <= .01 for r in contrast))
        self.assertEqual(self.lookup['routes',348]['entry_mm'], '80')

    def test_missing_evidence_and_retests_preserved(self):
        old = {r['row']:r for r in self.all_rows[29] if r['table']=='matrix'}
        for name, stages in [('heartbeat', {'心跳'}), ('retries', {'心跳', '缺轨迹'})]:
            linked = [r['link'].split('#')[1] for (t,_),r in self.lookup.items() if t==name]
            self.assertCountEqual(linked, [n for n,r in old.items() if r['stage'] in stages])
        logs = [r for r in old.values() if r['raw'].endswith('.log')]
        self.assertEqual(len(logs), 5)
        self.assertEqual(sum(bool(r['log_ms']) for r in logs), 3)
        self.assertTrue(all(not any(r[k] for k in ('criterion','center_mm','gap_ms','action')) for r in logs))
        self.assertEqual(self.lookup['heartbeat',4]['link'], '29/matrix#285')
        self.assertGreater(float(self.lookup['heartbeat',4]['previous_ms']), 4156)
        self.assertLess(float(self.lookup['heartbeat',4]['gap_ms']), 31)

    def test_fleet_joint_clock_release_and_parking(self):
        fleet = [r for r in self.lookup.values() if r['table']=='fleet']
        self.assertEqual(sum(r['role']=='驻车' for r in fleet),17)
        self.assertEqual(sum('共同停稳不足' in r['marks'] for r in fleet),22)
        self.assertEqual(sum('共同停稳不足' in r['marks'] for r in artifact('patrol')),8)
        for k in (2,4):
            r = self.lookup['traffic/nav2', k]
            self.assertEqual((r['hold_s'], r['outcome'], r['release_s']), ('0.5','失败',''))
            self.assertLess(float(r['joint_s']), .5)
        self.assertEqual(self.lookup['traffic/nav2', 6]['nav'], '1')
        self.assertFalse(self.lookup['traffic/nav2', 6]['final_ok'])
        self.assertLess(float(self.lookup['traffic/nav2',8]['release_s']),
                        float(self.lookup['traffic/nav2',9]['grant_s']))
        self.assertTrue(all(float(r['joint_s'])>=.5 for r in self.all_rows[30]
                            if r['group']=='joint' and r['role']=='到站'))

    def test_rates_and_departure_do_not_promote_success(self):
        rates = {(r['table'], r['split']):r for r in artifact('rates') if r['split'] in ('全部','原48批')}
        fields = ('rows','attempts','action','nav','strict_nav','handoff','precision','passed')
        for k, expected in [(('matrix','全部'), (392,392,226,215,71,48,263,263)),
                            (('routes','原48批'), (384,285,215,211,11,52,263,261)),
                            (('tours','全部'), (512,264,163,160,14,50,210,210))]:
            self.assertEqual(tuple(int(rates[k][f]) for f in fields), expected)
        for i in (356,383):
            r = self.lookup['routes',i]
            self.assertEqual((r['final_ok'], r['outcome'], r['stage']), ('1','失败','退站前规划'))

    @unittest.skipUnless(all(p.is_dir() for p in h.ROOTS.values()), '需要两批本机原始证据')
    def test_complete_raw_rebuild_in_memory(self):
        report = h.build()
        self.assertEqual(set(report), {p.name for p in h.OUTPUT.glob('*.csv')})
        for name, data in report.items():
            self.assertTrue(data == (h.OUTPUT/name).read_bytes(), name)


if __name__ == '__main__':
    unittest.main()
