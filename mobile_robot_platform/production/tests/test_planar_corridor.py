import unittest
from dataclasses import dataclass

from tools.planar_corridor import assess, barrier, check_ends, check_maneuver, eligible, restricted, verify
from vehicle_core.course import Grid
from vehicle_core.model import MODELS


@dataclass
class Field:
    map: Grid
    margin: float = .1
    model = MODELS['mecanum']

    def pose_free(self, pose):
        return self.map.footprint_free(self.model.center(pose), self.model, self.margin)


def route(*vertices):
    result = []
    for (a, b), (c, d) in zip(vertices, vertices[1:]):
        for i in range(80):
            result.append([a+(c-a)*i/80, b+(d-b)*i/80])
    return result + [list(vertices[-1])]


class PreplannedBend(unittest.TestCase):
    def setUp(self):
        cells = bytearray([1]) * (400*240)
        cells[130*400+200] = 101
        self.field = Field(Grid(400, 240, .025, [-5., -3., 0.], bytes(cells)))
        self.start, self.goal = [-3., 0., 0.], [3., 0., 0.]
        self.initial = route((-3., 0.), (3., 0.))
        self.alternate = route((-3., 0.), (-2., -1.5), (2., -1.5), (3., 0.))

    def test_align_to_first_chord_never_changes_exit_or_steering_chassis(self):
        from math import pi
        from tools.planar_corridor import align_to_route, launch_turn
        packet = dict(continuous=True, precision_stop=True, entry=dict(strategy='normal'),
                      settings=dict(clearance_m=dict(static=.1), nav_tuning=dict(hybrid_forward=1),
                                    navigation=dict(planner='navfn', controller='dwb')))
        a, b = [-3., -1., pi/2], [3., -1., 0.]
        path = route(a[:2], b[:2])
        alignment = align_to_route(self.field, packet, a, path)
        self.assertAlmostEqual(alignment['turn'], -pi/2)
        plan = dict(start=[*a[:2], 0.], goal=b, path=path,
                    corridor=dict(version=1, rerouted=False, alignment=alignment))
        verify(self.field, plan, packet)
        for bad in ([a[0]+.001, a[1], 0.], a):
            with self.assertRaises(ValueError):
                verify(self.field, dict(plan, start=bad), packet)
        self.field.model = MODELS['dual_steer']
        self.assertIsNone(align_to_route(self.field, packet, a, path))
        self.field.model = MODELS['orthogonal_omni']
        self.assertIsNone(launch_turn(self.field, packet, a, b))
        packet['settings']['navigation'].update(planner='smac', controller='graceful')
        self.assertAlmostEqual(launch_turn(self.field, packet, a, b), -pi/2)
        self.assertIsNone(launch_turn(self.field, packet, [0.,0.,pi/2], b))
        self.assertIsNone(launch_turn(self.field, dict(packet, members=[{}]), a, b))

    def test_lattice_heading_needs_nearest_bin_and_clear_pivot(self):
        from math import cos, sin
        from tools.planar_matrix import lattice_heading, verify_path_endpoint
        packet = dict(continuous=True, precision_stop=True, entry=dict(strategy='normal'),
                      settings=dict(nav_tuning={}, navigation=dict(planner='lattice', controller='mppi')))
        self.field.goal = goal = [-3., 0., .12]
        endpoint = [-3.,0.,0.,1.]
        correction = lattice_heading(self.field, packet, endpoint)
        self.assertEqual(correction['control_yaw_rad'], goal[2])
        trace = dict(model='mecanum', planner='lattice', controller='mppi', entry=packet['entry'],
                     goal=goal, planner_path=[[-3.1,0.,0.,1.],endpoint], control_endpoint=goal,
                     plan=[[-3.1,0.],goal[:2]], planner_endpoint_m=goal[:2],
                     planner_endpoint_yaw_rad=0., heading_correction=correction)
        verify_path_endpoint(trace)
        for bad in (dict(native_target_passed=True), dict(controller='graceful'),
                    dict(control_endpoint=[-3.,0.,0.]), dict(goal=[-2.99,0.,.12])):
            with self.assertRaises(ValueError):
                verify_path_endpoint(dict(trace, **bad))
        for bad in (dict(continuous=False), dict(station=True), dict(precision_stop=False)):
            self.assertIsNone(lattice_heading(self.field, dict(packet, **bad), endpoint))
        for bad in ([-2.999,0.,0.,1.], [-3.,0.,sin(.05),cos(.05)], [-3.,0.,1.,0.]):
            self.assertIsNone(lattice_heading(self.field, packet, bad))
        self.field.goal = [0.,0.,.12]
        self.assertIsNone(lattice_heading(self.field, packet, [0.,0.,0.,1.]))

    def test_block_only_the_conflict_and_verify_both_routes(self):
        i = assess(self.field, self.initial, self.start, self.goal)
        block = barrier(self.field, self.initial, i, self.start, self.goal)
        mask = restricted(self.field, block['avoid'])
        self.assertNotEqual(mask.map.data, self.field.map.data)
        self.assertEqual(self.field.map.data.count(101), 1)
        proof = dict(version=1, rerouted=True, original=self.initial, barrier=block,
                     candidate=self.alternate)
        plan = dict(start=self.start, goal=self.goal, corridor=proof, path=self.alternate)
        verify(self.field, plan)
        for changed in [dict(candidate=self.initial), dict(original=self.alternate),
                        dict(barrier={**block, 'conflict': i+1}), dict(version=0)]:
            with self.assertRaises(ValueError):
                verify(self.field, {**plan, 'corridor': {**proof, **changed}})
        with self.assertRaisesRegex(ValueError, '净距'):
            verify(self.field, dict(plan, path=self.initial, corridor=dict(proof, candidate=self.initial)))

    def test_cannot_skip_a_block_or_bridge_an_unmeasured_gap(self):
        with self.assertRaisesRegex(ValueError, '净距'):
            verify(self.field, dict(start=self.start, goal=self.goal, path=self.initial,
                                    corridor=dict(version=1, rerouted=False)))
        for bad in [self.initial[5:], self.initial[:-3], self.initial[:2]+self.initial[-2:],
                    self.initial[:3]+[[0., float('nan')]]+self.initial[4:]]:
            with self.assertRaises(ValueError):
                assess(self.field, bad, self.start, self.goal)

    def test_recheck_final_straight_even_without_a_subsequent_exit(self):
        gate = [-1., 0., 0.]
        packet = dict(entries=[dict(gate=gate, strategy='normal')], stops=[['x', [-.8, 0., 0.]]])
        plan = dict(next=dict(index=0, center=gate))
        check_maneuver(self.field, packet, plan)
        packet['stops'][0][1][0] = 1.
        with self.assertRaisesRegex(ValueError, '切入'):
            check_maneuver(self.field, packet, plan)

    def test_middle_sweep_alone_does_not_prove_gate_clearance(self):
        for start, goal in ((self.start, [0., 0., 0.]), ([0., 0., 0.], self.goal)):
            points = route(start[:2], goal[:2])
            self.assertIsNone(assess(self.field, points, start, goal))
            with self.assertRaisesRegex(ValueError, '起终点'):
                check_ends(self.field, points, start, goal)

    def test_bend_experiment_keeps_both_gates_and_replays_the_sweep(self):
        from tools.planar_corridor import center_bends
        a, b = [-3., -.25, 0.], [3., -.25, 0.]
        packet = dict(continuous=True, precision_stop=True, entry=dict(strategy='normal'),
                      entries=[dict(gate=b, strategy='normal')], stops=[['x', [3.2, -.25, 0.]]],
                      settings=dict(clearance_m=dict(static=.1), navigation=dict(planner='navfn', controller='dwb')))
        path = [p+[0.,1.] for p in route(a[:2], b[:2])]
        centered = center_bends(self.field, packet, path, a, b)
        self.assertEqual((centered[0], centered[-1]), (path[0], path[-1]))
        self.assertLess(centered[40][1], path[40][1])
        plan = dict(start=a, goal=b, path=centered, next=dict(center=b, index=0),
                    corridor=dict(version=1, rerouted=False, before_centering=path))
        with self.assertRaisesRegex(ValueError, '冻结任务未启用'):
            verify(self.field, plan, packet)
        packet['center_bends'] = 'trial-v1'
        verify(self.field, plan, packet)
        centered[40][1] += .001
        with self.assertRaisesRegex(ValueError, '弯道'):
            verify(self.field, plan, packet)
        self.assertIsNone(center_bends(self.field, dict(packet, members=[{}]), path, a, b))

    def test_eligibility_excludes_fleets_and_special_routes(self):
        packet = dict(continuous=True, precision_stop=True, entry=dict(strategy='normal'),
                      settings=dict(clearance_m=dict(static=.1)))
        self.assertTrue(eligible(packet))
        for update in (dict(continuous=False), dict(precision_stop=False), dict(members=[{}]),
                       dict(direction_checks=[{}]), dict(entry=None), dict(station=True)):
            self.assertFalse(eligible(packet | update))
