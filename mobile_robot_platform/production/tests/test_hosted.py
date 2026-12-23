"""Exercise the extension lifecycle without loading any Kit or ROS libraries."""
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock, patch

from isaac_runtime.hosted import HostedRun
from test_production import Files, ROOT
from vehicle_core.course import DT, prepare, read_json


class Hosted(Files):
    def setUp(self):
        super().setUp()
        prepare(self.course, self.run_dir)
        host = self.host = Mock(version='5.1.0')
        host.edit.side_effect = nullcontext
        host.attach.side_effect = lambda stack: stack.callback(host.detach)
        host.subscribe.side_effect = lambda stack, cb: stack.callback(host.unsubscribe)
        host.sim_seconds.side_effect = [i*DT for i in range(1, 20)]
        host.playing.return_value = True

        def scene(case, others):
            vehicle = SimpleNamespace(case=case, model=case.model, preflight={}, parked={},
                                      verify_physics=Mock(), stage_notice=Mock(), changed_environment=None,
                                      pose=lambda: case.model.base(case.start), floor_z=0.)
            vehicle.vehicles = {case.robot: vehicle}
            return vehicle

        host.create_scene.side_effect = scene
        self.run = HostedRun(host)
        self.addCleanup(self.run.close, 'test finished')

    def warm(self):
        self.run.arm(self.run_dir)
        self.assertFalse((self.run_dir/'io.sock').exists())
        for _ in range(3):
            self.run.physics(DT)
        self.assertIsNone(self.run.fault)
        self.assertTrue((self.run_dir/'io.sock').exists())

    def test_failed_probe_preserves_partial_evidence_without_success_file(self):
        self.run.arm(self.run_dir)
        self.run.scene.verify_physics.side_effect = ValueError('missed collider')
        self.run.scene.probe_evidence = [{'hits': ['/Obstacle'] }]
        for _ in range(3):
            self.run.physics(DT)
        evidence = read_json(self.run_dir/'isaac_preflight_failure.json')
        self.assertIn('missed collider', evidence['reason'])
        self.assertFalse(evidence['coverage_ok'])
        self.assertEqual(evidence['probes'], self.run.scene.probe_evidence)
        self.assertFalse((self.run_dir/'isaac_preflight.json').exists())

    def test_existing_stage_and_nonblocking_finish(self):
        self.warm()
        self.run.scene.verify_physics.assert_called_once()
        self.host.check_stage.assert_called_once_with(self.run.scene.case.assets['usd'])
        with patch.object(self.run.loop, 'tick') as tick:
            self.run.physics(DT)
            tick.assert_called_once()
        self.run.loop.deadline = 1.
        with patch.object(self.run.loop, 'drained', side_effect=[False, True]):
            self.run.update()
            self.assertFalse(self.run.closed)
            self.run.update()
        self.assertTrue(self.run.closed)
        self.assertFalse((self.run_dir/'io.sock').exists())
        self.run.close('second close')
        self.host.unsubscribe.assert_called_once()
        self.host.detach.assert_called_once()
        self.run.scene.stage_notice.Revoke.assert_called_once()
        self.assertEqual(read_json(self.run_dir/'isaac_result.json')['status'], 'done')

    def test_clock_reversal_locks_then_cleans_on_update(self):
        self.warm()
        self.host.sim_seconds.side_effect = [0.]
        self.run.physics(DT)
        self.assertIn('clock', self.run.fault)
        self.host.unsubscribe.assert_not_called()
        self.run.update()
        self.assertTrue(self.run.closed)
        self.assertEqual(read_json(self.run_dir/'isaac_result.json')['status'], 'failed')

    def test_pause_aborts_without_closing_kit(self):
        self.warm()
        self.host.playing.return_value = False
        self.run.update()
        self.assertIn('paused', self.run.fault)
        self.host.detach.assert_called_once()

    def test_scene_switch_while_armed(self):
        self.run.arm(self.run_dir)
        self.host.check_active.side_effect = RuntimeError('stage changed')
        self.run.update()
        self.assertIn('stage changed', self.run.fault)
        self.host.detach.assert_called_once()

    def test_wrong_stage_does_not_consume_run(self):
        self.host.check_stage.side_effect = ValueError('wrong stage')
        with self.assertRaises(ValueError):
            self.run.arm(self.run_dir)
        self.assertFalse((self.run_dir/'isaac.started').exists())
        self.host.attach.assert_not_called()

    def test_partial_attach_cleanup(self):
        self.host.create_scene.side_effect = RuntimeError('coverage')
        with self.assertRaises(RuntimeError):
            self.run.arm(self.run_dir)
        self.run.close('coverage')
        self.host.detach.assert_called_once()
        self.assertEqual(read_json(self.run_dir/'isaac_result.json')['fault'], 'coverage')

    def test_extension_declaration_and_host_ownership(self):
        folder = ROOT/'exts/mrp.fullkit'
        entry = (folder/'mrp_fullkit/__init__.py').read_text()
        self.assertIn('name = "mrp_fullkit"', (folder/'config/extension.toml').read_text())
        for token in ('SimulationApp', 'SimulationContext', '.open_stage(', '.step(', '.play(', '.stop(', 'sleep('):
            self.assertNotIn(token, entry)
        for token in ('Usd.EditContext', 'subscribe_physics_step_events', 'get_stage()', 'subscription.unsubscribe'):
            self.assertIn(token, entry)
