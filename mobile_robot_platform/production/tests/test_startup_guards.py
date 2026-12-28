"""Offline startup regressions: never invoke Docker, systemd, Kit or network services."""
import importlib.util
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[1]


class StartupGuards(unittest.TestCase):
    def test_kit_markers_only_on_known_template_nodes(self):
        spec = importlib.util.spec_from_file_location(
            'guard_panels', ROOT / 'exts/mrp.fullkit/mrp_fullkit/panels.py')
        panels = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {key: MagicMock() for key in (
                'omni', 'omni.timeline', 'omni.ui', 'omni.usd', 'isaacsim.core.utils.stage')}):
            spec.loader.exec_module(panels)

        def prim(name, key='', children=(), properties=(), kind='Xform'):
            return NS(name=name, nameChildren=children, properties=properties, typeName=kind,
                      ListInfoKeys=lambda: [key] if key else [])

        for node in (prim('World', 'customData'), prim('World', 'apiSchemas'),
                     prim('World', 'no_delete'), prim('OmniverseKit_User'),
                     prim('OmniverseKit_Persp', 'apiSchemas', kind='Camera'),
                     prim('Render', 'customData'),
                     prim('Render', children=[prim('Vars', properties=['user'])]),
                     prim('Render', children=[prim('Vars', children=[prim('OmniverseKit_Top')])])):
            with self.subTest(node=node):
                offenders = []
                stage = NS(GetUsedLayers=lambda node=node: [NS(realPath='', rootPrims=[node])])
                self.assertFalse(panels.startup_only(stage, offenders))
                self.assertTrue(offenders)

        viewport = prim('omni_kit_widget_viewport_ViewportTexture_0', 'apiSchemas', kind='RenderProduct')
        hydra = prim('HydraTextures', children=[viewport])
        render = prim('Render', children=[prim('OmniverseKit', children=[hydra])])
        stage = NS(GetUsedLayers=lambda: [NS(realPath='', rootPrims=[render])])
        viewport.GetInfo = lambda key: NS(GetAppliedItems=lambda: ['OmniRtxExampleAPI'])
        self.assertTrue(panels.startup_only(stage))
        viewport.GetInfo = lambda key: NS(GetAppliedItems=lambda: ['PhysicsRigidBodyAPI'])
        self.assertFalse(panels.startup_only(stage))

    def test_station_requires_exact_argv(self):
        script = (ROOT / 'start_station.sh').read_text()
        # Compile only the pure matcher; never execute the process enumeration loop.
        scope = {'Path': Path}
        exec(script[script.index('def matches('):script.index('\nfor proc in')], scope)
        matches = scope['matches']
        runs = '/tmp/runs [1]'
        cmd = ['/usr/bin/python3', '-B', '-m', 'vehicle_core.station', '--runs', runs]
        self.assertTrue(matches(cmd + ['--rviz', 'false'], runs))
        for other in (cmd[:-1] + [runs + ' fab'], ['bash', '-c', ' '.join(cmd)],
                      ['python3', '-c', 'pass', *cmd], cmd + ['--runs', '/other']):
            self.assertFalse(matches(other, runs))

    def test_station_waits_for_own_fresh_heartbeat(self):
        script = (ROOT / 'start_station.sh').read_text().split("<<'PY'\n", 1)[1].split('\nPY\n')[0]
        good = dict(parent=str(ROOT), display=True, rviz=False, packages=['mrp_bringup'],
                    time=99, session='current')
        samples = [[], dict(good, session='previous'), dict(good, time=70),
                   dict(good, display=False), dict(good, packages=[]), good]
        with patch.object(sys, 'argv', ['-', str(ROOT), 'current']), \
                patch('time.time', return_value=100), patch('time.sleep') as sleep, \
                patch.object(Path, 'read_text', side_effect=map(json.dumps, samples)):
            exec(script, {})
            self.assertEqual(sleep.call_count, len(samples) - 1)

    def test_test_script_respects_explicit_selection(self):
        result = subprocess.run(['bash', '-c', 'exec() { printf "%s\\n" "$@"; }; source "$0" "$@"',
                                 ROOT / 'test.sh', 'tests/test_motion_core.py'],
                                env={'PATH': os.defpath}, capture_output=True, text=True, check=True)
        args = result.stdout.splitlines()
        self.assertIn('testpaths=tests studio/tests', args)
        self.assertNotIn('tests/', args)
        self.assertNotIn('studio/tests/', args)
        self.assertEqual(args[-1], 'tests/test_motion_core.py')

    def test_studio_forwards_custom_runs_to_user_service(self):
        stubs = '''
            systemctl() { return 1; }
            ss() { return 0; }
            systemd-run() { printf '%s\\n' "$@"; exit 0; }
            export -f systemctl ss systemd-run
            bash "$1"
        '''
        custom = str(ROOT / 'custom runs')
        result = subprocess.run(['bash', '-c', stubs, '_', ROOT / 'start_studio.sh'],
                                env={'PATH': os.defpath, 'DISPLAY': ':1', 'MRP_FONT': str(__file__),
                                     'MRP_RUNS': custom, 'ISAAC_SIM': sys.executable},
                                check=True, capture_output=True, text=True)
        self.assertIn('--setenv=MRP_RUNS=' + custom, result.stdout.splitlines())

    def test_offline_bundle_includes_test_launcher(self):
        from tools.pack_offline import EXECUTABLES, PATTERNS
        self.assertIn('test.sh', PATTERNS)
        self.assertIn('test.sh', EXECUTABLES)

    def test_studio_checks_api_payload(self):
        script = (ROOT / 'start_studio.sh').read_text().split("<<'PY'\n", 1)[1].split('\nPY\n')[0]
        with patch('http.client.HTTPConnection') as connect, patch.object(sys, 'argv', ['-', '8603']):
            client = connect.return_value
            for payload, valid in [(b'<html>', False), (b'{}', False),
                                   (b'{"api_version":31,"templates":[{"site":true}],"projects":[]}', False),
                                   (b'{"api_version":32,"templates":[],"projects":[]}', False),
                                   (b'{"api_version":32,"templates":[{"site":true}],"projects":[]}', True)]:
                response = io.BytesIO(payload)
                response.status = 200
                client.getresponse.return_value = response
                if valid:
                    exec(script, {})
                else:
                    with self.assertRaises(SystemExit):
                        exec(script, {})
            client.request.assert_called_with('GET', '/api/start', headers={'x-mrp-studio': '1'})

    def test_foreign_listener_never_counts_as_ready(self):
        # Shell functions take precedence over commands, including on Linux hosts.
        stubs = '''
            systemctl() { if [[ $2 == show ]]; then printf '123\\n'; else return "$ACTIVE"; fi; }
            ss() { printf 'LISTEN users:((python3,pid=9123,fd=1))\\n'; }
            systemd-run() { exit 90; }
            python3() { exit 91; }
            export -f systemctl ss systemd-run python3
            bash "$1"
        '''
        for active in ('0', '1'):
            result = subprocess.run(['bash', '-c', stubs, '_', ROOT / 'start_studio.sh'],
                                    env={'PATH': os.defpath, 'ACTIVE': active}, capture_output=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertIn('已有'.encode() if active == '0' else '占用'.encode(), result.stderr)
