"""SITE auto-channel admission through Studio, stopping before the ROS worker."""
import asyncio
from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import IsolatedAsyncioTestCase
from unittest.mock import patch

import httpx

from studio.execution_review import review
from studio.planar import Lab, project_leg
from studio.planar_evidence import verify_fleet_motion, verify_fleet_ticks
from studio.projects import Draft, Projects, SITE
from studio.rehearsal import project_key
from studio.server import create_app
from studio.site_fleet import example
from tools.nav2_planar import configure_travel
from tools.planar_routes import RouteCoordinator, verify_routes
from tools.planar_traffic_stress import fixture, simulate, site
from vehicle_core.model import Pose
from vehicle_core.nav_config import check_navigation_identity, nav_parameters


class AutoChannels(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.store = Projects(self.home, self.home/'runs', [SITE])
        app = create_app(self.home, self.store.runs)
        self.client = httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
            base_url='http://127.0.0.1', headers={'X-MRP-Studio':'1'})
        self.addAsyncCleanup(self.client.aclose)
        # Exercise the real Lab.start and its persisted project, never spawn Nav2.
        self.worker = self.enterContext(patch.object(Lab, 'run', autospec=True))

    def draft(self, scenario='crossing', precision=True):
        data = example(self.store, scenario, precision=precision).model_dump(mode='json')
        data['fleet_plan']['auto'] = True
        return data

    def exchange(self):
        draft = self.draft('mixed')
        plan = draft['fleet_plan']
        spec = fixture('double_exchange')
        plan.update(bays=spec['bays'], profiles=[deepcopy(plan['profiles'][1]) for _ in range(4)],
                    jobs=[[*m['start'], *m['target'], m['priority']+1] for m in spec['members']])
        return draft

    async def start(self, draft):
        plan = draft['fleet_plan']
        (await self.client.post('/api/check', json=draft)).raise_for_status()
        # The inspector requests the selected vehicle's profile in fleet scope.
        for job, profile in zip(plan['jobs'], plan['profiles'], strict=True):
            selected = dict(draft, **profile, start=job[:3], goal=job[3:6])
            (await self.client.post('/api/vehicle-check', json=selected)).raise_for_status()
            nav = await self.client.post('/api/navigation-preview', json=selected)
            self.assertIn('review', nav.raise_for_status().json())
        preview = await self.client.post('/api/planar/preview', json=draft)
        view = preview.raise_for_status().json()
        self.assertEqual([c['status'] for c in view['preflight']], ['ok']*(2*len(plan['jobs'])))
        response = await self.client.post('/api/planar/project', json=dict(draft=draft, key=view['key']))
        job = response.raise_for_status().json()
        self.assertEqual(job['project'], view)
        self.assertEqual(job['planned'], len(plan['jobs']))
        self.assertIs(job['spec']['precision'], plan['precision_stop'])
        payload = json.loads((self.home/'planar'/job['id']/'project.json').read_text())
        self.assertEqual(project_key(payload), view['key'])
        self.assertEqual(payload['reservations'], view['reservations'])
        self.assertEqual(payload['fleet_protocol'], 2)
        self.assertIs(payload['precision_stop'], job['spec']['precision'])
        self.assertNotIn('fleet_tour', payload)
        self.assertEqual(payload['settings']['clearance_m'], dict(static=.1, vehicle=.05))
        packet = project_leg(payload, view['key'], 0)
        book = RouteCoordinator(packet)
        self.assertIs(book.automatic, plan['auto'])
        for name, member in book.members.items():
            self.assertIs(member['precision_stop'], payload['precision_stop'])
            case = SimpleNamespace(model=book.models[name], settings=deepcopy(member['settings']),
                                   project=packet | member, frame=lambda k, ns=name: 'test_'+ns+'/'+k)
            configure_travel(case)
            check_navigation_identity(case, nav_parameters(case))
        return view, packet, book

    async def test_ordinary_and_automatic_crossing(self):
        for automatic in (False, True):
            draft = self.draft()
            draft['fleet_plan']['auto'] = automatic
            view, _, book = await self.start(draft)
            if not automatic:
                self.assertNotIn('auto_channel', view)
                self.assertEqual(book.rules['robot02'], dict(bay=None, after=['robot01:arrived']))
                continue
            self.assertFalse(view['auto_channel']['formal_acceptance'])
            self.assertEqual(view['auto_channel']['intent_conflicts'], [['robot01','robot02']])
            self.assertFalse(any(r['after'] for r in book.rules.values()))
            for name, member in book.members.items():
                path = [book.models[name].base(Pose(*member[k])) for k in ('start', 'target')]
                book.request(name, 'goal', [[p.x,p.y] for p in path], 0.)
            self.assertEqual(book.records['robot02'][0]['channel_after'], ['robot01:arrived'])
            self.assertFalse(book.grant('robot02', {}, 0.))
            self.assertTrue(book.grant('robot01', {}, 0.))
            formal = review(self.store, Draft.model_validate(draft))
            self.assertFalse(formal['runnable'] or formal['authorized'])
            self.assertFalse(list(self.store.runs.iterdir()))

    async def test_default_fleet_preview_does_not_authorize_an_unsafe_route(self):
        _, _, book = await self.start(self.draft('parallel', precision=False))
        name = 'robot02'
        a = book.parked[name]
        b = book.models[name].base(Pose(*book.members[name]['target']))
        with self.assertRaisesRegex(ValueError, 'map clearance'):
            book.request(name, 'goal', [[a.x,a.y], [b.x,b.y]], 0.)
        self.assertFalse(book.pending or book.active)
        book.request(name, 'goal', [[a.x,a.y], [a.x,7.], [b.x,7.], [b.x,b.y]], 0.)
        self.assertIn(name, book.pending)
        self.assertFalse(book.grant(name, {}, 0.))

    async def test_exchange_requires_both_bays_and_ordered_clearances(self):
        draft = self.exchange()
        view, packet, book = await self.start(draft)
        self.assertEqual(view['auto_channel']['cycles'], [
            ['robot01','robot02','robot01'], ['robot03','robot04','robot03']])
        self.assertEqual(book.rules['robot04']['bay_after'], ['robot02:clear'])
        self.assertIn('robot04:arrived', book.rules['robot02']['after'])
        # Replay offline motion against the Studio packet, not the simulator's own rules.
        data, _ = await asyncio.to_thread(simulate, 'double_exchange', *site())
        traces = data['traces']
        verify_routes(traces, packet)
        verify_fleet_ticks(traces)
        verify_fleet_motion(traces, list(book.models.values()), book.margin)
        traces[3]['routes'][0]['granted_s'] = 0.
        with self.assertRaisesRegex(ValueError, 'Early channel grant'):
            verify_routes(traces, packet)
        draft['fleet_plan']['bays'].pop()
        failed = await self.client.post('/api/planar/preview', json=draft)
        self.assertEqual(failed.status_code, 422)
        self.assertIn('退让位', failed.json()['detail'])

    async def test_stale_key_and_unsupported_inputs_do_not_start(self):
        draft = self.draft()
        view = (await self.client.post('/api/planar/preview', json=draft)).raise_for_status().json()
        plan = draft['fleet_plan']
        stationary = [*plan['jobs'][0][:3], *plan['jobs'][0][:2], 1., 2]
        for change in (dict(auto=False), dict(bays=[[5.5,6.87,0.]]), dict(precision_stop=False)):
            changed = dict(draft, fleet_plan=dict(plan, **change))
            result = await self.client.post('/api/planar/project', json=dict(draft=changed, key=view['key']))
            self.assertEqual(result.status_code, 409, change)
        for change in (dict(zones=[dict(kind='junction')]), dict(supply=True), dict(standby='S1'),
                       dict(routes=[dict(ids=['S1']), None]), dict(missing_starts=[0]),
                       dict(missing_goals=[1]), dict(bays=[[4.28,8.86,-2.5307274]]),
                       dict(jobs=[stationary, plan['jobs'][1]]), dict(jobs=[plan['jobs'][0]]*2),
                       dict(jobs=plan['jobs'][:1], profiles=None),
                       dict(jobs=plan['jobs']*3, profiles=None)):
            changed = dict(draft, fleet_plan=dict(plan, **change))
            result = await self.client.post('/api/planar/preview', json=changed)
            self.assertEqual(result.status_code, 422, change)
        unsafe = dict(draft, static_clearance_m=.099)
        result = await self.client.post('/api/planar/project', json=dict(draft=unsafe, key=view['key']))
        self.assertEqual(result.status_code, 422)
        self.worker.assert_not_called()
