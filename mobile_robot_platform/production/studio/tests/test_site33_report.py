"""Check published site33 totals independently of the reporting UI."""
from collections import Counter
import csv
import json
from pathlib import Path
from unittest import TestCase


ROOT = Path(__file__).resolve().parents[2]/'docs/studio/site33'


class Site33Report(TestCase):
    def test_first_executions(self):
        with (ROOT/'runs.csv').open(encoding='utf8') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(sum(r['result'] == '未启动' for r in rows), 1)
        evidence = {r['sha256']: r for r in map(json.loads, (ROOT/'evidence.jsonl').read_text().splitlines())}
        groups = {'on': {}, 'off': {}}
        for r in rows:
            if r['result'] == '未启动':
                self.assertFalse(r['sha256'])
                continue
            sample = evidence[r['sha256']]
            self.assertEqual(sample['key'], r['key'])
            self.assertTrue(sample['tail'])
            if r['result'] == '通过':
                limit = .01 if r['mode'] == 'on' else 1.
                self.assertLessEqual(float(r['center_mm']), limit)
                self.assertLessEqual(abs(float(r['yaw_deg'])), limit)
                self.assertLessEqual(float(r['max_sample_gap_ms']), 250.)
                self.assertGreaterEqual(float(r['hold_s']), .5)
                if r['mode'] == 'off':
                    self.assertIs(sample['acceptance']['point_passed'], True)
                    self.assertIs(sample['precision_started'], False)
            if r['result'] == '动作成功未达标':
                self.assertIs(sample['nav2_action_succeeded'], True)
            if r['batch'] == 'retest':
                continue
            group = groups[r['mode']]
            key = r['model'], r['planner'], r['controller']
            self.assertNotIn(key, group)
            group[key] = r['result']
        self.assertEqual(groups['on'].keys(), groups['off'].keys())
        self.assertEqual(len(groups['on']), 49)
        self.assertEqual(Counter(groups['off'].values()), {'通过':19, '105':28, '心跳超限':1, '动作成功未达标':1})
        self.assertEqual(Counter(groups['on'].values()), {'通过':47, '动作成功未达标':2})

    def test_fleet_and_parity(self):
        for name, legs in [('park', 3), ('supply5b', 6)]:
            data = json.loads((ROOT/(name+'.json')).read_text())
            self.assertIs(data['platform_passed'], True)
            self.assertEqual(len(data['rounds']), legs)
            for leg in data['rounds']:
                self.assertEqual(len(leg['cars']), 5)
                for car in leg['cars']:
                    self.assertLessEqual(car['max_tick_s'], .25)
                    self.assertGreaterEqual(car['stopped_s'], .5)
        self.assertEqual(data['receipt_source'], 'simulated')
        audit = json.loads((ROOT/'parity/summary.json').read_text())
        self.assertFalse(audit['authorized'])
        self.assertEqual(audit['counts']['runnable_cases'], 0)
