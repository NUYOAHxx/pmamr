import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from studio.history import read_run, replay
from evaluation.diagnosis import classify


class Diagnostics(TestCase):
    def setUp(self):
        tmp=TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name).resolve()

    def put(self,name,content):
        (self.root/(name+'.json')).write_text(json.dumps(content))

    def issue(self):
        return read_run(self.root)['diagnosis']['issues'][0]

    def test_peer_block_overrides_generic_error(self):
        self.put('evaluation',dict(status='failed',isaac_fault='timeout',ros_fault='abort',
            blocked=dict(kind='peer',hits=['robot02'],stamp_ns=2040000000,phase='nav',center_map=[3,5,0])))
        event=self.issue()
        self.assertEqual(event['time'],2.04)
        self.assertIn('robot02',event['marks'])
        self.assertIn('保护拦停',event['marks'])
        self.assertEqual(event['title'],'车间安全距离')
        self.assertEqual(event['evidence'],['timeout','abort'])

    def test_failed_fleet_preserves_vehicle_fault_without_visits(self):
        self.put('fleet',{'robot01':'x'})
        self.put('studio',dict(patrols={'robot01':[dict(cycle=1,target='S1')]}))
        self.put('evaluation',dict(status='failed',robots=dict(robot01=dict(status='failed',
            ros_fault='retreat timeout',last_sample=dict(phase='nav',stamp_ns=8000000000,visit=0)))))
        event=self.issue()
        self.assertEqual(event['member'],'robot01')
        self.assertEqual(event['time'],8.)
        self.assertIn('第 1 段',event['marks'])

    def test_second_visit_stop_timestamp(self):
        self.put('fleet',{'robot01':'x'})
        self.put('evaluation',dict(status='failed',robots=dict(robot01=dict(status='failed',visits=[
            dict(status='passed',target='A',cycle=1),dict(status='failed',target='B',cycle=1,
            final_center_map=[1,2,0],stop_ns=3000000000,position_error_mm=6)]))))
        self.assertEqual(self.issue()['time'],3)
        self.assertIn('B',self.issue()['target'])

    def test_bounds_and_clock(self):
        self.put('evaluation',dict(status='passed',diagnostics=dict(static_min_mm=250,static_capped=True,
            peer_min_mm=127,peer_closest=dict(stamp_ns=4000000000,hits=['r2']),rtf=.85)))
        result=read_run(self.root)['diagnosis']
        self.assertEqual(result['issues'],[])
        self.assertTrue(result['observations'][0]['value'].startswith('≥'))
        self.assertEqual(result['observations'][1]['time'],4)

    def test_batch_block_and_group(self):
        (self.root/'results.csv').write_text('run,status,block_kind,block_ns,block_x_m,block_y_m,block_hits\n'
             'r00001,failed,keepout,12000000000,2,3,区1\nr00002,failed,keepout,0,0,1,区2\n')
        e=self.issue()
        self.assertEqual((e['count'],e['time'],e['member']),(2,12,'r00001'))

    def test_legacy_and_missing_optional_signals(self):
        frame=dict(stamp_ns=10,xyz=[0,0,0],xyzw=[0,0,0,1])
        rows=[frame,dict(frame,phase='fine',stamp_ns=20,measured_vxyw=[.3,.4,.1],drive_vxyw=[None],visit=2)]
        (self.root/'raw_gt.jsonl').write_text('\n'.join(map(json.dumps,rows)))
        first,last=replay(self.root)
        self.assertNotIn('command',first)
        self.assertNotIn('drive',last)
        self.assertEqual((last['speed'],last['phase'],last['visit']),(.5,'精停',3))

    def test_advice_not_verdict(self):
        self.put('evaluation',dict(status='invalid',reason='snapshot mismatch'))
        self.assertEqual(read_run(self.root)['status'],'invalid')
        self.assertEqual(self.issue()['page'],'试验与选型')
        self.assertEqual(classify('unknown','failed')[0],'原因待核实')

    def test_long_record_keeps_short_wait_and_endpoint(self):
        with (self.root/'raw_gt.jsonl').open('w') as stream:
            for i in range(10000):
                row=dict(stamp_ns=i*1000000,phase='nav',xyz=[0,0,0],xyzw=[0,0,0,1])
                if i==7153:
                    row['wait_reason']='让行'
                print(json.dumps(row),file=stream)
        rows=replay(self.root)
        self.assertEqual([f['time'] for f in rows if f.get('wait')],[7.153])
        self.assertEqual(rows[-1]['time'],9.999)
        self.assertLess(len(rows),4001)

    def test_halt_is_not_counted_twice(self):
        self.put('halt',dict(reason='manual stop'))
        issue=self.issue()
        self.assertEqual(issue['count'],1)
        self.assertEqual(issue['evidence'],['manual stop'])
