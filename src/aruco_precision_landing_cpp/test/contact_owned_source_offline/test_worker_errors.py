"""Zero-LP native IPC rejection probes; never repeats the fixed source trial."""
import json
import os
import subprocess
import time
import unittest

@unittest.skipUnless(os.environ.get('OWNED_WORKER_TEST_BINARY'), 'explicit frozen native worker required')
class WorkerErrors(unittest.TestCase):
    def invoke(self, packets):
        worker=os.environ['OWNED_WORKER_TEST_BINARY'];directions=os.environ['OWNED_WORKER_TEST_DIRECTIONS']
        result=subprocess.run([worker,'0','0','1',directions],input=packets,text=True,capture_output=True,timeout=3)
        self.assertEqual(result.returncode,1)
        records=[json.loads(l) for l in result.stdout.splitlines()]
        self.assertEqual(records[-1]['record'],'worker_exception')
        self.assertEqual(records[-1]['H_s'],0)
        self.assertFalse(any(r['record']=='owner_query_done' for r in records))
        return records

    def packet(self, frame_id=0, scheduled=None):
        return dict(record='frame',scheduled_ns=time.monotonic_ns() if scheduled is None else scheduled,
                    frame=dict(id=frame_id,episode=0,tick=frame_id,time=1000.+.05*frame_id,
                               available=1,recapture=0,values=[0.]*6,errors=[.01]*6))

    def test_out_of_order_or_duplicate_observation(self):
        self.assertIn('causal frame identity',self.invoke(json.dumps(self.packet(1))+'\n')[-1]['reason'])
        packet=json.dumps(self.packet())+'\n'
        self.assertIn('causal frame identity',self.invoke(packet+packet)[-1]['reason'])

    def test_future_observation_clock(self):
        self.assertIn('causal frame identity',self.invoke(json.dumps(self.packet(scheduled=time.monotonic_ns()+1_000_000_000))+'\n')[-1]['reason'])

    def test_nonfinite_input_rejected_before_any_model(self):
        packet=self.packet();packet['frame']['values'][0]=float('nan')
        self.invoke(json.dumps(packet)+'\n')

    def test_query_before_current_model_rejected(self):
        self.assertIn('query request state',self.invoke('{"record":"query"}\n')[-1]['reason'])

if __name__=='__main__':unittest.main()
