"""Native converter/error probes use zero LP and cannot rerun actual251."""
import io
import json
import os
import subprocess
import unittest
import journal_wire as wire

@unittest.skipUnless(os.environ.get('OWNER_JOURNAL_CONVERTER'),'explicit built converter required')
class Native(unittest.TestCase):
    def invoke(self,mode,data):return subprocess.run([os.environ['OWNER_JOURNAL_CONVERTER'],mode],input=data,capture_output=True,timeout=3)

    def test_native_and_independent_exact_restore(self):
        original=dict(record='event',value=dict(record='cap_event',row_caps=[.1,.1,0.,-0.],supports=[dict(dual=[-.01,.2],valid=False)]))
        data=json.dumps(original,sort_keys=True).encode()+b'\n';encoded=self.invoke('--encode',data);self.assertEqual(encoded.returncode,0)
        values=list(wire.records(io.BytesIO(encoded.stdout)));wire.cpj.exact(values[0],wire.cpj.load_json(data))
        restored=self.invoke('--decode',encoded.stdout);self.assertEqual(restored.returncode,0);wire.cpj.exact(wire.cpj.load_json(restored.stdout),wire.cpj.load_json(data))

    def test_native_rejects_bad_caps_and_partial_stream(self):
        bad=json.dumps(dict(record='event',value=dict(record='cap_event',row_caps=[-1.]))).encode()+b'\n'
        self.assertEqual(self.invoke('--encode',bad).returncode,1)
        good=self.invoke('--encode',b'{"record":"worker_summary","frames":251}\n').stdout
        broken=good+b'\x02\x01\x00\x00\x00x';result=self.invoke('--decode',broken)
        self.assertEqual(result.returncode,1);self.assertEqual(json.loads(result.stdout)['frames'],251)

@unittest.skipUnless(os.environ.get('OWNER_JOURNAL_WORKER'),'explicit built journal worker required')
class Worker(unittest.TestCase):
    def test_invalid_query_and_out_of_order_keep_failure_record(self):
        for packet in ('{"record":"query"}\n',json.dumps(dict(record='frame',scheduled_ns=0,frame=dict(id=1,episode=0,tick=1,time=1000.05)))+'\n'):
            r=subprocess.run([os.environ['OWNER_JOURNAL_WORKER'],'0','0','1',os.environ['OWNER_JOURNAL_DIRECTIONS']],input=packet.encode(),capture_output=True,timeout=3)
            self.assertEqual(r.returncode,1);records=list(wire.records(io.BytesIO(r.stdout)));self.assertEqual(records[-1]['record'],'worker_exception');self.assertEqual(records[-1]['H_s'],0)

if __name__=='__main__':unittest.main()
