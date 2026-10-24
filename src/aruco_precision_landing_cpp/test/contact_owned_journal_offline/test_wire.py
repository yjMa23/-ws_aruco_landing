"""Exact binary runs, schema refusal, and intact malformed capture prefix."""
import copy
import io
import json
import math
import struct
import unittest
import journal_wire as wire

class Wire(unittest.TestCase):
    def value(self):
        return dict(record='owner_caps_rle',length=5,runs=[[2,.1],[1,0.],[2,-0.]],value=dict(record='event',value=dict(record='cap_event',time=1009.65)))

    def test_exact_run_and_negative_zero(self):
        e=wire.unpack(self.value());self.assertEqual(e['value']['row_caps'],[.1,.1,0.,-0.,-0.]);self.assertEqual(struct.pack('>d',e['value']['row_caps'][3]),struct.pack('>d',-0.))

    def test_bad_count_type_length_shape_and_nonfinite(self):
        for val in (0,-1,6,1.5,True,2**64):
            e=self.value();e['runs'][0][0]=val
            with self.assertRaises(ValueError):wire.unpack(e)
        for val in (-1.,math.nan,math.inf,None,True):
            e=self.value();e['runs'][0][1]=val
            with self.assertRaises(ValueError):wire.unpack(e)
        e=self.value();e['value']['value']['row_caps']=[]
        with self.assertRaises(ValueError):wire.unpack(e)

    def test_control_wrapper_and_nonfinite_refused(self):
        e=dict(record='frame',value=dict(record='owner_frame',complete=False))
        self.assertEqual(wire.control(json.dumps(e).encode()),e['value'])
        for e in (dict(record='frame',value=dict(record='event')),dict(record='frame',value=dict(record='owner_frame',x=math.nan))):
            with self.assertRaises(ValueError):wire.control(json.dumps(e).encode())

    def test_every_bad_header_byte_retained(self):
        for data in (b'BADMAGIC',b'CPJCB001\x03\x00\x00\x00\x00',b'CPJCB001\x01\x10\x00\x00\x00short',b'CPJCB001\x01'):
            saved=b''
            with self.assertRaises(ValueError):
                for packet,_ in wire.packets(io.BytesIO(data)):saved+=packet
            self.assertEqual(saved,data)

    def test_valid_capture_preserves_proof_bytes_and_only_selects_control(self):
        payload=json.dumps(dict(record='frame',value=dict(record='owner_frame'))).encode()
        proof=b'\xa1frecordeevent'
        data=b'CPJCB001'+b'\x00'+len(proof).to_bytes(4,'little')+proof+b'\x01'+len(payload).to_bytes(4,'little')+payload
        packets=list(wire.packets(io.BytesIO(data)))
        self.assertEqual(b''.join(p for p,_ in packets),data)
        self.assertEqual([v for _,v in packets if v is not None],[payload])

if __name__=='__main__':unittest.main()
