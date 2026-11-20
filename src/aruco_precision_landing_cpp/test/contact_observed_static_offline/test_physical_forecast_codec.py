import copy
import math
import struct
import unittest
try:
    from physical_forecast_codec import unpack_physical_record
except ModuleNotFoundError:
    unpack_physical_record=None

FIELDS=['derivative','diagnostic','linear_upper','query_pad','rows','sign','tau','upper','weights']
def wire():
    return dict(record='physical_bin',schema='physical_forecast_v1',axis=2,bin_count=32,index=0,key=[0,2,0,1],model_id=1,observed=1028.,original_rows=606,revision=9,rows=1444,samples=419,
        tick=560,episode=0,frame_id=560,axis_generation=0,encoding='physical_bin_columns_v1',query_fields=FIELDS[:],diagnostic_fields=['native','purification'],
        queries=[[0,[1,[None]],-0.,math.nextafter(1.,2.),[0,3],-1,.5,1.,[1.,float.fromhex('0x0.0000000000001p-1022')]],
                 [0,[2,[None]],0.,0.,[],1,.55,1.,[]]])
class CodecTest(unittest.TestCase):
    def setUp(self):self.assertIsNotNone(unpack_physical_record,'physical codec decoder is missing')
    def test_other_or_legacy_records_are_identity(self):
        for value in [{'record':'begin','value':-0.,'scope':[None,True]},{'record':'physical_bin','queries':[]}]:
            self.assertIs(unpack_physical_record(value),value)
    def test_types_bits_missing_null_and_envelope(self):
        value=wire();original=copy.deepcopy(value);result=unpack_physical_record(value);a,b=result['queries']
        self.assertEqual(a['diagnostic'],{'native':None});self.assertEqual(b['diagnostic'],{'purification':None})
        self.assertEqual(struct.pack('>d',a['linear_upper']),struct.pack('>d',-0.))
        self.assertEqual(a['query_pad'],math.nextafter(1.,2.));self.assertEqual(a['weights'][1],float.fromhex('0x0.0000000000001p-1022'))
        for k in ('tick','episode','frame_id','axis_generation','schema','key'):self.assertEqual(result[k],original[k])
        self.assertEqual(value,original);self.assertNotIn('encoding',result)
    def test_nested_diagnostic_objects_and_empty_missing_fields(self):
        value=wire();value['diagnostic_fields']=['native'];nested={'unknown_nested':[True,None,-0.,{'primal':[1,2]}]}
        value['queries'][0][1]=[0,[]];value['queries'][1][1]=[1,[nested]]
        result=unpack_physical_record(value);self.assertEqual(result['queries'][0]['diagnostic'],{})
        self.assertEqual(result['queries'][1]['diagnostic'],{'native':nested})
    def test_rejects_unknown_version_schema_top_and_query_columns(self):
        changes=[('encoding','physical_bin_columns_v2'),('schema','physical_forecast_v2'),('unknown',0),('query_fields',FIELDS[:-1]),
                 ('query_fields',FIELDS[:-1]+['tau']),('query_fields',FIELDS[:-1]+['unknown']),('query_fields',list(reversed(FIELDS)))]
        for k,v in changes:
            with self.subTest(k=k,v=v):
                value=wire();value[k]=v
                with self.assertRaises(ValueError):unpack_physical_record(value)
    def test_rejects_diagnostic_duplicate_unknown_unsorted_and_unused_fields(self):
        for fields in [['native','native'],['native','unknown'],['purification','native'],['native','purification','stop']]:
            with self.subTest(fields=fields):
                value=wire();value['diagnostic_fields']=fields
                with self.assertRaises(ValueError):unpack_physical_record(value)
    def test_rejects_rows_masks_popcounts_and_indices(self):
        mutations=[lambda v:v['queries'][0].pop(),lambda v:v['queries'][0].append(0),lambda v:v['queries'].__setitem__(0,{}),
                   lambda v:v['queries'][0].__setitem__(1,[True,[None]]),lambda v:v['queries'][0].__setitem__(1,[-1,[]]),
                   lambda v:v['queries'][0].__setitem__(1,[4,[None]]),lambda v:v['queries'][0].__setitem__(1,[3,[None]]),
                   lambda v:v['queries'][0].__setitem__(1,[1,[]]),lambda v:v['queries'][0].__setitem__(1,[1,[None],0]),
                   lambda v:v['queries'][0].__setitem__(1,[1,{}])]
        for mutate in mutations:
            value=wire();mutate(value)
            with self.assertRaises(ValueError):unpack_physical_record(value)
if __name__=='__main__':unittest.main(verbosity=2)
