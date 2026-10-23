"""Fixed real case1684: valid graph, insufficient local compression; no solver."""
from collections import Counter
import copy
import hashlib
import json
import lzma
import math
from pathlib import Path
import unittest
import verify_rows as v

HERE=Path(__file__).resolve().parent
FIXTURE=HERE/'fixtures/case1684_workload_counterexample.json.xz'
FIXTURE_SHA='d0f5596b5118c457894e17bdfcb07ac87b19f873ca8d36f1870bec176e461893'
RAW_SHA='2a3a4fc866e879c8a43a6b60aedc9c5136c62f9d4f7e947ba1c97b8575af96dc'


def unpack(record):
    literal=record['literal'].encode()
    v.require(hashlib.sha256(literal).hexdigest()==record['literal_sha256'],'SOURCE_LITERAL_SHA')
    v.integer(record['line'],1);v.require(type(record['source_sha256'])is str and len(record['source_sha256'])==64,'SOURCE_FILE_SHA')
    return json.loads(literal)


def replace(record,value):
    record['literal']=json.dumps(value,separators=(',',':'),allow_nan=False)
    record['literal_sha256']=hashlib.sha256(record['literal'].encode()).hexdigest()


def check_fixture(fixture):
    v.require(fixture['schema']=='case1684_row_workload_counterexample_v1','FIXTURE_SCHEMA')
    v.require(hashlib.sha256(Path(v.__file__).read_bytes()).hexdigest()==fixture['frozen_reader']['v2_sha256'],'FROZEN_READER_CHANGED')
    protocol=fixture['protocol'];v.require(hashlib.sha256(protocol['literal'].encode()).hexdigest()==protocol['sha256']==v.PROTOCOL_SHA,'FROZEN_PROTOCOL_SHA')
    contract=json.loads(protocol['literal']);v.require(contract['stop_on_any_failure']is True,'STOP_CONTRACT')
    v.require(fixture['case_record']['source_sha256']==fixture['old_rhs_case_record']['source_sha256']==v.BATTERY_SHA,'ORIGINAL_BATTERY_SHA')
    v.require(fixture['result_record']['source_sha256']==fixture['original_execution']['receipt']['raw_sha256']==RAW_SHA,'ACTUAL_RAW_SHA')
    case=unpack(fixture['case_record']);result=unpack(fixture['result_record']);old=unpack(fixture['old_rhs_case_record'])
    v.require(case['id']==result['id']==fixture['case_id']==1684 and case['kind']=='state_193','FIXED_CASE_IDENTITY')
    v.require(case['key']==[0,2,0,51] and case['rhs_revision']==78 and case['samples']==171,'FIXED_MODEL_VERSION')
    v.require(old['kind']=='precontract_193'and old['key']==case['key']and old['rhs_revision']==77,'ACTUAL_OLD_RHS_IDENTITY')
    v.require(v.matrix_sha256(old['problem'])==old['matrix_sha256']and old['problem']['b']!=case['problem']['b'],'ACTUAL_OLD_MODEL_SHA')
    report=v.check_case(case,fixture['case_record']['literal_sha256'],result)
    expected=fixture['observed'];counts=dict(Counter(a['reason']for a in result['attempts']))
    v.same(counts,expected['reasons'],'ALL_ATTEMPT_REASONS')
    v.same(report['row_count'],expected['original_rows'],'ORIGINAL_ROWS')
    v.same(report['retained_count'],expected['retained_rows'],'RETAINED_ROWS')
    v.same(report['attempts_checked'],expected['attempts'],'ALL_ATTEMPTS')
    v.require(report['pass_math']and report['DAG_acyclic']and report['phase_exact_unit_sum_pass'],'REAL_GRAPH_INVALID')
    v.require(5*report['retained_count']>report['row_count'],'LOCAL_WORKLOAD_COUNTEREXAMPLE_LOST')
    v.require(expected['case_retained_over20percent']is True and fixture['boundary']['single_case_is_not_frame_gate_proof']is True,'CASE_VERSUS_FRAME_BOUNDARY')
    for name in('adoptable','source_gate_pass','full_offline_goal_pass'):v.require(fixture['boundary'][name]is False,'SCOPE')
    return report


class RealRowCounterexample(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        data=FIXTURE.read_bytes()
        if hashlib.sha256(data).hexdigest()!=FIXTURE_SHA:raise ValueError('FIXTURE_BYTES_CHANGED')
        cls.fixture=json.loads(lzma.decompress(data))

    def test_complete_real_graph_valid_and_local_ratio_exceeds20percent(self):
        report=check_fixture(self.fixture)
        self.assertEqual((report['row_count'],report['retained_count'],report['attempts_checked']),(384,90,629))
        self.assertEqual(self.fixture['observed']['reasons'],{'IMPLIED':294,'NOT_IMPLIED':335})
        self.assertTrue(self.fixture['boundary']['single_case_is_not_frame_gate_proof'])

    def test_changed_weight_is_rejected(self):
        fixture=copy.deepcopy(self.fixture);result=unpack(fixture['result_record'])
        node=result['attempts'][0];node['theta']=math.nextafter(node['theta'],math.inf)
        replace(fixture['result_record'],result)
        with self.assertRaisesRegex(ValueError,'REPLAY'):check_fixture(fixture)

    def test_failed_deletion_cannot_be_mislabelled_as_accepted(self):
        fixture=copy.deepcopy(self.fixture);result=unpack(fixture['result_record'])
        node=next(a for a in result['attempts']if not a['accepted'])
        node.update(accepted=True,reason='IMPLIED',pop_order=1)
        if node['i']in result['retained']:result['retained'].remove(node['i'])
        replace(fixture['result_record'],result)
        with self.assertRaisesRegex(ValueError,'REPLAY'):check_fixture(fixture)

    def test_real_old_rhs_cannot_replace_consumed_current_rhs(self):
        fixture=copy.deepcopy(self.fixture);case=unpack(fixture['case_record']);result=unpack(fixture['result_record'])
        old=unpack(fixture['old_rhs_case_record']);case['problem']['b']=old['problem']['b']
        replace(fixture['case_record'],case)
        result['case_sha256']=fixture['case_record']['literal_sha256'];replace(fixture['result_record'],result)
        with self.assertRaisesRegex(ValueError,'SHA|SHAPE'):check_fixture(fixture)

    def test_stale_result_version_and_literal_corruption_are_rejected(self):
        fixture=copy.deepcopy(self.fixture);result=unpack(fixture['result_record']);result['rhs_revision']=77
        replace(fixture['result_record'],result)
        with self.assertRaisesRegex(ValueError,'MODEL_IDENTITY'):check_fixture(fixture)
        fixture=copy.deepcopy(self.fixture);fixture['result_record']['literal']+=' '
        with self.assertRaisesRegex(ValueError,'SOURCE_LITERAL_SHA'):check_fixture(fixture)

    def test_omitted_failure_attempt_cannot_disappear(self):
        fixture=copy.deepcopy(self.fixture);result=unpack(fixture['result_record'])
        result['attempts'].pop(next(i for i,a in enumerate(result['attempts'])if not a['accepted']))
        replace(fixture['result_record'],result)
        with self.assertRaisesRegex(ValueError,'REPLAY'):check_fixture(fixture)


if __name__=='__main__':unittest.main()
