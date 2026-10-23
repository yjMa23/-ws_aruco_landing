"""Two real certified loose uppers; no LP, candidate, or lower-point discovery."""
import copy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest
import verify_exact as exact
import verify_direct_future as point

HERE=Path(__file__).resolve().parent
FIXTURE=HERE/'fixtures/full_battery_loose_upper.json.xz'


def unpack(record):
    literal=record['literal'].encode()
    exact.require(hashlib.sha256(literal).hexdigest()==record['literal_sha256'],'SOURCE_LITERAL_CHANGED')
    exact.require(type(record['line'])is int and record['line']>0 and len(record['source_sha256'])==64,'SOURCE_PROVENANCE')
    return json.loads(literal)


def replace(record,value):
    record['literal']=json.dumps(value,separators=(',',':'),allow_nan=False)
    record['literal_sha256']=hashlib.sha256(record['literal'].encode()).hexdigest()


def check_fixture(fixture):
    exact.require(fixture['schema']=='full_battery_loose_upper_fixture_v1','FIXTURE_SCHEMA')
    for name,digest in fixture['frozen_reader_sha256'].items():
        exact.require(hashlib.sha256((HERE.parent/name).read_bytes()).hexdigest()==digest,'FROZEN_READER_CHANGED')
    case=unpack(fixture['case_record']);new=unpack(fixture['new_result_record'])
    exact.old.check_scope(new)
    original=unpack(fixture['original_current_proof_record']);problem=case['problem']
    exact.require(case['id']==new['id']==fixture['case_id']==1684 and case['kind']==new['kind']=='state_193','REAL_CASE_IDENTITY')
    exact.require(exact.old.matrix_sha256(problem)==case['matrix_sha256']==new['matrix_sha256'],'COMPLETE_MATRIX_SHA')
    exact.require(new['case_sha256']==fixture['case_record']['literal_sha256'],'CASE_LITERAL_BINDING')
    for field in ('key','frame_id','rhs_revision','samples'):
        exact.require(case[field]==new[field],'NEW_MODEL_VERSION')
    key=[original[k]for k in ('episode','axis','axis_generation','leaf')]
    exact.require(key==case['key'] and original['record']=='current_query_proof','ORIGINAL_MODEL_IDENTITY')
    for field in ('frame_id','rhs_revision','samples','spec'):
        exact.require(original[field]==case[field],'ORIGINAL_VERSION')
    exact.require(fixture['original_current_proof_record']['line']==case['provenance']['source_line']
                  and fixture['original_current_proof_record']['literal_sha256']==case['provenance']['source_literal_sha256'],'ORIGINAL_PROVENANCE')
    exact.require(original['observed_clock']==original['query_time']==original['time']==case['origin']==case['current_time'],'ORIGINAL_CLOCK')
    exact.require([p['query_id']for p in fixture['pairs']]==[4,5],'FIXED_TWO_QUERY_COVERAGE')
    reports=[]
    for pair in fixture['pairs']:
        qid=pair['query_id'];query=next(q for q in case['queries']if q['id']==qid)
        support=next(s for s in new['supports']if s['query_id']==qid)
        old=unpack(pair['old_support_record']);direction=unpack(pair['old_direction_record'])
        for field in ('key','rhs_revision','spec','origin','current_time','matrix_sha256'):
            exact.require(old[field]==case[field],'OLD_COMPLETE_MODEL_VERSION')
        exact.require(old['id']==pair['source']['proof_id'] and old['matrix']==case['model_index'],'OLD_PROOF_MODEL_INDEX')
        exact.require(old['context']['derivative']==query['context']['derivative']==0 and old['context']['sign']==query['context']['sign']==1
                      and old['tau']==query['context']['tau'],'OLD_QUERY_TIME_OR_SIGN')
        exact.require(exact.old.bits_equal(old['q'],query['q']) and exact.old.bits_equal(direction['output']['q'],query['q']),'OLD_QUERY_DIRECTION')
        exact.require(direction['output']==old['direction'] and direction['input']['origin']==case['origin']
                      and direction['input']['model']['key']==case['key'],'ORIGINAL_DIRECTION_IDENTITY')
        # Frozen readers check raw HiGHS provenance and exact rows; use its already
        # certified point directly, avoiding verify_support's vertex discovery.
        point.check_raw_backend(old['result'])
        ids=list(range(len(problem['b'])))
        _,weights,rows,bounds=exact.old.indexed_weights(problem,ids,old['result']['dual'])
        rhs=sum((b*w for b,w in zip(bounds,weights)),F(0))
        residual=[F(q)-sum((a[j]*w for a,w in zip(rows,weights)),F(0))for j,q in enumerate(query['q'])]
        old_upper=exact.old.finite(old['result']['bound'])
        exact.require(old_upper>=rhs+sum(map(abs,residual),F(0)),'OLD_EXACT_CERTIFICATE_UNDERBOUND')
        proof=pair['old_independent_proof'];lower=proof['lower_point_exact']
        exact.require(proof['pass'] and old_upper==F(proof['upper_exact']),'OLD_CERTIFIED_UPPER')
        lower_value=exact.old.feasible_lower(problem,query['q'],list(map(F,lower)))
        tolerance=F(1e-7)*max(F(1),abs(lower_value))
        exact.require(lower_value==F(proof['lower_exact']) and old_upper-lower_value<=tolerance,'OLD_FULL_P_EXACT_LOWER_OR_GAP')
        result=exact.check_support(problem,query,support,lower)
        exact.require(result['certificate_pass'] and not result['pass_math'] and result['reason']=='TIGHTNESS_GAP','REAL_FAILURE_NO_LONGER_REPRODUCED')
        delta=F(result['upper_exact'])-old_upper
        exact.require(delta>tolerance,'ACTUAL_LOOSE_UPPER_NOT_PROVED')
        exact.require(pair['claimed_pass_math']is False and pair['claimed_pass_math']==result['pass_math'],'FAILURE_MISLABELLED_AS_PASS')
        expected=pair['new_independent_proof']
        for field in ('upper_exact','lower_exact','gap_exact','tolerance_exact'):
            exact.require(F(result[field])==F(expected[field]),'ORIGINAL_FAILURE_VALUES_CHANGED')
        reports.append(dict(query_id=qid,certificate_pass=True,pass_math=False,new_minus_old_upper_exact=str(delta)))
    return reports


class RealBatteryFailure(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture=json.loads(lzma.decompress(FIXTURE.read_bytes()))

    def test_two_actual_upper_certificates_valid_but_not_tight(self):
        reports=check_fixture(self.fixture)
        self.assertEqual([p['query_id']for p in reports],[4,5])
        self.assertEqual([F(p['new_minus_old_upper_exact'])for p in reports],
                         [F(119856640887,576460752303423488),F(4720220923,36028797018963968)])

    def test_misreporting_failures_as_pass_is_rejected(self):
        fixture=copy.deepcopy(self.fixture);fixture['pairs'][0]['claimed_pass_math']=True
        with self.assertRaisesRegex(ValueError,'MISLABELLED'):check_fixture(fixture)

    def test_changed_new_bound_is_rejected(self):
        fixture=copy.deepcopy(self.fixture);new=unpack(fixture['new_result_record'])
        next(s for s in new['supports']if s['query_id']==4)['bound']=0.
        replace(fixture['new_result_record'],new)
        with self.assertRaisesRegex(ValueError,'UNDERBOUND'):check_fixture(fixture)

    def test_old_raw_negative_cannot_be_clipped_into_success(self):
        for clipped in (False,True):
            fixture=copy.deepcopy(self.fixture);record=fixture['pairs'][0]['old_support_record'];old=unpack(record)
            old['result']['highs_raw']['ineqlin']['marginals'][0]=1e-30
            old['result']['dual'][0]=0. if clipped else -1e-30;replace(record,old)
            with self.subTest(clipped=clipped),self.assertRaisesRegex(ValueError,'dual|backend'):check_fixture(fixture)

    def test_wrong_complete_matrix_query_or_version_is_rejected(self):
        for change in ('matrix','q','version'):
            fixture=copy.deepcopy(self.fixture)
            if change=='matrix':
                case=unpack(fixture['case_record']);case['problem']['b'][0]+=1.;replace(fixture['case_record'],case)
            else:
                record=fixture['pairs'][0]['old_support_record'];old=unpack(record)
                if change=='q':old['q'][0]+=1.
                else:old['rhs_revision']+=1
                replace(record,old)
            with self.subTest(change=change),self.assertRaises(ValueError):check_fixture(fixture)

    def test_literal_corruption_cannot_reuse_origin_sha(self):
        fixture=copy.deepcopy(self.fixture);fixture['original_current_proof_record']['literal']+=' '
        with self.assertRaisesRegex(ValueError,'LITERAL'):check_fixture(fixture)


if __name__=='__main__':unittest.main()
