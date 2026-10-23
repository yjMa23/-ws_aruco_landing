"""Fixed evaluation-only worklist, selected exclusively from the old FAIL report.

Never opens the new producer's raw output. One independent call per old failed
tightness/pending tag, with the existing frozen HiGHS options and exact helper.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path
import platform
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'contact_primal_stream_offline'))
import prepare_lower as existing

need=existing.require
sha=existing.file_sha256
save=existing.save
BATTERY_SHA='6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12'
LEGACY_SHA='7edd58ac0dd4625a5e428a9d8385e22e6be45cbb7ac37661c7c72c635e46c472'


def selected_tags(legacy):
    tags=[]
    for i,case in enumerate(legacy['cases']):
        need(type(case['case_id'])is int and case['case_id']==i,'LEGACY_CASE_ORDER')
        for k,support in enumerate(case['supports']):
            need(type(support['query_id'])is int and support['query_id']==k and type(support['pass_math'])is bool,'LEGACY_QUERY_ORDER')
            if not support['pass_math']:tags.append((i,k))
    return tags


def evaluate_one(case,query,linprog,attempt,persist_raw):
    problem=case['problem'];rows,_=existing.identity.matrix(problem)
    q=existing.identity.vector(query['q'],problem['columns']);started=time.perf_counter()
    attempt['LP_attempted']=True
    try:
        result=linprog([-float(x)for x in q],A_ub=[[float(x)for x in row]for row in rows],b_ub=problem['b'],
            bounds=[(-1.,1.)]*problem['columns'],method='highs-ds',options=dict(existing.OPTIONS))
        attempt['raw']=existing.raw_json(dict(result))
    except Exception as error:
        attempt['exception']=dict(reason=str(error),error_type=type(error).__name__)
        raise
    finally:
        attempt['LP_call_elapsed_s']=time.perf_counter()-started
        attempt['raw_receipt']=persist_raw(attempt)
    raw=attempt['raw'];need(raw['success']is True and type(raw['status'])is int and raw['status']==0,'INDEPENDENT_HIGHS_FAILED')
    need(type(raw['nit'])is int and 0<=raw['nit']<=100,'INDEPENDENT_HIGHS_ITERATIONS')
    primal=raw['x'];existing.identity.vector(primal,problem['columns']);started=time.perf_counter()
    try:
        best,count,stats=existing.lower_vertex(problem,q,primal,sum(map(abs,q),F(0)))
        attempt.update(attempted_vertices=count,exact_reconstruction=stats)
        need(best is not None,'NO_EXACT_FEASIBLE_VERTEX');value,point,ids=best
        need(existing.feasible_lower(problem,q,point)==value,'STRICT_FULL_P_LOWER_FAILED')
    finally:attempt['exact_reconstruction_elapsed_s']=time.perf_counter()-started
    return existing.witness(case,query,point,value,dict(kind='INDEPENDENT_FULL_BATTERY_HIGHS',
        method='highs-ds',options=dict(existing.OPTIONS),attempt_id=attempt['attempt_id'],
        active_rows=list(ids)if ids is not None else[],raw_receipt=attempt['raw_receipt']))


def evaluate(work,linprog,emit,persist_raw):
    witnesses=[];failures=[]
    for index,(case,query)in enumerate(work):
        attempt=dict(attempt_id=index,case_id=case['id'],query_id=query['id'],matrix_sha256=case['matrix_sha256'],
            q=query['q'],context=query['context'],LP_attempted=False,raw=None,pass_lower=False)
        started=time.perf_counter()
        try:
            witness=evaluate_one(case,query,linprog,attempt,persist_raw)
            attempt.update(pass_lower=True,witness=witness);witnesses.append(witness)
        except OSError:
            raise  # raw或日志无法持久保存时停止，不再产生无法留证的新评价求解。
        except Exception as error:
            attempt.update(reason=str(error),error_type=type(error).__name__)
            failures.append(dict(case_id=case['id'],query_id=query['id'],reason=str(error)))
        attempt['query_elapsed_s']=time.perf_counter()-started;emit(attempt)
    return witnesses,failures


def prepare(inputs,legacy_report,output):
    started=time.perf_counter();output.mkdir();need(sha(inputs)==BATTERY_SHA and sha(legacy_report)==LEGACY_SHA,'FROZEN_INPUT_SHA')
    legacy=json.loads(legacy_report.read_text());need(legacy['inputs_unchanged']is True and legacy['certificate_pass']==15340,'LEGACY_SCOPE')
    tags=selected_tags(legacy);need(len(tags)==736 and len(set(tags))==736,'FIXED_736_TAGS')
    source=list(existing.identity.records(inputs));need(len(source)==2183,'INPUT_COVERAGE')
    work=[]
    for ci,qi in tags:
        case=source[ci][2];need(case['id']==ci and case['matrix_sha256']==legacy['cases'][ci]['matrix_sha256'],'WORK_MODEL_IDENTITY')
        query=case['queries'][qi];need(query['id']==qi,'WORK_QUERY_IDENTITY');work.append((case,query))
    sources=[inputs,legacy_report,Path(__file__).resolve(),Path(existing.__file__).resolve(),
        Path(existing.identity.__file__).resolve(),Path(sys.modules['verify_direction'].__file__).resolve()]
    before={str(p):sha(p)for p in sources}
    import scipy
    import numpy
    from scipy.optimize import linprog
    module_files=sorted({str(Path(m.__file__).resolve())for name,m in list(sys.modules.items())
        if name.split('.')[0]in('scipy','numpy')and getattr(m,'__file__',None)and Path(m.__file__).is_file()})
    before.update({p:sha(Path(p))for p in module_files})
    save(output/'method_before_execution.json',dict(schema='fixed_old_736_independent_lower_v1',tags=tags,
        method='highs-ds',options=existing.OPTIONS,bounds=[-1,1],retry=False,producer_output_read=False,
        exact_helper='existing lower_vertex, exact unitbox objective cap',input_sha256=before,
        environment=dict(python=sys.version,executable=sys.executable,platform=platform.platform(),scipy=scipy.__version__,numpy=numpy.__version__,
            variables={k:os.environ.get(k)for k in('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','LD_LIBRARY_PATH')})))
    save(output/'worklist.json',dict(tags=tags,cases=[dict(case_id=case['id'],query_id=q['id'],matrix_sha256=case['matrix_sha256'],
        case_literal_sha256=source[case['id']][1],q=q['q'],context=q['context'])for case,q in work]))
    raw_dir=output/'lp_raw';raw_dir.mkdir();count=0
    def persist_raw(attempt):
        path=raw_dir/(str(attempt['attempt_id'])+'.json');save(path,attempt)
        return dict(path=str(path),sha256=sha(path))
    with (output/'attempts.jsonl').open('x')as journal:
        def emit(attempt):
            nonlocal count
            count+=1;journal.write(json.dumps(attempt,allow_nan=False)+'\n');journal.flush();os.fsync(journal.fileno())
        witnesses,failures=evaluate(work,linprog,emit,persist_raw)
    after={p:sha(Path(p))for p in before};complete=count==736 and before==after
    report=dict(complete_fixed_attempts=complete,all_additional_lowers_certified=complete and not failures,
        expected_attempts=736,actual_attempts=count,tags=tags,witnesses=witnesses,failures=failures,
        inputs_sha256_before=before,inputs_sha256_after=after,inputs_unchanged=before==after,
        candidate_output_read=False,retry=False,source_gate_pass=False,adoptable=False,H_s=0,full_offline_goal_pass=False)
    save(output/'lower_witnesses.json',report)
    save(output/'completion.json',dict(complete_fixed_attempts=complete,witnesses=len(witnesses),failures=len(failures),
        lower_witnesses_sha256=sha(output/'lower_witnesses.json'),before_receipt_wall_s=time.perf_counter()-started,
        candidate_or_native_executed=False))
    return 0 if complete else 1


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in('inputs','legacy-report','output-dir'):parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args();return prepare(args.inputs,args.legacy_report,args.output_dir)


if __name__=='__main__':raise SystemExit(main())
