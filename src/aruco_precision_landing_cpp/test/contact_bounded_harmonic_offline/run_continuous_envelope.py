"""Original20 continuous envelopes; all data work requires the full parent proof."""
import argparse,json,multiprocessing,shutil,time,traceback
from concurrent.futures import ProcessPoolExecutor,as_completed
from pathlib import Path
from continuous_envelope import predict
from run_coefficient_contraction import read_channels
from run_state_rotation_enclosure import sha,save,compressed


def check_parent_gate(run,protocol):
    receipt=json.loads((run/'verified_parent_receipt.json').read_text());report=Path(protocol['expected_parent_proof']);exit_path=Path(protocol['expected_parent_exit'])
    assert receipt['pass_']and receipt['report']['path']==str(report)and receipt['report']['sha256']==sha(report)
    proof=json.loads(report.read_text());assert proof['pass_']and proof['complete_20']and len(proof['cases'])==20
    assert json.loads(exit_path.read_text())['exit_code']==0 and receipt['exit']['sha256']==sha(exit_path)
    parent=Path(protocol['parent_run']);assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    return receipt


def worker(task):
    parent,base,entry,output=task;parent=Path(parent)/'development'/entry['case'];base=Path(base)/'development'/entry['case'];output=Path(output);output.mkdir()
    start=time.monotonic();shutil.copy2(parent/'input.json',output/'input.json');job=json.loads((output/'input.json').read_text())
    assert sha(parent/'result.json')==entry['result_sha256']and sha(output/'input.json')==sha(base/'input.json')
    old=json.loads((parent/'result.json').read_text());record=dict(case=entry['case'],input_sha256=sha(output/'input.json'),parent_result_sha256=entry['result_sha256'],complete=False,operational_pass=False,H_s=0)
    try:
        parents=read_channels(parent,old);bases=read_channels(base,json.loads((base/'result.json').read_text()));input_s=time.monotonic()-start;begin=time.monotonic()
        result=predict(job,parents,bases);update_s=time.monotonic()-begin;begin=time.monotonic();compressed(output/'continuous_prediction.json.xz',result)
        serialization_s=time.monotonic()-begin
        record.update(complete=True,operational_pass=True,input_s=input_s,update_s=update_s,serialization_s=serialization_s,prediction_file='continuous_prediction.json.xz',
                      prediction_sha256=sha(output/'continuous_prediction.json.xz'),original_anchor_forecast=old['forecast'],cells=200,nodes=201,no_new_LP_solves=True)
    except Exception:record.update(reason='OPERATIONAL_FAILURE',traceback=traceback.format_exc())
    record['through_result_s']=time.monotonic()-start;save(output/'result.json',record)
    return dict(case=entry['case'],complete=record['complete'],operational_pass=record['operational_pass'],result_sha256=sha(output/'result.json'),update_s=record.get('update_s'),through_result_s=record['through_result_s'])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);run=parser.parse_args().run.resolve();root=run.parents[1]
    protocol=json.loads((run/'protocol_before_implementation.json').read_text());check_parent_gate(run,protocol)
    for group in ['docs_sha256','source_contract_sha256']:
        for name,value in protocol[group].items():assert sha(root/name)==value
    for name,value in json.loads((run/'implementation_freeze.json').read_text())['source_sha256'].items():assert sha(root/name)==value
    parent=Path(protocol['parent_run']);base=Path(protocol['base_run'])
    for directory in [base,parent]:
        for name,value in json.loads((directory/'prediction_freeze.json').read_text())['sha256'].items():assert sha(directory/name)==value
    index=json.loads((parent/'development/index.json').read_text());assert len(index['cases'])==20
    output=run/'development';output.mkdir();results=[];begin=time.monotonic()
    with ProcessPoolExecutor(max_workers=4,mp_context=multiprocessing.get_context('spawn'))as pool:
        for future in as_completed([pool.submit(worker,(str(parent),str(base),entry,str(output/entry['case'])))for entry in index['cases']]):
            result=future.result();results.append(result);print(json.dumps(result),flush=True)
    results.sort(key=lambda r:r['case']);save(output/'index.json',dict(cases=results,wall_s=time.monotonic()-begin,workers=4,H_s=0))
    assert all(r['complete']and r['operational_pass']for r in results),'all original outputs preserved; no replacement cases'


if __name__=='__main__':main()
