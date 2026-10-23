"""Run the frozen original20 contraction without opening profiles or truth."""
import argparse,json,lzma,multiprocessing,shutil,time,traceback
from concurrent.futures import ProcessPoolExecutor,as_completed
from pathlib import Path
from coefficient_contraction import EnclosureFailure,predict
from run_state_rotation_enclosure import sha,save,compressed


def read_channels(directory,record):
    channels=[]
    for item in record['channels']:
        path=directory/item['file'];assert sha(path)==item['sha256']
        with lzma.open(path,'rt')as stream:channels.append(json.load(stream))
    return channels


def worker(task):
    base,parent,entry,output=task;base=Path(base)/'development'/entry['case'];parent=Path(parent)/'development'/entry['case'];output=Path(output);output.mkdir()
    start=time.monotonic();shutil.copy2(parent/'input.json',output/'input.json');job=json.loads((output/'input.json').read_text())
    assert sha(base/'input.json')==sha(parent/'input.json')and sha(parent/'result.json')==entry['result_sha256']
    summary=dict(case=entry['case'],input_sha256=sha(output/'input.json'),parent_result_sha256=entry['result_sha256'],complete=False,operational_pass=False,H_s=0)
    try:
        bases=read_channels(base,json.loads((base/'result.json').read_text()));parents=read_channels(parent,json.loads((parent/'result.json').read_text()))
        epsilon=json.loads((parent/'noise_envelope.json').read_text());input_s=time.monotonic()-start;begin=time.monotonic()
        result=predict(job,bases,parents,epsilon);update_s=time.monotonic()-begin
        summary.update(complete=result['complete'],operational_pass=True,input_s=input_s,update_s=update_s,forecast=result['forecast'],channels=[],reason='CONDITIONAL_ONE_PASS_SET'if result['complete']else'EMPTY_CONTRACTED_MODEL')
        begin=time.monotonic()
        for i,channel in enumerate(result['channels']):
            name='channel_'+str(i)+'.json.xz';compressed(output/name,channel);summary['channels'].append(dict(channel=i,file=name,sha256=sha(output/name)))
        summary['serialization_s']=time.monotonic()-begin
    except Exception as error:
        if isinstance(error,EnclosureFailure):
            compressed(output/'actual_failure_lp_and_prefix.json.xz',error.details);summary['failure_payload_sha256']=sha(output/'actual_failure_lp_and_prefix.json.xz')
        summary.update(reason='OPERATIONAL_FAILURE',traceback=traceback.format_exc())
    summary['through_result_s']=time.monotonic()-start;save(output/'result.json',summary)
    return dict(case=entry['case'],result_sha256=sha(output/'result.json'),complete=summary['complete'],operational_pass=summary['operational_pass'],update_s=summary.get('update_s'),through_result_s=summary['through_result_s'])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);run=parser.parse_args().run.resolve();root=run.parents[1]
    protocol=json.loads((run/'protocol_before_implementation.json').read_text());parent=Path(protocol['parent_run']);base=Path(protocol['base_run'])
    for group in ['docs_sha256','source_contract_sha256']:
        for name,expected in protocol[group].items():assert sha(root/name)==expected
    for name,expected in json.loads((run/'implementation_freeze.json').read_text())['source_sha256'].items():assert sha(root/name)==expected
    for key in ['parent','base']:
        proof=Path(protocol[key+'_proof']);assert sha(proof)==protocol[key+'_proof_sha256'];assert json.loads(proof.read_text())['pass_']
    assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    for directory in [base,parent]:
        for name,expected in json.loads((directory/'prediction_freeze.json').read_text())['sha256'].items():assert sha(directory/name)==expected
    index=json.loads((parent/'development/index.json').read_text());assert len(index['cases'])==20
    output=run/'development';output.mkdir();results=[];start=time.monotonic()
    with ProcessPoolExecutor(max_workers=4,mp_context=multiprocessing.get_context('spawn'))as pool:
        for future in as_completed([pool.submit(worker,(str(base),str(parent),entry,str(output/entry['case'])))for entry in index['cases']]):
            result=future.result();results.append(result);print(json.dumps(result),flush=True)
    results.sort(key=lambda row:row['case']);save(output/'index.json',dict(cases=results,wall_s=time.monotonic()-start,workers=4,H_s=0))
    assert all(r['complete']and r['operational_pass']for r in results),'all original20 preserved; no replacement cases'


if __name__=='__main__':main()
