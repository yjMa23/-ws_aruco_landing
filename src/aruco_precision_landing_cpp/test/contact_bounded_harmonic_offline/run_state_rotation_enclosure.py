"""Original20 development RHS updates; solver workers never open profiles or GT."""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
import hashlib,json,lzma,multiprocessing,os,shutil,time,traceback
from pathlib import Path
from state_rotation_enclosure import predict


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def save(path,value):
    with path.open('x')as stream:json.dump(value,stream,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
def compressed(path,value):
    with lzma.open(path,'xt',preset=1)as stream:json.dump(value,stream,allow_nan=False);stream.write('\n')
    with path.open('rb')as stream:os.fsync(stream.fileno())


def worker(task):
    parent,entry,output=task;directory=Path(parent)/'development'/entry['case'];output=Path(output);output.mkdir()
    start=time.monotonic();shutil.copy2(directory/'input.json',output/'input.json');job=json.loads((directory/'input.json').read_text())
    record=json.loads((directory/'result.json').read_text());assert sha(directory/'result.json')==entry['result_sha256']and record['complete']
    summary=dict(case=entry['case'],input_sha256=sha(output/'input.json'),parent_result_sha256=entry['result_sha256'],H_s=0,complete=False,operational_pass=False)
    try:
        channels=[]
        for item in record['channels']:
            path=directory/item['file'];assert sha(path)==item['sha256']
            with lzma.open(path,'rt')as stream:channels.append(json.load(stream))
        parse_s=time.monotonic()-start;model_start=time.monotonic();result=predict(job,channels);math_s=time.monotonic()-model_start
        summary.update(complete=result['complete'],operational_pass=True,reason='CONDITIONAL_UPDATED_SET'if result['complete']else result['reason'],
                       input_s=parse_s,update_s=math_s,channels=[],forecast=result['forecast'])
        save(output/'noise_envelope.json',result['epsilons'])
        output_start=time.monotonic()
        for i,channel in enumerate(result['channels']):
            filename='channel_'+str(i)+'.json.xz';compressed(output/filename,channel)
            summary['channels'].append(dict(channel=i,file=filename,sha256=sha(output/filename)))
        summary['serialization_s']=time.monotonic()-output_start
    except Exception:
        summary.update(reason='OPERATIONAL_FAILURE',traceback=traceback.format_exc())
    summary['through_result_s']=time.monotonic()-start;save(output/'result.json',summary)
    return dict(case=entry['case'],result_sha256=sha(output/'result.json'),complete=summary['complete'],operational_pass=summary['operational_pass'],
                update_s=summary.get('update_s'),through_result_s=summary['through_result_s'])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);args=parser.parse_args();run=args.run.resolve();root=run.parents[1]
    protocol=json.loads((run/'protocol_before_implementation.json').read_text());parent=Path(protocol['parent_run'])
    for group in ['docs_sha256','source_contract_sha256']:
        for name,expected in protocol[group].items():assert sha(root/name)==expected
    for name,expected in json.loads((run/'implementation_freeze.json').read_text())['source_sha256'].items():assert sha(root/name)==expected
    assert sha(Path(protocol['parent_proof']))==protocol['parent_proof_sha256']
    proof=json.loads(Path(protocol['parent_proof']).read_text());assert proof['pass_']and proof['complete_20']
    assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    for name,expected in json.loads((parent/'prediction_freeze.json').read_text())['sha256'].items():assert sha(parent/name)==expected
    index=json.loads((parent/'development/index.json').read_text());assert len(index['cases'])==20
    output=run/'development';output.mkdir();results=[];start=time.monotonic()
    with ProcessPoolExecutor(max_workers=4,mp_context=multiprocessing.get_context('spawn'))as pool:
        for future in as_completed([pool.submit(worker,(str(parent),entry,str(output/entry['case'])))for entry in index['cases']]):
            result=future.result();results.append(result);print(json.dumps(result),flush=True)
    results.sort(key=lambda row:row['case'])
    save(output/'index.json',dict(cases=results,wall_s=time.monotonic()-start,workers=4,H_s=0,parent_prediction_freeze_sha256=protocol['parent_prediction_freeze_sha256']))
    assert all(row['complete']and row['operational_pass']for row in results),'all original20 results preserved; no case replaced'


if __name__=='__main__':main()
