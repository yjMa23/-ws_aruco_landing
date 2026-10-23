"""Run the frozen 20 development prefixes, preserving every channel and failure."""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
import hashlib,json,lzma,multiprocessing,os,shutil,time,traceback
from pathlib import Path
from lifted_enclosure import EnclosureFailure,solve
from bounded_harmonic import trajectory


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def save(path,value):
    with path.open('x')as stream:
        json.dump(value,stream,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
def compressed(path,value):
    start=time.monotonic()
    with lzma.open(path,'xt',preset=1)as stream:
        json.dump(value,stream,allow_nan=False);stream.write('\n')
    with path.open('rb')as stream:os.fsync(stream.fileno())
    return time.monotonic()-start


def worker(task):
    source,output=map(Path,task);output.mkdir();start=time.monotonic()
    shutil.copy2(source,output/'input.json');job=json.loads(source.read_text())
    summary=dict(case=source.parent.name,input_sha256=sha(source),raw_supported=job['raw_supported'],
                 H_s=0,channels=[],operational_pass=True,complete=False)
    channels=[];math_s=0.;serialization_s=0.
    try:
        if not job['raw_supported']:
            summary['reason']='RAW_SOURCE_UNSUPPORTED'
        else:
            for channel,(values,noise)in enumerate(zip(job['values'],job['noise'])):
                model_start=time.monotonic()
                result=solve(job['times'],values,noise,channel,job['origin'])
                channel_s=time.monotonic()-model_start;math_s+=channel_s
                filename='channel_'+str(channel)+'.json.xz'
                output_s=compressed(output/filename,result);serialization_s+=output_s
                summary['channels'].append(dict(channel=channel,file=filename,sha256=sha(output/filename),
                    complete=result['complete'],reason=result.get('reason','COMPLETE'),math_s=channel_s,
                    serialization_s=output_s,nodes=len(result['nodes'])))
                channels.append(result)
            summary['complete']=all(c['complete']for c in channels)
            summary['reason']='CONDITIONAL_DEVELOPMENT_SET'if summary['complete']else'INCOMPLETE_CHANNEL'
    except Exception as error:
        summary.update(operational_pass=False,reason='OPERATIONAL_FAILURE',traceback=traceback.format_exc())
        math_s+=time.monotonic()-model_start
        if isinstance(error,EnclosureFailure):
            filename='failure_channel_'+str(channel)+'.json.xz'
            serialization_s+=compressed(output/filename,error.details)
            summary['failure_evidence']=dict(file=filename,sha256=sha(output/filename))
    summary.update(forecast=trajectory(channels)if summary['complete']else None,
                   math_s=math_s,channel_serialization_s=serialization_s,through_result_s=time.monotonic()-start)
    save(output/'result.json',summary)
    receipt=dict(case=source.parent.name,directory=str(output),complete=summary['complete'],
                 operational_pass=summary['operational_pass'],math_s=math_s,
                 through_result_s=summary['through_result_s'],result_sha256=sha(output/'result.json'))
    save(output/'receipt.json',receipt)
    return receipt


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--original-run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    output=args.output.resolve();run=output.parent;root=run.parents[1]
    protocol=json.loads((run/'protocol_before_implementation.json').read_text())
    for name,expected in protocol['original_inputs'].items():assert sha(Path(name))==expected
    for name,expected in protocol['method_doc_sha256'].items():assert sha(root/name)==expected
    freeze=json.loads((run/'implementation_freeze.json').read_text())
    for name,expected in freeze['source_sha256'].items():assert sha(root/name)==expected
    inputs=sorted((args.original_run/'cases').glob('*/input.json'));assert len(inputs)==20
    output.mkdir();start=time.monotonic();results=[]
    with ProcessPoolExecutor(max_workers=4,mp_context=multiprocessing.get_context('spawn'))as pool:
        for future in as_completed([pool.submit(worker,(str(path),str(output/path.parent.name)))for path in inputs]):
            result=future.result();results.append(result);print(json.dumps(result),flush=True)
    results.sort(key=lambda row:row['case'])
    save(output/'index.json',dict(cases=results,workers=4,wall_s=time.monotonic()-start,
        operational_pass=all(row['operational_pass']for row in results),complete=all(row['complete']for row in results),H_s=0))
    if not all(row['complete']for row in results):raise RuntimeError('original 20 matrix incomplete; all inputs and failures preserved')


if __name__=='__main__':main()
