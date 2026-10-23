"""One immutable original20 nominal mapping; no profiles, GT or new LP solves."""
import argparse,hashlib,json,lzma,os,time
from pathlib import Path
from capture_center import centered_channel,forecast


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def save(path,value):
    with path.open('x')as stream:json.dump(value,stream,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--parent-run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    output=args.output.resolve();run=output.parent;protocol=json.loads((run/'protocol_before_implementation.json').read_text())
    parent=args.parent_run.resolve();assert parent.name==Path(protocol['parent_run']).name
    assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    for name,expected in json.loads((parent/'prediction_freeze.json').read_text())['sha256'].items():assert sha(parent/name)==expected
    for name,expected in json.loads((run/'implementation_freeze.json').read_text())['source_sha256'].items():assert sha(run.parents[1]/name)==expected
    index=json.loads((parent/'development/index.json').read_text());assert len(index['cases'])==20 and index['complete']
    output.mkdir();rows=[]
    for entry in index['cases']:
        directory=parent/'development'/entry['case'];record=json.loads((directory/'result.json').read_text())
        assert sha(directory/'result.json')==entry['result_sha256']and record['complete']
        job=json.loads((directory/'input.json').read_text());assert sha(directory/'input.json')==record['input_sha256']
        channels=[];overrides=[];start=time.monotonic()
        for channel in record['channels']:
            path=directory/channel['file'];assert sha(path)==channel['sha256']
            with lzma.open(path,'rt')as stream:c=json.load(stream)
            if c['channel']<3:
                change=centered_channel(c,job['origin']);change.update(parent_file=channel['file'],parent_sha256=channel['sha256'])
                overrides.append(change);c.update(change)
            channels.append(c)
        new_forecast=forecast(channels)
        result=dict(case=entry['case'],parent_result_sha256=entry['result_sha256'],parent_input_sha256=record['input_sha256'],
                    overrides=overrides,forecast=new_forecast,H_s=0,through_mapping_s=time.monotonic()-start)
        target=output/(entry['case']+'.json');save(target,result)
        rows.append(dict(case=entry['case'],file=target.name,sha256=sha(target),position_50ms_m=new_forecast[0]['bounds'][0],through_mapping_s=result['through_mapping_s']))
    save(output/'index.json',dict(cases=rows,parent_prediction_freeze_sha256=protocol['parent_prediction_freeze_sha256'],parent_used=str(parent),H_s=0))
    print(json.dumps(dict(cases=20,mapping_only=True,no_LP_or_GT=True,H_s=0)),flush=True)


if __name__=='__main__':main()
