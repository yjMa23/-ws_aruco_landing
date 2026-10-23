"""Independent nominal mapping, exact full-box cover, matrix coherence and GT errors."""
import argparse,csv,hashlib,importlib.util,json,lzma,os
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from independent_replay import design
from verify_forecast_consistency import check


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def load(path):return json.loads(path.read_text())
def verify_mapping(channels,record,origin):
    assert len(record['overrides'])==3
    for i,override in enumerate(record['overrides']):
        old=channels[i];nominal=override['nominal'];assert override['channel']==i and override['target_horizon']==.05
        midpoint=(F(old['lower'][0][0])+F(old['upper'][0][0]))/2
        expected_offset=float(midpoint-F(old['mean'][0][0]));assert override['offset']==expected_offset
        assert nominal['frequency']==old['nominal']['frequency']
        assert nominal['parent_phase_value']==old['nominal']['phase_value']
        assert nominal['coefficient'][1:]==old['nominal']['coefficient'][1:]
        assert nominal['coefficient'][0]==float(F(old['nominal']['coefficient'][0])+F(expected_offset))
        for j in range(3):
            expected=[float(design(origin+tau-old['reference'],nominal['frequency'],j)@nominal['coefficient'])for tau in [.05,.25,1.]]
            np.testing.assert_allclose(override['mean'][j],expected,atol=1e-12,rtol=0)
        np.testing.assert_array_equal(override['mean'][1:],old['mean'][1:])
        assert abs(F(override['mean'][0][0])-midpoint)<F(1e-12)
        old.update(override)
    for k,forecast in enumerate(record['forecast']):
        check(channels,forecast,k)
        radius=[[max(abs(F(c['lower'][j][k])-F(c['mean'][j][k])),abs(F(c['upper'][j][k])-F(c['mean'][j][k])))for j in range(3)]for c in channels]
        for derivative in [0,1]:
            square=sum((radius[i][derivative]**2 for i in range(3)),F(0));bound=F(forecast['bounds'][derivative])
            assert bound>=0 and bound*bound>=square
            assert float(bound*bound-square)<1e-12
        expected=[radius[3][0]+radius[4][0],radius[3][1]+radius[4][1]+abs(F(channels[4]['mean'][1][k]))*radius[3][0]]
        for value,bound in zip(expected,forecast['bounds'][2:]):assert F(bound)>=value and F(bound)-value<F(1e-12)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--parent-run',type=Path)
    parser.add_argument('--parent-report',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();run=args.run.resolve();protocol=load(run/'protocol_before_implementation.json')
    index=load(run/'development/index.json');parent=args.parent_run or Path(index['parent_used']);proof=load(args.parent_report)
    assert proof['pass_']and proof['complete_20']and len(proof['cases'])==20
    assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    for name,expected in load(parent/'prediction_freeze.json')['sha256'].items():assert sha(parent/name)==expected
    for name,expected in load(run/'prediction_freeze.json')['sha256'].items():assert sha(run/name)==expected
    profiles={p['episode']:p for p in csv.DictReader((parent/'evaluation/canonical_profiles.csv').open())}
    spec=importlib.util.spec_from_file_location('parent_truth',parent/'evaluation/reader_truth.py')
    truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    parent_rows={row['case']:row for row in proof['cases']};rows=[];nodes=0;all_inside=True
    assert len(index['cases'])==20
    for entry in index['cases']:
        path=run/'development'/entry['file'];assert sha(path)==entry['sha256'];record=load(path)
        directory=parent/'development'/entry['case'];old=load(directory/'result.json');job=load(directory/'input.json')
        assert sha(directory/'result.json')==record['parent_result_sha256']and sha(directory/'input.json')==record['parent_input_sha256']
        p=parent_rows[entry['case']];assert p['complete']and p['operational_pass']
        for k,prediction in enumerate(old['forecast']):assert p['truth'][k]['bounds']==prediction['bounds']
        channels=[]
        for item in old['channels']:
            channel_path=directory/item['file'];assert sha(channel_path)==item['sha256']
            with lzma.open(channel_path,'rt')as stream:c=json.load(stream)
            nodes+=len(c['nodes']);channels.append(c)
        for change in record['overrides']:assert change['parent_sha256']==old['channels'][change['channel']]['sha256']
        verify_mapping(channels,record,job['origin'])
        gp,gv,gq,gw=truth.profile_truth(profiles[job['episode']],np.array([job['origin']+t for t in [.05,.25,1.]]))
        errors=[]
        for k,f in enumerate(record['forecast']):
            error=[np.linalg.norm(np.array(f['p'])-gp[k]),np.linalg.norm(np.array(f['v'])-gv[k]),
                   (Rotation.from_quat(np.roll(f['q'],-1)).inv()*Rotation.from_quat(np.roll(gq[k],-1))).magnitude(),np.linalg.norm(np.array(f['w'])-gw[k])]
            inside=all(float(e)<=b for e,b in zip(error,f['bounds']));all_inside=all_inside and inside
            errors.append(dict(tau=f['tau'],errors=list(map(float,error)),bounds=f['bounds'],inside=inside))
        rows.append(dict(case=entry['case'],truth=errors,position_50ms_within_original_5mm=record['forecast'][0]['bounds'][0]<=.005))
    assert nodes==proof['nodes']
    scene_gate={scene:any(row['position_50ms_within_original_5mm']for row in rows if '_'+scene+'_'in row['case'])for scene in ['static','constant','heave','rollpitch','combined']}
    report=dict(pass_=all_inside,development_continue_gate=all_inside and all(scene_gate.values()),scene_5mm_gate=scene_gate,cases=rows,
                parent_proof_sha256=sha(args.parent_report),parent_nodes_verified=nodes,nominal_and_exact_full_box_cover_verified=True,
                all_60_forecasts_matrix_coherent=True,GT_only_in_evaluation=True,real_time_qualified=False,H_s=0,landing_success=None)
    with args.output.open('x')as stream:json.dump(report,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    print(json.dumps({k:v for k,v in report.items()if k!='cases'}),flush=True)
    return 0 if report['development_continue_gate']else 1


if __name__=='__main__':raise SystemExit(main())
