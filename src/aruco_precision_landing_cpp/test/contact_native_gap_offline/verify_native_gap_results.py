"""Independent 80-digit interval gap proof plus existing independent full39/42 reference."""
import argparse,csv,hashlib,json,lzma,math,os,sys,time
from collections import Counter
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from native_gap_math_reference import gap_reference,contain,bounds
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_uncertainty_offline'))
from test_contact_uncertainty_reference import reference,nominal,rotate

PARAM=np.r_[1.5,9.81,.025,.03,.045,0.,0.,0.,.02,-.01,.03,0.,0.,.227,0.,0.,0.,-.125,-.132,.227,.125,-.132,.227,-.125,.132,.227,.125,.132,.227,1.2,1.2,.15,.0001]

def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def old_row(v):return np.r_[v[:31],np.zeros(6),PARAM,v[31:39],v[47:51],v[39:47]]
def check_selected(row):
    for prefix,size in [('path',39),('terminal',42)]:
        result=row[prefix];base=row['base_'+prefix];mean=row['nominal_'+prefix];assert len(result)==len(base)==len(mean)==size
        for j in range(size):
            foot=j//5 if j<20 and j%5==0 else (j-20 if prefix=='terminal'and 20<=j<24 else None)
            if foot is None:assert result[j]==base[j];continue
            lo,hi=map(F,row['gap'][foot]);exact=lo/F(.2)if j<20 else(F(.01)-hi)/F(.01);limit=min(F(mean[j]),max(F(base[j]),exact));actual=F(result[j]);assert F(base[j])<=actual<=limit;assert float(limit-actual)<=1e-11*(1.+abs(float(limit)))
    values=row['path']+row['terminal'];feasible=all(x>1e-9+2e-12*abs(x)for x in values);resolved=feasible or any(x<-(1e-9+2e-12*abs(x))for x in values);assert row['feasible']==feasible and row['resolved']==resolved

def perturb_gap(v,errors):
    theta=np.array(v[51:54])+np.array(errors[3:]);rz=Rotation.from_euler('z',theta[0]).as_matrix();rx=Rotation.from_euler('x',theta[1]).as_matrix();ry=Rotation.from_euler('y',theta[2]).as_matrix();rd=np.diag([1.,-1.,-1.])@rz@rx@ry;rb=Rotation.from_quat(np.r_[v[7:10],v[6]]).as_matrix();dt=v[50];pu=np.array(v[:3])+np.array([v[31]+v[39]*dt,0.,0.]);rb=Rotation.from_rotvec(np.array([0.,v[33]+v[41]*dt,0.])).as_matrix()@rb;pd=np.array(v[18:21])+np.array(errors[:3])+np.array([0.,v[43]*dt,0.]);rd=Rotation.from_rotvec(np.array([v[45]*dt,0.,0.])).as_matrix()@rd;feet=[]
    for x,y in [(-.125,-.132),(.125,-.132),(-.125,.132),(.125,.132)]:feet.append(float(rd[:,2]@(pu+rb@(np.array([x,y,.227])-np.array([.02,-.01,.03]))-pd)))
    return feet

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for name in ['implementation_freeze.json','benchmark_protocol_before_execution.json','independent_protocol_before_execution.json']:
        for path,h in load(r/name)['sha256'].items():assert sha(root/path)==h,path
    assert load(r/'verified_input_receipt.json')['pass_'];data=load(r/'frame_inputs/fixtures.json.xz');assert len(data['records'])==8060;statuses=Counter();counts=Counter();samples=[];scenes={};max_base_error=0.;point_checks=0;matrix_samples=0;start=time.monotonic();rng=np.random.RandomState(9187)
    with lzma.open(r/'native_raw.jsonl.xz','rt')as stream:
        for index,line in enumerate(stream):
            row=json.loads(line);fixture=data['records'][index];assert row['id']==fixture['id']==index;v=fixture['values'];statuses[str(row['status'])]+=1;assert row['whole_call_s']>=row['total_s']>=0
            samples.append({'id':index,'case_index':fixture['case_index'],'variant':fixture['variant'],'status':row['status'],'total_s':row['total_s'],'whole_call_s':row['whole_call_s']})
            if row['status']!=0:
                assert not row['valid']and not row['feasible']and all(x is None for x in row['path']+row['terminal']);continue
            assert row['valid']and row['base_valid'];gap,pbound,rbound=gap_reference(v);assert bounds(pbound)[1]<=F(v[35])and bounds(rbound)[1]<=F(v[37]);contain(row['gap'],gap);point_checks+=1
            reference_row=old_row(v);expected=reference(reference_row);nom_p,nom_t,_=nominal(reference_row);actual=np.array(row['base_path']+row['base_terminal']);error=float(np.max(np.abs(actual-expected[1:82])));max_base_error=max(max_base_error,error);assert np.allclose(actual,expected[1:82],atol=1e-9,rtol=1e-11),(index,error);assert np.allclose(row['nominal_path'],nom_p,atol=1e-9,rtol=1e-11)and np.allclose(row['nominal_terminal'],nom_t,atol=1e-9,rtol=1e-11);check_selected(row)
            errors=np.array(v[54:66]).reshape(6,2);points=[errors[:,0]+rng.rand(6)*(errors[:,1]-errors[:,0])]
            if index%64==0:points+=[errors[np.arange(6),[(k>>j)&1 for j in range(6)]]for k in range(64)]
            for error in points:
                truth=perturb_gap(v,error);matrix_samples+=1
                assert all(lo-1e-9<=x<=hi+1e-9 for (lo,hi),x in zip(row['gap'],truth)),index
            case=data['cases'][fixture['case_index']]['case'];scene=case.split('_')[2];summary=scenes.setdefault(scene,Counter());summary['accepted_math_points']+=1
            if fixture['variant']=='constructed_elevated5m':assert not row['feasible'];counts['elevated_accepted_but_terminal_rejected']+=1
            elif fixture['variant']=='constructed_aligned':
                counts['aligned_base_feasible']+=row['base_feasible'];counts['aligned_native_feasible']+=row['feasible'];summary['constructed_native_feasible_inside_task']+=int(row['feasible']and fixture['inside_original_task'])
            else:counts['clock1ms_accepted_math_points']+=1
            if index%1000==0:print(json.dumps({'records_processed':index+1,'accepted_exact_gap_points':point_checks,'elapsed_s':time.monotonic()-start}),flush=True)
    assert len(samples)==8060
    with(r/'timing_samples.csv').open('x')as f:
        writer=csv.DictWriter(f,fieldnames=list(samples[0]));writer.writeheader();writer.writerows(samples);f.flush();os.fsync(f.fileno())
    def stats(values):
        a=np.array(values);return dict(samples=len(a),mean_s=float(a.mean()),P95_s=float(np.percentile(a,95)),P99_s=float(np.percentile(a,99)),max_s=float(a.max()),over50ms=int(np.count_nonzero(a>.05)))
    result={'pass_':True,'source_fixed_times':8020,'total_constructed_cases':8060,'all_constructed_not_executed':True,'statuses':dict(statuses),'exact80digit_interval_gap_points':point_checks,'exact_gap_foot_intervals':4*point_checks,'full39_42_old_independent_reference_points':point_checks,'maximum_old_reference_error':max_base_error,'all_other39_42_components_bit_identical':True,'direct_perturbed_matrix_samples_regression_only':matrix_samples,'counts':dict(counts),'by_scene':{k:dict(v)for k,v in scenes.items()},'statistics':{k:stats([x[k]for x in samples])for k in ['total_s','whole_call_s']},'scope':'ACTUAL_POINT_MATH_INCLUDING_BASE_AND_GAP; NOT_SOURCE_WINDOW_SOLVER_ADOPTION_PLANT_OR_CONTACT','H_s':0,'full_source_gate_pass':False,'landing_success':None,'goal_status':'ACTIVE'}
    with args.output.open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(result),flush=True)
if __name__=='__main__':main()
