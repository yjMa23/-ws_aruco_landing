"""Exact endpoint systems and Bernstein collocation, independent of native coefficients."""
import argparse,csv,json,lzma,math,os,sys
from fractions import Fraction as F
from pathlib import Path
from continuous_io import load,save,sha
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_persistent_forest_offline'))
import independent_reference as ref
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);r=p.parse_args().run.resolve();root=r.parents[1];protocol=load(r/'reference_protocol_before_execution.json')
    for name,h in load(r/'reference_independent_protocol_before_execution.json')['sha256'].items():assert sha(root/name)==h,name
    for name,h in protocol['sha256'].items():assert sha(root/name)==h,name
    for name,h in protocol['parent_snapshots_sha256'].items():assert sha(Path(name))==h,name
    cases=load(r/'reference_input_cases.json');assert sha(r/'reference_input_cases.json')==protocol['cases_sha256']and sha(r/'reference_input.txt')==protocol['text_sha256'];assert sha(r/'reference_raw.jsonl.xz')==load(r/'reference_native_wrapper.json')['raw_sha256'];counts={'curves':0,'C2_endpoint_identities':0,'cell_intervals':0,'point_intervals':0,'high_caps':0};timing=[];max_extra=F(0);max_midpoint_error=F(0)
    with lzma.open(r/'reference_raw.jsonl.xz','rt')as stream:
        for case in cases:
            out=json.loads(stream.readline());clock=json.loads(stream.readline());assert out['id']==clock['clock_id']==case['id'];c=case['curve'];centers=ref.centers(c)
            for piece in range(2):
                for d in range(3):
                    for side in range(2):assert ref.evaluate(ref.coefficients(centers,piece,d),ref.ANCHORS[piece+side])==centers[d][piece+side];counts['C2_endpoint_identities']+=1
            for d,observed in zip([4,5,6],out['caps456']):assert F(observed)>=max(map(abs,ref.interval(c,d,0,1)));counts['high_caps']+=1
            assert F(out['rate'])>=max(map(abs,ref.interval(c,1,0,1)))
            assert len(out['cells'])==200 and len(out['points'])==401
            for k,cell in enumerate(out['cells']):
                left,right=F(float(k/200)),F(float((k+1)/200));assert F(cell['left'])==left and F(cell['right'])==right
                for d,pair in enumerate(cell['range']):
                    expected=ref.interval(c,d,left,right);lo,hi=map(F,pair);assert lo<=expected[0]<=expected[1]<=hi,(case['id'],k,d,'underbound');extra=max(expected[0]-lo,hi-expected[1]);assert extra<F(2e-10),(case['id'],k,d,'extra',float(extra));max_extra=max(max_extra,extra);counts['cell_intervals']+=1
            for k,point in enumerate(out['points']):
                tau=F(float(k/400))
                for d,pair in enumerate(point):
                    exact=ref.scalar(c,d,tau);lo,hi=map(F,pair);assert lo<=exact<=hi;mid=F(float(pair[0]/2.+pair[1]/2.));error=abs(mid-exact);assert error<F(2e-10);max_midpoint_error=max(max_midpoint_error,error);counts['point_intervals']+=1
            counts['curves']+=1;timing.append(clock)
            if case['id']%6==5:print('EXACT_REFERENCE_FRAME_PASS',case['episode'],case['tick'],flush=True)
        assert not stream.readline()
    with(r/'reference_timing_samples.csv').open('x')as out:w=csv.DictWriter(out,fieldnames=timing[0]);w.writeheader();w.writerows(timing);out.flush();os.fsync(out.fileno())
    save(r/'reference_independent_report.json',{'pass_math':True,'counts':counts,'maximum_extra_interval':float(max_extra),'maximum_point_midpoint_error':float(max_midpoint_error),'no_native_coefficients_or_GT_reused':True,'not_full_source_or_controller_qualification':True,'H_s':0});print('REFERENCE120_EXACT_PASS',counts,flush=True)
if __name__=='__main__':main()
