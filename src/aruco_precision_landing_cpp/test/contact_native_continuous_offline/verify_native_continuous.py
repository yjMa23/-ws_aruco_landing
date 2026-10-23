"""Independent exact Hermite systems/Bernstein collocation; no C++ weight reuse."""
import argparse,csv,importlib.util,json,lzma,math,os,sys
from fractions import Fraction as F
from pathlib import Path
from continuous_io import load,save,sha,tokens
old=Path(__file__).resolve().parents[1]/'contact_bounded_harmonic_offline';sys.path.append(str(old));spec=importlib.util.spec_from_file_location('native_continuous_exact_reference',old/'verify_continuous_envelope.py');ref=importlib.util.module_from_spec(spec);spec.loader.exec_module(ref)
PAD=F(2e-10);LIMIT=F(1e-9)
def check_fixture(row):
    for a,e in zip(row['anchor'],row['exact']['anchor']):
        for x,y in zip(a,e):
            for rounded,exact in zip(x,y):assert F(rounded[0])<=F(exact[0])<=F(exact[1])<=F(rounded[1])
    for a,e in zip(row['cap'],row['exact']['cap']):
        for x,y in zip(a,e):assert F(x)>=F(y)>=0
    for x,y in zip(row['rate'],row['exact']['rate']):assert F(x)>=F(y)>=0
def verify_case(row,result):
    check_fixture(row);assert result['id']==row['id']and len(result['cells'])==200;maximum=F(0);ball_maximum=0.;anchors=[[[list(map(F,pair))for pair in order]for order in axis]for axis in row['exact']['anchor']];caps=[{k:F(v)for k,v in zip([4,5,6],axis)}for axis in row['exact']['cap']];rates=list(map(F,row['exact']['rate']))
    for index,cell in enumerate(result['cells']):
        period=(F(float(index/200)),F(float((index+1)/200)));assert F(cell['left'])==period[0]and F(cell['right'])==period[1];assert len(cell['error'])==6 and len(cell['balls'])==4;error=[]
        for axis in range(6):
            assert len(cell['error'][axis])==3;current=[]
            for j in range(3):
                exact=ref.independent_cell(anchors[axis],j,period,caps[axis]);lo,hi=map(F,cell['error'][axis][j]);assert lo<=exact[0]<=exact[1]<=hi,(row['id'],index,axis,j,'underbound');extra=max(exact[0]-lo,hi-exact[1]);assert extra<=LIMIT,(row['id'],index,axis,j,'width',float(extra));maximum=max(maximum,extra);current.append(exact)
            error.append(current)
        eta=[[max(map(abs,pair))+PAD for pair in axis]for axis in error]
        for j in [0,1]:
            squared=sum((eta[i][j]**2 for i in range(3)),F(0));actual=F(cell['balls'][j]);assert actual>=0 and actual**2>=squared;lower=math.sqrt(float(squared));extra=max(0.,float(actual)-lower);assert extra<=float(LIMIT);ball_maximum=max(ball_maximum,extra)
        required=[sum((eta[i][0]for i in range(3,6)),F(0)),sum((eta[i][1]for i in range(3,6)),F(0))+(rates[0]+rates[1])*eta[3][0]+rates[1]*eta[4][0]+PAD]
        for actual,exact in zip(cell['balls'][2:],required):
            assert F(actual)>=exact;extra=F(actual)-exact;assert extra<=LIMIT;ball_maximum=max(ball_maximum,float(extra))
    return float(maximum),ball_maximum
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1]
    for name,h in load(r/'implementation_freeze.json')['sha256'].items():assert sha(root/name)==h,name
    for name,h in load(r/'output_freeze.json')['sha256'].items():assert sha(r/name)==h,name
    rows=load(r/'inputs/fixtures.json');assert len(rows)==20;raw=[json.loads(x)for x in lzma.decompress((r/'native_raw.jsonl.xz').read_bytes()).decode().splitlines()];assert len(raw)==40
    lines=(r/'inputs/fixtures.txt').read_text().splitlines();assert [[float(x)for x in line.split()]for line in lines]==[[float(x)for x in tokens(row)]for row in rows];maximum=0.;ball_maximum=0.;timing=[]
    for row,result,clock in zip(rows,raw[::2],raw[1::2]):
        a,b=verify_case(row,result);maximum=max(maximum,a);ball_maximum=max(ball_maximum,b);assert clock['clock_id']==row['id'];assert all(math.isfinite(v)and v>=0 for k,v in clock.items()if k!='clock_id');timing.append(clock);print(json.dumps({'id':row['id'],'cells':200,'maximum_extra_endpoint':a,'maximum_extra_ball':b}),flush=True)
    fields=[k for k in timing[0]if k!='clock_id'];summary={}
    with(r/'timing_samples.csv').open('x')as f:
        w=csv.writer(f);w.writerow(['id','field','seconds'])
        for clock in timing:
            for key in fields:w.writerow([clock['clock_id'],key,repr(clock[key])])
        f.flush();os.fsync(f.fileno())
    for field in fields:
        values=sorted(x[field]for x in timing)
        def q(p):
            x=p*(len(values)-1);a=int(x);return values[a]+(values[min(a+1,len(values)-1)]-values[a])*(x-a)
        summary[field]={'mean_s':sum(values)/len(values),'p95_s':q(.95),'p99_s':q(.99),'max_s':max(values),'deadline_miss_50ms':sum(v>.05 for v in values)}
    cold=[x['construction_s']+x['cold_predict_s']for x in timing];summary['construction_plus_cold_predict']={'mean_s':sum(cold)/20,'max_s':max(cold),'deadline_miss_50ms':sum(v>.05 for v in cold)}
    save(r/'independent_report.json',{'pass_':True,'GT_read':False,'cases':20,'cells':4000,'channel_derivative_intervals':72000,'independent_exact_Hermite_system_Bernstein_collocation':True,'maximum_extra_endpoint':maximum,'maximum_extra_ball':ball_maximum,'limit':1e-9,'H_s':0,'actual_window_or_execution':False});save(r/'timing_summary.json',summary)
if __name__=='__main__':main()
