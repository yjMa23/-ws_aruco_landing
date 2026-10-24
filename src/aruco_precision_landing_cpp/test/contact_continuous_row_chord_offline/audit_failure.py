"""Read-only fixed-comparison representation floor and inclusive cost ledger; no solver."""
import argparse
from fractions import Fraction as F
import itertools
import json
from pathlib import Path
from verify_row_chord import audit,cohort,cpj,need,finite_tree,dump


def linear_floor(curves,origin,tau,error):
    g=cohort.continuous.geometry;v=g.iv;bounds=g.bounds
    need(len(curves)==6 and len(error)==6 and all(len(pair)==2 and pair[0]<=pair[1]for pair in error),'six ordered position intervals')
    y,r,p=[g.nominal(c,origin,v(tau))[0]for c in curves[3:]];sn=g.mp.iv.sin;cs=g.mp.iv.cos
    normal=[cs(y)*sn(p)+sn(y)*sn(r)*cs(p),-sn(y)*sn(p)+cs(y)*sn(r)*cs(p),-cs(r)*cs(p)]
    floor=F(0);worst=None;count=0
    for x,z in itertools.product((F(-.125),F(.125)),(F(-.132),F(.132))):
        angular=[v(x)*sn(r)+v(z)*sn(p)*cs(r),-v(z)*cs(p),v(x)]
        for corner in itertools.product((0,1),repeat=6):
            delta=[v(F(pair[k])+(g.PAD if k else -g.PAD))for pair,k in zip(error,corner)]
            value=-sum((a*b for a,b in zip(normal,delta[:3])),v(0))+sum((a*b for a,b in zip(angular,delta[3:])),v(0))
            lo,hi=bounds(value);lower=0 if lo<=0<=hi else min(abs(lo),abs(hi));count+=1
            if lower>floor:floor=lower;worst=dict(foot=[float(x),float(z)],corner=list(corner),linear_interval_exact=list(map(str,(lo,hi))))
    return dict(corners=count,floor_exact=str(floor),floor_m=float(floor),worst=worst)


def ledger(records,timing):
    finite_tree([records,timing]);groups=[r for r in records if r['record']=='group'];upper=[r for r in records if r['record']=='upper'];lower=[r for r in records if r['record']=='lower']
    need(len(groups)==4,'all four completed transaction clocks');frame=sum(r['math_ms']for r in groups);backend=1000*sum(r['total_s']for r in upper+lower)
    native=1000*(sum(r['raw']['backend']['total_s']for r in upper if r['raw']['backend_attempted'])+sum(r['phase']['total_s']for r in lower if r['phase_called']))
    core=timing['core_inclusive_ms'];need(0<=native<=backend<=frame<=core,'inclusive disjoint clock ledger')
    return dict(core_inclusive_ms=core,frame_solve_including_callbacks_ms=frame,backend_upper_lower_ms=backend,native_within_backend_ms=native,backend_other_ms=backend-native,frame_other_qr_refresh_callback_encoding_ms=frame-backend,core_outside_frame_ms=core-frame,dom_ms=timing['dom_ms'],frame_alone_over_25ms=frame>25.,source_gate_pass=False)


def diagnose(data,records,timing):
    comp=next(r for r in records if r['record']=='comparison');new=comp['new_cell'];a,b=data['a'],data['b'];need(new['start']==a and new['end']==b,'same fixed cell')
    lower=list(map(F,comp['lower']));upper=list(map(F,comp['upper']));need(all(0<=l<=u for l,u in zip(lower,upper)),'both attained signed endpoint lower bounds')
    # 该小盒只用于固定表示的必要下限；不可作为预测输出或用于控制。
    errors=[[tuple(map(F,pair))for pair in axis]for axis in new['axis_error']];need(errors[2][0]==(-upper[0],upper[1]),'actual signed error interval');errors[2][0]=(-lower[0],lower[1])
    curves=[axis['curve']for axis in data['reference_axes']];floor=linear_floor(curves,data['origin'],F(b),[axis[0]for axis in errors]);optimistic=cohort.continuous.geometry.gap(curves,data['origin'],(F(a),F(b)),errors)
    costs=ledger(records,timing);return dict(fixed_comparison_floor=floor,curvature_only_cannot_pass_fixed_other_five_box=F(floor['floor_exact'])>F(.005),optimistic_endpoint_box_budget_m=float(optimistic),actual_chord_box_budget_m=new['ideal_gap_budget_m'],diagnostic_chord_geometry_slack_m=float(F(new['ideal_gap_budget_m'])-optimistic),cost_ledger=costs,physical_infeasibility_proved=False,new_error_ball_published=False,new_complete_window_executed=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();proof=audit(a.root,a.input,a.actual);need(proof['pass_math'] and proof['development_pass'] is False,'certified stopped original candidate')
    data=json.loads(a.input.read_bytes())
    with (a.actual/'raw.cpj').open('rb')as f:records=[r for _,_,r in cpj.records(f)]
    report=diagnose(data,records,json.loads((a.actual/'native.stderr').read_bytes()));dump(a.output,report);print(report)
