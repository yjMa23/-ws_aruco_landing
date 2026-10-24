"""Read-only lower floor on any fixed marginal-Taylor budget; never an uncertainty set."""
import argparse
from fractions import Fraction as F
from pathlib import Path
from evidence import HERE,module,hashed,need,dump,cpj
cohort=module('marginal_ceiling_original_reader',HERE/'contact_current_cohort_offline/reader.py')
SHA='cca01cfc30c7fb37396fcc4ea517a146330db788e2388f485ca73c9886e63d92'


def halfwidth_floor(mean,lower_bounds):
    need(len(mean)==3 and len(lower_bounds)==6,'three current derivatives six rigorous lower bounds')
    rho=[min(F(mu)+F(lower_bounds[2*d]),F(lower_bounds[2*d+1])-F(mu)) for d,mu in enumerate(mean)]
    need(all(r>0 for r in rho),'strictly positive symmetric enclosed marginal intervals');return rho


def radius(rho,h):
    need(len(rho)==3 and all(F(x)>0 for x in rho) and F(h)>=0,'positive marginal radii nonnegative elapsed')
    return F(rho[0])+F(h)*F(rho[1])+F(h)**2*F(rho[2])/2


def audit(root):
    data,expected,reference=cohort.bind(root,root/'build/contact_current_cohort_20261024/inputs')
    with hashed(root/'build/contact_current_cohort_20261024/actual/axis2.cpj',SHA).open('rb') as f:records=[v for _,_,v in cpj.records(f)]
    result=cohort.axis_audit(data[2],expected[2],records)
    need(result['complete'] and result['groups']==6 and result['obligations']==564 and all(r['tight'] for r in result['details']),'six full certified z cohorts')
    group=[r for r in records if r['record']=='group'];need([r['id'] for r in group]==list(range(6)),'original derivative sign order')
    axes=reference['reference'];origin=reference['origin'];need(axes[2]['current_time']==origin==1009.65,'fixed original observed clock')
    mean=axes[2]['curve']['mean_pva'];rho=halfwidth_floor(mean,[r['lower'] for r in group]);geometry=cohort.continuous.geometry;cm=cohort.continuous.current_math
    cells=[];runs=[];left=None;old=reference['original_continuous']['cells'];need(len(old)==200,'old all200 cells')
    for k,c in enumerate(old):
        a,b=k/200.,(k+1)/200.;need(c['start']==a and c['end']==b,'same closed cell grid')
        angles=[]
        for j in (4,5):
            lo,hi=cm.reference(axes[j]['curve'],origin,0,(F(a),F(b)));angles.append(geometry.interval(lo-F(2e-10),hi+F(2e-10)))
        low,high=geometry.bounds(-geometry.mp.iv.cos(angles[0])*geometry.mp.iv.cos(angles[1]));normal=F(0) if low<=0<=high else min(abs(low),abs(high))
        r=radius(rho,F(b));floor=r*normal;need(floor<=F(c['ideal_gap_budget_m']),'floor below original complete budget')
        inside=F(origin)+F(b)<=1030;possible=inside and floor<F(.005)
        cells.append(dict(start=a,end=b,vertical_radius_exact=str(r),normal_abs_lower_exact=str(normal),budget_floor_exact=str(floor),budget_floor_m=float(floor),possibly_sufficient=possible))
        if possible:
            if left is None:left=a
            right=b
        elif left is not None:runs.append([left,right]);left=None
    if left is not None:runs.append([left,right])
    longest=max((F(b)-F(a) for a,b in runs),default=F(0))
    return dict(pass_representation_audit=True,original_models=94,complete_groups=6,certificates=564,original_reference_time=origin,rho_exact=list(map(str,rho)),rho=list(map(float,rho)),
                optimistic_possible_runs=runs,optimistic_longest_ceiling_s=float(longest),cannot_meet_original_160ms_gate=longest<F(.160),cells=cells,
                not_a_physical_infeasibility_proof=True,not_an_uncertainty_set=True,no_new_native_calls=True,no_new_complete_candidate_window=True,
                H_s=0,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=audit(a.root);dump(a.output,r)
    print({k:v for k,v in r.items() if k not in ('cells','rho_exact')})
