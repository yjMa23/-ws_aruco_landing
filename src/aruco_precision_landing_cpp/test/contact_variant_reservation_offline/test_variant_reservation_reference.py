"""Preserve all original requests and independently audit variant mathematical semantics."""
import argparse
import hashlib
import json
import re
import importlib.util
import math
import numpy as np
from pathlib import Path


def emit_fixture(args):
    manifest=json.loads(args.manifest.read_text())['members'];rows=[];hashes={};first=[];groups={}
    original_requests=sorted(args.frozen.glob('method_*_tick_*_attempt_*_request.json'))
    assert len(original_requests)==500
    for path in original_requests:
        for p in [path,path.with_name(path.name.replace('_request','_result'))]:
            sha=hashlib.sha256(p.read_bytes()).hexdigest();assert sha==manifest['longest_mission/cases/'+p.name],p
            hashes[p.name]=sha
        m=re.fullmatch(r'method_([567])_scene_([0-4])_tick_(\d+)_attempt_(\d+)_request.json',path.name)
        if not m:continue
        method,scene,cycle,attempt=map(int,m.groups());q=json.loads(path.read_text())['request']
        assert q['variant']==method-4 and q['known_synthetic'] and q['request_time_s']==1000+.05*cycle
        if attempt==0:first.append(len(rows))
        groups.setdefault((method,scene),[]).append((attempt,q['fixed_terminal_time_s'],q['active_steps']))
        rows.append(dict(stem=path.name.removesuffix('_request.json'),method=method,scene=scene,cycle=cycle,
                         sequence=q['request_sequence'],terminal=q['fixed_terminal_time_s'],variant=q['variant'],x=q['x0'],previous=q['previous_control']))
    assert len(rows)==300 and len(first)==15
    rows.sort(key=lambda r:(r['method'],r['scene'],r['cycle'],r['sequence']))
    first=[k for k,r in enumerate(rows) if r['stem'].endswith('_attempt_0')]
    for key,group in groups.items():
        assert len(group)==20 and sorted(n for _,_,n in group)==list(range(1,21))
        path=args.frozen/f'method_{key[0]}_scene_{key[1]}_events.jsonl';sha=hashlib.sha256(path.read_bytes()).hexdigest();assert sha==manifest['longest_mission/cases/'+path.name];hashes[path.name]=sha
    text='#pragma once\n#include <array>\n#include <vector>\n#include <string>\n#include <cstdint>\nstruct FrozenVariantRequest {std::string stem; int method,scene,cycle; std::uint64_t sequence; double terminal; int variant; std::array<double,10> x; std::array<double,4> previous;};\ninline const std::vector<FrozenVariantRequest> frozen_variant_requests{\n'
    for r in rows:
        text+='{"'+r['stem']+'",'+','.join(str(r[k]) for k in ['method','scene','cycle','sequence','terminal','variant'])+', {'+','.join(repr(x) for x in r['x'])+'}, {'+','.join(repr(x) for x in r['previous'])+'}},\n'
    text+='};\ninline const std::array<int,15> frozen_first_indices{'+','.join(map(str,first))+'};\n'
    args.output.write_text(text);(args.output.parent/'frozen_variant_inputs.json').write_text(json.dumps(dict(original_requests=500,variant_requests=300,groups=15,all20_endpoints_preserved=True,source_hashes=hashes),indent=2)+'\n')
    print('SHA-preserved original requests 500; variant groups 15 x all20 endpoints')


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m


def close(a,b,budget=1e-9):
    a,b=np.asarray(a,dtype=float),np.asarray(b,dtype=float);assert a.shape==b.shape and np.isfinite(a).all() and np.isfinite(b).all()
    error=float(np.max(np.abs(a-b)));assert error<=budget,error;return error


def variant_terminal(point,x,a,d,p,variant):
    terminal=point.nominal(np.r_[x,a,a,d,p])[1]
    if variant==1:terminal[36]=1-np.sum((point.rotate(d[6:10]).T@(x[:3]-d[:3]))[:2]**2)/.15**2
    if variant==3:terminal[37:39]=1.
    return terminal


def audit_coverage(path,req,candidate,point,coverage,source):
    saved=json.loads(path.read_text());physics=np.asarray(req['physical33']);state=np.asarray(req['x0']);previous=np.asarray(req['previous_control'])
    errors=[];mins=[];controls=np.asarray(candidate['u']);hold=0;global_cell=0
    for cell in saved['cells']:
        k=cell['hold']-1;left,right=np.asarray(cell['left']),np.asarray(cell['right']);lu,ru=cell['left_use'],cell['right_use']
        assert k==global_cell//10 and cell['hold']==k+1;close(left[:10],state,1e-10);close(left[10:14],controls[k],0.);close(left[14:18],previous,0.)
        close(left[37:70],physics,0.);dt=ru[2]-lu[2];assert 0<dt<=.01
        for row,use in [(left,lu),(right,ru)]:
            source_point=np.asarray(source['points'][int(use[0])]);close(use[2],source_point[0],0.);close(row[18:24],source_point[2:8],0.);close(row[24:28],source_point[8:12],0.)
            close(row[28:31],point.rotate(source_point[8:12]).T@source_point[12:15],1e-12)
            deck_error=source_point[15:19].copy()
            deck_error[3]+=2*math.sin(deck_error[2]/2)*np.linalg.norm(source_point[12:15])
            close(row[74:78],deck_error,1e-15)
            expected_time=max(abs(use[3]-use[2]),abs(use[4]-use[2]))+use[5]+use[6]+abs(use[2]-source_point[0])
            close(row[81],expected_time,1e-15)
        expected=coverage.rk4(state,controls[k],physics,dt);errors.append(close(expected,right[:10],1e-10))
        left_h,right_h=point.reference(left)[1:40],point.reference(right)[1:40]
        fake=dict(left={'use':lu},right={'use':ru});h,curvature=coverage.decimal_curvature(left,right,fake);h=float(h);curvature=np.asarray([float(v) for v in curvature])
        lower=np.minimum(left_h,right_h);lower[:20]-=np.repeat(curvature*h*h/8,5)/np.tile([.2,physics[29],physics[29],physics[30],physics[30]],4)
        la,ra=point.reference(left)[92],point.reference(right)[92];angle=min(math.pi,max(la,ra)+(left[84]+left[88])*h/2)
        lower[36]=min(lower[36],1-(angle/(2*math.pi/3))**2);lower[37:39]=np.minimum(lower[37:39],[.75,1.25]);lower-=1e-9+2e-12*np.abs(lower)
        errors.append(close(lower,cell['path']));errors.append(close(curvature,cell['curvature']));mins.append(lower)
        assert np.max(cell['closure'])<=1e-10
        state=right[:10];global_cell+=1
        if global_cell%10==0:previous=controls[k]
    term=point.reference(np.asarray(saved['terminal_row']))[40:82];term-=1e-9+2e-12*np.abs(term)
    errors.append(close(np.min(mins,axis=0),saved['path']));errors.append(close(term,saved['terminal']))
    assert min(saved['path'])>0 and min(saved['terminal'])>0
    return dict(cells=global_cell,maximum_error=max(errors),path_min=min(saved['path']),terminal_min=min(saved['terminal']))


def replay(args, expected_records=(5,15,20,100,300)):
    assert not args.output.exists();cases=args.build/'cases';records=[];tests=Path(__file__).resolve().parents[1]
    coverage=module('variant_coverage',tests/'contact_approach_offline/test_contact_approach_reference.py');point=coverage.point
    maximum=0.;bound=0;cell_count=0;failed_attempts=[]
    for path in sorted(cases.glob('method_[567]_scene_*_request.json')):
        original=args.frozen/path.name;assert original.exists() and path.read_bytes()==original.read_bytes(),path.name
        name=path.name.removesuffix('_request.json');req=json.loads(path.read_text())['request'];evaluation=json.loads((cases/(name+'_evaluation.json')).read_text());result=json.loads((cases/(name+'_result.json')).read_text())
        assert result['candidate'] is None and evaluation['direct_plant_advances']==0
        record=dict(name=name,status=evaluation['status'],raw=result['raw'],elapsed_s=evaluation['elapsed_s']);witness=cases/(name+'_witness.json')
        if witness.exists():
            w=json.loads(witness.read_text());candidate=w['candidate'];assert w['raw']==0 and w['kkt_max']<=1e-7 and candidate is not None
            assert evaluation['status']==5 and evaluation['witness'];n=req['active_steps'];physical=np.asarray(req['physical33']);x=np.asarray(req['x0']);previous=np.asarray(req['previous_control'])
            nodes=np.asarray(req['deck_nodes'])
            # The saved request preserves the actual forecast; only the generated OCP
            # applies the ablation's initial-node hold. Outer coverage stays actual.
            if req['variant']==2:nodes=np.tile(nodes[0],(n+1,1))
            for k,u in enumerate(candidate['u']):
                u=np.asarray(u);maximum=max(maximum,close(candidate['z'][k],np.r_[x,previous],1e-8));path_h=point.nominal(np.r_[x,u,previous,nodes[k],physical])[0];assert path_h.min()>=-1e-8
                x=coverage.rk4(x,u,physical,.05);previous=u
            maximum=max(maximum,close(candidate['z'][-1],np.r_[x,previous],1e-8));h=variant_terminal(point,np.asarray(candidate['z'][-1][:10]),previous,nodes[-1],physical,req['variant']);assert h.min()>=-1e-8
            for attempt in w['attempts']:
                if 'constraint_lower_bounds' not in attempt:continue
                lower=attempt['constraint_lower_bounds'];assert np.min(lower['path'])>=0 and np.min(lower['terminal'])>=0
                if req['variant']==3:assert lower['terminal'][37]==0 and lower['terminal'][38]==0
                primal=attempt['final_iterate'];z=np.asarray(primal['z']);u=np.asarray(primal['u'])
                path_gap=min(float(np.min(point.nominal(np.r_[z[k,:10],u[k],z[k,10:],nodes[k],physical])[0]-np.asarray(lower['path'][k]))) for k in range(n))
                terminal=variant_terminal(point,z[n,:10],z[n,10:],nodes[-1],physical,req['variant']);terminal_gap=float(np.min(terminal-np.asarray(lower['terminal'])))
                # Failed backend iterates are diagnostics; only raw0 can supply the accepted witness.
                if attempt['raw']!=0:
                    assert attempt is not w['attempts'][-1]
                    failed_attempts.append(dict(name=name,raw=attempt['raw'],path_gap=path_gap,terminal_gap=terminal_gap))
                else:assert path_gap>=-1e-8 and terminal_gap>=-1e-8
            assert w['attempts'][-1]['raw']==0
            m=re.fullmatch(r'method_([567])_scene_(\d)_tick_(\d+)_attempt_\d+',name);source=json.loads((args.frozen/f'common_scene_{m[2]}_tick_{m[3]}.json').read_text())
            if (cases/(name+'_coverage.json')).exists():
                audit=audit_coverage(cases/(name+'_coverage.json'),req,candidate,point,coverage,source);record['coverage']=audit;cell_count+=audit['cells'];maximum=max(maximum,audit['maximum_error'])
            bound+=1
        else:assert not evaluation['witness'] and evaluation['status']!=5
        records.append(record)
    mapping_rows=cases/'mapping_rows.jsonl'
    if mapping_rows.exists():
        for line in mapping_rows.open():
            r=json.loads(line);x,u,d,physical=[np.asarray(r[k]) for k in ('x','u','d','p')]
            base=point.nominal(np.r_[x,u,u,d,physical])[1];maximum=max(maximum,close(base,r['physical']))
            mapped=variant_terminal(point,x,u,d,physical,r['variant']);maximum=max(maximum,close(mapped,r['mapped']))
            assert base[37]<0 and base[38]<0
            if r['variant']==3:assert r['mapped'][37]==1 and r['mapped'][38]==1
    formula_count=0
    for path in sorted(cases.glob('formula_variant_*_formula.json')):
        stem=path.name.removesuffix('_formula.json');q=json.loads((cases/(stem+'_request.json')).read_text())['request'];v=q['variant']
        nominal=json.loads((cases/(stem+'_result.json')).read_text())['candidate'];formula=json.loads(path.read_text());assert nominal is not None
        n=q['active_steps'];physics=np.asarray(q['physical33']);nodes=np.asarray(q['deck_nodes']);minimum=np.asarray(formula['cell_path']).reshape(n,10,39).min(axis=1)
        if v==2:nodes=np.tile(nodes[0],(n+1,1))
        expected=[]
        for k,u in enumerate(nominal['u']):
            g=point.nominal(np.r_[nominal['z'][k][:10],u,nominal['z'][k][10:],nodes[k],physics])[0]
            expected.append(np.maximum(0,g-minimum[k]+1e-7))
        terminal=variant_terminal(point,np.asarray(nominal['z'][-1][:10]),np.asarray(nominal['z'][-1][10:]),nodes[-1],physics,v)
        expected=np.asarray(expected)
        for indices in (slice(0,20),slice(36,39)):
            expected[0,indices]=np.where(minimum[0,indices]>1e-7,0.,expected[0,indices])
        et=np.maximum(0,terminal-np.asarray(formula['terminal_lower'])+1e-7)
        if v==3:et[37:39]=0
        maximum=max(maximum,close(expected,formula['path_bounds']),close(et,formula['terminal_bounds']));formula_count+=1
    if (cases/'static_full_comparison.json').exists():
        full=json.loads((cases/'static_full_comparison.json').read_text());zoh=json.loads((cases/'static_zoh_comparison.json').read_text())
        assert full['candidate']==zoh['candidate'] and full['raw']==zoh['raw']==0
    assert len(records) in expected_records
    if len(records)==20:
        groups={}
        for record in records:
            m=re.fullmatch(r'method_5_scene_(\d)_tick_(\d+)_attempt_0',record['name']);assert m
            groups.setdefault(int(m[1]),[]).append(record)
        assert len(groups)==5 and all(len(group)==4 for group in groups.values())
    if len(records)==300:
        groups={}
        for record in records:
            m=re.fullmatch(r'method_([567])_scene_(\d)_tick_(\d+)_attempt_(\d+)',record['name'])
            groups.setdefault((int(m[1]),int(m[2])),[]).append(int(m[4]))
        assert len(groups)==15 and all(sorted(group)==list(range(20)) for group in groups.values())
    if len(records) in (5,100):
        groups={}
        for record in records:
            m=re.fullmatch(r'method_5_scene_(\d)_tick_(\d+)_attempt_(\d+)',record['name']);assert m
            groups.setdefault(int(m[1]),[]).append(int(m[3]))
        assert len(groups)==5
        assert all(sorted(group)==([0] if len(records)==5 else list(range(20))) for group in groups.values())
    args.output.write_text(json.dumps(dict(requests_identical=len(records),actual_bound=bound,coverage_cells=cell_count,max_independent_error=maximum,variant_formula_count=formula_count,failed_historical_attempts=failed_attempts,records=records,tested_solver_called=False,full_stage_achieved=False,real_H_s=0),indent=2)+'\n');print(dict(requests=len(records),bound=bound,cells=cell_count,max_error=maximum))


def main():
    p=argparse.ArgumentParser();p.add_argument('--emit-fixture',action='store_true');p.add_argument('--frozen',type=Path,required=True);p.add_argument('--manifest',type=Path);p.add_argument('--build',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.emit_fixture:emit_fixture(a)
    else:replay(a)


if __name__=='__main__':main()
