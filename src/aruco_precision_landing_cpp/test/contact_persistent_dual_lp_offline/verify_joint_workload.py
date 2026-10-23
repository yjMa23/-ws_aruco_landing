"""Second read-only implementation: no import from the census or solver."""
import argparse
from collections import Counter,defaultdict
from fractions import Fraction
import hashlib
import json
import lzma
from pathlib import Path
import time


def digest(path):
    h=hashlib.sha256()
    with path.open('rb')as stream:
        for chunk in iter(lambda:stream.read(1048576),b''):h.update(chunk)
    return h.hexdigest()


def field_bytes(text):
    decoder=json.JSONDecoder();out=Counter();wanted={'weights','library_weights','library_to_canonical','basis','basis_rows','primal','q'}
    def skip(i):
        while i<len(text)and text[i].isspace():i+=1
        return i
    def visit(i):
        i=skip(i)
        if text[i]=='{':
            i=skip(i+1)
            while text[i]!='}':
                key,i=decoder.raw_decode(text,i);i=skip(i);assert text[i]==':';start=skip(i+1)
                if key in wanted:
                    value,i=decoder.raw_decode(text,start);assert type(value)is list
                    out[key]+=len(text[start:i].encode())
                else:i=visit(start)
                i=skip(i)
                if text[i]==',':i=skip(i+1)
                else:assert text[i]=='}'
            return i+1
        if text[i]=='[':
            i=skip(i+1)
            while text[i]!=']':
                i=skip(visit(i))
                if text[i]==',':i=skip(i+1)
                else:assert text[i]==']'
            return i+1
        return decoder.raw_decode(text,i)[1]
    assert skip(visit(0))==len(text)
    return out


def check_groups(groups,record,axis_leaves):
    details={tuple(g['context']):g for g in record['groups_detail']};members=0;possible=set();eliminated=0
    assert len(groups)==len(details)==record['groups']
    occurrences=Counter();upper_owners=set()
    for context,rows in groups.items():
        assert set(rows)==axis_leaves[context[0]]
        low=max(x[0]for x in rows.values());high=max(x[1]for x in rows.values())
        keep=sorted(k for k,v in rows.items()if v[1]>=low);top=sorted(k for k,v in rows.items()if v[1]==high)
        d=details[context];assert all(lo<=hi for lo,hi in rows.values())
        assert keep==sorted(d['candidate_owners'])and top==sorted(d['upper_owners'])
        assert Fraction(d['max_lower_exact'])==low and Fraction(d['max_upper_exact'])==high
        members+=len(rows);eliminated+=len(rows)-len(keep);possible.update(keep);upper_owners.update(top);occurrences.update(keep)
    assert members==record['members']and eliminated==record['provably_below_other_expression_lower']
    assert members-eliminated==record['candidate_owner_memberships']and len(possible)==record['unique_candidate_owner_leaves']
    assert len(upper_owners)==record['unique_recorded_upper_owner_leaves']
    assert {str(k):v for k,v in occurrences.items()}==record['candidate_owner_occurrences']


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',type=Path,required=True);parser.add_argument('--run',type=Path,required=True)
    args=parser.parse_args();root=args.root.resolve();run=args.run.resolve();start=time.perf_counter()
    frozen=json.loads((run/'before_execution.json').read_text())['files']
    assert all(digest(root/p)==h for p,h in frozen.items())
    report=json.loads((run/'audit_report.json').read_text());count=Counter();sizes=Counter();cases=0;supports=0;phases=0
    with (root/'build/contact_persistent_lp_full_20261023/actual_battery/raw.jsonl').open()as stream:
        for line in stream:
            r=json.loads(line)
            if r.get('record')!='joint_result':continue
            sizes.update(field_bytes(line));cases+=1;supports+=len(r['supports']);phases+=r['phase']is not None
            for prefix,proofs in (('phase',[]if r['phase']is None else[r['phase']]),('support',r['supports'])):
                for p in proofs:
                    for key in('weights','library_weights'):
                        count[prefix+'_'+key+'_entries']+=len(p[key]);count[prefix+'_'+key+'_zero']+=p[key].count(0.)
                        count[prefix+'_'+key+'_nonzero']+=len(p[key])-p[key].count(0.)
    w=report['workload'];assert cases==w['counts']['cases']==2182 and supports==15340 and phases==1088
    assert dict(sizes)==w['array_value_bytes']and all(v==w['counts'][k]for k,v in count.items())
    axis_leaves=defaultdict(set);base=root/'build';models={}
    with lzma.open(base/'contact_direction_matched_support_20261023/models.jsonl.xz','rt')as stream:
        for line in stream:
            m=json.loads(line)
            if m.get('record')=='model':models[m['index']]=m;axis_leaves[m['key'][1]].add(m['index'])
    groups=defaultdict(dict);folder=base/'contact_direction_matched_support_20261023'
    proofs=json.loads((folder/'certified_complete_independent_report.json').read_text())['proofs']
    with lzma.open(folder/'certified_complete_raw.jsonl.xz','rt')as stream:
        for x,p in zip(map(json.loads,stream),proofs):
            c=x['context'];key=tuple(c[k]for k in('axis','derivative','branch','sign','control'));leaf=c['leaf'];assert leaf not in groups[key]
            groups[key][leaf]=(Fraction(p['lower_exact'])+Fraction(x['objective_pad'])+Fraction(x['additive'][1]),Fraction(x['upper']))
    check_groups(groups,report['continuous_control_owners'],axis_leaves)
    groups=defaultdict(dict)
    for folder in(base/'contact_direct_future_support_20261023',base/'contact_endpoint_curvature_envelope_20261023'):
        proofs=json.loads((folder/'independent_report.json').read_text())['support_proofs']
        with lzma.open(folder/'direction_native.jsonl.xz','rt')as stream:
            for x,p in zip(map(json.loads,stream),proofs):
                request=x['input'];leaf=request['model']['index'];key=(models[leaf]['key'][1],request['sign'],request['tau']);assert leaf not in groups[key]
                groups[key][leaf]=(Fraction(p['lower_exact'])+Fraction(x['output']['additive'][1]),Fraction(p['upper_error_exact']))
    check_groups(groups,report['endpoint_owners'],axis_leaves)
    assert all(digest(root/p)==h for p,h in frozen.items())
    result=dict(pass_readonly_review=True,counts_and_original_array_bytes_recomputed=True,all_groups_recomputed=True,
        files_unchanged=True,no_LP_QR_source_or_GT=True,audit_sha256=digest(run/'audit_report.json'),wall_s=time.perf_counter()-start,
        source_gate_pass=False,full_offline_goal_pass=False)
    with (run/'independent_review.json').open('x')as out:json.dump(result,out,indent=2);out.write('\n')
    print(json.dumps(result))


if __name__=='__main__':main()
