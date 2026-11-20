"""Bind only original physical inputs and objective directions for the new algorithm."""
from pathlib import Path
from fractions import Fraction as F
import hashlib
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_owned_rowset_endpoint_offline'))
    import reader as prior
finally:
    sys.path[:]=_saved
need=prior.need


def inputs(root):
    prepared,metadata=prior.inputs(root);data=metadata['data'];batches,_=prior.current_proposals(root/'build/contact_joint_proposal_capture_20261024/proposals.jsonl');index=prior.checked(root/'docs/results/CONTACT_GLOBAL_POSITION_PUBLICATION_EVIDENCE_INDEX.json','b1f6ab1a0352615ff30f93e0ab97f78836b9709c3eb16faa32f377728b8afa6a');mapping=prior.checked(Path(index['execution_manifest']['path']).parent/'owner_map.json',prior.old.OWNER_SHA);models=[];meta={}
    for m in (m for a in data['axes']for m in a['models']):
        key=tuple(m['key']);coefficient=None
        if m['spec']['harmonic']:
            source=batches[key];qs=[]
            for j in (2,3):
                for sign in (-1.,1.):q=[0.]*7;q[j]=sign;qs.append(q)
            coefficient=dict(problem=source['problem'],revision=source['rhs_revision'],queries=qs);meta[m['id']]=source
        position=dict(problem=m['problem'],revision=m['revision'],queries=[metadata['queries'][m['id'],j]['q']for j in range(4)])
        models.append(dict(id=m['id'],axis=m['axis'],generation=1,observed=m['observed'],coefficient=coefficient,position=position))
    need(len(models)==275 and sum(4 for m in models if m['coefficient']is not None)==1088,'ALL_COEFFICIENT_AND_POSITION_INPUTS');metadata['coefficient_sources']=meta
    return dict(kind='working_set_full_P_necessary193',models=sorted(models,key=lambda m:m['id']),owners=mapping['owners']),metadata
