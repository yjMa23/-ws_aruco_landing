#!/usr/bin/env python3
"""Summarize actual evaluator traces; physical outcomes do not alter math gates."""
import argparse
import csv
import json
from pathlib import Path

parser=argparse.ArgumentParser()
parser.add_argument('--cases',type=Path,required=True)
parser.add_argument('--independent',type=Path,required=True)
parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args()
independent=json.loads(args.independent.read_text())
assert independent['pass'], 'Do not label an unqualified evaluator run as qualified'
records=[]
for path in sorted(args.cases.glob('*_summary.json')):
    summary=json.loads(path.read_text());stem=path.name[:-13]
    initial=json.loads((args.cases/(stem+'_input.json')).read_text())
    peak_force=penetration=0.;internal=rejects=0;first_x=None
    for line in (args.cases/(stem+'_steps.jsonl')).read_text().splitlines():
        row=json.loads(line)
        peak_force=max(peak_force,max(row['eval']['fn']))
        penetration=max(penetration,-min(point[2] for point in row['eval']['rho']))
        internal+=len(row.get('post_dt',[]));rejects+=row.get('internal_rejected',0)
        if row['first']:
            first_x=row['event_x']
    touched=summary['first_contact']>=0
    inside=touched and initial['window'][0]<=summary['first_contact']<=initial['window'][1]
    if summary['failure']:outcome=summary['failure']
    elif not touched:outcome='NO_TOUCH'
    elif not inside:outcome='WINDOW_OUTSIDE'
    elif summary['settled']:outcome='SURROGATE_SETTLE_CRITERION_MET'
    else:outcome='SURROGATE_NOT_SETTLED'
    records.append(dict(name=summary['name'],h_s=summary['h'],scope='SYNTHETIC_SURROGATE_EVALUATOR_ONLY',
                        actual_steps=summary['actual_steps'],postcontact_internal_steps=internal,
                        numerical_subdivision_rejects=rejects,first_contact_s=summary['first_contact'],
                        inside_registered_window=inside,all_feet_rebound=bool(summary['rebound']),
                        surrogate_settle_predicate=bool(summary['settled']),settled_at_s=summary['settled_at'],
                        max_actual_omega_radps=summary['max_omega'],peak_normal_force_n=peak_force,
                        max_penetration_m=penetration,total_normal_impulse_ns=sum(summary['integral'][:4]),
                        max_energy_error_j=summary['max_energy_error'],outcome=outcome,
                        first_actual_state=first_x,landing_success=None,real_contact=False))
args.output.write_text(json.dumps(dict(records=records,independent_pass=True,goal_achieved=False,
                                      real_contact=False,landing_success=None),indent=2,sort_keys=True)+'\n')
csvpath=args.output.with_suffix('.csv')
with csvpath.open('w') as f:
    writer=csv.DictWriter(f,fieldnames=[k for k in records[0] if k!='first_actual_state'])
    writer.writeheader();writer.writerows({k:v for k,v in row.items() if k!='first_actual_state'} for row in records)
print(json.dumps({'records':len(records),'output':str(args.output),'csv':str(csvpath),'landing_success':None}))
