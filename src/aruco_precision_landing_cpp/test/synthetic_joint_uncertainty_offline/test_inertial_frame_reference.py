#!/usr/bin/env python3
"""Actual replay from equal measured world poses under different current B paths."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from qualify_joint_uncertainty import run, save, sha


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary',type=Path,required=True)
    parser.add_argument('--observations',type=Path,required=True)
    parser.add_argument('--config-id',type=int,required=True)
    parser.add_argument('--actual-native',type=Path,required=True)
    parser.add_argument('--directory',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.directory.mkdir()
    rows=[]
    with args.observations.open() as f:
        reader=csv.DictReader(f);fields=reader.fieldnames;episode=None
        for row in reader:
            if episode is None:episode=row['episode']
            if row['episode']!=episode:break
            rows.append(row)
    actual=list(csv.DictReader(args.actual_native.open()))
    assert len(rows)==301 and actual
    commands=[];outputs=[];input_error=0.
    for mode in ('linear','shifted','dynamic','actual_native'):
        path=args.directory/(mode+'_observations.csv')
        with path.open('x',newline='') as f:
            writer=csv.DictWriter(f,fields,lineterminator='\n');writer.writeheader()
            for source in rows:
                row=dict(source);t=float(row['time_s'])-1000.
                original=np.array([float(row[k]) for k in ('uav_px','uav_py','uav_pz')])
                absolute=original+np.array([float(row[k]) for k in ('rel_px','rel_py','rel_pz')])
                if mode=='linear':body=original;velocity=np.array([.2,-.1,0.])
                elif mode=='shifted':body=original+np.array([10.,-10.,2.]);velocity=np.array([.2,-.1,0.])
                elif mode=='dynamic':
                    body=np.array([.2*t+.5*math.sin(.3*t),-.1*t+.2*math.cos(.2*t),-5+.1*math.sin(.4*t)])
                    velocity=np.array([.2+.15*math.cos(.3*t),-.1-.04*math.sin(.2*t),.04*math.cos(.4*t)])
                else:
                    candidates=[v for v in actual if float(v['time'])<=float(row['time_s'])+1e-12]
                    value=candidates[-1] if candidates else actual[0]
                    body=np.array([float(value[k]) for k in ('px','py','pz')])
                    velocity=np.array([float(value[k]) for k in ('vx','vy','vz')])
                relative=absolute-body
                input_error=max(input_error,float(np.max(np.abs(relative+body-absolute))))
                for k,v in zip(('rel_px','rel_py','rel_pz'),relative):row[k]=format(v,'.17g')
                for k,v in zip(('uav_px','uav_py','uav_pz'),body):row[k]=format(v,'.17g')
                for k,v in zip(('uav_vx','uav_vy','uav_vz'),velocity):row[k]=format(v,'.17g')
                writer.writerow(row)
        prediction=args.directory/(mode+'_predictions.csv')
        commands.append(run([args.binary,'replay-inertial-config',path,prediction,args.config_id]))
        with prediction.open() as f:result=list(csv.DictReader(f))
        outputs.append(result)
    maximum={}
    for mode,values in zip(('linear','shifted','dynamic','actual_native'),outputs):
        assert len(values)==len(outputs[0]);error=0.
        for base,row in zip(outputs[0],values):
            assert all(base[k]==row[k] for k in ('episode','split','scene','seed','tick','valid','update_status','tau_s'))
            numeric=[k for k in row if k not in ('episode','split','scene')]
            error=max(error,max(abs(float(base[k])-float(row[k])) for k in numeric))
        maximum[mode]=error
    assert input_error<=1e-12 and max(maximum.values())<=1e-12
    save(args.output,{'pass':True,'config_id':args.config_id,'same_sensor_noise_current_world_input':True,
        'body_path_input_max_roundoff':input_error,'prediction_max_differences':maximum,
        'source_observation_sha256':sha(args.observations),'actual_native_sha256':sha(args.actual_native),
        'actual_native_path':str(args.actual_native),'budget':1e-12,'scope':'exact aligned B position, virtual inertial origin',
        'real_H_s':0,'commands':commands})
    print(json.dumps({'pass':True,'max':maximum,'input_roundoff':input_error}))


if __name__=='__main__':main()
