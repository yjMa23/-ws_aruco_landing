#!/usr/bin/env python3
"""Independent NumPy SO3/CA/tube evaluation; GT appears only in this evaluator."""
import argparse
import csv
import gzip
import hashlib
import json
import math
import subprocess
import time
from pathlib import Path

import numpy as np

MEAN = ("tau_s", "px", "py", "pz", "vx", "vy", "vz", "ax", "ay", "az",
        "qw", "qx", "qy", "qz", "wx", "wy", "wz", "alphax", "alphay", "alphaz")
CHANNELS = ("position_m", "velocity_mps", "orientation_rad", "angular_velocity_radps")


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(4*1024*1024), b""):
            h.update(block)
    return h.hexdigest()


def save(path, value):
    with Path(path).open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False); stream.write("\n")


def product(x, y):
    return np.r_[x[0]*y[0]-np.dot(x[1:],y[1:]), x[0]*y[1:]+y[0]*x[1:]+np.cross(x[1:],y[1:])]


def angle(x, y):
    rel = product(x*np.array([1.,-1.,-1.,-1.]), y)
    return 2*math.atan2(np.linalg.norm(rel[1:]), abs(rel[0]))


def advance(x, dt):
    y = x.copy(); y[0] += dt; y[1:4] += x[4:7]*dt+.5*x[7:10]*dt*dt
    y[4:7] += x[7:10]*dt; y[14:17] += x[17:20]*dt
    phi = x[14:17]*dt+.5*x[17:20]*dt*dt; norm = np.linalg.norm(phi)
    if norm < 1e-10:
        exp = np.r_[1., .5*phi]; exp /= np.linalg.norm(exp)
    else:
        exp = np.r_[math.cos(norm/2), phi*(math.sin(norm/2)/norm)]
    y[10:14] = product(exp,x[10:14]); y[10:14] /= np.linalg.norm(y[10:14])
    return y


def propagated(left, right, a, b, dt):
    end = advance(left,.05)
    offset = np.array([np.linalg.norm(end[1:4]-right[1:4]), np.linalg.norm(end[4:7]-right[4:7]),
                       angle(end[10:14],right[10:14]), np.linalg.norm(end[14:17]-right[14:17])])
    b = b+offset; dr=.05-dt; linear=5.+np.linalg.norm(left[7:10]); angular=1.+np.linalg.norm(left[17:20])
    def path(low,high):
        return (high-low)/2*(np.linalg.norm(left[14:17]+left[17:20]*low)+np.linalg.norm(left[14:17]+left[17:20]*high))
    result = np.array([(dr*a[0]+dt*b[0])/.05+.5*linear*dt*dr,
        min(a[1]+linear*dt,b[1]+linear*dr), min(a[2]+3*dt+path(0,dt),b[2]+3*dr+path(dt,.05)),
        min(a[3]+angular*dt,b[3]+angular*dr)])
    return result+2e-12, offset


def truth(profile, times):
    """Independent canonical analytic world for evaluation; never called by builder."""
    n=len(times); p=np.zeros((n,3)); v=np.zeros((n,3)); w=np.zeros((n,3))
    if profile["scene"] in ("constant","combined"):
        velocity=np.array([float(profile[k]) for k in ("vx","vy","vz")]); p+=times[:,None]*velocity;v+=velocity
    if profile["scene"] in ("heave","combined"):
        a,f,phase=[float(profile[k]) for k in ("heave_amp","heave_freq","heave_phase")]
        p[:,2]+=a*np.sin(f*times+phase);v[:,2]+=a*f*np.cos(f*times+phase)
    r=np.zeros(n); pitch=np.zeros(n); rd=np.zeros(n); pd=np.zeros(n)
    if profile["scene"] in ("rollpitch","combined"):
        a,f,phase=[float(profile[k]) for k in ("roll_amp","roll_freq","roll_phase")]
        r=a*np.sin(f*times+phase);rd=a*f*np.cos(f*times+phase)
        a,f,phase=[float(profile[k]) for k in ("pitch_amp","pitch_freq","pitch_phase")]
        pitch=a*np.sin(f*times+phase);pd=a*f*np.cos(f*times+phase)
    sr,cr=np.sin(r/2),np.cos(r/2);sp,cp=np.sin(pitch/2),np.cos(pitch/2)
    q=np.column_stack((-sr*cp,cr*cp,-sr*sp,cr*sp));w[:,0]=rd;w[:,1]=-np.cos(r)*pd;w[:,2]=-np.sin(r)*pd
    return p,v,q,w


def groups(path, numeric):
    current=None; values=[]
    with Path(path).open() as stream:
        for row in csv.DictReader(stream):
            key=(row["episode"],int(row["tick"]))
            if current is not None and key != current:
                yield current, np.array(values); values=[]
            current=key;values.append([float(row[k]) for k in numeric])
    if current is not None:yield current,np.array(values)


def execute(command, directory, name):
    begin=time.monotonic();result=subprocess.run([str(v) for v in command],text=True,capture_output=True)
    save(directory/(name+".command.json"),{"command":[str(v) for v in command],"exit_code":result.returncode,
        "elapsed_s":time.monotonic()-begin,"stdout":result.stdout,"stderr":result.stderr})
    return result


def causal_and_rejection(args, metadata):
    directory=args.export.parent/"sensitivity";directory.mkdir()
    episode=metadata["selected"][0]["episode"];cut=300
    with (args.export/"observations.csv").open() as stream:
        reader=csv.DictReader(stream);fields=reader.fieldnames;rows=[r for r in reader if r["episode"]==episode]
    with (directory/"selected.csv").open("x",newline="") as stream:
        writer=csv.writer(stream,lineterminator="\n");writer.writerow(["episode","epoch"]);writer.writerow([episode,1])
    predictor=args.predictor_binary or args.source.parent.parent/"joint_build/source/synthetic_prediction_dataset"
    assert predictor.is_file()
    prediction_paths=[]
    for mode in ("original","future_changed"):
        path=directory/(mode+"_observations.csv")
        with path.open("x",newline="") as stream:
            writer=csv.DictWriter(stream,fields,lineterminator="\n");writer.writeheader()
            for source in rows:
                row=dict(source)
                if mode=="future_changed" and int(row["tick"])>cut:
                    row["rel_px"]=format(float(row["rel_px"])+.02,".17g")
                writer.writerow(row)
        prediction=directory/(mode+"_predictions.csv")
        r=execute([predictor,"replay-inertial-config",path,prediction,2],directory,mode+"_estimator");assert r.returncode==0
        prediction_paths.append(prediction)
    prefix=[]
    for path in prediction_paths:
        with path.open("rb") as stream:
            header=next(stream);prefix.append(header+b"".join(line for line in stream if int(line.split(b",")[4])<=cut))
    assert prefix[0]==prefix[1]
    original=prediction_paths[0].read_bytes()
    with (args.export/"coarse.csv").open("rb") as stream:
        header=next(stream);sealed=header+b"".join(line for line in stream if line.split(b",",1)[0].decode()==episode)
    assert original==sealed
    # Build only prefix packets from replay data; injected future is never qualified/consumed.
    prefix_paths=[]
    for mode,path in zip(("original","future_changed"),prediction_paths):
        target=directory/(mode+"_prefix.csv")
        with target.open("xb") as stream:stream.write(prefix[0])
        gate=directory/(mode+"_gate.csv")
        with (args.export/"origin_gate.csv").open() as source,gate.open("x") as stream:
            stream.write(next(source))
            stream.writelines(line for line in source if line.split(",")[0]==episode and int(line.split(",")[4])<=cut)
        out=directory/mode;out.mkdir()
        r=execute([args.binary,"--predictions",target,"--gate",gate,"--bounds",args.export/"bounds.csv",
            "--selected",directory/"selected.csv","--output",out],directory,mode+"_packet");assert r.returncode==0
        prefix_paths.append(out)
    assert all(sha(prefix_paths[0]/name)==sha(prefix_paths[1]/name) for name in ("packets.csv","dense.csv","endpoints.csv","coarse.csv"))
    unknown=directory/"unknown_artifact";unknown.mkdir()
    r=execute([args.binary,"--predictions",directory/"original_prefix.csv","--gate",directory/"original_gate.csv",
        "--bounds",args.export/"bounds.csv","--selected",directory/"selected.csv","--output",unknown,
        "--artifact-sha","a"*64],directory,"unknown_artifact");assert r.returncode==0
    unknown_summary=json.loads((unknown/"source_validation.json").read_text())
    assert unknown_summary["accepted"]==0 and unknown_summary["dense_rows"]==0
    assert unknown_summary["status_counts"]=={"UNKNOWN_ARTIFACT_OR_QUALIFICATION":301}
    malformed=directory/"nan_suffix.csv"
    with (directory/"original_prefix.csv").open() as source,malformed.open("x") as stream:
        stream.write(next(source))
        for line in source:
            parts=line.rstrip("\n").split(",")
            if int(parts[4])==30 and float(parts[10])==1.:parts[12]="nan"
            stream.write(",".join(parts)+"\n")
    out=directory/"nan_suffix";out.mkdir()
    r=execute([args.binary,"--predictions",malformed,"--gate",directory/"original_gate.csv",
        "--bounds",args.export/"bounds.csv","--selected",directory/"selected.csv","--output",out],directory,"nan_suffix")
    assert r.returncode==2 and "invalid numeric CSV" in r.stderr
    return {"pass":True,"future_change_first_tick":cut+1,"estimator_prefix_bytes_equal":True,
        "original_replay_matches_sealed_coarse_bytes":True,"same_prefix_packet_dense_endpoint_bytes":True,
        "unknown_artifact_H0_no_dense":True,"NaN_suffix_exit_code":2,"malformed_inputs_outputs_retained":True,
        "injected_future_is_test_only_not_qualified_input":True,"commands":0,"plant_advance":0}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export",type=Path,required=True);parser.add_argument("--source",type=Path,required=True)
    parser.add_argument("--binary",type=Path,required=True);parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--predictor-binary",type=Path,help="Explicit unchanged predictor binary for a separately verified source")
    args=parser.parse_args();begin=time.monotonic();metadata=json.loads((args.export/"metadata.json").read_text())
    grid=np.array([[float(r[k]) for k in CHANNELS] for r in csv.DictReader((args.export/"bounds.csv").open())])
    profiles={r["episode"]:r for r in csv.DictReader((args.source/"episodes.csv").open())}
    packets=list(csv.DictReader((args.export/"packets.csv").open()));assert len(packets)==3005
    coarse=dict(groups(args.export/"coarse.csv",MEAN));dense_iter=iter(groups(args.export/"dense.csv",MEAN+CHANNELS))
    max_mean=0.;max_bounds=0.;max_anchor=np.zeros(4);max_error=np.zeros(4);max_ratio=np.zeros(4);min_margin=np.full(4,np.inf)
    dense_count=accepted=unsupported=0;per_episode={}
    errors_path=args.export.parent/"independent_offgrid_errors.csv.gz"
    with gzip.open(errors_path,"xt",compresslevel=2,newline="") as stream:
        writer=csv.writer(stream,lineterminator="\n");writer.writerow(["episode","tick","tau_s"]+["error_"+k for k in CHANNELS]+list(CHANNELS))
        for packet in packets:
            key=(packet["episode"],int(packet["tick"]));assert key in coarse
            assert int(packet["sequence"])==key[1]+1 and float(packet["origin_time_s"])==1000.+.05*key[1]
            assert packet["real_H_s"]==packet["runtime"]==packet["execution_qualified"]==packet["command_count"]==packet["plant_advance"]=="0"
            per_episode.setdefault(key[0],{"origins":0,"accepted":0,"dense":0,"joint_inside":True});per_episode[key[0]]["origins"]+=1
            if packet["accepted"]!="1":
                unsupported+=1;assert float(packet["H_s"])==0. and int(packet["dense_count"])==0;continue
            accepted+=1;per_episode[key[0]]["accepted"]+=1
            assert packet["supported"]=="1" and packet["observation_time_s"]==packet["origin_time_s"] and float(packet["H_s"])==1.
            actual_key,data=next(dense_iter);assert actual_key==key and data.shape==(201,24)
            c=coarse[key];assert c.shape==(21,20)
            expected=np.zeros((201,24))
            for k in range(201):
                j,sub=divmod(k,10)
                if sub==0:expected[k,:20]=c[j];expected[k,20:]=grid[j]
                else:
                    dt=sub*.005;expected[k,:20]=advance(c[j],dt);expected[k,0]=k*.005
                    expected[k,20:],offset=propagated(c[j],c[j+1],grid[j],grid[j+1],dt);max_anchor=np.maximum(max_anchor,offset)
            difference=np.abs(data-expected);max_mean=max(max_mean,float(np.max(difference[:,:20])));max_bounds=max(max_bounds,float(np.max(difference[:,20:])))
            assert np.all(difference<=1e-12+2e-12*np.abs(expected))
            assert np.array_equal(data[::10,:20],c) and np.array_equal(data[::10,20:],grid)
            times=key[1]*.05+data[:,0];p,v,q,w=truth(profiles[key[0]],times)
            pred=data[:,10:14];scalar=pred[:,0]*q[:,0]+np.sum(pred[:,1:]*q[:,1:],axis=1)
            rv=pred[:,0:1]*q[:,1:]-q[:,0:1]*pred[:,1:]-np.cross(pred[:,1:],q[:,1:])
            errors=np.column_stack((np.linalg.norm(data[:,1:4]-p,axis=1),np.linalg.norm(data[:,4:7]-v,axis=1),
                2*np.arctan2(np.linalg.norm(rv,axis=1),np.abs(scalar)),np.linalg.norm(data[:,14:17]-w,axis=1)))
            assert np.all(errors<=data[:,20:]+1e-12)
            max_error=np.maximum(max_error,np.max(errors,axis=0));max_ratio=np.maximum(max_ratio,np.max(errors/data[:,20:],axis=0))
            min_margin=np.minimum(min_margin,np.min(data[:,20:]-errors,axis=0));dense_count+=201;per_episode[key[0]]["dense"]+=201
            for row,error in zip(data,errors):writer.writerow([key[0],key[1],row[0]]+error.tolist()+row[20:].tolist())
    assert next(dense_iter,None) is None
    endpoint_count=empty=0
    packet_map={(r["episode"],int(r["tick"])):r for r in packets}
    for row in csv.DictReader((args.export/"endpoints.csv").open()):
        key=(row["episode"],int(row["tick"]));j=int(row["index"])+1;endpoint_count+=1
        assert float(row["tau_s"])==.05*j and float(row["position_radius_m"])==grid[j,0] and row["consumer"]=="UNCONSUMED"
        assert abs(float(row["necessary_gap_width_m"])-(.010-2*grid[j,0]))<=1e-15
        if packet_map[key]["accepted"]=="1":assert row["status"]=="ROBUST_GAP_NECESSARY_SET_EMPTY";empty+=1
        else:assert float(row["H_s"])==0.
    assert endpoint_count==60100 and empty==accepted*20 and all(r["origins"]==601 for r in per_episode.values())
    sensitivity=causal_and_rejection(args,metadata)
    report={"pass":True,"imports_tested_mathematics":False,"original_full_source_validation":json.loads((args.export/"source_validation.json").read_text()),
        "selected_origins":3005,"accepted":accepted,"rejected_retained":unsupported,"dense_points":dense_count,"endpoints":endpoint_count,
        "all_accepted_endpoint_necessary_gap_empty":empty,"per_episode":per_episode,
        "max_mean_difference":max_mean,"max_bounds_difference":max_bounds,"actual_right_anchor_max_channel_offset":max_anchor.tolist(),
        "independent_offgrid_max_errors":dict(zip(CHANNELS,max_error.tolist())),"independent_offgrid_max_error_bound_ratio":dict(zip(CHANNELS,max_ratio.tolist())),
        "independent_offgrid_min_margin":dict(zip(CHANNELS,min_margin.tolist())),"sensitivity":sensitivity,
        "analytic_whole_motion_proof":"canonical profile V/A and NED omega/alpha incl rdot*pdot cross term; no GT in builder",
        "continuous_statement":"original joint-grid event implies piecewise continuous tube under declared true whole-motion bounds; 201 sampled points are only an independent numerical check",
        "grid_certificate_continuous_time_qualified":False,"grid_certificate_flag_unchanged":True,
        "source_sha256":metadata["source_sha256"],"error_csv_sha256":sha(errors_path),
        "elapsed_s":time.monotonic()-begin,"consumer":"UNCONSUMED","real_H_s":0,"runtime":False,"execution":False,"commands":0,"plant_advance":0}
    save(args.output,report);print(json.dumps({k:report[k] for k in ("pass","accepted","rejected_retained","dense_points","endpoints","max_mean_difference","max_bounds_difference","elapsed_s")},ensure_ascii=False))


if __name__=="__main__":main()
