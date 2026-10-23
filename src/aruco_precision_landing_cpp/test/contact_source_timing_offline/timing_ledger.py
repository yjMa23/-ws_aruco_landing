"""Read every original timing sample without changing model, data, gates, or classifications."""
from pathlib import Path
import argparse
import csv
import hashlib
import importlib.util
import io
import json
import lzma
import math
import os
import struct
import tarfile
import numpy as np

SCENES=('static','constant','heave','rollpitch','combined')
FIELDS=('input_parse_s','producer_s','through_output_s','through_cost_record_s')
MAGIC=b'SELECTED_SOURCE_FRAME_COST_V1\n'
PROTOCOL='a513534ec76f673410b599828853cc51c3f14bc510e091bb075f178ad505cd4d'
ARTIFACT='da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a'


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb')as source:
        for part in iter(lambda:source.read(1024*1024),b''):h.update(part)
    return h.hexdigest()


def save(path,value):
    with Path(path).open('x')as out:
        json.dump(value,out,indent=2,allow_nan=False);out.write('\n');out.flush();os.fsync(out.fileno())


def validate_costs(data):
    if data.shape!=(601,4) or not np.isfinite(data).all() or (data<0).any():
        raise ValueError('exact finite nonnegative 601x4 costs required')
    if (data[:,2]<data[:,0]+data[:,1]).any() or (data[:,3]<data[:,2]).any():
        raise ValueError('nonmonotonic original frame timing')


def parse_csv(payload):
    reader=csv.DictReader(io.StringIO(payload.decode()))
    if reader.fieldnames!=['frame',*FIELDS]:raise ValueError('timing schema changed')
    rows=list(reader)
    if len(rows)!=601 or any(int(row['frame'])!=k for k,row in enumerate(rows)):
        raise ValueError('complete ordered601 timing frames required')
    data=np.array([[float(row[key])for key in FIELDS]for row in rows]);validate_costs(data)
    return data


def original_stats(data):
    result={}
    for column,key in enumerate(FIELDS):
        ms=data[:,column]*1000.
        result[key]=dict(count=len(ms),mean_ms=float(ms.mean()),p95_ms=float(np.quantile(ms,.95)),
                        p99_ms=float(np.quantile(ms,.99)),max_ms=float(ms.max()),miss50=int((ms>50.).sum()))
    return result


def stats(values,deadline=False):
    a=np.array(values)
    result=dict(count=len(a),mean_s=float(a.mean()),p95_s=float(np.quantile(a,.95)),
                p99_s=float(np.quantile(a,.99)),max_s=float(a.max()))
    if deadline:result['above50ms']=int((a>.05).sum())
    return result


def regime(role,seed,parallel_seeds,reserved):
    if role=='calibration':return 'cohort_serial'
    if seed in parallel_seeds:return 'cohort_parallel_4'
    return 'cohort_serial_after_parallel' if seed==reserved else 'cohort_serial_prefix'


def aggregate(chunks,episodes):
    groups={};pipelines={}
    for episode,data in chunks:
        for scene in (episode['scene'],'ALL_SCENES'):
            key='/'.join((episode['regime'],scene,episode['build']))
            groups.setdefault(key,[]).append(data)
    for episode in episodes:
        for scene in (episode['scene'],'ALL_SCENES'):
            key='/'.join((episode['regime'],scene))
            for name,value in episode['costs_s'].items():pipelines.setdefault(key,{}).setdefault(name,[]).append(value)
    return dict(frame_groups={k:{name:stats(np.concatenate(v)[:,j],True)for j,name in enumerate(FIELDS)}for k,v in groups.items()},
                episode_pipeline_groups={k:{name:stats(v)for name,v in fields.items()}for k,fields in pipelines.items()})


def outliers(episode,data):
    return [dict(seed=episode['seed'],scene=episode['scene'],regime=episode['regime'],build=episode['build'],
                 frame=int(k),field=FIELDS[int(j)],seconds=float(data[k,j]))for k,j in np.argwhere(data>.05)]


def selected_payloads(receipt,codec):
    a=receipt['archive'];path=Path(a['path'])
    if sha(path)!=a['sha256']:raise ValueError('archive SHA mismatch')
    raw=codec.decode_bytes(path.read_bytes())
    if hashlib.sha256(raw).hexdigest()!=a['raw_tar_sha256']:raise ValueError('raw tar SHA mismatch')
    manifest={r['name']:r for r in a['rows']}
    if len(manifest)!=len(a['rows']):raise ValueError('duplicate manifest')
    names=['primary/timing.csv','secondary/timing.csv','sensor.exit.json','primary.exit.json','secondary.exit.json']
    result={}
    with tarfile.open(fileobj=io.BytesIO(raw),mode='r:')as tar:
        members=tar.getmembers()
        if len(members)!=len(manifest) or {m.name for m in members}!=set(manifest) or any(
            not m.isfile() or Path(m.name).is_absolute() or '..'in Path(m.name).parts for m in members):
            raise ValueError('literal member identities changed')
        for name in names:
            value=tar.extractfile(name).read();row=manifest[name]
            if len(value)!=row['bytes'] or hashlib.sha256(value).hexdigest()!=row['sha256']:
                raise ValueError('selected member SHA mismatch')
            result[name]=value
    return result


def verify_only(output):
    summary=json.loads((output/'summary.json').read_text());episodes=json.loads((output/'episode_costs.json').read_text())
    chunks=[];misses=[];raw_hash=hashlib.sha256();count=0
    with lzma.open(output/'frame_costs.bin.xz','rb')as ledger:
        magic=ledger.readline();assert magic==MAGIC;raw_hash.update(magic)
        for episode in episodes:
            for build_index,build in enumerate(('primary','secondary')):
                header=ledger.read(16)
                if len(header)!=16:raise ValueError('truncated ledger header')
                role,seed,bi,n=struct.unpack('<IIII',header)
                if (role,seed,bi,n)!=(0 if summary['role']=='calibration'else 1,episode['seed'],build_index,601):
                    raise ValueError('ledger seed/role/build/count changed')
                payload=ledger.read(601*4*8)
                if len(payload)!=601*4*8:raise ValueError('truncated ledger values')
                info=episode['chunks'][build]
                if hashlib.sha256(header+payload).hexdigest()!=info['sha256']:raise ValueError('ledger chunk SHA mismatch')
                data=np.frombuffer(payload,dtype='<f8').reshape(601,4);validate_costs(data)
                if original_stats(data)!=info['original_receipt_timing']:raise ValueError('ledger/original timing mismatch')
                identity=dict(episode,build=build);chunks.append((identity,data));misses.extend(outliers(identity,data))
                raw_hash.update(header);raw_hash.update(payload);count+=601
        if ledger.read(1):raise ValueError('trailing ledger bytes')
    if raw_hash.hexdigest()!=summary['uncompressed_ledger_sha256'] or sha(output/'frame_costs.bin.xz')!=summary['compressed_ledger_sha256']:
        raise ValueError('complete ledger SHA mismatch')
    if aggregate(chunks,episodes)!=summary['statistics']:raise ValueError('ledger aggregate mismatch')
    if misses!=json.loads((output/'outliers.json').read_text()):raise ValueError('outlier identities changed')
    if count!=summary['frame_build_samples'] or len(episodes)!=summary['episodes']:raise ValueError('ledger count mismatch')
    return dict(pass_=True,role=summary['role'],episodes=len(episodes),frame_build_samples=count,
                all_raw_chunks_and_original_stats_equal=True,outlier_records=len(misses),GOAL='ACTIVE')


def audit(parent,parallel,role,output):
    if sha(parent/'prospective_protocol.json')!=PROTOCOL or sha(parent/'calibration_artifact.json')!=ARTIFACT:
        raise ValueError('frozen protocol/artifact mismatch')
    complete=json.loads((parent/(role+'_cohort_completed.json')).read_text())
    index_path=parent/(role+'_case_index.jsonl');rows=[json.loads(line)for line in index_path.read_text().splitlines()]
    n=99 if role=='calibration'else 100;base=1510000000 if role=='calibration'else 1610000000
    expected=[(scene,base+i*100000+rep)for i,scene in enumerate(SCENES)for rep in range(1,n+1)]
    if (complete['episodes']!=len(expected) or complete['role']!=role or complete['protocol_sha256']!=PROTOCOL
        or complete['case_index_sha256']!=sha(index_path) or [(r['scene'],r['seed'])for r in rows]!=expected):
        raise ValueError('full exact ordered cohort not completed')
    dispatch=json.loads((parallel/'dispatch_manifest.json').read_text());parallel_seeds={j['seed']for j in dispatch['jobs']}
    reserved=dispatch['reserved_for_original']['seed']
    codec_path=Path(__file__).resolve().parents[1]/'contact_singer_calibration_offline/literal_codec.py'
    spec=importlib.util.spec_from_file_location('codec',codec_path);codec=importlib.util.module_from_spec(spec);spec.loader.exec_module(codec)
    output.mkdir(exist_ok=False);episodes=[];chunks=[];misses=[];raw_hash=hashlib.sha256()
    with lzma.open(output/'frame_costs.bin.xz','xb',preset=3)as ledger:
        ledger.write(MAGIC);raw_hash.update(MAGIC)
        for index,row in enumerate(rows):
            receipt_path=Path(row['receipt'])
            if sha(receipt_path)!=row['receipt_sha256']:raise ValueError('receipt SHA mismatch')
            receipt=json.loads(receipt_path.read_text())
            if (receipt['seed']!=row['seed'] or receipt['scene']!=row['scene'] or receipt['role']!=role or
                receipt['protocol_sha256']!=PROTOCOL or receipt.get('artifact_sha256')!=(ARTIFACT if role=='test'else None) or
                receipt['archive']['path']!=row['archive'] or
                receipt['archive']['sha256']!=row['archive_sha256'] or receipt['pass']!=row['statistical_pass'] or
                not receipt['independent_full_restored_replay_equal'] or
                not receipt['actual_restore']['all_full_files_actually_written_fsynced_reread']):
                raise ValueError('original case identity or actual restore flags mismatch')
            payloads=selected_payloads(receipt,codec)
            case_regime=regime(role,row['seed'],parallel_seeds,reserved)
            label=f"{role}_{row['scene']}_{row['replica']:03d}"
            wrapper_path=parent/(label+'.exit.json');wrapper=json.loads(wrapper_path.read_text())
            if wrapper['exit_code']!=(0 if receipt['pass']else 1) or sha(parent/(label+'.log'))!=wrapper['log_sha256']:
                raise ValueError('original wrapper classification/log changed')
            costs={name:float(receipt[name])for name in ['evaluation_s','archive_and_restore_s','restored_replay_s','total_s']}
            costs['wrapper_elapsed_s']=wrapper['elapsed_s']
            for stage in ('sensor','primary','secondary'):
                process=json.loads(payloads[stage+'.exit.json'])
                if process['exit_code']!=0:raise ValueError('successful receipt contains failed process')
                if stage in receipt['processes'] and receipt['processes'][stage]!=process:raise ValueError('process/receipt mismatch')
                for key in ('wall_s','user_cpu_s','system_cpu_s'):costs[stage+'_'+key]=float(process[key])
            if any(not math.isfinite(v) or v<0 for v in costs.values()):raise ValueError('invalid pipeline cost')
            episode=dict(seed=row['seed'],scene=row['scene'],role=role,regime=case_regime,costs_s=costs,
                receipt_sha256=row['receipt_sha256'],archive_sha256=row['archive_sha256'],
                wrapper_command_sha256=sha(parent/(label+'.command.json')),wrapper_exit_sha256=sha(wrapper_path),
                wrapper_log_sha256=wrapper['log_sha256'],statistical_pass=receipt['pass'],chunks={})
            for bi,build in enumerate(('primary','secondary')):
                data=parse_csv(payloads[build+'/timing.csv'])
                if original_stats(data)!=receipt['timing'][build]:raise ValueError('original timing statistics differ')
                header=struct.pack('<IIII',0 if role=='calibration'else 1,row['seed'],bi,601);packed=data.astype('<f8').tobytes()
                ledger.write(header);ledger.write(packed);raw_hash.update(header);raw_hash.update(packed)
                episode['chunks'][build]=dict(sha256=hashlib.sha256(header+packed).hexdigest(),original_receipt_timing=receipt['timing'][build])
                identity=dict(episode,build=build);chunks.append((identity,data));misses.extend(outliers(identity,data))
            episodes.append(episode)
            progress=dict(role=role,completed=index+1,target=len(rows),pid=os.getpid(),GOAL='ACTIVE')
            temporary=output/'audit_progress.tmp';temporary.write_text(json.dumps(progress)+'\n');temporary.replace(output/'audit_progress.json')
            if (index+1)%25==0:print(json.dumps(progress),flush=True)
    with (output/'frame_costs.bin.xz').open('rb')as stream:os.fsync(stream.fileno())
    save(output/'episode_costs.json',episodes);save(output/'outliers.json',misses)
    save(output/'summary.json',dict(pass_=True,role=role,episodes=len(episodes),frame_build_samples=len(episodes)*601*2,
       statistics=aggregate(chunks,episodes),original_cohort_statistical_pass=complete['pass_'],
       preserved_statistical_failures=sum(not e['statistical_pass']for e in episodes),
       original_cohort_elapsed_s=complete['elapsed_s'],uncompressed_ledger_sha256=raw_hash.hexdigest(),
       compressed_ledger_sha256=sha(output/'frame_costs.bin.xz'),case_index_sha256=sha(index_path),
       protocol_sha256=PROTOCOL,artifact_sha256=ARTIFACT,codec_sha256=sha(codec_path),reader_sha256=sha(__file__),
       memory_decode_of_previously_actual_restored_episodes=True,new_per_episode_disk_restore=False,
       full_upstream_controller_or_WCET_qualified=False,H_s=0,real_safety_probability=False,GOAL='ACTIVE'))
    result=verify_only(output);save(output/'ledger_reread_verified.json',result);return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--parent',type=Path);parser.add_argument('--parallel',type=Path)
    parser.add_argument('--role',choices=('calibration','test'));parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--verify-only',action='store_true');args=parser.parse_args()
    result=verify_only(args.output)if args.verify_only else audit(args.parent,args.parallel,args.role,args.output)
    print(json.dumps(result),flush=True)
