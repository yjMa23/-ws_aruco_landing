"""Causal algebra-only transfer from the original development observations."""
import argparse,csv,math,os,sys
from pathlib import Path
from incremental_io import load,save,sha
sys.path.append(str(Path(__file__).resolve().parents[1]/'contact_retained_halfspace_offline'))
from retained_halfspace import histories,I
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1];source=root/'build/contact_retained_halfspace_20261019/inputs/observations.csv';protocol=load(r/'protocol_before_code.json');assert sha(source)==protocol['old_file_sha256'][str(source.relative_to(root))]
    raw=list(csv.DictReader(source.open()));assert len(raw)==3005;episodes=list(dict.fromkeys(x['episode']for x in raw));assert len(episodes)==5;frames=[];prefix_receipts=[]
    for episode_id,episode in enumerate(episodes):
        group=[x for x in raw if x['episode']==episode];assert len(group)==601;job=histories(group);maps=[dict(zip(axis['times'],zip(axis['values'],axis['errors'])))for axis in job['axes']];last=None;ends=[];recaptures=set()
        for index,row in enumerate(group):
            if not int(row['available']):continue
            time=float(row['time_s'])
            if last is not None and float((I(4.)*(I(time)-I(last))+I(.020)).hi)>=math.pi:
                recaptures.add(index);ends.append(index-1)
            last=time
        ends.append(600);maps[3]={}
        for end in ends:
            part=histories(group[:end+1])['axes'][3];maps[3].update(zip(part['times'],zip(part['values'],part['errors'])))
        local=[]
        for tick,row in enumerate(group):
            available=int(row['available']);time=float(row['time_s']);values=[maps[j][time][0]for j in range(6)]if available else[0.]*6;errors=[maps[j][time][1]for j in range(6)]if available else[0.]*6
            local.append({'id':len(frames)+len(local),'episode':episode_id,'tick':tick,'time':time,'available':available,'recapture':int(tick in recaptures),'values':values,'errors':errors})
        for tick in [100,300,400,600]:
            original=histories(group[:tick+1]);frozen=root/'build/contact_retained_halfspace_20261019/cases'/(episode+'_'+str(tick))/'input.json';assert load(frozen)==original
            for axis in range(6):
                records=[x for x in local[:tick+1]if x['available']]
                if axis==3:
                    reset=max((x['tick']for x in records if x['recapture']),default=0);records=[x for x in records if x['tick']>=reset]
                assert [x['time']for x in records]==original['axes'][axis]['times'];assert [x['values'][axis]for x in records]==original['axes'][axis]['values'];assert [x['errors'][axis]for x in records]==original['axes'][axis]['errors']
            prefix_receipts.append({'episode':episode,'tick':tick,'parent_input':str(frozen.relative_to(root)),'sha256':sha(frozen)})
        frames.extend(local)
    out=r/'inputs';out.mkdir();save(out/'frames.json',frames)
    with(out/'frames.txt').open('x')as f:
        for row in frames:f.write(' '.join(map(str,[row[k]for k in ['episode','tick','time','available','recapture']]+row['values']+row['errors']))+'\n')
        f.flush();os.fsync(f.fileno())
    save(r/'verified_input_receipt.json',{'pass_':True,'raw_sha256':sha(source),'frames':3005,'visible_frames':sum(x['available']for x in frames),'yaw_recaptures':sum(x['recapture']for x in frames),'parent_prefixes':prefix_receipts,'frames_json_sha256':sha(out/'frames.json'),'frames_text_sha256':sha(out/'frames.txt'),'GT_read':False,'conversion_only_no_fit_or_future_state':True})
    print('ORIGINAL_3005_CAUSAL_TRANSFER_AND_20_PREFIX_MATCH_PASS',flush=True)
if __name__=='__main__':main()
