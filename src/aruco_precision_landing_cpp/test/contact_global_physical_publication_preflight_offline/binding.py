"""Bind the retained sensor odometry without inventing a command-driven task state."""
import csv
import hashlib
import io
import json
import math
from physical import need

OBS_SHA='08615019eb2c1993fdece5937a5d425cf27a550add0a5144a5ee3577422e4a08'
FRAME_SHA='1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade'


def odometry(rows,episode,tick,time):
    matches=[r for r in rows if r['episode']==episode and int(r['tick'])==tick]
    need(len(matches)==1,'UNIQUE_SENSOR_IDENTITY');r=matches[0];need(float(r['time_s'])==time,'SAME_SENSOR_FRAME_CLOCK')
    fields=('uav_px','uav_py','uav_pz','uav_vx','uav_vy','uav_vz');state=[float(r[k])for k in fields];need(all(map(math.isfinite,state)),'FINITE_SENSOR_ODOMETRY')
    return dict(episode=episode,tick=tick,time_s=time,position=state[:3],velocity=state[3:],source_contract='exact_image_time_body_position',prescribed_coasting_sensor_trajectory=True,command_driven_task_state=None,command_driven_identity_verified=False,necessary_arrival_time_s=None,reason='sensor episode and clock identified; command-driven plant/controller state identity is not established by these pinned observations')


def receipt(root):
    obs=root/'build/contact_retained_halfspace_20261019/inputs/observations.csv';frames=root/'build/contact_current_state_capture_prefix_20261019/inputs/frames.json';names=frames.with_name('prefixes.json');source=root/'src/aruco_precision_landing_cpp/test/synthetic_prediction_offline/synthetic_prediction_dataset.cpp'
    hashes={}
    for path,expected in ((obs,OBS_SHA),(frames,FRAME_SHA)):
        hashes[str(path.relative_to(root))]=hashlib.sha256(path.read_bytes()).hexdigest();need(hashes[str(path.relative_to(root))]==expected,'PINNED_SENSOR_IDENTITY')
    frame=json.loads(frames.read_bytes())[193];need(frame['tick']==193 and frame['episode']==0 and frame['time']==1009.65,'ORIGINAL_DEVELOPMENT193')
    episode=json.loads(names.read_bytes())['episode_names'][frame['episode']]
    for path in (names,source):hashes[str(path.relative_to(root))]=hashlib.sha256(path.read_bytes()).hexdigest()
    result=odometry(csv.DictReader(io.StringIO(obs.read_text())),episode,193,1009.65);result.update(provenance_sha256=hashes,GT_read=False,no_controller_or_plant_run=True);return result
