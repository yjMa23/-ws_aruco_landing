"""Extract immutable source profiles; no solver/gain search and no bag evaluation."""
import argparse, hashlib, json
from pathlib import Path
import yaml

p=argparse.ArgumentParser();p.add_argument('--package',type=Path,required=True);p.add_argument('--manifest',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
config=a.package/'config/px4_aruco_landing.yaml';doc=yaml.safe_load(config.read_text());assert len(doc)==1
values=next(iter(doc.values()))['ros__parameters'];historical=json.loads(a.manifest.read_text())
assert historical['tracking_mode']=='PREDICTION_INFORMED_REFERENCE_MPC'
assert historical['velocity_ff_gain']==.25 and historical['relative_mpc_use_deck_accel_disturbance'] is True
assert values['tracking.adaptive_relative_velocity_gain.enabled'] is True

tracking={
 'max_position_target_speed_mps':'tracking.max_position_target_speed_mps',
 'max_position_target_step_m':'tracking.max_position_target_step_m',
 'velocity_feedforward_gain':'tracking.velocity_feedforward_gain',
 'relative_velocity_gain':'tracking.relative_velocity_gain',
 'gnss_visual_position_gain':'tracking.gnss_visual_position_gain',
 'adaptive_relative_velocity_gain_enabled':'tracking.adaptive_relative_velocity_gain.enabled',
 'max_velocity_feedforward_mps':'tracking.max_velocity_feedforward_mps',
 'max_velocity_feedforward_acceleration_mps2':'tracking.max_velocity_feedforward_acceleration_mps2',
 'max_prediction_age_s':'tracking.max_prediction_age_s'}
for n in ['min_gain','max_gain','acceleration_low_threshold_mps2','acceleration_high_threshold_mps2','max_acceleration_mps2','acceleration_filter_gain']:
 tracking['adaptive_relative_velocity_gain_parameters.'+n]='tracking.adaptive_relative_velocity_gain.'+n
mpc={n:'relative_mpc.'+n for n in ['sample_period_s','horizon_steps','state_weights','terminal_state_weights','control_weights','control_increment_weights','speed_slack_weight','maximum_uav_speed_mps','maximum_acceleration_mps2','maximum_acceleration_increment_mps2','deck_acceleration_disturbance_scale','maximum_speed_slack_mps','maximum_iterations','absolute_tolerance','relative_tolerance','time_limit_s','warm_start_enabled','active_constraint_tolerance']}
reference={'lookahead_s':'prediction_informed_reference.lookahead_s','horizontal_position_trusted_horizon_s':'prediction_informed_reference.horizontal_position_trusted_horizon_s','max_prediction_age_s':'prediction_informed_reference.max_prediction_age_s'}
motion={n:'motion_predictor.'+n for n in ['additional_prediction_horizon_s','max_prediction_horizon_s']}
extras=['relative_mpc.position_state_weight_scale','relative_mpc.velocity_state_weight_scale','relative_mpc.acceleration_feedforward_scale','relative_mpc.use_deck_acceleration_disturbance']
assert values['relative_mpc.acceleration_feedforward_scale']==1. and values['relative_mpc.use_deck_acceleration_disturbance'] is True
keys=sorted(set(list(tracking.values())+list(mpc.values())+list(reference.values())+list(motion.values())+extras))
def literal(x):
 if isinstance(x,bool):return str(x).lower()
 if isinstance(x,list):return 'Eigen::Vector'+str(len(x))+'d{'+','.join(map(str,x))+'}'
 assert isinstance(x,(int,float));return repr(x)
def function(type_name,name,mapping,args='',tail=''):
 return 'inline '+type_name+' '+name+'('+args+')\n{\n  '+type_name+' p;\n'+''.join('  p.'+n+' = '+literal(values[k])+';\n' for n,k in mapping.items())+tail+'  return p;\n}\n'
header='''#pragma once
#include "aruco_precision_landing_cpp/moving_target_tracking_controller.hpp"
#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"
#include "aruco_precision_landing_cpp/prediction_informed_reference.hpp"
#include "aruco_precision_landing_cpp/motion_predictor.hpp"
namespace aruco_precision_landing_cpp { namespace frozen_source_profiles {
'''
header+=function('MovingTargetTrackingParameters','tracking',tracking,'TrackingControlMode mode',
 '  p.mode = mode;\n  if (mode == TrackingControlMode::kPredictionInformedReferenceMpc) {p.velocity_feedforward_gain = '+repr(historical['velocity_ff_gain'])+';}\n')
header+=function('RelativeMpcParameters','mpc',mpc,tail='  p.state_weights.head<2>() *= '+literal(values[extras[0]])+';\n  p.terminal_state_weights.head<2>() *= '+literal(values[extras[0]])+';\n  p.state_weights.tail<2>() *= '+literal(values[extras[1]])+';\n  p.terminal_state_weights.tail<2>() *= '+literal(values[extras[1]])+';\n')
header+=function('PredictionInformedReferenceParameters','reference',reference)
header+=function('MotionPredictorParameters','motion',motion)+'} }\n'
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
data={'scope':'CURRENT_FROZEN_SOURCE_PROFILES_WITH_HISTORICAL_PIRMPC_OVERRIDE','source_parameters':{k:values[k] for k in keys},'historical_pirmpc_velocity_ff_gain':historical['velocity_ff_gain'],'inputs_sha256':{str(config):sha(config),str(a.manifest):sha(a.manifest)},'runtime_parameter_snapshot':False,'native_low_level_runtime_qualified':False,'real_H_s':0}
a.output.mkdir(parents=True,exist_ok=True)
for name,text in [('frozen_source_profiles.hpp',header),('frozen_source_profiles.json',json.dumps(data,indent=2)+'\n')]:
 dest=a.output/name
 if dest.exists():assert dest.read_text()==text, 'refuse stale profile output: '+str(dest)
 else:
  with dest.open('x') as f:f.write(text)
print('Generated/verified',len(keys),'source parameters; historical PIRMPC vff=.25.')
