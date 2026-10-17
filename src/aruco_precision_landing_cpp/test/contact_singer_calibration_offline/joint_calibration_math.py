"""Preregistered finite-grid joint episode statistic; no model tuning or real safety claim."""
import numpy as np
SCENES=['static','constant','heave','rollpitch','combined']
def freeze_bounds(episodes,protocol):
 if len(episodes)!=495:raise ValueError('exactly 495 calibration episodes required')
 bounds={};quantiles={};scores={}
 for scene in SCENES:
  rows=[v for v in episodes if v['scene']==scene]
  if len(rows)!=99 or len({v['seed']for v in rows})!=99 or any(v['role']!='calibration' or not v['support_gate_pass']for v in rows):raise ValueError('calibration role/count/support violation')
  scale=np.array(protocol['development_scales_by_scene'][scene],dtype=float)
  if scale.shape!=(21,4)or not np.isfinite(scale).all()or not(scale>0).all():raise ValueError('frozen positive scales')
  values=np.array([v['score']for v in rows]);q=float(np.sort(values)[98])
  if not np.isfinite(values).all()or(values<0).any()or q<=0:raise ValueError('invalid calibration scores')
  scores[scene]=values.tolist();quantiles[scene]=q;bounds[scene]=(scale*q).tolist()
 return dict(quantiles=quantiles,calibration_scores=scores,bounds_by_scene=bounds,global_bounds=np.max(np.array(list(bounds.values())),axis=0).tolist(),rank=99,calibration_per_scene=99,alpha=.01,real_safety_probability=False,model_H_s=0)

def test_episode(result,bounds):
 error=np.array(result['maxima']);b=np.array(bounds)
 if error.shape!=(21,4)or b.shape!=(21,4)or not np.isfinite(error).all()or not np.isfinite(b).all()or(b<0).any():raise ValueError('joint test dimensions/finite')
 violations=error>b
 return dict(joint_inside=bool(not violations.any()),violating_coordinates=int(violations.sum()),violating_indices=np.argwhere(violations).tolist(),support_gate_pass=bool(result['support_gate_pass']))
