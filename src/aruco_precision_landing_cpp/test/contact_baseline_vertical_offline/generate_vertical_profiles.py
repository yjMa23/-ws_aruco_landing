"""Read-only YAML extraction; no controller tuning or runtime snapshot claim."""
import argparse, hashlib, json, math
from pathlib import Path
import yaml

p = argparse.ArgumentParser()
p.add_argument('--package', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
source = a.package / 'config/px4_aruco_landing.yaml'
values = next(iter(yaml.safe_load(source.read_text()).values()))['ros__parameters']
groups = {
 'window': ('LandingWindowParameters', 'landing_window', [
  'enter_horizontal_error_m', 'exit_horizontal_error_m', 'enter_relative_speed_mps',
  'exit_relative_speed_mps', 'enter_max_tilt_rad', 'exit_max_tilt_rad', 'max_visual_age_s',
  'minimum_relative_height_m', 'maximum_relative_height_m', 'required_duration_s']),
 'descent': ('RelativeDescentParameters', 'descent', [
  'minimum_test_height_m', 'fast_height_threshold_m', 'slow_height_threshold_m',
  'fast_rate_mps', 'medium_rate_mps', 'slow_rate_mps', 'recovery_height_m',
  'recovery_rate_mps', 'max_reference_tracking_error_m']),
 'final': ('FinalDescentParameters', 'final_descent', [
  'entry_height_m', 'approach_rate_mps', 'contact_rate_mps', 'contact_slowdown_height_m',
  'terminal_descent_entry_height_m', 'minimum_command_height_m', 'maximum_reference_tracking_error_m']),
 'detector': ('TouchdownDetectorParameters', 'touchdown_detector', [
  'px4_status_timeout_s', 'visual_timeout_s', 'low_height_enter_m', 'low_height_exit_m',
  'max_relative_vertical_speed_mps', 'max_uav_vertical_speed_mps', 'max_relative_horizontal_speed_mps',
  'terminal_contact_max_height_m', 'terminal_contact_min_reference_error_m',
  'terminal_contact_max_geometry_gap_m', 'terminal_contact_max_vertical_speed_mps',
  'candidate_required_duration_s'])}
header = '''#pragma once
#include "aruco_precision_landing_cpp/landing_window.hpp"
#include "aruco_precision_landing_cpp/relative_descent_controller.hpp"
#include "aruco_precision_landing_cpp/final_descent_controller.hpp"
namespace aruco_precision_landing_cpp { namespace frozen_vertical_profiles {
'''
selected = {}
for name, (kind, prefix, fields) in groups.items():
 header += 'inline '+kind+' '+name+'() { '+kind+' p;\n'
 for field in fields:
  key = prefix+'.'+field.replace('maximum_reference_tracking_error_m', 'max_reference_tracking_error_m')
  if field.endswith('_tilt_rad'): key = key.replace('_rad', '_deg')
  v = values[key]; selected[key] = v
  if field.endswith('_tilt_rad'): v *= math.pi/180
  header += '  p.'+field+' = '+repr(v)+';\n'
 header += '  return p; }\n'
for name, key in [('rendezvous_height', 'rendezvous_altitude_m'),
 ('vertical_gain', 'vertical_velocity_feedforward.deck_velocity_gain'),
 ('vertical_limit', 'vertical_velocity_feedforward.max_abs_mps')]:
 selected[key] = values[key]; header += 'constexpr double '+name+' = '+repr(values[key])+';\n'
for name, key in [('vertical_enabled','vertical_velocity_feedforward.enabled'),
 ('descent_enabled','descent.enabled'), ('final_enabled','final_descent.enabled')]:
 selected[key] = values[key]; header += 'constexpr bool '+name+' = '+str(values[key]).lower()+';\n'
header += '} }\n'
a.output.mkdir(parents=True, exist_ok=True)
data = {'source':str(source),'sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
 'source_parameters':selected,'runtime_snapshot':False,
 'detector_original_cpp_default_terminal_contact_px4_status_timeout_s':2.0}
for name, content in [('frozen_vertical_profiles.hpp',header),
 ('frozen_vertical_profiles.json',json.dumps(data,indent=2)+'\n')]:
 dest = a.output/name
 if dest.exists(): assert dest.read_text()==content
 else: dest.write_text(content)
print('Frozen vertical source fields:',len(selected))
