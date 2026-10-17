"""Reuse the exact original approach harness with explicit coarse recovery insertions."""
import hashlib,json,math,sys
from pathlib import Path
import yaml
HERE=Path(__file__).resolve().parent;PACKAGE=HERE.parents[1];OUT=Path(sys.argv[1]);OUT.mkdir(parents=True,exist_ok=True)
original=HERE.parent/'contact_observed_approach_offline/observed_approach_test.cpp';code=original.read_text();assert hashlib.sha256(original.read_bytes()).hexdigest()=='b6cc5bbef616b77668b6a93b97ef76f0ce4a8d33d0ef68b923c8fcdf014a165c'
config=PACKAGE/'config/px4_aruco_landing.yaml';params=next(iter(yaml.safe_load(config.read_text()).values()))['ros__parameters'];gnss_yaml=PACKAGE.parent/'moving_deck_sim/config/gnss_noisy.yaml';sensor=next(iter(yaml.safe_load(gnss_yaml.read_text()).values()))['ros__parameters']
def literal(x):
 assert math.isfinite(float(x));return format(float(x),'.17g')
header=['#pragma once','namespace aruco_precision_landing_cpp::coarse_config {']
for name,key in [('rendezvous_altitude','rendezvous_altitude_m'),('recovery_rate','descent.recovery_rate_mps'),('z_tolerance','search_z_threshold'),('xy_tolerance','landing_window.enter_horizontal_error_m')]:header.append(f'constexpr double {name}={literal(params[key])};')
for method,typename,mapping in [('gnss','GnssRendezvousParameters',{'fix_timeout_s':'gnss_fix_timeout_s','velocity_timeout_s':'gnss_velocity_timeout_s','stable_duration_s':'gnss_stable_duration_s','max_fix_jump_m':'max_gnss_jump_m','max_target_step_m':'max_target_step_m','max_target_speed_mps':'max_rendezvous_speed_mps','search_offset_m':'search_offset_m','search_point_hold_s':'search_point_hold_s','max_geodetic_range_m':'gnss_max_geodetic_range_m'}),('visual','VisualHandoverParameters',{'handover_duration_s':'visual_handover_duration_s','max_gnss_visual_difference_m':'handover_max_horizontal_difference_m','max_visual_measurement_jump_m':'max_visual_measurement_jump_m','visual_loss_short_timeout_s':'visual_loss_short_timeout_s','visual_loss_long_timeout_s':'visual_loss_long_timeout_s','max_target_speed_mps':'max_rendezvous_speed_mps','max_target_step_m':'max_target_step_m'})]:
 header.append(f'inline {typename} {method}() {{ {typename} p;');header.extend(f'p.{field}={literal(params[key])};'for field,key in mapping.items());header.append('return p;}')
header.append('inline Wgs84Position reference() {return {'+','.join(literal(sensor[k])for k in ['world_origin.latitude_deg','world_origin.longitude_deg','world_origin.elevation_m'])+'};}');header.append('}')
(OUT/'coarse_config.hpp').write_text('\n'.join(header)+'\n')
assert [sensor[k]for k in ['publish_rate_hz','horizontal_noise_std_m','vertical_noise_std_m','velocity_noise_std_mps','latency_ms','packet_drop_probability','random_seed']]==[5.,.8,1.5,.1,100.,0.,1]
patches=[]
def replace(before,after):
 global code
 assert code.count(before)==1,before[:100];code=code.replace(before,after);patches.append(dict(before=before,after=after))
replace('#include "observed_approach_control.hpp"','#include "observed_approach_control.hpp"\n#include "coarse_recovery.hpp"')
# Both paths retain the exact original native export fields and float representation.
begin=code.index('      controls << scene');end=code.index('      const TerminalNominalControl requested',begin);block=code[begin:end]
log=block.replace('position->setpoint','setpoint').replace('output->','output.')
helper='void log_native(std::ostream & controls,int scene,int tick,double now,const FrozenVerticalInput & feedback,\n  const trajectory_setpoint_s & setpoint,const NativeExecutionOutput & output)\n{\n'+log+'}\n'
replace(block,'      log_native(controls,scene,tick,now,feedback,position->setpoint,*output);\n')
replace('/** @brief 单一独立执行器消费原5m初态；GT deck仅供actual约束评价，失败区间不推进。 */',helper+'/** @brief 原实际plant与粗恢复接线；GT deck仍仅评价，不进入恢复控制。 */')
replace('  auto metrics=fresh(','''  const char * gnss_path=std::getenv("CONTACT_OBSERVED_GNSS");require(gnss_path,"missing GNSS input");
  observed_coarse::Recovery coarse(observed_coarse::read_samples(gnss_path,scene));
  auto coarse_events=fresh("scene_"+std::to_string(scene)+"_coarse.jsonl");
  int coarse_commands=0,visual_after_recovery=0;
  auto metrics=fresh(''')
replace('    if (frame.continuous_accepted) {','''    coarse.consume(now);
    const auto recovery_feedback=observed_common::feedback(frame,x,cache,parameters,.5,2.);
    const bool cache_covers_tick=certificate && now>=certificate->begin_s && end<=certificate->end_s;
    const bool allow_visual=coarse.visual_allowed(frame,recovery_feedback.body,had_qualified,cache_covers_tick);
    if (coarse.released_visual()) {descent.reset();}
    if (frame.continuous_accepted && allow_visual) {''')
replace('height_reference=vertical->height_reference_m; had_qualified=true;', 'height_reference=vertical->height_reference_m; had_qualified=true; if(coarse.entries()) {++visual_after_recovery;}')
replace('    if (!may_advance && stop!="ADOPTION_DEADLINE") {','''    if (!may_advance && had_qualified && stop!="ADOPTION_DEADLINE") {
      if (!coarse.active() && !coarse.aborted() && !cache_covers_tick) {coarse.enter(recovery_feedback.body);}
      if (coarse.active()) {
        const auto setpoint=coarse.target(frame,target_xy);
        if (setpoint) {
          auto trial_native=native;
          const auto output=trial_native.update(recovery_feedback.body,*setpoint,.05);
          require(bool(output),"coarse native rejected");
          log_native(controls,scene,tick,now,recovery_feedback,*setpoint,*output);
          const TerminalNominalControl requested{output->collective_thrust_n,output->body_rate_frd_radps};
          const auto control=observed_approach_control(cache,requested);require(bool(control),"coarse projection rejected");
          old=cache;cache=*control;native=trial_native;certificate.reset();certificate_tick=-1;
          target_xy={setpoint->position[0],setpoint->position[1]};
          ++adopted;++coarse_commands;newly_adopted=true;may_advance=true;
          kind=coarse.mode()==observed_coarse::Recovery::Mode::Gnss?"COARSE_RECOVERY":"VISUAL_REACQUIRE";
        }
      }
      if (coarse.aborted()) {stop="COARSE_GNSS_UNAVAILABLE";}
    }
    if (!may_advance && !coarse.aborted() && stop!="ADOPTION_DEADLINE") {''')
# The second elapsed measurement closes the full decision boundary including coarse logging.
replace('    const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();\n    if (elapsed>.05)', '    coarse.log(coarse_events,tick,now);\n    const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();\n    if (elapsed>.05)')
replace('  metrics << "{\\"scene\\":" << scene', '  metrics << "{\\"coarse_commands\\":" << coarse_commands << ",\\"coarse_entries\\":" << coarse.entries()\n    << ",\\"visual_reentries\\":" << coarse.reentries() << ",\\"visual_after_recovery_adopted\\":" << visual_after_recovery\n    << ",\\"scene\\":" << scene')
replace('TEST(ObservedApproach, ActualFiveDevelopmentSourcesUseFiniteCertifiedPrefixes)', 'TEST(ObservedCoarseRecovery, ActualDevelopmentEpisodeRecoversAndReacquires)')
replace('  for (int scene=0;scene<5;++scene) {mission(scene,source);}', '''  const char * value=std::getenv("CONTACT_OBSERVED_SCENE");ASSERT_NE(value,nullptr);
  const std::string selected(value);ASSERT_EQ(selected.size(),1U);const int scene=selected[0]-'0';ASSERT_GE(scene,0);ASSERT_LT(scene,5);
  mission(scene,source);''')
(OUT/'observed_coarse_recovery_test.cpp').write_text(code)
(OUT/'harness_generation.json').write_text(json.dumps(dict(original=str(original),original_sha256=hashlib.sha256(original.read_bytes()).hexdigest(),generated_sha256=hashlib.sha256(code.encode()).hexdigest(),yaml_sha256=hashlib.sha256(config.read_bytes()).hexdigest(),gnss_yaml_sha256=hashlib.sha256(gnss_yaml.read_bytes()).hexdigest(),patches=patches,original_approach_and_baseline_unchanged=True),indent=2)+'\n')
