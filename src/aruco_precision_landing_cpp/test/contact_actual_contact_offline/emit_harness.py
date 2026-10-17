"""Exact new live-execution insertions; preserve the original common harness."""
from pathlib import Path
import hashlib,json,sys
here=Path(__file__).resolve().parent;original=here.parent/'contact_common_mission_offline/contact_common_mission_test.cpp';raw=original.read_bytes();assert hashlib.sha256(raw).hexdigest()=='0bcdd227cadc11a3e371ffabcb011814929ee84eef89ddc7a9f6beee5b637479'
code=raw.decode();patches=[]
def replace(before,after):
    global code
    assert code.count(before)==1,before[:100];code=code.replace(before,after);patches.append(dict(before=before,after=after))
replace('#include <functional>','#include <functional>\n#include "contact_continuation.hpp"')
replace('  double period_time_s = time;','''  double period_time_s = time;
  actual_contact::Trace contact_trace(name,initial,c.model,c.deck,c.epoch,cache,old,cache_time,adopted);
  bool contact_continuation=false;int continuation_commands=0;
  std::optional<double> capture_deadline;std::uint64_t actual_hold_stage=0;
  auto contact_periods=fresh(name+"_contact_cycle_timing.csv");
  contact_periods << "cycle,now,whole_s,continuation,contacted,thread_cpu_s,voluntary_context_switches,involuntary_context_switches,minor_faults,major_faults,through_cost_record_s\\n";''')
replace('  const auto advance = [&](double end, const std::string & kind) {','''  const auto advance = [&](double end, const std::string & kind) {
    ++actual_hold_stage;
    events << "{\\"kind\\":\\"ACTUAL_HOLD_BEGIN\\",\\"stage\\":" << actual_hold_stage << ",\\"time\\":" << time
      << ",\\"end\\":" << end << ",\\"adoption\\":" << adopted << ",\\"cache_time\\":" << cache_time << ",\\"u\\":";
    emit(events,TerminalNominalModel::pack_control(cache));events << ",\\"previous\\":";emit(events,TerminalNominalModel::pack_control(old));events << "}\\n";''')
replace('    old = cache;\n  };','''    events << "{\\"kind\\":\\"ACTUAL_HOLD_END\\",\\"stage\\":" << actual_hold_stage << ",\\"time\\":" << time
      << ",\\"adoption\\":" << adopted << "}\\n";
    old = cache;
  };''')
replace('    auto in = feedback(data,x,cache,cycle); const auto position = approach.update(in);','''    actual_contact::PeriodTiming contact_period(contact_periods,start,cycle,now,contact_continuation,contact_trace);
    auto in = feedback(data,x,cache,cycle); const auto position = approach.update(in);''')
begin=code.index('      const double b = std::min(end,time+.005), dt = b-time;');end=code.index('      steps << "{\\"a\\":',begin)
before=code[begin:end]
replace(before,'''      const auto millisecond=std::llround((time-1000.)/.001)+1;
      const double b=std::min(end,1000.+millisecond*.001),dt=b-time;ASSERT_GT(dt,0.);
      PostcaptureStep actual_step;
      if(!contact_trace.step(x,cache,old,time,dt,adopted,cache_time,producer,actual_hold_stage,&actual_step)){
        stopped=true;stop="POSTCAPTURE_NUMERICAL_FAILURE";ADD_FAILURE()<<actual_step.failure;break;
      }
      const auto next=actual_step.next.physical;
      TerminalContinuousEvaluation m;
      ASSERT_TRUE(TerminalContinuousPlant::evaluate(next,cache,old,c.model,c.deck,b-1000.,&m));
      if(!actual_step.next.contacted){EXPECT_LE(actual_step.exact_error,1e-10);}
''')
replace('    if (proposed && position.after == FrozenVerticalState::TestHeight) {entered = true;}', '''    if(contact_continuation){
      ASSERT_TRUE(capture_deadline);
      if(now>=*capture_deadline+1.){stop="POSTCAPTURE_SURROGATE_COMPLETE";stopped=true;record_control_period(false,false);break;}
      refresh(now,true,false);ASSERT_EQ(owner.state(),RuntimeControlOwnershipState::APPROACH_CONTROL);
      if(!postcapture_command(data,0,.05)){record_control_period(false,false);break;}++continuation_commands;
      if(!close_control_period()){break;}
      advance(std::min(end,*capture_deadline+1.),"POSTCAPTURE_NORMAL_FEEDBACK");continue;
    }
    if (proposed && position.after == FrozenVerticalState::TestHeight) {entered = true;}''')
replace('      if (continued && result.state == ContactWindowState::COMMIT) {','''      if(result.state==ContactWindowState::COMMIT && result.terminal_time_s){
        if(capture_deadline){ASSERT_DOUBLE_EQ(*capture_deadline,*result.terminal_time_s);}else{capture_deadline=result.terminal_time_s;}
        contact_trace.capture(*capture_deadline);
      }
      if (continued && result.state == ContactWindowState::COMMIT) {''')
replace('        ASSERT_TRUE(owner.recovery_confirmed());','''        ASSERT_TRUE(owner.recovery_confirmed());
        if(capture_deadline && now>=*capture_deadline && terminal_count>0 &&
          result.reason=="fixed contact time exhausted without touchdown qualification"){
          ASSERT_TRUE(task.acknowledge_recovery(owner,at(now+.020)));
          active=false;recovering=false;contact_continuation=true;
          events << "{\\"kind\\":\\"POSTCAPTURE_POSITION_ACK\\",\\"time\\":" << time
            << ",\\"capture_Tc\\":" << *capture_deadline << ",\\"fixed_end\\":" << *capture_deadline+1.
            << ",\\"owner\\":" << int(owner.state()) << ",\\"generation\\":" << task.generation() << "}\\n";
          if(!postcapture_command(data,4,.03)){record_control_period(false,false);break;}++continuation_commands;
          if(!close_control_period()){break;}
          advance(std::min(end,*capture_deadline+1.),"POSTCAPTURE_NORMAL_FEEDBACK");continue;
        }''')
replace('  const auto before_export = TerminalNominalModel::pack_state(x);','''  EXPECT_TRUE(contact_trace.finish(time,stop,continuation_commands));
  const auto before_export = TerminalNominalModel::pack_state(x);''')
replace('const auto governed = slew_recovery_control(cache,requested,dt,owner.recovery_confirmed());',
  'const auto governed = actual_contact::bounded_actual_position_control(cache,requested,dt,owner.recovery_confirmed());')
replace('    adopt(requested,"NATIVE_POSITION");','''    const bool position_source=owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL || owner.state()==RuntimeControlOwnershipState::TERMINAL_READY;
    const auto governed=actual_contact::bounded_actual_position_control(cache,requested,dt,position_source);
    events << "{\\"kind\\":\\"POSITION_ACTUATOR_CONTROL\\",\\"time\\":" << time << ",\\"hold_s\\":" << dt
      << ",\\"confirmed\\":" << position_source << ",\\"requested\\":";emit(events,TerminalNominalModel::pack_control(requested));
    events << ",\\"previous\\":";emit(events,TerminalNominalModel::pack_control(cache));events << ",\\"governed\\":";
    if(governed){emit(events,TerminalNominalModel::pack_control(*governed));}else{events << "null";}events << "}\\n";
    if(!governed){stopped=true;stop="POSITION_ACTUATOR_REJECTED";return;}
    adopt(*governed,"NATIVE_POSITION");''')
replace('  for (int cycle = 0; cycle < 600 && !stopped; ++cycle) {','''  const auto postcapture_command=[&](const ContactWindowInput & source,std::size_t point,double hold) {
    const auto & packet=source.forecast.packet;
    if(!packet.prediction_valid || packet.epoch!=c.epoch || point>=packet.points.size() ||
      std::abs(packet.origin_time_s+packet.points[point].mean.relative_time_s-time)>1e-10)
    {stopped=true;stop="POSTCAPTURE_SOURCE_REJECTED";return false;}
    const auto & mean=packet.points[point].mean;TerminalDeckNode deck;
    deck.position_ned_m=mean.position_ned_m;deck.velocity_ned_mps=mean.velocity_ned_mps;
    deck.orientation_deck_up_to_ned=mean.orientation_deck_to_ned;
    deck.angular_velocity_deck_radps=mean.orientation_deck_to_ned.conjugate()*mean.angular_velocity_ned_radps;
    const auto omega=contact_trace.measured_omega();
    const auto requested=actual_contact::normal_feedback_request(x,omega,deck,c.model);
    const bool confirmed=owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL;
    const auto u=requested?actual_contact::bounded_actual_position_control(cache,*requested,hold,confirmed):std::nullopt;
    Eigen::Matrix<double,13,1> measured;measured.head<10>()=TerminalNominalModel::pack_state(x);measured.tail<3>()=omega;
    events << "{\\"kind\\":\\"POSTCAPTURE_FEEDBACK_CONTROL\\",\\"time\\":" << time << ",\\"hold_s\\":" << hold
      << ",\\"source_origin\\":" << packet.origin_time_s << ",\\"source_sequence\\":" << packet.sequence
      << ",\\"source_point\\":" << point << ",\\"source_time\\":" << packet.origin_time_s+mean.relative_time_s
      << ",\\"confirmed\\":" << confirmed << ",\\"measured\\":";emit(events,measured);
    events << ",\\"deck_p\\":";emit(events,deck.position_ned_m);events << ",\\"deck_v\\":";emit(events,deck.velocity_ned_mps);
    events << ",\\"deck_q\\":";emit(events,std::array<double,4>{deck.orientation_deck_up_to_ned.w(),deck.orientation_deck_up_to_ned.x(),deck.orientation_deck_up_to_ned.y(),deck.orientation_deck_up_to_ned.z()});
    events << ",\\"deck_omega\\":";emit(events,deck.angular_velocity_deck_radps);
    events << ",\\"previous\\":";emit(events,TerminalNominalModel::pack_control(cache));events << ",\\"requested\\":";
    if(requested){emit(events,TerminalNominalModel::pack_control(*requested));}else{events << "null";}
    events << ",\\"governed\\":";if(u){emit(events,TerminalNominalModel::pack_control(*u));}else{events << "null";}events << "}\\n";
    if(!u){stopped=true;stop="POSTCAPTURE_FEEDBACK_REJECTED";return false;}
    adopt(*u,"POSTCAPTURE_NORMAL_FEEDBACK");return !stopped;
  };
  for (int cycle = 0; cycle < 600 && !stopped; ++cycle) {''')
replace("{f << '['; for (int j = 0; j < static_cast<int>(v.size()); ++j) {if (j) {f << ',';} f << v[j];} f << ']';}",
  "{actual_contact::array(f,v);}")
# Only the actual mission body and its original dependencies are compiled; old test entry points remain untouched.
cut=code.index('TEST(CommonContactCapture, ImmutableDiagnosticHasNoControllerOrPlantSideEffects)');code=code[:cut]+'''
TEST(ActualContactContinuation, StaticFullActualCommandsDrivePhysicalContact)
{
  TerminalNominalState initial;initial.position_com_ned_m={.04,-.025,-5.};
  std::vector<ContactWindowInput> common;common.reserve(600);
  for(int k=0;k<600;++k){auto source=window_test::input(TerminalOfflineScenarioId::kStatic,initial,{14.715,Eigen::Vector3d::Zero()},k,1);
    ASSERT_DOUBLE_EQ(source.forecast.initial.relative_clock_error_s,0.);ASSERT_DOUBLE_EQ(source.forecast.initial.contact_time_error_s,0.);
    source.forecast.reserve_constraint_margins=true;
    common_source_file(0,k,source);common.push_back(std::move(source));}
  common_mission(0,3,common);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
'''
out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True);(out/'actual_contact_test.cpp').write_text(code)
fixture=json.loads((here/'native_slew_failure.json').read_text());header=['#pragma once','#include <array>','namespace frozen_native_failure {']
for key in ['state','requested','previous','physical']:
    values=fixture[key];header.append('constexpr std::array<double,'+str(len(values))+'> '+key+'={'+','.join(format(float(v),'.17g')for v in values)+'};')
for key in ['time','dt','hold_s']:header.append('constexpr double '+key+'='+format(float(fixture[key]),'.17g')+';')
header.append('}');(out/'frozen_native_slew_failure.hpp').write_text('\n'.join(header)+'\n')
fixture=json.loads((here/'no_touch_ack.json').read_text());header=['#pragma once','#include <array>','namespace frozen_no_touch_ack {']
for key in ['state','previous','old_governed']:
    values=fixture[key];header.append('constexpr std::array<double,'+str(len(values))+'> '+key+'={'+','.join(format(float(v),'.17g')for v in values)+'};')
header.append('}');(out/'frozen_no_touch_ack.hpp').write_text('\n'.join(header)+'\n')
(out/'harness_generation.json').write_text(json.dumps(dict(original=str(original),original_sha256=hashlib.sha256(raw).hexdigest(),generated_sha256=hashlib.sha256(code.encode()).hexdigest(),patches=patches,original_common_source_unchanged=True,no_test_control_macro=True),indent=2)+'\n')
