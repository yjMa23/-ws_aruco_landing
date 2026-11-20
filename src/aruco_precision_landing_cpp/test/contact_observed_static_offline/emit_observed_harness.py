"""Attach live source admission to the unchanged final physical mission generator."""
from pathlib import Path
import hashlib
import json
import subprocess
import sys


def main():
    here = Path(__file__).resolve().parent
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, str(here.parent / 'contact_normal_slew_mpc_offline/emit_normal_harness.py'),
                    str(out), sys.argv[2]], check=True)
    raw = (out / 'normal_slew_test.cpp').read_bytes()
    code = raw.decode()
    patches = []

    def replace(before, after):
        nonlocal code
        if code.count(before) != 1:
            raise RuntimeError('parent insertion changed: ' + before[:120])
        code = code.replace(before, after)
        patches.append(dict(before=before, after=after))

    replace('#include "normal_slew_mpc.hpp"', '#include "normal_slew_mpc.hpp"\n#include "observed_normal_slew.hpp"\n#include "sensor_source.hpp"\n#include "warmup_estimator.hpp"\n#include "window_adapter.hpp"\n#include "runtime_mode.hpp"\n#include "strict_plant.hpp"\n#include "period_timing.hpp"\n#include "body_measurement.hpp"\n#include <cstdlib>\n#include <fcntl.h>\n#include <unistd.h>')
    replace('  const auto feedback = [&](const ContactWindowInput & data, const TerminalNominalState & state,\n'
            '      const TerminalNominalControl & previous, int cycle) {\n'
            '      return feedback_source ? feedback_source(data,state,previous,cycle) : common_feedback(data,state,previous,cycle);\n'
            '    };', '  observed_static_offline::ReceiptLoader proof_loader(c.epoch);\n'
            '  observed_static_offline::WarmupEstimator warmup;')
    replace('purpose,expected_proof);\n  std::uint64_t sequence',
            'purpose,expected_proof,proof_loader.validator());\n  std::uint64_t sequence')
    replace('generate_contact_opportunities(request,now,purpose,expected_proof)',
            'generate_contact_opportunities(request,now,purpose,expected_proof,proof_loader.validator())')
    replace('  for (const auto & trace : captured) {\n    terminal_nmpc_replay::write_snapshot_json',
            '  for (const auto & trace : captured) {\n    if(!storage_admission()){break;}\n'
            '    terminal_nmpc_replay::write_snapshot_json')
    replace('    terminal_nmpc_replay::write_result_json(trace.stem+"_result.json",',
            '    if(!storage_admission()){break;}\n'
            '    terminal_nmpc_replay::write_result_json(trace.stem+"_result.json",')
    replace('  for (const auto & outer : outer_requests) {terminal_nmpc_replay::write_snapshot_json(outer.first,outer.second);}',
            '  for (const auto & outer : outer_requests) {if(!storage_admission()){break;}'
            'terminal_nmpc_replay::write_snapshot_json(outer.first,outer.second);}')
    replace('purpose == ContactPredictionPurpose::kOfflineObservedNominal ? "OFFLINE_OBSERVED_NOMINAL" : "OFFLINE_SIMULATION_JOINT"',
            'purpose == ContactPredictionPurpose::kOfflineObservedBounded ? "OFFLINE_OBSERVED_BOUNDED" :\n'
            '      purpose == ContactPredictionPurpose::kOfflineObservedNominal ? "OFFLINE_OBSERVED_NOMINAL" : "OFFLINE_SIMULATION_JOINT"')
    replace('  bool contact_continuation=false;int continuation_commands=0;normal_slew::Controller normal_mpc;', r'''  bool contact_continuation=false;int continuation_commands=0;observed_normal_slew::Controller normal_mpc;
  std::optional<observed_static_offline::Json> active_source_receipt;
  // 同一完整版本显式区分诊断暂停与strict；每个真实墙钟样本仍完整保存。
  const bool zero_compute_delay_assumption=observed_static_offline::diagnostic_mode();
  std::unique_ptr<observed_static_offline::StrictPlant> strict_plant;
  observed_static_offline::StrictSnapshot strict_request;
  const auto strict_start=std::chrono::steady_clock::now();
  if(!zero_compute_delay_assumption){
    strict_request.state=x;strict_request.cache=cache;strict_request.old=old;
    strict_request.time=time;strict_request.cache_time=cache_time;
    strict_request.adopted=adopted;strict_request.producer=producer;
    strict_plant=std::make_unique<observed_static_offline::StrictPlant>(contact_trace,strict_request,c.model);
    strict_plant->start();
  }
  const auto strict_snapshot_json=[](const observed_static_offline::StrictSnapshot & s) {
    const auto vector=[](const auto & value){return std::vector<double>(value.data(),value.data()+value.size());};
    return observed_static_offline::Json{{"state",vector(TerminalNominalModel::pack_state(s.state))},
      {"omega",vector(s.omega)},{"cache",vector(TerminalNominalModel::pack_control(s.cache))},
      {"old",vector(TerminalNominalModel::pack_control(s.old))},{"time",s.time},
      {"cache_time",s.cache_time},{"adopted",s.adopted},{"producer",s.producer},
      {"stopped",s.stopped},{"failure",s.failure},{"wall_time",s.wall_time},{"physics_lag_s",s.physics_lag_s}};
  };
  if(strict_plant){
    events<<observed_static_offline::Json{{"kind","STRICT_START"},{"snapshot",strict_snapshot_json(strict_request)},
      {"start_wall_time",strict_plant->wall_time()}}.dump()<<'\n';
  }
  const auto synchronize=[&](const observed_static_offline::StrictSnapshot & s) {
    x=s.state;cache=s.cache;old=s.old;time=s.time;cache_time=s.cache_time;
    adopted=s.adopted;producer=s.producer;strict_request=s;
    if(!s.failure.empty()){stopped=true;stop=s.failure;}
  };
  const auto measured_omega=[&]() -> Eigen::Vector3d {
    return strict_plant?strict_request.omega:contact_trace.measured_omega();
  };
  const auto feedback = [&](const ContactWindowInput &, const TerminalNominalState & state,
      const TerminalNominalControl & previous, int) {
    const auto body=observed_static_offline::body_measurement(state,measured_omega(),previous,c.model);
    if(!body){throw std::runtime_error("BODY_ORIGIN_ESTIMATE_INVALID");}
    return warmup.feedback({body->position_ned_m,body->velocity_ned_mps,body->acceleration_ned_mps2,
      state.orientation_body_frd_to_ned},time);
  };
  const auto source_construction_started=std::chrono::steady_clock::now();
  // 实测新精化费用需覆盖完整数学与落盘；不改变同ELF原strict50ms采用门。
  observed_static_offline::Source live_source(600.);
  const double source_construction_wallclock_s=std::chrono::duration<double>(
    std::chrono::steady_clock::now()-source_construction_started).count();
  auto source_frames=fresh("source_frames.jsonl");
  auto source_timing=fresh("source_timing.jsonl");
  auto proof_results=fresh("proof_results.jsonl");
  const auto sync_file=[](const char * path) {
    const int fd=::open(path,O_RDONLY);if(fd<0){throw std::runtime_error("evidence fsync open failed");}
    const int result=::fsync(fd);::close(fd);if(result!=0){throw std::runtime_error("evidence fsync failed");}
  };
  std::filesystem::create_directory("source");
  std::size_t source_request_count=0;
  const auto shell_quote=[](const std::string & value) {
    std::string result="'";
    for(char c:value){result+=c=='\''?"'\\''":std::string(1,c);}
    return result+"'";
  };
  const auto storage_admission=[&]() {
    const char * stop_file=std::getenv("CONTACT_OBSERVED_STATIC_STOP_FILE");
    if(stop_file&&std::filesystem::exists(stop_file)){
      std::ifstream pending(stop_file);observed_static_offline::Json request;pending>>request;
      stop=request.at("first_blocker").get<std::string>();stopped=true;return false;
    }
    const char * root=std::getenv("CONTACT_OBSERVED_STATIC_RUN_ROOT");
    const char * script=std::getenv("CONTACT_OBSERVED_STATIC_STORAGE_GATE");
    if(!root||!script){stop="STORAGE_GATE_CONFIGURATION_MISSING";stopped=true;return false;}
    const char * evidence=std::getenv("CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT");
    const std::string command="python3 "+shell_quote(script)+" --run-root "+shell_quote(root)+
      (evidence?" --evidence-root "+shell_quote(evidence)+" --sink "+shell_quote(std::filesystem::current_path().string()):"")+
      " --next-bytes 16777216 --inflight-bytes 33554432 >> storage_checks.jsonl 2>&1";
    if(std::system(command.c_str())!=0){stop="BLOCKED_STORAGE";stopped=true;return false;}
    return true;
  };''')
    replace('    if (elapsed>.05) {', '    if (elapsed>.05 && !zero_compute_delay_assumption) {')
    replace('  const auto advance = [&](double end, const std::string & kind) {', r'''  const auto advance = [&](double end, const std::string & kind) {
    if(strict_plant){
      if(!strict_plant->wait_until(end)){stopped=true;stop="STRICT_PHYSICAL_END";}
      synchronize(strict_plant->snapshot());return;
    }''')
    replace('  const auto adopt = [&](const TerminalNominalControl & u, const std::string & by) {', r'''  const auto adopt = [&](const TerminalNominalControl & u, const std::string & by) {
    if(strict_plant){
      const auto before=cache;
      const auto commit_started=std::chrono::steady_clock::now();
      const auto requested_snapshot=strict_request;
      std::optional<observed_static_offline::StrictExecutionBall> ball;
      if(by=="TERMINAL"){
        ball=observed_static_offline::StrictExecutionBall{strict_request.state,strict_request.omega,
          {.0001,.0001,.0001,.0001}};
      }
      // 续控证据当前只验证请求时刻的nominal计划，正延迟不得借用该计划的起点。
      if(by=="POSTCAPTURE_NORMAL_FEEDBACK"){
        const auto actual=strict_plant->snapshot();
        if(actual.time!=strict_request.time){
          const auto candidate=TerminalNominalModel::pack_control(u);
          events<<observed_static_offline::Json{{"kind","STRICT_COMMIT"},{"time",actual.time},
            {"accepted",false},{"reason","STRICT_CONTINUATION_PLAN_STALE"},{"producer",by},
            {"requested",strict_snapshot_json(requested_snapshot)},{"actual",strict_snapshot_json(actual)},
            {"candidate",std::vector<double>(candidate.data(),candidate.data()+candidate.size())},
            {"deadline",period_time_s+.05},{"end",period_time_s+.05},{"terminal_ball",nullptr},
            {"gate_wall_time",strict_plant->wall_time()},{"wall_time",actual.wall_time},
            {"physics_lag_s",actual.physics_lag_s},{"complete_commit_wallclock_s",std::chrono::duration<double>(
              std::chrono::steady_clock::now()-commit_started).count()}}.dump()<<'\n';
          synchronize(actual);stopped=true;stop="STRICT_CONTINUATION_PLAN_STALE";return;
        }
      }
      double result_deadline=period_time_s+.05;
      if(by=="TERMINAL"&&terminal_count==0){
        const double selected=capture_deadline.value_or(period_time_s);
        double window_deadline=selected-.1;
        // 保持原100ms比较；减法向外舍入时只向窗口内部收紧一ulp。
        if(selected-window_deadline<.1){window_deadline=std::nextafter(window_deadline,-INFINITY);}
        result_deadline=std::min(result_deadline,window_deadline);
      }
      const auto result=strict_plant->commit(u,strict_request,result_deadline,
        period_time_s+.05,by,ball);
      synchronize(result.actual);
      observed_static_offline::Json terminal_ball=nullptr;
      if(ball){
        auto center=requested_snapshot;center.state=ball->state;center.omega=ball->omega;
        terminal_ball={{"state",strict_snapshot_json(center).at("state")},
          {"omega",strict_snapshot_json(center).at("omega")},
          {"radius",{ball->radius.position_m,ball->radius.velocity_mps,
            ball->radius.orientation_rad,ball->radius.angular_velocity_radps}}};
      }
      const auto candidate=TerminalNominalModel::pack_control(u);
      events<<observed_static_offline::Json{{"kind","STRICT_COMMIT"},{"time",time},
        {"accepted",result.accepted},{"reason",result.reason},{"deadline",result_deadline},
        {"producer",by},{"adoption",adopted},{"gate_wall_time",result.gate_wall_time},
        {"wall_time",result.actual.wall_time},{"physics_lag_s",result.actual.physics_lag_s},
        {"requested",strict_snapshot_json(requested_snapshot)},{"actual",strict_snapshot_json(result.actual)},
        {"candidate",std::vector<double>(candidate.data(),candidate.data()+candidate.size())},
        {"end",period_time_s+.05},{"terminal_ball",terminal_ball},
        {"complete_commit_wallclock_s",std::chrono::duration<double>(
          std::chrono::steady_clock::now()-commit_started).count()}}.dump()<<'\n';
      if(!result.accepted){task.abort(result.reason,owner,at(time));stopped=true;stop=result.reason;return;}
      events<<"{\"kind\":\"ADOPT\",\"time\":"<<time<<",\"sequence\":"<<adopted
        <<",\"producer\":"<<std::quoted(by)<<",\"previous\":";
      emit(events,TerminalNominalModel::pack_control(before));events<<",\"u\":";
      emit(events,TerminalNominalModel::pack_control(u));events<<"}\n";ref_origin=time;return;
    }''')
    replace('    const auto omega=contact_trace.measured_omega();',
            '    const auto omega=measured_omega();')
    replace('        contact_trace.capture(*capture_deadline);',
            '        if(strict_plant){strict_plant->capture(*capture_deadline);}else{contact_trace.capture(*capture_deadline);}')
    replace('    const auto requested=normal_mpc.request(x,omega,deck,c.model,cache,time,*capture_deadline,hold,owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL);\n'
            '    normal_slew::write_evidence(events,normal_mpc.evidence());', r'''    if(!active_source_receipt){stopped=true;stop="POSTCAPTURE_SOURCE_RECEIPT_MISSING";return false;}
    std::optional<TerminalNominalControl> requested;
    try {
      const observed_normal_slew::ContinuousForecast continuous(*active_source_receipt,packet,
        proof_loader.validator(),proof_loader.continuous_validator());
      requested=normal_mpc.request(x,omega,continuous,c.model,cache,time,*capture_deadline,hold,
        owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL);
      auto audit=normal_mpc.evidence();audit["kind"]="OBSERVED_NORMAL_SLEW_MPC";events<<audit.dump()<<'\n';
    } catch(const std::exception & error) {
      events<<observed_static_offline::Json{{"kind","OBSERVED_NORMAL_SLEW_MPC"},
        {"valid",false},{"reason",error.what()}}.dump()<<'\n';
    }''')
    for tail in ['{stop="COMPLETE_API_DEADLINE_REJECTED";stopped=true;}',
                 '{stop="COMPLETE_API_DEADLINE_REJECTED";stopped=true;break;}']:
        replace('if(elapsed>.05 && (!kRecordCommonTerminationPeriods || !stopped))' + tail,
                'if(elapsed>.05 && !zero_compute_delay_assumption && (!kRecordCommonTerminationPeriods || !stopped))' + tail)
    replace('    actual_contact::PeriodTiming contact_period(contact_periods,start,cycle,now,contact_continuation,contact_trace);\n', '')
    replace('    const double now = 1000.+.05*cycle, end = 1000.+.05*(cycle+1);ASSERT_NEAR(time,now,1e-10);', r'''    double now=1000.+.05*cycle;const double end=1000.+.05*(cycle+1);
    if(strict_plant){synchronize(strict_plant->sample(now));}else{ASSERT_NEAR(time,now,1e-10);}''')
    replace('    const auto start = std::chrono::steady_clock::now();period_start=start;period_time_s=now; const auto & data = common.at(cycle);', r'''    const auto start = strict_plant&&cycle==0?strict_start:std::chrono::steady_clock::now();period_start=start;period_time_s=now;
    observed_static_offline::PeriodTiming contact_period(contact_periods,
      strict_plant&&cycle==0?strict_start:start,cycle,now,contact_continuation,
      [&]{return strict_plant?strict_plant->contacted():contact_trace.contacted();});
    if(!storage_admission()){break;}
    // GT只在传感器边界出现；p/v与允许IMU均取同一sample，触后不用指令rate替代omega。
    const auto sample_omega=measured_omega();
    const auto body=observed_static_offline::body_measurement(x,sample_omega,cache,c.model);
    if(!body){stopped=true;stop="BODY_ORIGIN_ESTIMATE_INVALID";break;}
    const auto journal=std::filesystem::path("source")/("frame_"+std::to_string(cycle));
    const double source_request_wall_time=strict_plant?strict_plant->wall_time():time;
    // 取墙钟可能等待物理锁；等待属于whole，Source耗时从同一请求时钟之后开始。
    const auto source_started=std::chrono::steady_clock::now();
    observed_static_offline::Json frame;
    try{frame=live_source.step(cycle,body->position_ned_m,body->velocity_ned_mps,journal);}
    catch(const std::exception & error){frame={{"ready",false},{"failed",true},{"reason",error.what()}};}
    ++source_request_count;
    const double source_elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-source_started).count();
    if(!frame.value("failed",false)){warmup.observe(frame.at("observation"));}
    observed_static_offline::Json source_proof={{"verified",false},{"reason","SOURCE_NOT_READY"}};
    observed_static_offline::Json receipt=frame;
    receipt["tick"]=cycle;receipt["origin"]=time;
    receipt.erase("input");receipt.erase("publication");receipt.erase("world_publication");
    const auto values=[](const auto & v){return std::vector<double>(v.data(),v.data()+v.size());};
    receipt["plant_state"]=values(TerminalNominalModel::pack_state(x));
    receipt["actual_previous"]=values(TerminalNominalModel::pack_control(cache));
    receipt["body_velocity_omega"]=values(sample_omega);
    receipt["body_position"]=values(body->position_ned_m);receipt["body_velocity"]=values(body->velocity_ned_mps);
    receipt["journal_directory"]=journal.string();receipt["source_result_path"]=(journal/"result.json").string();
    receipt["source_input_path"]=(journal/"input.json").string();
    receipt["request_model_time"]=time;
    receipt["request_wall_time"]=source_request_wall_time;
    receipt["return_model_time"]=strict_plant?strict_plant->wall_time():time;
    if(strict_plant){
      const auto returned=strict_plant->snapshot();
      receipt["physics_return_time"]=returned.time;receipt["physics_sample_wall_time"]=returned.wall_time;
      receipt["physics_lag_s"]=returned.physics_lag_s;
    }
    receipt["compute_wallclock_s"]=source_elapsed;receipt["zero_compute_delay_assumption"]=zero_compute_delay_assumption;
    receipt["qualified_adoption"]=false;
    receipt["proof_receipt_path"]=(journal/"receipt.json").string();
    receipt["proof_status"]=frame.value("ready",false)?"PENDING":"NOT_READY";
    source_frames<<receipt.dump()<<'\n';source_frames.flush();
    sync_file("source_frames.jsonl");
    // 独立读者先读取本行封口的实际输入，再发布验证结果；不得形成receipt自证循环。
    if(frame.value("ready",false)&&!frame.value("failed",false)){
      try{source_proof=proof_loader.verify(frame);}
      catch(const std::exception & error){source_proof={{"verified",false},{"reason",error.what()}};}
      proof_results<<observed_static_offline::Json{{"tick",cycle},{"origin",time},
        {"verified",source_proof.value("verified",false)},
        {"reason",source_proof.value("reason",std::string())},
        {"receipt_path",source_proof.value("receipt_path",std::string())}}.dump()<<'\n';
      proof_results.flush();sync_file("proof_results.jsonl");
    }
    const double complete_source_elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-source_started).count()+
      (cycle==0?source_construction_wallclock_s:0.);
    source_timing<<observed_static_offline::Json{{"tick",cycle},{"model_time",time},
      {"request_model_time",time},{"request_wall_time",source_request_wall_time},
      {"complete_source_return_model_time",strict_plant?strict_plant->wall_time():time},
      {"step_wallclock_s",source_elapsed},{"source_construction_wallclock_s",cycle==0?source_construction_wallclock_s:0.},
      {"complete_source_wallclock_s",complete_source_elapsed}}.dump()<<'\n';
    source_timing.flush();sync_file("source_timing.jsonl");
    events<<"{\"kind\":\"LIVE_SOURCE_RESULT\",\"time\":"<<time<<",\"cycle\":"<<cycle
      <<",\"ready\":"<<frame.value("ready",false)<<",\"failed\":"<<frame.value("failed",false)
      <<",\"compute_wallclock_s\":"<<source_elapsed<<",\"complete_source_through_output_s\":"
      <<std::chrono::duration<double>(std::chrono::steady_clock::now()-source_started).count()+
        (cycle==0?source_construction_wallclock_s:0.)
      <<",\"complete_source_output_model_time\":"<<(strict_plant?strict_plant->wall_time():time)
      <<",\"reason\":"<<std::quoted(frame.value("reason",std::string()))<<"}\n";
    if(strict_plant){
      synchronize(strict_plant->snapshot());now=time;
      if(stopped||time>=end){
        if(!stopped){stop="COMPLETE_API_DEADLINE_REJECTED";stopped=true;}
        events<<observed_static_offline::Json{{"kind","STRICT_SOURCE_DEADLINE"},{"time",time},
          {"deadline",end},{"actual_previous_held",true},{"complete_source_wallclock_s",complete_source_elapsed}}.dump()<<'\n';
        break;
      }
    }
    if(frame.value("failed",false)){stopped=true;stop=frame.value("reason",std::string("SOURCE_FAILED"));break;}
    ContactWindowInput data;
    if(frame.value("ready",false)){
      if(!source_proof.value("verified",false)){
        stopped=true;stop=source_proof.value("reason",std::string("SOURCE_RECEIPT_REJECTED"));break;
      }
      if(strict_plant){
        const double released=strict_plant->wall_time();
        source_proof=proof_loader.release(source_proof,released,released);
        events<<observed_static_offline::Json{{"kind","LIVE_SOURCE_RELEASE"},{"time",released},
          {"runtime_delivery",source_proof.at("runtime_delivery")},{"sequence",frame.at("tick")}}.dump()<<'\n';
      }
      data=observed_static_offline::forecast(frame,source_proof,x,cache,c.model,task.generation());
      active_source_receipt=source_proof;
    }else{
      active_source_receipt.reset();
    }
    // 未出版或缺图不伪造forecast；原approach仍用当前视觉KF，并由原task拒绝缺失terminal来源。
    ''')
    replace('  EXPECT_TRUE(contact_trace.finish(time,stop,continuation_commands));', r'''  if(strict_plant){
    strict_plant->stop();synchronize(strict_plant->snapshot());
    events<<observed_static_offline::Json{{"kind","STRICT_FINISH"},{"reason",stop},
      {"snapshot",strict_snapshot_json(strict_request)},{"finish_wall_time",strict_plant->wall_time()}}.dump()<<'\n';
  }
  {
    auto result=fresh("runner_result.json");
    observed_static_offline::Json report={{"first_blocker",stop},{"stop",stop},{"model_time",time},
      {"diagnostic_command_applied_count",zero_compute_delay_assumption?adopted-1:0},{"qualified_command_adopted_count",0},
      {"terminal_commands",terminal_count},{"consumer_chain_executed",native_count>0||plan_count>0},
      {"native_commands",native_count},{"plan_count",plan_count},
      {"source_request_count",source_request_count},{"tick",static_cast<int>(source_request_count)-1},
      {"zero_compute_delay_assumption",zero_compute_delay_assumption},
      {"actual_strict_scheduler_executed",bool(strict_plant)},
      {"strict_command_applied_count",strict_plant?adopted-1:0},
      {"capture_status",capture_deadline?"REACHED_UNEVALUATED":"NOT_REACHED"},
      {"first_contact_status",contact_trace.contacted()?"REACHED_UNEVALUATED":"NOT_REACHED"},
      {"continuous_dwell_status",contact_trace.contacted()?"UNRESOLVED":"NOT_REACHED"},
      {"full_offline_goal_pass",false}};
    result<<report.dump(2)<<'\n';result.flush();
  }
  if(strict_plant){strict_plant->finish(stop,continuation_commands);}else{
    // 母Trace仅判历史first==Tc；当前原物理窗与连续驻留由完整独立读者判定。
    contact_trace.finish(time,stop,continuation_commands);
  }''')
    cut = code.index('TEST(NormalSlewMpcContinuation, StaticFullActualCommandsWithImpactSpeed)')
    code = code[:cut] + r'''
TEST(ObservedStaticMission, CausalDiagnostic)
{
  const char * mode=std::getenv("CONTACT_OBSERVED_STATIC_MODE");
  ASSERT_TRUE(mode && std::string(mode)=="diagnostic")<<"explicit diagnostic mode required";
  // 空预测容器禁止读取旧known-synthetic轨迹；当前forecast仅来自独立验证后的live来源。
  common_mission(0,3,{},0,ContactPredictionPurpose::kOfflineObservedBounded);
}
TEST(ObservedStaticMission, Strict)
{
  const char * mode=std::getenv("CONTACT_OBSERVED_STATIC_MODE");
  ASSERT_TRUE(mode && std::string(mode)=="strict")<<"explicit strict mode required";
  common_mission(0,3,{},0,ContactPredictionPurpose::kOfflineObservedBounded);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
'''
    # Proposed uses the existing current-Source path permission; the frozen reactive task stays unchanged.
    replace('#include "warmup_estimator.hpp"', '#include "warmup_estimator.hpp"\n#include "proposed_evidence.hpp"\n#include "native_default_parameters.hpp"')
    replace('  std::optional<observed_static_offline::Json> active_source_receipt;', '  std::optional<observed_static_offline::Json> active_source_receipt;\n  observed_static_offline::ProposedApproach proposed_approach;\n  const bool live_proposed_approach=proposed&&purpose==ContactPredictionPurpose::kOfflineObservedBounded;\n  std::optional<observed_static_offline::ProposedApproachTrial> proposed_trial;\n  std::optional<FrozenVerticalInput> proposed_feedback;\n  std::optional<observed_static_offline::StrictExecutionBall> proposed_adoption_ball;\n  bool proposed_started=false;\n  std::chrono::steady_clock::time_point proposed_trial_started,proposed_trial_finished;\n  const auto proposed_hold_event=[&](const trajectory_setpoint_s & sp,const std::string & reason) {\n    using observed_static_offline::proposed_detail::three;\n    events<<observed_static_offline::Json{{"kind","PROPOSED_POSITION_HOLD"},{"time",time},\n      {"mode","UNQUALIFIED_POSITION_HOLD"},{"reason",reason},{"source_requalified",false},\n      {"reference_initialized",proposed_approach.initialized()},{"reference",proposed_approach.reference()},\n      {"position",three(sp.position)},{"velocity",three(sp.velocity)},{"acceleration",three(sp.acceleration)}}.dump()<<\'\\n\';\n  };')
    replace('  const auto native_command = [&](const NativeExecutionState & measured, const trajectory_setpoint_s & sp, double dt, bool reset) {\n    if (reset) {native.reset();}\n    const auto result = native.update(measured,sp,dt);', '  const auto native_command = [&](const NativeExecutionState & measured, const trajectory_setpoint_s & sp, double dt, bool reset,\n      const observed_static_offline::ProposedApproachTrial * trial=nullptr) {\n    const auto actual_previous=cache;\n    const auto actual_before_adoption=adopted;\n    auto native_trial=native;if(reset){native_trial.reset();}\n    const auto result=trial?trial->native_output:native_trial.update(measured,sp,dt);\n    if(trial&&(dt!=.05||reset||trial->now!=time||\n      TerminalNominalModel::pack_control(trial->previous)!=TerminalNominalModel::pack_control(cache)||\n      TerminalNominalModel::pack_state(trial->request.initial.execution.state)!=TerminalNominalModel::pack_state(x))){\n      stopped=true;stop="PROPOSED_APPROACH_TRANSACTION_STALE";return;\n    }')
    replace('      adopt(*governed,"RECOVERY_GOVERNOR");if(stopped){return;}++recovery_count;return;', '      adopt(*governed,"RECOVERY_GOVERNOR");if(stopped){return;}native=native_trial;proposed_approach.remember_position(sp);++recovery_count;return;')
    replace('    const auto governed=actual_contact::bounded_actual_position_control(cache,requested,dt,position_source);', '    const auto actuator_requested=trial?trial->projected:requested;\n    const auto governed=actual_contact::bounded_actual_position_control(cache,actuator_requested,dt,position_source);\n    if(trial&&(!governed||TerminalNominalModel::pack_control(*governed)!=TerminalNominalModel::pack_control(trial->governed))){\n      stopped=true;stop="PROPOSED_APPROACH_GOVERNED_CONTROL_CHANGED";return;\n    }\n    if(trial&&strict_plant){\n      const auto actual=strict_plant->snapshot();\n      // The new path proves its request anchor; positive wall lag needs a fresh execution-ball proof.\n      if(actual.time!=trial->now||strict_plant->wall_time()!=trial->now){\n        events<<observed_static_offline::Json{{"kind","STRICT_PROPOSED_APPROACH_REJECTED"},\n          {"request_time",trial->now},{"actual_time",actual.time},{"wall_time",strict_plant->wall_time()},\n          {"reason","STRICT_PROPOSED_APPROACH_PLAN_STALE"}}.dump()<<\'\\n\';\n        synchronize(actual);stopped=true;stop="STRICT_PROPOSED_APPROACH_PLAN_STALE";return;\n      }\n    }')
    replace('    events << "{\\"kind\\":\\"POSITION_ACTUATOR_CONTROL\\",\\"time\\":" << time << ",\\"hold_s\\":" << dt\n      << ",\\"confirmed\\":" << position_source << ",\\"requested\\":";emit(events,TerminalNominalModel::pack_control(requested));', '    events << "{\\"kind\\":\\"POSITION_ACTUATOR_CONTROL\\",\\"time\\":" << time << ",\\"hold_s\\":" << dt\n      << ",\\"confirmed\\":" << position_source << ",\\"requested\\":";emit(events,TerminalNominalModel::pack_control(actuator_requested));')
    replace('    adopt(*governed,"NATIVE_POSITION");\n    if(stopped){return;}', '    const auto before_adoption=adopted;\n    if(trial&&strict_plant){\n      proposed_adoption_ball=observed_static_offline::StrictExecutionBall{\n        trial->request.initial.execution.state,measured_omega(),trial->request.initial.execution.uav,trial->now};\n    }\n    adopt(*governed,"NATIVE_POSITION");\n    proposed_adoption_ball.reset();\n    if(stopped){return;}\n    if(trial){\n      if(!proposed_approach.commit(*trial,native,cache,before_adoption,adopted,time)){\n        stopped=true;stop="PROPOSED_APPROACH_COMMIT_REJECTED";return;\n      }\n    }else{\n      native=native_trial;proposed_approach.remember_position(sp);\n      if(live_proposed_approach&&!entered&&!proposed_trial){\n        using observed_static_offline::proposed_detail::three;\n        using observed_static_offline::proposed_detail::vector;\n        const auto tick=static_cast<int>(std::llround((period_time_s-1000.)/.05));\n        const auto ref=observed_static_offline::Json{{"initialized",proposed_approach.initialized()},\n          {"height_reference_m",proposed_approach.reference()}};\n        const bool bootstrap=!proposed_started;\n        const auto record=observed_static_offline::Json{{"kind","PROPOSED_APPROACH"},\n          {"schema","observed_static_proposed_approach_trial_v1"},{"case",name+"/tick_"+std::to_string(tick)},\n          {"tick",tick},{"cycle",tick},{"time",time},{"now",time},{"native_cold_start",false},\n          {"mode",bootstrap?"UNQUALIFIED_ORIGINAL_BOOTSTRAP":"UNQUALIFIED_POSITION_HOLD"},\n          {"permission_stage",bootstrap?"BOOTSTRAP":"SOURCE"},{"source_identity",nullptr},{"source_ready",false},\n          {"reason",bootstrap?"ORIGINAL_BOOTSTRAP":"UNQUALIFIED_POSITION_HOLD"},\n          {"admitted",false},{"committed",false},{"reference_trial",nullptr},{"reference_before",ref},{"reference_after",ref},\n          {"previous",vector(TerminalNominalModel::pack_control(actual_previous))},\n          {"body",{{"position",vector(measured.position_ned_m)},{"velocity",vector(measured.velocity_ned_mps)},\n            {"acceleration",vector(measured.acceleration_ned_mps2)},\n            {"q_wxyz",{measured.orientation_body_to_ned.w(),measured.orientation_body_to_ned.x(),measured.orientation_body_to_ned.y(),measured.orientation_body_to_ned.z()}}}},\n          {"setpoint",{{"position",three(sp.position)},{"velocity",three(sp.velocity)},\n            {"acceleration",three(sp.acceleration)},{"yaw",observed_static_offline::proposed_detail::number(sp.yaw)}}},\n          {"adoption",{{"accepted",false},{"before_sequence",actual_before_adoption},{"sequence",adopted},\n            {"actual_time",time},{"control",vector(TerminalNominalModel::pack_control(cache))}}},\n          {"actual_fallback_adopted",true}};\n        events<<record.dump()<<\'\\n\';\n      }\n    }')
    replace('    auto in = feedback(data,x,cache,cycle); const auto position = approach.update(in);', '    auto in = feedback(data,x,cache,cycle); auto position = approach.update(in);')
    replace('    if (proposed && position.after == FrozenVerticalState::TestHeight) {entered = true;}', '    if(live_proposed_approach){\n      if(proposed_approach.reached()&&!entered){\n        entered=true;\n        events<<observed_static_offline::Json{{"kind","PROPOSED_APPROACH_ENTRY"},{"time",time},{"cycle",cycle},\n          {"height_reference",proposed_approach.reference()},{"tick",cycle},{"adoption_sequence",adopted},{"prior_adoption",adopted},\n          {"condition","PREVIOUSLY_COMMITTED_TEST_HEIGHT"}}.dump()<<\'\\n\';\n      }\n    }else if(proposed&&position.after==FrozenVerticalState::TestHeight){entered=true;}')
    replace('    refresh(now,!body_feedback,entered && !recovering);\n    std::optional<ContactWindowEvaluation> receipt_failure;', '    refresh(now,!body_feedback,entered && !recovering);\n    proposed_trial.reset();proposed_feedback.reset();\n    if(live_proposed_approach&&!contact_continuation&&!recovering){\n      const auto original_sp=*position.setpoint;\n      if(proposed_started){position.setpoint=proposed_approach.hold(original_sp);}\n      if(!entered&&data.forecast.packet.prediction_valid&&active_source_receipt){\n        proposed_started=true;\n        proposed_trial_started=std::chrono::steady_clock::now();\n        ContactPredictionGuard guard(c.epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineObservedBounded,{},proof_loader.validator());\n        const bool confirmed=owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL;\n        const auto deadline=zero_compute_delay_assumption?std::chrono::steady_clock::time_point::max():\n          period_start+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(.05));\n        proposed_trial=proposed_approach.trial(in,data,original_sp,native,guard,confirmed,deadline);\n        proposed_trial_finished=std::chrono::steady_clock::now();proposed_feedback=in;\n        if(proposed_trial->admitted){position.setpoint=proposed_trial->setpoint;}\n        else{position.setpoint=proposed_approach.hold(original_sp);}\n      }\n    }\n    std::optional<ContactWindowEvaluation> receipt_failure;')
    replace('    } else if (!active && !held && !approach_sampled) {native_command(in.body,*position.setpoint,.05,false);}', '    }else if(!active&&!held&&!approach_sampled){\n      const auto before=adopted;\n      const auto selected=proposed_trial&&proposed_trial->admitted?&*proposed_trial:nullptr;\n      if(live_proposed_approach&&proposed_approach.initialized()&&!selected){\n        proposed_hold_event(*position.setpoint,proposed_trial?proposed_trial->reason:"SOURCE_H0_OR_TERMINAL_POSITION");\n      }\n      native_command(in.body,*position.setpoint,.05,false,selected);\n      if(proposed_trial&&proposed_feedback){\n        const bool committed=selected&&!stopped&&adopted==before+1;\n        auto audit=observed_static_offline::proposed_approach_record(*proposed_trial,proposed_approach,*proposed_feedback,\n          active_source_receipt?*active_source_receipt:observed_static_offline::Json(nullptr),committed,selected&&adopted==before+1&&!stopped,before,adopted,time,cache);\n        audit["kind"]="PROPOSED_APPROACH";audit["cycle"]=cycle;audit["time"]=time;audit["native_cold_start"]=false;\n        audit["case"]=name+"/tick_"+std::to_string(cycle);audit["source_ready"]=data.forecast.packet.prediction_valid;\n        audit["permission_stage"]=proposed_trial->admitted?"ADOPTION":\n          (proposed_trial->reason.find("INSTANTANEOUS")!=std::string::npos?"INSTANT":\n          proposed_trial->reason.find("SOURCE")!=std::string::npos?"SOURCE":\n          proposed_trial->reason.find("PATH")!=std::string::npos?"COVERAGE":\n          proposed_trial->reason.find("NATIVE")!=std::string::npos?"NATIVE":"REFERENCE_OR_PROJECTION");\n        audit["actual_fallback_adopted"]=!selected&&adopted==before+1;\n        audit["actual_selected_sp"]={{"position",observed_static_offline::proposed_detail::three(position.setpoint->position)},\n          {"velocity",observed_static_offline::proposed_detail::three(position.setpoint->velocity)},\n          {"acceleration",observed_static_offline::proposed_detail::three(position.setpoint->acceleration)},\n          {"yaw",observed_static_offline::proposed_detail::number(position.setpoint->yaw)}};\n        audit["mode"]=committed?"QUALIFIED_PROPOSED_50MS":"REJECTED_TRIAL_POSITION_FALLBACK";\n        audit["trial_wallclock_s"]=std::chrono::duration<double>(proposed_trial_finished-proposed_trial_started).count();\n        events<<audit.dump()<<\'\\n\';\n      }\n    }')
    replace('  auto source_frames=fresh("source_frames.jsonl");', '  {\n    const std::pair<const char *,float> compiled_defaults[]={{"MC_PITCHRATE_MAX",native_defaults::MC_PITCHRATE_MAX},{"MC_PITCH_P",native_defaults::MC_PITCH_P},{"MC_ROLLRATE_MAX",native_defaults::MC_ROLLRATE_MAX},{"MC_ROLL_P",native_defaults::MC_ROLL_P},{"MC_YAWRATE_MAX",native_defaults::MC_YAWRATE_MAX},{"MC_YAW_P",native_defaults::MC_YAW_P},{"MC_YAW_WEIGHT",native_defaults::MC_YAW_WEIGHT},{"MPC_ACC_DECOUPLE",native_defaults::MPC_ACC_DECOUPLE},{"MPC_THR_HOVER",native_defaults::MPC_THR_HOVER},{"MPC_THR_MAX",native_defaults::MPC_THR_MAX},{"MPC_THR_MIN",native_defaults::MPC_THR_MIN},{"MPC_THR_XY_MARG",native_defaults::MPC_THR_XY_MARG},{"MPC_TILTMAX_AIR",native_defaults::MPC_TILTMAX_AIR},{"MPC_XY_P",native_defaults::MPC_XY_P},{"MPC_XY_VEL_D_ACC",native_defaults::MPC_XY_VEL_D_ACC},{"MPC_XY_VEL_I_ACC",native_defaults::MPC_XY_VEL_I_ACC},{"MPC_XY_VEL_MAX",native_defaults::MPC_XY_VEL_MAX},{"MPC_XY_VEL_P_ACC",native_defaults::MPC_XY_VEL_P_ACC},{"MPC_Z_P",native_defaults::MPC_Z_P},{"MPC_Z_VEL_D_ACC",native_defaults::MPC_Z_VEL_D_ACC},{"MPC_Z_VEL_I_ACC",native_defaults::MPC_Z_VEL_I_ACC},{"MPC_Z_VEL_MAX_DN",native_defaults::MPC_Z_VEL_MAX_DN},{"MPC_Z_VEL_MAX_UP",native_defaults::MPC_Z_VEL_MAX_UP},{"MPC_Z_VEL_P_ACC",native_defaults::MPC_Z_VEL_P_ACC}};\n    observed_static_offline::Json values;\n    for(const auto & item:compiled_defaults){values[item.first]={{"default",item.second}};}\n    auto params=fresh("native_parameters.json");\n    params<<observed_static_offline::Json{{"schema","COMPILED_PINNED_PX4_NATIVE_DEFAULTS_V1"},\n      {"parameters",values},{"thrust_scale_n",kScale}}.dump(2)<<\'\\n\';\n    params.close();\n  }\n  auto source_frames=fresh("source_frames.jsonl");')
    replace('      // 续控证据当前只验证请求时刻的nominal计划，正延迟不得借用该计划的起点。', '      if(by=="NATIVE_POSITION"&&proposed_adoption_ball){ball=proposed_adoption_ball;}\n      // 续控证据当前只验证请求时刻的nominal计划，正延迟不得借用该计划的起点。')
    replace('            ball->radius.orientation_rad,ball->radius.angular_velocity_radps}}};', '            ball->radius.orientation_rad,ball->radius.angular_velocity_radps}},\n          {"exact_anchor_time",ball->exact_anchor_time?observed_static_offline::Json(*ball->exact_anchor_time):observed_static_offline::Json(nullptr)}};')
    replace('#include "proposed_evidence.hpp"', '#include "proposed_evidence.hpp"\n#include "entry_information.hpp"')
    replace('  bool proposed_started=false;', r'''  bool proposed_started=false;
  std::optional<observed_static_offline::EntryAnchor> entry_anchor;
  std::optional<double> entry_pending_time;
  observed_static_offline::Json entry_quality={{"offers20",observed_static_offline::Json::array()}};''')
    replace('    try{frame=live_source.step(cycle,body->position_ned_m,body->velocity_ned_mps,journal);}', r'''    const bool physical_refinement_requested=live_proposed_approach&&proposed_approach.reached();
    try{frame=live_source.step(cycle,body->position_ned_m,body->velocity_ned_mps,journal,physical_refinement_requested);}''')
    replace('        stopped=true;stop="PROPOSED_APPROACH_COMMIT_REJECTED";return;\n      }\n    }else{', r'''        stopped=true;stop="PROPOSED_APPROACH_COMMIT_REJECTED";return;
      }
      if(proposed_approach.reached()){
        entry_anchor=observed_static_offline::EntryAnchor{
          static_cast<int>(std::llround((period_time_s-1000.)/.05)),time,
          trial->request.holds.back().end_s,c.epoch,adopted,cache};
      }
    }else{''')
    replace('''    if(live_proposed_approach){
      if(proposed_approach.reached()&&!entered){
        entered=true;
        events<<observed_static_offline::Json{{"kind","PROPOSED_APPROACH_ENTRY"},{"time",time},{"cycle",cycle},
          {"height_reference",proposed_approach.reference()},{"tick",cycle},{"adoption_sequence",adopted},{"prior_adoption",adopted},
          {"condition","PREVIOUSLY_COMMITTED_TEST_HEIGHT"}}.dump()<<'\\n';
      }
    }else if(proposed&&position.after==FrozenVerticalState::TestHeight){entered=true;}''', r'''    if(live_proposed_approach){
      if(proposed_approach.reached()&&!recovering&&!contact_continuation){
        entry_quality=observed_static_offline::entry_information(data,1030.,purpose,proof_loader.validator(),
          {cache_time,end,ownership_limits.max_command_timestamp_gap_s,
            ContactObservedClockGrid{1000.,static_cast<std::uint64_t>(cycle),static_cast<std::uint64_t>(cycle)}});
        const bool anchor_ok=entry_anchor&&observed_static_offline::entry_anchor_matches(
          *entry_anchor,cycle,now,c.epoch,adopted,cache);
        const bool bypass=entry_pending_time.has_value()||task.state()==ContactWindowState::COMMIT;
        bool longest=false;
#ifdef CONTACT_COMMON_LONGEST_HORIZON_FIRST
        longest=true;
#endif
        const auto search=observed_static_offline::entry_policy_search(
          data.terminal_times_s,entry_quality,bypass,longest,search_offset,1030.);
        auto record=entry_quality;record["kind"]="ENTRY_INFORMATION";record["time"]=time;
        record["now"]=now;record["tick"]=record["cycle"]=cycle;
        record["entered_before"]=entered;record["phase"]=int(task.state());
        record["pending_T"]=entry_pending_time?observed_static_offline::Json(*entry_pending_time):observed_static_offline::Json(nullptr);
        record["anchor_valid"]=anchor_ok;record["anchor"]=nullptr;
        if(entry_anchor){const auto & a=*entry_anchor;const auto u=TerminalNominalModel::pack_control(a.control);
          record["anchor"]={{"tick",a.tick},{"time",a.time},{"hold_end_s",a.hold_end_s},{"epoch",a.epoch},
            {"adoption_sequence",a.adoption_sequence},{"control",std::vector<double>(u.data(),u.data()+u.size())}};}
        if(active_source_receipt){for(const char * key:{"epoch","sequence","origin_s","observation_time_s","artifact_sha256","proof_prefix_sha256"}){
          record["source_identity"][key]=active_source_receipt->at(key);}}
        for(const char * key:{"old_offset","effective_offset","ordered_times","eligible_times"}){record[key]=search.report.at(key);}
        for(auto & row:record["offers20"]){row["policy_applied"]=!bypass;
          const double T=row.at("T");row["search_eligible"]=std::find(search.times.begin(),search.times.end(),T)!=search.times.end();
          if(bypass){row["reason"]=row.at("tail_budget").get<bool>()?"REAL_PENDING_OR_COMMIT_BYPASS":"OUTSIDE_ORIGINAL_TAIL_BUDGET";}}
        events<<record.dump()<<'\n';
        if(!entered&&anchor_ok&&entry_quality.value("source_valid",false)&&entry_quality.value("information_ready",false)){
          entered=true;
          events<<observed_static_offline::Json{{"kind","PROPOSED_APPROACH_ENTRY"},{"time",time},{"cycle",cycle},
            {"tick",cycle},{"height_reference",proposed_approach.reference()},{"adoption_sequence",adopted},{"prior_adoption",adopted},
            {"entry_information_policy","observed_entry_information_v1"},{"condition","FIRST_ACTUAL_ANCHOR_VERIFIED_SOURCE_INFORMATION"}}.dump()<<'\n';
        }
      }
    }else if(proposed&&position.after==FrozenVerticalState::TestHeight){entered=true;}''')
    replace('        request.maximum_opportunity_attempts=2;request.opportunity_search_offset=search_offset;', r'''        request.maximum_opportunity_attempts=2;request.opportunity_search_offset=search_offset;
        if(live_proposed_approach){
          const bool bypass=entry_pending_time.has_value()||task.state()==ContactWindowState::COMMIT;
          const auto policy=observed_static_offline::entry_policy_search(request.terminal_times_s,
            entry_quality,bypass,request.prefer_longest_horizon,search_offset,1030.);
          request.terminal_times_s=policy.times;request.opportunity_search_offset=policy.effective_offset;
        }''')
    replace('      auto request = data; auto & f = request.forecast;',
            '      auto request = data; auto & f = request.forecast;\n      std::vector<double> entry_source_offers;')
    replace('      request.terminal_times_s=generated.times_s;',
            '      request.terminal_times_s=generated.times_s;entry_source_offers=generated.times_s;')
    replace('std::quoted(!eligible?"SOURCE_OR_INITIAL_CONTRACT_REJECTED":"UNTRIED")',
            'std::quoted(!eligible?(live_proposed_approach&&std::find(entry_source_offers.begin(),entry_source_offers.end(),endpoint)!=entry_source_offers.end()?(endpoint+1.>1030.?"OUTSIDE_ORIGINAL_TAIL_BUDGET":"INFORMATION_DEFERRED"):"SOURCE_OR_INITIAL_CONTRACT_REJECTED"):"UNTRIED")')
    replace('std::quoted(!covered?"NO_TRUSTED_HORIZON":attempt==result.attempts.end()?"UNTRIED":"TRIED")',
            'std::quoted(!covered?(live_proposed_approach&&std::find(entry_source_offers.begin(),entry_source_offers.end(),t)!=entry_source_offers.end()?(t+1.>1030.?"OUTSIDE_ORIGINAL_TAIL_BUDGET":"INFORMATION_DEFERRED"):"NO_TRUSTED_HORIZON"):attempt==result.attempts.end()?"UNTRIED":"TRIED")')
    replace('      const auto before = TerminalNominalModel::pack_state(x);\n      auto result = receipt_failure?',
            '      const auto entry_previous_pending=entry_pending_time;\n      const auto before = TerminalNominalModel::pack_state(x);\n      auto result = receipt_failure?')
    replace('      pending_confirmation = result.state == ContactWindowState::WAIT &&', r'''      bool entry_safe_abort=false;
      if(live_proposed_approach){
        const auto bound_at=[&](double T){return std::any_of(result.attempts.begin(),result.attempts.end(),
          [T](const auto & a){return a.terminal_time_s==T&&a.evaluation.status==ContactTerminalStatus::kBound;});};
        if(entry_previous_pending&&result.state==ContactWindowState::WAIT&&!bound_at(*entry_previous_pending)){
          task.abort("SAFE_ABORT_NOT_RECOVERY",owner,at(now));entry_safe_abort=true;
          events<<observed_static_offline::Json{{"kind","EARLY_HANDOVER_CANCEL"},{"time",now},{"cycle",cycle},
            {"pending_T",*entry_previous_pending},{"reason","SAFE_ABORT_NOT_RECOVERY"},
            {"task_state",int(task.state())},{"owner",int(owner.state())}}.dump()<<'\n';
        }
        const bool bound=result.terminal_time_s&&bound_at(*result.terminal_time_s);
        if(!entry_safe_abort&&result.state==ContactWindowState::WAIT&&bound){
          entry_pending_time=result.terminal_time_s;
          if(owner.state()==RuntimeControlOwnershipState::TERMINAL_READY){
            ASSERT_TRUE(owner.request_handover(at(now)))<<owner.last_rejection_reason();
            events<<observed_static_offline::Json{{"kind","EARLY_HANDOVER_REQUEST"},{"time",now},{"cycle",cycle},
              {"pending_T",*entry_pending_time},{"owner",int(owner.state())},{"request_generation",owner.request_generation()},
              {"cache_time",cache_time},{"adoption_sequence",adopted},{"terminal_adoption",false}}.dump()<<'\n';
          }
        }else{entry_pending_time.reset();}
      }
      pending_confirmation = result.state == ContactWindowState::WAIT &&''')
    replace('      if (result.command) {adopt(*result.command,"TERMINAL");', r'''      if(entry_safe_abort){
        stopped=true;stop="SAFE_ABORT_NOT_RECOVERY";
        if(kRecordCommonTerminationPeriods){record_control_period(false,false);}break;
      }
      if (result.command) {adopt(*result.command,"TERMINAL");''')
    replace('        body_feedback=true;held=true;\n        events << "{\\"kind\\":\\"BODY_REQUEST_ACCEPTED', r'''        body_feedback=true;held=true;
        if(live_proposed_approach){events<<observed_static_offline::Json{{"kind","HANDOVER_HOLD"},{"time",now},
          {"cycle",cycle},{"end",end},{"mode","UNQUALIFIED_HANDOVER_HOLD"},{"cache_time",cache_time},
          {"adoption_sequence",adopted},{"Source_or_Proposed_path_qualified",false}}.dump()<<'\n';}
        events << "{\"kind\":\"BODY_REQUEST_ACCEPTED''')
    replace('if(observed_source){f << ",\\"prediction_purpose\\":"',
            'if(observed_source){f << ",\\"entry_information_policy\\":\\"observed_entry_information_v1\\""\n    << ",\\"prediction_purpose\\":"')
    replace('  const auto refresh = [&](double now, bool position, bool ready) {\n'
            '    auto clock = at(now);ASSERT_TRUE(owner.observe_vehicle_state({ownership_test::signal(clock)},clock));\n'
            '    clock = at(now);ASSERT_TRUE(owner.observe_heartbeat(ownership_test::signal(clock),clock));\n'
            '    clock = at(now);ASSERT_TRUE(owner.observe_recovery_source(ownership_test::signal(clock),clock));\n'
            '    clock = at(now);ASSERT_TRUE(owner.observe_feedback(ownership_test::feedback(position,clock),clock));\n'
            '    if (ready) {clock = at(now);ASSERT_TRUE(owner.set_terminal_ready(ownership_test::readiness(clock),clock));}\n'
            '  };', r'''  const auto ownership_clock_record=[](const RuntimeClock & clock) {
    return observed_static_offline::Json{{"now_s",clock.now_s},{"epoch",clock.epoch},
      {"event_sequence",clock.event_sequence},{"reset",clock.reset}};
  };
  const auto ownership_timing_record=[](const RuntimeTimedEvidence & timing) {
    return observed_static_offline::Json{{"sample_time_s",timing.sample_time_s},{"receive_time_s",timing.receive_time_s},
      {"epoch",timing.epoch},{"receive_sequence",timing.receive_sequence},{"valid",timing.valid},{"source",timing.source}};
  };
  const auto ownership_vector=[](const auto & value) {
    return std::vector<double>(value.data(),value.data()+value.size());
  };
  const auto refresh = [&](double now, bool position, bool ready, int feedback_cycle=-1) {
    auto clock = at(now);ASSERT_TRUE(owner.observe_vehicle_state({ownership_test::signal(clock)},clock));
    clock = at(now);ASSERT_TRUE(owner.observe_heartbeat(ownership_test::signal(clock),clock));
    clock = at(now);ASSERT_TRUE(owner.observe_recovery_source(ownership_test::signal(clock),clock));
    clock = at(now);
    const auto actual_feedback=ownership_test::feedback(position,clock);
    const auto feedback_owner_before=owner.state();
    const bool feedback_accepted=owner.observe_feedback(actual_feedback,clock);
    if (live_proposed_approach&&!position) {
      const auto & status=actual_feedback.status;const auto & control=actual_feedback.control;
      events<<observed_static_offline::Json{{"kind","BODY_RATES_FEEDBACK"},{"schema","observed_body_rates_feedback_v1"},
        {"time",clock.now_s},{"cycle",feedback_cycle},{"clock",ownership_clock_record(clock)},
        {"feedback",{{"status",{{"message_version",status.message_version},{"nav_state",status.nav_state},
          {"arming_state",status.arming_state},{"failsafe",status.failsafe},{"timing",ownership_timing_record(status.timing)}}},
          {"control",{{"message_version",control.message_version},{"flag_armed",control.flag_armed},
            {"flag_control_manual_enabled",control.flag_control_manual_enabled},{"flag_control_auto_enabled",control.flag_control_auto_enabled},
            {"flag_control_offboard_enabled",control.flag_control_offboard_enabled},{"flag_control_position_enabled",control.flag_control_position_enabled},
            {"flag_control_velocity_enabled",control.flag_control_velocity_enabled},{"flag_control_altitude_enabled",control.flag_control_altitude_enabled},
            {"flag_control_climb_rate_enabled",control.flag_control_climb_rate_enabled},{"flag_control_acceleration_enabled",control.flag_control_acceleration_enabled},
            {"flag_control_attitude_enabled",control.flag_control_attitude_enabled},{"flag_control_rates_enabled",control.flag_control_rates_enabled},
            {"flag_control_allocation_enabled",control.flag_control_allocation_enabled},{"flag_control_termination_enabled",control.flag_control_termination_enabled},
            {"timing",ownership_timing_record(control.timing)}}}}},
        {"owner_before",int(feedback_owner_before)},{"owner_after",int(owner.state())},{"request_generation",owner.request_generation()},
        {"requested_mode",int(owner.requested_mode())},{"observed_mode",int(owner.observed_mode())},{"request_result",int(owner.request_result())},
        {"accepted",feedback_accepted},{"terminal_output_eligible",owner.terminal_output_eligible()},
        {"state",ownership_vector(TerminalNominalModel::pack_state(x))},{"cache",ownership_vector(TerminalNominalModel::pack_control(cache))},
        {"old",ownership_vector(TerminalNominalModel::pack_control(old))},{"cache_time",cache_time},{"adoption_sequence",adopted},
        {"producer",producer},{"task_generation",task.generation()}}.dump()<<'\n';
    }
    ASSERT_TRUE(feedback_accepted);
    if (ready) {clock = at(now);ASSERT_TRUE(owner.set_terminal_ready(ownership_test::readiness(clock),clock));}
  };''')
    replace('    refresh(now,!body_feedback,entered && !recovering);',
            '    refresh(now,!body_feedback,entered && !recovering,cycle);')
    replace('            ASSERT_TRUE(owner.request_handover(at(now)))<<owner.last_rejection_reason();\n'
            '            events<<observed_static_offline::Json{{"kind","EARLY_HANDOVER_REQUEST"},{"time",now},{"cycle",cycle},\n'
            '              {"pending_T",*entry_pending_time},{"owner",int(owner.state())},{"request_generation",owner.request_generation()},\n'
            '              {"cache_time",cache_time},{"adoption_sequence",adopted},{"terminal_adoption",false}}.dump()<<\'\\n\';', r'''            const auto handover_clock=at(now);const auto handover_owner_before=owner.state();
            const bool handover_accepted=owner.request_handover(handover_clock);
            events<<observed_static_offline::Json{{"kind","EARLY_HANDOVER_REQUEST"},{"schema","observed_body_handover_request_v1"},
              {"time",handover_clock.now_s},{"cycle",cycle},{"clock",ownership_clock_record(handover_clock)},
              {"owner_before",int(handover_owner_before)},{"owner_after",int(owner.state())},{"request_generation",owner.request_generation()},
              {"requested_mode",int(owner.requested_mode())},{"observed_mode",int(owner.observed_mode())},{"request_result",int(owner.request_result())},
              {"accepted",handover_accepted},{"pending_T",*entry_pending_time},{"owner",int(owner.state())},
              {"cache_time",cache_time},{"adoption_sequence",adopted},{"terminal_adoption",false},
              {"cache",ownership_vector(TerminalNominalModel::pack_control(cache))},{"producer",producer},
              {"task_generation",task.generation()},{"terminal_output_eligible",owner.terminal_output_eligible()}}.dump()<<'\n';
            ASSERT_TRUE(handover_accepted)<<owner.last_rejection_reason();''')
    replace('        ASSERT_TRUE(owner.record_request_result({owner.request_generation(),ControlModeRequestResult::ACCEPTED},at(now+.001)));',
            r'''        const auto accepted_clock=at(now+.001);const auto accepted_owner_before=owner.state();
        const bool request_accepted=owner.record_request_result({owner.request_generation(),ControlModeRequestResult::ACCEPTED},accepted_clock);
        if(live_proposed_approach){events<<observed_static_offline::Json{{"kind","BODY_REQUEST_ACCEPTED"},
          {"schema","observed_body_request_accepted_v1"},{"time",accepted_clock.now_s},{"cycle",cycle},
          {"clock",ownership_clock_record(accepted_clock)},{"owner_before",int(accepted_owner_before)},{"owner_after",int(owner.state())},
          {"request_generation",owner.request_generation()},{"requested_mode",int(owner.requested_mode())},
          {"observed_mode",int(owner.observed_mode())},{"request_result",int(owner.request_result())},{"accepted",request_accepted},
          {"terminal_output_eligible",owner.terminal_output_eligible()},{"feedback_yet",false},
          {"cache_time",cache_time},{"adoption_sequence",adopted},{"cache",ownership_vector(TerminalNominalModel::pack_control(cache))},
          {"producer",producer},{"task_generation",task.generation()}}.dump()<<'\n';}
        ASSERT_TRUE(request_accepted);''')
    replace('        events << "{\\"kind\\":\\"BODY_REQUEST_ACCEPTED\\",\\"time\\":" << now+.001 << ",\\"feedback_yet\\":false}\\n";',
            '        if(!live_proposed_approach){events << "{\\"kind\\":\\"BODY_REQUEST_ACCEPTED\\",\\"time\\":" << now+.001 << ",\\"feedback_yet\\":false}\\n";}')
    replace('          {"adoption_sequence",adopted},{"Source_or_Proposed_path_qualified",false}}.dump()<<\'\\n\';}',
            r'''          {"adoption_sequence",adopted},{"Source_or_Proposed_path_qualified",false},
          {"cache",ownership_vector(TerminalNominalModel::pack_control(cache))},{"old",ownership_vector(TerminalNominalModel::pack_control(old))},
          {"state",ownership_vector(TerminalNominalModel::pack_state(x))},{"producer",producer},
          {"request_generation",owner.request_generation()},{"task_generation",task.generation()}}.dump()<<'\n';}''')
    replace('  RuntimeControlOwnershipStateMachine owner(ownership_test::synthetic_limits());',
            '  const auto ownership_limits=ownership_test::synthetic_limits();\n'
            '  RuntimeControlOwnershipStateMachine owner(ownership_limits);')
    replace('  std::optional<observed_static_offline::Json> active_source_receipt;', r'''  std::optional<observed_static_offline::Json> latest_source_receipt,pinned_source_receipt;
  observed_static_offline::Json latest_source_frame,pinned_source_frame;
  const observed_static_offline::Json * active_source_receipt=nullptr;
  std::uint64_t pinned_task_generation=0;''')
    replace('  const auto feedback = [&](const ContactWindowInput &, const TerminalNominalState & state,', r'''  const auto source_use=[&](const observed_static_offline::Json & used,const ContactPredictionPacket & packet,
      int current_tick,const char * phase,const char * role,std::size_t dense,double begin,double end) {
    const auto values=[](const auto & value){return std::vector<double>(value.data(),value.data()+value.size());};
    events<<observed_static_offline::Json{{"kind","SOURCE_USE"},{"schema","certified_forecast_source_use_v1"},
      {"forecast_profile","CERTIFIED_HORIZON"},{"current_tick",current_tick},{"time",time},{"phase",phase},{"role",role},
      {"source_tick",used.at("sequence")},{"packet_sequence",packet.sequence},{"epoch",packet.epoch},
      {"observation_time",packet.observation_time_s},{"origin_time",packet.origin_time_s},
      {"publish_time",packet.publish_time_s},{"receive_time",packet.receive_time_s},
      {"artifact_hash",used.at("artifact_sha256")},{"proof_prefix_hash",used.at("proof_prefix_sha256")},
      {"axis_generations",used.at("axis_generation")},{"task_generation",task.generation()},
      {"source_grid",{{"base_time_s",1000.},{"source_tick",used.at("sequence")},{"current_tick",current_tick}}},
      {"initial_dense_index",dense},{"initial_coarse_index",dense/10},
      {"required_interval",{{"begin",begin},{"end",end}}},
      {"actual_state",values(TerminalNominalModel::pack_state(x))},
      {"actual_previous",values(TerminalNominalModel::pack_control(cache))},{"measured_omega",values(measured_omega())},
      {"actual_cache_time",cache_time}}.dump()<<'\n';
  };
  const auto feedback = [&](const ContactWindowInput &, const TerminalNominalState & state,''')
    replace('    ContactWindowInput data;\n    if(frame.value("ready",false)){', r'''    // Generation changes invalidate old physical information; absent samples alone do not renew or revoke H.
    if(latest_source_receipt&&(frame.at("axis_generation")!=latest_source_receipt->at("axis_generation")||
      (!frame.value("ready",false)&&frame.at("observation").at("available").get<bool>()))) {
      latest_source_receipt.reset();pinned_source_receipt.reset();pinned_task_generation=0;
      if(frame.value("ready",false)){proof_loader.clear_pin();}else{proof_loader.invalidate();}
    }
    active_source_receipt=nullptr;
    ContactWindowInput data;
    if(frame.value("ready",false)){''')
    replace('      active_source_receipt=source_proof;\n    }else{\n      active_source_receipt.reset();\n    }', r'''      proof_loader.authorize_continuity(source_proof);
      latest_source_receipt=source_proof;
      // forecast只需原frame身份；完整数学证据仍在原journal和receipt，不重复保留大矩阵。
      latest_source_frame={{"tick",frame.at("tick")},{"origin",frame.at("origin")}};
      active_source_receipt=&*latest_source_receipt;
    }''')
    replace('      auto request = data; auto & f = request.forecast;', r'''      auto request = data;
      if(pinned_source_receipt&&pinned_task_generation!=task.generation()) {
        pinned_source_receipt.reset();proof_loader.clear_pin();pinned_task_generation=0;
      }
      if(task.state()==ContactWindowState::COMMIT&&pinned_source_receipt) {
        active_source_receipt=&*pinned_source_receipt;
        const auto source_tick=pinned_source_receipt->at("sequence").get<std::uint64_t>();
        request=observed_static_offline::forecast(pinned_source_frame,*pinned_source_receipt,x,cache,c.model,
          task.generation(),ContactObservedClockGrid{1000.,source_tick,static_cast<std::uint64_t>(cycle)},now);
      }else if(data.forecast.packet.prediction_valid&&latest_source_receipt) {
        active_source_receipt=&*latest_source_receipt;
        request=observed_static_offline::forecast(latest_source_frame,*latest_source_receipt,x,cache,c.model,
          task.generation(),ContactObservedClockGrid{1000.,static_cast<std::uint64_t>(cycle),static_cast<std::uint64_t>(cycle)},now);
      }
      auto & f = request.forecast;''')
    replace('      const auto generated=generate_contact_opportunities(request,now,purpose,expected_proof,proof_loader.validator());', r'''      const auto generated=[&]() {
        if(task.state()==ContactWindowState::COMMIT&&pinned_source_receipt&&capture_deadline) {
          ContactOpportunityInput fixed;fixed.status=ContactPredictionStatus::kAccepted;
          if(*capture_deadline>now){fixed.times_s.push_back(*capture_deadline);}
          fixed.reason="ORIGINAL_COMMIT_LOCKED_TIME";return fixed;
        }
        return generate_contact_opportunities(request,now,purpose,expected_proof,proof_loader.validator());
      }();''')
    replace('      const auto entry_previous_pending=entry_pending_time;', r'''      if(active_source_receipt&&f.packet.prediction_valid) {
        double required_end=now;for(double T:request.terminal_times_s){required_end=std::max(required_end,T);}
        source_use(*active_source_receipt,f.packet,cycle,task.state()==ContactWindowState::COMMIT?"COMMIT":"WINDOW",
          task.state()==ContactWindowState::COMMIT?"PINNED_COMMIT":"FRESH_WINDOW",f.initial.point_index,now,required_end);
      }
      const auto entry_previous_pending=entry_pending_time;''')
    replace('if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}active=true;++terminal_count;}', r'''if(stopped){if(kRecordCommonTerminationPeriods){record_control_period(false,active && !recovering);}break;}
        if(!pinned_source_receipt) {
          ASSERT_TRUE(active_source_receipt);proof_loader.pin(*active_source_receipt);
          pinned_source_receipt=*active_source_receipt;pinned_source_frame=latest_source_frame;pinned_task_generation=task.generation();
        }
        active=true;++terminal_count;}''')
    replace('        ASSERT_FALSE(result.evidence); recovering=true; recovery_start=now;recovery_z=x.position_com_ned_m.z();', r'''        ASSERT_FALSE(result.evidence);
        pinned_source_receipt.reset();proof_loader.clear_pin();pinned_task_generation=0;active_source_receipt=nullptr;
        recovering=true; recovery_start=now;recovery_z=x.position_com_ned_m.z();''')
    replace('  const auto postcapture_command=[&](const ContactWindowInput & source,std::size_t point,double hold) {\n    const auto & packet=source.forecast.packet;', r'''  const auto postcapture_command=[&](const ContactWindowInput &,std::size_t point,double hold,int source_cycle) {
    if(!latest_source_receipt){stopped=true;stop="POSTCAPTURE_SOURCE_RECEIPT_MISSING";return false;}
    active_source_receipt=&*latest_source_receipt;
    const auto packet=observed_static_offline::packet_from_receipt(*active_source_receipt,
      observed_static_offline::ConsumerProfile::kCertifiedHorizon);
    const auto source_tick=active_source_receipt->at("sequence").get<std::uint64_t>();
    if(source_tick>static_cast<std::uint64_t>(source_cycle)){stopped=true;stop="POSTCAPTURE_SOURCE_GRID_REJECTED";return false;}
    point=10*(source_cycle-source_tick)+point;
    const ContactObservedClockGrid grid{1000.,source_tick,static_cast<std::uint64_t>(source_cycle)};''')
    replace('      std::abs(packet.origin_time_s+packet.points[point].mean.relative_time_s-time)>1e-10)',
            '      !contact_observed_grid_point(grid,packet.origin_time_s,point,time))')
    replace('        proof_loader.validator(),proof_loader.continuous_validator());',
            '        proof_loader.validator(),proof_loader.continuous_validator(),observed_static_offline::ConsumerProfile::kCertifiedHorizon);')
    replace('      requested=normal_mpc.request(x,omega,continuous,c.model,cache,time,*capture_deadline,hold,', r'''      const double required_end=std::max(time+hold,*capture_deadline+.9);
      if(required_end-packet.origin_time_s>continuous.horizon()) {throw std::runtime_error("POSTCAPTURE_PLANNING_HORIZON_EXPIRED");}
      source_use(*active_source_receipt,packet,source_cycle,"POSTCAPTURE","LATEST_POSTCAPTURE",point,time,required_end);
      requested=normal_mpc.request(x,omega,continuous,c.model,cache,time,*capture_deadline,hold,''')
    replace('        if (request.maximum_opportunity_attempts != 0 && !result.attempts.empty()) {',
            '        if (request.maximum_opportunity_attempts != 0 && !result.attempts.empty() && result.state!=ContactWindowState::COMMIT) {')
    replace('postcapture_command(data,0,.05)', 'postcapture_command(data,0,.05,cycle)')
    replace('postcapture_command(data,4,.03)', 'postcapture_command(data,4,.03,cycle)')
    replace(r'''if(observed_source){f << ",\"entry_information_policy\":\"observed_entry_information_v1\""''',
            r'''if(observed_source){f << ",\"forecast_continuity_policy\":\"certified_forecast_continuity_v1\""
    << ",\"entry_information_policy\":\"observed_entry_information_v1\""''')
    # COMMIT may consume the pinned certificate while the current publication is genuinely H0.
    replace(r'''        for(std::size_t j=0;j<data.terminal_times_s.size();++j){
          if(j){events << ',';}const double endpoint=data.terminal_times_s[j];''',
            r'''        for(std::size_t j=1;j<f.request.trajectory.node_times_s.size();++j){
          if(j!=1){events << ',';}const double endpoint=f.request.trajectory.epoch_origin_s+f.request.trajectory.node_times_s[j];''')
    replace(r'''      events << ",\"direct_plant_advances\":0,\"attempts\":" << result.attempts.size();''',
            r'''      events << ",\"direct_plant_advances\":0,\"attempts\":" << result.attempts.size()
        << ",\"generation_at_request\":" << f.initial.expected_generation
        << ",\"generation\":" << task.generation();''')
    replace(r'''        events << ",\"generation\":" << task.generation() << ",\"recovery_acks\":" << recovery_acks''',
            r'''        events << ",\"recovery_acks\":" << recovery_acks''')
    replace('  const auto postcapture_command=[&]',
            '  bool postcapture_used_cache_hold=false;\n  const auto postcapture_command=[&]')
    replace('      if(required_end-packet.origin_time_s>continuous.horizon()) {throw std::runtime_error("POSTCAPTURE_PLANNING_HORIZON_EXPIRED");}',r'''
      if(required_end-packet.origin_time_s>continuous.horizon()) {
        if(strict_plant || postcapture_used_cache_hold || stopped || producer!="POSTCAPTURE_NORMAL_FEEDBACK"){
          throw std::runtime_error("POSTCAPTURE_PLANNING_HORIZON_EXPIRED");
        }
        const auto audit=normal_mpc.final_preload_cache_hold(x,omega,continuous,c.model,cache,cache_time,time,
          *capture_deadline,hold,owner.state()==RuntimeControlOwnershipState::APPROACH_CONTROL);
        if(!audit.at("valid").get<bool>()){
          events<<observed_static_offline::Json{{"kind","FINAL_PRELOAD_CACHE_HOLD_REJECTED"},
            {"time",time},{"audit",audit}}.dump()<<'\n';
          stopped=true;stop=audit.at("reason").get<std::string>();return false;
        }
        const auto packed=TerminalNominalModel::pack_control(cache),before=TerminalNominalModel::pack_control(old);
        const auto state=TerminalNominalModel::pack_state(x);
        events<<observed_static_offline::Json{{"kind","FINAL_PRELOAD_CACHE_HOLD"},
          {"schema","observed_final_preload_cache_hold_event_v1"},{"policy","bounded_final_preload_cache_hold_v1"},
          {"time",time},{"end",*capture_deadline+1.},{"hold_s",hold},{"capture_Tc",*capture_deadline},
          {"cycle",source_cycle},{"source_sequence",packet.sequence},{"source_point",point},
          {"source_origin",packet.origin_time_s},{"source_identity",continuous.identity()},
          {"cache_time",cache_time},{"adoption_sequence",adopted},{"producer",producer},
          {"owner",int(owner.state())},{"task_generation",task.generation()},
          {"cache",std::vector<double>(packed.data(),packed.data()+packed.size())},
          {"old",std::vector<double>(before.data(),before.data()+before.size())},
          {"state",std::vector<double>(state.data(),state.data()+state.size())},
          {"omega",std::vector<double>(omega.data(),omega.data()+omega.size())},
          {"new_adoption",false},{"source_future_claim",false},{"valid",true},
          {"strict_cache_hold_gate",nullptr},{"audit",audit}}.dump()<<'\n';
        postcapture_used_cache_hold=true;return true;
      }''')
    replace('if(!postcapture_command(data,0,.05,cycle)){record_control_period(false,false);break;}++continuation_commands;',
            'if(!postcapture_command(data,0,.05,cycle)){record_control_period(false,false);break;}\n      if(!postcapture_used_cache_hold){++continuation_commands;}')
    replace('      advance(std::min(end,*capture_deadline+1.),"POSTCAPTURE_NORMAL_FEEDBACK");continue;\n    }\n    if(live_proposed_approach){',r'''
      advance(std::min(end,*capture_deadline+1.),postcapture_used_cache_hold?"FINAL_PRELOAD_CACHE_HOLD":"POSTCAPTURE_NORMAL_FEEDBACK");
      if(postcapture_used_cache_hold){
        const auto packed=TerminalNominalModel::pack_control(cache),before=TerminalNominalModel::pack_control(old);
        const auto state=TerminalNominalModel::pack_state(x);const auto omega=measured_omega();
        events<<observed_static_offline::Json{{"kind","FINAL_PRELOAD_CACHE_HOLD_FINISH"},
          {"time",time},{"cycle",cycle},{"cache_time",cache_time},{"adoption_sequence",adopted},{"producer",producer},
          {"owner",int(owner.state())},{"task_generation",task.generation()},{"stopped",stopped},
          {"cache",std::vector<double>(packed.data(),packed.data()+packed.size())},
          {"old",std::vector<double>(before.data(),before.data()+before.size())},
          {"state",std::vector<double>(state.data(),state.data()+state.size())},
          {"omega",std::vector<double>(omega.data(),omega.data()+omega.size())}}.dump()<<'\n';
      }
      continue;
    }
    if(live_proposed_approach){''')
    replace(r'''    << ",\"entry_information_policy\":\"observed_entry_information_v1\""''',
            r'''    << ",\"entry_information_policy\":\"observed_entry_information_v1\""
    << ",\"postcapture_cache_tail_policy\":\"bounded_final_preload_cache_hold_v1\""''')
    replace('  observed_static_offline::ProposedApproach proposed_approach;','  observed_static_offline::ProposedApproach proposed_approach(true);')
    replace('      f.extrapolate_reservation_increments = true;','      f.extrapolate_reservation_increments = true;\n      f.require_terminal_thrust_release=live_proposed_approach;')
    replace('ContactObservedClockGrid{1000.,static_cast<std::uint64_t>(cycle),static_cast<std::uint64_t>(cycle)}});','ContactObservedClockGrid{1000.,static_cast<std::uint64_t>(cycle),static_cast<std::uint64_t>(cycle)}},true);')
    replace('{"schema","observed_static_proposed_approach_trial_v1"},{"case",','{"schema","observed_static_proposed_approach_trial_v1"},{"reference_policy","observed_release_compatible_approach_v1"},{"case",')
    replace('if(observed_source){f << ",\\"forecast_continuity_policy\\":\\"certified_forecast_continuity_v1\\""','if(observed_source){f << ",\\"forecast_continuity_policy\\":\\"certified_forecast_continuity_v1\\""\n    << ",\\"terminal_handover_policy\\":\\"observed_terminal_thrust_release_v1\\""')
    generated = out / 'observed_static_test.cpp'
    generated.write_text(code)
    # 同一离线ELF仅在显式diagnostic下忽略deadline；strict使用原比较和阈值。
    package = here.parent.parent
    diagnostic_sources = {}
    for name in ['terminal_nmpc_solver.cpp', 'contact_window_task.cpp']:
        original = (package / 'src' / name).read_text()
        diagnostic = '#include "runtime_mode.hpp"\n' + original
        edits = ([(' || elapsed_s > kDevelopmentDeadlineS',
                   ' || (!observed_static_offline::diagnostic_mode() && elapsed_s > kDevelopmentDeadlineS)')] if name == 'terminal_nmpc_solver.cpp' else [
            ('out.elapsed_s > TerminalNominalModel::kNominalDtS && state_ == State::COMMIT',
             '!observed_static_offline::diagnostic_mode() && out.elapsed_s > TerminalNominalModel::kNominalDtS && state_ == State::COMMIT'),
            ('elapsed() > wall_budget && state_ != State::ABORT',
             '!observed_static_offline::diagnostic_mode() && elapsed() > wall_budget && state_ != State::ABORT'),
            ('if (elapsed() > wall_budget)', 'if (!observed_static_offline::diagnostic_mode() && elapsed() > wall_budget)')])
        for before, after in edits:
            if diagnostic.count(before) != 1:
                raise RuntimeError('diagnostic deadline insertion changed: ' + before)
            diagnostic = diagnostic.replace(before, after)
        (out / name).write_text(diagnostic)
        diagnostic_sources[name] = dict(original_sha256=hashlib.sha256(original.encode()).hexdigest(),
                                       diagnostic_sha256=hashlib.sha256(diagnostic.encode()).hexdigest(), edits=edits)
    (out / 'observed_harness_generation.json').write_text(json.dumps(dict(
        parent_generated_sha256=hashlib.sha256(raw).hexdigest(),
        generated_sha256=hashlib.sha256(code.encode()).hexdigest(), patches=patches,
        diagnostic_deadline_sources=diagnostic_sources,
        original_generators_unchanged=True, source_consumption_registered=True,
        strict_scheduler='STEADY_CLOCK_THREAD_ORIGINAL_TRACE',
        strict_qualification_from='INDEPENDENT_EVALUATE_STRICT_ONLY'), indent=2) + '\n')


if __name__ == '__main__':
    main()
