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
  observed_static_offline::Source live_source;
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
    const std::string command="python3 "+shell_quote(script)+" --run-root "+shell_quote(root)+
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
