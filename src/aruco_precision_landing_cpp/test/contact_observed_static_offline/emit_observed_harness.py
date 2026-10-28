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

    replace('#include "normal_slew_mpc.hpp"', '#include "normal_slew_mpc.hpp"\n#include "sensor_source.hpp"\n#include "warmup_estimator.hpp"\n#include "window_adapter.hpp"\n#include <cstdlib>\n#include <fcntl.h>\n#include <unistd.h>')
    replace('  const auto feedback = [&](const ContactWindowInput & data, const TerminalNominalState & state,\n'
            '      const TerminalNominalControl & previous, int cycle) {\n'
            '      return feedback_source ? feedback_source(data,state,previous,cycle) : common_feedback(data,state,previous,cycle);\n'
            '    };', '  observed_static_offline::ReceiptLoader proof_loader(c.epoch);\n'
            '  observed_static_offline::WarmupEstimator warmup;')
    replace('purpose,expected_proof);\n  std::uint64_t sequence',
            'purpose,expected_proof,proof_loader.validator());\n  std::uint64_t sequence')
    replace('  double time = 1000., cache_time = 999.996, ref_origin = cache_time;', r'''  double time = 1000., cache_time = 999.996, ref_origin = cache_time;
  const auto feedback = [&](const ContactWindowInput &, const TerminalNominalState & state,
      const TerminalNominalControl & previous, int) {
    RigidPointKinematics com{state.position_com_ned_m,state.velocity_com_ned_mps,
      c.model.gravity_mps2*Eigen::Vector3d::UnitZ()-previous.collective_thrust_n/c.model.mass_kg*
      (state.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ())};
    const auto body=shift_rigid_body_point(com,state.orientation_body_frd_to_ned,
      previous.body_rate_sp_frd_radps,Eigen::Vector3d::Zero(),-c.model.r_bg_body_m);
    if(!body){throw std::runtime_error("BODY_ORIGIN_ESTIMATE_INVALID");}
    return warmup.feedback({body->position_ned_m,body->velocity_ned_mps,body->acceleration_ned_mps2,
      state.orientation_body_frd_to_ned},time);
  };''')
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
    replace('  bool contact_continuation=false;int continuation_commands=0;normal_slew::Controller normal_mpc;', r'''  bool contact_continuation=false;int continuation_commands=0;normal_slew::Controller normal_mpc;
  // 本目标只允许显式零计算时延诊断；每个真实墙钟样本仍完整保存。
  constexpr bool zero_compute_delay_assumption=true;
  observed_static_offline::Source live_source;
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
    for tail in ['{stop="COMPLETE_API_DEADLINE_REJECTED";stopped=true;}',
                 '{stop="COMPLETE_API_DEADLINE_REJECTED";stopped=true;break;}']:
        replace('if(elapsed>.05 && (!kRecordCommonTerminationPeriods || !stopped))' + tail,
                'if(elapsed>.05 && !zero_compute_delay_assumption && (!kRecordCommonTerminationPeriods || !stopped))' + tail)
    replace('    actual_contact::PeriodTiming contact_period(contact_periods,start,cycle,now,contact_continuation,contact_trace);\n', '')
    replace('    const auto start = std::chrono::steady_clock::now();period_start=start;period_time_s=now; const auto & data = common.at(cycle);', r'''    const auto start = std::chrono::steady_clock::now();period_start=start;period_time_s=now;
    actual_contact::PeriodTiming contact_period(contact_periods,start,cycle,now,contact_continuation,contact_trace);
    if(!storage_admission()){break;}
    // GT只在此传感器边界出现；按当前实际cache转换同刻COM到body原点，绝不取旧coasting帧。
    RigidPointKinematics com{x.position_com_ned_m,x.velocity_com_ned_mps,
      c.model.gravity_mps2*Eigen::Vector3d::UnitZ()-cache.collective_thrust_n/c.model.mass_kg*
      (x.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ())};
    const auto body=shift_rigid_body_point(com,x.orientation_body_frd_to_ned,
      cache.body_rate_sp_frd_radps,Eigen::Vector3d::Zero(),-c.model.r_bg_body_m);
    if(!body){stopped=true;stop="BODY_ORIGIN_ESTIMATE_INVALID";break;}
    const auto journal=std::filesystem::path("source")/("frame_"+std::to_string(cycle));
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
    receipt["body_position"]=values(body->position_ned_m);receipt["body_velocity"]=values(body->velocity_ned_mps);
    receipt["journal_directory"]=journal.string();receipt["source_result_path"]=(journal/"result.json").string();
    receipt["source_input_path"]=(journal/"input.json").string();
    receipt["request_model_time"]=time;receipt["return_model_time"]=time;
    receipt["compute_wallclock_s"]=source_elapsed;receipt["zero_compute_delay_assumption"]=true;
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
    const double complete_source_elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-source_started).count();
    source_timing<<observed_static_offline::Json{{"tick",cycle},{"model_time",time},
      {"step_wallclock_s",source_elapsed},{"complete_source_wallclock_s",complete_source_elapsed}}.dump()<<'\n';
    source_timing.flush();sync_file("source_timing.jsonl");
    events<<"{\"kind\":\"LIVE_SOURCE_RESULT\",\"time\":"<<time<<",\"cycle\":"<<cycle
      <<",\"ready\":"<<frame.value("ready",false)<<",\"failed\":"<<frame.value("failed",false)
      <<",\"compute_wallclock_s\":"<<source_elapsed<<",\"reason\":"<<std::quoted(frame.value("reason",std::string()))<<"}\n";
    if(frame.value("failed",false)){stopped=true;stop=frame.value("reason",std::string("SOURCE_FAILED"));break;}
    ContactWindowInput data;
    if(frame.value("ready",false)){
      if(!source_proof.value("verified",false)){
        stopped=true;stop=source_proof.value("reason",std::string("SOURCE_RECEIPT_REJECTED"));break;
      }
      data=observed_static_offline::forecast(frame,source_proof,x,cache,c.model,task.generation());
    }
    // 未出版或缺图不伪造forecast；原approach仍用当前视觉KF，并由原task拒绝缺失terminal来源。
    ''')
    replace('  EXPECT_TRUE(contact_trace.finish(time,stop,continuation_commands));', r'''  {
    auto result=fresh("runner_result.json");
    observed_static_offline::Json report={{"first_blocker",stop},{"stop",stop},{"model_time",time},
      {"diagnostic_command_applied_count",adopted-1},{"qualified_command_adopted_count",0},
      {"terminal_commands",terminal_count},{"consumer_chain_executed",native_count>0||plan_count>0},
      {"native_commands",native_count},{"plan_count",plan_count},
      {"source_request_count",source_request_count},{"tick",static_cast<int>(source_request_count)-1},
      {"zero_compute_delay_assumption",true},
      {"capture_status",capture_deadline?"REACHED_UNEVALUATED":"NOT_REACHED"},
      {"first_contact_status",contact_trace.contacted()?"REACHED_UNEVALUATED":"NOT_REACHED"},
      {"continuous_dwell_status",contact_trace.contacted()?"UNRESOLVED":"NOT_REACHED"},
      {"full_offline_goal_pass",false}};
    result<<report.dump(2)<<'\n';result.flush();
  }
  EXPECT_TRUE(contact_trace.finish(time,stop,continuation_commands));''')
    cut = code.index('TEST(NormalSlewMpcContinuation, StaticFullActualCommandsWithImpactSpeed)')
    code = code[:cut] + r'''
TEST(ObservedStaticMission, CausalDiagnostic)
{
  const char * mode=std::getenv("CONTACT_OBSERVED_STATIC_MODE");
  ASSERT_TRUE(mode && std::string(mode)=="diagnostic")<<"explicit diagnostic mode required";
  // 空预测容器禁止读取旧known-synthetic轨迹；当前forecast仅来自独立验证后的live来源。
  common_mission(0,3,{},0,ContactPredictionPurpose::kOfflineObservedBounded);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
'''
    generated = out / 'observed_static_test.cpp'
    generated.write_text(code)
    # 仅此离线诊断目标移除计算墙钟拒绝；原生产/严格目标和真实elapsed记录完全保留。
    package = here.parent.parent
    diagnostic_sources = {}
    for name in ['terminal_nmpc_solver.cpp', 'contact_window_task.cpp']:
        original = (package / 'src' / name).read_text()
        diagnostic = original
        edits = ([(' || elapsed_s > kDevelopmentDeadlineS', '')] if name == 'terminal_nmpc_solver.cpp' else [
            ('out.elapsed_s > TerminalNominalModel::kNominalDtS && state_ == State::COMMIT',
             'false && out.elapsed_s > TerminalNominalModel::kNominalDtS && state_ == State::COMMIT'),
            ('elapsed() > wall_budget && state_ != State::ABORT',
             'false && elapsed() > wall_budget && state_ != State::ABORT'),
            ('if (elapsed() > wall_budget)', 'if (false && elapsed() > wall_budget)')])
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
        strict_timing_implemented=False), indent=2) + '\n')


if __name__ == '__main__':
    main()
