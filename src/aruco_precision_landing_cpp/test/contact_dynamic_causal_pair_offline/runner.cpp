// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <nlohmann/json.hpp>
#include "contact_postcapture_evaluator.hpp"
#include "contact_window_interface_offline/window_safety.hpp"

namespace
{
using namespace aruco_precision_landing_cpp;
using Json = nlohmann::json;
using Model = TerminalNominalModel;
using Contact = ContactPostcaptureEvaluator;
constexpr double origin = 1000., tc = 1001., deadline = 1002., tick = .05, dt = .005;
constexpr std::uint64_t epoch = 20260923;
constexpr int fixed_count = 16, deadline_count = 20;
constexpr char previous_id[] = "TERMINAL_U0:19";

void require(bool condition, const char * reason)
{
  if (!condition) {throw std::invalid_argument(reason);}
}

template<typename T> Json vec(const Eigen::MatrixBase<T> & v)
{
  Json j = Json::array();
  for (Eigen::Index i = 0; i < v.size(); ++i) {j.push_back(v(i));}
  return j;
}

template<int N> Eigen::Matrix<double, N, 1> input_vector(const Json & j)
{
  require(j.is_array() && j.size() == N, "VECTOR_SHAPE");
  Eigen::Matrix<double, N, 1> result;
  for (int i = 0; i < N; ++i) {result(i) = j.at(i).get<double>();}
  require(result.allFinite(), "NONFINITE_VECTOR");
  return result;
}

TerminalNominalControl control(const Json & j)
{
  const auto v = input_vector<4>(j);
  return {v(0), v.tail<3>()};
}

Json state_json(const PostcaptureState & x)
{
  return {{"packed", vec(Contact::pack(x))}, {"contacted", x.contacted}};
}

bool command_valid(const TerminalNominalControl & u, const TerminalNominalControl & old)
{
  const auto projected = window_safety::project(old, u);
  return projected &&
         Model::pack_control(*projected) == Model::pack_control(u);
}

std::string fixed_id(int index) {return "SEALED_FIXED:" + std::to_string(index + 20);}

struct Episode
{
  TerminalNominalParameters model{Model::synthetic_development_parameters()};
  TerminalSyntheticDeckParameters motion{};
  PostcaptureParameters contact{};
  PostcaptureState state{};
  TerminalNominalControl previous{};
  std::array<TerminalNominalControl, fixed_count> schedule{};
  std::string arm;

  /** @brief 校验冻结交接、SI 控制单位、时钟及全部计划采用链，不推进模型。 */
  explicit Episode(const Json & j)
  {
    require(j.is_object() && j.size() == 12, "INPUT_SCHEMA");
    require(j.at("epoch_origin_s") == origin && j.at("tc_abs_s") == tc &&
      j.at("mission_deadline_abs_s") == deadline && j.at("epoch") == epoch, "TIMEBASE");
    require(j.at("control_units") == Json({"N", "rad/s", "rad/s", "rad/s"}), "UNITS");
    arm = j.at("arm").get<std::string>();
    require(arm == "CENTER_RELATIVE" || arm == "CONTACT_POINT", "ARM");
    const auto & scene = j.at("scene");
    require(scene.at("id") == "analytic_heave_roll" && scene.at("seed") == 0 &&
      scene.at("contact") == Json({4000.,35.,.5,.005,.04}) &&
      scene.at("plant_step_s") == dt && scene.at("planning_step_s") == tick &&
      scene.at("quiet_targets_s") == Json({.1,1.}), "SCENE");
    const auto c = input_vector<5>(scene.at("contact"));
    contact = {c(0), c(1), c(2), c(3), c(4)};
    const auto heave = input_vector<3>(scene.at("heave"));
    const auto roll = input_vector<3>(scene.at("roll"));
    require(std::abs(heave(0)) <= .01 && std::abs(roll(0)) <= .026179938779914945 &&
      heave(1) >= 0 && heave(1) <= .5 && roll(1) >= 0 && roll(1) <= .45, "MOTION_DOMAIN");
    motion.motion = TerminalSyntheticDeckMotion::kCombined;
    motion.heave_amplitude_m = heave(0);
    motion.heave_angular_frequency_radps = heave(1);
    motion.heave_phase_rad = heave(2);
    motion.roll_amplitude_rad = roll(0);
    motion.roll_angular_frequency_radps = roll(1);
    motion.roll_phase_rad = roll(2);
    model.r_dc_deck_m = input_vector<3>(j.at("target_offset_deck_m"));
    require(Model::validate_parameters(model) && model.r_dc_deck_m.z() == 0., "MODEL");
    const auto & x = j.at("actual_state");
    state.physical.position_com_ned_m = input_vector<3>(x.at("p_com_ned_m"));
    state.physical.velocity_com_ned_mps = input_vector<3>(x.at("v_com_ned_mps"));
    const auto q = input_vector<4>(x.at("quaternion_wxyz"));
    state.physical.orientation_body_frd_to_ned = Eigen::Quaterniond(q(0), q(1), q(2), q(3));
    state.omega_body_radps = input_vector<3>(x.at("omega_body_frd_radps"));
    const auto & old = j.at("previous");
    previous = control(old.at("u"));
    require(old.at("identity") == previous_id && old.at("adopted_abs_s") == 1000.95 &&
      old.at("epoch") == epoch && old.at("sequence") == 19 &&
      state.omega_body_radps == previous.body_rate_sp_frd_radps &&
      Model::validate_state(state.physical), "HANDOFF");
    const auto & rows = j.at("schedule");
    require(rows.is_array() && rows.size() == fixed_count, "SCHEDULE");
    require(j.at("old_outcome") == "TIMEOUT", "HISTORICAL_OUTCOME");
    auto prior = previous;
    auto prior_id = std::string(previous_id);
    for (int i = 0; i < fixed_count; ++i) {
      const auto & row = rows.at(i);
      require(row.at("sequence") == i + 20 && row.at("epoch") == epoch &&
        row.at("time_abs_s") == tc + i * tick && row.at("identity") == fixed_id(i) &&
        row.at("old_id") == prior_id, "ADOPTION");
      schedule[i] = control(row.at("u"));
      require(command_valid(schedule[i], prior), "COMMAND");
      prior = schedule[i];
      prior_id = fixed_id(i);
    }
    PostcaptureEvaluation current;
    require(Contact::evaluate(state, previous, previous, model, contact, motion, tc-origin,
      &current) && *std::min_element(current.original.gap_m.begin(),
      current.original.gap_m.end()) > 0., "TC_GEOMETRY");
  }

  /** @brief 原 window_cli 捕获反馈，以同刻解析甲板节点及当前实际状态请求控制。 */
  std::optional<TerminalNominalControl> feedback(const TerminalDeckNode & d, double t) const
  {
    const auto & x = state.physical;
    const auto & q = x.orientation_body_frd_to_ned;
    const auto & qd = d.orientation_deck_up_to_ned;
    const Eigen::Vector3d n = qd * Eigen::Vector3d::UnitZ();
    const double alignment = n.dot(q * -Eigen::Vector3d::UnitZ());
    if (!Model::validate_state(x) || !Model::validate_deck_node(d) ||
      !state.omega_body_radps.allFinite() || !window_safety::feedback_alignment_safe(alignment)) {
      return std::nullopt;
    }
    double vn = 0.;
    for (const auto & foot : model.support_points_body_m) {
      const Eigen::Vector3d a = foot-model.r_bg_body_m;
      const Eigen::Vector3d rho = qd.conjugate()*(x.position_com_ned_m+q*a-d.position_ned_m);
      if (std::abs(rho.x()) > model.deck_half_length_x_m ||
        std::abs(rho.y()) > model.deck_half_width_y_m) {return std::nullopt;}
      const Eigen::Vector3d projected(rho.x(),rho.y(),0.);
      const Eigen::Vector3d vm = d.velocity_ned_mps + qd*d.angular_velocity_deck_radps.cross(projected);
      vn += n.dot(x.velocity_com_ned_mps+q*state.omega_body_radps.cross(a)-vm)/4.;
    }
    const double w = motion.heave_angular_frequency_radps;
    const double az = -motion.heave_amplitude_m*w*w*std::sin(w*t+motion.heave_phase_rad);
    const double thrust = (model.mass_kg*n.z()*(az-model.gravity_mps2)-.1-contact.damping_ns_pm*vn)/alignment;
    const Eigen::AngleAxisd error(q.conjugate()*qd*TerminalSyntheticDeckTrajectory::level_deck_orientation());
    const Eigen::Vector3d rate = q.conjugate()*(qd*d.angular_velocity_deck_radps) +
      error.angle()*error.axis()/contact.rate_time_constant_s;
    if (!std::isfinite(thrust) || !rate.allFinite()) {return std::nullopt;}
    return window_safety::project(previous,{thrust,rate});
  }

  Json evaluate(const PostcaptureState & x, const TerminalNominalControl & u,
    const TerminalNominalControl & old, double t) const
  {
    PostcaptureEvaluation e;
    if (!Contact::evaluate(x,u,old,model,contact,motion,t,&e)) {return nullptr;}
    Json forces = Json::array(), rho = Json::array(), relative = Json::array();
    for (int i = 0; i < 4; ++i) {
      forces.push_back(vec(e.force_ned[i]));
      rho.push_back(vec(e.rho[i]));
      relative.push_back(vec(e.relative_velocity[i]));
    }
    return {{"gap_m",e.original.gap_m},{"vn_mps",e.original.normal_speed_mps},
      {"vt_mps",e.original.tangential_speed_mps},{"fn_model_n",vec(e.normal_force_n)},
      {"force_model_ned_n",forces},{"rho_deck_m",rho},{"relative_velocity_deck_mps",relative},
      {"loaded_feet",(e.normal_force_n.array() > 0.).count()},
      {"path39",e.original.path_margins},{"terminal42",e.original.terminal_margins},
      {"energy_j",e.energy_j}};
  }

  /** @brief 执行该臂已登记计划，输出逐采用与逐积分 JSONL，失败不推进接受状态。 */
  void run()
  {
    const auto emit = [](const Json & j) {std::cout << j.dump() << std::endl;};
    double last = tc;
    std::string id = previous_id;
    const auto finish = [&](const std::string & reason) {
        emit({{"kind","END"},{"reason",reason},{"time_abs_s",last},
          {"state",state_json(state)},{"identity",id},{"landing_success",nullptr}});
      };
    emit({{"kind","START"},{"arm",arm},{"time_abs_s",tc},{"state",state_json(state)},
      {"previous_identity",id},{"previous",vec(Model::pack_control(previous))},
      {"metrics",evaluate(state,previous,previous,tc-origin)}});
    for (int i = 0; i < deadline_count; ++i) {
      const double now = tc + i * tick;
      const double local = now - origin;
      if (!state.contacted && i == fixed_count) {return finish("FIXED_SEQUENCE_EXHAUSTED_NO_CONTACT");}
      const auto old = previous;
      const auto old_id = id;
      const bool capture = state.contacted;
      const auto source = capture ? "SYNTHETIC_CAPTURE" : "SEALED_FIXED";
      const auto next_id = std::string(source) + ":" + std::to_string(i + 20);
      const auto candidate = capture ? feedback(TerminalSyntheticDeckTrajectory::generate(
        motion,local,epoch,origin,"KNOWN_MOTION_SYNTHETIC_analytic_heave_roll").nodes.front(),local) :
        std::optional<TerminalNominalControl>(schedule[i]);
      if (!candidate) {return finish("CAPTURE_FEEDBACK_INVALID");}
      if (!Contact::valid_identity({epoch,epoch,static_cast<std::uint64_t>(i+20),source,now,now,now}) ||
        now != last || !command_valid(*candidate,old) ||
        old_id.substr(old_id.find(':')+1) != std::to_string(i+19)) {
        return finish("ADOPTION_REJECTED");
      }
      const auto before = state;
      previous = *candidate;
      id = next_id;
      if (!capture) {state.omega_body_radps = previous.body_rate_sp_frd_radps;}
      const auto u = vec(Model::pack_control(previous)), old_u = vec(Model::pack_control(old));
      emit({{"kind","ADOPT"},{"time_abs_s",now},{"epoch",epoch},{"source_epoch",epoch},
        {"sequence",i+20},{"source",source},{"identity",id},{"old_id",old_id},
        {"created_abs_s",now},{"forecast_available_abs_s",capture ? Json(now) : Json(nullptr)},
        {"u",u},{"old",old_u},{"before",state_json(before)},{"state",state_json(state)},
        {"metrics",evaluate(state,previous,old,local)}});
      for (int k = 0; k < 10; ++k) {
        const double t = local + k * dt;
        const double end = k == 9 ? tc+(i+1)*tick : now+(k+1)*dt;
        if (end > deadline) {return finish("STEP_PAST_DEADLINE");}
        PostcaptureStep step;
        const bool ok = Contact::step(state,previous,old,model,contact,motion,t,dt,&step);
        Json event = nullptr, quiet = Json::array();
        if (step.first_contact) {
          auto left = step.event_state;
          left.contacted = false;
          event = {{"time_abs_s",origin+step.event_time_s},{"time_epoch_s",step.event_time_s},
            {"foot",step.event_foot},{"left",state_json(left)},
            {"metrics",evaluate(left,previous,old,step.event_time_s)}};
        }
        for (const auto & point : step.dwell_points) {
          quiet.push_back({origin+point.time_s,point.quiet ? Json(*point.quiet) : Json(nullptr)});
        }
        const auto metrics = evaluate(step.next,previous,old,t+dt);
        const bool accepted = ok && !metrics.is_null() &&
          (!step.first_contact || !event.at("metrics").is_null());
        emit({{"kind",accepted ? "STEP" : "STEP_FAILURE"},{"start_abs_s",last},
          {"start_epoch_s",t},{"end_abs_s",end},{"dt_s",dt},{"identity",id},
          {"u",u},{"old",old_u},{"before",state_json(state)},
          {"next_or_trial",state_json(step.next)},{"metrics",metrics},
          {"event",event},{"event_provenance",accepted && step.first_contact ?
            Json("ORIGINAL_EVALUATOR_EVENT") : Json(nullptr)},
          {"integrals",vec(step.integrals)},{"precontact_duration_s",step.precontact_duration_s},
          {"post_dt_s",step.post_dt},{"quiet_points",quiet},{"exact_error",step.exact_error},
          {"internal_rejected",step.internal_rejected},{"max_local_ratio",step.max_local_ratio},
          {"failure",ok && !accepted ? "ENDPOINT_OR_LEFT_EVALUATION_INVALID" : step.failure}});
        if (!accepted) {
          return finish(ok ? "ENDPOINT_OR_LEFT_EVALUATION_INVALID" : step.failure);
        }
        state = step.next;
        last = end;
      }
    }
    finish("ORIGINAL_DEADLINE");
  }
};
}  // namespace

int main(int argc, char ** argv)
{
  try {
    require(argc == 2, "MODE");
    const auto mode = std::string(argv[1]);
    require(mode == "check" || mode == "run", "MODE");
    Json input;
    std::cin >> input;
    Episode episode(input);
    if (mode == "run") {episode.run();}
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
