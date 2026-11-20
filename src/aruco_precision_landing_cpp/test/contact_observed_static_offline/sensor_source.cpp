// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "sensor_source.hpp"
#include "physical_forecast_codec.hpp"
#include "../contact_global_position_publication_offline/publication.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <Eigen/Geometry>
#include <openssl/evp.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <unistd.h>

namespace aruco_precision_landing_cpp::observed_static_offline
{
namespace g=global_position_publication_offline;
namespace p=persistent_forest_offline;
namespace j=prediction_journal_offline;
namespace fs=std::filesystem;
using I=joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
namespace
{
constexpr std::uintmax_t GiB=1024ULL*1024*1024,record_bytes=j::kMaxPayload;
void need(bool ok,const std::string & why) {if(!ok) {throw std::runtime_error(why);}}
Json vector(const Eigen::Vector3d & v) {return {v.x(),v.y(),v.z()};}
double elapsed(Clock::time_point start) {return std::chrono::duration<double>(Clock::now()-start).count();}
std::uintmax_t bytes(const fs::path & directory,const fs::path & excluded={})
{
  std::uintmax_t result=0;if(!fs::exists(directory)) {return result;}
  for(fs::recursive_directory_iterator it(directory),end;it!=end;++it) {
    if(it->path()==excluded) {it.disable_recursion_pending();continue;}
    const auto status=it->symlink_status();if(fs::is_regular_file(status)) {result+=it->file_size();}
  }return result;
}
bool storage_below(const fs::path & path,const fs::path & root)
{const auto relative=path.lexically_relative(root);return !relative.empty()&&*relative.begin()!=".."&&path!=root;}
Json storage_json(const fs::path & path)
{
  need(fs::is_regular_file(fs::symlink_status(path))&&fs::canonical(path)==path&&fs::file_size(path)<=record_bytes,"INVALID_STORAGE_AUTHORIZATION_MEMBER");
  std::ifstream input(path,std::ios::binary);need(input.good(),"STORAGE_AUTHORIZATION_OPEN_FAILED");Json value;input>>value;input>>std::ws;need(input.eof(),"INVALID_COMPLETE_STORAGE_JSON");return value;
}
std::string storage_sha256(const fs::path & path)
{
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  need(context&&EVP_DigestInit_ex(context.get(),EVP_sha256(),nullptr)==1,"STORAGE_AUTHORIZATION_HASH_INIT");
  std::ifstream input(path,std::ios::binary);std::array<char,65536> buffer{};need(input.good(),"STORAGE_AUTHORIZATION_HASH_OPEN");
  while(input) {input.read(buffer.data(),buffer.size());const auto size=input.gcount();
    need(size==0||EVP_DigestUpdate(context.get(),buffer.data(),size)==1,"STORAGE_AUTHORIZATION_HASH_UPDATE");}
  need(input.eof(),"STORAGE_AUTHORIZATION_HASH_READ");unsigned char digest[EVP_MAX_MD_SIZE];unsigned int size=0;
  need(EVP_DigestFinal_ex(context.get(),digest,&size)==1&&size==32,"STORAGE_AUTHORIZATION_HASH_FINAL");
  std::string result;for(unsigned int k=0;k<size;++k) {result+="0123456789abcdef"[digest[k]>>4];result+="0123456789abcdef"[digest[k]&15];}return result;
}
/**
 * @brief 写journal前绑定同case命令及已哈希预检，返回本case的持久容量上限。
 * @param root 原账本规范路径。@param evidence 显式证据规范路径。@param directory 本次新frame目录。
 * @return 原配置96GiB；只有新恢复预检显式双根路由且所有身份相符时112GiB。
 * @throws runtime_error 未授权mode/落点、篡改预检、旧scope升额或SOURCE_ONLY伪装完整任务时拒绝。
 * @note 不构造数学模型、不创建目录、不登记完整任务；SOURCE_ONLY也必须具备自身真实command。
 */
std::uintmax_t authorize_storage_case(const fs::path & root,const fs::path & evidence,const fs::path & directory)
{
  if(evidence==root) {return 96*GiB;}
  need(fs::weakly_canonical(root/"scratch")==root/"scratch","STORAGE_SCRATCH_PATH_CHANGED");
  need(directory!=root/"scratch"&&!storage_below(directory,root/"scratch"),"PERSISTENT_SOURCE_INSIDE_SCRATCH");
  need(directory.parent_path().filename()=="source","EXTERNAL_SOURCE_REQUIRES_CASE_COMMAND");
  const auto case_root=fs::canonical(directory.parent_path().parent_path());const auto command=storage_json(case_root/"command.json");
  const auto & environment=command.at("environment");
  const char * actual_root=std::getenv("CONTACT_OBSERVED_STATIC_RUN_ROOT"),*actual_evidence=std::getenv("CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT"),*mode=std::getenv("CONTACT_OBSERVED_STATIC_MODE");
  need(actual_root&&actual_evidence&&mode&&root.string()==actual_root&&evidence.string()==actual_evidence&&
    command.at("run_root")==root.string()&&command.at("evidence_root")==evidence.string()&&command.at("cwd")==case_root.string()&&
    environment.at("CONTACT_OBSERVED_STATIC_RUN_ROOT")==root.string()&&environment.at("CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT")==evidence.string()&&
    environment.at("CONTACT_OBSERVED_STATIC_MODE")==mode&&command.at("mode")==mode,"EXTERNAL_SOURCE_STORAGE_IDENTITY");
  const auto & reference=command.at("authorization_preflight");const fs::path preflight=reference.at("path").get<std::string>();
  need(storage_below(preflight,root),"EXTERNAL_SOURCE_PREFLIGHT_OUTSIDE_LEDGER");const auto authorization=storage_json(preflight);
  need(storage_sha256(preflight)==reference.at("sha256")&&reference.at("evidence_root")==evidence.string()&&
    reference.at("scope")=="USER_APPROVED_STATIC_ENDPOINT_RECOVERY"&&authorization.at("scope")=="USER_APPROVED_STATIC_ENDPOINT_RECOVERY"&&
    reference.at("status")==authorization.at("status")&&authorization.at("run_root")==root.string()&&
    authorization.at("evidence_root")==evidence.string(),"EXTERNAL_SOURCE_RECOVERY_AUTHORIZATION");
  if(!authorization.contains("storage_routing")) {
    need(authorization.at("status")=="PASS"&&
      ((std::string(mode)=="diagnostic"&&storage_below(case_root,evidence))||
       (std::string(mode)=="strict"&&storage_below(case_root,root))),"EXTERNAL_SOURCE_MODE_PATH");
    // 旧恢复作用域未显式路由时不从ENV或任意cap字段提高上限。
    if(authorization.value("full_functional_attempts_limit",0)>=9) {
      need(authorization.value("persistent_cap_bytes",96*GiB)==96*GiB,"RECOVERY_CAP_REQUIRES_EXPLICIT_STORAGE_ROUTING");
    }
    return 96*GiB;
  }
  const auto & routing=authorization.at("storage_routing");
  const Json roots={{"diagnostic",root.string()},{"strict",evidence.string()},{"SOURCE_ONLY",evidence.string()}};
  need(routing.is_object()&&routing.size()==2&&routing.at("schema")=="observed_static_recovery_storage_routing_v1"&&
    routing.at("output_roots")==roots,"RECOVERY_STORAGE_ROUTING_ROOTS");
  const auto integer=[&authorization](const char * key,std::uintmax_t expected) {
    const auto & value=authorization.at(key);return value.is_number_integer()&&value==expected;
  };
  need(authorization.at("full_functional_attempts_limit").is_number_integer()&&
    authorization.at("full_functional_attempts_limit").get<std::int64_t>()>=9&&
    integer("full_functional_attempts_used",authorization.at("full_functional_attempts_limit").get<std::uintmax_t>()-1)&&
    integer("authorization_initial_attempts_used",7)&&
    authorization.at("original_seven_ledger_sha256")=="56f37b78b4dde0cf6f44431edccb36a9526f81567b07729effd1dd5b1937ef76"&&
    authorization.at("source_prefix_sequence").is_number_integer()&&authorization.at("source_prefix_sequence").get<std::int64_t>()>=390,
    "RECOVERY_ROUTING_REQUIRES_NEW_ENDPOINT_AUTHORIZATION");
  const auto prior=authorization.at("prior_ledger_sha256").get<std::string>();
  need(prior.size()==64&&prior.find_first_not_of("0123456789abcdef")==std::string::npos,
    "RECOVERY_AUTHORIZATION_INITIAL_LEDGER_ATTEMPT_OR_PREFIX");
  need(integer("persistent_cap_bytes",112*GiB)&&integer("scratch_cap_bytes",2*GiB)&&integer("free_floor_bytes",2*GiB),
    "RECOVERY_STORAGE_ROUTING_CAP_OR_FLOOR");
  const bool source_only=authorization.at("storage_purpose")=="SOURCE_ONLY";
  need(command.at("full_functional_attempt").is_boolean()&&command.at("full_functional_attempt")==!source_only&&
    ((source_only&&std::string(mode)=="SOURCE_ONLY"&&authorization.at("status")=="PASS_STORAGE_PREFLIGHT_ONLY"&&
      authorization.at("full_functional_attempt").is_boolean()&&authorization.at("full_functional_attempt")==false)||
     (!source_only&&authorization.at("storage_purpose")=="STATIC_ACCEPTANCE"&&authorization.at("status")=="PASS"&&
      (std::string(mode)=="diagnostic"||std::string(mode)=="strict"))),"RECOVERY_STORAGE_ROUTING_PURPOSE");
  const fs::path target=roots.at(mode).get<std::string>();
  need(storage_below(case_root,target),"RECOVERY_STORAGE_COMMAND_MODE_PATH_OR_PURPOSE");
  return 112*GiB;
}

void durable(const fs::path & path)
{
  const int fd=::open(path.c_str(),O_RDONLY);need(fd>=0,"JOURNAL_FSYNC_OPEN_FAILED");
  const int status=::fsync(fd);const int closed=::close(fd);need(status==0&&closed==0,"JOURNAL_FSYNC_FAILED");
}
Json specification(const incremental_halfspace_offline::Specification & s)
{
  return {{"first",s.first},{"reference",s.reference},{"offset",s.offset},{"amplitude",s.amplitude},
    {"frequency",s.frequency},{"radius",s.radius},{"product_factor",s.product_factor},
    {"harmonic",s.harmonic},{"scale",s.scale}};
}
std::string failure_reason(const fs::path & path,const std::string & fallback)
{
  std::ifstream input(path,std::ios::binary);j::read_magic(input);std::string line,reason=fallback;
  while(j::read_record(input,line)) {const auto value=Json::parse(line);if(value.value("record","").find("failure")!=std::string::npos) {reason=value.value("reason",fallback);}}
  return reason;
}
}

Json intersect_current_translation_velocity(const Json & publication,const Json & reference_axes,
  const Json & strip_mean,double origin)
{
  namespace n=native_continuous_offline;
  need(std::isfinite(origin)&&origin>0.&&reference_axes.is_array()&&reference_axes.size()==6,
    "VELOCITY_INTERSECTION_CURRENT_TIME_OR_AXES");
  need(strip_mean.is_array()&&strip_mean.size()==6,"VELOCITY_INTERSECTION_MEAN_AXES");
  for(const auto & row:strip_mean) {need(row.is_array()&&row.size()==3,"VELOCITY_INTERSECTION_MEAN_DERIVATIVES");}
  const auto mean=strip_mean.get<g::Mean>();
  std::vector<n::CurrentStateTaylor> current;current.reserve(3);
  for(int axis=0;axis<6;++axis) {
    const auto & reference=reference_axes.at(axis);const auto & curve=reference.at("curve");
    const double time=reference.at("current_time"),stamp=curve.at("reference"),jerk=reference.at("physical_jerk_cap");
    need(time==origin&&stamp==origin&&curve.at("kind")=="current_state_taylor",
      "VELOCITY_INTERSECTION_REFERENCE_CLOCK");
    need(std::isfinite(jerk)&&jerk>=0.,"VELOCITY_INTERSECTION_PHYSICAL_JERK");
    need(reference.at("current_lower").is_array()&&reference.at("current_lower").size()==3&&
      reference.at("current_upper").is_array()&&reference.at("current_upper").size()==3&&
      curve.at("mean_pva").is_array()&&curve.at("mean_pva").size()==3,"VELOCITY_INTERSECTION_CURRENT_SHAPE");
    const auto lower=reference.at("current_lower").get<std::array<double,3>>();
    const auto upper=reference.at("current_upper").get<std::array<double,3>>();
    const auto saved=curve.at("mean_pva").get<std::array<double,3>>();
    n::CurrentStateTaylor::Bounds bounds{};
    for(int d=0;d<3;++d) {
      need(std::isfinite(lower[d])&&std::isfinite(upper[d])&&lower[d]<=upper[d]&&
        std::isfinite(mean[axis][d])&&saved[d]==mean[axis][d],"VELOCITY_INTERSECTION_CURRENT_BOUNDS_OR_MEAN");
      bounds[d]={lower[d],upper[d]};
    }
    const n::CurrentStateTaylor state(bounds,jerk);
    need(state.mean_pva()==mean[axis],"VELOCITY_INTERSECTION_ORIGINAL_CENTER");
    if(axis<3) {current.push_back(state);}
  }
  const auto & original=publication.at("cells");need(original.is_array()&&original.size()==200,
    "VELOCITY_INTERSECTION_COMPLETE_CELLS");
  std::array<n::Cell,200> cells{};
  for(int k=0;k<200;++k) {
    auto & cell=cells[k];const auto & source=original.at(k);cell.left=source.at("start");cell.right=source.at("end");
    need(cell.left==static_cast<double>(k)/200.&&cell.right==static_cast<double>(k+1)/200.,
      "VELOCITY_INTERSECTION_ORIGINAL_GRID");
    const auto & axes=source.at("axis_error");need(axes.is_array()&&axes.size()==6,
      "VELOCITY_INTERSECTION_CELL_AXES");
    for(int axis=0;axis<6;++axis) {
      need(axes.at(axis).is_array()&&axes.at(axis).size()==3,"VELOCITY_INTERSECTION_DERIVATIVES");
      for(int d=0;d<3;++d) {
        need(axes.at(axis).at(d).is_array()&&axes.at(axis).at(d).size()==2,"VELOCITY_INTERSECTION_INTERVAL_SHAPE");
        const auto value=axes.at(axis).at(d).get<std::array<double,2>>();
        need(std::isfinite(value[0])&&std::isfinite(value[1])&&value[0]<=value[1],
          "VELOCITY_INTERSECTION_CELL_INTERVAL");
        cell.error[axis][d]=I(value[0],value[1]);
      }
    }
    // 同一物理P的两个整cell外包取交，不新增支持查询；h直接使用原相对网格，避免绝对时刻相减。
    for(int axis=0;axis<3;++axis) {
      const auto certified=current[axis].error(1,I(cell.left,cell.right));
      need(std::isfinite(certified.lo)&&std::isfinite(certified.hi),"VELOCITY_INTERSECTION_TAYLOR_OVERFLOW");
      const auto & old=cell.error[axis][1];const double lo=std::max(old.lo,certified.lo),hi=std::min(old.hi,certified.hi);
      need(lo<=hi,"EMPTY_CERTIFIED_VELOCITY_INTERSECTION");cell.error[axis][1]=I(lo,hi);
    }
  }
  return g::old::snapshot(cells,mean,origin);
}

Json to_world_publication(const Json & publication,const Json & strip_mean,const Json & world_mean,
  const Json & anchor,double origin)
{
  const auto strip=strip_mean.get<g::Mean>(),world=world_mean.get<g::Mean>();
  const double first=anchor.at("time_s");const auto body=anchor.at("body_position_ned").get<std::array<double,3>>();
  const auto velocity=anchor.at("body_velocity_ned").get<std::array<double,3>>();
  need(std::isfinite(origin)&&std::isfinite(first)&&first<=origin&&origin-first<=30.+1e-9,"WORLD_REFERENCE_CLOCK");
  std::array<I,3> dp{},dv{};Json delta_p=Json::array(),delta_v=Json::array();
  for(int axis=0;axis<6;++axis) {
    if(axis<3) {
      need(world[axis][2]==strip[axis][2],"WORLD_REFERENCE_ACCELERATION_CHANGED");
      // 比较精确的坐标补回曲线与已舍入world参考；原区间逐步包含每次算术误差。
      dp[axis]=I(strip[axis][0])+I(body[axis])+I(velocity[axis])*(I(origin)-I(first))-I(world[axis][0]);
      dv[axis]=I(strip[axis][1])+I(velocity[axis])-I(world[axis][1]);
      delta_p.push_back({dp[axis].lo,dp[axis].hi});delta_v.push_back({dv[axis].lo,dv[axis].hi});
    }else {need(world[axis]==strip[axis],"WORLD_REFERENCE_ANGLE_CHANGED");}
  }
  const auto & original=publication.at("cells");need(original.size()==200,"WORLD_REFERENCE_CELLS");
  std::array<native_continuous_offline::Cell,200> cells{};
  for(int k=0;k<200;++k) {
    auto & cell=cells[k];cell.left=original[k].at("start");cell.right=original[k].at("end");const I h(cell.left,cell.right);
    for(int axis=0;axis<6;++axis) {for(int derivative=0;derivative<3;++derivative) {
      const auto bounds=original[k].at("axis_error").at(axis).at(derivative).get<std::array<double,2>>();cell.error[axis][derivative]=I(bounds[0],bounds[1]);
    }}
    for(int axis=0;axis<3;++axis) {
      cell.error[axis][0]=cell.error[axis][0]+dp[axis]+h*dv[axis];cell.error[axis][1]=cell.error[axis][1]+dv[axis];
    }
  }
  const Json rounding={{"kind","first_body_coasting_to_ned"},{"origin",origin},{"anchor",anchor},
    {"strip_mean_pva",strip},{"world_mean_pva",world},{"delta_p",delta_p},{"delta_v",delta_v},{"delta_a",{{0.,0.},{0.,0.},{0.,0.}}}};
  return {{"coordinate_rounding",rounding},{"world_publication",g::old::snapshot(cells,world,origin)}};
}

void append_physical_refinement(Json & frame,const Json & anchor,const std::function<PhysicalForecast()> & build,
  const std::function<void(Json)> & emit,const std::function<void()> & admit)
{
  need(!frame.contains("physical_refinement"),"SOURCE_PHYSICAL_REFINEMENT_ALREADY_PRESENT");
  if(!frame.at("physical_refinement_requested").get<bool>()||!frame.at("ready").get<bool>()||frame.at("failed").get<bool>()) {return;}
  need(static_cast<bool>(build)&&static_cast<bool>(emit)&&static_cast<bool>(admit),"SOURCE_PHYSICAL_CALLBACK");
  admit();const auto forecast=build();const double origin=frame.at("origin");
  need(forecast.summary.at("schema")=="physical_forecast_v1"&&forecast.summary.at("origin")==origin&&
    forecast.summary.at("observation_sequence")==frame.at("sequence")&&forecast.summary.at("numeric_complete")==true&&
    forecast.summary.at("source_registered")==false,"SOURCE_PHYSICAL_SUMMARY_IDENTITY");
  need(forecast.point_bounds.is_array()&&forecast.point_bounds.size()==6,"SOURCE_PHYSICAL_POINT_AXES");
  admit();const auto strip=forecast.strip_mean_pva.get<g::Mean>();auto world=strip;
  const double delta=origin-anchor.at("time_s").get<double>();
  // 沿原Source的double操作次序补回参考；真正舍入误差交给原world运输另证。
  for(int axis=0;axis<3;++axis) {const double v=anchor.at("body_velocity_ned").at(axis);
    world[axis][0]+=anchor.at("body_position_ned").at(axis).get<double>()+v*delta;world[axis][1]+=v;
  }
  const auto transformed=to_world_publication(forecast.publication,strip,world,anchor,origin);
  Json block={{"schema","physical_forecast_v1"},{"origin",origin},{"observation_sequence",frame.at("sequence")},
    {"strip_mean_pva",forecast.strip_mean_pva},{"point_bounds",forecast.point_bounds},{"summary",forecast.summary},
    {"world_mean_pva",world},{"coordinate_rounding",transformed.at("coordinate_rounding")},{"world_publication",transformed.at("world_publication")}};
  // 计算/身份/资源/写入失败均不挂partial块；已有end仍须通过后续原frame封口门。
  auto end=block;end["record"]="physical_refinement_end";admit();emit(std::move(end));
  frame["physical_refinement"]=std::move(block);
}

Sensor::Sensor() : random_(1100000001U) {phase_=static_cast<int>(random_()%31);}
Json Sensor::sample(int tick,const Eigen::Vector3d & body,const Eigen::Vector3d & velocity)
{
  if(tick!=next_tick_||tick<0||tick>600||!body.allFinite()||!velocity.allFinite()) {throw std::invalid_argument("INVALID_OBSERVATION_IDENTITY");}
  const double time=1000.+tick*.05;
  const auto noise=[&](double sigma) {return std::sqrt(3.)*sigma*(2.*(double(random_())+.5)/4294967296.-1.);};
  const Eigen::Vector3d n{noise(.01),noise(.01),noise(.015)};
  const Eigen::Vector3d angle{noise(.003),noise(.003),noise(.003)};
  const Eigen::Vector3d relative=-body+n;
  const Eigen::Quaterniond rotation=angle.norm()<1e-12?Eigen::Quaterniond::Identity():Eigen::Quaterniond(Eigen::AngleAxisd(angle.norm(),angle.normalized()));
  const Eigen::Quaterniond q=rotation*Eigen::Quaterniond(0.,1.,0.,0.);
  const int loss=tick%300;const bool available=(tick+phase_)%31>=2&&!(loss>=120&&loss<=128)&&!(loss>=200&&loss<=246);
  Json out={{"episode","controller_development_static_1100000001"},{"split","development"},{"scene","static"},
    {"seed",1100000001U},{"tick",tick},{"sequence",tick},{"time_s",time},{"available",available},{"dropout_phase",phase_},
    {"relative_position_ned",vector(relative)},{"quaternion_wxyz",{q.w(),q.x(),q.y(),q.z()}},
    {"body_position_ned",vector(body)},{"body_velocity_ned",vector(velocity)},
    {"values",nullptr},{"errors",nullptr},{"recapture",false},{"axis_generation",generation_}};
  ++next_tick_;
  if(available) {
    const Eigen::Matrix3d level=Eigen::Vector3d(1.,-1.,-1.).asDiagonal();const auto matrix=(level*q.toRotationMatrix()).eval();
    double yaw=std::atan2(-matrix(0,1),matrix(1,1));const double roll=std::asin(std::clamp(matrix(2,1),-1.,1.)),pitch=std::atan2(-matrix(2,0),matrix(2,2));
    need(std::abs(roll)<=.36&&std::abs(pitch)<=.36,"OUTSIDE_OBSERVATION_CHART");
    const bool previous=anchored_;if(!anchored_) {anchored_=true;first_time_=time;first_body_=body;first_velocity_=velocity;}
    std::array<double,6> values{},errors{};
    // 原strip固定在首body的匀速参考；同刻位置相加抵消本次实际body运动。
    for(int axis=0;axis<3;++axis) {
      const I value=I(relative[axis])+I(body[axis])-I(first_body_[axis])-I(first_velocity_[axis])*(I(time)-I(first_time_));
      values[axis]=value.midpoint();errors[axis]=(joint_strip_offline::root(I(3.))*I(axis==2?.015:.01)+I((value-I(values[axis])).magnitude())+I(2e-10)).hi;
    }
    const I rho=joint_strip_offline::root(I(3.))*I(.003);const double norm=(joint_strip_offline::root(I(3.))*rho).hi;
    const auto heading=joint_strip_offline::sine_cosine(I(yaw-.010,yaw+.010));const I support=I(heading[0].magnitude())+I(heading[1].magnitude());
    const double path=std::min((I(.35)+I(norm)).hi,(I(std::abs(roll))+I(.010)).hi);const auto tilt=joint_strip_offline::sine_cosine(I(path));
    errors[3]=(rho*(I(1.)+tilt[0]/tilt[1]*support)+I(2e-10)).hi;
    errors[4]=(rho*support+I(2e-10)).hi;errors[5]=(rho*support/tilt[1]+I(2e-10)).hi;
    if(previous) {
      if((I(4.)*(I(time)-I(last_visible_))+I(.020)).hi>=std::acos(-1.)) {++generation_;out["recapture"]=true;}
      else {yaw+=2.*std::acos(-1.)*std::nearbyint((last_yaw_-yaw)/(2.*std::acos(-1.)));}
    }
    values[3]=yaw;values[4]=roll;values[5]=pitch;out["values"]=values;out["errors"]=errors;out["axis_generation"]=generation_;
    last_yaw_=yaw;last_visible_=time;
  }
  if(anchored_) {out["anchor"]={{"time_s",first_time_},{"body_position_ned",vector(first_body_)},{"body_velocity_ned",vector(first_velocity_)}};out["last_visible"]=last_visible_;}
  return out;
}

struct Source::Impl
{
  Sensor sensor;double budget;bool failed{false};int tick{-1};
  std::array<p::History,6> histories;std::array<std::unique_ptr<p::Axis>,6> axes;
  std::array<int,6> generation{};std::array<std::map<int,Json>,6> current;
  fs::path root,evidence,sink,directory;std::uintmax_t baseline{},scratch{},persistent_cap{96*GiB};Clock::time_point deadline;
  std::unique_ptr<j::Writer> writer;std::ofstream stream;std::string admission_failure;
  explicit Impl(double value) : budget(value) {if(!std::isfinite(value)||value<=0.) {throw std::invalid_argument("invalid source compute budget");}}
  // 本step串行，harness等待；基线外只允许runner至多16MiB状态/stop记录。
  // 当前源目录所有旁路JSON/CPJ均重新计数，下一step重新扫描整run root。
  void admit(std::uintmax_t next=record_bytes)
  {
    try {
      if(const char * stop=std::getenv("CONTACT_OBSERVED_STATIC_STOP_FILE");stop&&fs::exists(stop)) {
        std::ifstream input(stop);Json value;input>>value;throw std::runtime_error(value.value("first_blocker","BLOCKED_BUDGET"));
      }
      need(Clock::now()<deadline,"SOURCE_COMPUTE_BUDGET");
      need(fs::canonical(root)==root&&fs::canonical(evidence)==evidence&&fs::weakly_canonical(root/"scratch")==root/"scratch","STORAGE_ROOT_PATH_CHANGED");
      const auto pending=next+record_bytes;need(baseline+bytes(directory)+pending+record_bytes<=persistent_cap&&scratch<=2*GiB&&fs::space(sink).available>=2*GiB+pending+record_bytes,"BLOCKED_STORAGE");
    }catch(const std::exception & e) {admission_failure=e.what();throw;}
  }
  void emit(Json value)
  {
    admit();value["tick"]=tick;value["episode"]=0;value["frame_id"]=tick;
    if(value.contains("axis")) {value["axis_generation"]=generation.at(value.at("axis").get<int>());}
    writer->write(pack_physical_record(std::move(value)),true);
  }
  void capture(const p::ProposalView & view)
  {
    if(view.coefficients) {return;}
    Json value={{"axis",view.axis},{"original_leaf",view.leaf},{"samples",view.samples},{"revision",view.revision},
      {"observed",view.observed},{"queries_accepted",view.queries_accepted},{"spec",specification(view.spec)},
      {"problem",{{"columns",view.problem.columns},{"a",view.problem.a},{"b",view.problem.b}}}};
    current.at(view.axis)[view.leaf]=value;value["record"]="current_problem";emit(std::move(value));
  }
  void json_file(const fs::path & path,const Json & value,bool seal=false)
  {
    const std::string encoded=value.dump()+"\n";if(!seal) {admit(std::max<std::uintmax_t>(record_bytes,encoded.size()));}
    else {need(encoded.size()<=record_bytes,"FAILURE_SEAL_TOO_LARGE");}
    need(!fs::exists(path),"JSON_ALREADY_EXISTS");std::ofstream output(path,std::ios::binary);need(output.good(),"JSON_OPEN_FAILED");
    output.write(encoded.data(),static_cast<std::streamsize>(encoded.size()));output.close();need(!output.fail(),"JSON_WRITE_FAILED");
  }
};

Source::Source(double budget) : impl_(std::make_unique<Impl>(budget)) {}
Source::~Source()=default;
Json Source::step(int tick,const Eigen::Vector3d & body,const Eigen::Vector3d & velocity,const fs::path & directory,bool physical_refinement)
{
  auto & s=*impl_;const auto start=Clock::now();s.deadline=start+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s.budget));s.tick=tick;s.admission_failure.clear();
  Json result={{"tick",tick},{"sequence",tick},{"origin",1000.+.05*tick},{"model_time_s",.05*tick},{"ready",false},{"failed",false},
    {"reason","WAITING_HISTORY"},{"source_registered",false},{"H_s",0.},{"source_gate_pass",false},{"adoptable",false},
    {"input",nullptr},{"publication",nullptr},{"world_publication",nullptr},{"coordinate_rounding",nullptr},{"current_mean_pva",nullptr},{"journal_directory",directory.string()},
    {"physical_refinement_requested",physical_refinement}};
  const char * configured=std::getenv("CONTACT_OBSERVED_STATIC_RUN_ROOT");need(configured&&*configured,"MISSING_RUN_ROOT");
  s.root=fs::canonical(configured);const char * external=std::getenv("CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT");
  s.evidence=external&&*external?fs::canonical(external):s.root;
  need(!external||!*external||fs::path(external)==s.evidence,"INVALID_EVIDENCE_ROOT");
  s.directory=fs::weakly_canonical(directory);
  const auto below=[](const fs::path & path,const fs::path & root) {const auto relative=path.lexically_relative(root);return !relative.empty()&&*relative.begin()!=".."&&path!=root;};
  need(fs::absolute(directory).lexically_normal()==s.directory&&(below(s.directory,s.root)||below(s.directory,s.evidence))&&!fs::exists(s.directory),"INVALID_NEW_JOURNAL_DIRECTORY");
  s.persistent_cap=authorize_storage_case(s.root,s.evidence,s.directory);
  s.sink=s.directory.parent_path();
  // 原账本与显式证据根取不重复并集；scratch始终归原账本根，实际journal在哪个分区就检查哪个分区。
  s.baseline=below(s.root,s.evidence)?bytes(s.evidence,s.root/"scratch"):bytes(s.root,s.root/"scratch");
  if(s.evidence!=s.root&&!below(s.evidence,s.root)&&!below(s.root,s.evidence)) {s.baseline+=bytes(s.evidence);}
  s.scratch=bytes(s.root/"scratch");fs::create_directories(s.directory);
  s.stream.open(s.directory/"source.cpj",std::ios::binary);need(s.stream.good(),"JOURNAL_OPEN_FAILED");s.writer=std::make_unique<j::Writer>(s.stream,true,true);
  result["journal_path"]=(s.directory/"source.cpj").string();result["input_path"]=(s.directory/"input.json").string();result["result_path"]=(s.directory/"result.json").string();
  try {
    need(!s.failed,"SOURCE_FAILURE_LATCHED");s.admit();const auto observation=s.sensor.sample(tick,body,velocity);result["observation"]=observation;
    auto event=observation;event["record"]="observation";s.emit(std::move(event));const double origin=result.at("origin");
    if(observation.at("recapture").get<bool>()) {s.histories[3].clear();s.axes[3].reset();++s.generation[3];}
    const bool available=observation.at("available").get<bool>();
    if(available) {for(int axis=0;axis<6;++axis) {
      const incremental_halfspace_offline::Measurement sample{origin,observation.at("values").at(axis),observation.at("errors").at(axis)};
      s.histories[axis].push_back(sample);if(s.axes[axis]) {s.admit();s.axes[axis]->append(sample);}
    }}
    // 与原persistent stream相同的启动时刻；缺图不能冒充age0输入全端点出版。
    if(tick>=100&&available&&std::all_of(s.histories.begin(),s.histories.end(),[](const auto & h){return h.size()>=4;})) {
      Json input={{"origin",origin},{"axes",Json::array()},{"reference_axes",Json::array()},
        {"observation_sequence",tick},{"anchor",observation.at("anchor")},{"source_registered",false}};
      int global_id=0;g::Mean means{};
      for(int axis=0;axis<6;++axis) {
        s.admit();s.current[axis].clear();
        if(!s.axes[axis]) {s.axes[axis]=std::make_unique<p::Axis>(axis,s.histories[axis],origin,[&s](Json value){s.emit(std::move(value));},true,true,[&s](const p::ProposalView & view){s.capture(view);});}
        s.admit();const auto prediction=s.axes[axis]->predict(origin,true,true);s.emit({{"record","axis_prediction"},{"axis",axis},{"prediction",prediction}});
        need(s.admission_failure.empty(),s.admission_failure);need(prediction.at("complete").get<bool>(),prediction.value("reason","SOURCE_AXIS_INCOMPLETE"));
        need(prediction.at("current_time")==origin,"SOURCE_CURRENT_TIME_MISMATCH");Json models=Json::array();std::set<int> retained;
        for(const auto & leaf:prediction.at("retained")) {
          const int id=leaf.at("id");need(retained.insert(id).second&&s.current[axis].count(id),"SOURCE_CURRENT_POPULATION_MISMATCH");auto model=s.current[axis].at(id);
          need(model.at("queries_accepted").get<bool>()&&model.at("samples")==s.histories[axis].size()&&model.at("observed")==origin,"SOURCE_CURRENT_VERSION_MISMATCH");
          model["id"]=global_id++;model["key"]={0,axis,s.generation[axis],id};model["interval"]=leaf.at("interval");models.push_back(std::move(model));
        }
        need(!models.empty(),"SOURCE_EMPTY_POPULATION");input["axes"].push_back({{"axis",axis},{"observed",origin},{"expected_samples",s.histories[axis].size()},{"generation",s.generation[axis]},{"models",std::move(models)}});
        input["reference_axes"].push_back(prediction);means[axis]=prediction.at("curve").at("mean_pva").get<std::array<double,3>>();
      }
      result["input"]=input;s.json_file(s.directory/"input.json",input);result["strip_mean_pva"]=means;
      auto world=means;const auto & anchor=observation.at("anchor");const double delta=origin-anchor.at("time_s").get<double>();
      for(int axis=0;axis<3;++axis) {const double v=anchor.at("body_velocity_ned").at(axis);world[axis][0]+=anchor.at("body_position_ned").at(axis).get<double>()+v*delta;world[axis][1]+=v;}
      result["current_mean_pva"]=world;result["current_mean_frame"]="NED";std::vector<g::Leaf> leaves;int owner_index=0;
      constexpr std::array<int,6> partitions{1,1,3,1,3,3};
      for(int axis=0;axis<6;++axis) {
        const auto & models=input.at("axes").at(axis).at("models");const int count=std::min<int>(partitions[axis],models.size());std::vector<g::Owner> owners;owners.reserve(count);
        for(int local=0;local<count;++local) {
          Json assignment={{"axis",axis},{"owner",local},{"count",count},{"model_ids",Json::array()},{"original_leaf_ids",Json::array()}};
          std::vector<const Json *> members;
          for(std::size_t k=local;k<models.size();k+=count) {assignment["model_ids"].push_back(models[k].at("id"));assignment["original_leaf_ids"].push_back(models[k].at("key").at(3));members.push_back(&models[k]);}
          // 同步owner查询必须接回本次实际持久槽；冷重建会丢掉已经计算的basis和数值提案。
          const auto existing=[&s,axis,origin,members](int leaf,const std::vector<double> & q) {
            s.admit();const auto & model=*members.at(leaf);const auto & problem=model.at("problem");
            need(model.at("axis")==axis&&model.at("observed")==origin&&model.at("key").at(2)==s.generation[axis],"SOURCE_EXISTING_QUERY_IDENTITY");
            const native_support_offline::Problem expected{problem.at("columns"),problem.at("a").get<std::vector<double>>(),problem.at("b").get<std::vector<double>>()};
            auto actual=s.axes[axis]->support_current(model.at("key").at(3).get<int>(),model.at("samples").get<std::size_t>(),model.at("revision").get<std::size_t>(),model.at("observed").get<double>(),origin,expected,q);
            return g::d::ExistingUpper{std::move(actual.raw),std::move(actual.numeric),actual.initial_rows,actual.physical_rows};
          };
          const auto path=s.directory/("owner_"+std::to_string(owner_index)+".cpj");s.admit();owners.push_back(g::prepare(input,assignment,owner_index++,start,s.deadline,path.string(),[&s]{s.admit();},existing));
          if(!owners.back().ready) {throw std::runtime_error(failure_reason(path,"SOURCE_OWNER_PREPARE_FAILED"));}
        }
        std::vector<g::Owner *> pointers;for(auto & owner:owners) {pointers.push_back(&owner);}const auto path=s.directory/("axis_"+std::to_string(axis)+".cpj");
        s.admit();const auto publication=g::transact(input,axis,pointers,start,s.deadline,path.string(),[&s]{s.admit();});
        if(!publication.complete) {throw std::runtime_error(failure_reason(path,"SOURCE_GLOBAL_AXIS_INCOMPLETE"));}leaves.insert(leaves.end(),publication.leaves.begin(),publication.leaves.end());
      }
      s.admit();result["publication"]=intersect_current_translation_velocity(g::envelope(leaves,means,origin),input.at("reference_axes"),means,origin);s.admit();
      const auto transformed=to_world_publication(result.at("publication"),means,world,anchor,origin);
      result["world_publication"]=transformed.at("world_publication");result["coordinate_rounding"]=transformed.at("coordinate_rounding");
      s.admit();result["ready"]=true;result["reason"]="NUMERIC_PUBLICATION_COMPLETE_UNREGISTERED";
      append_physical_refinement(result,anchor,[&s,&input] {
          return build_physical_forecast(input,s.histories,[&s](Json value){s.emit(std::move(value));},[&s]{s.admit();});
        },[&s](Json value){s.emit(std::move(value));},[&s]{s.admit();});
    }else if(tick>=100&&!available) {result["reason"]="WAITING_CURRENT_OBSERVATION";}
    else if(tick>=100) {result["reason"]="WAITING_YAW_REACQUISITION";}
  }catch(const std::exception & error) {s.failed=true;result["failed"]=true;result["ready"]=false;result["reason"]=s.admission_failure.empty()?error.what():s.admission_failure;}
  result["axis_generation"]=s.generation;
  auto receipt=result;receipt.erase("input");
  if(!result.at("failed").get<bool>()) {
    try {
      // 所有状态门在封口前锁定，不能先写ready再在result写入前因预算抛出。
      need(receipt.dump().size()+4096<=record_bytes,"SOURCE_RESULT_SEAL_TOO_LARGE");s.admit();
    }catch(const std::exception & error) {s.failed=true;result["failed"]=true;result["ready"]=false;result["reason"]=s.admission_failure.empty()?error.what():s.admission_failure;}
  }
  if(result.at("failed").get<bool>()) {result.erase("physical_refinement");}
  result["source_preseal_elapsed_s"]=elapsed(start);receipt=result;receipt.erase("input");
  if(result.at("failed").get<bool>()) {receipt.erase("publication");receipt.erase("world_publication");}
  receipt["completed_source_elapsed_location"]="caller source_frames.jsonl; measured after this frame fsync";
  // 两份小封口合计不超过预留16MiB；失败时不重新进入已拒绝的门。
  s.writer->write({{"record","source_frame_end"},{"tick",tick},{"ready",result["ready"]},{"failed",result["failed"]},
    {"reason",result["reason"]},{"source_preseal_elapsed_s",result["source_preseal_elapsed_s"]},
    {"physical_refinement_requested",physical_refinement},{"source_registered",false},{"H_s",0}},true);
  s.writer.reset();s.stream.close();need(!s.stream.fail(),"JOURNAL_CLOSE_FAILED");
  for(const auto & entry:fs::directory_iterator(s.directory)) {if(entry.is_regular_file()) {durable(entry.path());}}
  s.json_file(s.directory/"result.json",receipt,true);durable(s.directory/"result.json");durable(s.directory);
  result["full_source_elapsed_s"]=elapsed(start);return result;
}
}
