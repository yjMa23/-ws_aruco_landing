// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "sensor_source.hpp"
#include "../contact_global_position_publication_offline/publication.hpp"
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <Eigen/Geometry>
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
  fs::path root,directory;std::uintmax_t baseline{},scratch{};Clock::time_point deadline;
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
      const auto pending=next+record_bytes;need(baseline+bytes(directory)+pending+record_bytes<=12*GiB&&scratch<=2*GiB&&fs::space(root).available>=2*GiB+pending+record_bytes,"BLOCKED_STORAGE");
    }catch(const std::exception & e) {admission_failure=e.what();throw;}
  }
  void emit(Json value)
  {
    admit();value["tick"]=tick;value["episode"]=0;value["frame_id"]=tick;
    if(value.contains("axis")) {value["axis_generation"]=generation.at(value.at("axis").get<int>());}
    writer->write(std::move(value),true);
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
Json Source::step(int tick,const Eigen::Vector3d & body,const Eigen::Vector3d & velocity,const fs::path & directory)
{
  auto & s=*impl_;const auto start=Clock::now();s.deadline=start+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s.budget));s.tick=tick;s.admission_failure.clear();
  Json result={{"tick",tick},{"sequence",tick},{"origin",1000.+.05*tick},{"model_time_s",.05*tick},{"ready",false},{"failed",false},
    {"reason","WAITING_HISTORY"},{"source_registered",false},{"H_s",0.},{"source_gate_pass",false},{"adoptable",false},
    {"input",nullptr},{"publication",nullptr},{"world_publication",nullptr},{"coordinate_rounding",nullptr},{"current_mean_pva",nullptr},{"journal_directory",directory.string()}};
  const char * configured=std::getenv("CONTACT_OBSERVED_STATIC_RUN_ROOT");need(configured&&*configured,"MISSING_RUN_ROOT");
  s.root=fs::canonical(configured);s.directory=fs::weakly_canonical(directory);const auto relative=s.directory.lexically_relative(s.root);
  need(!relative.empty()&&*relative.begin()!=".."&&s.directory!=s.root&&!fs::exists(s.directory),"INVALID_NEW_JOURNAL_DIRECTORY");
  s.baseline=bytes(s.root,s.root/"scratch");s.scratch=bytes(s.root/"scratch");fs::create_directories(s.directory);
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
      s.admit();result["publication"]=g::envelope(leaves,means,origin);s.admit();
      const auto transformed=to_world_publication(result.at("publication"),means,world,anchor,origin);
      result["world_publication"]=transformed.at("world_publication");result["coordinate_rounding"]=transformed.at("coordinate_rounding");
      s.admit();result["ready"]=true;result["reason"]="NUMERIC_PUBLICATION_COMPLETE_UNREGISTERED";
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
  result["source_preseal_elapsed_s"]=elapsed(start);receipt=result;receipt.erase("input");
  if(result.at("failed").get<bool>()) {receipt.erase("publication");receipt.erase("world_publication");}
  receipt["completed_source_elapsed_location"]="caller source_frames.jsonl; measured after this frame fsync";
  // 两份小封口合计不超过预留16MiB；失败时不重新进入已拒绝的门。
  s.writer->write({{"record","source_frame_end"},{"tick",tick},{"ready",result["ready"]},{"failed",result["failed"]},
    {"reason",result["reason"]},{"source_preseal_elapsed_s",result["source_preseal_elapsed_s"]},{"source_registered",false},{"H_s",0}},true);
  s.writer.reset();s.stream.close();need(!s.stream.fail(),"JOURNAL_CLOSE_FAILED");
  for(const auto & entry:fs::directory_iterator(s.directory)) {if(entry.is_regular_file()) {durable(entry.path());}}
  s.json_file(s.directory/"result.json",receipt,true);durable(s.directory/"result.json");durable(s.directory);
  result["full_source_elapsed_s"]=elapsed(start);return result;
}
}
