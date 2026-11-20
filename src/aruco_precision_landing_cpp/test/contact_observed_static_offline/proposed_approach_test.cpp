#include "proposed_evidence.hpp"
#include <sstream>
#include <map>
#include "window_adapter.hpp"
#include "body_measurement.hpp"
#include <gtest/gtest.h>
#include <fstream>
#include <iomanip>
#include <openssl/evp.h>
#include <iterator>
using namespace aruco_precision_landing_cpp;
using namespace aruco_precision_landing_cpp::observed_static_offline;
namespace
{
#ifndef PROPOSED_APPROACH_REFERENCE_FIXTURE
#error "PROPOSED_APPROACH_REFERENCE_FIXTURE must name the bundled fixed reference JSON"
#endif
constexpr const char * fixture_sha="ebb65289883611a891ed761b386017e2a445dfa2c00deb0af43ff1a3f4f3d5ea";
std::string sha(const std::string & data)
{
  unsigned char digest[EVP_MAX_MD_SIZE];unsigned int size=0;
  if(EVP_Digest(data.data(),data.size(),digest,&size,EVP_sha256(),nullptr)!=1) {throw std::runtime_error("fixture digest failure");}
  std::ostringstream out;out<<std::hex<<std::setfill('0');for(unsigned int j=0;j<size;++j) {out<<std::setw(2)<<unsigned(digest[j]);}return out.str();
}
const Json & fixture_data()
{
  static const Json value=[] {
    std::ifstream stream(PROPOSED_APPROACH_REFERENCE_FIXTURE,std::ios::binary);
    if(!stream) {throw std::runtime_error("bundled proposed fixture missing");}
    const std::string text((std::istreambuf_iterator<char>(stream)),std::istreambuf_iterator<char>());
    if(sha(text)!=fixture_sha) {throw std::runtime_error("bundled proposed fixture SHA changed");}
    const auto data=Json::parse(text);const auto & p=data.at("provenance");
    if(data.at("schema")!="observed_static_proposed_approach_reference_v1"||
      p.at("original_receipt").at("sha256")!="30f725b4ffa2e2ee6f1b611d35acef6d5e0c0298d05b872e56a4ad03ed4601d1"||
      p.at("original_native_csv").at("sha256")!="a1f60a35344a647f45cb860db007aa0360e08021ca4350b1156bf1df769b0001"||
      sha(data.at("native_csv").get<std::string>())!=p.at("native_csv_prefix").at("sha256")) {throw std::runtime_error("bundled original provenance mismatch");}
    return data;
  }();return value;
}
template<class V> Json array(const V & value) {Json out=Json::array();for(int j=0;j<value.size();++j) {out.push_back(value[j]);}return out;}
Json finite(double value) {return std::isfinite(value)?Json(value):Json(nullptr);}
template<class V> Json masked(const V & value) {Json out=Json::array();for(int j=0;j<3;++j) {out.push_back(finite(value[j]));}return out;}
using CsvRow=std::map<std::string,std::string>;
std::vector<std::string> split(const std::string & text)
{std::stringstream stream(text);std::string part;std::vector<std::string> out;while(std::getline(stream,part,',')) {out.push_back(part);}return out;}
CsvRow row(const std::vector<std::string> & names,const std::string & line)
{const auto values=split(line);if(names.size()!=values.size()) {throw std::runtime_error("CSV shape");}CsvRow out;for(std::size_t j=0;j<names.size();++j) {out[names[j]]=values[j];}return out;}
NativeExecutionState measured(const CsvRow & r)
{
  const auto d=[&](const char * name) {return std::stod(r.at(name));};
  return {{d("px"),d("py"),d("pz")},{d("vx"),d("vy"),d("vz")},{d("ax"),d("ay"),d("az")},
    {d("qw"),d("qx"),d("qy"),d("qz")}};
}
trajectory_setpoint_s setpoint(const CsvRow & r)
{
  auto sp=PositionControl::empty_trajectory_setpoint;
  for(int j=0;j<3;++j) {const std::string axis(1,"xyz"[j]);sp.position[j]=std::stof(r.at("sp"+axis));
    sp.velocity[j]=std::stof(r.at("sv"+axis));sp.acceleration[j]=std::stof(r.at("sa"+axis));}
  sp.yaw=std::stof(r.at("yaw"));sp.yawspeed=std::stof(r.at("yawspeed"));return sp;
}
struct Fixture
{
  Json receipt,frame;TerminalNominalParameters parameters=TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState state;TerminalNominalControl previous;FrozenVerticalInput input;
  ContactWindowInput source;trajectory_setpoint_s sp=PositionControl::empty_trajectory_setpoint;
  NativePositionRateAdapter native{29.43};
  Fixture()
  {
    const auto & data=fixture_data();receipt=data.at("receipt");frame=data.at("source_frame");
    WarmupEstimator warmup;for(const auto & observation:data.at("observation_prefix")) {warmup.observe(observation);}
    const auto x=frame.at("plant_state").get<std::vector<double>>();
    state.position_com_ned_m={x[0],x[1],x[2]};state.velocity_com_ned_mps={x[3],x[4],x[5]};state.orientation_body_frd_to_ned={x[6],x[7],x[8],x[9]};
    const auto u=frame.at("actual_previous").get<std::array<double,4>>();previous={u[0],{u[1],u[2],u[3]}};
    const auto w=frame.at("body_velocity_omega").get<std::array<double,3>>();const auto body=body_measurement(state,{w[0],w[1],w[2]},previous,parameters);
    if(!body) {throw std::runtime_error("fixture body");}
    input=warmup.feedback({body->position_ned_m,body->velocity_ned_mps,body->acceleration_ned_mps2,state.orientation_body_frd_to_ned},receipt.at("origin_s"));
    source=forecast(frame,receipt,state,previous,parameters,1);
    sp.position[0]=sp.position[1]=0.;sp.position[2]=static_cast<float>(body->position_ned_m.z());sp.yaw=0.;
    const auto physical=fixture_data().at("physical");
    if(array(TerminalNominalModel::pack_parameters(parameters))!=physical) {throw std::runtime_error("fixture physical mismatch");}
  }
  ContactPredictionGuard guard() const
  {
    // The bundled fixture has a fixed SHA and retains original Source provenance as read-only data.
    // The real guard still checks its full exact packet identity/domain/clocks/coverage.
    const auto expected=receipt_detail::identity(packet_from_receipt(receipt));
    return ContactPredictionGuard(receipt.at("epoch"),ContactPredictionClock::kSynthetic,
      ContactPredictionPurpose::kOfflineObservedBounded,{},[expected](const ContactPredictionPacket & packet,std::string * reason) {
        const bool ok=receipt_detail::identity(packet)==expected;if(!ok&&reason) {*reason="frozen saved receipt packet changed";}return ok;
      });
  }
  ProposedApproachTrial trial(const ProposedApproach & controller)
  {auto validator=guard();return controller.trial(input,source,sp,native,validator,true,ProposedApproach::Clock::now()+std::chrono::seconds(2));}
};
void dump(const Fixture & f,const ProposedApproachTrial & t,const ProposedApproach & controller,bool committed,
  bool cold=true,const std::string & label="saved_receipt100_cold_native_initialization")
{
  auto receipt=f.receipt;receipt["receipt_path"]=std::string(PROPOSED_APPROACH_REFERENCE_FIXTURE)+"#receipt";
  auto value=proposed_approach_record(t,controller,f.input,receipt,committed,committed,1,committed?2:1,t.now,t.governed);
  value["case"]=label;value["local_commit_only"]=true;value["native_cold_start"]=cold;
  if(!cold) {value["native_prefix"]={{"fixture_path",PROPOSED_APPROACH_REFERENCE_FIXTURE},{"field","native_csv"},{"rows",100},{"next_row",100}};}
  const char * configured=std::getenv("PROPOSED_APPROACH_RECORDS");
  if(!configured) {return;}
  std::ofstream output(configured,std::ios::app);output<<value.dump()<<'\n';ASSERT_TRUE(output.good());
}

}
TEST(ProposedApproach, GenuineSavedReceiptProvesCompleteHoldBeforeLocalCommit)
{
  Fixture f;ProposedApproach controller;const auto t=f.trial(controller);
  ASSERT_TRUE(t.admitted)<<t.reason;ASSERT_TRUE(t.rollout.plan);ASSERT_EQ(t.rollout.coverage.cells.size(),10U);
  EXPECT_FALSE(t.instantaneous.window_open);EXPECT_TRUE(t.instantaneous.conditions_currently_satisfied);
  EXPECT_FALSE(controller.initialized());EXPECT_DOUBLE_EQ(controller.reference(),0.);EXPECT_FALSE(controller.reached());
  EXPECT_DOUBLE_EQ(t.vertical->vertical_reference_velocity_ned_mps,0.);
  EXPECT_DOUBLE_EQ(t.vertical->height_reference_m,t.source_height);
  EXPECT_FALSE(controller.commit(t,f.native,t.governed,1,1,t.now));
  auto wrong=t.governed;wrong.collective_thrust_n+=.001;EXPECT_FALSE(controller.commit(t,f.native,wrong,1,2,t.now));
  EXPECT_FALSE(controller.commit(t,f.native,t.governed,1,2,t.now+.001));EXPECT_FALSE(controller.initialized());
  ASSERT_TRUE(controller.commit(t,f.native,t.governed,1,2,t.now));EXPECT_TRUE(controller.initialized());EXPECT_FALSE(controller.reached());
  EXPECT_DOUBLE_EQ(controller.reference(),t.source_height);EXPECT_FALSE(controller.commit(t,f.native,t.governed,2,3,t.now));
  dump(f,t,controller,true);
}
TEST(ProposedApproach, RejectsEachEnterGateWithoutBorrowingExitHysteresis)
{
  for(int change=0;change<8;++change) {
    Fixture f;ProposedApproach controller;
    if(change==0) {f.input.horizontal.tracking.visual_fresh=false;}
    if(change==1) {f.input.horizontal.tracking.estimate_age_s=.201;}
    if(change==2) {f.input.horizontal.tracking.estimated_state.reset();}
    if(change==3) {f.input.body.position_ned_m.x()=.20;}
    if(change==4) {f.input.body.velocity_ned_mps.x()=.20;}
    if(change==5) {f.input.deck_roll_rad=.1;}
    if(change==6) {f.input.attitude_age_s=.201;}
    if(change==7) {f.input.estimator_state_age_s=INFINITY;}
    auto native_before=f.native;const auto t=f.trial(controller);
    EXPECT_FALSE(t.admitted)<<change;EXPECT_EQ(t.reason,"PROPOSED_INSTANTANEOUS_GATE");
    EXPECT_EQ(TerminalNominalModel::pack_control(t.previous),TerminalNominalModel::pack_control(f.previous));
    EXPECT_FALSE(t.native_output);EXPECT_FALSE(t.vertical);EXPECT_FALSE(controller.initialized());EXPECT_DOUBLE_EQ(controller.reference(),0.);
    const auto before=native_before.update(f.input.body,f.sp,.05);const auto after=f.native.update(f.input.body,f.sp,.05);
    ASSERT_TRUE(before);ASSERT_TRUE(after);EXPECT_DOUBLE_EQ(before->collective_thrust_n,after->collective_thrust_n);
    EXPECT_EQ(before->body_rate_frd_radps,after->body_rate_frd_radps);
  }
}
TEST(ProposedApproach, SourceIdentityClockGridAndPreviousFailuresDoNotCommit)
{
  for(int change=0;change<7;++change) {
    Fixture f;ProposedApproach controller;
    if(change==0) {f.source.forecast.packet.prediction_valid=false;}
    if(change==1) {f.source.forecast.packet.artifact_sha256=std::string(64,'0');}
    if(change==2) {f.source.forecast.packet.channels[0].trusted_horizon_s=.025;}
    if(change==3) {f.source.forecast.points.resize(10);}
    if(change==4) {f.source.forecast.points[3].point_index=4;}
    if(change==5) {f.source.forecast.initial.execution.previous_control.collective_thrust_n+=.01;}
    if(change==6) {f.source.forecast.packet.origin_time_s-=.05;}
    const auto t=f.trial(controller);EXPECT_FALSE(t.admitted)<<change;EXPECT_FALSE(controller.initialized());
    EXPECT_FALSE(controller.commit(t,f.native,t.governed,1,2,t.now));
  }
}
TEST(ProposedApproach, HoldUsesOnlyAdoptedPositionClearsAllFeedforwardAndPreservesReference)
{
  Fixture f;ProposedApproach controller;auto initial=controller.hold(f.sp);
  EXPECT_FLOAT_EQ(initial.position[2],f.sp.position[2]);const auto t=f.trial(controller);ASSERT_TRUE(t.admitted)<<t.reason;
  const auto rejected=controller.hold(f.sp);EXPECT_FLOAT_EQ(rejected.position[2],f.sp.position[2]);
  ASSERT_TRUE(controller.commit(t,f.native,t.governed,1,2,t.now));
  auto alternate=f.sp;alternate.position[2]=-5.;const auto held=controller.hold(alternate);
  EXPECT_FLOAT_EQ(held.position[2],t.setpoint.position[2]);
  for(int j=0;j<3;++j) {EXPECT_TRUE(std::isnan(held.velocity[j]));EXPECT_TRUE(std::isnan(held.acceleration[j]));}
  EXPECT_DOUBLE_EQ(controller.reference(),t.source_height);
  controller.remember_position(alternate);EXPECT_FLOAT_EQ(controller.hold(f.sp).position[2],-5.);
  EXPECT_DOUBLE_EQ(controller.reference(),t.source_height);
}
TEST(ProposedApproach, OwnerDeadlineAndAnyNegativePathFailClosed)
{
  Fixture f;ProposedApproach controller;auto guard=f.guard();
  const auto owner=controller.trial(f.input,f.source,f.sp,f.native,guard,false,ProposedApproach::Clock::now()+std::chrono::seconds(2));
  EXPECT_FALSE(owner.admitted);EXPECT_EQ(owner.reason,"PROPOSED_GOVERNOR");
  auto expired=f.guard();EXPECT_FALSE(controller.trial(f.input,f.source,f.sp,f.native,expired,true,ProposedApproach::Clock::now()).admitted);
  // The saved source remains unchanged; an independently supplied implausible current COM fails actual geometry.
  f.state.position_com_ned_m.x()=10.;f.source.forecast.request.x0=f.state;f.source.forecast.initial.execution.state=f.state;
  const auto negative=f.trial(controller);EXPECT_FALSE(negative.admitted);EXPECT_FALSE(controller.initialized());
}
TEST(ProposedApproach, MutatedProofMissingCellAndRejectedTrialCannotChangeExternalNative)
{
  Fixture f;f.sp.position[0]=5.;ProposedApproach controller;auto t=f.trial(controller);ASSERT_TRUE(t.admitted)<<t.reason;
  ASSERT_NE(TerminalNominalModel::pack_control(t.requested),TerminalNominalModel::pack_control(t.governed));
  auto copy=f.native;const auto a=copy.update(f.input.body,f.sp,.05);const auto b=f.native.update(f.input.body,f.sp,.05);
  ASSERT_TRUE(a);ASSERT_TRUE(b);EXPECT_DOUBLE_EQ(a->collective_thrust_n,b->collective_thrust_n);
  EXPECT_EQ(a->body_rate_frd_radps,b->body_rate_frd_radps);
  auto missing=t;missing.rollout.coverage.cells.pop_back();EXPECT_FALSE(controller.commit(missing,f.native,t.governed,1,2,t.now));
  auto wrong=t;wrong.governed=wrong.requested;EXPECT_FALSE(controller.commit(wrong,f.native,wrong.governed,1,2,t.now));
  EXPECT_FALSE(controller.initialized());EXPECT_DOUBLE_EQ(controller.reference(),0.);
}
TEST(ProposedApproach, SourceHeightCannotBorrowValidWarmupHeightAndOldTrialCannotOverwriteHold)
{
  Fixture f;ProposedApproach controller;
  auto bad=f.input;bad.body.position_ned_m.z()=-6.2;bad.horizontal.tracking.estimated_state->position_ned.z()=-1.2;
  auto guard=f.guard();const auto outside=controller.trial(bad,f.source,f.sp,f.native,guard,true,ProposedApproach::Clock::now()+std::chrono::seconds(2));
  EXPECT_FALSE(outside.admitted);EXPECT_EQ(outside.reason,"PROPOSED_SOURCE_HEIGHT");
  const auto t=f.trial(controller);ASSERT_TRUE(t.admitted)<<t.reason;
  controller.remember_position(f.sp);EXPECT_FALSE(controller.commit(t,f.native,t.governed,1,2,t.now));
  const auto current=f.trial(controller);ASSERT_TRUE(current.admitted)<<current.reason;
  ASSERT_TRUE(controller.commit(current,f.native,current.governed,2,3,current.now));
  EXPECT_FALSE(f.trial(controller).admitted);EXPECT_DOUBLE_EQ(controller.reference(),current.source_height);
}
TEST(ProposedApproach, SameSourceCannotAdvanceAfterCommitAndRememberPosition)
{
  Fixture f;ProposedApproach controller;const auto first=f.trial(controller);ASSERT_TRUE(first.admitted)<<first.reason;
  ASSERT_TRUE(controller.commit(first,f.native,first.governed,1,2,first.now));
  auto duplicate=f.trial(controller);EXPECT_FALSE(duplicate.admitted);EXPECT_EQ(duplicate.reason,"PROPOSED_SOURCE_NOT_ADVANCED");
  controller.remember_position(f.sp);duplicate=f.trial(controller);
  EXPECT_FALSE(duplicate.admitted);EXPECT_EQ(duplicate.reason,"PROPOSED_SOURCE_NOT_ADVANCED");
  EXPECT_DOUBLE_EQ(controller.reference(),first.vertical->height_reference_m);
  f.input.now_s+=.05;EXPECT_FALSE(f.trial(controller).admitted);
}
TEST(ProposedApproach, ActualNativeCsvPrefixPreservesExistingIntegralForRealReceipt)
{
  Fixture f;std::istringstream stream(fixture_data().at("native_csv").get<std::string>());std::string line;
  std::getline(stream,line);const auto names=split(line);CsvRow current;
  for(int tick=0;tick<=100;++tick) {
    ASSERT_TRUE(bool(std::getline(stream,line)));current=row(names,line);ASSERT_EQ(std::stoi(current.at("step")),tick);
    if(tick==100) {break;}
    if(std::stoi(current.at("reset"))) {f.native.reset();}
    const auto output=f.native.update(measured(current),setpoint(current),std::stod(current.at("dt")));
    ASSERT_TRUE(output)<<tick;
    EXPECT_DOUBLE_EQ(output->collective_thrust_n,std::stod(current.at("T")))<<tick;
    for(int j=0;j<3;++j) {const std::string key="w"+std::string(1,"xyz"[j]);EXPECT_DOUBLE_EQ(output->body_rate_frd_radps[j],std::stod(current.at(key)))<<tick;}
  }
  const auto body=measured(current);
  EXPECT_EQ(body.position_ned_m,f.input.body.position_ned_m);EXPECT_EQ(body.velocity_ned_mps,f.input.body.velocity_ned_mps);
  EXPECT_EQ(body.acceleration_ned_mps2,f.input.body.acceleration_ned_mps2);f.sp=setpoint(current);
  ProposedApproach controller;const auto t=f.trial(controller);ASSERT_TRUE(t.admitted)<<t.reason;
  auto guard=f.guard();NativePositionRateAdapter cold(29.43);
  const auto cold_trial=controller.trial(f.input,f.source,f.sp,cold,guard,true,ProposedApproach::Clock::now()+std::chrono::seconds(2));
  ASSERT_TRUE(cold_trial.native_output);ASSERT_TRUE(t.native_output);
  EXPECT_NE(t.native_output->collective_thrust_n,cold_trial.native_output->collective_thrust_n);
  ASSERT_TRUE(controller.commit(t,f.native,t.governed,1,2,t.now));
  dump(f,t,controller,true,false,"saved_receipt100_real_native_prefix");
}

TEST(ProposedApproach, BundledFixtureContainsAllLocalInputsWithoutArchiveReads)
{
  const auto & data=fixture_data();EXPECT_EQ(data.at("observation_prefix").size(),101U);
  EXPECT_EQ(data.at("receipt").at("forecast").size(),201U);EXPECT_EQ(data.at("source_frame").at("tick"),100);
  EXPECT_FALSE(data.at("native_parameters").at("parameters").empty());
  EXPECT_EQ(data.at("provenance").at("native_csv_prefix").at("data_rows"),101);
}

TEST(ProposedApproach, ReleasePolicyPreservesBeforeFloorControlAndBindsCommitPolicy)
{
  Fixture f;ProposedApproach original,release(true);const auto a=f.trial(original),b=f.trial(release);
  ASSERT_TRUE(a.admitted)<<a.reason;ASSERT_TRUE(b.admitted)<<b.reason;
  EXPECT_FALSE(a.release_compatible);EXPECT_TRUE(b.release_compatible);
  EXPECT_EQ(TerminalNominalModel::pack_control(a.governed),TerminalNominalModel::pack_control(b.governed));
  EXPECT_DOUBLE_EQ(a.vertical->height_reference_m,b.vertical->height_reference_m);
  for(int j=0;j<3;++j){EXPECT_FLOAT_EQ(a.setpoint.position[j],b.setpoint.position[j]);}
  auto corrupted=b;corrupted.release_compatible=false;
  EXPECT_FALSE(release.commit(corrupted,f.native,b.governed,1,2,b.now));EXPECT_FALSE(release.initialized());
  EXPECT_TRUE(release.commit(b,f.native,b.governed,1,2,b.now));
}

TEST(ProposedApproach, ReleaseReferenceKeepsOriginalMilestoneAndAllOriginalTrackingGates)
{
  RelativeDescentController baseline(frozen_vertical_profiles::descent());
  auto floor=baseline.update({.5,true,true,false,.05});ASSERT_TRUE(floor);ASSERT_TRUE(floor->reached_test_height);
  double previous=.5;
  for(int i=0;i<24;++i){
    const auto candidate=release_compatible_reference(*floor,previous,previous,.05,1.);ASSERT_TRUE(candidate);
    EXPECT_TRUE(candidate->reached_test_height);EXPECT_LE(candidate->height_reference_m,previous);EXPECT_GE(candidate->height_reference_m,.38);
    EXPECT_LE(candidate->vertical_reference_velocity_ned_mps,.120000000000001);previous=candidate->height_reference_m;
  }
  EXPECT_DOUBLE_EQ(previous,.38);const auto paused=release_compatible_reference(*floor,.45,1.1,.05,1.);
  ASSERT_TRUE(paused);EXPECT_DOUBLE_EQ(paused->height_reference_m,.45);EXPECT_EQ(paused->phase,RelativeDescentPhase::kPaused);
  EXPECT_FALSE(release_compatible_reference(*floor,.5,.5,.03,1.));EXPECT_FALSE(release_compatible_reference(*floor,.5,.5,.05,.5));
  EXPECT_FALSE(release_compatible_reference(*floor,.379,.5,.05,1.));EXPECT_FALSE(release_compatible_reference(*floor,NAN,.5,.05,1.));
  const auto unchanged=baseline.update({.38,true,true,false,.05});ASSERT_TRUE(unchanged);EXPECT_DOUBLE_EQ(unchanged->height_reference_m,.5);
}
