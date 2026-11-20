// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_normal_slew.hpp"
#include "window_adapter.hpp"
#include "frozen_normal_ack.hpp"
#include <gtest/gtest.h>
#include <fstream>

namespace aruco_precision_landing_cpp::observed_normal_slew
{
namespace
{
TerminalNominalState initial()
{TerminalNominalState x;x.position_com_ned_m={.01,-.02,-.15};x.velocity_com_ned_mps={.02,-.01,.004};return x;}

Json fixture_receipt(const PolynomialMean & mean,double origin=1005.)
{
  Json out={{"verified",true},{"deterministic_source_verified",true},{"source_gate_pass",false},
    {"qualified_adoption",false},{"runtime_qualified",false},{"full_offline_goal_pass",false},
    {"epoch",1},{"sequence",100},{"observation_time_s",origin},{"origin_s",origin},
    {"artifact_sha256",std::string(64,'a')},{"proof_prefix_sha256",std::string(64,'b')},
    {"trusted_horizon_s",1.},{"known_synthetic",false},{"GT_read",false},{"world_mean_pva",mean},
    {"deck_motion",{{"speed_mps",2.},{"acceleration_mps2",5.},{"angular_speed_radps",3.},
      {"angular_acceleration_radps2",1.}}},{"forecast",Json::array()}};
  auto vector=[](const Eigen::Vector3d & v){return Json{v.x(),v.y(),v.z()};};
  for(int k=0;k<=200;++k){const double t=k/200.;const auto d=mean_at(mean,t);const Eigen::Quaterniond q(d.rotation);
    out["forecast"].push_back({{"tau",t},{"p",vector(d.position)},{"v",vector(d.velocity)},
      {"a",vector(d.acceleration)},{"q_wxyz",{q.w(),q.x(),q.y(),q.z()}},
      {"omega_ned",vector(d.omega_ned)},{"alpha_ned",vector(d.alpha_ned)},
      {"balls",{.001,.002,.003,.004}}});}
  return out;
}
TerminalNominalState ack_state()
{
  const auto & a=frozen_normal_ack::state;TerminalNominalState x;
  x.position_com_ned_m={a[0],a[1],a[2]};x.velocity_com_ned_mps={a[3],a[4],a[5]};
  x.orientation_body_frd_to_ned={a[6],a[7],a[8],a[9]};return x;
}
TerminalNominalControl ack_previous()
{const auto & u=frozen_normal_ack::previous;return {u[0],{u[1],u[2],u[3]}};}
void record(const Json & evidence,const char * name)
{
  const char * directory=std::getenv("OBSERVED_NORMAL_EVIDENCE_DIR");
  if(directory){const auto path=std::filesystem::path(directory)/(std::string(name)+".json");
    if(std::filesystem::exists(path)){throw std::runtime_error("test evidence already exists");}
    std::ofstream out(path);out<<evidence.dump()<<'\n';}
  Json summary=Json::array();for(const auto & w:evidence.at("window")){
    summary.push_back({w.at("N"),w.at("reason"),w.contains("continuous")?w.at("continuous").at("intervals").size():0});}
  std::cout<<name<<" "<<evidence.at("reason")<<" "<<summary.dump()<<'\n';
}
std::function<bool(const Json &)> continuous_fixture(const Json & receipt)
{
  Json identity;for(const char * key:{"epoch","sequence","origin_s","observation_time_s",
    "world_mean_pva","proof_prefix_sha256","artifact_sha256"}){identity[key]=receipt.at(key);}
  return [identity](const Json & candidate){
    try{for(auto it=identity.begin();it!=identity.end();++it){if(candidate.at(it.key())!=it.value()){return false;}}return true;}
    catch(...){return false;}};
}
}

TEST(ObservedNormalSlew, StaticProjectionReducesToOriginalScalarDynamics)
{
  PolynomialMean mean{};const auto m=TerminalNominalModel::synthetic_development_parameters();
  const auto x=initial();const std::vector<double> holds{.03,.05,.05};const double t=.13;
  const auto d=mean_at(mean,t);const auto a=project_foot(x,m,holds,t,d,0);
  const auto r=x.orientation_body_frd_to_ned.toRotationMatrix();
  const auto arm=m.support_points_body_m[0]-m.r_bg_body_m;
  const double gap=-(x.position_com_ned_m+r*arm).z();
  EXPECT_NEAR(a.gap_constant,gap-x.velocity_com_ned_mps.z()*t-.5*m.gravity_mps2*t*t,1e-15);
  EXPECT_NEAR(a.velocity_constant,-x.velocity_com_ned_mps.z()-m.gravity_mps2*t,1e-15);
  double start=0.;
  for(int j=0;j<3;++j){
    EXPECT_NEAR(a.gap[j],holds[j]*(t-start-.5*holds[j])/m.mass_kg,1e-16);
    EXPECT_NEAR(a.velocity[j],holds[j]/m.mass_kg,1e-16);start+=holds[j];
  }
  const TerminalNominalControl previous{14.715,Eigen::Vector3d::Zero()};
  const auto q=assemble(x,m,previous,mean,1000.,1000.,holds,0);
  EXPECT_EQ(q.A.rows(),3*3+2);EXPECT_EQ(q.A.cols(),3);
  for(int i=0;i<3;++i){EXPECT_DOUBLE_EQ(q.A(i,i),1./30.);}
  EXPECT_NEAR(q.preload,m.mass_kg*m.gravity_mps2-.1,1e-14);
}

TEST(ObservedNormalSlew, TranslationVelocityRemainsInNormalDerivative)
{
  PolynomialMean mean{};mean[2]={.02,.07,-.03};
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto x=initial();
  const std::vector<double> h{.03,.05,.05};const double t=.13;
  const auto d=mean_at(mean,t);const auto a=project_foot(x,m,h,t,d,0);
  const double eps=1e-6;
  const auto left=project_foot(x,m,h,t-eps,mean_at(mean,t-eps),0);
  const auto right=project_foot(x,m,h,t+eps,mean_at(mean,t+eps),0);
  EXPECT_NEAR((right.gap_constant-left.gap_constant)/(2*eps),a.velocity_constant,2e-10);
  const auto zero=project_foot(x,m,h,t,mean_at(PolynomialMean{},t),0);
  EXPECT_NEAR(a.velocity_constant-zero.velocity_constant,.07-.03*t,1e-15);
  EXPECT_GT(std::abs(a.velocity_constant-zero.velocity_constant),.06);
}

TEST(ObservedNormalSlew, RotatingMeanIncludesNormalDerivativeAndMatchesQuaternionConvention)
{
  PolynomialMean mean{};mean[3]={.10,.08,-.01};mean[4]={.02,.04,.003};mean[5]={-.03,.06,-.004};
  const auto m=TerminalNominalModel::synthetic_development_parameters();const auto x=initial();
  const std::vector<double> h{.03,.05,.05};const double t=.11,eps=1e-6;
  const auto d=mean_at(mean,t);const auto a=project_foot(x,m,h,t,d,0);
  const auto left=project_foot(x,m,h,t-eps,mean_at(mean,t-eps),0);
  const auto right=project_foot(x,m,h,t+eps,mean_at(mean,t+eps),0);
  EXPECT_NEAR((right.gap_constant-left.gap_constant)/(2*eps),a.velocity_constant,2e-10);
  for(int j=0;j<3;++j){EXPECT_NEAR((right.gap[j]-left.gap[j])/(2*eps),a.velocity[j],2e-11);}
  const auto dl=mean_at(mean,t-eps),dr=mean_at(mean,t+eps);
  EXPECT_LT(((dr.rotation-dl.rotation)/(2*eps)-d.rotation_derivative).norm(),2e-10);
  EXPECT_LT(((dr.omega_ned-dl.omega_ned)/(2*eps)-d.alpha_ned).norm(),2e-10);
  const auto n=d.rotation.col(2);EXPECT_GT(n.head<2>().norm(),.02);
  EXPECT_GT(d.omega_ned.norm(),.05);
  const Eigen::Vector3d y=x.position_com_ned_m+x.velocity_com_ned_mps*t+
    .5*m.gravity_mps2*t*t*Eigen::Vector3d::UnitZ()+
    x.orientation_body_frd_to_ned*(m.support_points_body_m[0]-m.r_bg_body_m)-d.position;
  const double missing=d.rotation_derivative.col(2).dot(y);
  EXPECT_GT(std::abs(missing),1e-4);
}

TEST(ObservedNormalSlew, InvalidProjectionAndModelAreRejected)
{
  auto m=TerminalNominalModel::synthetic_development_parameters();const auto x=initial();
  EXPECT_THROW(mean_at(PolynomialMean{},-1.),std::invalid_argument);
  EXPECT_THROW(project_foot(x,m,{.03},.04,mean_at(PolynomialMean{},.04),4),std::invalid_argument);
  EXPECT_THROW(assemble(x,m,{14.715,Eigen::Vector3d::Zero()},PolynomialMean{},1000.,1000.,{0.},0),std::invalid_argument);
}

TEST(ObservedNormalSlew, CompleteReceiptBindsContinuousModelAndOriginalErrorBalls)
{
  PolynomialMean mean{};mean[0]={.1,.02,.001};mean[2]={.02,.03,-.004};
  mean[3]={.1,.03,.001};mean[4]={.02,.04,-.002};mean[5]={-.03,.06,.003};
  auto receipt=fixture_receipt(mean);const auto packet=observed_static_offline::packet_from_receipt(receipt);
  bool current=true;const auto expected=observed_static_offline::receipt_detail::identity(packet);
  ContactOfflinePredictionValidator validator=[&](const auto & p,std::string *){
    return current&&observed_static_offline::receipt_detail::identity(p)==expected;};
  const ContinuousForecast f(receipt,packet,validator,continuous_fixture(receipt));
  auto extension=receipt;extension["unconsumed_extension"]={{"note","does not change source model"}};
  EXPECT_NO_THROW(ContinuousForecast(extension,packet,validator,continuous_fixture(receipt)));
  EXPECT_EQ(f.mean(),mean);EXPECT_EQ(observed_static_offline::receipt_detail::identity(f.packet()),expected);
  EXPECT_GT(f.at(1005.17).velocity.norm(),.03);EXPECT_GT(f.at(1005.17).omega_ned.norm(),.06);
  EXPECT_DOUBLE_EQ(f.packet().points[20].error.orientation_rad,.003);
  auto changed=receipt;changed["world_mean_pva"][2][1]=0.;
  EXPECT_THROW(ContinuousForecast(changed,packet,validator,continuous_fixture(receipt)),std::invalid_argument);
  changed=receipt;changed["forecast"][20]["balls"][0]=0.;
  EXPECT_THROW(ContinuousForecast(changed,packet,validator,continuous_fixture(receipt)),std::invalid_argument);
  changed=receipt;changed["world_mean_pva"][4][0]=std::nextafter(mean[4][0],INFINITY);
  EXPECT_THROW(ContinuousForecast(changed,packet,validator,continuous_fixture(receipt)),std::invalid_argument);
  EXPECT_THROW(ContinuousForecast(receipt,packet,validator),std::invalid_argument);
  EXPECT_THROW(ContinuousForecast(receipt,packet,validator,[](const Json &){return false;}),std::invalid_argument);
  EXPECT_THROW(f.at(1006.0001),std::invalid_argument);
  current=false;EXPECT_FALSE(f.current());
  EXPECT_THROW(ContinuousForecast(receipt,packet,validator,continuous_fixture(receipt)),std::invalid_argument);
}

TEST(ObservedNormalSlew, OriginalAckHasSixteenAuditedTargetsWithContinuousMeanEvidence)
{
  const auto receipt=fixture_receipt(PolynomialMean{},frozen_normal_ack::capture);
  const auto packet=observed_static_offline::packet_from_receipt(receipt);
  const auto identity=observed_static_offline::receipt_detail::identity(packet);
  const ContinuousForecast source(receipt,packet,[identity](const auto & p,std::string *){
    return observed_static_offline::receipt_detail::identity(p)==identity;},continuous_fixture(receipt));
  const auto & a=frozen_normal_ack::state;const Eigen::Vector3d omega(a[10],a[11],a[12]);
  Controller controller;const auto u=controller.request(ack_state(),omega,source,
    TerminalNominalModel::synthetic_development_parameters(),ack_previous(),frozen_normal_ack::time,
    frozen_normal_ack::capture,.03,true);
  record(controller.evidence(),"static_ack");
  ASSERT_TRUE(u)<<controller.evidence().at("reason");
  const auto & e=controller.evidence();EXPECT_EQ(e.at("window").size(),16U);EXPECT_EQ(e.at("mode"),"SOLVE");
  EXPECT_EQ(e.at("status"),1);EXPECT_TRUE(e.at("continuous").at("valid"));
  EXPECT_GE(e.at("continuous").at("first_lower").get<double>(),frozen_normal_ack::capture+.02);
  EXPECT_LE(e.at("continuous").at("first_upper").get<double>(),frozen_normal_ack::capture+.9);
  EXPECT_EQ(e.at("source_identity").at("world_mean_pva"),receipt.at("world_mean_pva"));
  EXPECT_EQ(e.at("governed").at(1),0.);EXPECT_FALSE(e.at("runtime_qualified"));
}

TEST(ObservedNormalSlew, NonzeroObservedMeanProducesUnmodifiedInputAndCanReachAWindow)
{
  PolynomialMean mean{};mean[0]={.0002,.0001,.00002};mean[2]={.0001,.0002,-.00001};
  mean[3]={.0002,.0001,.00001};mean[4]={.0001,.0002,-.00002};mean[5]={-.0001,.0001,.00001};
  const auto receipt=fixture_receipt(mean,frozen_normal_ack::capture);
  const auto packet=observed_static_offline::packet_from_receipt(receipt);
  const auto identity=observed_static_offline::receipt_detail::identity(packet);
  const ContinuousForecast source(receipt,packet,[identity](const auto & p,std::string *){
    return observed_static_offline::receipt_detail::identity(p)==identity;},continuous_fixture(receipt));
  const auto & a=frozen_normal_ack::state;const Eigen::Vector3d omega(a[10],a[11],a[12]);
  Controller controller;const auto u=controller.request(ack_state(),omega,source,
    TerminalNominalModel::synthetic_development_parameters(),ack_previous(),frozen_normal_ack::time,
    frozen_normal_ack::capture,.03,true);
  record(controller.evidence(),"moving_ack");
  ASSERT_TRUE(u)<<controller.evidence().at("reason");
  EXPECT_EQ(controller.evidence().at("source_identity").at("world_mean_pva"),Json(mean));
  EXPECT_GT(source.at(frozen_normal_ack::time).velocity.norm(),.0002);
  EXPECT_GT(source.at(frozen_normal_ack::time).rotation.col(2).head<2>().norm(),.0001);
  EXPECT_EQ(controller.evidence().at("window").size(),16U);
}

TEST(ObservedNormalSlew, UnconfirmedStaleAndUnreachableZeroRateRequestsAreRejected)
{
  const auto receipt=fixture_receipt(PolynomialMean{},frozen_normal_ack::capture);
  const auto packet=observed_static_offline::packet_from_receipt(receipt);bool current=true;
  const ContinuousForecast source(receipt,packet,[&](const auto &,std::string *){return current;},continuous_fixture(receipt));
  const auto model=TerminalNominalModel::synthetic_development_parameters();Controller c;
  EXPECT_FALSE(c.request(ack_state(),Eigen::Vector3d::Zero(),source,model,ack_previous(),
    frozen_normal_ack::time,frozen_normal_ack::capture,.03,false));
  auto previous=ack_previous();previous.body_rate_sp_frd_radps.x()=1.5;
  EXPECT_FALSE(c.request(ack_state(),Eigen::Vector3d::Zero(),source,model,previous,
    frozen_normal_ack::time,frozen_normal_ack::capture,.03,true));
  EXPECT_EQ(c.evidence().at("reason"),"ZERO_RATE_NOT_REACHABLE");current=false;
  EXPECT_FALSE(c.request(ack_state(),Eigen::Vector3d::Zero(),source,model,ack_previous(),
    frozen_normal_ack::time,frozen_normal_ack::capture,.03,true));
}

TEST(ObservedNormalSlew, MinimumGapRowIsExactlyEquivalentToAllFourFootRows)
{
  PolynomialMean mean{};mean[0]={.03,.01,-.002};mean[2]={.001,.004,.0001};
  mean[4]={.02,.001,.0001};mean[5]={.03,.001,-.0001};
  const auto model=TerminalNominalModel::synthetic_development_parameters();const auto x=initial();
  const std::vector<double> h{.03,.05,.05};const double t=.13;
  std::array<FootProjection,4> feet;
  for(int f=0;f<4;++f){feet[f]=project_foot(x,model,h,t,mean_at(mean,t),f);}
  const int selected=std::min_element(feet.begin(),feet.end(),[](const auto & a,const auto & b){
    return a.gap_constant<b.gap_constant;})-feet.begin();
  const auto q=assemble(x,model,{14.715,Eigen::Vector3d::Zero()},mean,1000.,1000.,h,selected);
  for(int f=0;f<4;++f){EXPECT_EQ(feet[f].gap,feet[selected].gap);}
  for(double a:{0.,10.,20.,30.}){for(double b:{0.,10.,20.,30.}){for(double c:{0.,10.,20.,30.}){
    const Eigen::Vector3d u(a,b,c);double original=std::numeric_limits<double>::infinity();
    for(const auto & foot:feet){original=std::min(original,foot.gap_constant+foot.gap.dot(u));}
    const double compressed=.002*(q.A.row(2*3+2).dot(u)-q.lower[2*3+2]);
    EXPECT_NEAR(original,compressed,2e-16);EXPECT_EQ(original>=0.,compressed>=0.);
  }}}
  EXPECT_THROW(assemble(x,model,{14.715,Eigen::Vector3d::Zero()},mean,1000.,1000.,h,(selected+1)%4),std::invalid_argument);
}

TEST(ObservedNormalSlew, FreshForecastsPreserveLockedTargetAndConsumeTwoOrderedTailCommands)
{
  const auto model=TerminalNominalModel::synthetic_development_parameters();auto state=ack_state();
  auto previous=ack_previous();const auto & a=frozen_normal_ack::state;
  Eigen::Vector3d omega(a[10],a[11],a[12]);double time=frozen_normal_ack::time,target=INFINITY;
  Controller controller;int solves=0,tails=0,steps=0;
  for(int k=0;k<18&&time<target-1e-10;++k){
    auto receipt=fixture_receipt(PolynomialMean{},k?time:frozen_normal_ack::capture);
    receipt["sequence"]=100+k;const auto packet=observed_static_offline::packet_from_receipt(receipt);
    const auto identity=observed_static_offline::receipt_detail::identity(packet);
    const ContinuousForecast source(receipt,packet,[identity](const auto & p,std::string *){
      return observed_static_offline::receipt_detail::identity(p)==identity;},continuous_fixture(receipt));
    const double hold=k?.05:.03;const auto u=controller.request(state,omega,source,model,previous,time,
      frozen_normal_ack::capture,hold,true);
    record(controller.evidence(),("receding_"+std::to_string(k)).c_str());
    ASSERT_TRUE(u)<<k<<":"<<controller.evidence().at("reason");const auto & e=controller.evidence();
    if(k){EXPECT_DOUBLE_EQ(target,e.at("target").get<double>());}else{target=e.at("target");}
    solves+=e.at("mode")=="SOLVE";tails+=e.at("mode")=="TAIL";++steps;
    const auto actual=e.at("governed").get<std::array<double,4>>();
    previous={actual[0],{actual[1],actual[2],actual[3]}};
    const Eigen::Vector3d acceleration=model.gravity_mps2*Eigen::Vector3d::UnitZ()-
      previous.collective_thrust_n/model.mass_kg*state.orientation_body_frd_to_ned.normalized().toRotationMatrix().col(2);
    state.position_com_ned_m+=state.velocity_com_ned_mps*hold+.5*acceleration*hold*hold;
    state.velocity_com_ned_mps+=acceleration*hold;omega.setZero();time+=hold;
  }
  EXPECT_EQ(tails,2);EXPECT_EQ(solves,steps-2);EXPECT_NEAR(time,target,1e-10);
  auto receipt=fixture_receipt(PolynomialMean{},time);receipt["sequence"]=200;
  const auto packet=observed_static_offline::packet_from_receipt(receipt);
  const ContinuousForecast source(receipt,packet,[](const auto &,std::string *){return true;},continuous_fixture(receipt));
  const auto u=controller.request(state,omega,source,model,previous,time,frozen_normal_ack::capture,.05,true);
  ASSERT_TRUE(u)<<controller.evidence().at("reason");EXPECT_EQ(controller.evidence().at("mode"),"PRELOAD");
  record(controller.evidence(),"preload");
}

TEST(ObservedNormalSlew, ChangedActualCacheAndMeasuredHistoryCannotBorrowAPlan)
{
  const auto receipt=fixture_receipt(PolynomialMean{},frozen_normal_ack::capture);
  const auto packet=observed_static_offline::packet_from_receipt(receipt);
  const ContinuousForecast source(receipt,packet,[](const auto &,std::string *){return true;},continuous_fixture(receipt));
  const auto model=TerminalNominalModel::synthetic_development_parameters();Controller controller;
  const auto & a=frozen_normal_ack::state;const Eigen::Vector3d omega(a[10],a[11],a[12]);
  ASSERT_TRUE(controller.request(ack_state(),omega,source,model,ack_previous(),frozen_normal_ack::time,
    frozen_normal_ack::capture,.03,true));
  const auto values=controller.evidence().at("governed").get<std::array<double,4>>();
  TerminalNominalControl previous{values[0]+.001,{values[1],values[2],values[3]}};
  EXPECT_FALSE(controller.request(ack_state(),Eigen::Vector3d::Zero(),source,model,previous,
    frozen_normal_ack::time+.03,frozen_normal_ack::capture,.05,true));
  EXPECT_EQ(controller.evidence().at("reason"),"ACTUAL_CACHE_OR_TIME_MISMATCH");
  previous.collective_thrust_n=values[0];auto changed=ack_state();changed.position_com_ned_m.x()+=.01;
  EXPECT_FALSE(controller.request(changed,Eigen::Vector3d::Zero(),source,model,previous,
    frozen_normal_ack::time+.03,frozen_normal_ack::capture,.05,true));
  EXPECT_EQ(controller.evidence().at("reason"),"NOMINAL_HISTORY_MISMATCH");
  const Eigen::Vector3d measured_omega{.001,0.,0.};
  changed.position_com_ned_m.z()-=.02;
  EXPECT_FALSE(controller.request(changed,measured_omega,source,model,previous,
    frozen_normal_ack::time+.03,frozen_normal_ack::capture,.05,true));
  EXPECT_EQ(controller.evidence().at("model_exit").at("reason"),"SOURCE_EXCLUDES_CONTACT_GEOMETRY");

  // A measured model exit can only request the original preload with same-grid Source support.
  changed.orientation_body_frd_to_ned=Eigen::Quaterniond::Identity();
  changed.position_com_ned_m.z()=model.r_bg_body_m.z()-model.support_points_body_m[0].z()-.0005;
  const auto shifted_receipt=fixture_receipt(PolynomialMean{},frozen_normal_ack::capture+.001);
  const auto shifted_packet=observed_static_offline::packet_from_receipt(shifted_receipt);
  const ContinuousForecast shifted(shifted_receipt,shifted_packet,[](const auto &,std::string *){return true;},
    continuous_fixture(shifted_receipt));
  EXPECT_FALSE(controller.request(changed,measured_omega,shifted,model,previous,
    frozen_normal_ack::time+.03,frozen_normal_ack::capture,.05,true));
  EXPECT_EQ(controller.evidence().at("model_exit").at("reason"),"MODEL_EXIT_SOURCE_TIME_ALIAS");
  const auto damping=controller.request(changed,measured_omega,source,model,previous,
    frozen_normal_ack::time+.03,frozen_normal_ack::capture,.05,true);
  ASSERT_TRUE(damping)<<controller.evidence().at("reason");
  EXPECT_EQ(controller.evidence().at("mode"),"MEASURED_NORMAL_DAMPING");
  EXPECT_EQ(controller.evidence().at("model_exit").at("accepted"),true);
  EXPECT_LE(damping->collective_thrust_n,model.mass_kg*model.gravity_mps2-.1);
  const auto cache=controller.evidence().at("governed").get<std::array<double,4>>();
  const auto final_hold=controller.final_preload_cache_hold(changed,measured_omega,source,model,
    {cache[0],{cache[1],cache[2],cache[3]}},frozen_normal_ack::time+.03,
    frozen_normal_ack::capture+.95,frozen_normal_ack::capture,.05,true);
  EXPECT_EQ(final_hold.at("valid"),false);
  EXPECT_EQ(final_hold.at("reason"),"NO_SETTLED_PRELOAD_HISTORY");
}

TEST(ObservedNormalSlew, NoContinuousWitnessLeavesAllSixteenTargetsRejected)
{
  const auto receipt=fixture_receipt(PolynomialMean{},frozen_normal_ack::capture);
  const auto packet=observed_static_offline::packet_from_receipt(receipt);
  const ContinuousForecast source(receipt,packet,[](const auto &,std::string *){return true;},continuous_fixture(receipt));
  auto state=ack_state();state.position_com_ned_m.z()-=10.;
  Controller controller;
  EXPECT_FALSE(controller.request(state,Eigen::Vector3d::Zero(),source,
    TerminalNominalModel::synthetic_development_parameters(),ack_previous(),frozen_normal_ack::time,
    frozen_normal_ack::capture,.03,true));
  const auto & evidence=controller.evidence();
  EXPECT_EQ(evidence.at("reason"),"NO_EXPLICIT_REACHABLE_WINDOW");
  ASSERT_EQ(evidence.at("window").size(),16U);
  for(const auto & target:evidence.at("window")){
    EXPECT_FALSE(target.at("valid"));
    EXPECT_FALSE(target.at("initial_candidate").at("valid"));
  }
}

TEST(ObservedNormalSlew, RuntimeDeliveryIsPreservedAndPositiveDelayCannotBorrowAgeZero)
{
  auto receipt=fixture_receipt(PolynomialMean{});
  receipt["runtime_delivery"]={{"publish_time_s",1005.001},{"receive_time_s",1005.002}};
  const auto packet=observed_static_offline::packet_from_receipt(receipt);
  EXPECT_DOUBLE_EQ(packet.publish_time_s,1005.001);EXPECT_DOUBLE_EQ(packet.receive_time_s,1005.002);
  EXPECT_DOUBLE_EQ(packet.origin_time_s,1005.);EXPECT_DOUBLE_EQ(packet.observation_time_s,1005.);
  EXPECT_DOUBLE_EQ(packet.maximum_observation_age_s,0.);EXPECT_DOUBLE_EQ(packet.maximum_transport_age_s,0.);
  EXPECT_THROW(ContinuousForecast(receipt,packet,[](const auto &,std::string *){return true;},continuous_fixture(receipt)),std::invalid_argument);
}

TEST(ObservedNormalSlew, PositiveCellEndpointsCannotHideAnInteriorFirstContact)
{
  const auto model=TerminalNominalModel::synthetic_development_parameters();auto state=initial();
  state.position_com_ned_m.z()=-(model.support_points_body_m[0]-model.r_bg_body_m).z()-2e-7;
  state.velocity_com_ned_mps={0.,0.,.0002};const double force=model.mass_kg*model.gravity_mps2+.1;
  const TerminalNominalControl previous{force,Eigen::Vector3d::Zero()};
  const auto receipt=fixture_receipt(PolynomialMean{},1000.);const auto packet=observed_static_offline::packet_from_receipt(receipt);
  const ContinuousForecast source(receipt,packet,[](const auto &,std::string *){return true;},continuous_fixture(receipt));
  const auto left=project_foot(state,model,{.03},0.,source.at(1000.02),0);
  const auto right=project_foot(state,model,{.03},.005,source.at(1000.025),0);
  EXPECT_GT(left.gap_constant,0.);EXPECT_GT(right.gap_constant+right.gap[0]*force,0.);
  const auto audit=audit_plan(state,model,previous,source,{force},{.03},1000.02,1000.);
  ASSERT_TRUE(audit.valid)<<audit.reason;EXPECT_GT(audit.first_lower,1000.02);EXPECT_LT(audit.first_upper,1000.025);
  EXPECT_GE(audit.velocity_lower,-.010);EXPECT_LT(audit.velocity_upper,0.);
  auto unreachable=previous;unreachable.body_rate_sp_frd_radps.x()=1.5;
  const auto rejected=audit_plan(state,model,unreachable,source,{force},{.03},1000.02,1000.);
  EXPECT_FALSE(rejected.valid);EXPECT_EQ(rejected.reason,"CONTINUOUS_ZERO_RATE_NOT_REACHABLE");
}

TEST(ObservedNormalSlew, MissingTouchAndExcessiveImpactSpeedRemainRejected)
{
  const auto model=TerminalNominalModel::synthetic_development_parameters();auto state=initial();
  const auto receipt=fixture_receipt(PolynomialMean{},1000.);const auto packet=observed_static_offline::packet_from_receipt(receipt);
  const ContinuousForecast source(receipt,packet,[](const auto &,std::string *){return true;},continuous_fixture(receipt));
  const double hover=model.mass_kg*model.gravity_mps2;const TerminalNominalControl previous{hover,Eigen::Vector3d::Zero()};
  state.position_com_ned_m.z()=-(model.support_points_body_m[0]-model.r_bg_body_m).z()-1.;
  state.velocity_com_ned_mps.setZero();
  const auto absent=audit_plan(state,model,previous,source,{hover},{.03},1000.02,1000.);
  EXPECT_FALSE(absent.valid);EXPECT_EQ(absent.reason,"CONTINUOUS_NO_FIRST_CONTACT");
  state.position_com_ned_m.z()=-(model.support_points_body_m[0]-model.r_bg_body_m).z()-.001;
  state.velocity_com_ned_mps.z()=.02;
  const auto fast=audit_plan(state,model,previous,source,{hover},{.05},1000.02,1000.);
  EXPECT_FALSE(fast.valid);EXPECT_EQ(fast.reason,"CONTINUOUS_FIRST_CONTACT_REJECTED");
}
}

namespace aruco_precision_landing_cpp::observed_normal_slew
{
TEST(ObservedNormalSlew, CertifiedConsumerKeepsOriginalProofAndLegacyZeroAgeDefault)
{
  using namespace observed_static_offline;
  const auto receipt=fixture_receipt(PolynomialMean{},1005.);
  const auto legacy=packet_from_receipt(receipt);
  const auto packet=packet_from_receipt(receipt,ConsumerProfile::kCertifiedHorizon);
  EXPECT_DOUBLE_EQ(legacy.maximum_transport_age_s,0.);
  EXPECT_DOUBLE_EQ(packet.maximum_transport_age_s,1.);
  EXPECT_DOUBLE_EQ(packet.maximum_observation_age_s,1.);
  auto unchanged=packet;unchanged.maximum_transport_age_s=unchanged.maximum_observation_age_s=0.;
  EXPECT_EQ(receipt_detail::identity(unchanged),receipt_detail::identity(legacy));
  const auto identity=receipt_detail::identity(packet);
  ContactOfflinePredictionValidator validator=[identity](const auto & p,std::string *){
    return receipt_detail::identity(p)==identity;};
  EXPECT_THROW(ContinuousForecast(receipt,packet,validator,continuous_fixture(receipt)),std::invalid_argument);
  const ContinuousForecast continuous(receipt,packet,validator,continuous_fixture(receipt),ConsumerProfile::kCertifiedHorizon);
  EXPECT_TRUE(continuous.current());EXPECT_NO_THROW(continuous.at(1005.9));
  EXPECT_THROW(continuous.at(std::nextafter(1006.,INFINITY)),std::invalid_argument);
  auto forged=packet;forged.receive_time_s+=.05;
  EXPECT_THROW(ContinuousForecast(receipt,forged,validator,continuous_fixture(receipt),ConsumerProfile::kCertifiedHorizon),std::invalid_argument);
  ReceiptLoader loader(1);EXPECT_THROW(loader.authorize_continuity(receipt),std::runtime_error);
  EXPECT_THROW(loader.pin(receipt),std::runtime_error);
}

TEST(ObservedNormalSlew, CertifiedForecastRetainsFullOldGridAndUsesActualCurrentAnchor)
{
  using namespace observed_static_offline;
  auto receipt=fixture_receipt(PolynomialMean{},1005.05);receipt["sequence"]=101;
  const Json frame={{"tick",101},{"origin",1005.05}};
  const auto state=initial();const auto model=TerminalNominalModel::synthetic_development_parameters();
  const TerminalNominalControl previous{model.mass_kg*model.gravity_mps2,Eigen::Vector3d::Zero()};
  const ContactObservedClockGrid grid{1000.,101,103};const double now=1000.+.05*103;
  const auto input=forecast(frame,receipt,state,previous,model,1,grid,now);
  const auto & f=input.forecast;
  ASSERT_EQ(f.packet.points.size(),201U);ASSERT_EQ(f.request.trajectory.nodes.size(),21U);
  EXPECT_DOUBLE_EQ(f.packet.origin_time_s,1005.05);EXPECT_DOUBLE_EQ(f.packet.receive_time_s,1005.05);
  EXPECT_DOUBLE_EQ(f.request.trajectory.source_time_s,1005.05);
  EXPECT_DOUBLE_EQ(f.request.trajectory.evaluation_time_s,1005.05);
  EXPECT_EQ(f.request.initial_node_index,2);ASSERT_TRUE(f.request.observed_clock_grid);
  EXPECT_EQ(f.request.observed_clock_grid->current_tick,103U);
  ASSERT_EQ(f.points.size(),181U);EXPECT_EQ(f.points.front().point_index,20U);
  EXPECT_DOUBLE_EQ(f.points.front().time_s,now);EXPECT_DOUBLE_EQ(f.initial.now_s,now);
  EXPECT_DOUBLE_EQ(f.initial.execution_anchor_time_s,now);EXPECT_EQ(f.initial.point_index,20U);
  EXPECT_EQ(TerminalNominalModel::pack_control(f.request.previous_control),TerminalNominalModel::pack_control(previous));
  const auto legacy=packet_from_receipt(receipt);const auto old_identity=receipt_detail::identity(legacy);
  ContactPredictionGuard old_guard(1,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineObservedBounded,{},
    [old_identity](const auto & p,std::string *){return receipt_detail::identity(p)==old_identity;});
  ASSERT_EQ(old_guard.ingest(legacy,legacy.receive_time_s),ContactPredictionStatus::kAccepted);
  EXPECT_NE(old_guard.prepare(f.initial).status,ContactPredictionStatus::kAccepted);
  const auto new_identity=receipt_detail::identity(f.packet);
  ContactPredictionGuard continuity_guard(1,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineObservedBounded,{},
    [new_identity](const auto & p,std::string *){return receipt_detail::identity(p)==new_identity;});
  ASSERT_EQ(continuity_guard.ingest(f.packet,f.packet.receive_time_s),ContactPredictionStatus::kAccepted);
  EXPECT_EQ(continuity_guard.prepare(f.initial).status,ContactPredictionStatus::kAccepted);
  auto expired=f.initial;expired.point_index=200;expired.execution_anchor_time_s=expired.interval_begin_s=
    expired.interval_end_s=std::nextafter(f.packet.origin_time_s+1.,INFINITY);
  EXPECT_NE(continuity_guard.prepare(expired).status,ContactPredictionStatus::kAccepted);

  EXPECT_THROW(forecast(frame,receipt,state,previous,model,1,ContactObservedClockGrid{1001.,101,103},now),std::runtime_error);
  EXPECT_THROW(forecast(frame,receipt,state,previous,model,1,ContactObservedClockGrid{1000.,102,103},now),std::runtime_error);
  EXPECT_THROW(forecast(frame,receipt,state,previous,model,1,grid,std::nextafter(now,INFINITY)),std::runtime_error);
  EXPECT_THROW(forecast(frame,receipt,state,previous,model,1,ContactObservedClockGrid{1000.,101,121},
    1000.+.05*121),std::runtime_error);
  auto changed=receipt;changed["runtime_delivery"]={{"publish_time_s",1005.06},{"receive_time_s",1005.06}};
  const auto packet=packet_from_receipt(receipt,ConsumerProfile::kCertifiedHorizon);
  const auto identity=receipt_detail::identity(packet);
  ContactOfflinePredictionValidator validator=[identity](const auto & p,std::string *){return receipt_detail::identity(p)==identity;};
  EXPECT_THROW(ContinuousForecast(changed,packet,validator,continuous_fixture(receipt),ConsumerProfile::kCertifiedHorizon),std::invalid_argument);
}

}
