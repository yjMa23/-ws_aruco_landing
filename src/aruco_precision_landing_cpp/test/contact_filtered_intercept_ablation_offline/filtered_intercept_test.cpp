// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <fstream>
#include <iomanip>
#include "filtered_intercept.hpp"
using namespace aruco_precision_landing_cpp;
namespace fi=filtered_intercept;
TEST(FilteredIntercept, ExactCaCoefficientsAtLatestSample)
{
 fi::Samples s;Eigen::Vector3d p(1.,-2.,.3),v(.2,-.1,.3),a(-.03,.02,.01);
 for(int i=0;i<31;++i){double t=i*.05;s.push_back({1000.+t,p+v*t+.5*a*t*t});}auto c=fi::fit(s);ASSERT_TRUE(c);EXPECT_LE((c->row(0).transpose()-p-v*1.5-.5*a*1.5*1.5).norm(),1e-12);EXPECT_LE((c->row(1).transpose()-v-a*1.5).norm(),1e-12);EXPECT_LE((c->row(2).transpose()-a).norm(),1e-12);
}
TEST(FilteredIntercept, IrregularSamplesAndGlobalTranslation)
{
 fi::Samples a,b;const Eigen::Vector3d delta(80.,-23.,5.);
 for(double t:{0.,.07,.13,.25,.52,.94,1.28,1.49}){Eigen::Vector3d p(t*t,-.2*t,1.+t*.1);a.push_back({1000.+t,p});b.push_back({1000.+t,p+delta});}auto x=fi::fit(a),y=fi::fit(b);ASSERT_TRUE(x&&y);EXPECT_LE((y->row(0)-x->row(0)-delta.transpose()).norm(),2e-12);EXPECT_LE((y->bottomRows<2>()-x->bottomRows<2>()).norm(),2e-12);
}
TEST(FilteredIntercept, InvalidClockValueWindowAndCountReject)
{
 fi::Samples s;for(int i=0;i<6;++i){s.push_back({1000.+.05*i,Eigen::Vector3d::Zero()});}ASSERT_TRUE(fi::fit(s));
 for(double t:{0.,double(NAN),double(INFINITY),1000.1}){auto bad=s;bad.back().time_s=t;EXPECT_FALSE(fi::fit(bad));}
 auto bad=s;bad[3].position_ned_m.x()=NAN;EXPECT_FALSE(fi::fit(bad));bad=s;bad[0].time_s=997.;EXPECT_FALSE(fi::fit(bad));bad=s;bad.pop_back();EXPECT_FALSE(fi::fit(bad));
}
TEST(FilteredIntercept, RankDeficientHistoryRejects)
{
 fi::Samples s;double t=1.;for(int i=0;i<6;++i){s.push_back({t,Eigen::Vector3d::Zero()});t=std::nextafter(t,INFINITY);}EXPECT_FALSE(fi::fit(s));
}
namespace
{
const observed_common::Source & source(){const auto * path=std::getenv("CONTACT_OBSERVED_EXPORT");const auto * proof=std::getenv("CONTACT_OBSERVED_PROOF");if(!path||!proof){throw std::runtime_error("authenticated source environment missing");}static const observed_common::Source value(path,proof);return value;}
std::ofstream fresh(const char * name){if(std::filesystem::exists(name)){throw std::runtime_error("refuse existing intercept evidence");}std::ofstream o(name);o.exceptions(std::ios::badbit|std::ios::failbit);o<<std::setprecision(17);return o;}
void output(std::ostream & o,const observed_common::Frame & f,const std::vector<observed_prediction_offline::Mean> & points,const char * scene){
 const auto prefix=[&](){o<<f.episode<<",development,"<<scene<<','<<f.seed<<','<<f.tick<<','<<f.origin_time;};
 if(!f.raw_prediction_valid){prefix();o<<",0,"<<f.update_status<<",-1,0,-1,0";for(int j=0;j<19;++j){o<<",0";}o<<'\n';return;}
 for(std::size_t i=0;i<points.size();++i){const auto & m=points[i];prefix();o<<",1,"<<f.update_status<<','<<f.raw_observation_age<<','<<f.legacy_horizon<<','<<m.tau<<','<<f.legacy_trusted[i];for(auto * v:{&m.p,&m.v,&m.a}){for(int j=0;j<3;++j){o<<','<<(*v)[j];}}o<<','<<m.q.w()<<','<<m.q.x()<<','<<m.q.y()<<','<<m.q.z();for(auto * v:{&m.w,&m.alpha}){for(int j=0;j<3;++j){o<<','<<(*v)[j];}}o<<'\n';}
}
}
TEST(FilteredIntercept, OriginalClockFailureDoesNotChangeFitHistory)
{
 const auto & rows=source().episode(0);fi::Stream s(source(),0);for(int i=0;i<8;++i){s.next(rows[i]);}const auto n=s.count();const auto c=s.coefficients();const auto shift=s.shift();auto bad=rows[8];++bad.epoch;EXPECT_THROW(s.next(bad),std::runtime_error);
 EXPECT_EQ(n,s.count());EXPECT_EQ(c,s.coefficients());EXPECT_EQ(shift,s.shift());EXPECT_NO_THROW(s.next(rows[8]));
 EXPECT_THROW(s.next(rows[8]),std::runtime_error);
}
TEST(FilteredInterceptDevelopment, All3005OriginalFramesOnlyPositionInterceptChanges)
{
 auto candidate=fresh("candidate_predictions.csv"),trace=fresh("intercept_trace.csv");candidate<<"episode,split,scene,seed,tick,origin_time_s,valid,update_status,observation_age_s,legacy_trusted_horizon_s,tau_s,legacy_trusted,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz\n";trace<<"scene,tick,time,status,accepted,fit_used,count,anchor,c0x,c0y,c0z,c1x,c1y,c1z,c2x,c2y,c2z,shiftx,shifty,shiftz,derivative_error,seconds,H,scope,through_output_s\n";
 const std::array<const char *,5> names{"static","constant","heave","rollpitch","combined"};int count=0;
 for(int scene=0;scene<5;++scene){fi::Stream s(source(),scene);for(const auto & raw:source().episode(scene)){
  const auto start=std::chrono::steady_clock::now();const auto r=s.next(raw);const auto & f=r.baseline;ASSERT_EQ(f.raw_prediction_valid,raw.raw_prediction_valid);ASSERT_EQ(f.update_status,raw.update_status);ASSERT_EQ(f.coarse.size(),raw.coarse.size());ASSERT_EQ(r.candidate.size(),f.coarse.size());
  for(std::size_t i=0;i<f.coarse.size();++i){EXPECT_EQ(observed_prediction_offline::difference(f.coarse[i],raw.coarse[i]),0.);const auto & c=r.candidate[i];const auto & b=f.coarse[i];EXPECT_EQ(c.v,b.v);EXPECT_EQ(c.a,b.a);EXPECT_EQ(c.q.coeffs(),b.q.coeffs());EXPECT_EQ(c.w,b.w);EXPECT_EQ(c.alpha,b.alpha);}
  output(candidate,f,r.candidate,names[scene]);trace<<scene<<','<<f.tick<<','<<f.origin_time<<','<<f.update_status<<','<<(f.observation.available&&f.update_status>=0&&f.update_status<=2)<<','<<r.used<<','<<s.count()<<','<<s.anchor();for(int i=0;i<3;++i){for(int j=0;j<3;++j){trace<<','<<s.coefficients()(i,j);}}for(int j=0;j<3;++j){trace<<','<<s.shift()[j];}trace<<','<<r.derivative_error<<','<<r.seconds<<",0,NOT_CALIBRATED,"<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<'\n';++count;
 }}EXPECT_EQ(count,3005);
}
