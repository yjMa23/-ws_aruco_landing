// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <fstream>
#include <iomanip>
#include "coherent_translation_fit.hpp"
using namespace aruco_precision_landing_cpp;
namespace ct=coherent_translation;
TEST(CoherentTranslation, ExactConstantAccelerationAndCausalExtrapolation)
{
 ct::Fit fit;const Eigen::Vector3d p(2.,-3.,.4),v(.2,.1,-.3),a(-.05,.03,.01);
 for(int i=0;i<31;++i){double t=i*.05;fit.push(1000.+t,p+v*t+.5*a*t*t);}
 ASSERT_TRUE(fit.valid());for(double t:{1.5,1.517,1.617,2.5}){auto s=fit.at(1000.+t);ASSERT_TRUE(s);EXPECT_LE((s->p-p-v*t-.5*a*t*t).norm(),1e-12);EXPECT_LE((s->v-v-a*t).norm(),1e-12);EXPECT_LE((s->a-a).norm(),1e-12);}
 EXPECT_FALSE(fit.at(1001.49));EXPECT_FALSE(fit.at(NAN));
}
TEST(CoherentTranslation, IrregularSamplingAndTranslationEquivariance)
{
 ct::Fit a,b;Eigen::Vector3d offset(100.,-30.,7.);
 for(double t:{0.,.07,.13,.25,.52,.94,1.28,1.49}){Eigen::Vector3d p(t*t,-2.*t,1.+t*.1);a.push(1000.+t,p);b.push(1000.+t,p+offset);}
 ASSERT_TRUE(a.valid());ASSERT_TRUE(b.valid());auto x=a.at(1001.7),y=b.at(1001.7);ASSERT_TRUE(x&&y);EXPECT_LE((y->p-x->p-offset).norm(),2e-12);EXPECT_LE((y->v-x->v).norm(),2e-12);EXPECT_LE((y->a-x->a).norm(),2e-12);
}
TEST(CoherentTranslation, StartupResetAndWindowDoNotReuseOldFit)
{
 ct::Fit f;for(int i=0;i<5;++i){f.push(1.+.05*i,Eigen::Vector3d::Zero());EXPECT_FALSE(f.valid());}
 f.push(1.25,Eigen::Vector3d::Zero());ASSERT_TRUE(f.valid());f.push(4.,Eigen::Vector3d::Ones());EXPECT_EQ(f.count(),1U);EXPECT_FALSE(f.valid());f.reset();EXPECT_EQ(f.count(),0U);EXPECT_FALSE(f.at(5.));
}
TEST(CoherentTranslation, InvalidClockAndValueDoNotMutateFit)
{
 ct::Fit f;for(int i=0;i<6;++i){f.push(1.+.05*i,Eigen::Vector3d::Zero());}const auto c=f.coefficients();
 for(double t:{0.,double(NAN),double(INFINITY),1.25,1.2}){EXPECT_THROW(f.push(t,Eigen::Vector3d::Ones()),std::invalid_argument);}
 EXPECT_THROW(f.push(1.3,Eigen::Vector3d(NAN,0.,0.)),std::invalid_argument);EXPECT_EQ(f.count(),6U);EXPECT_EQ(f.coefficients(),c);EXPECT_TRUE(f.valid());
}
TEST(CoherentTranslation, NumericallyRankDeficientSamplesStayInvalid)
{
 ct::Fit f;double t=1.;for(int i=0;i<6;++i){f.push(t,Eigen::Vector3d::Zero());t=std::nextafter(t,INFINITY);}EXPECT_FALSE(f.valid());EXPECT_FALSE(f.at(2.));
}
namespace
{
std::ofstream fresh(const char * name){if(std::filesystem::exists(name)){throw std::runtime_error("refuse existing fit evidence");}std::ofstream o(name);o.exceptions(std::ios::badbit|std::ios::failbit);o<<std::setprecision(17);return o;}
void header(std::ostream & o){o<<"episode,split,scene,seed,tick,origin_time_s,valid,update_status,observation_age_s,legacy_trusted_horizon_s,tau_s,legacy_trusted,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz\n";}
void output(std::ostream & o,const observed_common::Frame & f,const std::vector<observed_prediction_offline::Mean> & points,const char * scene){
 const auto prefix=[&](){o<<f.episode<<",development,"<<scene<<','<<f.seed<<','<<f.tick<<','<<f.origin_time;};
 if(!f.raw_prediction_valid){prefix();o<<",0,"<<f.update_status<<",-1,0,-1,0";for(int j=0;j<19;++j){o<<",0";}o<<'\n';return;}
 for(std::size_t i=0;i<points.size();++i){const auto & m=points[i];prefix();o<<",1,"<<f.update_status<<','<<f.raw_observation_age<<','<<f.legacy_horizon<<','<<m.tau<<','<<f.legacy_trusted[i];for(auto * v:{&m.p,&m.v,&m.a}){for(int j=0;j<3;++j){o<<','<<(*v)[j];}}o<<','<<m.q.w()<<','<<m.q.x()<<','<<m.q.y()<<','<<m.q.z();for(auto * v:{&m.w,&m.alpha}){for(int j=0;j<3;++j){o<<','<<(*v)[j];}}o<<'\n';}
}
}
TEST(CoherentTranslationDevelopment, AllOriginal3005FramesAndUnchangedBaseOrientation)
{
 const auto * path=std::getenv("CONTACT_OBSERVED_EXPORT");const auto * proof=std::getenv("CONTACT_OBSERVED_PROOF");ASSERT_NE(path,nullptr);ASSERT_NE(proof,nullptr);const observed_common::Source source(path,proof);
 auto base=fresh("baseline_predictions.csv"),candidate=fresh("candidate_predictions.csv"),trace=fresh("fit_trace.csv");header(base);header(candidate);trace<<"scene,tick,time,status,accepted,fit_used,count,anchor,c0x,c0y,c0z,c1x,c1y,c1z,c2x,c2y,c2z,seconds,H,scope,through_output_s\n";
 const std::array<const char *,5> names{"static","constant","heave","rollpitch","combined"};int frames=0;
 for(int scene=0;scene<5;++scene){ct::Stream stream(source,scene);for(const auto & raw:source.episode(scene)){
  const auto period_start=std::chrono::steady_clock::now();const auto r=stream.next(raw);const auto & f=r.baseline;ASSERT_EQ(f.raw_prediction_valid,raw.raw_prediction_valid);ASSERT_EQ(f.update_status,raw.update_status);ASSERT_EQ(f.coarse.size(),raw.coarse.size());ASSERT_EQ(r.candidate.size(),f.coarse.size());
  for(std::size_t i=0;i<f.coarse.size();++i){EXPECT_EQ(observed_prediction_offline::difference(f.coarse[i],raw.coarse[i]),0.);EXPECT_EQ(r.candidate[i].q.coeffs(),f.coarse[i].q.coeffs());EXPECT_EQ(r.candidate[i].w,f.coarse[i].w);EXPECT_EQ(r.candidate[i].alpha,f.coarse[i].alpha);}
  output(base,f,f.coarse,names[scene]);output(candidate,f,r.candidate,names[scene]);trace<<scene<<','<<f.tick<<','<<f.origin_time<<','<<f.update_status<<','<<(f.observation.available&&f.update_status>=0&&f.update_status<=2)<<','<<r.fit_used<<','<<stream.fit().count()<<','<<stream.fit().anchor();
  for(int i=0;i<3;++i){for(int j=0;j<3;++j){trace<<','<<stream.fit().coefficients()(i,j);}}trace<<','<<r.seconds<<",0,NOT_CALIBRATED,"<<std::chrono::duration<double>(std::chrono::steady_clock::now()-period_start).count()<<'\n';++frames;
 }}EXPECT_EQ(frames,3005);
}
