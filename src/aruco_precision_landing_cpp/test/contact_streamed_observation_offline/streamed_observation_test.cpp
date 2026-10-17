// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <fstream>
#include <iomanip>
#include "streamed_observation.hpp"
using namespace aruco_precision_landing_cpp;
namespace
{
const observed_common::Source & source()
{
  const auto * path=std::getenv("CONTACT_OBSERVED_EXPORT");
  const auto * proof=std::getenv("CONTACT_OBSERVED_PROOF");
  if (!path || !proof) {throw std::runtime_error("authenticated source environment missing");}
  static const observed_common::Source result(path,proof);return result;
}
void compare(const observed_common::Frame & f,const observed_common::Frame & old)
{
  ASSERT_EQ(f.raw_prediction_valid,old.raw_prediction_valid);ASSERT_EQ(f.update_status,old.update_status);
  EXPECT_EQ(f.raw_observation_age,old.raw_observation_age);EXPECT_EQ(f.legacy_horizon,old.legacy_horizon);
  EXPECT_EQ(f.accepted_since_initialization,old.accepted_since_initialization);
  EXPECT_EQ(f.quality_observation_age,old.quality_observation_age);EXPECT_EQ(f.current_visual_fresh,old.current_visual_fresh);
  EXPECT_EQ(f.supported,old.supported);EXPECT_EQ(f.continuous_accepted,old.continuous_accepted);
  EXPECT_EQ(f.trusted_horizon,old.trusted_horizon);EXPECT_EQ(f.status,old.status);
  EXPECT_EQ(f.packet_observation_time,old.packet_observation_time);
  ASSERT_EQ(f.coarse.size(),old.coarse.size());ASSERT_EQ(f.dense.size(),old.dense.size());
  EXPECT_EQ(f.legacy_trusted,old.legacy_trusted);
  for (std::size_t j=0;j<f.coarse.size();++j)
  {EXPECT_EQ(observed_prediction_offline::difference(f.coarse[j],old.coarse[j]),0.);}
  for (std::size_t j=0;j<f.dense.size();++j) {
    EXPECT_EQ(observed_prediction_offline::difference(f.dense[j].mean,old.dense[j].mean),0.);
    const auto & a=f.dense[j].error;const auto & b=old.dense[j].error;
    EXPECT_EQ(a.p,b.p);EXPECT_EQ(a.v,b.v);EXPECT_EQ(a.r,b.r);EXPECT_EQ(a.w,b.w);
  }
  for (std::size_t j=0;j<20;++j) {
    EXPECT_EQ(f.endpoints[j].tau,old.endpoints[j].tau);EXPECT_EQ(f.endpoints[j].position_radius,old.endpoints[j].position_radius);
    EXPECT_EQ(f.endpoints[j].reason,old.endpoints[j].reason);
  }
}
TEST(StreamedObservation, All3005RawFramesRebuildAllOriginalMeansBallsAndFailures)
{
  ASSERT_FALSE(std::filesystem::exists("stream_predictions.csv"));std::ofstream out("stream_predictions.csv");
  out.exceptions(std::ios::failbit|std::ios::badbit);out << std::setprecision(17);
  out << "episode,split,scene,seed,tick,origin_time_s,valid,update_status,observation_age_s,legacy_trusted_horizon_s,tau_s,legacy_trusted,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz\n";
  const std::array<const char *,5> names{"static","constant","heave","rollpitch","combined"};
  for (int scene=0;scene<5;++scene) {
    streamed_observation::Stream stream(source(),scene);
    for (const auto & raw:source().episode(scene)) {
      const auto f=stream.next(raw);compare(f,raw);ASSERT_FALSE(HasFatalFailure());
      const auto prefix=[&](){out << f.episode << ",development," << names[scene] << ',' << f.seed << ',' << f.tick << ',' << f.origin_time;};
      if (!f.raw_prediction_valid) {
        prefix();out << ",0," << f.update_status << ",-1,0,-1,0";
        for (int j=0;j<19;++j) {out << ",0";}out << '\n';continue;
      }
      for (std::size_t k=0;k<f.coarse.size();++k) {
        const auto & m=f.coarse[k];prefix();out << ",1," << f.update_status << ',' << f.raw_observation_age << ',' << f.legacy_horizon << ',' << m.tau << ',' << f.legacy_trusted[k];
        for (const auto * v:{&m.p,&m.v,&m.a}) {for(int j=0;j<3;++j){out << ',' << (*v)[j];}}
        out << ',' << m.q.w() << ',' << m.q.x() << ',' << m.q.y() << ',' << m.q.z();
        for (const auto * v:{&m.w,&m.alpha}) {for(int j=0;j<3;++j){out << ',' << (*v)[j];}}out << '\n';
      }
    }
  }
}
TEST(StreamedObservation, OldForecastMetadataCannotInfluenceRawReconstruction)
{
  streamed_observation::Stream stream(source(),0);
  for (const auto & old:source().episode(0)) {
    auto poisoned=old;poisoned.coarse.clear();poisoned.dense.clear();poisoned.status="POISON";
    poisoned.raw_prediction_valid=false;poisoned.trusted_horizon=100.;poisoned.supported=false;
    poisoned.update_status=5;poisoned.raw_observation_age=-9.;poisoned.endpoints={};
    const auto f=stream.next(poisoned);compare(f,old);ASSERT_FALSE(HasFatalFailure());
  }
}
TEST(StreamedObservation, ClockAndIdentityRejectionsDoNotAdvanceEstimator)
{
  streamed_observation::Stream stream(source(),0);const auto & rows=source().episode(0);
  compare(stream.next(rows[0]),rows[0]);EXPECT_THROW(stream.next(rows[0]),std::runtime_error);
  auto bad=rows[1];++bad.epoch;EXPECT_THROW(stream.next(bad),std::runtime_error);
  bad=rows[1];bad.origin_time=std::nextafter(bad.origin_time,INFINITY);EXPECT_THROW(stream.next(bad),std::runtime_error);
  compare(stream.next(rows[1]),rows[1]);
}
}  // namespace
