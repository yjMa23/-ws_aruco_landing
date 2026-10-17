// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include "../contact_postcapture_offline/contact_postcapture_evaluator.hpp"
#include "frozen_event_clock.hpp"
using namespace aruco_precision_landing_cpp;
TEST(ContactEventDwell, FrozenFirstEventCannotCountTimeBeforeContact)
{
  double old_clock=0.,correct_clock=0.;
  for(const auto & row:frozen_event_clock::frames){
    PostcaptureStep step;step.precontact_duration_s=row[1];step.first_contact=bool(row[2]);step.next.contacted=bool(row[3]);
    const auto available=ContactPostcaptureEvaluator::sampled_contact_duration_s(step,row[0]);ASSERT_TRUE(available);
    old_clock+=row[0];correct_clock+=*available;
  }
  EXPECT_GE(old_clock,.10-1e-12);EXPECT_LT(correct_clock,.10-1e-12);
  EXPECT_NEAR(old_clock-correct_clock,frozen_event_clock::frames[0][1],1e-14);
}
TEST(ContactEventDwell, UntouchedAlreadyTouchedAndRightEdgeEvent)
{
  PostcaptureStep step;step.precontact_duration_s=.001;
  ASSERT_EQ(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001),0.);
  step.next.contacted=true;step.first_contact=true;
  ASSERT_EQ(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001),0.);
  step.first_contact=false;step.precontact_duration_s=0.;
  ASSERT_EQ(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001),.001);
}
TEST(ContactEventDwell, InvalidTimeFailureAndContradictoryFlagsAreRejected)
{
  PostcaptureStep step;step.next.contacted=true;
  for(double dt:{0.,-.001,.0051,std::nan("")}){EXPECT_FALSE(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,dt));}
  for(double pre:{-.001,.002,std::nan("")}){step.precontact_duration_s=pre;EXPECT_FALSE(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001));}
  step.precontact_duration_s=0.;step.failure="INVALID_INPUT";EXPECT_FALSE(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001));
  step.failure.clear();step.next.contacted=false;step.first_contact=true;EXPECT_FALSE(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001));
  step.first_contact=false;EXPECT_FALSE(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001));
  step.next.contacted=true;step.precontact_duration_s=.0005;EXPECT_FALSE(ContactPostcaptureEvaluator::sampled_contact_duration_s(step,.001));
}
TEST(ContactEventDwell, CompleteOriginalActualClockSequence)
{
  const char * input_path=std::getenv("CONTACT_CLOCK_INPUT"),* output_path=std::getenv("CONTACT_CLOCK_OUTPUT");ASSERT_NE(input_path,nullptr);ASSERT_NE(output_path,nullptr);
  std::ifstream input(input_path);std::ofstream output(output_path);output<<std::setprecision(17)<<"a,b,postcontact_seconds,quiet,old_dwell,new_dwell\n";
  double a,b,pre,old=0.,correct=0.,longest=0.;int first,touched,quiet,count=0;
  while(input>>a>>b>>pre>>first>>touched>>quiet){
    PostcaptureStep step;step.precontact_duration_s=pre;step.first_contact=bool(first);step.next.contacted=bool(touched);
    const auto duration=ContactPostcaptureEvaluator::sampled_contact_duration_s(step,b-a);ASSERT_TRUE(duration);
    old=quiet?old+(b-a):0.;correct=quiet?correct+*duration:0.;longest=std::max(longest,correct);
    output<<a<<','<<b<<','<<*duration<<','<<quiet<<','<<old<<','<<correct<<'\n';++count;
  }
  EXPECT_TRUE(input.eof());EXPECT_EQ(count,15550);EXPECT_NEAR(longest,.082,1e-12);EXPECT_LT(longest,.10-1e-12);output.close();EXPECT_TRUE(output.good());
}
