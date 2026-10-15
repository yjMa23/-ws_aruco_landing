// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "common_period_recording.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <sstream>

namespace aruco_precision_landing_cpp
{
TEST(CommonControlPeriodRecording, ExplicitOnceRetainsFirstTimestampAndLabels)
{
  ContactCommonPeriodRecord period;std::ostringstream events;
  const auto start=std::chrono::steady_clock::now()-std::chrono::milliseconds(1);
  const double first=period.emit(events,start,1000.,1,2,false,true,true);
  EXPECT_GE(first,.001);const auto original=events.str();
  EXPECT_EQ(period.emit(events,start-std::chrono::seconds(1),1001.,3,4,true,false,true),first);
  EXPECT_EQ(events.str(),original);EXPECT_TRUE(period.recorded);
  EXPECT_NE(original.find("\"time\":1000"),std::string::npos);
  EXPECT_NE(original.find("\"terminal\":1"),std::string::npos);
}

TEST(CommonControlPeriodRecording, DefaultFlagSelectsOriginalOrOnceBehaviour)
{
  ContactCommonPeriodRecord period;std::ostringstream events;const auto start=std::chrono::steady_clock::now();
  period.emit(events,start,1000.,1,2,false,true);
  period.emit(events,start,1000.,1,2,false,true);
  const auto text=events.str();
  EXPECT_EQ(std::count(text.begin(),text.end(),'\n'),kRecordCommonTerminationPeriods?1:2);
}

TEST(CommonControlPeriodRecording, ExpiredPeriodIsRecordedWithoutFiltering)
{
  ContactCommonPeriodRecord period;std::ostringstream events;
  const auto start=std::chrono::steady_clock::now()-std::chrono::milliseconds(60);
  EXPECT_GE(period.emit(events,start,1000.,1,2,false,false,true),.060);
  const auto text=events.str();EXPECT_EQ(std::count(text.begin(),text.end(),'\n'),1);
  EXPECT_NE(text.find("\"terminal\":0"),std::string::npos);
}
}  // namespace aruco_precision_landing_cpp
