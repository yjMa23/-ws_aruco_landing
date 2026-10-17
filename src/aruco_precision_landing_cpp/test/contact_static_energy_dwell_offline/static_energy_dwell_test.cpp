// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include "static_energy_dwell.hpp"
#include "frozen_energy_dwell.hpp"
namespace aruco_precision_landing_cpp::static_energy_dwell
{
namespace
{
Input original(){return all_frozen_cases().front().input;}
}
TEST(FrozenStaticEnergyDwell, OriginalFinal101Steps)
{
  ASSERT_FALSE(std::filesystem::exists("certificates.jsonl"));ASSERT_FALSE(std::filesystem::exists("certificate_timing.csv"));
  std::ofstream file("certificates.jsonl"),timing("certificate_timing.csv");timing<<std::setprecision(17)<<"name,certificate_s,through_output_s\n";
  for(const auto & c:all_frozen_cases()){
    const auto start=std::chrono::steady_clock::now();const auto e=certify(c.input);const auto computed=std::chrono::steady_clock::now();
    write_evidence(file,c.name,e);write_evidence(std::cout,c.name,e);const auto recorded=std::chrono::steady_clock::now();
    timing<<c.name<<','<<std::chrono::duration<double>(computed-start).count()<<','<<std::chrono::duration<double>(recorded-start).count()<<'\n';
    if(c.expected>=0){EXPECT_EQ(e.qualified,c.expected!=0)<<c.name<<":"<<e.reason;}
  }
  file.close();timing.close();ASSERT_TRUE(file);ASSERT_TRUE(timing);
}
TEST(StaticEnergyDwell, RejectsInvalidStateAndBudget)
{
  for(int fault=0;fault<7;++fault){auto x=original();
    if(fault==0){x.state[0]=NAN;}else if(fault==1){x.state_radius=0.;}else if(fault==2){x.state_radius=1e-9;}
    else if(fault==3){x.time_radius=0.;}else if(fault==4){x.end=NAN;}else if(fault==5){x.capture=-1.;}else{x.state_radius=INFINITY;}
    EXPECT_FALSE(certify(x).qualified)<<fault;
  }
}
TEST(StaticEnergyDwell, UnsupportedModelMotionAndControlRejected)
{
  for(int fault=0;fault<12;++fault){auto x=original();
    if(fault==0){x.motion_mode=2;}else if(fault==1){x.physical[5]=.001;}else if(fault==2){x.physical[19]+=.001;}
    else if(fault==3){x.physical[0]=0.;}else if(fault==4){x.contact[0]=-1.;}else if(fault==5){x.contact[1]=-1.;}
    else if(fault==6){x.contact[2]=-.1;}else if(fault==7){x.contact[3]=0.;}else if(fault==8){x.contact[4]=0.;}
    else if(fault==9){x.holds[0].control[1]=1e-300;}else if(fault==10){x.holds[0].control[0]=0.;}else{x.holds[0].control[0]=31.;}
    EXPECT_FALSE(certify(x).qualified)<<fault;
  }
}
TEST(StaticEnergyDwell, ExactCoverageAndContinuousDurationRequired)
{
  for(int fault=0;fault<5;++fault){auto x=original();
    if(fault==0){x.holds.clear();}else if(fault==1){x.holds.front().begin+=1e-6;}else if(fault==2){x.holds.back().end-=1e-6;}
    else if(fault==3){x.begin=x.end-.099;x.holds={{x.begin,x.end,x.holds.back().control}};}else{x.end-=.05;x.holds.back().end=x.end;}
    EXPECT_FALSE(certify(x).qualified)<<fault;
  }
}
TEST(StaticEnergyDwell, UnsafeStateOrForceCannotBecomeContinuousCertificate)
{
  for(int fault=0;fault<9;++fault){auto x=original();
    if(fault==0){x.state[2]-=.01;}else if(fault==1){x.state[5]=.02;}else if(fault==2){x.state[10]=.3;}
    else if(fault==3){x.state[0]=3.;}else if(fault==4){x.state[6]=-1.;}else if(fault==5){x.state[6]=x.state[7]=x.state[8]=x.state[9]=0.;}
    else if(fault==6){x.state_radius=.001;}else if(fault==7){for(auto & h:x.holds){h.control[0]=x.physical[0]*x.physical[1]+.1;}}else{x.contacted=false;}
    EXPECT_FALSE(certify(x).qualified)<<fault;
  }
}
TEST(StaticEnergyDwell, NondefaultRoundingModeCannotQualify)
{
  const int previous=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  const auto result=certify(original());EXPECT_FALSE(result.qualified);EXPECT_EQ(result.reason,"UNSUPPORTED_ROUNDING_MODE");EXPECT_EQ(std::fesetround(previous),0);
}
TEST(StaticEnergyDwell, SameFrozenPacketIsDeterministic)
{
  std::ostringstream a,b;write_evidence(a,"same",certify(original()));write_evidence(b,"same",certify(original()));EXPECT_EQ(a.str(),b.str());
}
}  // namespace aruco_precision_landing_cpp::static_energy_dwell
