// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>
#include <thread>
#include <vector>
#include "precision_array_writer.hpp"
#include "thread_cost.hpp"
#include "frozen_format_values.hpp"
namespace aruco_precision_landing_cpp::actual_period_recording
{
namespace
{
template<class V>void original(std::ostream & out,const V & v)
{out<<'[';for(std::size_t j=0;j<v.size();++j){if(j){out<<',';}out<<v[j];}out<<']';}
template<class V>void same(const V & v)
{
  std::ostringstream expected,actual;expected<<std::setprecision(17);actual<<std::setprecision(17);original(expected,v);
  ASSERT_TRUE(write_precision17_array(actual,v));EXPECT_EQ(actual.str(),expected.str());
}
class Comma : public std::numpunct<char>{char do_decimal_point()const override{return ',';}};
class NoWrite : public std::streambuf{std::streamsize xsputn(const char *,std::streamsize)override{return 0;}int_type overflow(int_type)override{return traits_type::eof();}};
}
TEST(PrecisionArrayRecording, OriginalThreeFailedPeriodsWireBytes)
{same(frozen_format_values());}
TEST(PrecisionArrayRecording, IeeeBoundariesAndSignedZero)
{
  same(std::vector<double>{0.,-0.,std::numeric_limits<double>::denorm_min(),-std::numeric_limits<double>::denorm_min(),
    std::numeric_limits<double>::min(),std::numeric_limits<double>::lowest(),std::numeric_limits<double>::max(),
    .0001,std::nextafter(.0001,0.),1e16,1e17,std::nextafter(1.,0.),std::nextafter(1.,2.)});
}
TEST(PrecisionArrayRecording, OneHundredThousandFiniteBitPatterns)
{
  std::mt19937_64 random(840991);std::vector<double> v;v.reserve(100000);
  while(v.size()<100000){auto bits=random();double x;std::memcpy(&x,&bits,sizeof(x));if(std::isfinite(x)){v.push_back(x);}}
  same(v);
}
TEST(PrecisionArrayRecording, FloatPromotionEmptyAndChunkBoundaries)
{same(std::vector<float>{.1f,-0.f,std::numeric_limits<float>::denorm_min(),std::numeric_limits<float>::max()});same(std::vector<double>{});same(std::vector<double>(2000,.12345678912345678));}
TEST(PrecisionArrayRecording, IncompatibleFlagsFallBackBeforeAnyWrite)
{
  const std::vector<double> v{.1,-0.,1e18};
  for(int mode=0;mode<9;++mode){std::ostringstream out,tied;out<<std::setprecision(17);
    if(mode==0){out<<std::fixed;}else if(mode==1){out<<std::scientific;}else if(mode==2){out<<std::hexfloat;}
    else if(mode==3){out<<std::showpoint;}else if(mode==4){out<<std::showpos;}else if(mode==5){out<<std::uppercase;}
    else if(mode==6){out<<std::unitbuf;}else if(mode==7){out.width(10);}else{out.tie(&tied);}
    EXPECT_FALSE(write_precision17_array(out,v));EXPECT_TRUE(out.str().empty());
  }
}
TEST(PrecisionArrayRecording, LocalePrecisionIntegersAndNonfiniteFallBack)
{
  std::ostringstream out;const std::vector<double> v{.1};EXPECT_FALSE(write_precision17_array(out,v));EXPECT_TRUE(out.str().empty());out<<std::setprecision(17);
  EXPECT_FALSE(write_precision17_array(out,std::vector<int>{1,2}));EXPECT_TRUE(out.str().empty());
  for(double x:{INFINITY,-INFINITY,NAN}){EXPECT_FALSE(write_precision17_array(out,std::vector<double>{1.,x}));EXPECT_TRUE(out.str().empty());}
  out.imbue(std::locale(std::locale::classic(),new Comma));EXPECT_FALSE(write_precision17_array(out,v));EXPECT_TRUE(out.str().empty());
}
TEST(PrecisionArrayRecording, NondefaultRoundingFallsBack)
{
  const int previous=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);std::ostringstream out;out<<std::setprecision(17);
  EXPECT_FALSE(write_precision17_array(out,std::vector<double>{.1}));EXPECT_TRUE(out.str().empty());EXPECT_EQ(std::fesetround(previous),0);
}
TEST(PrecisionArrayRecording, StreamErrorsStillPropagate)
{
  NoWrite buffer;std::ostream out(&buffer);out<<std::setprecision(17);out.exceptions(std::ios::badbit|std::ios::failbit);
  EXPECT_THROW(write_precision17_array(out,std::vector<double>{1.,2.}),std::ios_base::failure);
}
TEST(PrecisionArrayRecording, OriginalFiniteCorpusFormattingCost)
{
  const auto values=frozen_format_values();std::ofstream out("formatter_cost.csv");out<<std::setprecision(17)<<"repeat,original_s,batch_s,bytes\n";
  for(int repeat=0;repeat<5;++repeat){std::ostringstream before,after;before<<std::setprecision(17);after<<std::setprecision(17);
    const auto a=std::chrono::steady_clock::now();original(before,values);const auto b=std::chrono::steady_clock::now();ASSERT_TRUE(write_precision17_array(after,values));const auto c=std::chrono::steady_clock::now();
    EXPECT_EQ(before.str(),after.str());out<<repeat<<','<<std::chrono::duration<double>(b-a).count()<<','<<std::chrono::duration<double>(c-b).count()<<','<<after.str().size()<<'\n';
  }
}
TEST(ActualThreadCost, ReadsRealMonotoneThreadCounters)
{
  const auto a=sample_thread_cost();const auto wall=std::chrono::steady_clock::now();std::this_thread::sleep_for(std::chrono::milliseconds(2));const auto b=sample_thread_cost();
  EXPECT_GE(b.cpu_ns,a.cpu_ns);EXPECT_GE(b.voluntary,a.voluntary);EXPECT_GE(b.involuntary,a.involuntary);EXPECT_GE(b.minor_faults,a.minor_faults);EXPECT_GE(b.major_faults,a.major_faults);
  EXPECT_GE(std::chrono::duration<double>(std::chrono::steady_clock::now()-wall).count(),.002);
}
}  // namespace aruco_precision_landing_cpp::actual_period_recording
