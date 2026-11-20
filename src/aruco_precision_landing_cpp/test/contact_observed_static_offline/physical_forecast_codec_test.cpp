#include "physical_forecast_codec.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
namespace s=aruco_precision_landing_cpp::observed_static_offline;
using Json=nlohmann::json;
static Json raw()
{
  Json query={{"derivative",0},{"diagnostic",{{"cached",true},{"purification",nullptr}}},{"linear_upper",-0.0},
    {"query_pad",std::nextafter(1.,2.)},{"rows",{0,3}},{"sign",-1},{"tau",.5},{"upper",1.},{"weights",{1.,std::numeric_limits<double>::denorm_min()}}};
  return {{"record","physical_bin"},{"schema","physical_forecast_v1"},{"axis",2},{"bin_count",32},{"index",0},{"key",{0,2,0,1}},
    {"model_id",1},{"observed",1028.},{"original_rows",606},{"revision",9},{"rows",1444},{"samples",419},{"queries",{query}},
    {"tick",560},{"episode",0},{"frame_id",560},{"axis_generation",0}};
}
TEST(PhysicalForecastCodec,PreservesOtherRecordsAndAllEnvelope)
{
  Json other={{"record","source_frame_end"},{"scope","unchanged"},{"value",-0.0}};
  auto got=s::pack_physical_record(other);EXPECT_EQ(got,other);EXPECT_TRUE(std::signbit(got["value"].get<double>()));
  auto original=raw();auto packed=s::pack_physical_record(original);EXPECT_EQ(packed["encoding"],"physical_bin_columns_v1");
  for(const auto * name:{"tick","episode","frame_id","axis_generation","schema","key"})EXPECT_EQ(packed[name],original[name]);
  EXPECT_TRUE(original["queries"][0].is_object());EXPECT_TRUE(packed["queries"][0].is_array());
}
TEST(PhysicalForecastCodec,MissingAndNullDiagnosticsAreDistinct)
{
  auto value=raw();value["queries"][0]["diagnostic"]=Json::object();auto q=value["queries"][0];q["diagnostic"]={{"native",nullptr}};value["queries"].push_back(q);
  auto got=s::pack_physical_record(value);EXPECT_EQ(got["diagnostic_fields"],Json::array({"native"}));
  EXPECT_EQ(got["queries"][0][1],Json::array({0,Json::array()}));EXPECT_EQ(got["queries"][1][1],Json::array({1,Json::array({nullptr})}));
}
TEST(PhysicalForecastCodec,FloatBitsAndOpaqueNestedFailureAreUntouched)
{
  auto value=raw();value["queries"][0]["diagnostic"]["native"]={{"raw_failure_dual",{-0.0,1.25}},{"unknown_nested_future_value",{true,nullptr,3}}};
  auto got=s::pack_physical_record(value);EXPECT_TRUE(std::signbit(got["queries"][0][2].get<double>()));
  EXPECT_EQ(got["queries"][0][3].get<double>(),std::nextafter(1.,2.));EXPECT_EQ(got["queries"][0][8][1].get<double>(),std::numeric_limits<double>::denorm_min());
  EXPECT_EQ(got["diagnostic_fields"],Json::array({"cached","native","purification"}));EXPECT_EQ(got["queries"][0][1][1][1],value["queries"][0]["diagnostic"]["native"]);
}
TEST(PhysicalForecastCodec,RejectsUnknownMissingOrAlreadyPackedFields)
{
  for(int mode=0;mode<7;++mode){auto value=raw();
    if(mode==0)value["unknown"]=0;else if(mode==1)value["queries"][0]["unknown"]=0;else if(mode==2)value["queries"][0].erase("tau");
    else if(mode==3)value["queries"][0]["diagnostic"]["unknown"]=0;else if(mode==4)value["queries"][0]["diagnostic"]=nullptr;
    else if(mode==5)value["schema"]="physical_forecast_v2";else value["encoding"]="physical_bin_columns_v1";
    EXPECT_THROW(s::pack_physical_record(value),std::invalid_argument);
  }
}
