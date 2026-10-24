// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transport.hpp"
#include <gtest/gtest.h>
#include <sstream>
#include <limits>
namespace j=aruco_precision_landing_cpp::owned_journal_offline;
using Json=j::Json;
namespace proof=aruco_precision_landing_cpp::prediction_journal_offline;
namespace
{
Json event(Json caps) {return {{"record","event"},{"value",{{"record","cap_event"},{"samples",caps.size()},{"row_caps",caps},{"supports",Json::array()},{"time",1009.65}}}};}
Json roundtrip(const Json & r) {std::ostringstream out;proof::Writer w(out,true);w.write(j::pack(r),true);std::istringstream in(out.str());proof::read_magic(in);std::string restored;if(!proof::read_record(in,restored)) {throw std::runtime_error("missing record");}return j::unpack(Json::parse(restored));}
}
TEST(OwnerJournal,RunsPreserveExactValuesTypeAndNegativeZero)
{
  const auto r=event({1.,1.,0.,-0.,-0.,7,7,7.,std::numeric_limits<double>::denorm_min()});const auto packed=j::pack(r);
  EXPECT_EQ(packed["length"],9);EXPECT_EQ(packed["runs"].size(),6U);EXPECT_EQ(roundtrip(r).dump(),r.dump());
  EXPECT_TRUE(std::signbit(roundtrip(r)["value"]["row_caps"][3].get<double>()));
}
TEST(OwnerJournal,EmptyAndFullArrayRoundTrip)
{
  for(const auto & caps:{Json::array(),Json(std::vector<double>(2048,.125))}) {const auto r=event(caps);EXPECT_EQ(roundtrip(r).dump(),r.dump());}
}
TEST(OwnerJournal,AllControlRecordsStayCanonicalJsonAndFinite)
{
  for(const char * kind:{"owner_boot","owner_frame","owner_query_done","initialization_step","worker_summary","worker_exception"}) {
    const Json r={{"record",kind},{"H_s",0},{"value",-0.}};EXPECT_EQ(j::pack(r)["record"],"frame");EXPECT_EQ(roundtrip(r).dump(),r.dump());
    Json bad=r;bad["value"]=std::numeric_limits<double>::quiet_NaN();EXPECT_THROW(j::pack(bad),std::invalid_argument);
  }
}
TEST(OwnerJournal,AllOtherFieldsAndFailureDiagnosticsRemainOriginalJson)
{
  auto r=event({.3,.3});r["value"]["supports"]={{{"valid",false},{"status",-4},{"dual",{-1.,0.}},{"unused",std::numeric_limits<double>::quiet_NaN()}}};
  EXPECT_EQ(roundtrip(r).dump(),r.dump());const Json raw={{"record","upper_audit"},{"raw",{{"dual",{-.1,.2}},{"valid",false}}}};EXPECT_EQ(roundtrip(raw).dump(),raw.dump());
}
TEST(OwnerJournal,InvalidCapsAndReservedRecordsAreRejected)
{
  for(const auto & caps:{Json({-.1}),Json({nullptr}),Json("bad"),Json(std::vector<double>(2049,1.)),Json({std::numeric_limits<double>::infinity()})}) {EXPECT_THROW(j::pack(event(caps)),std::invalid_argument);}
  EXPECT_THROW(j::pack({{"record","frame"}}),std::invalid_argument);
  EXPECT_THROW(j::pack({{"record","owner_caps_rle"}}),std::invalid_argument);
}
TEST(OwnerJournal,BadRunLengthsTypesAndDuplicateFieldAreRejected)
{
  const auto good=j::pack(event({1.,1.}));
  for(const auto & count:{Json(0),Json(-1),Json(3),Json(1.5),Json(true),Json(std::numeric_limits<std::uint64_t>::max())}) {
    auto bad=good;bad["runs"][0][0]=count;EXPECT_THROW(j::unpack(bad),std::invalid_argument);
  }
  auto bad=good;bad["value"]["value"]["row_caps"]=Json::array();EXPECT_THROW(j::unpack(bad),std::invalid_argument);
  bad=good;bad["runs"]=Json::array();EXPECT_THROW(j::unpack(bad),std::invalid_argument);
  bad=good;bad["length"]=2049;EXPECT_THROW(j::unpack(bad),std::invalid_argument);
}
TEST(OwnerJournal,WrapperShapeAndNonfiniteDecodedControlAreRejected)
{
  EXPECT_THROW(j::unpack({{"record","frame"},{"value",{{"record","event"}}}}),std::invalid_argument);
  const auto good=j::pack(event({1.}));auto bad=good;bad["extra"]=0;EXPECT_THROW(j::unpack(bad),std::invalid_argument);
  bad=j::pack({{"record","owner_frame"},{"H_s",0}});bad["value"]["x"]=std::numeric_limits<double>::infinity();EXPECT_THROW(j::unpack(bad),std::invalid_argument);
}
