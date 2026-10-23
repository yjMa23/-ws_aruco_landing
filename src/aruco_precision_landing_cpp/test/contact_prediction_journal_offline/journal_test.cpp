// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "journal.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
namespace j=aruco_precision_landing_cpp::prediction_journal_offline;
using Json=j::Json;
std::string wire(const Json & value)
{std::ostringstream out;j::Writer writer(out,true);writer.write(value,true);return out.str();}
std::string packet(unsigned char tag,const std::string & payload,std::uint32_t length=0)
{
  std::string out="CPJCB001";out.push_back(tag);const auto n=length?length:static_cast<std::uint32_t>(payload.size());
  for(int k=0;k<4;++k) {out.push_back(static_cast<char>((n>>(8*k))&255));}return out+payload;
}
std::string cbor(const Json & value)
{const auto bytes=Json::to_cbor(value);return {bytes.begin(),bytes.end()};}
std::string decoded(const std::string & input)
{
  std::istringstream in(input);j::read_magic(in);std::string result="unchanged";
  if(!j::read_record(in,result)) {throw std::runtime_error("missing test record");}return result;
}
TEST(PredictionJournal,ExactScalarNestedAndNegativeZeroRoundTrip)
{
  const Json value={{"record","support_failure"},{"H_s",0},{"status",-1},{"null",nullptr},{"bool",true},
    {"signed_min",std::numeric_limits<std::int64_t>::min()},{"unsigned_max",std::numeric_limits<std::uint64_t>::max()},
    {"zero",-0.0},{"small",std::numeric_limits<double>::denorm_min()},{"large",std::numeric_limits<double>::max()},
    {"unicode","甲板\n\""},{"array",Json::array({1.,Json::object(),Json::array()})}};
  EXPECT_EQ(decoded(wire(value)),value.dump());EXPECT_TRUE(std::signbit(Json::parse(decoded(wire(value)))["zero"].get<double>()));
  EXPECT_EQ(wire(Json::parse(decoded(wire(value)))),wire(value));
}
TEST(PredictionJournal,NonfiniteKeepsOriginalJsonNullSemantics)
{
  const Json value={{"record","phase_event"},{"bad",Json::array({std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()})}};
  EXPECT_EQ(decoded(wire(value)),value.dump());EXPECT_TRUE(Json::parse(decoded(wire(value)))["bad"][0].is_null());
}
TEST(PredictionJournal,DefaultJsonAndTrajectoryPayloadRemainLiteral)
{
  for(const auto & kind:{"setup","frame","frame_timing","summary"}) {
    const Json value={{"record",kind},{"origin",1009.65},{"H_s",0},{"empty",Json::array()}};
    std::ostringstream out;j::Writer writer(out,false);writer.write(value,true);EXPECT_EQ(out.str(),value.dump()+"\n");
    const auto binary=wire(value);EXPECT_EQ(binary[8],1);EXPECT_EQ(binary.substr(13),value.dump());EXPECT_EQ(decoded(binary),value.dump());
  }
  EXPECT_EQ(wire({{"record","rhs_event"}})[8],0);
}
TEST(PredictionJournal,AllRecordsRemainInOrderAndCleanEofChangesNothing)
{
  std::ostringstream out;j::Writer writer(out,true);const std::vector<Json> records={{{"record","setup"}},{{"record","cap_event"},{"b",.123}},{{"record","frame"}},{{"record","summary"}}};
  for(const auto & value:records) {writer.write(value);}
  std::istringstream in(out.str());j::read_magic(in);std::string value;
  for(const auto & expected:records) {ASSERT_TRUE(j::read_record(in,value));EXPECT_EQ(value,expected.dump());}
  const auto old=value;EXPECT_FALSE(j::read_record(in,value));EXPECT_EQ(value,old);
  std::istringstream empty("CPJCB001");j::read_magic(empty);EXPECT_FALSE(j::read_record(empty,value));EXPECT_EQ(value,old);
}
TEST(PredictionJournal,RejectsMagicTagsLengthsAndTruncation)
{
  for(const auto & bad:{std::string(),std::string("CPJCB00"),std::string("WRONG001")}) {
    std::istringstream in(bad);EXPECT_THROW(j::read_magic(in),std::exception);
  }
  const std::string valid=wire({{"record","rhs_event"},{"x",.125}});
  for(std::size_t cut=9;cut<valid.size();++cut) {EXPECT_THROW(decoded(valid.substr(0,cut)),std::exception);}
  EXPECT_THROW(decoded(packet(2,"x")),std::exception);
  EXPECT_THROW(decoded(std::string("CPJCB001\0\0\0\0\0",13)),std::exception);
  EXPECT_THROW(decoded(packet(0,"",j::kMaxPayload+1)),std::exception);
}
TEST(PredictionJournal,RejectsWrongTagInvalidEncodingsAndNonJsonValues)
{
  EXPECT_THROW(decoded(packet(0,std::string(1,'\xff'))),std::exception);
  EXPECT_THROW(decoded(packet(1,"{oops")),std::exception);
  EXPECT_THROW(decoded(packet(1,"[]")),std::exception);
  EXPECT_THROW(decoded(packet(1,Json{{"record","rhs_event"}}.dump())),std::exception);
  EXPECT_THROW(decoded(packet(0,cbor({{"record","frame"}}))),std::exception);
  EXPECT_THROW(decoded(packet(1," {\"record\":\"frame\"}")),std::exception);
  EXPECT_THROW(decoded(packet(0,cbor({{"record","proof"},{"bytes",Json::binary({1,2})}}))),std::exception);
  EXPECT_THROW(decoded(packet(0,cbor({{"record","proof"},{"n",std::numeric_limits<double>::infinity()}}))),std::exception);
  EXPECT_THROW(decoded(packet(0,cbor({{"record","proof"}})+std::string(1,'\0'))),std::exception);
}
TEST(PredictionJournal,RejectsMalformedRecordAndRetainsLastCompleteOutput)
{
  std::ostringstream out;j::Writer writer(out,true);
  EXPECT_THROW(writer.write(Json::array()),std::exception);
  EXPECT_THROW(writer.write({{"record",false}}),std::exception);
  EXPECT_THROW(writer.write({{"record","proof"},{"binary",Json::binary({0})}}),std::exception);
  EXPECT_EQ(out.str(),"CPJCB001");
  std::istringstream in(wire({{"record","proof"}})+packet(2,"x"));j::read_magic(in);std::string previous;
  ASSERT_TRUE(j::read_record(in,previous));const auto saved=previous;
  EXPECT_THROW(j::read_record(in,previous),std::exception);
  EXPECT_EQ(previous,saved);
}
TEST(PredictionJournal,BoundsDepthBeforeDomConstruction)
{
  Json nested=0;for(int k=0;k<63;++k) {nested=Json::array({nested});}
  Json value={{"record","proof"},{"nested",nested}};EXPECT_EQ(decoded(wire(value)),value.dump());
  value["nested"]=Json::array({nested});EXPECT_THROW(wire(value),std::exception);
  EXPECT_THROW(decoded(packet(0,std::string(10000,'\x81')+std::string(1,'\0'))),std::exception);
  EXPECT_THROW(decoded(packet(1,std::string(10000,'[')+"0"+std::string(10000,']'))),std::exception);
}
TEST(PredictionJournal,ExactPayloadCapAndOneByteOverflow)
{
  std::string blob(j::kMaxPayload-128,'a');Json value={{"record","proof"},{"blob",blob}};
  blob.resize(blob.size()+j::kMaxPayload-Json::to_cbor(value).size(),'a');value["blob"]=blob;ASSERT_EQ(Json::to_cbor(value).size(),j::kMaxPayload);
  const auto bytes=wire(value);EXPECT_EQ(bytes.size(),8+5+j::kMaxPayload);EXPECT_EQ(decoded(bytes),value.dump());
  value["blob"]=blob+"a";EXPECT_THROW(wire(value),std::exception);
}
TEST(PredictionJournal,FiniteBinary64CorpusSurvivesBothConversions)
{
  std::uint64_t state=123456789;Json values=Json::array();
  for(int k=0;k<200;++k) {state=state*6364136223846793005ULL+1442695040888963407ULL;auto bits=state;if((bits&0x7ff0000000000000ULL)==0x7ff0000000000000ULL) {bits^=0x0010000000000000ULL;}
    double value;std::memcpy(&value,&bits,sizeof(value));ASSERT_TRUE(std::isfinite(value));values.push_back(value);}
  const Json value={{"record","proof"},{"values",values}};EXPECT_EQ(decoded(wire(value)),value.dump());EXPECT_EQ(wire(Json::parse(decoded(wire(value)))),wire(value));
}
TEST(PredictionJournal,IoFailureIsExplicit)
{
  std::ostringstream bad;bad.setstate(std::ios::badbit);
  EXPECT_THROW(j::Writer(bad,true),std::exception);
  j::Writer writer(bad,false);EXPECT_THROW(writer.write({{"record","frame"}}),std::exception);
  std::istringstream input;input.setstate(std::ios::badbit);std::string value="saved";
  EXPECT_THROW(j::read_record(input,value),std::exception);
  EXPECT_EQ(value,"saved");
}
