// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "journal.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <vector>

namespace aruco_precision_landing_cpp::prediction_journal_offline
{
namespace
{
constexpr char kMagic[]="CPJCB001";
bool trajectory(const Json & value)
{
  if(!value.is_object() || !value.contains("record") || !value["record"].is_string()) {throw std::invalid_argument("journal record object required");}
  const auto & kind=value["record"].get_ref<const std::string &>();
  return kind=="setup" || kind=="frame" || kind=="frame_timing" || kind=="summary";
}
void canonicalize(Json & value,int depth=0)
{
  if(value.is_binary() || value.is_discarded()) {throw std::invalid_argument("non-JSON journal value");}
  if(value.is_number_float() && !std::isfinite(value.get<double>())) {value=nullptr;}
  if(value.is_array() || value.is_object()) {
    if(depth>=64) {throw std::invalid_argument("journal nesting exceeds64");}
    for(auto & child:value) {canonicalize(child,depth+1);}
  }
}
// 先SAX检查再构造DOM，深度/非法类型失败不会递归到无界栈或发布半条记录。
struct Guard:Json::json_sax_t
{
  int depth{0};
  bool null() override {return true;}
  bool boolean(bool) override {return true;}
  bool number_integer(number_integer_t) override {return true;}
  bool number_unsigned(number_unsigned_t) override {return true;}
  bool number_float(number_float_t value,const string_t &) override {return std::isfinite(value);}
  bool string(string_t &) override {return true;}
  bool binary(binary_t &) override {return false;}
  bool start_object(std::size_t) override {return ++depth<=64;}
  bool key(string_t &) override {return true;}
  bool end_object() override {--depth;return true;}
  bool start_array(std::size_t) override {return ++depth<=64;}
  bool end_array() override {--depth;return true;}
  bool parse_error(std::size_t,const std::string &,const nlohmann::detail::exception &) override {return false;}
};
void checked_output(std::ostream & output)
{if(!output) {throw std::runtime_error("journal output failure");}}
Json sparse(const Json & weights)
{
  if(!weights.is_array()||weights.size()>2062) {throw std::invalid_argument("sparse weights shape");}
  Json indices=Json::array(),values=Json::array();
  for(std::size_t k=0;k<weights.size();++k) {const auto & v=weights[k];
    // 只省JSON浮点正零；负零/整数零/null/非法值都保留，不能将原异常抹成安全零。
    if(v.is_number_float()&&v.get<double>()==0.&&!std::signbit(v.get<double>())) {continue;}
    indices.push_back(k);values.push_back(v);
  }
  return {{"encoding","sparse_f64_v1"},{"length",weights.size()},{"indices",indices},{"values",values}};
}
void pack_weights(Json & record)
{
  const auto & kind=record.at("record");if(kind=="upper") {record["weights"]=sparse(record.at("weights"));}
  else if(kind=="group") {for(const auto * name:{"visits","lower_requests"}) {
      auto & visits=record.at(name);if(!visits.is_array()) {throw std::invalid_argument("sparse visits shape");}
      for(auto & visit:visits) {visit["weights"]=sparse(visit.at("weights"));}
  }}
}
}
Writer::Writer(std::ostream & output,bool framed,bool sparse_weights):output_(output),framed_(framed),sparse_weights_(sparse_weights)
{if(sparse_weights_&&!framed_) {throw std::invalid_argument("sparse weights require framed journal");}if(framed_) {output_.write(kMagic,8);checked_output(output_);}}
void Writer::write(Json record,bool flush)
{
  const bool text=trajectory(record);
  if(!framed_) {output_<<record.dump()<<'\n';}
  else {
    if(sparse_weights_) {pack_weights(record);}canonicalize(record);std::string json;std::vector<std::uint8_t> cbor;
    if(text) {json=record.dump();}else {cbor=Json::to_cbor(record);}
    const std::size_t size=text?json.size():cbor.size();
    if(size==0 || size>kMaxPayload) {throw std::invalid_argument("journal payload size outside1..16MiB");}
    std::array<char,5> header{};header[0]=text?1:0;
    for(int k=0;k<4;++k) {header[k+1]=static_cast<char>((size>>(8*k))&255);}
    output_.write(header.data(),header.size());
    output_.write(text?json.data():reinterpret_cast<const char *>(cbor.data()),size);
  }
  if(flush) {output_.flush();}checked_output(output_);
}
void read_magic(std::istream & input)
{
  std::array<char,8> magic{};input.read(magic.data(),magic.size());
  if(input.gcount()!=8 || std::string(magic.data(),magic.size())!=kMagic) {throw std::runtime_error("invalid or truncated journal magic");}
}
bool read_record(std::istream & input,std::string & canonical)
{
  const int tag=input.get();
  if(input.bad()) {throw std::runtime_error("journal input failure");}
  if(tag==std::char_traits<char>::eof()) {if(input.eof()) {return false;}throw std::runtime_error("journal input failure");}
  if(tag!=0 && tag!=1) {throw std::invalid_argument("unknown journal tag");}
  std::array<unsigned char,4> header{};input.read(reinterpret_cast<char *>(header.data()),header.size());
  if(input.gcount()!=4) {throw std::runtime_error("truncated journal header");}
  std::uint32_t size=0;for(int k=0;k<4;++k) {size|=static_cast<std::uint32_t>(header[k])<<(8*k);}
  if(size==0 || size>kMaxPayload) {throw std::invalid_argument("invalid journal payload length");}
  std::string payload(size,'\0');input.read(payload.data(),size);
  if(input.gcount()!=size) {throw std::runtime_error("truncated journal payload");}
  const auto format=tag==0?Json::input_format_t::cbor:Json::input_format_t::json;Guard guard;
  if(!Json::sax_parse(payload.begin(),payload.end(),&guard,format,true)) {throw std::invalid_argument("invalid journal payload or nesting");}
  const Json record=tag==0?Json::from_cbor(payload):Json::parse(payload);
  if(trajectory(record)!=(tag==1)) {throw std::invalid_argument("journal tag and record type differ");}
  std::string result=record.dump();
  if(tag==1 && result!=payload) {throw std::invalid_argument("noncanonical trajectory JSON");}
  canonical.swap(result);return true;
}
}
