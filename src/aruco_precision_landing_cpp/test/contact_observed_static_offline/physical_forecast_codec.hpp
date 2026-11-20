// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTACT_OBSERVED_STATIC_OFFLINE__PHYSICAL_FORECAST_CODEC_HPP_
#define CONTACT_OBSERVED_STATIC_OFFLINE__PHYSICAL_FORECAST_CODEC_HPP_
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cstdint>
#include <set>
#include <stdexcept>
#include <string>
namespace aruco_precision_landing_cpp::observed_static_offline
{
namespace physical_forecast_codec_detail
{
inline constexpr std::array<const char *,9> query_fields{
  "derivative","diagnostic","linear_upper","query_pad","rows","sign","tau","upper","weights"};
inline constexpr std::array<const char *,9> diagnostic_fields{
  "backend_attempted","cached","native","pivots","purification","reported_upper","stop","total_s","used_fallback"};
inline constexpr std::array<const char *,13> raw_fields{
  "axis","bin_count","index","key","model_id","observed","original_rows","queries","record","revision","rows","samples","schema"};
inline constexpr std::array<const char *,4> envelope_fields{"tick","episode","frame_id","axis_generation"};
template<std::size_t N> inline bool known(const std::array<const char *,N> & fields,const std::string & key)
{return std::any_of(fields.begin(),fields.end(),[&key](const char * value){return key==value;});}
inline void need(bool condition,const char * reason)
{if(!condition){throw std::invalid_argument(reason);}}
}
/**
 * @brief 仅将physical_bin的重复字段名列式编码，证书、诊断和binary64节点逐值保持。
 * @param record 原physical_forecast_v1记录，允许已经加入原Source envelope；其他record原样返回。
 * @return physical_bin_columns_v1记录，或未改变的其他记录；不产生数学/资格判定。
 * @throws std::invalid_argument 原bin/query/diagnostic键域、结构或schema不符合当前严格格式。
 * @note 输入按值传递，无IO或外部状态副作用；不得在已有encoding上再次pack。
 */
inline nlohmann::json pack_physical_record(nlohmann::json record)
{
  namespace c=physical_forecast_codec_detail;using Json=nlohmann::json;
  if(!record.is_object()||!record.contains("record")||record.at("record")!="physical_bin"){return record;}
  for(const auto & item:record.items()){
    c::need(c::known(c::raw_fields,item.key())||c::known(c::envelope_fields,item.key()),"PHYSICAL_CODEC_UNKNOWN_TOP_KEY");
  }
  for(const auto * key:c::raw_fields){c::need(record.contains(key),"PHYSICAL_CODEC_MISSING_TOP_KEY");}
  c::need(record.at("schema")=="physical_forecast_v1"&&record.at("queries").is_array(),"PHYSICAL_CODEC_SCHEMA_OR_QUERIES");
  std::set<std::string> diagnostic_names;
  for(const auto & query:record.at("queries")){
    c::need(query.is_object()&&query.size()==c::query_fields.size(),"PHYSICAL_CODEC_QUERY_FIELDS");
    for(const auto * key:c::query_fields){c::need(query.contains(key),"PHYSICAL_CODEC_QUERY_FIELDS");}
    c::need(query.at("diagnostic").is_object(),"PHYSICAL_CODEC_DIAGNOSTIC_OBJECT");
    for(const auto & item:query.at("diagnostic").items()){
      c::need(c::known(c::diagnostic_fields,item.key()),"PHYSICAL_CODEC_UNKNOWN_DIAGNOSTIC_KEY");diagnostic_names.insert(item.key());
    }
  }
  Json names=Json::array(),fields=Json::array(),rows=Json::array();
  for(const auto & name:diagnostic_names){names.push_back(name);}for(const auto * name:c::query_fields){fields.push_back(name);}
  for(auto & query:record.at("queries")){
    Json values=Json::array();std::uint64_t mask=0;std::size_t index=0;auto & diagnostic=query.at("diagnostic");
    // mask只编码键的存在性；显式null作为原节点存入values，不能等同于缺失。
    for(const auto & name:diagnostic_names){if(diagnostic.contains(name)){mask|=std::uint64_t{1}<<index;values.push_back(std::move(diagnostic.at(name)));}++index;}
    Json row=Json::array();for(const auto * name:c::query_fields){
      if(std::string(name)=="diagnostic"){row.push_back(Json::array({mask,std::move(values)}));}
      else{row.push_back(std::move(query.at(name)));}
    }rows.push_back(std::move(row));
  }
  record["queries"]=std::move(rows);record["encoding"]="physical_bin_columns_v1";
  record["query_fields"]=std::move(fields);record["diagnostic_fields"]=std::move(names);return record;
}
}
#endif
