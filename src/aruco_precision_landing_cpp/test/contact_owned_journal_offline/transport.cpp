// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transport.hpp"
#include <cmath>
#include <cstring>
#include <stdexcept>
namespace aruco_precision_landing_cpp::owned_journal_offline
{
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::invalid_argument(why);}}
bool control(const Json & r) {const auto & kind=r.at("record");return kind=="owner_boot"||kind=="owner_frame"||kind=="owner_query_done"||kind=="initialization_step"||kind=="worker_summary"||kind=="worker_exception";}
void object(const Json & r) {need(r.is_object()&&r.contains("record")&&r.at("record").is_string(),"record object required");}
void finite(const Json & r,int depth=0)
{
  need(depth<=64,"control nesting");if(r.is_number_float()) {need(std::isfinite(r.get<double>()),"nonfinite control");}
  if(r.is_array()||r.is_object()) {for(const auto & child:r) {finite(child,depth+1);}}
}
void cap(const Json & v) {need(v.is_number()&&std::isfinite(v.get<double>())&&v.get<double>()>=0.,"finite nonnegative cap required");}
std::size_t size(const Json & n) {need(n.is_number_integer(),"integer length required");need(n>=0&&n<=2048,"length outside0..2048");return n.get<std::size_t>();}
bool equal(const Json & a,const Json & b)
{
  if(a.type()!=b.type()) {return false;}if(!a.is_number_float()) {return a==b;}
  const double x=a.get<double>(),y=b.get<double>();return std::memcmp(&x,&y,sizeof(double))==0;
}
}
Json pack(Json r)
{
  object(r);need(r.at("record")!="frame"&&r.at("record")!="owner_caps_rle","reserved journal record");
  if(control(r)) {finite(r);return {{"record","frame"},{"value",std::move(r)}};}
  if(r.at("record")!="event") {return r;}
  need(r.contains("value"),"event value required");object(r.at("value"));auto & e=r.at("value");if(!e.contains("row_caps")) {return r;}
  const auto & caps=e.at("row_caps");need(caps.is_array()&&caps.size()<=2048,"cap array shape");const auto length=caps.size();Json runs=Json::array();
  for(const auto & v:caps) {cap(v);if(!runs.empty()&&equal(runs.back().at(1),v)) {runs.back()[0]=runs.back().at(0).get<std::size_t>()+1;}else {runs.push_back({1,v});}}
  e.erase("row_caps");return {{"record","owner_caps_rle"},{"value",std::move(r)},{"length",length},{"runs",std::move(runs)}};
}
Json unpack(Json r)
{
  object(r);
  if(r.at("record")=="frame") {need(r.size()==2&&r.contains("value"),"control wrapper shape");object(r.at("value"));need(control(r.at("value")),"unknown control wrapper");finite(r.at("value"));return std::move(r.at("value"));}
  if(r.at("record")!="owner_caps_rle") {return r;}
  need(r.size()==4&&r.contains("length")&&r.contains("runs")&&r.contains("value"),"RLE shape");const auto length=size(r.at("length"));need(r.at("runs").is_array()&&r.at("runs").size()<=length,"RLE run count");
  auto & original=r.at("value");object(original);need(original.at("record")=="event"&&original.contains("value"),"RLE original event");auto & event=original.at("value");object(event);need(!event.contains("row_caps"),"duplicate row_caps");
  Json caps=Json::array();for(const auto & run:r.at("runs")) {need(run.is_array()&&run.size()==2,"RLE pair");const auto count=size(run.at(0));need(count>0&&count<=length-caps.size(),"RLE exact length");cap(run.at(1));for(std::size_t k=0;k<count;++k) {caps.push_back(run.at(1));}}
  need(caps.size()==length,"RLE incomplete");event["row_caps"]=std::move(caps);return std::move(original);
}
}
