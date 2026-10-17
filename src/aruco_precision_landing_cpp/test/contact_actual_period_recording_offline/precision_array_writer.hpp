// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cfenv>
#include <charconv>
#include <cmath>
#include <ios>
#include <locale>
#include <ostream>
#include <type_traits>
namespace aruco_precision_landing_cpp::actual_period_recording
{
/**
 * @brief 在原同步stream内批量写classic/defaultfloat/17位有限浮点数组，保留原JSON表示。
 * @param out 原记录流；values为被动size/index容器，float按旧ostream先提升double。
 * @return true表示使用快路径；不支持的类型/格式/locale/rounding/非有限值在写前返回false。
 * @note 仅固定4096字节栈块，满块同步写出，无延后队列/丢记录/状态修改；I/O错误沿原stream传播。
 */
template<class V> bool write_precision17_array(std::ostream & out,const V & values)
{
  using Scalar=std::decay_t<decltype(values[0])>;
  if constexpr(!std::is_same_v<Scalar,double> && !std::is_same_v<Scalar,float>){return false;}
  else{
    const auto flags=out.flags();
    if((flags&std::ios::floatfield)!=0 || (flags&(std::ios::showpoint|std::ios::showpos|std::ios::uppercase|std::ios::unitbuf))!=0 ||
      out.precision()!=17 || out.width()!=0 || out.tie()!=nullptr || out.getloc()!=std::locale::classic() || std::fegetround()!=FE_TONEAREST){return false;}
    const auto count=static_cast<std::size_t>(values.size());
    for(std::size_t j=0;j<count;++j){if(!std::isfinite(static_cast<double>(values[j]))){return false;}}
    std::array<char,4096> block;char * cursor=block.data();*cursor++='[';
    const auto flush=[&](){out.write(block.data(),cursor-block.data());cursor=block.data();};
    for(std::size_t j=0;j<count;++j){
      // 64字节超过general/17位binary64的最大有限表示；整块写出仍在原调用周期。
      if(block.data()+block.size()-cursor<64){flush();}
      if(j){*cursor++=',';}
      const auto result=std::to_chars(cursor,block.data()+block.size(),static_cast<double>(values[j]),std::chars_format::general,17);
      if(result.ec!=std::errc{}){throw std::ios_base::failure("precision17 evidence conversion failed");}
      cursor=result.ptr;
    }
    if(cursor==block.data()+block.size()){flush();}*cursor++=']';flush();return true;
  }
}
}  // namespace aruco_precision_landing_cpp::actual_period_recording
