// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_incremental_halfspace_offline/fixed_leaf.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace f=aruco_precision_landing_cpp::incremental_halfspace_offline;
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
namespace j=aruco_precision_landing_cpp::joint_strip_offline;
using I=j::Interval;
using Json=nlohmann::json;
using Clock=std::chrono::steady_clock;

namespace
{
void require(bool value,const std::string & message)
{if(!value) {throw std::invalid_argument(message);}}
Json pair(I value) {return Json::array({value.lo,value.hi});}
double number(const Json & value)
{require(value.is_number(),"numeric value required");const double x=value;require(std::isfinite(x),"finite value required");return x;}
int integer(const Json & value)
{
  require(value.is_number_integer(),"integer value required");
  if(value.is_number_unsigned()) {require(value.get<std::uint64_t>()<=static_cast<std::uint64_t>(std::numeric_limits<int>::max()),"integer overflow");}
  else {const auto x=value.get<std::int64_t>();require(x>=std::numeric_limits<int>::min() && x<=std::numeric_limits<int>::max(),"integer overflow");}
  return value.get<int>();
}
double elapsed(Clock::time_point t)
{return std::chrono::duration<double>(Clock::now()-t).count();}
I point_time(const Json & input)
{
  const int index=integer(input.at("tau_index"));const double tau=number(input.at("tau")),origin=number(input.at("origin"));
  require(index>=0 && index<2 && tau==std::array<double,2>{.15,.16}[index],"only frozen150/160ms points permitted");
  require(origin==1009.65,"original193 origin required");
  // 原binary64输入代表精确实数；先做Interval和，避免丢失绝对时钟的加法残差。
  const I time=I(origin)+I(tau);require(time.lo>=1000. && time.hi<=1030.,"point outside original30s task");return time;
}
std::array<double,3> curve(const Json & input,double origin)
{
  require(input.at("kind")=="current_state_taylor" && number(input.at("reference"))==origin,"same current quadratic reference required");
  const auto mean=input.at("mean_pva").get<std::array<double,3>>();for(double v:mean) {require(std::isfinite(v),"nonfinite reference mean");}return mean;
}

/**
 * @brief 在原完整模型坐标中生成两个固定未来点的d0方向与同参考signed上界项。
 * @param input 绑定同index/key/revision/spec的model/context，原origin/current/curve及±号。
 * @return 原basis_direction的q/pad、两个相对时钟区间和二次参考；不调用LP或读取GT。
 * @throws invalid_argument 身份/版本/物理维度/时钟/有限性错误；区间异常继续上抛。
 */
Json direction(const Json & input)
{
  const auto started=Clock::now();const I time=point_time(input);const double origin=number(input.at("origin"));
  const auto & c=input.at("context");const auto & m=input.at("model");const auto & spec=c.at("spec");
  const int index=integer(c.at("index")),axis=integer(c.at("axis")),sign=integer(input.at("sign"));
  require(index>=0 && index<275 && axis>=0 && axis<6 && (sign==1 || sign==-1),"invalid leaf/axis/sign");
  const Json key=Json::array({integer(c.at("episode")),axis,integer(c.at("generation")),integer(c.at("leaf"))});
  require(m.at("key").size()==4,"complete model key required");for(const auto & v:m.at("key")) {integer(v);}
  require(integer(c.at("episode"))==0 && integer(c.at("generation"))==0 && integer(c.at("leaf"))>=0 &&
    integer(m.at("index"))==index && m.at("key")==key && integer(m.at("frame_id"))==193 &&
    integer(m.at("rhs_revision"))==integer(c.at("rhs_revision")) && integer(c.at("rhs_revision"))>=0 && m.at("spec")==spec,"model/context key or RHS version differs");
  require(number(input.at("current_time"))==origin && number(c.at("current_time"))==origin,"only original age0 accepted");
  const auto mean=curve(input.at("curve"),origin);
  require(input.at("curve").at("mean_pva")==c.at("mean_pva"),"reference mean changed");
  f::Specification s;s.channel=axis;s.first=number(spec.at("first"));s.reference=number(spec.at("reference"));
  s.offset=number(spec.at("offset"));s.amplitude=number(spec.at("amplitude"));s.frequency=number(spec.at("frequency"));
  s.radius=number(spec.at("radius"));s.product_factor=number(spec.at("product_factor"));s.harmonic=spec.at("harmonic");s.scale=spec.at("scale").get<std::vector<double>>();
  require(s.first==1000. && s.reference==1000. && s.amplitude>=0. && s.radius>=0. && s.product_factor>=0.,"original physical coordinates required");
  require(s.harmonic==(axis==2 || axis>=4) && s.scale.size()==(s.harmonic?7u:2u),"wrong physical axis dimensions");
  for(double v:s.scale) {require(std::isfinite(v) && v>0.,"invalid fixed scale");}
  if(s.harmonic) {
    const auto interval=m.at("interval").get<std::array<double,2>>();
    require(std::isfinite(interval[0]) && std::isfinite(interval[1]) && interval[0]>=.1 && interval[1]<=3. &&
      interval[0]<=s.frequency && s.frequency<=interval[1] &&
      s.radius>=std::max(s.frequency-interval[0],interval[1]-s.frequency) && s.amplitude<=(axis==2?1.:.35),"original frequency/amplitude prior differs");
  } else {require(s.frequency==0. && s.radius==0. && s.amplitude==0. && m.at("interval").is_null(),"nonaffine affine leaf");}
  require(integer(m.at("samples"))==171 && integer(m.at("initial_samples"))==93 && m.at("row_caps").size()==171 &&
    integer(m.at("initial_rows"))>=0 && integer(m.at("initial_rows"))<=2048,"original causal history required");
  for(const auto & v:m.at("row_caps")) {require(number(v)>=s.amplitude,"invalid current cap history");}
  const I model_elapsed=time-I(s.reference),h=time-I(origin);
  const auto basis=f::basis_direction(s,model_elapsed,0);auto q=basis.q;for(double & v:q) {v*=sign;}
  const double pad=(I(basis.pad)+I(2e-10)).hi;
  const I reference=n::quadratic_reference(mean,0,h),difference=I(sign)*(I(s.offset)-reference);
  I frequency;if(s.harmonic) {frequency=I(s.amplitude)*j::square(I(s.radius))*j::square(I(model_elapsed.magnitude()))/I(2.);}
  std::array<I,7> g{};g[0]=I(1.);g[1]=model_elapsed;
  if(s.harmonic) {const auto trig=j::sine_cosine(I(s.frequency)*model_elapsed);g[2]=trig[0];g[3]=trig[1]-I(1.);g[4]=model_elapsed*trig[1];g[5]=-model_elapsed*trig[0];}
  Json coefficients=Json::array();I rounding;
  for(std::size_t k=0;k<s.scale.size();++k) {
    const I coefficient=g[k]*I(s.scale[k]);require(coefficient.midpoint()==basis.q[k],"basis midpoint differs from original coefficients");
    coefficients.push_back(pair(coefficient));rounding=rounding+I((coefficient-I(basis.q[k])).magnitude());
  }
  require((rounding+frequency).hi==basis.pad,"original coefficient/frequency padding decomposition differs");
  return {{"q",q},{"basis_q",basis.q},{"basis_pad",basis.pad},{"frequency_pad",frequency.hi},
    {"coefficient_intervals",coefficients},{"coefficient_rounding_pad",rounding.hi},
    {"query_pad",pad},{"absolute_time",pair(time)},{"model_elapsed",pair(model_elapsed)},
    {"elapsed",pair(h)},{"mean_interval",pair(reference)},{"signed_offset_minus_mean",pair(difference)},
    {"additive",pair(I(pad)+difference)},{"kernel_only_s",elapsed(started)}};
}

/**
 * @brief 在退化未来时间区间复用原脚臂和二阶旋转余项的5mm脚点预算。
 * @param input 完整六轴d0误差、原六个二次参考/age0与原rate字段；不生成v/a四球。
 * @return 两个固定点之一的原几何外界和严格门；不代表整cell/连续窗口或可达状态。
 * @throws invalid_argument 错误shape/时钟/数值；区间异常上抛，不发布命令。
 */
Json geometry(const Json & input)
{
  const auto started=Clock::now();const I time=point_time(input);const double origin=number(input.at("origin"));
  const auto & axes=input.at("axes");const auto & errors=input.at("errors");const auto & current=input.at("current_time");
  require(axes.size()==6 && errors.size()==6 && current.size()==6,"complete six-axis point geometry required");
  const auto rates=input.at("rate").get<std::array<double,2>>();for(double v:rates) {require(std::isfinite(v) && v>=0.,"invalid original rate field");}
  std::array<I,6> delta,eta;std::array<I,3> angle;
  for(int axis=0;axis<6;++axis) {
    require(number(current[axis])==origin && errors[axis].size()==2,"wrong geometry age or error pair");
    const auto mean=curve(axes[axis],origin);const I error(number(errors[axis][0]),number(errors[axis][1]));
    delta[axis]=error+I(-2e-10,2e-10);eta[axis]=I(delta[axis].magnitude());
    if(axis>=3) {angle[axis-3]=n::quadratic_reference(mean,0,time-I(number(axes[axis].at("reference"))))+I(-2e-10,2e-10);}
  }
  const auto y=j::sine_cosine(angle[0]),r=j::sine_cosine(angle[1]),p=j::sine_cosine(angle[2]);
  const std::array<I,3> normal{y[1]*p[0]+y[0]*r[0]*p[1],-y[0]*p[0]+y[1]*r[0]*p[1],-r[1]*p[1]};
  const I rotation=eta[3]+eta[4]+eta[5],position=j::root(j::square(eta[0])+j::square(eta[1])+j::square(eta[2]));
  double maximum=0.;
  // 与原cell导出器相同脚臂及非线性余项，仅把时间域改为该未来点的退化区间。
  for(double x:{-.125,.125}) {for(double z:{-.132,.132}) {
      const std::array<I,3> angular{I(x)*r[0]+I(z)*p[0]*r[1],-I(z)*p[1],I(x)};I linear;
      for(int k=0;k<3;++k) {linear=linear-normal[k]*delta[k]+angular[k]*delta[k+3];}
      const I arm=j::root(j::square(I(x))+j::square(I(z))+j::square(I(.005)));
      maximum=std::max(maximum,(I(linear.magnitude())+arm*j::square(rotation)/I(2.)+rotation*position+I(2e-10)).hi);
  }}
  return {{"tau_index",input.at("tau_index")},{"tau",input.at("tau")},{"origin",origin},
    {"absolute_time",pair(time)},{"curves",axes},{"rate",rates},{"errors",errors},
    {"angle_intervals",{pair(angle[0]),pair(angle[1]),pair(angle[2])}},
    {"ideal_gap_budget_m",maximum},{"ideal_point_sufficient",maximum<.005},{"inside_original_task",true},
    {"H_s",0},{"not_actual_source_or_control_or_plant",true},{"kernel_only_s",elapsed(started)}};
}
void self_test()
{
  Json c={{"kind","current_state_taylor"},{"reference",1009.65},{"mean_pva",{0.,0.,0.}}};
  Json input={{"op","geometry"},{"id",0},{"tau_index",0},{"tau",.15},{"origin",1009.65},
    {"axes",Json::array({c,c,c,c,c,c})},{"current_time",{1009.65,1009.65,1009.65,1009.65,1009.65,1009.65}},
    {"rate",{0.,0.}},{"errors",Json::array({Json::array({0.,0.}),Json::array({0.,0.}),Json::array({0.,0.}),Json::array({0.,0.}),Json::array({0.,0.}),Json::array({0.,0.})})}};
  require(geometry(input).at("ideal_point_sufficient").get<bool>(),"zero error geometry rejected");
  input["errors"][2]={-.005,.005};require(!geometry(input).at("ideal_point_sufficient").get<bool>(),"strict5mm gate bypassed");
  input["tau"] = .151;bool rejected=false;try {geometry(input);} catch(const std::invalid_argument &) {rejected=true;}require(rejected,"wrong tau admitted");
  input["tau"] = .15;input["tau_index"]=.1;rejected=false;try {geometry(input);} catch(const std::invalid_argument &) {rejected=true;}require(rejected,"fractional tau index admitted");
  rejected=false;try {integer(Json(.1));} catch(const std::invalid_argument &) {rejected=true;}require(rejected,"fractional ID admitted");
  const I exact_time=point_time(Json{{"tau_index",0},{"tau",.15},{"origin",1009.65}});
  require(exact_time.lo<1009.65+.15 && exact_time.hi>1009.65+.15,"absolute time rounding not covered");
  std::cout<<Json{{"pass",true},{"checks",6}}.dump()<<'\n';
}
}
int main(int argc,char ** argv)
{
  try {
    require(std::fegetround()==FE_TONEAREST,"nearest rounding required");
    if(argc==2 && std::string(argv[1])=="--self-test") {self_test();return 0;}
    require(argc==1,"no extra mode arguments accepted");std::string line,mode;int count=0;
    while(std::getline(std::cin,line)) {
      const auto input=Json::parse(line);const std::string op=input.at("op");
      require(integer(input.at("id"))==count && (mode.empty() || mode==op),"duplicate/unordered operation identity");mode=op;
      require(op=="direction" || op=="geometry","unknown point operation");
      if(op=="direction") {
        const int ti=integer(input.at("tau_index")),index=integer(input.at("context").at("index"));
        require(ti>=0 && ti<2 && index>=0 && index<275,"invalid point/index");
        const int expected=(ti*275+index)*2+(integer(input.at("sign"))==-1);
        require(expected==count,"direction/tau/leaf/sign order differs");
      } else {require(integer(input.at("tau_index"))==count,"point geometry order differs");}
      const auto output=op=="direction"?direction(input):geometry(input);
      std::cout<<Json{{"input",input},{"output",output}}.dump()<<'\n';std::cout.flush();++count;
    }
    require(count==(mode=="direction"?1100:2),"incomplete frozen point operation stream");require(!std::cin.bad() && static_cast<bool>(std::cout),"point IO failure");
  } catch(const std::exception & e) {std::cerr<<Json{{"record","exception"},{"message",e.what()}}.dump()<<'\n';return 1;}
  return 0;
}
