// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "exact_support.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <boost/multiprecision/cpp_int.hpp>
#include <algorithm>
#include <array>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <new>
#include <stdexcept>

namespace aruco_precision_landing_cpp::exact_support_offline
{
namespace
{
using Integer=boost::multiprecision::cpp_int;
using Rational=boost::multiprecision::cpp_rational;
using I=joint_strip_offline::Interval;
using Clock=std::chrono::steady_clock;
using Matrix=std::array<std::array<Integer,8>,7>;
struct Dyadic {Integer mantissa;int exponent;};
static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559 &&
  std::numeric_limits<double>::radix==2 && std::numeric_limits<double>::digits==53 &&
  std::numeric_limits<double>::max_exponent==1024,"binary64 required");

void need(bool value,const char * reason)
{if(!value) {throw std::runtime_error(reason);}}

Dyadic dyadic(double value)
{
  std::uint64_t bits;std::memcpy(&bits,&value,sizeof(bits));
  const auto exponent=(bits>>52)&0x7ffu, fraction=bits&0xfffffffffffffu;
  need(exponent!=0x7ffu,"EXACT_NONFINITE");
  Integer mantissa=fraction;if(exponent) {mantissa+=Integer(1)<<52;}
  if(bits>>63) {mantissa=-mantissa;}
  return {mantissa,exponent?static_cast<int>(exponent)-1023-52:-1074};
}

Rational exact(double value)
{
  const auto d=dyadic(value);Rational out(d.mantissa);
  if(d.exponent>=0) {out*=Integer(1)<<d.exponent;}
  else {out/=Integer(1)<<-d.exponent;}return out;
}

/** @brief 逐方程正2幂清分母；RHS同样参与，未知量仍按真实基行ID排序。 */
Matrix integer_system(const n::Problem & p,const std::vector<double> & q,
  const std::vector<int> & rows)
{
  Matrix out{};const int n=p.columns;
  for(int j=0;j<n;++j) {
    std::array<Dyadic,8> equation{};int denominator_power=0;
    for(int i=0;i<=n;++i) {
      equation[i]=dyadic(i==n?q[j]:p.a[rows[i]*n+j]);
      if(equation[i].mantissa!=0) {denominator_power=std::max(denominator_power,-equation[i].exponent);}
    }
    for(int i=0;i<=n;++i) {
      if(equation[i].mantissa!=0) {
        out[j][i]=equation[i].mantissa<<static_cast<unsigned>(equation[i].exponent+denominator_power);
      }
    }
  }return out;
}

/** @brief 固定首个非零active行pivot；带符号previous与完整RHS同步作整除消元。 */
std::vector<Rational> bareiss(Matrix matrix,int n)
{
  Integer previous=1;
  for(int k=0;k<n-1;++k) {
    int row=k;while(row<n && matrix[row][k]==0) {++row;}
    need(row<n,"EXACT_SINGULAR");if(row!=k) {std::swap(matrix[k],matrix[row]);}
    const Integer pivot=matrix[k][k];need(previous!=0,"EXACT_SINGULAR");
    for(int i=k+1;i<n;++i) {
      const Integer eliminated=matrix[i][k];
      for(int j=k+1;j<=n;++j) {
        // 必须拥有旧值；Boost的lazy表达式不能跨越后续矩阵写入。
        const Integer numerator=pivot*matrix[i][j]-eliminated*matrix[k][j];
        need(numerator%previous==0,"EXACT_NONINTEGRAL_DIVISION");matrix[i][j]=numerator/previous;
      }
      matrix[i][k]=0;
    }
    previous=pivot;
  }
  need(matrix[n-1][n-1]!=0,"EXACT_SINGULAR");std::vector<Rational> lambda(n);
  for(int i=n-1;i>=0;--i) {
    Rational rhs(matrix[i][n]);for(int j=i+1;j<n;++j) {rhs-=matrix[i][j]*lambda[j];}
    lambda[i]=rhs/matrix[i][i];
  }return lambda;
}

/** @brief 以共同正分母在原始整数方程重核全部精确等式，消元工作区不能自证。 */
void check_equations(const Matrix & original,const std::vector<Rational> & lambda)
{
  Integer common=1;for(const auto & value:lambda) {common*=denominator(value);}
  const int n=lambda.size();
  for(int j=0;j<n;++j) {
    Integer sum=0;
    for(int i=0;i<n;++i) {sum+=original[j][i]*numerator(lambda[i])*(common/denominator(lambda[i]));}
    need(sum==original[j][n]*common,"EXACT_EQUATION_MISMATCH");
  }
}

/** @brief 正有理数的唯一binary64下舍值；仅整数商/位组装，随后重核相邻值。 */
double floor_binary64(const Rational & value)
{
  need(value>=0,"NEGATIVE_EXACT_MULTIPLIER");if(value==0) {return 0.;}
  const Integer num=numerator(value),den=denominator(value);
  const Integer maximum=((Integer(1)<<53)-1)<<971;
  need(num<=maximum*den,"EXACT_WEIGHT_OVERFLOW");
  int exponent=static_cast<int>(boost::multiprecision::msb(num))-
    static_cast<int>(boost::multiprecision::msb(den));
  if(exponent>=0) {if(num<(den<<exponent)) {--exponent;}}
  else {if((num<<-exponent)<den) {--exponent;}}
  const int power=exponent>=-1022?52-exponent:1074;
  Integer scaled_num=num,scaled_den=den;
  if(power>=0) {scaled_num<<=power;}else {scaled_den<<=-power;}
  const Integer quotient=scaled_num/scaled_den;std::uint64_t bits;
  if(exponent>=-1022) {
    need(quotient>=(Integer(1)<<52) && quotient<(Integer(1)<<53),"EXACT_FLOOR_CHECK");
    bits=(static_cast<std::uint64_t>(exponent+1023)<<52)|
      (quotient.convert_to<std::uint64_t>()-(std::uint64_t(1)<<52));
  } else {
    need(quotient>=0 && quotient<(Integer(1)<<52),"EXACT_FLOOR_CHECK");bits=quotient.convert_to<std::uint64_t>();
  }
  double out;std::memcpy(&out,&bits,sizeof(out));need(std::isfinite(out) && out>=0.,"EXACT_FLOOR_CHECK");
  need(exact(out)<=value,"EXACT_FLOOR_CHECK");
  if(bits==0x7fefffffffffffffu) {need(exact(out)==value,"EXACT_FLOOR_CHECK");}
  else {
    ++bits;double next;std::memcpy(&next,&bits,sizeof(next));need(value<exact(next),"EXACT_FLOOR_CHECK");
  }return out;
}
}

/**
 * @brief 在实际基上独立构造精确非负乘子，再以新下舍权重给出原unitbox残差外界。
 * @param augmented 拥有全部原行及稳定隐式box的有限binary64问题。
 * @param q 同坐标有限方向。@param rows 互异真实末基行ID，恰为2或7个。
 * @return 拥有有理乘子字符串、新权重/下溢标志、外界及含编码的完整构造耗时。
 * @throws bad_alloc 分配失败由上层保存失败；其他数值/输入错误返回无效且保留已得数据。
 * @note 不调用求解器或搜索别的基；不修改原始数值发现数据或构造primal。
 */
ExactResult construct(const n::Problem & augmented,const std::vector<double> & q,
  const std::vector<int> & rows)
{
  const auto begin=Clock::now();ExactResult out;out.attempted=true;out.rows=rows;
  try {
    const int n=augmented.columns;
    need(n==2 || n==7,"EXACT_INPUT_DIMENSIONS");
    need(augmented.b.size()<=static_cast<std::size_t>(2048+2*n) &&
      augmented.a.size()==augmented.b.size()*n && q.size()==static_cast<std::size_t>(n),"EXACT_INPUT_SHAPE");
    const auto finite=[](const std::vector<double> & x) {
        return std::all_of(x.begin(),x.end(),[](double value) {return std::isfinite(value);});};
    need(finite(augmented.a) && finite(augmented.b) && finite(q),"EXACT_NONFINITE");
    need(std::fegetround()==FE_TONEAREST,"EXACT_NEAREST_ROUNDING_REQUIRED");
    auto ordered=rows;std::sort(ordered.begin(),ordered.end());
    need(ordered.size()==static_cast<std::size_t>(n) && ordered.front()>=0 &&
      ordered.back()<static_cast<int>(augmented.b.size()) &&
      std::adjacent_find(ordered.begin(),ordered.end())==ordered.end(),"EXACT_BASIS_ROWS");
    const auto original=integer_system(augmented,q,rows);const auto lambda=bareiss(original,n);
    for(const auto & value:lambda) {out.lambda_exact.push_back(value.str());}
    check_equations(original,lambda);
    for(const auto & value:lambda) {need(value>=0,"NEGATIVE_EXACT_MULTIPLIER");}
    for(const auto & value:lambda) {
      const double weight=floor_binary64(value);out.weights.push_back(weight);
      out.positive_underflow.push_back(value>0 && weight==0.);
    }
    std::array<I,7> columns{};I rhs;
    for(int i=0;i<n;++i) {
      const I weight(out.weights[i]);rhs=rhs+weight*I(augmented.b[rows[i]]);
      for(int j=0;j<n;++j) {columns[j]=columns[j]+weight*I(augmented.a[rows[i]*n+j]);}
    }
    I upper=rhs;for(int j=0;j<n;++j) {upper=upper+I((I(q[j])-columns[j]).magnitude());}
    need(std::isfinite(upper.hi),"EXACT_NONFINITE_BOUND");
    out.bound=upper.hi;out.reason="EXACT_BASIS_ACCEPTED";out.valid=true;
  } catch(const std::bad_alloc &) {throw;}
  catch(const std::exception & error) {out.reason=error.what();}
  out.total_s=std::chrono::duration<double>(Clock::now()-begin).count();return out;
}
}
