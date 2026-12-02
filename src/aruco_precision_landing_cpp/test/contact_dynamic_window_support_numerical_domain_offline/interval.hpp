#pragma once

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <limits>

#if defined(__FAST_MATH__)
#error Strict floating-point evaluation required
#endif
#include <cfloat>
static_assert(FLT_EVAL_METHOD == 0 && std::numeric_limits<double>::is_iec559 &&
  std::numeric_limits<double>::digits == 53 && std::numeric_limits<double>::max_exponent == 1024);

namespace support_domain
{
struct Unsupported {};

/** @brief 有限闭区间。基本运算外包真实结果，失效时抛出 Unsupported。 */
struct I
{
  double lo, hi;
  I(double x = 0.) : I(x, x) {}
  I(double a, double b) : lo(a), hi(b)
  {
    if (!std::isfinite(a) || !std::isfinite(b) || a > b) {throw Unsupported{};}
  }
};

inline I outward(double lo, double hi)
{
  constexpr double inf = std::numeric_limits<double>::infinity();
  return {std::nextafter(lo, -inf), std::nextafter(hi, inf)};
}

inline I operator+(I a, I b) {return outward(a.lo + b.lo, a.hi + b.hi);}
inline I operator-(I a, I b) {return outward(a.lo - b.hi, a.hi - b.lo);}
inline I operator*(I a, I b)
{
  const auto [lo, hi] = std::minmax({a.lo*b.lo, a.lo*b.hi, a.hi*b.lo, a.hi*b.hi});
  return outward(lo, hi);
}
inline I operator/(I a, I b)
{
  if (b.lo <= 0.) {throw Unsupported{};}
  const auto [lo, hi] = std::minmax({a.lo/b.lo, a.lo/b.hi, a.hi/b.lo, a.hi/b.hi});
  return outward(lo, hi);
}
inline I abs_interval(I x)
{
  return {x.lo >= 0. ? x.lo : std::max(0., -x.hi), std::max(-x.lo, x.hi)};
}
inline I nonnegative(I x) {return {std::max(0., x.lo), std::max(0., x.hi)};}
inline I min_interval(I a, I b) {return {std::min(a.lo,b.lo), std::min(a.hi,b.hi)};}
inline I square(I a)
{
  const I x = abs_interval(a);
  return nonnegative(outward(x.lo*x.lo, x.hi*x.hi));
}
inline I root(I x)
{
  if (x.hi < 0.) {throw Unsupported{};}
  return nonnegative(outward(std::sqrt(std::max(0., x.lo)), std::sqrt(x.hi)));
}
template<std::size_t N>
I norm(const std::array<I, N> & x)
{
  I sum;
  for (I component : x) {sum = sum + square(component);}
  return root(sum);
}

/** @brief 在限定弧度域用 Taylor 余项外包 sin 或 cos，域外抛出 Unsupported。 */
inline I trig(I x, bool sine)
{
  if (abs_interval(x).hi > 3.000001) {throw Unsupported{};}
  const I z = square(x);
  const int first = sine ? 1 : 0;
  const int terms = sine ? 16 : 17;
  std::array<I, 17> coeff;
  coeff[0] = 1.;
  for (int k = 1; k < terms; ++k) {
    const int n = 2*k + first;
    coeff[k] = coeff[k-1] * -1. / (n*(n-1));
  }
  I p = coeff[terms-1];
  for (int k = terms-2; k >= 0; --k) {p = p*z + coeff[k];}
  return (sine ? p*x : p) + I(-1e-18, 1e-18);
}

using Q = std::array<I, 4>;
using V = std::array<I, 3>;

inline V cross(const V & a, const V & b)
{
  return {a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]};
}

inline V rotate(const Q & q, const V & v, bool inverse = false)
{
  const double sign = inverse ? -1. : 1.;
  const V u{sign*q[1], sign*q[2], sign*q[3]};
  const V uv = cross(u, v), uuv = cross(u, uv);
  return {v[0]+2.*(q[0]*uv[0]+uuv[0]), v[1]+2.*(q[0]*uv[1]+uuv[1]),
    v[2]+2.*(q[0]*uv[2]+uuv[2])};
}

inline I chord(const Q & a, const Q & b)
{
  Q dif, sum;
  for (std::size_t i = 0; i < a.size(); ++i) {
    dif[i] = a[i]-b[i];
    sum[i] = a[i]+b[i];
  }
  return min_interval(norm(dif), norm(sum));
}
}  // namespace support_domain
