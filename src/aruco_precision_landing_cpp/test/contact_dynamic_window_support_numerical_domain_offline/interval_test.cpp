#include "screen.hpp"

#include <cassert>
#if defined(__SSE2__)
#include <xmmintrin.h>
#endif

int main()
{
  using namespace support_domain;
  const auto expect_unknown = [] {
      assert(query(Json::object()).at("reason") == "UNSUPPORTED_FLOAT_ENVIRONMENT");
    };
  assert(std::fesetround(FE_UPWARD) == 0);
  expect_unknown();
  assert(std::fesetround(FE_TONEAREST) == 0);
#if defined(__SSE2__)
  const unsigned flags = _mm_getcsr();
  _mm_setcsr(flags | 0x8000);  // flush-to-zero
  expect_unknown();
  _mm_setcsr(flags | 0x0040);  // denormals-are-zero
  expect_unknown();
  _mm_setcsr(flags);
#endif
  assert(query(Json::object()).at("status") == "REJECT");
  assert(trig(0.,true).lo <= 0. && trig(0.,true).hi >= 0.);
  assert(trig(0.,false).lo <= 1. && trig(0.,false).hi >= 1.);
  assert(square(I(-1.,1.)).lo == 0. && square(I(-1.,1.)).hi >= 1.);
  assert((I(1.)/3.).lo < (I(1.)/3.).hi);
  try {
    (void)(I(1.)/I(0.));
    assert(false);
  } catch (const Unsupported &) {}
  try {
    (void)(I(std::numeric_limits<double>::max())*2.);
    assert(false);
  } catch (const Unsupported &) {}
}
