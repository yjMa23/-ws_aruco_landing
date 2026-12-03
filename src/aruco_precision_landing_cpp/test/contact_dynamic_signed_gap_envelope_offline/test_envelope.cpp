#include "envelope.hpp"
#include <cassert>

using namespace support_domain;
using namespace signed_gap;

int main()
{
  const V n{0.,0.,-1.}, b{1.,0.,0.}, d{0.,.264,0.};
  const I dt(.05);
  const auto change = [&](I w, I r, const V & pair) {
    const I W = abs_interval(w), H = abs_interval(r);
    return derivative(n,b,pair,V{w,0.,0.},r,W,W*dt,H*dt)*dt;
  };
  const I zero = change(0.,0.,d);
  assert(zero.lo <= 0. && zero.hi >= 0. && abs_interval(zero).hi < 1e-15);
  for (const double sign : {-1.,1.}) {
    const double truth = -.264*std::sin(sign*.2*.05);
    const I forward = change(sign*.2,0.,d);
    const I reverse = change(sign*.2,0.,V{0.,-.264,0.});
    const I deck = change(0.,sign*.2,d);
    assert(forward.lo < truth && truth < forward.hi && forward.lo*forward.hi > 0.);
    assert(reverse.lo < -truth && -truth < reverse.hi);
    assert(deck.lo < -truth && -truth < deck.hi);
  }
  const I simultaneous = change(.2,-.1,d);
  const double relative_roll = -.264*std::sin(.3*.05);
  assert(simultaneous.lo < relative_roll && relative_roll < simultaneous.hi);
  // R_y(-β)R_x(α)(-e_z) gives (sin β cos α, sin α, -cos β cos α).
  const I different_axes = derivative(n,b,V{.25,.264,0.},V{0.,.2,0.},-.1,
                                      .2,I(.2)*dt,I(.1)*dt)*dt;
  const double two_axis_truth = .25*std::sin(.01)*std::cos(-.005)+.264*std::sin(-.005);
  assert(different_axes.lo < two_axis_truth && two_axis_truth < different_axes.hi);
  assert(evaluate_signed(Json{{"schema","wrong"}}).at("status") == "REJECT");
  const I fallback = intersect(I(-2.,2.),I(-1.,1.));
  assert(fallback.lo == -1. && fallback.hi == 1.);
  bool rejected = false;
  try {intersect(I(2.,3.), I(-1.,1.));} catch (const Unsupported &) {rejected = true;}
  assert(rejected);
}
