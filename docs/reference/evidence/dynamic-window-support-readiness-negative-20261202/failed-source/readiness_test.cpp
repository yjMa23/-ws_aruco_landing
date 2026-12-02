#include "readiness.hpp"

#include <gtest/gtest.h>
#include <limits>

namespace
{
using namespace support_readiness;

Json request()
{
  return {{"schema", "support_readiness_query_v1"}, {"epoch", 9}, {"origin_s", 1000.},
    {"decision_s", 1001.75}, {"next_adoption_s", 1001.75}, {"deadline_s", 1002.},
    {"tc_s", 1001.}, {"nominal_touch_s", 1001.8}, {"nominal_search_window_s", {1001.795, 1001.8}},
    {"expected_previous_identity", "applied:34"},
    {"previous", {{"identity", "applied:34"}, {"epoch", 9}, {"adopted_s", 1001.7},
      {"u", {14.715, 0., 0., 0.}}}},
    {"expected_forecast_identity", "f:35"},
    {"forecast", {{"source", "PUBLISHED_NODE"}, {"identity", "f:35"}, {"epoch", 9},
      {"issued_s", 1001.7}, {"available_s", 1001.75}, {"node_s", 1001.75},
      {"valid_from_s", 1001.7}, {"valid_to_s", 1002.}, {"omega_bound_radps", 0.},
      {"deck_frd_q_wxyz", {1., 0., 0., 0.}}}},
    {"state", {{"sample_s", 1001.75}, {"epoch", 9}, {"contacted", false},
      {"q_wxyz", {1., 0., 0., 0.}}, {"omega_body_frd_radps", {0., 0., 0.}}}},
    {"candidates", {{{"s", 1001.75}}, {{"s", 1001.775}}, {{"s", 1001.9}}, {{"s", 1001.95}}}}};
}

void set_roll(Json & r, double angle)
{
  r["state"]["q_wxyz"] = {std::cos(angle/2.), std::sin(angle/2.), 0., 0.};
}

TEST(SupportReadiness, ExpiredDeadline)
{
  auto r = request();
  r["decision_s"] = 1002.01;
  EXPECT_EQ(query(r), status("REJECT", "DEADLINE_EXPIRED"));
}

TEST(SupportReadiness, WrongPreviousAndForecastIdentity)
{
  auto r = request();
  r["previous"]["identity"] = "requested:34";
  EXPECT_EQ(query(r), status("REJECT", "PREVIOUS_IDENTITY_OR_ADOPTION_TIME"));
  r = request();
  r["forecast"]["epoch"] = 8;
  EXPECT_EQ(query(r), status("REJECT", "FORECAST_IDENTITY"));
}

TEST(SupportReadiness, UnissuedAndFutureForecast)
{
  auto r = request();
  r["forecast"]["issued_s"] = nullptr;
  EXPECT_EQ(query(r), status("UNKNOWN", "UNISSUED_FORECAST"));
  r = request();
  r["forecast"]["available_s"] = 1001.751;
  EXPECT_EQ(query(r), status("REJECT", "FUTURE_FORECAST"));
}

TEST(SupportReadiness, StaleForecastAndMissingRateBound)
{
  auto r = request();
  r["forecast"]["valid_to_s"] = 1001.74;
  EXPECT_EQ(query(r), status("UNKNOWN", "FORECAST_EXPIRED"));
  r = request();
  r["forecast"]["omega_bound_radps"] = nullptr;
  EXPECT_EQ(query(r), status("UNKNOWN", "MISSING_DECK_RATE_BOUND"));
  r = request();
  r["forecast"]["valid_to_s"] = 1001.8;
  EXPECT_EQ(query(r)["candidates"][2]["reason"], "FORECAST_HORIZON");
}

TEST(SupportReadiness, MissingPreviousAndNonfiniteInput)
{
  auto r = request();
  r["previous"] = nullptr;
  EXPECT_EQ(query(r), status("UNKNOWN", "MISSING_PREVIOUS"));
  r = request();
  r["state"]["q_wxyz"][0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(query(r), status("REJECT", "NONFINITE_INPUT"));
  r = request();
  r["state"]["q_wxyz"][0] = 2.;
  EXPECT_EQ(query(r), status("REJECT", "INVALID_QUATERNION"));
}

TEST(SupportReadiness, ContactInvalidatesFreeFlightBound)
{
  auto r = request();
  r["state"]["contacted"] = true;
  EXPECT_EQ(query(r), status("UNKNOWN", "ALREADY_CONTACTED_FREE_FLIGHT_INAPPLICABLE"));
}

TEST(SupportReadiness, PreviousMustBeOnAdoptionGrid)
{
  auto r = request();
  r["previous"]["adopted_s"] = 1001.749;
  EXPECT_EQ(query(r), status("REJECT", "PREVIOUS_OFF_ADOPTION_GRID"));
  r["previous"]["adopted_s"] = 1001.65;
  EXPECT_EQ(query(r), status("UNKNOWN", "STALE_PREVIOUS"));
}

TEST(SupportReadiness, InitialAdoptionIsAllowedOnlyAtEpochStart)
{
  auto r = request();
  r["decision_s"] = r["next_adoption_s"] = r["state"]["sample_s"] = 1000.;
  r["forecast"]["issued_s"] = r["forecast"]["available_s"] = 1000.;
  r["forecast"]["valid_from_s"] = r["forecast"]["node_s"] = 1000.;
  r["previous"]["adopted_s"] = 999.996;
  EXPECT_EQ(query(r)["status"], "SCREENED");
  r["previous"]["adopted_s"] = 999.997;
  EXPECT_EQ(query(r), status("REJECT", "PREVIOUS_OFF_ADOPTION_GRID"));
}

TEST(SupportReadiness, ActualRatesMustMatchAdoptedCommand)
{
  auto r = request();
  r["state"]["omega_body_frd_radps"] = {1.5, 1.5, 1.5};
  EXPECT_EQ(query(r), status("UNKNOWN", "ACTUAL_BODY_RATE_MISMATCH"));
  r["state"].erase("omega_body_frd_radps");
  EXPECT_EQ(query(r), status("UNKNOWN", "MISSING_ACTUAL_BODY_RATE"));
  r["state"]["omega_body_frd_radps"] = nullptr;
  EXPECT_EQ(query(r), status("UNKNOWN", "MISSING_ACTUAL_BODY_RATE"));
}

TEST(SupportReadiness, AnalyticPhaseMustBeRepresentable)
{
  auto r = request();
  r["forecast"]["source"] = "KNOWN_MOTION_SYNTHETIC";
  r["forecast"]["roll"] = {0., 1.7e308, 0.};
  EXPECT_EQ(query(r), status("REJECT", "UNSUPPORTED_ANALYTIC_ROLL"));
  r["forecast"]["roll"] = {0., 0., 0.};
  EXPECT_EQ(query(r)["status"], "SCREENED");
}

TEST(SupportReadiness, GapPairExclusionAndTranslationInvariance)
{
  auto r = request();
  set_roll(r, .04);
  const auto result = query(r)["candidates"][0];
  EXPECT_EQ(result["four_gaps_4mm"], "EXCLUDED");
  EXPECT_EQ(result["four_positive_loads_2mm"], "EXCLUDED");
  EXPECT_EQ(result["fixed_deck_aligned"]["status"], "EXCLUDED");
  EXPECT_NEAR(result["spread_lower_m"].get<double>(), .264*std::sin(.04), 2e-9);
  r["state"]["p_com_ned_m"] = {19., -100., 2.};
  EXPECT_EQ(query(r)["candidates"][0]["pairs"], result["pairs"]);
  set_roll(r, std::asin(.003/.264));
  const auto split = query(r)["candidates"][0];
  EXPECT_EQ(split["four_gaps_4mm"], "NOT_EXCLUDED");
  EXPECT_EQ(split["four_positive_loads_2mm"], "EXCLUDED");
}

TEST(SupportReadiness, PartialHoldAndExistingAdoptionAreRespected)
{
  auto r = request();
  const auto row = query(r)["candidates"][1];
  EXPECT_EQ(row["segments"].size(), 1U);
  EXPECT_NEAR(row["body_path_rad"].get<double>(), .025*std::sqrt(3.)*.15, 1e-10);
  r["decision_s"] = r["state"]["sample_s"] = r["forecast"]["node_s"] = 1001.76;
  r["next_adoption_s"] = 1001.8;
  r["previous"]["adopted_s"] = 1001.75;
  r["previous"]["u"][1] = r["state"]["omega_body_frd_radps"][0] = .05;
  const auto partial = query(r)["candidates"][1];
  EXPECT_EQ(partial["segments"][0]["k"], 0);
  EXPECT_NEAR(partial["body_path_rad"].get<double>(), .015*.05, 1e-12);
}

TEST(SupportReadiness, UnreachableCommandAndExactBoundaries)
{
  auto r = request();
  r["reference_command"] = {{"adoption_s", 1001.75}, {"u", {14.715, .151, 0., 0.}}};
  EXPECT_EQ(query(r)["reference_command"]["status"], "EXCLUDED");
  r["reference_command"]["u"][1] = .15;
  EXPECT_EQ(query(r)["reference_command"]["status"], "NOT_EXCLUDED");
  set_roll(r, std::asin(.004/.264));
  auto result = query(r);
  EXPECT_EQ(result["candidates"][0]["four_gaps_4mm"], "NOT_EXCLUDED");
  EXPECT_EQ(result["candidates"][2]["quiet_clock"], "NOT_EXCLUDED");
  EXPECT_EQ(result["candidates"][3]["quiet_clock"], "EXCLUDED");
  set_roll(r, std::asin(.002/.264));
  EXPECT_EQ(query(r)["candidates"][0]["four_positive_loads_2mm"], "NOT_EXCLUDED");
}
}  // namespace
