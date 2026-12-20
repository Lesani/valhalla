#include "gurka.h"
#include "valhalla/worker.h"

#include <gtest/gtest.h>

#include <sstream>

using namespace valhalla;

namespace {
const std::vector<std::string> kSupportedCostingModels = {"auto",          "taxi",       "bus",
                                                          "truck",         "pedestrian", "bicycle",
                                                          "motor_scooter", "motorcycle"};

const std::vector<std::string> kExclusionParameters = {"exclude_bridges", "exclude_tunnels",
                                                       "exclude_tolls"};

constexpr double grid_size_meters = 100.;

const std::string ascii_map = R"(
  E====F====G----H====I----A----J====K----L
                                |    |
                                |    |
                                |    |
                                |    |
                                M----N
  )";

const gurka::ways ways = {
    {"EF", {{"highway", "residential"}, {"bridge", "yes"}, {"tunnel", "yes"}, {"toll", "yes"}}},
    {"FG", {{"highway", "residential"}, {"bridge", "yes"}, {"tunnel", "yes"}, {"toll", "yes"}}},
    {"GH", {{"highway", "residential"}}},
    {"HI", {{"highway", "residential"}, {"bridge", "yes"}, {"tunnel", "yes"}, {"toll", "yes"}}},
    {"IA", {{"highway", "residential"}}},
    {"AJ", {{"highway", "residential"}}},
    {"JK", {{"highway", "residential"}, {"bridge", "yes"}, {"tunnel", "yes"}, {"toll", "yes"}}},
    {"KL", {{"highway", "residential"}}},
    {"JM", {{"highway", "residential"}}},
    {"MN", {{"highway", "residential"}}},
    {"NK", {{"highway", "residential"}}},
};

const auto layout = gurka::detail::map_to_coordinates(ascii_map, grid_size_meters);

void check_result(const std::string& exclude_parameter_value,
                  const std::vector<std::string>& waypoints,
                  const std::vector<std::string>& expected_names,
                  const gurka::map& map,
                  const std::vector<std::string>& props = {}) {

  const std::string& costing = props[0];
  const std::string& exclude_parameter = props[1];
  const std::string& time_type = props[2];
  const auto result = gurka::do_action(valhalla::Options::route, map, waypoints, costing,
                                       {{"/costing_options/" + costing + "/" + exclude_parameter,
                                         exclude_parameter_value},
                                        {"/date_time/type", time_type},
                                        {"/date_time/value", "2025-07-21T12:00"}});
  gurka::assert::raw::expect_path(result, expected_names);
}

} // namespace

class ExclusionTest : public ::testing::TestWithParam<std::vector<std::string>> {
protected:
  static gurka::map map;
  static gurka::map mapNotAllowed;

  static void SetUpTestSuite() {

    map = gurka::buildtiles(layout, ways, {}, {}, "test/data/hard_exclude_bridge_tunnel_tolls",
                            {{"service_limits.allow_hard_exclusions", "true"}});
    mapNotAllowed =
        gurka::buildtiles(layout, ways, {}, {}, "test/data/hard_exclude_bridge_tunnel_tolls");
  }
};

gurka::map ExclusionTest::map = {};
gurka::map ExclusionTest::mapNotAllowed = {};

TEST_P(ExclusionTest, InTheMiddle) {
  check_result("0", {"I", "L"}, {"IA", "AJ", "JK", "KL"}, map, GetParam());
  check_result("1", {"I", "L"}, {"IA", "AJ", "JM", "MN", "NK", "KL"}, map, GetParam());
}

TEST_P(ExclusionTest, InTheBeginning) {
  check_result("0", {"E", "H"}, {"EF", "FG", "GH"}, map, GetParam());
  check_result("1", {"E", "H"}, {"EF", "FG", "GH"}, map, GetParam());
}

TEST_P(ExclusionTest, InTheEnd) {
  check_result("0", {"H", "E"}, {"GH", "FG", "EF"}, map, GetParam());
  try {
    check_result("1", {"H", "E"}, {"GH", "FG", "EF"}, map, GetParam());
    FAIL() << "Missing exception.";
  } catch (const valhalla_exception_t& err) { EXPECT_EQ(err.code, 442); } catch (...) {
    FAIL() << "Expected valhalla_exception_t.";
  };
}

TEST_P(ExclusionTest, InTheMiddleNotAllowed) {
  check_result("0", {"I", "L"}, {"IA", "AJ", "JK", "KL"}, mapNotAllowed, GetParam());
  check_result("1", {"I", "L"}, {"IA", "AJ", "JM", "MN", "NK", "KL"}, mapNotAllowed, GetParam());
}

TEST_P(ExclusionTest, InTheBeginningNotAllowed) {
  check_result("0", {"E", "H"}, {"EF", "FG", "GH"}, mapNotAllowed, GetParam());
  check_result("1", {"E", "H"}, {"EF", "FG", "GH"}, mapNotAllowed, GetParam());
}

TEST_P(ExclusionTest, InTheEndNotAllowed) {
  check_result("0", {"H", "E"}, {"GH", "FG", "EF"}, mapNotAllowed, GetParam());
  try {
    check_result("1", {"H", "E"}, {"GH", "FG", "EF"}, mapNotAllowed, GetParam());
    FAIL() << "Missing exception.";
  } catch (const valhalla_exception_t& err) { EXPECT_EQ(err.code, 442); } catch (...) {
    FAIL() << "Expected valhalla_exception_t.";
  };
}

TEST_P(ExclusionTest, Shortcut) {
  const std::string ascii_map = R"(
  A----B====C====D----E
  )";
  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "secondary"}}},
      {"CD", {{"highway", "secondary"}}},
      {"DE", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, grid_size_meters);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/hard_exclude_bridge_tunnel_tolls",
                               {{"service_limits.allow_hard_exclusions", "true"}});
  auto& hierarchy_limits = map.config.get_child("thor.bidirectional_astar.hierarchy_limits");
  hierarchy_limits.get_child("max_up_transitions.2").put_value(0);
  hierarchy_limits.get_child("expand_within_distance.2").put_value(200);
  check_result("0", {"A", "E"}, {"AB", "BC", "CD", "DE"}, map, GetParam());
  check_result("1", {"A", "E"}, {"AB", "BC", "CD", "DE"}, map, GetParam());
}

INSTANTIATE_TEST_SUITE_P(ExcludePropsTest, ExclusionTest, ::testing::ValuesIn([]() {
                           std::vector<std::vector<std::string>> values;
                           for (const auto& costing : kSupportedCostingModels) {
                             for (const auto& param : kExclusionParameters) {
                               for (uint32_t time_type = 0; time_type < 4; time_type++) {
                                 values.push_back({costing, param, std::to_string(time_type)});
                               }
                             }
                           }
                           return values;
                         }()));

TEST(MotorcycleMotorwayExclusions, PaidAndAllMotorwaysAreDistinctStrictExclusions) {
  const auto layout = gurka::detail::map_to_coordinates(R"(
A---B----P----Q----C---D
    |             |
    |             |
    |             |
    E-------------F

G-----H-------J-----K

L-----M-------N-----O

R---S==========T---U
)", 250.);
  const auto map = gurka::buildtiles(
      layout,
      {{"AB", {{"highway", "primary"}}},
       {"BPQC", {{"highway", "motorway"}, {"toll", "yes"}, {"oneway", "no"}}},
       {"CD", {{"highway", "primary"}}},
       {"BE", {{"highway", "primary"}}},
       {"EF", {{"highway", "primary"}, {"toll", "yes"}}},
       {"FC", {{"highway", "primary"}}},
       {"GHJK", {{"highway", "motorway"}, {"oneway", "no"}}},
       {"LMNO", {{"highway", "motorway"}, {"toll:motorcycle", "yes"}, {"oneway", "no"}}},
       {"RS", {{"highway", "primary"}}},
       {"ST", {{"highway", "motorway"}, {"toll", "yes"}, {"oneway", "no"}}},
       {"TU", {{"highway", "primary"}}}},
      {}, {}, "test/data/motorcycle_motorway_exclusions");
  for (const std::string costing : {"motorcycle", "motorcycle_curvy"}) {
    auto with_hard_ban = [&](const std::vector<std::string>& points, const std::string& flag) {
      const auto from = map.nodes.at(points[0]);
      const auto to = map.nodes.at(points[1]);
      std::ostringstream json;
      json << R"({"locations":[{"lat":)" << from.lat() << R"(,"lon":)" << from.lng()
           << R"(,"search_cutoff":40},{"lat":)" << to.lat() << R"(,"lon":)" << to.lng()
           << R"(,"search_cutoff":40}],"costing":")" << costing
           << R"(","costing_options":{")" << costing << R"(":{")" << flag
           << R"(":true,"city_fastest":true,"city_use_highways":1.0,"city_use_tolls":1.0}}})";
      return gurka::do_action(Options::route, map, json.str());
    };
    const auto legal = with_hard_ban({"A", "D"}, "exclude_paid_motorways");
    gurka::assert::raw::expect_path(legal, {"AB", "BE", "EF", "FC", "CD"});
    if (costing == "motorcycle") {
      const auto shortest = with_hard_ban({"A", "D"}, "shortest");
      gurka::assert::raw::expect_path(shortest, {"AB", "BPQC", "CD"});
      EXPECT_GT(legal.directions().routes(0).legs(0).summary().length(),
                1.30 * shortest.directions().routes(0).legs(0).summary().length());
      gurka::assert::raw::expect_path(with_hard_ban({"R", "U"}, "shortest"), {"RS", "ST", "TU"});
    }
    EXPECT_THROW(with_hard_ban({"R", "U"}, "exclude_paid_motorways"), valhalla_exception_t);
    gurka::assert::raw::expect_path(with_hard_ban({"D", "A"}, "exclude_paid_motorways"),
                                   {"CD", "FC", "EF", "BE", "AB"});
    EXPECT_THROW(with_hard_ban({"P", "D"}, "exclude_paid_motorways"), valhalla_exception_t);
    EXPECT_THROW(with_hard_ban({"A", "Q"}, "exclude_paid_motorways"), valhalla_exception_t);
    gurka::assert::raw::expect_path(with_hard_ban({"H", "J"}, "exclude_paid_motorways"), {"GHJK"});
    EXPECT_THROW(with_hard_ban({"H", "J"}, "exclude_motorways"), valhalla_exception_t);
    // Existing tiles don't encode motorcycle-specific toll tags. This is
    // deliberately not evidence of fee coverage beyond the generic bit.
    gurka::assert::raw::expect_path(with_hard_ban({"M", "N"}, "exclude_paid_motorways"), {"LMNO"});
    EXPECT_THROW(with_hard_ban({"M", "N"}, "exclude_motorways"), valhalla_exception_t);
  }
}
