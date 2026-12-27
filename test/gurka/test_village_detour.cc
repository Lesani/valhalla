// Patch 0058 (Vamoto #230): a route does not leave a road for a village beside
// it and rejoin the same road. The village street is made the cheaper way on
// purpose (the road past it is a slow, much longer bypass), so every case
// fails when the rule is off.
#include "gurka.h"
#include "test.h"

#include <gtest/gtest.h>

using namespace valhalla;

namespace {

// The B1 runs A-B-(bypass H-I)-C-D; the village street L2 is B-E-F-C with a grid of
// streets around it that makes the place built-up.
const std::string kMap = R"(
      H-----------------I
     /                   \
A---B----E----------F-----C---D
         |  |  |  | |
         P--Q--R--S-T
         |  |  |  | |
         U--V--W--X-Y
)";

gurka::ways ways(const std::string& bypass_class = "primary",
                 const gurka::ways::mapped_type& bypass_extra = {}) {
  gurka::ways w = {
      {"AB", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "100"}}},
      {"CD", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "100"}}},
      {"BHIC", {{"highway", bypass_class}, {"ref", "B1"}, {"maxspeed", "60"}}},
      {"BE", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"EF", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"FC", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"EPU", {{"highway", "residential"}}},
      {"PQRST", {{"highway", "residential"}}},
      {"UVWXY", {{"highway", "residential"}}},
      {"QV", {{"highway", "residential"}}},
      {"RW", {{"highway", "residential"}}},
      {"SX", {{"highway", "residential"}}},
      {"FTY", {{"highway", "residential"}}},
  };
  for (const auto& kv : bypass_extra) {
    w["BHIC"][kv.first] = kv.second;
  }
  return w;
}

// Density comes from the road length within 2 km; the fixture is one village,
// so the built-up value is set on the finished tiles.
gurka::map build(const gurka::ways& w, const std::string& name, uint32_t density = 4) {
  auto map = gurka::buildtiles(gurka::detail::map_to_coordinates(kMap, 100), w, {}, {},
                               VALHALLA_BUILD_DIR "test/data/village_detour_" + name);
  test::customize_edges(map.config, [density](const baldr::GraphId&, baldr::DirectedEdge& e) {
    e.set_density(density);
  });
  return map;
}

std::vector<std::string> roads(const gurka::map& map,
                               const std::vector<std::string>& stops,
                               const std::string& costing = "motorcycle_curvy") {
  const auto result = gurka::do_action(Options::route, map, stops, costing,
                                       {{"/costing_options/" + costing + "/use_highways", "1.0"}});
  std::vector<std::string> out;
  for (const auto& leg : result.trip().routes(0).legs()) {
    for (const auto& node : leg.node()) {
      if (node.has_edge() && node.edge().name_size() > 0 &&
          (out.empty() || out.back() != node.edge().name(0).value())) {
        out.push_back(node.edge().name(0).value());
      }
    }
  }
  return out;
}

const std::vector<std::string> kRoadOnly{"AB", "BHIC", "CD"};
const std::vector<std::string> kRoadOnlyBack{"CD", "BHIC", "AB"};
const std::vector<std::string> kThroughVillage{"AB", "BE", "EF", "FC", "CD"};

} // namespace

TEST(VillageDetour, StaysOnTheRoadInBothDirectionsAndBothCostings) {
  const auto map = build(ways(), "plain");
  for (const auto& costing : {"motorcycle", "motorcycle_curvy"}) {
    EXPECT_EQ(roads(map, {"A", "D"}, costing), kRoadOnly) << costing;
    EXPECT_EQ(roads(map, {"D", "A"}, costing), kRoadOnlyBack) << costing;
  }
}

TEST(VillageDetour, OpenCountryRoadIsNoVillage) {
  // The control: the same roads without a village take the shorter way, so
  // the case above is the rule and not the costs.
  const auto map = build(ways(), "country", 0);
  EXPECT_EQ(roads(map, {"A", "D"}), kThroughVillage);
}

TEST(VillageDetour, AStopInTheVillageKeepsItsWay) {
  const auto map = build(ways(), "stop");
  EXPECT_EQ(roads(map, {"A", "E", "D"}), kThroughVillage);
  EXPECT_EQ(roads(map, {"A", "F"}), (std::vector<std::string>{"AB", "BE", "EF"}));
}

TEST(VillageDetour, AClosedOrTolledOrRougherBypassKeepsTheVillage) {
  EXPECT_EQ(roads(build(ways("primary", {{"motor_vehicle", "no"}}), "closed"), {"A", "D"}),
            kThroughVillage);
  EXPECT_EQ(roads(build(ways("primary", {{"toll", "yes"}}), "toll"), {"A", "D"}), kThroughVillage);
  EXPECT_EQ(roads(build(ways("primary", {{"surface", "gravel"}}), "rough"), {"A", "D"}),
            kThroughVillage);
}

TEST(VillageDetour, TimeAndLengthMatchTheRoadRidden) {
  const auto map = build(ways(), "cost");
  const auto route = gurka::do_action(Options::route, map, {"A", "D"}, "motorcycle_curvy");
  const auto& leg = route.trip().routes(0).legs(0);
  double km = 0;
  double last = 0;
  for (const auto& node : leg.node()) {
    EXPECT_GE(node.cost().elapsed_cost().seconds(), last);
    last = node.cost().elapsed_cost().seconds();
    km += node.has_edge() ? node.edge().length_km() : 0;
  }
  EXPECT_NEAR(route.directions().routes(0).legs(0).summary().length(), km, 0.01);
  EXPECT_GT(last, km / 100 * 3600);
}

TEST(VillageDetour, ATurnBanOverSeveralRoadsKeepsTheVillage) {
  // No way from AB over the bypass into CD: the ban starts before the swap and
  // ends after it.
  const gurka::relations bans = {{{{gurka::way_member, "AB", "from"},
                                   {gurka::way_member, "BHIC", "via"},
                                   {gurka::way_member, "CD", "to"}},
                                  {{"type", "restriction"}, {"restriction", "no_straight_on"}}}};
  auto map = gurka::buildtiles(gurka::detail::map_to_coordinates(kMap, 100), ways(), {}, bans,
                               VALHALLA_BUILD_DIR "test/data/village_detour_ban");
  test::customize_edges(map.config, [](const baldr::GraphId&, baldr::DirectedEdge& e) {
    e.set_density(4);
  });
  EXPECT_EQ(roads(map, {"A", "D"}), kThroughVillage);
  EXPECT_EQ(roads(map, {"D", "A"}), kRoadOnlyBack);
}

namespace {

// The start G meets the B1 at J. The way right goes over the trunk bypass J-K;
// a profile that stays off big roads turns left, then back through the village
// N-M-K. No stretch of that route can be swapped: it needs the second search.
const std::string kTurnBackMap = R"(
L-----N--J---------------K-----D-----Z
      |  G               |
      M------------------O
      |   |    |    |    |
      P---Q----R----S----T
)";

gurka::map turn_back_map(const std::string& name) {
  const gurka::ways w = {
      {"LN", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "80"}}},
      {"NJ", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "80"}}},
      {"JK", {{"highway", "trunk"}, {"ref", "B1"}, {"maxspeed", "80"}}},
      {"KD", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "80"}}},
      {"DZ", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "80"}}},
      {"GJ", {{"highway", "tertiary"}}},
      {"NM", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"MO", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"OK", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"MPQRSTO", {{"highway", "residential"}}},
  };
  auto map = gurka::buildtiles(gurka::detail::map_to_coordinates(kTurnBackMap, 100), w, {}, {},
                               VALHALLA_BUILD_DIR "test/data/village_detour_" + name);
  test::customize_edges(map.config, [](const baldr::GraphId&, baldr::DirectedEdge& e) {
    e.set_density(4);
  });
  return map;
}

std::vector<std::string> off_big_roads(const gurka::map& map,
                                       const std::vector<std::string>& stops,
                                       const std::string& type) {
  const auto result =
      gurka::do_action(Options::route, map, stops, "motorcycle_curvy",
                       {{"/costing_options/motorcycle_curvy/use_highways", "0.0"}}, {}, nullptr, type);
  std::vector<std::string> out;
  for (const auto& leg : result.trip().routes(0).legs()) {
    for (const auto& node : leg.node()) {
      if (node.has_edge() && (out.empty() || out.back() != node.edge().name(0).value())) {
        out.push_back(node.edge().name(0).value());
      }
    }
  }
  return out;
}

} // namespace

TEST(VillageDetour, ARouteThatTurnsBackThroughTheVillageIsSearchedAgain) {
  const auto map = turn_back_map("turn_back");
  EXPECT_EQ(off_big_roads(map, {"G", "Z"}, "break"),
            (std::vector<std::string>{"GJ", "B1", "KD", "DZ"}));
}

TEST(VillageDetour, TheSecondSearchKeepsAThroughPoint) {
  const auto map = turn_back_map("through");
  EXPECT_EQ(off_big_roads(map, {"G", "D", "Z"}, "through"),
            (std::vector<std::string>{"GJ", "B1", "KD", "DZ"}));
}

// A loop's gate is a line across the shape. This one crosses the street through
// the village and the bypass; the street is cheaper, and the leg would end there.
TEST(VillageDetour, AGateBesideTheRoadIsCrossedOnTheRoad) {
  const auto map = build(ways(), "gate");
  const auto gate = map.nodes.at("E").PointAlongSegment(map.nodes.at("F"), 0.5);
  for (const auto& lookahead : {0u, 3u}) {
    const auto at = [](const midgard::PointLL& ll) {
      return R"({"lat":)" + std::to_string(ll.lat()) + R"(,"lon":)" + std::to_string(ll.lng());
    };
    const auto request =
        R"({"locations":[)" + at(map.nodes.at("A")) + "}," + at(gate) +
        R"(,"type":"through","gate_heading":90,"gate_radius":800},)" + at(map.nodes.at("D")) +
        R"(}],"costing":"motorcycle_curvy","costing_options":{"motorcycle_curvy":{)" +
        R"("use_highways":1.0,"gate_lookahead":)" + std::to_string(lookahead) + "}}}";
    const auto result = gurka::do_action(Options::route, map, request);
    std::vector<std::string> out;
    for (const auto& leg : result.trip().routes(0).legs()) {
      for (const auto& node : leg.node()) {
        if (node.has_edge() && (out.empty() || out.back() != node.edge().name(0).value())) {
          out.push_back(node.edge().name(0).value());
        }
      }
    }
    EXPECT_EQ(out, lookahead == 0 ? kThroughVillage : kRoadOnly) << "lookahead " << lookahead;
  }
}

namespace {

// The B1 goes straight from B to C. The other way B-E-...-F-C has the village
// E-F and then more than 2 km of country road, in bends or straight.
const std::string kTwistyMap = R"(
A--B--------------------------C--D
   |      1   3   5   7       |
   |     / \ / \ / \ / \      |
   E----F   2   4   6   8-----H
)";
const std::string kStraightMap = R"(
A--B---------------------------------C--D
   |                                 |
   |                                 |
   E----F--1--2--3--4--5--6--7--8----H
)";

gurka::map country_map(const std::string& art,
                       const std::string& name,
                       uint32_t village = 4,
                       const std::string& country_speed = "100") {
  const gurka::ways w = {
      {"AB", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "100"}}},
      {"BC", {{"highway", "trunk"}, {"ref", "B1"}, {"maxspeed", "60"}}},
      {"CD", {{"highway", "primary"}, {"ref", "B1"}, {"maxspeed", "100"}}},
      {"BE", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"EF", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"F12345678", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", country_speed}}},
      {"8H", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
      {"HC", {{"highway", "secondary"}, {"ref", "L2"}, {"maxspeed", "50"}}},
  };
  auto map = gurka::buildtiles(gurka::detail::map_to_coordinates(art, 100), w, {}, {},
                               VALHALLA_BUILD_DIR "test/data/village_detour_" + name);
  test::customize_edges(map.config, [village](const baldr::GraphId&, baldr::DirectedEdge& e) {
    e.set_density(e.classification() == baldr::RoadClass::kSecondary ? village : 0);
  });
  return map;
}

bool takes_the_country_road(const gurka::map& map,
                            const std::string& alpha,
                            const std::vector<std::string>& stops = {"A", "D"}) {
  const auto result = gurka::do_action(Options::route, map, stops, "motorcycle_curvy",
                                       {{"/costing_options/motorcycle_curvy/curvy_alpha", alpha},
                                        {"/costing_options/motorcycle_curvy/use_highways", "0.0"}});
  for (const auto& node : result.trip().routes(0).legs(0).node()) {
    for (const auto& name : node.edge().name()) {
      if (name.value() == "L2") {
        return true;
      }
    }
  }
  return false;
}

} // namespace

TEST(VillageDetour, OnlyARiderWhoSeeksBendsKeepsALongTwistyCountryStretch) {
  const auto twisty = country_map(kTwistyMap, "twisty");
  EXPECT_TRUE(takes_the_country_road(twisty, "0.95"));
  EXPECT_TRUE(takes_the_country_road(twisty, "0.95", {"D", "A"}));
  EXPECT_FALSE(takes_the_country_road(twisty, "0.6"));
  // A 60 km/h road through a town is no country road.
  EXPECT_FALSE(takes_the_country_road(country_map(kTwistyMap, "twisty_town", 4, "60"), "0.95"));
  EXPECT_FALSE(takes_the_country_road(country_map(kStraightMap, "straight"), "0.95"));
  // The control: without a village that way is the cheaper one.
  EXPECT_TRUE(takes_the_country_road(country_map(kStraightMap, "straight_open", 0), "0.95"));
}
