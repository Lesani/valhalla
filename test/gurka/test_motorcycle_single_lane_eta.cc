#include "gurka.h"
#include "sif/costfactory.h"
#include "test.h"

#include <gtest/gtest.h>

using namespace valhalla;

namespace {
const gurka::nodelayout layout = gurka::detail::map_to_coordinates(R"(
A---------B

C---------D

E---------F

G---------H

I---------J

K---------L

M---------N

O---------P

Q---------R

S---------T

U---------V

W---------X
)", 100);

const gurka::ways ways = {
    {"AB", {{"highway", "tertiary"}, {"lanes", "1"}, {"maxspeed", "97"}}},
    {"CD", {{"highway", "tertiary"}, {"lanes", "2"}, {"maxspeed", "97"}}},
    {"EF", {{"highway", "tertiary"}, {"lanes", "1"}, {"oneway", "yes"}, {"maxspeed", "97"}}},
    {"GH", {{"highway", "tertiary"}, {"maxspeed", "97"}}},
    {"IJ", {{"highway", "tertiary"}, {"lanes", "1"}, {"maxspeed", "30"}}},
    {"KL", {{"highway", "primary"}, {"lanes", "1"}, {"maxspeed", "97"}}},
    {"MN", {{"highway", "tertiary"}, {"lanes", "1;2"}, {"maxspeed", "97"}}},
    {"OP", {{"highway", "tertiary"}, {"lanes", "1"}, {"surface", "gravel"},
            {"maxspeed", "97"}}},
    {"QR", {{"highway", "tertiary"}, {"lanes", "1"}, {"lanes:forward", "2"}, {"maxspeed", "97"}}},
    {"ST", {{"highway", "tertiary"}, {"lanes", "1"}, {"lanes:backward", "2"}, {"maxspeed", "97"}}},
    {"UV", {{"highway", "tertiary"}, {"lanes", "1"}, {"lanes:forward", "1"},
            {"lanes:backward", "1"}, {"maxspeed", "97"}}},
    {"WX", {{"highway", "tertiary"}, {"lanes", "1"}, {"lanes:forward", "16"}, {"maxspeed", "97"}}},
};

sif::Cost edge_cost(const sif::DynamicCost& costing,
                    const baldr::DirectedEdge& edge,
                    const baldr::GraphId& edge_id,
                    const baldr::graph_tile_ptr& tile) {
  uint8_t flow_sources = 0;
  return costing.EdgeCost(&edge, edge_id, tile, baldr::TimeInfo{}, flow_sources);
}
} // namespace

TEST(MotorcycleSingleLaneEta, AttributionAndElapsedTimeAreIndependentOfRouteWeight) {
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/motorcycle_single_lane_eta");
  baldr::GraphReader reader(map.config.get_child("mjolnir"));

  for (const auto& model : {Costing::motorcycle, Costing::motorcycle_curvy}) {
    for (bool shortest : {false, true}) {
      Costing request;
      request.set_type(model);
      request.mutable_options()->set_top_speed(120);
      request.mutable_options()->set_fixed_speed(97);
      request.mutable_options()->set_shortest(shortest);
      const auto costing = sif::CostFactory{}.Create(request);
      for (const auto& [from, to, flagged, expected_speed] :
           std::vector<std::tuple<std::string, std::string, bool, int>>{
               {"A", "B", true, 55}, {"B", "A", true, 55}, {"C", "D", false, 97},
               {"E", "F", false, 97}, {"G", "H", false, 97}, {"I", "J", true, 30},
               {"K", "L", true, 97}, {"M", "N", false, 97}, {"O", "P", true, 97},
               {"Q", "R", false, 97}, {"R", "Q", false, 97}, {"S", "T", false, 97},
               {"T", "S", false, 97}, {"U", "V", false, 97}, {"V", "U", false, 97},
               {"W", "X", false, 97}, {"X", "W", false, 97}}) {
        SCOPED_TRACE(from + to);
        const auto [id, ignored] = gurka::findEdgeByNodes(reader, layout, from, to);
        ASSERT_TRUE(id.is_valid());
        const auto tile = reader.GetGraphTile(id);
        const auto* edge = tile->directededge(id);
        EXPECT_EQ(edge->bidirectional_single_lane(), flagged);
        auto without_attribution = *edge;
        without_attribution.set_bidirectional_single_lane(false);
        const auto old_graph = edge_cost(*costing, without_attribution, id, tile);
        const auto updated = edge_cost(*costing, *edge, id, tile);
        EXPECT_FLOAT_EQ(updated.cost, old_graph.cost);
        EXPECT_NEAR(updated.secs, edge->length() * (3.6 / expected_speed), 0.001);
        EXPECT_NEAR(old_graph.secs, edge->length() * (3.6 / 97), 0.001);
      }
    }
  }
}

TEST(MotorcycleSingleLaneEta, RouterUsesCapOnTheSamePathInBothCostings) {
  const auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/motorcycle_single_lane_route");
  for (const auto* model : {"motorcycle", "motorcycle_curvy"}) {
    const auto narrow = gurka::do_action(Options::route, map, {"A", "B"}, model);
    const auto faster = gurka::do_action(Options::route, map, {"C", "D"}, model);
    const auto slower = gurka::do_action(Options::route, map, {"I", "J"}, model);
    gurka::assert::raw::expect_path(narrow, {"AB"});
    gurka::assert::raw::expect_path(faster, {"CD"});
    gurka::assert::raw::expect_path(slower, {"IJ"});
    const auto avg_speed = [](const Api& response) {
      const auto& summary = response.directions().routes(0).legs(0).summary();
      return summary.length() * 3600 / summary.time();
    };
    EXPECT_NEAR(avg_speed(narrow), 55, 0.5);
    EXPECT_GT(avg_speed(faster), 70);
    EXPECT_NEAR(avg_speed(slower), 30, 0.5);
  }
}
