#ifndef VALHALLA_THOR_VILLAGE_DETOUR_H_
#define VALHALLA_THOR_VILLAGE_DETOUR_H_

#include <valhalla/baldr/graphreader.h>
#include <valhalla/baldr/time_info.h>
#include <valhalla/sif/dynamiccost.h>
#include <valhalla/thor/pathinfo.h>

#include <cstdint>
#include <vector>

namespace valhalla {
namespace thor {

// Patch 0058 (Vamoto #230), owner ruling 2026-12-27: a route must not leave a
// road just to ride through a village and rejoin the same road. This holds for
// every motorcycle profile.
//
// No edge cost can say this: whether a village street is a detour depends on
// where the route comes from and goes to. Pricing village streets up instead
// moved 11-31 % of all kilometres and left most of the detours in place.

// A detour rejoins its road within this distance.
constexpr float kVillageDetourMaxM = 8000.0f;
// Share of the detour that must be village road, and the least of it that counts.
constexpr float kVillageDetourShare = 1.0f / 3.0f;
constexpr float kVillageDetourMinM = 100.0f;
// The road itself may be this much longer than the detour, plus a fixed slack.
constexpr float kVillageDetourRoadRatio = 1.5f;
constexpr float kVillageDetourRoadSlackM = 500.0f;
// Patch 0059, owner ruling 2026-12-27: a rider who seeks bends (Twisty Hunter)
// keeps a detour with this much paved country road, when that country road turns
// at least this many degrees per km and this much more than the road itself.
constexpr float kTwistyCountryMinM = 2000.0f;
constexpr float kTwistyCountryDegPerKm = 100.0f;
constexpr float kTwistyCountryRatio = 1.5f;
// A slower road in a built-up place is no country road. Density alone does not
// say so: a 100 km/h road in a settled valley has 2 or 3.
constexpr uint32_t kCountryMinSpeedKph = 70;
// Village road: built-up (road density) and at most this speed, or a
// residential, living or service street there.
constexpr uint32_t kVillageMaxSpeedKph = 50;
constexpr uint32_t kVillageMinDensity = 2;

// The road, and a leg searched again with a village closed, may take this much
// longer than what it replaces.
constexpr float kVillageDetourTimeRatio = 1.1f;
constexpr float kVillageDetourTimeSlackS = 120.0f;

struct VillageDetours {
  // False when the path could not be read, costed or fully checked.
  bool ok = false;
  uint32_t removed = 0;
  // Village edges of the detours that stay although the road runs past them:
  // the route turns back on the road, or may not turn along it there. Only
  // another search can avoid those.
  std::vector<baldr::GraphId> left;
  // Edges of the detours that stay for their twisty country stretch (patch
  // 0059). Another search may not lose them.
  std::vector<baldr::GraphId> kept;
};

// What a second search must not add to a leg.
struct PathTraits {
  float doubled_back_m = 0.0f; // on a road the path also rides the other way
  float ferry_m = 0.0f;
  float toll_m = 0.0f;
  float motorway_m = 0.0f;
  float preferred_m = 0.0f; // the rider's own trails: this one must not fall
};
PathTraits path_traits(const std::vector<PathInfo>& path,
                       baldr::GraphReader& reader,
                       const sif::DynamicCost& costing);

/**
 * Puts a finished path back on the road wherever it left that road for a
 * village and rejoined it. The first and the last edge never change, so a
 * start, a stop or a destination in the village keeps its route.
 *
 * A stretch stays as it is when the road between the two points cannot be
 * ridden (closed, avoided, restricted), is a motorway or tolled where the
 * detour is not, is rougher, runs through as much village itself, or would
 * drop a preferred trail or ride a road twice. It also stays for a rider who
 * seeks bends when it has a long twisty country stretch (patch 0059).
 *
 * `recost` computes the cost and time of the path again even when nothing
 * changed (the path comes from a search with other costs).
 */
VillageDetours remove_village_detours(std::vector<PathInfo>& path,
                                baldr::GraphReader& reader,
                                const sif::DynamicCost& costing,
                                float source_pct,
                                float target_pct,
                                const baldr::TimeInfo& time_info,
                                      bool invariant,
                                      bool recost = false);

/**
 * Does the route leave its road for a village and rejoin it across the joint
 * of two legs: a loop's gate that `leg` crosses beside the road, with the road
 * itself running past the village? `ahead` is the next leg from that crossing.
 */
bool village_detour_across(const std::vector<PathInfo>& leg,
                           const std::vector<PathInfo>& ahead,
                           baldr::GraphReader& reader,
                           const sif::DynamicCost& costing);

} // namespace thor
} // namespace valhalla

#endif // VALHALLA_THOR_VILLAGE_DETOUR_H_
