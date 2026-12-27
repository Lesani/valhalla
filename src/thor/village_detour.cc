#include "thor/village_detour.h"
#include "baldr/complexrestriction.h"
#include "baldr/directededge.h"
#include "baldr/edgeinfo.h"
#include "midgard/logging.h"
#include "midgard/pointll.h"
#include "sif/recost.h"
#include "sif/scenic_cost_helpers.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <queue>
#include <string>
#include <tuple>
#include <unordered_set>

using namespace valhalla::baldr;
using namespace valhalla::sif;

namespace valhalla {
namespace thor {
namespace {

// Labels all road searches of one leg may use together. One search follows a few
// kilometres of one road; this bounds a long leg through many towns.
constexpr size_t kMaxRoadLabels = 20000;
// Edges replayed on each side of a swap for turn bans over several roads: the
// longest one the tiles can hold.
constexpr size_t kReplayEdges = baldr::kMaxViasPerRestriction + 2;
// A road may lose its number for a short piece (a junction, a shared bridge):
// such edges count this many times their length, and at most this share of the
// way may be off the road.
constexpr float kOffRoadWeight = 5.0f;
constexpr float kMaxOffRoadShare = 0.1f;
// A way that is this far along and then this close to where it began has
// turned back (on a divided road the two directions are different edges).
constexpr float kTurnBackAfterM = 200.0f;
constexpr float kTurnBackWithinM = 60.0f;

struct EdgeFacts {
  std::vector<std::string> refs; // route numbers
  GraphId end_node;
  float length = 0.0f;
  float secs = 0.0f;
  baldr::RoadClass road_class = baldr::RoadClass::kServiceOther;
  baldr::Surface surface = baldr::Surface::kPavedSmooth;
  bool link = false;
  bool roundabout = false;
  bool village = false;
  bool town = false; // built-up and slow, village or not: no country road
  bool toll = false;
  bool shortcut = false;
  bool ends_restriction = false;
  bool ferry = false;
  bool minor = false; // residential, living, service: never a gap in a road
};

EdgeFacts facts_of(const DirectedEdge* edge, const graph_tile_ptr& tile, bool with_village) {
  EdgeFacts f;
  const auto info = tile->edgeinfo(edge);
  for (const auto& name : info.GetNamesAndTypes()) {
    if (std::get<1>(name)) {
      f.refs.push_back(std::get<0>(name));
    }
  }
  f.end_node = edge->endnode();
  f.length = static_cast<float>(edge->length());
  f.secs = f.length * 3.6f / static_cast<float>(std::max<uint32_t>(edge->speed(), 1));
  f.road_class = edge->classification();
  f.surface = edge->surface();
  f.link = is_link(edge->use());
  f.roundabout = edge->roundabout();
  f.toll = edge->toll();
  f.shortcut = edge->is_shortcut();
  f.ends_restriction = (edge->end_restriction() & kMotorcycleAccess) != 0;
  f.minor = is_minor_road(edge->classification(), edge->use()) || edge->use() == Use::kTrack;
  f.ferry = edge->use() == Use::kFerry || edge->use() == Use::kRailFerry;
  if (with_village && edge->density() >= kVillageMinDensity) {
    const uint32_t limit = info.speed_limit() > 0 ? info.speed_limit() : edge->speed();
    const bool minor = is_minor_road(edge->classification(), edge->use());
    f.town = minor || limit < kCountryMinSpeedKph;
    f.village = !f.link && !f.ferry && f.road_class != baldr::RoadClass::kMotorway &&
                (minor || limit <= kVillageMaxSpeedKph);
  }
  return f;
}

bool shares_ref(const EdgeFacts& a, const EdgeFacts& b) {
  return std::any_of(a.refs.begin(), a.refs.end(), [&b](const std::string& r) {
    return std::find(b.refs.begin(), b.refs.end(), r) != b.refs.end();
  });
}

// A numbered road a rider follows: motorway to tertiary, no link.
bool is_road(const EdgeFacts& f) {
  return !f.refs.empty() && !f.link && !f.shortcut &&
         static_cast<uint32_t>(f.road_class) <= static_cast<uint32_t>(baldr::RoadClass::kTertiary);
}

float village_m(const std::vector<EdgeFacts>& edges, size_t begin, size_t end) {
  float m = 0.0f;
  for (size_t k = begin; k < end; ++k) {
    m += edges[k].village ? edges[k].length : 0.0f;
  }
  return m;
}

// The way from `from` to `to` that stays on the road of `from`: its numbered
// edges, the links and roundabouts between them, and short unnumbered gaps. At
// most `max_m` between the two edges. Empty when there is none. `any_turn` asks
// only whether the road is there: it may turn back and ignore turn bans.
std::vector<GraphId> along_road(const GraphId& from,
                                const EdgeFacts& road,
                                const GraphId& to,
                                float max_m,
                                GraphReader& reader,
                                const DynamicCost& costing,
                                bool any_turn,
                                size_t& budget) {
  std::vector<PathEdgeLabel> labels;
  using Entry = std::pair<float, uint32_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  std::unordered_set<uint64_t> settled;
  graph_tile_ptr tile;

  const auto add = [&](uint32_t predecessor, const GraphId& id, const DirectedEdge* edge, float m,
                       uint8_t restriction_idx) {
    labels.emplace_back(predecessor, id, edge, Cost{}, m, costing.travel_mode(),
                        static_cast<uint32_t>(m), Cost{}, restriction_idx, true, false,
                        InternalTurn::kNoTurn);
    queue.emplace(m, static_cast<uint32_t>(labels.size() - 1));
    budget -= budget > 0 ? 1 : 0;
  };

  const auto* first = reader.directededge(from, tile);
  if (first == nullptr) {
    return {};
  }
  add(kInvalidLabel, from, first, 0.0f, kInvalidRestriction);

  while (!queue.empty() && budget > 0) {
    const auto [m, index] = queue.top();
    queue.pop();
    const PathEdgeLabel pred = labels[index];
    if (!settled.insert(pred.edgeid()).second) {
      continue;
    }
    if (pred.edgeid() == to) {
      std::vector<GraphId> ids;
      for (uint32_t k = labels[index].predecessor(); k != kInvalidLabel && k != 0;
           k = labels[k].predecessor()) {
        ids.push_back(labels[k].edgeid());
      }
      std::reverse(ids.begin(), ids.end());
      return ids;
    }

    // The end node on its own level and on the levels it connects to.
    const GraphId node_id = pred.endnode();
    graph_tile_ptr node_tile = reader.GetGraphTile(node_id);
    if (!node_tile) {
      continue;
    }
    const NodeInfo* node = node_tile->node(node_id);
    if (!costing.Allowed(node)) {
      continue;
    }
    std::vector<GraphId> nodes{node_id};
    for (const auto& transition : node_tile->GetNodeTransitions(node)) {
      nodes.push_back(transition.endnode());
    }
    for (const auto& n : nodes) {
      const graph_tile_ptr t = reader.GetGraphTile(n);
      if (!t) {
        continue;
      }
      const NodeInfo* info = t->node(n);
      GraphId id(n.tileid(), n.level(), info->edge_index());
      for (const auto& edge : t->GetDirectedEdges(info)) {
        const GraphId edge_id = id;
        ++id;
        if (edge.is_shortcut() || settled.count(edge_id) != 0) {
          continue;
        }
        const EdgeFacts f = facts_of(&edge, t, false);
        if (f.ferry) {
          continue;
        }
        const bool on_road = shares_ref(road, f) || f.roundabout || f.link;
        if (!on_road && f.minor && edge_id != to) {
          continue;
        }
        const float length =
            edge_id == to ? 0.0f : f.length * (on_road ? 1.0f : kOffRoadWeight);
        if (m + length > max_m) {
          continue;
        }
        uint8_t restriction_idx = kInvalidRestriction;
        uint8_t destonly_mask = 0;
        const bool allowed = any_turn ? costing.Allowed(&edge, t) && !costing.IsUserAvoidEdge(edge_id)
                                      : costing.Allowed(&edge, false, pred, t, edge_id, 0, 0,
                                                        restriction_idx, destonly_mask);
        // A restriction by the hour: the time of arrival is not known here.
        if (!allowed || restriction_idx != kInvalidRestriction) {
          continue;
        }
        add(index, edge_id, &edge, m + length, restriction_idx);
      }
    }
  }
  return {};
}

// Degrees a way turns, on points every kStepM along it so that the detail of the
// drawing does not count.
class Turning {
public:
  void add(const DirectedEdge* edge, const graph_tile_ptr& tile) {
    auto shape = tile->edgeinfo(edge).shape();
    if (!edge->forward()) {
      std::reverse(shape.begin(), shape.end());
    }
    for (const auto& p : shape) {
      if (!has_point_) {
        sample_ = point_ = p;
        to_next_ = kStepM;
        has_point_ = true;
        continue;
      }
      const double d = point_.Distance(p);
      double at = to_next_; // of the next sample on this piece
      for (; at <= d; at += kStepM) {
        // Straight between the two: PointAlongSegment fails on points a few
        // centimetres apart.
        const double f = at / d;
        sample({point_.lng() + (p.lng() - point_.lng()) * f,
                point_.lat() + (p.lat() - point_.lat()) * f});
      }
      to_next_ = at - d;
      point_ = p;
    }
    m_ += static_cast<float>(edge->length());
  }
  // The next edge does not follow the last one.
  void gap() {
    has_point_ = has_heading_ = false;
  }
  float deg_per_km() const {
    return m_ > 0.0f ? degrees_ / m_ * 1000.0f : 0.0f;
  }

private:
  void sample(const midgard::PointLL& next) {
    const float heading = static_cast<float>(sample_.Heading(next));
    if (has_heading_) {
      const float turn = std::fabs(heading - heading_);
      degrees_ += std::min(turn, 360.0f - turn);
    }
    heading_ = heading;
    has_heading_ = true;
    sample_ = next;
  }

  static constexpr double kStepM = 25.0;
  midgard::PointLL sample_; // the last sample
  midgard::PointLL point_;  // the last point of the shape
  double to_next_ = kStepM; // from point_ to the next sample
  bool has_point_ = false;
  bool has_heading_ = false;
  float heading_ = 0.0f;
  float degrees_ = 0.0f;
  float m_ = 0.0f;
};

// Patch 0059: is the country part of the detour path[begin, end) long and
// clearly more twisty than the road?
bool twisty_country(const std::vector<GraphId>& road_ids,
                    const std::vector<PathInfo>& path,
                    const std::vector<EdgeFacts>& edges,
                    size_t begin,
                    size_t end,
                    GraphReader& reader) {
  const auto country = [&edges](size_t k) {
    return !edges[k].village && !edges[k].town && !edges[k].link && edges[k].surface < baldr::Surface::kCompacted;
  };
  float country_m = 0.0f;
  for (size_t k = begin; k < end; ++k) {
    country_m += country(k) ? edges[k].length : 0.0f;
  }
  if (country_m < kTwistyCountryMinM) {
    return false;
  }
  graph_tile_ptr tile;
  Turning detour;
  for (size_t k = begin; k < end; ++k) {
    const auto* edge = country(k) ? reader.directededge(path[k].edgeid, tile) : nullptr;
    if (edge != nullptr) {
      detour.add(edge, tile);
    } else {
      detour.gap();
    }
  }
  if (detour.deg_per_km() < kTwistyCountryDegPerKm) {
    return false;
  }
  Turning road;
  for (const auto& id : road_ids) {
    const auto* edge = reader.directededge(id, tile);
    if (edge != nullptr) {
      road.add(edge, tile);
    }
  }
  return detour.deg_per_km() >= kTwistyCountryRatio * road.deg_per_km();
}

// May `road` replace the detour path[begin, end)?
bool better_than_detour(const std::vector<GraphId>& road_ids,
                        const std::vector<EdgeFacts>& road,
                        const std::vector<PathInfo>& path,
                        const std::vector<EdgeFacts>& edges,
                        size_t begin,
                        size_t end,
                        GraphReader& reader,
                        const DynamicCost& costing,
                        bool timed,
                        bool any_turn) {
  const auto worst_surface = [](auto first, auto last) {
    uint32_t s = 0;
    for (; first != last; ++first) {
      s = std::max(s, static_cast<uint32_t>(first->surface));
    }
    return s;
  };
  const auto detour_first = edges.begin() + begin;
  const auto detour_last = edges.begin() + end;
  const auto has = [](auto first, auto last, auto pred) { return std::any_of(first, last, pred); };
  const auto motorway = [](const EdgeFacts& f) { return f.road_class == baldr::RoadClass::kMotorway; };
  const auto toll = [](const EdgeFacts& f) { return f.toll; };
  if ((has(road.begin(), road.end(), motorway) && !motorway(edges[begin - 1])) ||
      (has(road.begin(), road.end(), toll) && !has(detour_first, detour_last, toll)) ||
      worst_surface(road.begin(), road.end()) > worst_surface(detour_first, detour_last)) {
    return false;
  }
  float road_m = 0.0f;
  float off_road_m = 0.0f;
  for (const auto& f : road) {
    road_m += f.length;
    off_road_m += shares_ref(edges[begin - 1], f) || f.roundabout || f.link ? 0.0f : f.length;
  }
  if (off_road_m > kMaxOffRoadShare * road_m) {
    return false;
  }
  const auto secs = [](auto first, auto last) {
    float s = 0.0f;
    for (; first != last; ++first) {
      s += first->secs;
    }
    return s;
  };
  if (secs(road.begin(), road.end()) >
      kVillageDetourTimeRatio * secs(detour_first, detour_last) + kVillageDetourTimeSlackS) {
    return false;
  }
  if (2.0f * village_m(road, 0, road.size()) >= village_m(edges, begin, end)) {
    return false;
  }
  // The detour rides a preferred trail the road does not.
  const auto preferred = [&costing](const GraphId& id) { return costing.IsPreferredEdge(id); };
  const bool trail =
      std::any_of(path.begin() + begin, path.begin() + end,
                  [&preferred](const PathInfo& p) { return preferred(p.edgeid); });
  if (trail && !std::all_of(road_ids.begin(), road_ids.end(), preferred)) {
    return false;
  }
  if (any_turn) {
    return true;
  }
  // Nor one the rest of the route rides, in either direction.
  std::unordered_set<uint64_t> kept;
  for (size_t k = 0; k < path.size(); ++k) {
    if (k < begin || k >= end) {
      kept.insert(path[k].edgeid);
    }
  }
  for (const auto& id : road_ids) {
    if (kept.count(id) != 0 || kept.count(reader.GetOpposingEdgeId(id)) != 0 ||
        costing.IsReusedEdge(id)) {
      return false;
    }
  }
  // Turn bans over several roads that the new edges are part of.
  std::vector<GraphId> around;
  for (size_t k = begin - std::min(begin, kReplayEdges); k < begin; ++k) {
    around.push_back(path[k].edgeid);
  }
  around.insert(around.end(), road_ids.begin(), road_ids.end());
  for (size_t k = end; k < std::min(path.size(), end + kReplayEdges); ++k) {
    around.push_back(path[k].edgeid);
  }
  std::vector<PathEdgeLabel> labels;
  graph_tile_ptr tile;
  for (const auto& id : around) {
    const auto* edge = reader.directededge(id, tile);
    if (edge == nullptr) {
      return false;
    }
    if (!labels.empty() && (edge->end_restriction() & kMotorcycleAccess) != 0 &&
        (timed || costing.Restricted(edge, labels.back(), labels, tile, id, true))) {
      return false;
    }
    labels.emplace_back(labels.empty() ? kInvalidLabel : static_cast<uint32_t>(labels.size() - 1), id,
                        edge, Cost{}, 0.0f, costing.travel_mode(), 0, Cost{}, kInvalidRestriction,
                        true, false, InternalTurn::kNoTurn);
  }
  return true;
}

// Where a route that leaves the road of edge `i` after it is back on it, with a
// village in between, and how long that detour is; {0, 0} when it is none.
std::pair<size_t, float> village_stretch(const std::vector<EdgeFacts>& edges, size_t i) {
  if (!is_road(edges[i]) || shares_ref(edges[i], edges[i + 1])) {
    return {0, 0.0f};
  }
  size_t j = i + 1;
  float detour_m = 0.0f;
  while (j < edges.size() && detour_m <= kVillageDetourMaxM &&
         !(is_road(edges[j]) && shares_ref(edges[i], edges[j]))) {
    if (edges[j].ferry || edges[j].shortcut) {
      return {0, 0.0f};
    }
    detour_m += edges[j].length;
    ++j;
  }
  if (j >= edges.size() || detour_m > kVillageDetourMaxM) {
    return {0, 0.0f};
  }
  const float village = village_m(edges, i + 1, j);
  if (village < kVillageDetourMinM || village < kVillageDetourShare * detour_m) {
    return {0, 0.0f};
  }
  return {j, detour_m};
}

} // namespace

bool village_detour_across(const std::vector<PathInfo>& leg,
                           const std::vector<PathInfo>& ahead,
                           GraphReader& reader,
                           const DynamicCost& costing) {
  if (leg.empty() || ahead.empty()) {
    return false;
  }
  // The last and the first kilometres around the joint; it is one edge.
  const float leg_end = leg.back().path_distance;
  auto from = leg.end();
  while (from != leg.begin() && std::prev(from)->path_distance >= leg_end - kVillageDetourMaxM) {
    --from;
  }
  std::vector<PathInfo> path(from == leg.begin() ? from : std::prev(from), leg.end());
  const size_t joint = path.size() - 1;
  for (const auto& p : ahead) {
    if (path.back().edgeid != p.edgeid) {
      path.push_back(p);
    }
    if (p.path_distance > kVillageDetourMaxM) {
      break;
    }
  }
  graph_tile_ptr tile;
  std::vector<EdgeFacts> edges;
  for (const auto& p : path) {
    const auto* edge = reader.directededge(p.edgeid, tile);
    if (edge == nullptr) {
      return false;
    }
    edges.push_back(facts_of(edge, tile, true));
  }
  size_t budget = kMaxRoadLabels;
  for (size_t i = 0; i < joint; ++i) {
    const auto [j, detour_m] = village_stretch(edges, i);
    if (j <= joint) {
      continue;
    }
    // Any way along the road counts, one that turns back too: the leg to the
    // next crossing is a search of its own.
    const auto ids = along_road(path[i].edgeid, edges[i], path[j].edgeid,
                                kVillageDetourRoadRatio * detour_m + kVillageDetourRoadSlackM, reader,
                                costing, true, budget);
    std::vector<EdgeFacts> road;
    for (const auto& id : ids) {
      const auto* edge = reader.directededge(id, tile);
      if (edge == nullptr) {
        return false;
      }
      road.push_back(facts_of(edge, tile, true));
    }
    if (!ids.empty() &&
        better_than_detour(ids, road, path, edges, i + 1, j, reader, costing, false, true) &&
        !(costing.SeeksBends() && twisty_country(ids, path, edges, i + 1, j, reader))) {
      return true;
    }
  }
  return false;
}

PathTraits path_traits(const std::vector<PathInfo>& path,
                       GraphReader& reader,
                       const DynamicCost& costing) {
  PathTraits traits;
  std::unordered_set<uint64_t> ridden;
  graph_tile_ptr tile;
  for (const auto& p : path) {
    const auto* edge = reader.directededge(p.edgeid, tile);
    if (edge == nullptr) {
      continue;
    }
    const float m = static_cast<float>(edge->length());
    traits.doubled_back_m += ridden.count(reader.GetOpposingEdgeId(p.edgeid)) != 0 ? m : 0.0f;
    traits.ferry_m += edge->use() == Use::kFerry || edge->use() == Use::kRailFerry ? m : 0.0f;
    traits.toll_m += edge->toll() ? m : 0.0f;
    traits.motorway_m += edge->classification() == baldr::RoadClass::kMotorway ? m : 0.0f;
    traits.preferred_m += costing.IsPreferredEdge(p.edgeid) ? m : 0.0f;
    ridden.insert(p.edgeid);
  }
  return traits;
}

VillageDetours remove_village_detours(std::vector<PathInfo>& path,
                                GraphReader& reader,
                                const DynamicCost& costing,
                                float source_pct,
                                float target_pct,
                                const TimeInfo& time_info,
                                bool invariant,
                                bool recost) {
  if (path.size() < 3 && !recost) {
    return {true, 0, {}, {}};
  }
  graph_tile_ptr tile;
  std::vector<EdgeFacts> edges;
  edges.reserve(path.size());
  for (const auto& p : path) {
    const auto* edge = reader.directededge(p.edgeid, tile);
    if (edge == nullptr) {
      return {};
    }
    edges.push_back(facts_of(edge, tile, true));
  }

  std::vector<PathInfo> fixed = path;
  VillageDetours result;
  result.ok = true;
  size_t budget = kMaxRoadLabels;
  for (size_t i = 0; i + 2 < fixed.size(); ++i) {
    const auto [j, detour_m] = village_stretch(edges, i);
    if (j == 0) {
      continue;
    }
    const float max_m = kVillageDetourRoadRatio * detour_m + kVillageDetourRoadSlackM;
    std::vector<GraphId> ids;
    std::vector<EdgeFacts> road;
    const auto find_road = [&](bool any_turn) {
      ids = along_road(fixed[i].edgeid, edges[i], fixed[j].edgeid, max_m, reader, costing, any_turn,
                       budget);
      road.clear();
      for (const auto& id : ids) {
        const auto* edge = reader.directededge(id, tile);
        if (edge == nullptr) {
          return false;
        }
        road.push_back(facts_of(edge, tile, true));
      }
      return !ids.empty() && better_than_detour(ids, road, fixed, edges, i + 1, j, reader, costing,
                                                time_info.valid, any_turn);
    };
    // Did the way turn back past the point where the route left the road?
    const auto turns_back = [&]() {
      const auto end_of = [&](const GraphId& id) {
        const auto* edge = reader.directededge(id, tile);
        graph_tile_ptr end_tile = edge ? reader.GetGraphTile(edge->endnode()) : nullptr;
        return end_tile ? end_tile->get_node_ll(edge->endnode()) : midgard::PointLL{};
      };
      const auto begin_ll = end_of(fixed[i].edgeid);
      float m = 0.0f;
      for (size_t k = 0; k < ids.size(); ++k) {
        m += road[k].length;
        if (m > kTurnBackAfterM && end_of(ids[k]).Distance(begin_ll) < kTurnBackWithinM) {
          return true;
        }
      }
      return false;
    };
    const auto keep = [&]() {
      if (!costing.SeeksBends() || !twisty_country(ids, fixed, edges, i + 1, j, reader)) {
        return false;
      }
      for (size_t k = i + 1; k < j; ++k) {
        result.kept.push_back(fixed[k].edgeid);
      }
      return true;
    };
    if (!find_road(false) || turns_back()) {
      if (find_road(true)) {
        if (keep()) {
          continue;
        }
        for (size_t k = i + 1; k < j; ++k) {
          if (edges[k].village) {
            result.left.push_back(fixed[k].edgeid);
          }
        }
      }
      continue;
    }
    if (keep()) {
      continue;
    }
    std::vector<PathInfo> stretch;
    for (const auto& id : ids) {
      stretch.emplace_back(fixed[i].mode, Cost{}, id, 0, 0.0f);
    }
    const auto at = static_cast<std::ptrdiff_t>(i + 1);
    const auto to = static_cast<std::ptrdiff_t>(j);
    fixed.erase(fixed.begin() + at, fixed.begin() + to);
    fixed.insert(fixed.begin() + at, stretch.begin(), stretch.end());
    edges.erase(edges.begin() + at, edges.begin() + to);
    edges.insert(edges.begin() + at, road.begin(), road.end());
    ++result.removed;
  }
  if (result.removed == 0 && !recost) {
    return result;
  }

  // Not every village was looked at: a second search may not count on it.
  result.ok = !recost || budget > 0;

  // Cost and time of the whole path again: every edge after a change moves.
  const auto costed = [&](const std::vector<PathInfo>& edges_of, bool ignore_access) {
    std::unordered_set<uint64_t> recovered;
    for (const auto& p : edges_of) {
      if (p.start_node_is_recovered) {
        recovered.insert(p.edgeid);
      }
    }
    std::vector<PathInfo> out;
    out.reserve(edges_of.size());
    auto next = edges_of.begin();
    try {
      recost_forward(
          reader, costing, [&]() { return next == edges_of.end() ? GraphId{} : (next++)->edgeid; },
          [&](const PathEdgeLabel& label) {
            out.emplace_back(label.mode(), label.cost(), label.edgeid(), 0, label.path_distance(),
                             label.restriction_idx(), label.transition_cost(),
                             recovered.count(label.edgeid()) != 0);
          },
          source_pct, target_pct, time_info, invariant, ignore_access);
    } catch (const std::runtime_error& e) {
      LOG_DEBUG(std::string("Village detour, path not costed: ") + e.what());
      out.clear();
    }
    return out;
  };
  auto recosted = costed(fixed, true);
  if (recosted.empty()) {
    return {};
  }
  if (!recost) {
    // Slower than what it replaces, or at a road closed by the hour that the
    // route passed in time before: the route stays.
    if (recosted.back().elapsed_cost.secs >
            kVillageDetourTimeRatio * path.back().elapsed_cost.secs + kVillageDetourTimeSlackS ||
        (time_info.valid && costed(fixed, false).empty() && !costed(path, false).empty())) {
      return {true, 0, {}, result.kept};
    }
  }
  path.swap(recosted);
  return result;
}

} // namespace thor
} // namespace valhalla
