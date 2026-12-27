#include "sif/motorcyclecost.h"
#include "baldr/attributes_controller.h"
#include "baldr/time_info.h"
#include "midgard/logging.h"
#include "proto/common.pb.h"
#include "thor/route_matcher.h"
#include "thor/triplegbuilder.h"
#include "thor/village_detour.h"
#include "thor/worker.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <new>
#include <optional>
#include <unordered_set>

using namespace valhalla;
using namespace valhalla::midgard;
using namespace valhalla::baldr;
using namespace valhalla::sif;
using namespace valhalla::thor;

namespace {
// Threshold for running a second pass pedestrian route with adjusted A*. The first
// pass for pedestrian routes is run with an aggressive A* threshold based on walking
// speed. If ferries are included in the path the A* heuristic rules can be violated
// which can lead to irregular paths. Running a second pass with less aggressive
// A* can take excessive time for longer paths - so exclude them to protect the service.
constexpr float kPedestrianMultipassThreshold = 50000.0f; // 50km

/**
 * Check if the paths meet at opposing edges (but not at a node). If so, add an intermediate location
 * so that the shape / distance along the path is adjusted at the location.
 */
bool intermediate_loc_edge_trimming(
    valhalla::Location& loc,
    const GraphId& in,
    const GraphId& out,
    std::unordered_map<size_t, std::pair<EdgeTrimmingInfo, EdgeTrimmingInfo>>& edge_trimming,
    const size_t path_index,
    const bool arrive_by) {
  // Find the path edges within the locations.
  auto in_pe = std::find_if(loc.correlation().edges().begin(), loc.correlation().edges().end(),
                            [&in](const valhalla::PathEdge& e) { return e.graph_id() == in; });
  auto out_pe = std::find_if(loc.correlation().edges().begin(), loc.correlation().edges().end(),
                             [&out](const valhalla::PathEdge& e) { return e.graph_id() == out; });

  // Could not find the edges. This seems like it should not happen. Log a warning
  // and do not insert an intermediate location.
  if (in_pe == loc.correlation().edges().end() || out_pe == loc.correlation().edges().end()) {
    LOG_WARN("Could not find connecting edges within the intermediate loc edge trimming");
    return false;
  }

  // Just set the edge index on the location for now then in triplegbuilder set to the shape index
  loc.mutable_correlation()->set_leg_shape_index(path_index + (arrive_by ? 1 : 0));
  // If the intermediate point is at a node we dont need to trim the edge we just set the edge index
  if (in_pe->begin_node() || in_pe->end_node() || out_pe->begin_node() || out_pe->end_node()) {
    // In this case we won't add a duplicate edge so we cant increment for arrive by
    loc.mutable_correlation()->set_leg_shape_index(path_index);
    return true;
  }

  // So what we are doing below is we are telling tripleg builder how to trim the two edges that come
  // together at an intermediate location. There are two cases, one where the route keeps going on the
  // same edge and one where the route does a uturn onto to opposing edge. In both cases we get two
  // edges in the final route just for simplicities sake. We could technically only do two when its
  // the uturn case. The way we do this is we specify a way to trim the shape of each edge. We use the
  // lat lon of the intermediate location to fix the geometry and we use the distance along to tell
  // trip leg builder how to cut the shape. We have to have at least one cut on each edge on either
  // side of the intermediate location. If we have multiple intermediate locations on a single edge we
  // will need to cut the edge based on the previous intermediate location we processed.

  PointLL snap_ll(in_pe->ll().lng(), in_pe->ll().lat());
  double dist_along = in_pe->percent_along();

  // Cut the first edges end off back to where the location lands along it
  auto inserted = edge_trimming.insert(
      {path_index + (arrive_by ? 1 : 0), {{false, PointLL(), 0.0}, {true, snap_ll, dist_along}}});
  // If it was already there we need to update it, should only happen for depart at (left to right)
  if (!inserted.second) {
    inserted.first->second.second = EdgeTrimmingInfo{true, snap_ll, dist_along};
  }

  // We need to use the distance along from the edge exiting the intermediate location to handle the
  // case when its a uturn at a via using the opposing edge that came into the via. Basically we need
  // to invert the distance along because we inverted the direction we are traveling along the edge.
  // This is handled automatically by using the correct exiting edge
  dist_along = out_pe->percent_along();

  // Cut the second edges beginning off up to where the location lands along it
  inserted = edge_trimming.insert(
      {path_index + (arrive_by ? 0 : 1), {{true, snap_ll, dist_along}, {false, PointLL(), 1.0}}});
  // If it was already there we need to update it, should only happen for arrive by (right to left)
  if (!inserted.second) {
    inserted.first->second.first = EdgeTrimmingInfo{true, snap_ll, dist_along};
  }

  return false;
}

// Where on `edge_id` the location sits; nothing when it is no candidate of it.
std::optional<float> percent_along(const valhalla::Location& loc, const GraphId& edge_id) {
  for (const auto& e : loc.correlation().edges()) {
    if (e.graph_id() == edge_id) {
      return e.percent_along();
    }
  }
  return std::nullopt;
}

// Patch 0058: the costing for one more search with a village closed; back to the
// request's own when it goes out of scope, an exception included.
class ClosedVillage {
public:
  explicit ClosedVillage(sif::DynamicCost& cost) : cost_(cost) {
    cost_.SetTwoWayTrunkAsPrimary(true);
  }
  ~ClosedVillage() {
    cost_.SetTwoWayTrunkAsPrimary(false);
    for (const auto& id : closed_) {
      cost_.OpenEdge(id);
    }
  }
  ClosedVillage(const ClosedVillage&) = delete;
  ClosedVillage& operator=(const ClosedVillage&) = delete;
  void close(const GraphId& id) {
    closed_.push_back(id); // first: it may throw
    if (!cost_.CloseEdge(id)) {
      closed_.pop_back();
    }
  }

private:
  sif::DynamicCost& cost_;
  std::vector<GraphId> closed_;
};

inline bool is_through_point(const valhalla::Location& l) {
  return l.type() == valhalla::Location::kThrough || l.type() == valhalla::Location::kBreakThrough;
}

inline bool is_break_point(const valhalla::Location& l) {
  return l.type() == valhalla::Location::kBreak || l.type() == valhalla::Location::kBreakThrough;
}

inline bool is_highly_reachable(const valhalla::Location& loc, const valhalla::PathEdge& edge) {
  return static_cast<google::protobuf::uint32>(edge.inbound_reach()) >=
             loc.minimum_inbound_reachability() &&
         static_cast<google::protobuf::uint32>(edge.outbound_reach()) >=
             loc.minimum_outbound_reachability();
}

template <typename Predicate> inline void remove_path_edges(valhalla::Location& loc, Predicate pred) {
  auto new_end = std::remove_if(loc.mutable_correlation()->mutable_edges()->begin(),
                                loc.mutable_correlation()->mutable_edges()->end(), pred);
  int start_idx = std::distance(loc.mutable_correlation()->mutable_edges()->begin(), new_end);
  loc.mutable_correlation()->mutable_edges()->DeleteSubrange(start_idx,
                                                             loc.correlation().edges_size() -
                                                                 start_idx);

  new_end = std::remove_if(loc.mutable_correlation()->mutable_filtered_edges()->begin(),
                           loc.mutable_correlation()->mutable_filtered_edges()->end(), pred);
  start_idx = std::distance(loc.mutable_correlation()->mutable_filtered_edges()->begin(), new_end);
  loc.mutable_correlation()
      ->mutable_filtered_edges()
      ->DeleteSubrange(start_idx, loc.correlation().filtered_edges_size() - start_idx);
}

/**
// removes any edges from the location that aren't connected to it (because of radius)
void remove_edges(const GraphId& edge_id, valhalla::Location& loc, GraphReader& reader) {
  // find the path edge at this point
  auto pe =
      std::find_if(loc.correlation().edges().begin(), loc.correlation().edges().end(),
                   [&edge_id](const valhalla::PathEdge& e) { return e.graph_id() == edge_id;
});
  // if its in the middle of the edge it can only be this edge or the opposing depending on type
  if (!pe->begin_node() && !pe->end_node()) {
    GraphId opposing;
    if (loc.type() == valhalla::Location::kBreak || loc.type() == valhalla::Location::kVia)
      opposing = reader.GetOpposingEdgeId(edge_id);
    // remove anything that isnt one of these two edges
    for (int i = 0; i < loc.path_edges_size(); ++i) {
      if (loc.correlation().edges(i).graph_id() != edge_id && loc.correlation().edges(i).graph_id() !=
opposing) { loc.mutable_correlation()->mutable_edges()->SwapElements(i, loc.path_edges_size() - 1);
        loc.mutable_correlation()->mutable_edges()->RemoveLast();
      }
    }
    return;
  }

  // if its at the begin node lets center our sights on that
 graph_tile_ptr tile = reader.GetGraphTile(edge_id);
  const auto* edge = tile->directededge(edge_id);
  const auto* node = reader.GetEndNode(edge, tile);
  if (pe->begin_node()) {
    const auto* opp_edge = tile->directededge(node->edge_index() + edge->opp_index());
    node = reader.GetEndNode(opp_edge, tile);
  }

  // TODO: nuke any edges that aren't connected to this node
  GraphId start_edge = tile->header()->graphid();
  start_edge.set_id(node->edge_index);
  GraphId end_edge = start_edge + node->edge_count;
  for (int i = 0; i < loc.path_edges_size(); ++i) {
    if (loc.correlation().edges(i).graph_id() < start_edge || loc.correlation().edges(i) >= end_edge)
{ loc.mutable_correlation()->mutable_edges()->SwapElements(i, loc.path_edges_size() - 1);
      loc.mutable_correlation()->mutable_edges()->RemoveLast();
    }
  }
}*/

/**
 * Adds a shortcut to the cost factor edges given one
 * of its constituents
 */
void add_partial_shortcut(baldr::GraphReader& reader,
                          GraphId shortcut,
                          valhalla::Costing_Options* options,
                          valhalla::CostFactorEdge* cost_factor) {
  GraphId edge = static_cast<GraphId>(cost_factor->id());
  graph_tile_ptr tile = reader.GetGraphTile(shortcut);
  // it's part of a shortcut
  auto constituents = reader.RecoverShortcut(shortcut);
  auto* shortcut_edge = tile->directededge(shortcut);

  tile = reader.GetGraphTile(edge);
  auto* current_edge = tile->directededge(edge);

  // walk the base edges until we find ours
  uint64_t accumulated_length = 0;
  for (const auto& constituent : constituents) {
    if (edge == constituent)
      break;

    tile = reader.GetGraphTile(constituent, tile);
    if (!tile)
      break;

    auto* de = tile->directededge(constituent);
    accumulated_length += de->length();
  }
  auto* e = options->add_cost_factor_edges();
  e->set_id(shortcut);
  e->set_factor(cost_factor->factor());
  e->set_start(static_cast<double>(accumulated_length + (static_cast<double>(current_edge->length()) *
                                                         cost_factor->start())) /
               static_cast<double>(shortcut_edge->length()));
  e->set_end(static_cast<double>(accumulated_length +
                                 (static_cast<double>(current_edge->length()) * cost_factor->end())) /
             static_cast<double>(shortcut_edge->length()));
}

/**
 * Given one or more cost factor shapes, resolve them into single edges with an ID, a cost factor and
 * a range by edge walking the graph to match each shape.
 *
 * Patch 0031 (Vamoto #209): a line the edge walk cannot follow (a one-way
 * reversal, an end correlated to the wrong edge at a junction) is SKIPPED
 * instead of failing the whole request with 233; the return value counts the
 * skipped lines (warning 216). A line with `opposing` set also prices the
 * opposing directed edges over the mirrored range, so a penalised road costs
 * the same in both directions.
 */
uint32_t add_cost_factor_edges(const sif::mode_costing_t& costing,
                           const sif::TravelMode& mode,
                           baldr::GraphReader& reader,
                           valhalla::Options& options,
                           double min_allowed_factor,
                           uint64_t max_allowed_edges) {
  Costing_Options* costing_options =
      options.mutable_costings()->find(options.costing_type())->second.mutable_options();

  // keep track of how many edges we're adding
  uint64_t edge_count = 0;

  uint32_t skipped = 0;
  for (auto& line : *options.mutable_cost_factor_lines()) {
    std::vector<std::vector<PathInfo>> legs;
    if (!RouteMatcher::FormPath(costing, mode, reader, line, false, /* use_shortcuts=*/true, legs)) {
      ++skipped;
      continue;
    }
    const int first_added = costing_options->cost_factor_edges_size();
    for (const auto& leg : legs) {
      for (size_t i = 0; i < leg.size(); ++i) {
        if (edge_count > max_allowed_edges)
          throw valhalla_exception_t{234};
        auto& path_info = leg[i];
        bool is_first = i == 0;
        bool is_last = i == leg.size() - 1;
        if (is_first && is_last) { // trivial path
          edge_count++;
          auto* e = costing_options->add_cost_factor_edges();
          e->set_id(path_info.edgeid);
          e->set_factor(line.cost_factor());
          for (const auto& edge : line.locations(0).correlation().edges()) {
            if (path_info.edgeid == edge.graph_id()) {
              e->set_start(edge.percent_along());
              break;
            }
          }
          for (const auto& edge : line.locations(1).correlation().edges()) {
            if (path_info.edgeid == edge.graph_id()) {
              e->set_end(edge.percent_along());
              break;
            }
          }
          auto shortcut = reader.GetShortcut(path_info.edgeid);
          if (shortcut.is_valid()) {
            add_partial_shortcut(reader, shortcut, costing_options, e);
          }
        } else if (is_first || is_last) { // beginning or end edge
          for (const auto& edge :
               line.locations(static_cast<size_t>(is_last)).correlation().edges()) {
            if (path_info.edgeid == edge.graph_id()) {
              edge_count++;
              auto* e = costing_options->add_cost_factor_edges();
              e->set_id(path_info.edgeid);
              // apply the minimum allowed value specified in the config
              e->set_factor(std::max(line.cost_factor(), min_allowed_factor));
              e->set_start(is_first ? edge.percent_along() : 0.);
              e->set_end(is_last ? edge.percent_along() : 1.);
              auto shortcut = reader.GetShortcut(path_info.edgeid);
              if (shortcut.is_valid()) {
                add_partial_shortcut(reader, shortcut, costing_options, e);
              }
              break;
            }
          }
        } else { // intermediate edges
          edge_count++;
          auto* e = costing_options->add_cost_factor_edges();
          e->set_id(path_info.edgeid);
          e->set_factor(std::max(line.cost_factor(), min_allowed_factor));
          e->set_start(0.);
          e->set_end(1.);

          // if it's a shortcut, also add all of its constituent edges
          if (path_info.is_shortcut) {
            auto constituents = reader.RecoverShortcut(path_info.edgeid);
            for (const auto& constituent : constituents) {
              edge_count++;
              auto* e = costing_options->add_cost_factor_edges();
              e->set_id(constituent);
              e->set_factor(std::max(line.cost_factor(), min_allowed_factor));
              e->set_start(0);
              e->set_end(1);
            }
          } else {
            // if it's not a shortcut, it may be part of one
            // TODO: this is an expensive operation, since we need to expand the graph
            // a little, can't we persist this information somehow?
            auto shortcut = reader.GetShortcut(path_info.edgeid);
            if (shortcut.is_valid()) {
              add_partial_shortcut(reader, shortcut, costing_options, e);
            }
          }
        }
      }
    }
    if (line.opposing()) {
      const int last_added = costing_options->cost_factor_edges_size();
      for (int k = first_added; k < last_added; ++k) {
        const auto e = costing_options->cost_factor_edges(k);
        const auto opp = reader.GetOpposingEdgeId(static_cast<GraphId>(e.id()));
        if (!opp.is_valid()) {
          continue;
        }
        if (++edge_count > max_allowed_edges)
          throw valhalla_exception_t{234};
        auto* o = costing_options->add_cost_factor_edges();
        o->set_id(opp);
        o->set_factor(e.factor());
        o->set_start(1.0 - e.end());
        o->set_end(1.0 - e.start());
      }
    }
  }
  return skipped;
}

/**
 * In-request reuse penalty (patch 0030, Vamoto #209). After a leg of a
 * multi-leg request, its edges -- both directions, and the constituents of a
 * shortcut it used -- cost reuse_factor() on every later leg, so a loop does
 * not ride the same road back. Edges ending within reuse_clear() metres of the
 * first location are exempt (the way out of and back into the start). A base
 * edge's covering shortcut is NOT added: loop requests run without hierarchy
 * pruning, where shortcuts are not expanded.
 */
std::vector<GraphId> add_reused_edges(const std::vector<thor::PathInfo>& path,
                                      sif::DynamicCost& cost,
                                      baldr::GraphReader& reader,
                                      const midgard::PointLL& start) {
  std::vector<GraphId> added; // the ids this call newly inserted (patch 0033 undoes them)
  if (cost.reuse_factor() <= 1.0f) {
    return added;
  }
  const float clear = cost.reuse_clear();
  graph_tile_ptr tile;
  auto add_both = [&](const GraphId& id) {
    if (cost.AddReusedEdge(id)) {
      added.push_back(id);
    }
    const auto opp = reader.GetOpposingEdgeId(id);
    if (opp.is_valid() && cost.AddReusedEdge(opp)) {
      added.push_back(opp);
    }
  };
  for (size_t k = 0; k < path.size(); ++k) {
    const GraphId id = path[k].edgeid;
    // Patch 0033: not the arrival edge -- the next leg has to start on it,
    // and a priced first edge only makes the far side of its search flood.
    if (k + 1 == path.size()) {
      break;
    }
    if (!reader.GetGraphTile(id, tile)) {
      continue;
    }
    const auto* edge = tile->directededge(id);
    if (clear > 0.0f) {
      graph_tile_ptr end_tile = tile;
      const auto* node = reader.GetEndNode(edge, end_tile);
      if (node && node->latlng(end_tile->header()->base_ll()).Distance(start) < clear) {
        continue;
      }
    }
    add_both(id);
    if (edge->is_shortcut()) {
      for (const auto& c : reader.RecoverShortcut(id)) {
        add_both(c);
      }
    }
  }
  return added;
}

/**
 * Gate lookahead (patch 0033): does `ahead` (the next leg, from the crossing
 * `leg` arrived on) turn back within its first kLookaheadWindowM -- over the
 * last kLookaheadWindowM of `leg`, or over its own way out (into a stub past
 * the crossing and out again)? Either is the joint U-turn a dead end, or a
 * gate on a road heading away from the next one, forces. Checked two ways:
 * the opposing edge ids, and the end nodes' positions on a ~33 m grid,
 * because on a dual carriageway the way back is the other carriageway, a
 * different edge (B 20 at Bad Reichenhall). A node only counts once the route
 * is kRetraceNearM past it (short town edges are not a way back), and only
 * kRetraceBackM of riding back over such nodes is a retrace.
 */
constexpr float kLookaheadWindowM = 15000.0f;
constexpr double kRetraceCellDeg = 0.0003; // ~33 m north-south
constexpr float kRetraceNearM = 300.0f;
constexpr float kRetraceBackM = 200.0f;

uint64_t retrace_cell(const midgard::PointLL& ll, int di = 0, int dj = 0) {
  const auto i = static_cast<int64_t>(std::floor(ll.lat() / kRetraceCellDeg)) + di;
  const auto j = static_cast<int64_t>(std::floor(ll.lng() / kRetraceCellDeg)) + dj;
  return (static_cast<uint64_t>(i) << 32) ^ static_cast<uint64_t>(j & 0xFFFFFFFF);
}

bool retraces(const std::vector<thor::PathInfo>& leg,
              const std::vector<thor::PathInfo>& ahead,
              baldr::GraphReader& reader) {
  if (leg.empty() || ahead.empty()) {
    return false;
  }
  graph_tile_ptr tile;
  auto end_ll = [&](const GraphId& id, midgard::PointLL& out) {
    if (!reader.GetGraphTile(id, tile)) {
      return false;
    }
    graph_tile_ptr end_tile = tile;
    const auto* node = reader.GetEndNode(tile->directededge(id), end_tile);
    if (!node) {
      return false;
    }
    out = node->latlng(end_tile->header()->base_ll());
    return true;
  };
  std::unordered_set<GraphId> opposing; // riding one of these turns back
  std::unordered_set<uint64_t> cells;   // where the route already went
  auto mark_cells = [&](const GraphId& id) {
    midgard::PointLL ll;
    if (end_ll(id, ll)) {
      for (int di = -1; di <= 1; ++di) {
        for (int dj = -1; dj <= 1; ++dj) {
          cells.insert(retrace_cell(ll, di, dj));
        }
      }
    }
  };
  auto mark_opposing = [&](const GraphId& id) {
    const auto opp = reader.GetOpposingEdgeId(id);
    if (opp.is_valid()) {
      opposing.insert(opp);
    }
  };
  const float leg_end = leg.back().path_distance;
  for (auto it = leg.rbegin(); it != leg.rend() && it->path_distance >= leg_end - kLookaheadWindowM;
       ++it) {
    mark_opposing(it->edgeid);
    if (it->path_distance <= leg_end - kRetraceNearM) {
      mark_cells(it->edgeid);
    }
  }
  float back_m = 0.0f, prev_d = 0.0f;
  size_t marked = 0; // ahead edges whose end nodes are in `cells`
  for (size_t k = 0; k < ahead.size(); ++k) {
    const auto& p = ahead[k];
    if (p.path_distance > kLookaheadWindowM) {
      break;
    }
    if (opposing.count(p.edgeid) != 0) {
      return true;
    }
    while (marked < k && ahead[marked].path_distance <= p.path_distance - kRetraceNearM) {
      mark_cells(ahead[marked++].edgeid);
    }
    midgard::PointLL ll;
    if (k > 0 && end_ll(p.edgeid, ll) && cells.count(retrace_cell(ll)) != 0) {
      back_m += p.path_distance - prev_d;
      if (back_m >= kRetraceBackM) {
        return true;
      }
    }
    prev_d = p.path_distance;
    mark_opposing(p.edgeid);
  }
  return false;
}

/**
 * The opposing direction of every crossing of a gate location (patch 0033):
 * what a leg to that gate must not ride (see SetGateBackEdges). Empty for any
 * other location.
 */
std::unordered_set<GraphId> gate_back_edges(const valhalla::Location& loc,
                                            baldr::GraphReader& reader) {
  std::unordered_set<GraphId> out;
  if (!loc.has_gate_heading_case()) {
    return out;
  }
  for (const auto& e : loc.correlation().edges()) {
    const auto opp = reader.GetOpposingEdgeId(GraphId(e.graph_id()));
    if (opp.is_valid()) {
      out.insert(opp);
    }
  }
  return out;
}

/**
 * Patch 0050: whether the search ending at `destination` runs with pruned
 * hierarchy limits although the request's costing disables pruning (the
 * caller's prune_hierarchy, or loki's per-pair distance culling). Errors of
 * such a pair say so (`pruned`), so a 442 there reads as a pruning failure.
 */
bool searched_pruned(const Options& options, const valhalla::Location& destination) {
  if (!destination.prune_hierarchy()) {
    return false;
  }
  const auto costing = options.costings().find(options.costing_type());
  return costing != options.costings().end() &&
         costing->second.options().disable_hierarchy_pruning();
}

/**
 * Patch 0050: the hierarchy limits of a route request's path searches. One
 * vector per algorithm (bidirectional, unidirectional) and per pruning state:
 * a search that ends at a location with prune_hierarchy uses the config's
 * default limits even when the costing sets disable_hierarchy_pruning. Each
 * vector keeps its own DefaultHierarchyLimits flag (unidirectional A* modulates
 * default limits only); both are set together on the costing. A vector is
 * checked (clamped / defaulted, as before) the first time it is used, and never
 * changed after: the relaxed second pass in get_path relaxes the costing's copy.
 */
class RequestHierarchyLimits {
public:
  RequestHierarchyLimits(const cost_ptr_t& cost,
                         const Costing_Options& costing_options,
                         const hierarchy_limits_config_t& config_bidir,
                         const hierarchy_limits_config_t& config_unidir,
                         const bool allow_modifications)
      : cost_(cost), costing_options_(costing_options), config_bidir_(config_bidir),
        config_unidir_(config_unidir), allow_modifications_(allow_modifications) {
    // the costing's limits as the user sent them, before any search
    for (auto& set : sets_) {
      set.limits = cost_->GetHierarchyLimits();
    }
  }

  // Sets the limits for a search of the given algorithm ending at `destination`
  // on the costing.
  void apply(const bool bidirectional, const valhalla::Location& destination) {
    const bool pruned = destination.prune_hierarchy() && costing_options_.disable_hierarchy_pruning();
    auto& set = sets_[(bidirectional ? 0 : 1) + (pruned ? 2 : 0)];
    if (!set.checked) {
      // A pruned set is checked as if the costing did not disable pruning. Like
      // the unpruned check, this also sets the costing's default-limits flag; it
      // is true when the user sent no limits, the same value either way.
      std::optional<Costing_Options> pruning;
      if (pruned) {
        pruning = costing_options_;
        pruning->set_disable_hierarchy_pruning(false);
      }
      warn_ = check_hierarchy_limits(set.limits, cost_, pruned ? *pruning : costing_options_,
                                     bidirectional ? config_bidir_ : config_unidir_,
                                     allow_modifications_, cost_->UseHierarchyLimits()) ||
              warn_;
      set.default_limits = cost_->DefaultHierarchyLimits();
      set.checked = true;
    }
    cost_->SetHierarchyLimits(set.limits);
    cost_->SetDefaultHierarchyLimits(set.default_limits);
  }

  // Whether user supplied limits had to be changed (warnings 209 / 210).
  bool warn() const {
    return warn_;
  }

private:
  struct Set {
    std::vector<HierarchyLimits> limits;
    bool default_limits = true;
    bool checked = false;
  };
  cost_ptr_t cost_;
  const Costing_Options& costing_options_;
  const hierarchy_limits_config_t& config_bidir_;
  const hierarchy_limits_config_t& config_unidir_;
  const bool allow_modifications_;
  // bidirectional, unidirectional, pruned bidirectional, pruned unidirectional
  std::array<Set, 4> sets_;
  bool warn_ = false;
};

/**
 * Patch 0050: between the pairs of a request, and before assembly, the tile
 * cache drops what it holds once it is over its size (as at the end of a
 * request). Searches and paths keep GraphIds only; the next reads load tiles
 * again.
 */
void trim_tile_cache(GraphReader& reader) {
  if (reader.OverCommitted()) {
    reader.Trim();
  }
}

} // namespace

namespace valhalla {
namespace thor {

void thor_worker_t::centroid(Api& request) {
  // time this whole method and save that statistic
  auto _ = measure_scope_time(request);

  auto& options = *request.mutable_options();
  adjust_locations(request);
  controller = AttributesController(request.options());
  auto costing = parse_costing(request);
  auto& locations = *options.mutable_locations();
  valhalla::Location destination;

  // get all the routes
  auto paths =
      centroid_gen.Expand(ExpansionType::forward, request, *reader, mode_costing, mode, destination);

  // serialize path information of each route into protobuf route objects
  auto origin = locations.begin();
  for (const auto& path : paths) {
    // the centroid could be either direction of the edge so here we set which it was by id
    auto dest = destination;
    dest.mutable_correlation()->mutable_edges(0)->set_graph_id(path.back().edgeid);

    // actually build the route object
    auto* route = request.mutable_trip()->mutable_routes()->Add();
    auto& leg = *route->mutable_legs()->Add();
    thor::TripLegBuilder::Build(options, controller, *reader, mode_costing, path.begin(), path.end(),
                                *origin, dest, leg, {"centroid"}, interrupt);

    // TODO: set the time at the destination if time dependent

    // next route
    ++origin;
  }
}

void thor_worker_t::route(Api& request) {
  const auto restrictions = sif::motorway_restrictions(request.options());
  if (restrictions != request.info().motorway_restrictions_correlated_v1()) {
    throw valhalla_exception_t{449};
  }
  RequireMotorwayAttribution checked_graph(restrictions != 0);
  // time this whole method and save that statistic
  auto _ = measure_scope_time(request);
  path_searches_ = 0;

  auto& options = *request.mutable_options();
  adjust_locations(request);
  controller = AttributesController(options);

  if (!request.options().cost_factor_lines().empty()) {
    // we parse costing twice in this case, once for edge walking,
    // and then again once with the edge factors added
    parse_costing(request);
    const auto skipped = add_cost_factor_edges(mode_costing, mode, *reader,
                                               *request.mutable_options(), min_linear_cost_factor,
                                               max_linear_cost_edges);
    if (skipped > 0) {
      add_warning(request, 216, std::to_string(skipped));
    }
  }
  auto costing = parse_costing(request);

  // get all the legs
  if (options.date_time_type() == Options::arrive_by) {
    path_arrive_by(request, costing);
  } else {
    path_depart_at(request, costing);
  }
  request.mutable_info()->set_motorway_restrictions_routed_v1(restrictions);
}

thor::PathAlgorithm* thor_worker_t::get_path_algorithm(const std::string& routetype,
                                                       const valhalla::Location& origin,
                                                       const valhalla::Location& destination,
                                                       Api& request) {
  // make sure they are all cancelable
  for (auto* alg : std::vector<PathAlgorithm*>{
           &multi_modal_transit,
           &timedep_forward,
           &timedep_reverse,
           &bidir_astar,
           &multimodal_astar,
       }) {
    alg->set_interrupt(interrupt);
  }

  // Have to use multimodal for transit based routing
  if (routetype == "multimodal" || routetype == "transit") {
    return &multi_modal_transit;
  }

  if (routetype == "auto_pedestrian") {
    return &multimodal_astar;
  }

  // Have to use bike share station algorithm
  if (routetype == "bikeshare") {
    return &multimodal_astar;
  }

  const auto& options = request.options();
  // If the origin has date_time set use timedep_forward method if the distance
  // between location is below some maximum distance (TBD).
  if (!origin.date_time().empty() && options.date_time_type() != Options::invariant &&
      !options.prioritize_bidirectional()) {
    PointLL ll1(origin.ll().lng(), origin.ll().lat());
    PointLL ll2(destination.ll().lng(), destination.ll().lat());
    if (ll1.Distance(ll2) < max_timedep_distance) {
      return &timedep_forward;
    } else {
      add_warning(request, 402);
    }
  }

  // If the destination has date_time set use timedep_reverse method if the distance
  // between location is below some maximum distance (TBD).
  if (!destination.date_time().empty() && options.date_time_type() != Options::invariant) {
    PointLL ll1(origin.ll().lng(), origin.ll().lat());
    PointLL ll2(destination.ll().lng(), destination.ll().lat());
    if (ll1.Distance(ll2) < max_timedep_distance) {
      return &timedep_reverse;
    } else {
      add_warning(request, 214);
    }
  }

  // Use A* if any origin and destination edges are the same or are connected - otherwise
  // use bidirectional A*. Bidirectional A* does not handle trivial cases with oneways and
  // has issues when cost of origin or destination edge is high (needs a high threshold to
  // find the proper connection).
  for (auto& edge1 : origin.correlation().edges()) {
    for (auto& edge2 : destination.correlation().edges()) {
      bool same_graph_id = edge1.graph_id() == edge2.graph_id();
      bool are_connected =
          reader->AreEdgesConnected(GraphId(edge1.graph_id()), GraphId(edge2.graph_id()));
      if (same_graph_id || are_connected) {
        return &timedep_forward;
      }
    }
  }

  // No other special cases we land on bidirectional a*
  return &bidir_astar;
}

std::vector<std::vector<thor::PathInfo>> thor_worker_t::get_path(PathAlgorithm* path_algorithm,
                                                                 valhalla::Location& origin,
                                                                 valhalla::Location& destination,
                                                                 const std::string& costing,
                                                                 Api& request) {
  const Options& options = request.options();
  // Find the path.
  valhalla::sif::cost_ptr_t cost = mode_costing[static_cast<uint32_t>(mode)];

  // If bidirectional A* disable use of destination-only edges on the
  // first pass. If there is a failure, we allow them on the second pass.
  // Other path algorithms can use destination-only edges on the first pass.
  // TODO(nils): why not others with destonly pruning? it gets a 2nd pass as well
  cost->set_allow_destination_only(path_algorithm == &bidir_astar ? false : true);

  // Patch 0052: a location without a candidate edge has no path. The searches
  // read the first candidate unchecked (bidirectional A* aborted the process
  // in EstimateReverseStartTime, Vamoto #352), so it never reaches one.
  if (origin.correlation().edges_size() == 0 || destination.correlation().edges_size() == 0) {
    return {};
  }

  // Patch 0049: a search that runs out of memory is error 448 (HTTP 503), not
  // the generic 499 a std::bad_alloc would become in thor_worker_t::work.
  const auto search = [&]() {
    ++path_searches_;
    try {
      return path_algorithm->GetBestPath(origin, destination, *reader, mode_costing, mode, options);
    } catch (const std::bad_alloc&) {
      try {
        LOG_ERROR("Path search ran out of memory"); // best effort: logging allocates too
      } catch (...) {}
      throw valhalla_exception_t{448};
    }
  };

  cost->set_pass(0);
  auto paths = search();
  // Patch 0049: an exhausted label budget ends the request at once -- no relaxed
  // retry, no low-reachability retry, no lookahead reading it as "clean". No
  // caller in this file catches it.
  // Patch 0050: the error names the pair (original indices). A gate
  // lookahead's `ahead` search runs from a copy of the gate: pair (gate, next).
  const auto exhausted = [&]() {
    return valhalla_exception_t{447, origin.correlation().original_index(),
                                destination.correlation().original_index(),
                                searched_pruned(options, destination)};
  };
  if (path_algorithm->search_budget_exhausted()) {
    throw exhausted();
  }

  // Check if we should run a second pass pedestrian route with different A*
  // (to look for better routes where a ferry is taken)
  // TODO(nils): how would a second pass find a better route, if it changes nothing ferry-related?
  bool ped_second_pass = false;
  if (!paths.empty() && (costing == "pedestrian" && path_algorithm->has_ferry())) {
    // DO NOT run a second pass on long routes due to performance issues
    float d = PointLL(origin.ll().lng(), origin.ll().lat())
                  .Distance(PointLL(destination.ll().lng(), destination.ll().lat()));
    if (d < kPedestrianMultipassThreshold) {
      ped_second_pass = true;
    }
  }

  // If path is not found try again with relaxed limits (if allowed). Use less aggressive
  // hierarchy transition limits, and retry with more candidate edges (add those filtered
  // by heading on first pass).
  if ((paths.empty() || ped_second_pass) && cost->AllowMultiPass()) {
    add_warning(request, 401);
    // add filtered edges to candidate edges for origin and destination
    // Patch 0052: each of them once. A location that gets a relaxed pass in
    // more than one search (a gate the lookahead routes to again) must not
    // collect the same candidate twice. Another snap of an edge that is a
    // candidate already (other position or side) is a candidate of its own.
    add_filtered_edges(origin);
    add_filtered_edges(destination);

    path_algorithm->Clear();
    cost->set_pass(1);
    const bool using_bd = path_algorithm == &bidir_astar;
    cost->RelaxHierarchyLimits(using_bd);
    cost->set_allow_destination_only(true);
    cost->set_allow_conditional_destination(true);
    path_algorithm->set_not_thru_pruning(false);
    // Get the best path. Return if not empty (else return the original path)
    auto relaxed_paths = search();
    if (path_algorithm->search_budget_exhausted() && paths.empty()) {
      throw exhausted();
    }
    if (!relaxed_paths.empty()) {
      return relaxed_paths;
    }
  }

  return paths;
}

// Patch 0052: the relaxed pass's fallback candidates -- every filtered edge
// that is not a candidate yet. The same candidate is the same edge at the
// same position on the same side; the rest of a PathEdge follows from those.
void thor_worker_t::add_filtered_edges(valhalla::Location& loc) {
  auto* edges = loc.mutable_correlation()->mutable_edges();
  for (const auto& filtered : loc.correlation().filtered_edges()) {
    const bool known = std::any_of(edges->begin(), edges->end(), [&filtered](const auto& e) {
      return e.graph_id() == filtered.graph_id() &&
             e.percent_along() == filtered.percent_along() &&
             e.side_of_street() == filtered.side_of_street();
    });
    if (!known) {
      edges->Add()->CopyFrom(filtered);
    }
  }
}

void thor_worker_t::path_arrive_by(Api& api, const std::string& costing) {
  // Things we'll need
  TripRoute* route = nullptr;
  GraphId first_edge;
  std::unordered_map<size_t, std::pair<EdgeTrimmingInfo, EdgeTrimmingInfo>> edge_trimming;
  std::vector<thor::PathInfo> path;
  std::vector<std::string> algorithms;
  const Options& options = api.options();
  const Costing_Options& costing_options =
      options.costings().find(options.costing_type())->second.options();
  valhalla::Trip& trip = *api.mutable_trip();
  trip.mutable_routes()->Reserve(options.alternates() + 1);

  graph_tile_ptr tile = nullptr;

  // Patch 0050: the user provided hierarchy limits, one set per path algorithm
  // (we may use them interchangeably) and per pruning state of the destination
  RequestHierarchyLimits hierarchy_limits(mode_costing[static_cast<uint32_t>(mode)], costing_options,
                                          hierarchy_limits_config_bidirectional_astar,
                                          hierarchy_limits_config_astar,
                                          allow_hierarchy_limits_modifications);

  auto route_two_locations = [&](auto& origin, auto& destination) -> bool {
    // Get the algorithm type for this location pair
    thor::PathAlgorithm* path_algorithm =
        this->get_path_algorithm(costing, *origin, *destination, api);
    path_algorithm->Clear();

    // once we know which algorithm will be used, set the hierarchy limits accordingly
    bool is_bidir = path_algorithm == &bidir_astar;
    hierarchy_limits.apply(is_bidir, *destination);

    algorithms.push_back(path_algorithm->name());
    LOG_INFO(std::string("algorithm::") + path_algorithm->name());

    // If we are continuing through a location we need to make sure we
    // only allow the edge that was used previously (avoid u-turns)
    if (is_through_point(*destination) && first_edge.is_valid()) {
      remove_path_edges(*destination,
                        [&first_edge](const auto& edge) { return edge.graph_id() != first_edge; });
    }

    // Get best path and keep it
    auto temp_paths = this->get_path(path_algorithm, *origin, *destination, costing, api);
    if (temp_paths.empty())
      return false;
    for (auto& temp_path : temp_paths) {
      auto out_tz = reader->GetTimezoneFromEdge(temp_path.back().edgeid, tile);
      auto in_tz = reader->GetTimezoneFromEdge(temp_path.front().edgeid, tile);

      // we add the timezone info if destination is the last location
      // and add waiting_secs again from the final destination's datetime, so we output the departing
      // time at intermediate locations, not the arrival time
      if ((destination->correlation().original_index() ==
               static_cast<google::protobuf::uint32>((options.locations().size() - 1)) &&
           (in_tz || out_tz))) {
        auto destination_dt = DateTime::offset_date(destination->date_time(), out_tz, out_tz,
                                                    destination->waiting_secs());
        destination->set_date_time(destination_dt.date_time);
        destination->set_time_zone_offset(destination_dt.time_zone_offset);
        destination->set_time_zone_name(destination_dt.time_zone_name);
      }

      // back propagate time information
      if (!destination->date_time().empty()) {
        auto origin_dt = DateTime::offset_date(destination->date_time(), out_tz, in_tz,
                                               -temp_path.back().elapsed_cost.secs);
        origin->set_date_time(origin_dt.date_time);
        origin->set_time_zone_offset(origin_dt.time_zone_offset);
        origin->set_time_zone_name(origin_dt.time_zone_name);
      }

      first_edge = temp_path.front().edgeid;
      temp_path.swap(path); // so we can append to path instead of prepend

      // Merge through legs by updating the time and splicing the lists
      if (!temp_path.empty()) {
        auto offset = path.back().elapsed_cost;
        auto distance_offset = path.back().path_distance;
        // NOTE: This will not work for all algorithms.  At this point, path_distance
        // is not correct across the board so do not rely on it downstream.
        std::for_each(temp_path.begin(), temp_path.end(), [offset, distance_offset](PathInfo& i) {
          i.elapsed_cost += offset;
          i.path_distance += distance_offset;
        });

        // When stitching routes at an intermediate location we need to store information about where
        // along the edge it happened so triplegbuilder can properly cut the shape where the location
        // was and store that info to be serialized int he output
        auto at_node =
            intermediate_loc_edge_trimming(*destination, path.back().edgeid, temp_path.front().edgeid,
                                           edge_trimming, temp_path.size(), true);

        // Connects via the same edge so we only need it once
        if (path.back().edgeid == temp_path.front().edgeid && at_node) {
          path.pop_back();
        }

        path.insert(path.end(), temp_path.begin(), temp_path.end());
      }

      // Build trip path for this leg and add to the result if this
      // location is a BREAK or if this is the last location
      if (is_break_point(*origin)) {
        // Move destination back to the last break
        std::vector<valhalla::Location> intermediates;
        while (!is_break_point(*destination)) {
          destination->mutable_correlation()->set_leg_shape_index(
              path.size() - destination->correlation().leg_shape_index());
          intermediates.push_back(*destination);
          --destination;
        }

        // We have to flip the intermediate loc indices because we built them in backwards order
        std::remove_reference<decltype(edge_trimming)>::type flipped;
        flipped.reserve(edge_trimming.size());
        for (const auto& kv : edge_trimming) {
          flipped.emplace(path.size() - kv.first, kv.second);
        }
        edge_trimming.swap(flipped);

        // Form output information based on path edges
        if (trip.routes_size() == 0 || options.alternates() > 0) {
          route = trip.mutable_routes()->Add();
          route->mutable_legs()->Reserve(options.locations_size());
        }
        auto& leg = *route->mutable_legs()->Add();
        trim_tile_cache(*reader);
        TripLegBuilder::Build(options, controller, *reader, mode_costing, path.begin(), path.end(),
                              *origin, *destination, leg, algorithms, interrupt, edge_trimming,
                              intermediates);

        // advance the time for the next destination (i.e. algo origin) by the waiting_secs
        // of this origin (i.e. algo destination)
        // TODO(nils): why do we do this twice? above we also do it for a destination..
        if (origin->waiting_secs() && !origin->date_time().empty()) {
          auto origin_dt =
              DateTime::offset_date(origin->date_time(), in_tz, in_tz, -origin->waiting_secs());
          origin->set_date_time(origin_dt.date_time);
          origin->set_time_zone_offset(origin_dt.time_zone_offset);
          origin->set_time_zone_name(origin_dt.time_zone_name);
        }
        path.clear();
        edge_trimming.clear();
      }
    }

    // if we just made a leg that means we are done recording which algorithms were used
    if (path.empty())
      algorithms.clear();

    return true;
  };

  auto correlated = options.locations();
  bool allow_retry = true;

  // For each pair of locations
  auto origin = ++correlated.rbegin();
  while (origin != correlated.rend()) {
    auto destination = std::prev(origin);
    // Patch 0049: an exhausted search throws 447 inside route_two_locations,
    // so the low-reachability retry below never sees it.
    if (!route_two_locations(origin, destination)) {
      // Patch 0050: a 442 names the failed pair (original indices).
      const int64_t failed_origin = origin->correlation().original_index();
      const int64_t failed_destination = destination->correlation().original_index();
      const bool failed_pruned = searched_pruned(options, *destination);
      // if routing failed because an intermediate waypoint was snapped to the low reachability road
      // (such road lies in a small connectivity component that is not connected to other locations)
      // we should leave only high reachability candidates and try to route again
      if (allow_retry && destination != correlated.rbegin() && is_through_point(*destination) &&
          destination->correlation().edges_size() > 0 &&
          !is_highly_reachable(*destination, destination->correlation().edges(0))) {
        allow_retry = false;
        // for each intermediate waypoint remove candidates with low reachability
        correlated = options.locations();
        for (auto loc = std::next(correlated.begin()); loc != std::prev(correlated.end()); ++loc) {
          remove_path_edges(*loc,
                            [&loc](const auto& edge) { return !is_highly_reachable(*loc, edge); });
          // it doesn't make sense to continue if there are no more path edges
          if (loc->correlation().edges_size() == 0)
            // no route found
            throw valhalla_exception_t{442, failed_origin, failed_destination, failed_pruned};
        }
        // resets the entire state of all the legs of the route and starts completely
        // over from the beginning doing all the legs over
        route = nullptr;
        first_edge = {};
        edge_trimming.clear();
        path.clear();
        algorithms.clear();
        trip.mutable_routes()->Clear();
        origin = ++correlated.rbegin();
        continue;
      }
      // no route found
      throw valhalla_exception_t{442, failed_origin, failed_destination, failed_pruned};
    }
    trim_tile_cache(*reader);
    ++origin;
  }

  // maybe warn if we needed to change user provided hierarchy limits
  if (hierarchy_limits.warn())
    add_warning(api, allow_hierarchy_limits_modifications ? 210 : 209);
  // Reverse the legs because protobuf only has adding to the end
  std::reverse(route->mutable_legs()->begin(), route->mutable_legs()->end());
  // assign changed locations
  *api.mutable_options()->mutable_locations() = std::move(correlated);
}

void thor_worker_t::path_depart_at(Api& api, const std::string& costing) {
  // Things we'll need
  TripRoute* route = nullptr;
  GraphId last_edge;
  std::unordered_map<size_t, std::pair<EdgeTrimmingInfo, EdgeTrimmingInfo>> edge_trimming;
  std::vector<thor::PathInfo> path;
  std::vector<std::string> algorithms;
  const Options& options = api.options();
  const Costing_Options& costing_options =
      options.costings().find(options.costing_type())->second.options();
  valhalla::Trip& trip = *api.mutable_trip();
  trip.mutable_routes()->Reserve(options.alternates() + 1);

  // Patch 0050: the user provided hierarchy limits, one set per path algorithm
  // (we may use them interchangeably) and per pruning state of the destination
  // TODO: what about multimodal costing? we need to check the  hierarchy limits for all
  // costings that use hierarchy limits
  RequestHierarchyLimits hierarchy_limits(mode_costing[static_cast<uint32_t>(mode)], costing_options,
                                          hierarchy_limits_config_bidirectional_astar,
                                          hierarchy_limits_config_astar,
                                          allow_hierarchy_limits_modifications);

  graph_tile_ptr tile = nullptr;
  // Patch 0030: the reuse penalty exempts edges near the first location.
  const midgard::PointLL start_ll(options.locations(0).ll().lng(), options.locations(0).ll().lat());
  auto correlated = options.locations();
  // Patch 0033: set when a gate's every crossing turned back.
  bool skip_gate = false;
  uint32_t skipped_gates = 0;
  auto route_two_locations = [&, this](auto& origin, auto& destination) -> bool {
    // Get the algorithm type for this location pair
    thor::PathAlgorithm* path_algorithm =
        this->get_path_algorithm(costing, *origin, *destination, api);
    path_algorithm->Clear();
    algorithms.push_back(path_algorithm->name());
    LOG_INFO(std::string("algorithm::") + path_algorithm->name());

    // once we know which algorithm will be used, set the hierarchy limits accordingly
    const bool is_bidir = path_algorithm == &bidir_astar;
    hierarchy_limits.apply(is_bidir, *destination);

    // If we are continuing through a location we need to make sure we
    // only allow the edge that was used previously (avoid u-turns)
    if (is_through_point(*origin) && last_edge.is_valid()) {
      remove_path_edges(*origin,
                        [&last_edge](const auto& edge) { return edge.graph_id() != last_edge; });
    }
    // Patch 0033: a leg to a gate must not cross it backwards.
    auto& leg_cost = *mode_costing[static_cast<uint32_t>(mode)];
    leg_cost.SetGateBackEdges(gate_back_edges(*destination, *reader));

    // Get best path and keep it
    auto temp_paths = this->get_path(path_algorithm, *origin, *destination, costing, api);
    if (temp_paths.empty()) {
      leg_cost.SetGateBackEdges({});
      return false;
    }

    // Patch 0033 (Vamoto #209): gate lookahead -- "step back one
    // intersection and try the next-best road". A leg ending at a gate keeps
    // its crossing only if the next leg, routed from it, does not ride back
    // over the arrival (a dead-end valley behind the gate, too large for the
    // tile's not_thru flag). Otherwise that crossing is dropped from the gate
    // and the leg routed again; when every try retraces, the first leg stays.
    if (leg_cost.gate_lookahead() > 0 && temp_paths.size() == 1 &&
        destination->has_gate_heading_case() && is_through_point(*destination) &&
        std::next(destination) != correlated.end()) {
      const auto first_paths = temp_paths;
      const auto first_destination = *destination;
      bool clean = false;
      for (uint32_t tries = 0; tries <= leg_cost.gate_lookahead(); ++tries) {
        const auto& leg = temp_paths.front();
        const GraphId arrival = leg.back().edgeid;
        auto added = add_reused_edges(leg, leg_cost, *reader, start_ll);
        valhalla::Location from = *destination;
        remove_path_edges(from, [&arrival](const auto& e) { return e.graph_id() != arrival; });
        valhalla::Location to = *std::next(destination);
        auto* ahead_alg = this->get_path_algorithm(costing, from, to, api);
        ahead_alg->Clear();
        // Patch 0050: `ahead` is a search of the next pair: its destination's limits.
        hierarchy_limits.apply(ahead_alg == &bidir_astar, to);
        leg_cost.SetGateBackEdges(gate_back_edges(to, *reader));
        // Patch 0049: an exhausted `ahead` (or `again`) search throws 447 out of
        // get_path; an empty `ahead` below is a real "no road", never exhaustion.
        auto ahead = this->get_path(ahead_alg, from, to, costing, api);
        leg_cost.SetGateBackEdges(gate_back_edges(*destination, *reader));
        for (const auto& id : added) {
          leg_cost.RemoveReusedEdge(id);
        }
        // Patch 0058: a crossing in a village that the road runs past is none.
        const bool village = !ahead.empty() &&
                             village_detour_across(leg, ahead.front(), *reader, leg_cost);
        if (ahead.empty() || (!village && !retraces(leg, ahead.front(), *reader))) {
          clean = true;
          break;
        }
        const auto dropped = [&arrival](const auto& e) { return e.graph_id() == arrival; };
        // Patch 0052: another crossing must remain, by edge id. Counting the
        // candidates is not enough: the relaxed pass used to add a fallback
        // crossing twice, and dropping the arrival then emptied the gate.
        const bool another_crossing =
            !std::all_of(destination->correlation().edges().begin(),
                         destination->correlation().edges().end(), dropped);
        if (tries == leg_cost.gate_lookahead() || !another_crossing) {
          break;
        }
        remove_path_edges(*destination, dropped);
        path_algorithm = this->get_path_algorithm(costing, *origin, *destination, api);
        path_algorithm->Clear();
        hierarchy_limits.apply(path_algorithm == &bidir_astar, *destination);
        auto again = this->get_path(path_algorithm, *origin, *destination, costing, api);
        if (again.size() != 1) {
          break;
        }
        temp_paths.swap(again);
      }
      hierarchy_limits.apply(is_bidir, *destination);
      // The last gate standing is never skipped: without one a loop is S-S.
      const auto gates_left = std::count_if(correlated.begin(), correlated.end(),
                                            [](const auto& l) { return l.has_gate_heading_case(); });
      if (!clean && gates_left > 1) {
        // Every crossing turns back (a gate on a lone road heading away from
        // the next one): skip the gate, the leg goes on to the next
        // location. The caller drops it from the locations.
        *destination = first_destination;
        leg_cost.SetGateBackEdges({});
        skip_gate = true;
        return true;
      }
      if (!clean) {
        temp_paths = first_paths;
        *destination = first_destination;
      }
    }
    leg_cost.SetGateBackEdges({});

    // Patch 0058 (#230): no leg leaves a road just for a village beside it.
    if ((costing == "motorcycle" || costing == "motorcycle_curvy") && !costing_options.shortest()) {
      const auto on_road = [&](std::vector<PathInfo>& leg, bool recost) {
        const auto source_pct = percent_along(*origin, leg.front().edgeid);
        const auto target_pct = percent_along(*destination, leg.back().edgeid);
        if (!source_pct || !target_pct) {
          return VillageDetours{};
        }
        return remove_village_detours(leg, *reader, leg_cost, *source_pct, *target_pct,
                                      TimeInfo::make(*origin, *reader),
                                      options.date_time_type() == valhalla::Options::invariant,
                                      recost);
      };
      for (auto& temp_path : temp_paths) {
        const auto [ok, removed, left, kept] = on_road(temp_path, false);
        // A route that turns back through a village has no stretch to swap:
        // search once more with that village closed and its bypass priced like
        // the rest of the road. A gate keeps its crossing.
        if (left.empty() || temp_paths.size() > 1 || destination->has_gate_heading_case()) {
          continue;
        }
        // One search under the leg's own limits and nothing relaxed: when it
        // finds nothing the first path stays, so no warning or error leaves here.
        std::vector<std::vector<PathInfo>> again;
        {
          ClosedVillage closed(leg_cost);
          for (const auto& id : left) {
            for (const auto& e : {id, reader->GetOpposingEdgeId(id)}) {
              if (e.is_valid() && !percent_along(*origin, e) && !percent_along(*destination, e)) {
                closed.close(e);
              }
            }
          }
          valhalla::Location from = *origin;
          valhalla::Location to = *destination;
          path_algorithm->Clear();
          hierarchy_limits.apply(path_algorithm == &bidir_astar, *destination);
          leg_cost.set_pass(0);
          leg_cost.set_allow_destination_only(path_algorithm != &bidir_astar);
          leg_cost.set_allow_conditional_destination(false);
          ++path_searches_;
          try {
            again = path_algorithm->GetBestPath(from, to, *reader, mode_costing, mode, options);
          } catch (const std::bad_alloc&) { throw valhalla_exception_t{448}; }
          if (path_algorithm->search_budget_exhausted()) {
            again.clear();
          }
        }
        if (again.size() != 1 || again.front().empty()) {
          continue;
        }
        const auto checked = on_road(again.front(), true);
        const bool keeps_twisty = std::all_of(kept.begin(), kept.end(), [&](const GraphId& id) {
          return std::any_of(again.front().begin(), again.front().end(),
                             [&id](const PathInfo& p) { return p.edgeid == id; });
        });
        const auto was = path_traits(temp_path, *reader, leg_cost);
        const auto is = path_traits(again.front(), *reader, leg_cost);
        if (checked.ok && checked.left.empty() && keeps_twisty && is.doubled_back_m <= was.doubled_back_m &&
            is.ferry_m <= was.ferry_m && is.toll_m <= was.toll_m &&
            is.motorway_m <= was.motorway_m && is.preferred_m >= was.preferred_m &&
            again.front().back().elapsed_cost.secs <=
                kVillageDetourTimeRatio * temp_path.back().elapsed_cost.secs +
                    kVillageDetourTimeSlackS) {
          temp_path.swap(again.front());
        }
      }
      // Two alternates may be the same road now.
      const auto same = [](const std::vector<PathInfo>& a, const std::vector<PathInfo>& b) {
        return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                          [](const auto& x, const auto& y) { return x.edgeid == y.edgeid; });
      };
      for (size_t k = 1; k < temp_paths.size();) {
        const auto at = temp_paths.begin() + static_cast<std::ptrdiff_t>(k);
        if (std::any_of(temp_paths.begin(), at, [&](const auto& p) { return same(p, *at); })) {
          temp_paths.erase(at);
        } else {
          ++k;
        }
      }
    }

    for (auto& temp_path : temp_paths) {

      auto in_tz = reader->GetTimezoneFromEdge(temp_path.front().edgeid, tile);
      auto out_tz = reader->GetTimezoneFromEdge(temp_path.back().edgeid, tile);
      if ((origin->correlation().original_index() == 0) && (in_tz || out_tz)) {
        auto origin_dt = DateTime::offset_date(origin->date_time(), in_tz, in_tz, 0);

        origin->set_date_time(origin_dt.date_time);
        origin->set_time_zone_offset(origin_dt.time_zone_offset);
        origin->set_time_zone_name(origin_dt.time_zone_name);
      }
      // forward propagate time information
      if (!origin->date_time().empty() && (in_tz || out_tz)) {
        float offset = (options.date_time_type() != valhalla::Options::invariant)
                           ? (temp_path.back().elapsed_cost.secs + destination->waiting_secs())
                           : 0.0f;
        auto destination_dt = DateTime::offset_date(origin->date_time(), in_tz, out_tz, offset);
        destination->set_date_time(destination_dt.date_time);
        destination->set_time_zone_offset(destination_dt.time_zone_offset);
        destination->set_time_zone_name(destination_dt.time_zone_name);
      }

      last_edge = temp_path.back().edgeid;

      // Patch 0030: the later legs of this request pay for riding it again.
      add_reused_edges(temp_path, leg_cost, *reader, start_ll);

      // Merge through legs by updating the time and splicing the lists
      if (!path.empty()) {
        auto offset = path.back().elapsed_cost;
        auto distance_offset = path.back().path_distance;
        std::for_each(temp_path.begin(), temp_path.end(), [offset, distance_offset](PathInfo& i) {
          i.elapsed_cost += offset;
          i.path_distance += distance_offset;
        });

        // When stitching routes at an intermediate location we need to store information about where
        // along the edge it happened so triplegbuilder can properly cut the shape where the location
        // was and store that info to be serialized int he output
        auto at_node =
            intermediate_loc_edge_trimming(*origin, path.back().edgeid, temp_path.front().edgeid,
                                           edge_trimming, path.size() - 1, false);

        // Connects via the same edge so we only need it once
        if (path.back().edgeid == temp_path.front().edgeid && at_node) {
          path.pop_back();
        }

        path.insert(path.end(), temp_path.begin(), temp_path.end());
      } // Didnt need to merge
      else {
        path.swap(temp_path);
      }

      // Build trip path for this leg and add to the result if this
      // location is a BREAK or if this is the last location
      if (is_break_point(*destination)) {
        // Move origin back to the last break
        while (!is_break_point(*origin)) {
          --origin;
        }

        // Form output information based on path edges.
        if (trip.routes_size() == 0 || options.alternates() > 0) {
          route = trip.mutable_routes()->Add();
          route->mutable_legs()->Reserve(options.locations_size());
        }
        auto& leg = *route->mutable_legs()->Add();
        trim_tile_cache(*reader);
        thor::TripLegBuilder::Build(options, controller, *reader, mode_costing, path.begin(),
                                    path.end(), *origin, *destination, leg, algorithms, interrupt,
                                    edge_trimming, {std::next(origin), destination});

        path.clear();
        edge_trimming.clear();
      }
    }

    // if we just made a leg that means we are done recording which algorithms were used
    if (path.empty())
      algorithms.clear();

    return true;
  };

  bool allow_retry = true;

  // For each pair of locations
  auto destination = ++correlated.begin();
  while (destination != correlated.end()) {
    auto origin = std::prev(destination);
    const bool routed = route_two_locations(origin, destination);
    if (skip_gate) {
      skip_gate = false;
      ++skipped_gates;
      const int at = static_cast<int>(destination - correlated.begin());
      correlated.DeleteSubrange(at, 1);
      destination = correlated.begin() + at;
      continue;
    }
    // Patch 0049: an exhausted search throws 447 inside route_two_locations,
    // so the low-reachability retry below never sees it.
    if (!routed) {
      // Patch 0050: a 442 names the failed pair (original indices).
      const int64_t failed_origin = origin->correlation().original_index();
      const int64_t failed_destination = destination->correlation().original_index();
      const bool failed_pruned = searched_pruned(options, *destination);
      // if routing failed because an intermediate waypoint was snapped to the low reachability road
      // (such road lies in a small connectivity component that is not connected to other locations)
      // we should leave only high reachability candidates and try to route again
      if (allow_retry && origin != correlated.begin() && is_through_point(*origin) &&
          origin->correlation().edges_size() > 0 &&
          !is_highly_reachable(*origin, origin->correlation().edges(0))) {
        allow_retry = false;
        // for each intermediate waypoint remove candidates with low reachability
        correlated = options.locations();
        for (auto loc = std::next(correlated.begin()); loc != std::prev(correlated.end()); ++loc) {
          remove_path_edges(*loc,
                            [&loc](const auto& edge) { return !is_highly_reachable(*loc, edge); });
          // it doesn't make sense to continue if there are no more path edges
          if (loc->correlation().edges_size() == 0)
            // no route found
            throw valhalla_exception_t{442, failed_origin, failed_destination, failed_pruned};
        }
        // resets the entire state of all the legs of the route and starts completely
        // over from the beginning doing all the legs over
        route = nullptr;
        last_edge = {};
        mode_costing[static_cast<uint32_t>(mode)]->ClearReusedEdges();
        edge_trimming.clear();
        path.clear();
        algorithms.clear();
        trip.mutable_routes()->Clear();
        destination = ++correlated.begin();
        continue;
      }
      // no route found
      throw valhalla_exception_t{442, failed_origin, failed_destination, failed_pruned};
    }
    trim_tile_cache(*reader);
    ++destination;
  }
  // maybe warn if we needed to change user provided hierarchy limits
  if (hierarchy_limits.warn())
    add_warning(api, allow_hierarchy_limits_modifications ? 210 : 209);
  if (skipped_gates > 0)
    add_warning(api, 217, std::to_string(skipped_gates));

  // assign changed locations
  *api.mutable_options()->mutable_locations() = std::move(correlated);
}
} // namespace thor
} // namespace valhalla
