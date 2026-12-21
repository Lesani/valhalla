#ifndef VALHALLA_SIF_MOTORCYCLECOST_H_
#define VALHALLA_SIF_MOTORCYCLECOST_H_

#include <valhalla/baldr/rapidjson_fwd.h>
#include <valhalla/proto/options.pb.h>
#include <valhalla/sif/dynamiccost.h>

namespace valhalla {
namespace sif {

// Bit 0: all motorways, bit 1: paid motorways, from the selected costing.
inline uint32_t motorway_restrictions(const Options& options) {
  const auto type = options.costing_type();
  if (type != Costing::motorcycle && type != Costing::motorcycle_curvy) {
    return 0;
  }
  const auto costing = options.costings().find(type);
  if (costing == options.costings().end()) {
    return 0;
  }
  const auto& flags = costing->second.options();
  return (flags.exclude_motorways() ? 1 : 0) | (flags.exclude_paid_motorways() ? 2 : 0);
}

/**
 * Parses the motorcycle cost options from json and stores values in pbf.
 * @param doc The json request represented as a DOM tree.
 * @param costing_options_key A string representing the location in the DOM tree where the costing
 *                            options are stored.
 * @param pbf_costing         A mutable protocol buffer where the parsed json values will be stored.
 */
void ParseMotorcycleCostOptions(const rapidjson::Document& doc,
                                const std::string& costing_options_key,
                                Costing* pbf_costing,
                                google::protobuf::RepeatedPtrField<CodedDescription>& warnings);

/**
 * Create motorcycle cost method. This is derived from auto costing and
 * uses the same rules except for some different access restrictions
 * and the tendency to avoid hills
 * @param  costing pbf with request options.
 */
cost_ptr_t CreateMotorcycleCost(const Costing& costing);

/**
 * Parses the motorcycle_curvy cost options from json and stores values in pbf.
 * Issue 03 (API tracer): delegates to ParseMotorcycleCostOptions until the
 * curvy-routing options are added in Issues 06 (curvy_alpha) and 08
 * (use_scenic_tolls).
 */
void ParseMotorcycleCurvyCostOptions(const rapidjson::Document& doc,
                                     const std::string& costing_options_key,
                                     Costing* pbf_costing,
                                     google::protobuf::RepeatedPtrField<CodedDescription>& warnings);

/**
 * Create the curvy-routing motorcycle cost method (better_mc_routing v1).
 * Issue 03: returns a MotorcycleCurvyCost that inherits MotorcycleCost
 * behavior unchanged. Algorithm work lands in subsequent issues.
 * @param  costing pbf with request options.
 */
cost_ptr_t CreateMotorcycleCurvyCost(const Costing& costing);

} // namespace sif
} // namespace valhalla

#endif // VALHALLA_SIF_MOTORCYCLECOST_H_
