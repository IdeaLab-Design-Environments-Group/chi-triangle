#ifndef CHITRI_EXPORT_HPP
#define CHITRI_EXPORT_HPP

#include <nlohmann/json.hpp>

#include "chitri/params.hpp"
#include "chitri/solve.hpp"

// The result JSON, as schema/result.schema.json describes it.
namespace chitri {

nlohmann::json result_json(const solution& s, const params& p);

}  // namespace chitri

#endif  // CHITRI_EXPORT_HPP
