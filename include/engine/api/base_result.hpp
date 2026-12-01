#ifndef ENGINE_API_BASE_RESULT_HPP
#define ENGINE_API_BASE_RESULT_HPP

#include <variant>

// Keep the wrapper for the existing C++ overloads; only JSON is supported.

#include "util/json_container.hpp"

namespace osrm::engine::api
{
using ResultT = std::variant<util::json::Object>;
} // namespace osrm::engine::api

#endif
