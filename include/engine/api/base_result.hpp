#ifndef ENGINE_API_BASE_RESULT_HPP
#define ENGINE_API_BASE_RESULT_HPP

#include <variant>

#include <string>

#include "util/json_container.hpp"

namespace osrm::engine::api
{
using ResultT = std::variant<util::json::Object, std::string>;
} // namespace osrm::engine::api

#endif
