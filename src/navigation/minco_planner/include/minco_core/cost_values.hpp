#ifndef MINCO_PLANNER__COST_VALUES_HPP_
#define MINCO_PLANNER__COST_VALUES_HPP_

#include <cstdint>

namespace minco_planner::cost_values {

inline constexpr uint8_t FREE_SPACE = 0u;
inline constexpr uint8_t INSCRIBED_INFLATED_OBSTACLE = 253u;
inline constexpr uint8_t LETHAL_OBSTACLE = 254u;
inline constexpr uint8_t NO_INFORMATION = 255u;

}  // namespace minco_planner::cost_values

#endif  // MINCO_PLANNER__COST_VALUES_HPP_
