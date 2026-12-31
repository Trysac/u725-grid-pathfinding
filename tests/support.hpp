#pragma once

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "trysac/grid_pathfinding/grid_pathfinding.hpp"

namespace support {

namespace gp = trysac::grid_pathfinding;

/// Returns the value of an optional or throws, so tests read it without unchecked access.
template <typename T>
T need(const std::optional<T>& value) {
  if (!value.has_value()) {
    throw std::logic_error("expected a value");
  }
  return *value;
}

/// Builds a grid from rows: '#' is blocked, '1'..'9' is a terrain cost, anything else is a free cell of cost 1.
inline gp::Grid grid_from_rows(const std::vector<std::string>& rows, gp::Movement movement = gp::Movement::Eight,
                               gp::CornerRule rule = gp::CornerRule::NoCutting) {
  gp::Grid grid(static_cast<int>(rows.front().size()), static_cast<int>(rows.size()), movement, rule);
  for (std::size_t y = 0; y < rows.size(); ++y) {
    const std::string& row = rows.at(y);
    for (std::size_t x = 0; x < row.size(); ++x) {
      const gp::Point p{static_cast<int>(x), static_cast<int>(y)};
      const char c = row.at(x);
      if (c == '#') {
        grid.set_blocked(p);
      } else if (c >= '1' && c <= '9') {
        grid.set_cost(p, c - '0');
      }
    }
  }
  return grid;
}

/// A plain Dijkstra with its own corner logic, used as the oracle.
inline std::optional<std::int64_t> reference_cost(const gp::Grid& grid, gp::Point start, gp::Point goal) {
  if (grid.is_blocked(start) || grid.is_blocked(goal)) {
    return std::nullopt;
  }
  const int w = grid.width();
  const int h = grid.height();
  const auto n = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  constexpr std::int64_t inf = std::numeric_limits<std::int64_t>::max();
  std::vector<std::int64_t> dist(n, inf);
  std::vector<char> done(n, 0);
  const auto idx = [w](gp::Point p) { return static_cast<std::size_t>((static_cast<std::int64_t>(p.y) * w) + p.x); };
  dist.at(idx(start)) = 0;
  for (;;) {
    std::size_t best = n;
    for (std::size_t i = 0; i < n; ++i) {
      if (done.at(i) == 0 && dist.at(i) != inf && (best == n || dist.at(i) < dist.at(best))) {
        best = i;
      }
    }
    if (best == n) {
      break;
    }
    done.at(best) = 1;
    const gp::Point u{static_cast<int>(best) % w, static_cast<int>(best) / w};
    if (u == goal) {
      break;
    }
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const bool diagonal = dx != 0 && dy != 0;
        if ((dx == 0 && dy == 0) || (diagonal && grid.movement() == gp::Movement::Four)) {
          continue;
        }
        const gp::Point v{u.x + dx, u.y + dy};
        if (grid.is_blocked(v)) {
          continue;
        }
        if (diagonal && grid.corner_rule() == gp::CornerRule::NoCutting &&
            (grid.is_blocked(gp::Point{u.x + dx, u.y}) || grid.is_blocked(gp::Point{u.x, u.y + dy}))) {
          continue;
        }
        const std::int64_t step = (diagonal ? 14 : 10) * static_cast<std::int64_t>(grid.cost(v));
        std::int64_t& target = dist.at(idx(v));
        target = std::min(target, dist.at(best) + step);
      }
    }
  }
  if (dist.at(idx(goal)) == inf) {
    return std::nullopt;
  }
  return dist.at(idx(goal));
}

/// Checks ends, every step and the summed cost of a path.
inline void check_path(const gp::Grid& grid, const gp::Path& path, gp::Point start, gp::Point goal) {
  REQUIRE_FALSE(path.cells.empty());
  CHECK(path.cells.front() == start);
  CHECK(path.cells.back() == goal);
  std::int64_t total = 0;
  for (std::size_t i = 1; i < path.cells.size(); ++i) {
    const gp::Point cur = path.cells.at(i);
    const gp::Point prev = path.cells.at(i - 1);
    const gp::Point step{cur.x - prev.x, cur.y - prev.y};
    REQUIRE(grid.can_step(prev, step));
    total += grid.step_cost(prev, step);
  }
  CHECK(total == path.cost);
}

}  // namespace support
