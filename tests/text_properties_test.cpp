#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <optional>
#include <random>
#include <utility>
#include <vector>

#include "support.hpp"
#include "trysac/grid_pathfinding/grid_pathfinding.hpp"

namespace gp = trysac::grid_pathfinding;
using gp::Point;

namespace {

struct Scenario {
  gp::Grid grid;
  Point start;
  Point goal;
  std::vector<Point> goals;
};

Scenario make_scenario(std::uint32_t seed, gp::Movement movement, gp::CornerRule rule, int uniform_cost, int max_side,
                       int density) {
  std::mt19937 rng(seed);
  const auto side = static_cast<std::uint32_t>(max_side - 1);
  const int width = 2 + static_cast<int>(rng() % side);
  const int height = 2 + static_cast<int>(rng() % side);
  gp::Grid grid(width, height, movement, rule);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const Point p{x, y};
      const bool blocked = rng() % 100U < static_cast<std::uint32_t>(density);
      const int cost = 1 + static_cast<int>(rng() % 9U);
      if (blocked) {
        grid.set_blocked(p);
      }
      grid.set_cost(p, uniform_cost > 0 ? uniform_cost : cost);
    }
  }
  const auto pick = [&] {
    const int x = static_cast<int>(rng() % static_cast<std::uint32_t>(width));
    const int y = static_cast<int>(rng() % static_cast<std::uint32_t>(height));
    return Point{x, y};
  };
  const Point start = pick();
  const Point goal = pick();
  std::vector<Point> goals{goal, pick(), pick()};
  return Scenario{.grid = std::move(grid), .start = start, .goal = goal, .goals = std::move(goals)};
}

void check_against_reference(const Scenario& sc, bool uniform) {
  const auto expected = support::reference_cost(sc.grid, sc.start, sc.goal);
  const auto found = gp::astar(sc.grid, sc.start, sc.goal);
  REQUIRE(found.has_value() == expected.has_value());
  if (expected) {
    CHECK(support::need(found).cost == support::need(expected));
    support::check_path(sc.grid, support::need(found), sc.start, sc.goal);
  }
  const gp::FlowField field = gp::FlowField::build(sc.grid, {sc.goal});
  CHECK(field.cost(sc.start) == expected.value_or(gp::FlowField::unreachable));
  const auto followed = field.path_from(sc.start);
  REQUIRE(followed.has_value() == expected.has_value());
  if (expected) {
    CHECK(support::need(followed).cost == support::need(expected));
    support::check_path(sc.grid, support::need(followed), sc.start, sc.goal);
  }
  std::int64_t nearest = gp::FlowField::unreachable;
  for (const Point goal : sc.goals) {
    const auto candidate = support::reference_cost(sc.grid, sc.start, goal);
    if (candidate.has_value() && support::need(candidate) < nearest) {
      nearest = support::need(candidate);
    }
  }
  CHECK(gp::FlowField::build(sc.grid, sc.goals).cost(sc.start) == nearest);
  if (uniform) {
    const auto jumped = gp::jump_point_search(sc.grid, sc.start, sc.goal);
    REQUIRE(jumped.has_value() == expected.has_value());
    if (expected) {
      CHECK(support::need(jumped).cost == support::need(expected));
      support::check_path(sc.grid, support::need(jumped), sc.start, sc.goal);
    }
  }
}

}  // namespace

TEST_CASE("costs of astar, jump point search and flow field equal reference_cost on 500 random grids",
          "[property][reference]") {
  for (std::uint32_t seed = 0; seed < 500; ++seed) {
    INFO("seed " << seed);
    const gp::Movement movement = seed % 2 == 0 ? gp::Movement::Eight : gp::Movement::Four;
    const gp::CornerRule rule = (seed / 2) % 2 == 0 ? gp::CornerRule::NoCutting : gp::CornerRule::Allow;
    check_against_reference(make_scenario(seed, movement, rule, 0, 12, 28), false);
    check_against_reference(make_scenario(seed, movement, rule, 1 + static_cast<int>(seed % 4), 12, 28), true);
  }
}

TEST_CASE("jump point search equals reference_cost on larger eight-way grids", "[property][reference]") {
  for (std::uint32_t seed = 1000; seed < 1300; ++seed) {
    INFO("seed " << seed);
    const int density = 15 + static_cast<int>(seed % 25);
    check_against_reference(make_scenario(seed, gp::Movement::Eight, gp::CornerRule::NoCutting, 2, 30, density), true);
  }
}

TEST_CASE("smoothing never raises the cost and keeps the ends", "[property][smooth]") {
  for (std::uint32_t seed = 2000; seed < 2200; ++seed) {
    INFO("seed " << seed);
    const Scenario sc = make_scenario(seed, gp::Movement::Eight, gp::CornerRule::NoCutting, 0, 14, 20);
    const auto path = gp::astar(sc.grid, sc.start, sc.goal);
    if (!path) {
      continue;
    }
    const gp::Path original = support::need(path);
    const gp::Path smoothed = gp::smooth(original, sc.grid);
    CHECK(smoothed.cost <= original.cost);
    CHECK(smoothed.cells.front() == sc.start);
    CHECK(smoothed.cells.back() == sc.goal);
    CHECK(smoothed.cells.size() <= original.cells.size());
    for (std::size_t i = 1; i < smoothed.cells.size(); ++i) {
      CHECK(gp::line_of_sight(sc.grid, smoothed.cells.at(i - 1), smoothed.cells.at(i)));
    }
  }
}

// Prints the numbers of a comparison between the searches; it asserts no time and runs only when asked for.
TEST_CASE("timing comparison prints its numbers", "[.benchmark]") {
  gp::Grid grid(200, 200);
  for (int y = 0; y < 200; ++y) {
    for (int x = 0; x < 200; ++x) {
      if (x % 10 == 5 && y % 25 != 12) {
        grid.set_blocked(Point{x, y});
      }
    }
  }
  gp::SearchBuffers buffers;
  gp::Path out;
  const auto measure = [&](const char* name, auto&& search) {
    const auto begin = std::chrono::steady_clock::now();
    bool found = false;
    for (int i = 0; i < 20; ++i) {
      found = search();
    }
    const auto micros =
        std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - begin).count();
    std::cout << name << ": found=" << found << " cost=" << out.cost << " expanded=" << out.expanded
              << " microseconds_for_20_runs=" << micros << '\n';
    CHECK(found);
  };
  measure("astar", [&] { return gp::astar(grid, Point{0, 0}, Point{199, 199}, buffers, out); });
  measure("jump_point_search", [&] { return gp::jump_point_search(grid, Point{0, 0}, Point{199, 199}, buffers, out); });
}
