#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "support.hpp"
#include "trysac/grid_pathfinding/grid_pathfinding.hpp"

namespace gp = trysac::grid_pathfinding;
using gp::Point;
using support::grid_from_rows;
using support::need;

namespace {

template <typename F>
void expect_code(const F& f, const std::string& code) {
  try {
    f();
    FAIL("expected a GridError");
  } catch (const gp::GridError& error) {
    CHECK(error.code() == code);
  }
}

std::vector<std::string> maze_rows() {
  return {
      "....#.....", ".##.#.###.", ".#..#...#.", ".#.####.#.", ".#......#.", ".######.#.", "........#.", "#######...",
  };
}

}  // namespace

// `Grid grid(width, height)` with `set_blocked`, `set_cost` and `Movement::Four` or `Movement::Eight`.
TEST_CASE("grid rejects invalid dimensions, cells and costs", "[grid]") {
  expect_code([] { const gp::Grid grid(0, 5); }, "invalid_dimensions");
  expect_code([] { const gp::Grid grid(5, -1); }, "invalid_dimensions");
  expect_code([] { const gp::Grid grid(gp::kMaxDimension + 1, 1); }, "invalid_dimensions");
  expect_code([] { const gp::Grid grid(gp::kMaxDimension, gp::kMaxDimension); }, "invalid_dimensions");
  gp::Grid grid(4, 3);
  CHECK(grid.width() == 4);
  CHECK(grid.height() == 3);
  CHECK(grid.movement() == gp::Movement::Eight);
  CHECK(grid.corner_rule() == gp::CornerRule::NoCutting);
  expect_code([&] { grid.set_blocked(Point{4, 0}); }, "out_of_bounds");
  expect_code([&] { grid.set_cost(Point{0, 3}, 2); }, "out_of_bounds");
  expect_code([&] { grid.set_cost(Point{0, 0}, 0); }, "invalid_cost");
  expect_code([&] { grid.set_cost(Point{0, 0}, 256); }, "invalid_cost");
  expect_code([&] { static_cast<void>(grid.cost(Point{-1, 0})); }, "out_of_bounds");
  CHECK_THROWS_AS(gp::Grid(0, 0), std::invalid_argument);
}

TEST_CASE("grid reports blocked, free and cost", "[grid]") {
  gp::Grid grid(3, 3, gp::Movement::Four);
  CHECK(grid.movement() == gp::Movement::Four);
  grid.set_blocked(Point{1, 1});
  grid.set_cost(Point{2, 2}, 255);
  CHECK(grid.is_blocked(Point{1, 1}));
  CHECK_FALSE(grid.is_free(Point{1, 1}));
  CHECK(grid.is_blocked(Point{-1, 0}));
  CHECK(grid.is_blocked(Point{3, 0}));
  CHECK(grid.is_free(Point{0, 0}));
  CHECK(grid.cost(Point{2, 2}) == 255);
  CHECK(grid.cost(Point{0, 0}) == 1);
  grid.set_blocked(Point{1, 1}, false);
  CHECK(grid.is_free(Point{1, 1}));
}

TEST_CASE("step rules and step costs", "[grid]") {
  const gp::Grid grid = grid_from_rows({".#.", "...", "..."});
  CHECK(grid.can_step(Point{0, 0}, Point{0, 1}));
  CHECK_FALSE(grid.can_step(Point{0, 0}, Point{1, 1}));
  CHECK_FALSE(grid.can_step(Point{0, 0}, Point{1, 0}));
  CHECK_FALSE(grid.can_step(Point{0, 0}, Point{0, 0}));
  CHECK_FALSE(grid.can_step(Point{0, 0}, Point{2, 0}));
  CHECK_FALSE(grid.can_step(Point{0, 0}, Point{0, -2}));
  CHECK_FALSE(grid.can_step(Point{1, 0}, Point{0, 1}));
  CHECK(grid.step_cost(Point{0, 1}, Point{1, 0}) == 10);
  CHECK(grid.step_cost(Point{0, 1}, Point{1, 1}) == 14);
  expect_code([&] { static_cast<void>(grid.step_cost(Point{0, 0}, Point{1, 1})); }, "illegal_step");
}

TEST_CASE("uniform_cost ignores blocked cells", "[grid]") {
  gp::Grid grid(2, 2);
  CHECK(grid.uniform_cost() == 1);
  grid.set_cost(Point{1, 1}, 4);
  CHECK_FALSE(grid.uniform_cost().has_value());
  grid.set_blocked(Point{1, 1});
  CHECK(grid.uniform_cost() == 1);
  for (int y = 0; y < 2; ++y) {
    for (int x = 0; x < 2; ++x) {
      grid.set_blocked(Point{x, y});
    }
  }
  CHECK(grid.uniform_cost() == 1);
}

// `astar(grid, start, goal)` returns `Path` with `cells`, `cost` and `expanded`.
TEST_CASE("astar finds optimal paths on open grids", "[astar]") {
  const gp::Grid eight(5, 5);
  const gp::Path path = need(gp::astar(eight, Point{0, 0}, Point{4, 4}));
  CHECK(path.cost == 56);
  CHECK(path.cells.size() == 5);
  CHECK(path.expanded > 0);
  support::check_path(eight, path, Point{0, 0}, Point{4, 4});
  const gp::Grid four(5, 5, gp::Movement::Four);
  const gp::Path manhattan = need(gp::astar(four, Point{0, 0}, Point{4, 4}));
  CHECK(manhattan.cost == 80);
  CHECK(manhattan.cells.size() == 9);
}

TEST_CASE("integer costs multiply the entered cell", "[astar]") {
  const gp::Grid line = grid_from_rows({".5."});
  CHECK(need(gp::astar(line, Point{0, 0}, Point{2, 0})).cost == 60);
  const gp::Grid square = grid_from_rows({"..", ".2"});
  CHECK(need(gp::astar(square, Point{0, 0}, Point{1, 1})).cost == 28);
  gp::Grid heavy(2, 1);
  heavy.set_cost(Point{1, 0}, 255);
  CHECK(need(gp::astar(heavy, Point{0, 0}, Point{1, 0})).cost == 2550);
}

TEST_CASE("`start == goal` gives a path with one cell and cost `0`", "[astar]") {
  const gp::Grid grid(3, 3);
  const gp::Path path = need(gp::astar(grid, Point{1, 1}, Point{1, 1}));
  CHECK(path.cells.size() == 1);
  CHECK(path.cost == 0);
  const gp::Path jumped = need(gp::jump_point_search(grid, Point{1, 1}, Point{1, 1}));
  CHECK(jumped.cells.size() == 1);
  CHECK(jumped.cost == 0);
}

TEST_CASE("a start or goal outside or blocked gives `std::nullopt`", "[astar]") {
  gp::Grid grid(3, 3);
  grid.set_blocked(Point{2, 2});
  CHECK_FALSE(gp::astar(grid, Point{-1, 0}, Point{1, 1}).has_value());
  CHECK_FALSE(gp::astar(grid, Point{0, 0}, Point{3, 0}).has_value());
  CHECK_FALSE(gp::astar(grid, Point{0, 0}, Point{2, 2}).has_value());
  CHECK_FALSE(gp::astar(grid, Point{2, 2}, Point{0, 0}).has_value());
  CHECK_FALSE(gp::jump_point_search(grid, Point{-1, 0}, Point{1, 1}).has_value());
  CHECK_FALSE(gp::jump_point_search(grid, Point{0, 0}, Point{2, 2}).has_value());
  const gp::Grid walled = grid_from_rows({".#.", ".#.", ".#."});
  CHECK_FALSE(gp::astar(walled, Point{0, 0}, Point{2, 0}).has_value());
  CHECK_FALSE(gp::jump_point_search(walled, Point{0, 0}, Point{2, 0}).has_value());
}

// With `CornerRule::NoCutting` tested on maps of `3x3`.
TEST_CASE("NoCutting forbids diagonal steps between and beside blocked cells", "[astar][corner]") {
  const std::vector<std::string> between = {".#.", "#..", "..."};
  CHECK_FALSE(gp::astar(grid_from_rows(between), Point{0, 0}, Point{1, 1}).has_value());
  const gp::Grid cut_grid = grid_from_rows(between, gp::Movement::Eight, gp::CornerRule::Allow);
  CHECK(need(gp::astar(cut_grid, Point{0, 0}, Point{1, 1})).cost == 14);
  const std::vector<std::string> beside = {".#.", "...", "..."};
  const gp::Path around = need(gp::astar(grid_from_rows(beside), Point{0, 0}, Point{1, 1}));
  CHECK(around.cost == 20);
  CHECK(around.cells.size() == 3);
  const gp::Grid allowed_grid = grid_from_rows(beside, gp::Movement::Eight, gp::CornerRule::Allow);
  CHECK(need(gp::astar(allowed_grid, Point{0, 0}, Point{1, 1})).cost == 14);
  const gp::Grid side_grid = grid_from_rows({"...", "#..", "..."});
  CHECK(need(gp::astar(side_grid, Point{0, 0}, Point{1, 1})).cost == 20);
  const gp::Grid four_grid = grid_from_rows(beside, gp::Movement::Four);
  CHECK(need(gp::astar(four_grid, Point{0, 0}, Point{1, 1})).cost == 20);
}

TEST_CASE("`jump_point_search` gives the same cost as `astar` on uniform costs", "[jps]") {
  const std::vector<std::string> rows = maze_rows();
  const gp::Grid grid = grid_from_rows(rows);
  const gp::Path reference = need(gp::astar(grid, Point{0, 0}, Point{9, 7}));
  const gp::Path jumped = need(gp::jump_point_search(grid, Point{0, 0}, Point{9, 7}));
  CHECK(jumped.cost == reference.cost);
  support::check_path(grid, jumped, Point{0, 0}, Point{9, 7});
  std::vector<std::string> heavy = rows;
  for (std::string& row : heavy) {
    std::ranges::replace(row, '.', '3');
  }
  const gp::Grid heavy_grid = grid_from_rows(heavy);
  const gp::Path heavy_jump = need(gp::jump_point_search(heavy_grid, Point{0, 0}, Point{9, 7}));
  CHECK(heavy_jump.cost == reference.cost * 3);
  for (const gp::Movement movement : {gp::Movement::Four, gp::Movement::Eight}) {
    for (const gp::CornerRule rule : {gp::CornerRule::NoCutting, gp::CornerRule::Allow}) {
      const gp::Grid variant = grid_from_rows(rows, movement, rule);
      const gp::Path j = need(gp::jump_point_search(variant, Point{0, 0}, Point{9, 7}));
      const gp::Path a = need(gp::astar(variant, Point{0, 0}, Point{9, 7}));
      CHECK(j.cost == a.cost);
    }
  }
}

TEST_CASE("jump point search turns where a wall ends", "[jps]") {
  const gp::Grid grid = grid_from_rows({"..#..", "....#", "#####"});
  const gp::Path jumped = need(gp::jump_point_search(grid, Point{0, 1}, Point{3, 0}));
  const gp::Path reference = need(gp::astar(grid, Point{0, 1}, Point{3, 0}));
  CHECK(jumped.cost == reference.cost);
}

TEST_CASE("jump_point_search throws std::invalid_argument when costs differ", "[jps]") {
  const gp::Grid grid = grid_from_rows({"..", ".2"});
  CHECK_THROWS_AS(gp::jump_point_search(grid, Point{0, 0}, Point{1, 1}), std::invalid_argument);
  expect_code([&] { static_cast<void>(gp::jump_point_search(grid, Point{0, 0}, Point{0, 0})); }, "non_uniform_cost");
  gp::Grid blocked_odd(2, 2);
  blocked_odd.set_cost(Point{1, 1}, 9);
  blocked_odd.set_blocked(Point{1, 1});
  CHECK(gp::jump_point_search(blocked_odd, Point{0, 0}, Point{1, 0}).has_value());
}

// `FlowField::build(grid, goals)` and `unreachable`.
TEST_CASE("flow field gives direction and cost to the nearest of several goals", "[flow]") {
  const gp::Grid grid(5, 1);
  const std::vector<Point> goals{{0, 0}, {4, 0}};
  const gp::FlowField field = gp::FlowField::build(grid, goals);
  CHECK(field.width() == 5);
  CHECK(field.height() == 1);
  CHECK(field.cost(Point{0, 0}) == 0);
  CHECK(field.cost(Point{1, 0}) == 10);
  CHECK(field.cost(Point{2, 0}) == 20);
  CHECK(field.direction(Point{1, 0}) == Point{-1, 0});
  CHECK(field.direction(Point{3, 0}) == Point{1, 0});
  CHECK(field.direction(Point{4, 0}) == Point{0, 0});
  const gp::Path path = need(field.path_from(Point{3, 0}));
  CHECK(path.cost == 10);
  CHECK(path.cells.size() == 2);
  const gp::Path at_goal = need(field.path_from(Point{0, 0}));
  CHECK(at_goal.cells.size() == 1);
  CHECK(at_goal.cost == 0);
}

TEST_CASE("flow field marks other cells unreachable", "[flow]") {
  const gp::Grid grid = grid_from_rows({"..#..", "..#..", "..#.."});
  const gp::FlowField field = gp::FlowField::build(grid, {Point{0, 0}});
  CHECK(field.cost(Point{4, 2}) == gp::FlowField::unreachable);
  CHECK_FALSE(field.reachable(Point{4, 2}));
  CHECK(field.direction(Point{4, 2}) == Point{0, 0});
  CHECK_FALSE(field.path_from(Point{4, 2}).has_value());
  CHECK(field.cost(Point{2, 1}) == gp::FlowField::unreachable);
  CHECK(field.cost(Point{-1, 0}) == gp::FlowField::unreachable);
  CHECK(field.cost(Point{5, 0}) == gp::FlowField::unreachable);
  CHECK(field.direction(Point{-1, 0}) == Point{0, 0});
  CHECK_FALSE(field.path_from(Point{9, 9}).has_value());
  CHECK(field.reachable(Point{1, 2}));
  const gp::FlowField ignored = gp::FlowField::build(grid, {Point{-1, -1}, Point{2, 0}});
  CHECK_FALSE(ignored.reachable(Point{0, 0}));
  const gp::FlowField empty = gp::FlowField::build(grid, {});
  CHECK_FALSE(empty.reachable(Point{0, 0}));
  const gp::FlowField twice = gp::FlowField::build(grid, {Point{0, 0}, Point{0, 0}});
  CHECK(twice.cost(Point{0, 0}) == 0);
}

TEST_CASE("following the flow field from any cell gives the cost of astar", "[flow]") {
  const gp::Grid grid = grid_from_rows(maze_rows());
  const gp::FlowField field = gp::FlowField::build(grid, {Point{9, 7}});
  for (int y = 0; y < grid.height(); ++y) {
    for (int x = 0; x < grid.width(); ++x) {
      const Point from{x, y};
      const auto expected = gp::astar(grid, from, Point{9, 7});
      const auto followed = field.path_from(from);
      REQUIRE(expected.has_value() == followed.has_value());
      if (expected.has_value()) {
        const gp::Path walked = need(followed);
        CHECK(walked.cost == need(expected).cost);
        support::check_path(grid, walked, from, Point{9, 7});
      }
    }
  }
}

TEST_CASE("line_of_sight follows the movement and corner rules", "[smooth]") {
  const gp::Grid open(5, 5);
  CHECK(gp::line_of_sight(open, Point{0, 0}, Point{4, 2}));
  CHECK(gp::line_of_sight(open, Point{2, 2}, Point{2, 2}));
  CHECK(gp::line_of_sight(open, Point{4, 4}, Point{0, 0}));
  CHECK_FALSE(gp::line_of_sight(open, Point{0, 0}, Point{5, 0}));
  CHECK_FALSE(gp::line_of_sight(open, Point{-1, 0}, Point{2, 0}));
  const gp::Grid wall = grid_from_rows({".....", "..#..", "....."});
  CHECK_FALSE(gp::line_of_sight(wall, Point{0, 1}, Point{4, 1}));
  CHECK_FALSE(gp::line_of_sight(wall, Point{2, 1}, Point{4, 1}));
  const gp::Grid four(5, 5, gp::Movement::Four);
  CHECK(gp::line_of_sight(four, Point{0, 0}, Point{4, 0}));
  CHECK_FALSE(gp::line_of_sight(four, Point{0, 0}, Point{2, 2}));
  const std::vector<std::string> corner = {".#.", "...", "..."};
  CHECK_FALSE(gp::line_of_sight(grid_from_rows(corner), Point{0, 0}, Point{1, 1}));
  CHECK(
      gp::line_of_sight(grid_from_rows(corner, gp::Movement::Eight, gp::CornerRule::Allow), Point{0, 0}, Point{1, 1}));
}

// `smooth(path, grid)` removes middle points only when there is a free line, tested with `line_of_sight`.
TEST_CASE("smooth removes middle points only when there is a free line", "[smooth]") {
  const gp::Grid open(6, 6);
  const gp::Path path = need(gp::astar(open, Point{0, 0}, Point{5, 2}));
  CHECK(path.cost == 58);
  const gp::Path smoothed = gp::smooth(path, open);
  CHECK(smoothed.cells.size() == 2);
  CHECK(smoothed.cost == 58);
  CHECK(smoothed.expanded == path.expanded);

  const gp::Grid wall = grid_from_rows({".....", "..#..", "....."});
  const gp::Path around = need(gp::astar(wall, Point{0, 1}, Point{4, 1}));
  const gp::Path bent = gp::smooth(around, wall);
  CHECK(bent.cells.size() > 2);
  CHECK(bent.cells.size() <= around.cells.size());
  CHECK(bent.cost <= around.cost);
  CHECK(bent.cells.front() == Point{0, 1});
  CHECK(bent.cells.back() == Point{4, 1});
  for (std::size_t i = 1; i < bent.cells.size(); ++i) {
    CHECK(gp::line_of_sight(wall, bent.cells.at(i - 1), bent.cells.at(i)));
  }
}

TEST_CASE("smooth keeps a point when the straight line costs more", "[smooth]") {
  const gp::Grid grid = grid_from_rows({"...", ".9."});
  gp::Path path;
  path.cells = {Point{0, 1}, Point{1, 0}, Point{2, 1}};
  path.cost = 28;
  CHECK(gp::line_of_sight(grid, Point{0, 1}, Point{2, 1}));
  const gp::Path smoothed = gp::smooth(path, grid);
  CHECK(smoothed.cells.size() == 3);
  CHECK(smoothed.cost == 28);
}

TEST_CASE("smooth handles trivial and invalid paths", "[smooth]") {
  const gp::Grid grid(3, 3);
  const gp::Path empty;
  CHECK(gp::smooth(empty, grid).cells.empty());
  gp::Path single;
  single.cells = {Point{1, 1}};
  const gp::Path kept = gp::smooth(single, grid);
  CHECK(kept.cells.size() == 1);
  CHECK(kept.cost == 0);
  gp::Path broken;
  broken.cells = {Point{0, 0}, Point{5, 5}};
  expect_code([&] { static_cast<void>(gp::smooth(broken, grid)); }, "invalid_path");
}

TEST_CASE("`SearchBuffers` can be used again across grids", "[buffers]") {
  gp::SearchBuffers buffers;
  CHECK(buffers.cell_capacity() == 0);
  const gp::Grid small = grid_from_rows(maze_rows());
  const gp::Grid large(20, 20);
  for (int round = 0; round < 3; ++round) {
    const gp::Path a = need(gp::astar(small, Point{0, 0}, Point{9, 7}, buffers));
    const gp::Path b = need(gp::astar(large, Point{0, 0}, Point{19, 19}, buffers));
    const gp::Path c = need(gp::jump_point_search(small, Point{0, 0}, Point{9, 7}, buffers));
    const gp::Path fresh = need(gp::astar(small, Point{0, 0}, Point{9, 7}));
    CHECK(a.cost == fresh.cost);
    CHECK(b.cost == std::int64_t{19} * 14);
    CHECK(c.cost == a.cost);
  }
  buffers.reserve(small);
  CHECK(buffers.cell_capacity() == 80);
}

TEST_CASE("the README example prints 62 and 6", "[readme]") {
  gp::Grid grid(5, 5);
  grid.set_cost(Point{2, 2}, 5);
  const gp::Path path = need(gp::astar(grid, Point{0, 0}, Point{4, 4}));
  CHECK(path.cost == 62);
  CHECK(path.cells.size() == 6);
}
