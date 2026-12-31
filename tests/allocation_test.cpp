#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>

#include "trysac/grid_pathfinding/grid_pathfinding.hpp"

namespace {

std::atomic<std::size_t> g_allocations{0};

std::size_t allocation_count() { return g_allocations.load(); }

}  // namespace

// Counting replacements of the global allocation functions; the tests read the counter around one search.
void* operator new(std::size_t sz) {
  g_allocations.fetch_add(1);
  void* (*const raw_alloc)(std::size_t) = &std::malloc;
  auto* block = raw_alloc(sz == 0 ? 1 : sz);
  if (block == nullptr) {
    throw std::bad_alloc();
  }
  return block;
}

void operator delete(void* p) noexcept {
  void (*const raw_free)(void*) = &std::free;
  raw_free(p);
}

void operator delete(void* p, std::size_t /*size*/) noexcept {
  void (*const raw_free)(void*) = &std::free;
  raw_free(p);
}

namespace gp = trysac::grid_pathfinding;

namespace {

gp::Grid walled_grid() {
  gp::Grid grid(30, 30);
  for (int y = 0; y < 30; ++y) {
    for (int x = 0; x < 30; ++x) {
      if (x % 4 == 2 && y % 6 != 3) {
        grid.set_blocked(gp::Point{x, y});
      }
    }
  }
  return grid;
}

}  // namespace

TEST_CASE("a second astar search with SearchBuffers makes no allocation", "[buffers][allocation]") {
  const gp::Grid grid = walled_grid();
  gp::SearchBuffers buffers;
  gp::Path out;
  REQUIRE(gp::astar(grid, gp::Point{0, 0}, gp::Point{29, 29}, buffers, out));
  const gp::Path first = out;
  const std::size_t before = allocation_count();
  const bool found = gp::astar(grid, gp::Point{0, 0}, gp::Point{29, 29}, buffers, out);
  const std::size_t after = allocation_count();
  CHECK(found);
  CHECK(after == before);
  CHECK(out.cost == first.cost);
  CHECK(out.cells == first.cells);
}

TEST_CASE("a second jump_point_search with SearchBuffers makes no allocation", "[buffers][allocation]") {
  const gp::Grid grid = walled_grid();
  gp::SearchBuffers buffers;
  gp::Path out;
  REQUIRE(gp::jump_point_search(grid, gp::Point{0, 0}, gp::Point{29, 29}, buffers, out));
  const std::int64_t cost = out.cost;
  const std::size_t before = allocation_count();
  const bool found = gp::jump_point_search(grid, gp::Point{0, 0}, gp::Point{29, 29}, buffers, out);
  const std::size_t after = allocation_count();
  CHECK(found);
  CHECK(after == before);
  CHECK(out.cost == cost);
}

TEST_CASE("a failed search with reused buffers makes no allocation either", "[buffers][allocation]") {
  gp::Grid grid = walled_grid();
  grid.set_blocked(gp::Point{29, 28});
  grid.set_blocked(gp::Point{28, 29});
  grid.set_blocked(gp::Point{28, 28});
  gp::SearchBuffers buffers;
  gp::Path out;
  REQUIRE_FALSE(gp::astar(grid, gp::Point{0, 0}, gp::Point{29, 29}, buffers, out));
  const std::size_t before = allocation_count();
  const bool found = gp::astar(grid, gp::Point{0, 0}, gp::Point{29, 29}, buffers, out);
  const std::size_t after = allocation_count();
  CHECK_FALSE(found);
  CHECK(after == before);
}
