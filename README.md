# grid-pathfinding

A*, jump point search and flow fields on 2D grids with terrain costs, corner rules and shared tests for optimal paths. C++20, standard library only.

Games copy A* again and again, with a wrong heuristic or paths that cut through the corners of walls. This library gives one tested implementation:

- `Grid` with `set_blocked`, `set_cost` (1 to 255), `Movement::Four` or `Movement::Eight` and `CornerRule::NoCutting` or `CornerRule::Allow`.
- `astar` with an admissible octile (or Manhattan) heuristic.
- `jump_point_search` for grids of uniform cost (it throws `std::invalid_argument` otherwise).
- `FlowField::build(grid, goals)` for the direction and cost to the nearest of several goals.
- `smooth` and `line_of_sight` to remove middle points of a path.
- `SearchBuffers` to run many searches without allocation.

Costs are integers: a straight step costs 10 and a diagonal one 14, multiplied by the cost of the cell entered, so results are equal on every system.

## Installation

The package is not published. Add the repository to your CMake project:

```cmake
add_subdirectory(u725-grid-pathfinding)
target_link_libraries(your_target PRIVATE trysac::grid_pathfinding)
```

## Usage

```cpp
#include <iostream>
#include "trysac/grid_pathfinding/grid_pathfinding.hpp"
int main() {
  namespace gp = trysac::grid_pathfinding;
  gp::Grid grid(5, 5);
  grid.set_cost({2, 2}, 5);
  const auto path = gp::astar(grid, {0, 0}, {4, 4});
  if (path) std::cout << path->cost << " " << path->cells.size() << '\n';
}
```

This prints `62 6`: the path goes around the expensive cell. The test `the README example prints 62 and 6` runs the same code.

For repeated searches use `SearchBuffers` with the `astar(grid, start, goal, buffers, out)` form: after the first search, a repeated one on the same grid size makes no allocation (a test counts them).

## Public API

- `Grid(width, height, movement = Movement::Eight, rule = CornerRule::NoCutting)`: `set_blocked(p, blocked = true)`, `set_cost(p, cost)`, `is_blocked`, `is_free`, `cost`, `can_step`, `step_cost`, `uniform_cost`.
- `astar(grid, start, goal)` and the `(grid, start, goal, buffers)` and `(grid, start, goal, buffers, out)` forms: return `std::optional<Path>`, or `bool` for the `out` form. `Path` holds `cells`, `cost` and `expanded`.
- `jump_point_search`: same forms as `astar`; throws `GridError` with code `non_uniform_cost` (a `std::invalid_argument`) when free cells have different costs.
- `FlowField::build(grid, goals)`: `cost`, `direction`, `reachable`, `path_from`; `FlowField::unreachable` marks cells with no route.
- `smooth(path, grid)` and `line_of_sight(grid, from, to)`.
- `SearchBuffers`: `reserve(grid)` and `cell_capacity()`. Use one instance per thread; a `const Grid` can be shared.
- Errors: `GridError` (a `std::invalid_argument`) with a stable `code()`: `invalid_dimensions`, `out_of_bounds`, `invalid_cost` (cost outside 1 to 255), `illegal_step`, `non_uniform_cost` and `invalid_path`.
- A start or goal that is outside the grid or blocked gives no path (`std::nullopt`). Start equal to goal gives one cell and cost 0.

## How to verify

```sh
cmake -P scripts/check.cmake -- tests
cmake -P scripts/check.cmake
```

The first command runs the Catch2 tests; the second runs every gate. The tests compare the costs of `astar`, `jump_point_search` and `FlowField` with a plain Dijkstra named `reference_cost` on 500 random grids with fixed seeds. No conformance suite is used. A timing comparison exists in the tests (`[.benchmark]`, run by name); it prints numbers and asserts nothing, and this README quotes none.

## Limits

- Width and height up to 16384 and at most 16,777,216 cells; larger grids throw `GridError`.
- `jump_point_search` uses jump rules for `Movement::Eight` with `CornerRule::NoCutting`; other configurations are searched with A*.
- `smooth` merges points only when the straight walk costs no more than the path it replaces.
- `smooth` throws `GridError` (`invalid_path`) when two consecutive path cells cannot be walked.

See [docs/SECURITY.md](docs/SECURITY.md) for the threat model.

## License

MIT.
