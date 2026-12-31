# Testing

## Running

```sh
cmake -P scripts/check.cmake -- tests   # Catch2 tests
cmake -P scripts/check.cmake            # every gate
```

## Test files

- `tests/support.hpp`: helpers shared by the tests. `need` unwraps an optional or throws; `grid_from_rows` builds a grid from text rows (`#` is blocked, `1` to `9` a cost); `reference_cost` is a plain Dijkstra used as the oracle; `check_path` verifies ends, every step and the summed cost of a path.
- `tests/text_test.cpp`: unit tests of `Grid` validation and queries, step rules and step costs, `uniform_cost`, `astar` on open and terrain grids, `start == goal`, blocked or outside endpoints, `NoCutting` corner rules on a 3x3 map, `jump_point_search` against `astar` and its exception on non-uniform costs, `FlowField` directions and unreachable cells, `line_of_sight`, `smooth` (including invalid and trivial paths), reuse of `SearchBuffers` and the README example.
- `tests/text_properties_test.cpp`: property tests on seeded random grids. 500 grids with fixed seeds compare `astar`, `jump_point_search` and `FlowField` with `reference_cost`; 300 larger eight-way grids compare `jump_point_search`; 200 grids check that `smooth` never raises the cost, keeps the ends and yields only lines that `line_of_sight` accepts. It also contains a hidden `[.benchmark]` test that prints timings for 20 runs and asserts no time.
- `tests/allocation_test.cpp`: replaces the global `operator new` with a counting version and checks that a second `astar`, a second `jump_point_search` and a repeated failed `astar`, each with reused `SearchBuffers`, make no allocation.

## Policy

- Tests use only the public API and the standard library; they use no network and no wall clock for assertions.
- Random inputs come from `std::mt19937` with fixed seeds, so runs are repeatable.

## Layout

Tests live in `tests/`, all linked into one Catch2 executable.
