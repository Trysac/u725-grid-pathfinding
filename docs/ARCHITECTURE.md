# Architecture

`grid-pathfinding` is a small C++20 library in `trysac::grid_pathfinding`. The public API is one header, `include/trysac/grid_pathfinding/grid_pathfinding.hpp`; the implementation is `src/grid_pathfinding.cpp`.

## Model

- `Grid` stores a blocked flag and a cost (1 to 255) per cell, a `Movement` and a `CornerRule`. `Grid::can_step` is the single definition of a legal move; every algorithm uses it, so they cannot disagree about corners.
- A step costs 10 (straight) or 14 (diagonal) times the cost of the cell entered. All costs are `std::int64_t`, so results are identical on every system.
- Dimensions are limited (16384 per side, 2^24 cells) and raise `GridError` with a stable `code()`.

## Algorithms

- `astar`: lazy-deletion binary heap, octile heuristic with the smallest cost 1 (Manhattan for `Movement::Four`). It is consistent, so a cell is final the first time it is expanded.
- `jump_point_search`: requires one cost for all free cells. For `Movement::Eight` with `CornerRule::NoCutting` it jumps. A straight scan stops at the goal or where the cell behind-and-aside is blocked and the cell aside is free; a diagonal scan stops when a straight scan from the cell stops. With no corner cutting a diagonal move has no forced neighbours, and the straight moves are the only source of turns. Other configurations use A*. The result lists every cell, not only the jump points.
- `FlowField`: one Dijkstra from all goals over reversed edges (the cost of a move depends only on the cell entered), storing the best direction per cell. Blocked or out-of-bounds goals are ignored.
- `smooth`: greedy string pulling over Bresenham lines. A line replaces a segment only when every step is legal and the line costs no more than the segment, so smoothing never raises the cost.

## Memory

`SearchBuffers` holds the per-cell arrays and the open list. A search stamps cells with an epoch instead of clearing arrays. The `Path&` overloads reuse the capacity of the output, so a repeated search on a grid of the same size allocates nothing; the open list keeps its capacity between searches.

## Tests

The oracle `reference_cost` (tests/support.hpp) is a plain Dijkstra with its own corner logic. Property tests compare all algorithms with it on seeded random grids.
