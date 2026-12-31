# Integer costs, one move definition and jump rules limited to 8-way no-cutting grids

Status: accepted (generated, pending human review)

## Context

Game pathfinding code often uses floating point costs, a heuristic that overestimates, and corner rules that differ between algorithms, so results differ between systems and algorithms. Jump point search is only valid on grids with uniform cost and a particular corner rule.

## Decision

Costs are integers (10 straight, 14 diagonal, times the cost of the cell entered). Grid::can_step is the single definition of a legal move shared by A*, jump point search, flow fields and line of sight. jump_point_search throws on non-uniform costs and uses jump rules only for Movement::Eight with CornerRule::NoCutting, falling back to A* for the other configurations. Search memory lives in SearchBuffers with epoch stamps and Path& overloads so repeated searches do not allocate. A plain Dijkstra in the tests is the oracle.

## Consequences

Results are exactly equal across systems and algorithms, and the three searches can be tested against one oracle. Jump point search gives no speed-up on Four movement or when corner cutting is allowed. smooth only merges segments that do not cost more, so it can keep points a purely geometric smoother would remove. The open list capacity only grows, so memory stays at the high-water mark of the buffers.
