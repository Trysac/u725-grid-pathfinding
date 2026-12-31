# Project record

## Objective

Provide one tested implementation of A*, jump point search and flow fields on 2D grids with terrain costs, corner rules and optimal paths, so that games do not copy A* again with wrong heuristics or paths that cut through wall corners.

## Scope

- In scope: `Grid` with terrain costs, four- and eight-way movement, corner rules, `astar`, `jump_point_search` for uniform costs, `FlowField` for several goals, `Path`, `SearchBuffers`, `smooth` and `line_of_sight`, documented in [README.md](../README.md) and tested.
- Out of scope: navigation meshes, avoiding other units, 3D grids and maps larger than memory.

## Timeline

| Date | Event                                                 |
| ---- | ----------------------------------------------------- |
| 2026 | Repository created from the factory utility template. |

## Effort metrics

| Metric                  | Value               |
| ----------------------- | ------------------- |
| Tokens (input / output) | 17234304 / 545245   |
| Hours (human)           | pending measurement |
| Cost (USD)              | 2.0900              |
