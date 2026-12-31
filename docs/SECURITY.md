# Security notes

## Threat model

`grid-pathfinding` is a pure library without I/O and without dependencies beyond the C++ standard library. It processes caller-supplied grids and points in memory.

### Defended

- Invalid grid dimensions (zero, negative, above 16384 per side or above 2^24 cells) throw `GridError` with code `invalid_dimensions`.
- Cells outside the grid passed to `set_blocked`, `set_cost` or `cost` throw `GridError` with code `out_of_bounds`; `is_free` and `is_blocked` report outside cells as blocked.
- Costs outside 1 to 255 throw `GridError` with code `invalid_cost`.
- Illegal steps passed to `step_cost` throw `GridError` with code `illegal_step`.
- A path whose consecutive cells cannot be walked is rejected by `smooth` with code `invalid_path`.
- Storage access is bounds-checked (`at()`), so an index error cannot silently read or write other memory.
- Searches with `SearchBuffers` do not allocate once the buffers match the grid size.

### Not defended

- Memory exhaustion: a grid of up to 2^24 cells allocates per-cell arrays for the search and the flow field, so a caller who passes very large grids can use a large amount of memory.
- Running time: the library sets no limit on expansions or time; a search on a large open grid runs until it finds a path or exhausts the reachable cells.
- Concurrency: `Grid` and `SearchBuffers` have no synchronisation. Concurrent mutation of a grid, or sharing one `SearchBuffers` between threads, is undefined for the caller to prevent.
- Trust in inputs: the library does not validate the content of a `Path` beyond what `smooth` checks, and it does not authenticate the origin of grids.

## Publishing

Releases are git tags. No registry credentials are stored in the repository.
