/// @file
/// @brief A*, jump point search and flow fields on 2D grids with terrain costs and corner rules.
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

/// @brief The public API of this library.
namespace trysac::grid_pathfinding {

/// @brief Largest accepted grid width or height.
inline constexpr int kMaxDimension = 16384;

/// @brief Largest accepted number of cells (width times height).
inline constexpr std::int64_t kMaxCells = std::int64_t{16777216};

/// @brief The single error type of the library; `code()` is a stable machine-readable identifier.
///
/// Codes: `invalid_dimensions`, `out_of_bounds`, `invalid_cost`, `illegal_step`, `non_uniform_cost`, `invalid_path`.
class GridError : public std::invalid_argument {
 public:
  /// @brief Creates the error.
  /// @param code Stable machine-readable code.
  /// @param message Short human-readable message.
  GridError(std::string code, const std::string& message);

  /// @brief The stable machine-readable code.
  /// @return The code.
  [[nodiscard]] const std::string& code() const noexcept;

 private:
  std::string code_;
};

/// @brief A cell coordinate or a step vector.
struct Point {
  int x{0};  ///< Column, growing to the right.
  int y{0};  ///< Row, growing downward.

  /// @brief Creates the point (0, 0).
  constexpr Point() noexcept = default;
  /// @brief Creates a point.
  /// @param px Column.
  /// @param py Row.
  constexpr Point(int px, int py) noexcept : x(px), y(py) {}

  /// @brief Member-wise equality.
  /// @param other The point to compare with.
  /// @return True when both coordinates are equal.
  bool operator==(const Point& other) const = default;
};

/// @brief The moves a unit can make.
enum class Movement : std::uint8_t {
  Four,   ///< Straight steps only.
  Eight,  ///< Straight and diagonal steps.
};

/// @brief What a diagonal step may do next to blocked cells.
enum class CornerRule : std::uint8_t {
  NoCutting,  ///< A diagonal step needs both side cells free.
  Allow,      ///< A diagonal step only needs a free destination.
};

/// @brief A rectangular map of cells with a terrain cost from 1 to 255 and a blocked flag.
///
/// A straight step costs 10 and a diagonal step 14, multiplied by the cost of the cell entered.
class Grid {
 public:
  /// @brief Creates a grid of free cells with cost 1.
  /// @param width Number of columns, 1 to kMaxDimension.
  /// @param height Number of rows, 1 to kMaxDimension.
  /// @param movement The allowed moves.
  /// @param rule The corner rule for diagonal steps.
  /// @throws GridError (`invalid_dimensions`) when a size or the cell count is out of range.
  Grid(int width, int height, Movement movement = Movement::Eight, CornerRule rule = CornerRule::NoCutting);

  /// @brief Number of columns.
  /// @return The width.
  [[nodiscard]] int width() const noexcept;
  /// @brief Number of rows.
  /// @return The height.
  [[nodiscard]] int height() const noexcept;
  /// @brief The allowed moves.
  /// @return The movement.
  [[nodiscard]] Movement movement() const noexcept;
  /// @brief The corner rule.
  /// @return The rule.
  [[nodiscard]] CornerRule corner_rule() const noexcept;

  /// @brief Tells whether a point lies on the grid.
  /// @param p The point.
  /// @return True when inside.
  [[nodiscard]] bool in_bounds(Point p) const noexcept;
  /// @brief Blocks or unblocks a cell.
  /// @param p The cell.
  /// @param blocked The new state.
  /// @throws GridError (`out_of_bounds`) when the cell is outside.
  void set_blocked(Point p, bool blocked = true);
  /// @brief Sets the terrain cost of a cell.
  /// @param p The cell.
  /// @param cost The cost, 1 to 255.
  /// @throws GridError (`out_of_bounds`, `invalid_cost`) for a bad cell or cost.
  void set_cost(Point p, int cost);
  /// @brief Tells whether a cell is blocked; cells outside count as blocked.
  /// @param p The cell.
  /// @return True when blocked or outside.
  [[nodiscard]] bool is_blocked(Point p) const;
  /// @brief Tells whether a cell is inside and not blocked.
  /// @param p The cell.
  /// @return True when free.
  [[nodiscard]] bool is_free(Point p) const;
  /// @brief The terrain cost of a cell.
  /// @param p The cell.
  /// @return The cost from 1 to 255.
  /// @throws GridError (`out_of_bounds`) when the cell is outside.
  [[nodiscard]] int cost(Point p) const;
  /// @brief Tells whether a unit may move one step from a cell, under the movement and corner rule.
  /// @param from The cell the unit is in.
  /// @param step A step with each coordinate in -1..1, not both 0.
  /// @return True when both cells are free and the step is allowed.
  [[nodiscard]] bool can_step(Point from, Point step) const;
  /// @brief The cost of one allowed step: 10 or 14 times the cost of the cell entered.
  /// @param from The cell the unit is in.
  /// @param step The step.
  /// @return The integer cost.
  /// @throws GridError (`illegal_step`) when the step is not allowed.
  [[nodiscard]] std::int64_t step_cost(Point from, Point step) const;
  /// @brief The common cost of all free cells.
  /// @return The cost (1 when no cell is free), or std::nullopt when free cells differ in cost.
  [[nodiscard]] std::optional<int> uniform_cost() const;

 private:
  [[nodiscard]] std::size_t index(Point p) const noexcept;

  int width_;
  int height_;
  Movement movement_;
  CornerRule corner_rule_;
  std::vector<std::uint8_t> blocked_;
  std::vector<std::uint8_t> cost_;
};

/// @brief A found path.
struct Path {
  std::vector<Point> cells;  ///< The cells from start to goal, inclusive.
  std::int64_t cost{0};      ///< The integer cost of the path.
  std::size_t expanded{0};   ///< Number of nodes the search expanded.
};

/// @brief Internal helpers of the library.
namespace detail {

/// @brief An entry of the open list.
struct HeapEntry {
  std::int64_t f;     ///< Estimated total cost.
  std::int32_t node;  ///< Cell index.
};

/// @brief Gives the search code access to the buffers.
struct SearchAccess;

}  // namespace detail

/// @brief Memory of a search, reusable to avoid allocation in later searches on grids of the same size.
///
/// The open list only grows, so a repeated search that needs no more room does not allocate.
/// An instance is not safe to share between threads: use one per thread. A const Grid can be shared.
class SearchBuffers {
 public:
  /// @brief Creates empty buffers.
  SearchBuffers() = default;

  /// @brief Allocates everything a search on this grid needs.
  /// @param grid The grid to prepare for.
  void reserve(const Grid& grid);

  /// @brief Number of cells the buffers are sized for.
  /// @return The cell count.
  [[nodiscard]] std::size_t cell_capacity() const noexcept;

 private:
  friend struct detail::SearchAccess;

  std::vector<std::int64_t> g_;
  std::vector<std::int32_t> parent_;
  std::vector<std::uint32_t> seen_;
  std::vector<std::uint32_t> closed_;
  std::vector<detail::HeapEntry> heap_;
  std::uint32_t epoch_{0};
};

/// @brief Finds a cheapest path with A* and an octile (or Manhattan for Four) heuristic.
/// @param grid The map.
/// @param start The first cell.
/// @param goal The last cell.
/// @return The path, or std::nullopt when there is none or an end is outside or blocked.
[[nodiscard]] std::optional<Path> astar(const Grid& grid, Point start, Point goal);

/// @brief Like astar(grid, start, goal) with caller-owned buffers.
/// @param grid The map.
/// @param start The first cell.
/// @param goal The last cell.
/// @param buffers Memory reused across searches.
/// @return The path, or std::nullopt when there is none.
[[nodiscard]] std::optional<Path> astar(const Grid& grid, Point start, Point goal, SearchBuffers& buffers);

/// @brief Allocation-free form: writes the result into `out`, reusing its capacity.
/// @param grid The map.
/// @param start The first cell.
/// @param goal The last cell.
/// @param buffers Memory reused across searches.
/// @param out Receives the path; empty when none is found.
/// @return True when a path was found.
[[nodiscard]] bool astar(const Grid& grid, Point start, Point goal, SearchBuffers& buffers, Path& out);

/// @brief Finds a cheapest path with jump point search; the cost equals astar on uniform-cost grids.
///
/// The jump rules apply to Movement::Eight with CornerRule::NoCutting; other configurations use A*.
/// @param grid The map; all free cells must have the same cost.
/// @param start The first cell.
/// @param goal The last cell.
/// @return The path with every cell, or std::nullopt when there is none.
/// @throws GridError (`non_uniform_cost`, an std::invalid_argument) when free cells differ in cost.
[[nodiscard]] std::optional<Path> jump_point_search(const Grid& grid, Point start, Point goal);

/// @brief Like jump_point_search(grid, start, goal) with caller-owned buffers.
/// @param grid The map.
/// @param start The first cell.
/// @param goal The last cell.
/// @param buffers Memory reused across searches.
/// @return The path, or std::nullopt when there is none.
/// @throws GridError (`non_uniform_cost`) when free cells differ in cost.
[[nodiscard]] std::optional<Path> jump_point_search(const Grid& grid, Point start, Point goal, SearchBuffers& buffers);

/// @brief Allocation-free form of jump_point_search.
/// @param grid The map.
/// @param start The first cell.
/// @param goal The last cell.
/// @param buffers Memory reused across searches.
/// @param out Receives the path; empty when none is found.
/// @return True when a path was found.
/// @throws GridError (`non_uniform_cost`) when free cells differ in cost.
[[nodiscard]] bool jump_point_search(const Grid& grid, Point start, Point goal, SearchBuffers& buffers, Path& out);

/// @brief Cost and direction to the nearest of several goals, for every cell.
class FlowField {
 public:
  /// @brief The cost of a cell that cannot reach any goal.
  static constexpr std::int64_t unreachable = std::numeric_limits<std::int64_t>::max();

  /// @brief Builds the field with one Dijkstra from all goals.
  /// @param grid The map.
  /// @param goals The goal cells; blocked or outside goals are ignored.
  /// @return The field.
  [[nodiscard]] static FlowField build(const Grid& grid, const std::vector<Point>& goals);

  /// @brief Number of columns.
  /// @return The width.
  [[nodiscard]] int width() const noexcept;
  /// @brief Number of rows.
  /// @return The height.
  [[nodiscard]] int height() const noexcept;
  /// @brief The cost from a cell to the nearest goal.
  /// @param p The cell.
  /// @return The cost, or `unreachable` (also for cells outside).
  [[nodiscard]] std::int64_t cost(Point p) const;
  /// @brief Tells whether a cell can reach a goal.
  /// @param p The cell.
  /// @return True when reachable.
  [[nodiscard]] bool reachable(Point p) const;
  /// @brief The step to take from a cell.
  /// @param p The cell.
  /// @return The step, or (0, 0) at a goal, for unreachable cells and outside cells.
  [[nodiscard]] Point direction(Point p) const;
  /// @brief Follows the field from a cell to a goal.
  /// @param start The first cell.
  /// @return The path (cost equal to the field cost), or std::nullopt when unreachable.
  [[nodiscard]] std::optional<Path> path_from(Point start) const;

 private:
  FlowField() = default;
  [[nodiscard]] std::size_t index(Point p) const noexcept;

  int width_{0};
  int height_{0};
  std::vector<std::int64_t> dist_;
  std::vector<std::int32_t> dir_;
};

/// @brief Tells whether a unit can walk the straight (Bresenham) line between two cells.
///
/// Every step of the line must be allowed by Grid::can_step, so Four movement only sees axis-aligned lines.
/// @param grid The map.
/// @param from The first cell.
/// @param to The last cell.
/// @return True when the whole line is walkable.
[[nodiscard]] bool line_of_sight(const Grid& grid, Point from, Point to);

/// @brief Removes middle points of a path when a free line replaces them at no extra cost.
///
/// The result holds waypoints; its `cost` is the cost of walking the lines between them.
/// @param path A walk on the grid (consecutive cells must have line of sight).
/// @param grid The map.
/// @return The smoothed path, never costing more than the input.
/// @throws GridError (`invalid_path`) when two consecutive cells cannot be walked.
[[nodiscard]] Path smooth(const Path& path, const Grid& grid);

}  // namespace trysac::grid_pathfinding
