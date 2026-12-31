#include "trysac/grid_pathfinding/grid_pathfinding.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <functional>
#include <utility>

namespace trysac::grid_pathfinding {

namespace {

constexpr std::array<Point, 8> kDirs{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};
constexpr std::int64_t kStraightCost = 10;
constexpr std::int64_t kDiagonalCost = 14;
constexpr std::int32_t kNoParent = -1;

std::int64_t base_cost(Point step) { return (step.x != 0 && step.y != 0) ? kDiagonalCost : kStraightCost; }

int sign(int v) {
  if (v > 0) {
    return 1;
  }
  return v < 0 ? -1 : 0;
}

Point offset(Point p, Point d) { return Point{p.x + d.x, p.y + d.y}; }

std::int32_t node_index(const Grid& grid, Point p) { return (p.y * grid.width()) + p.x; }

Point node_point(std::int32_t i, int width) { return Point{i % width, i / width}; }

std::size_t to_size(std::int32_t v) { return static_cast<std::size_t>(v); }

std::size_t cell_total(const Grid& grid) {
  return static_cast<std::size_t>(grid.width()) * static_cast<std::size_t>(grid.height());
}

std::int64_t octile(std::int64_t dx, std::int64_t dy, std::int64_t unit) {
  return unit * ((kStraightCost * std::max(dx, dy)) + ((kDiagonalCost - kStraightCost) * std::min(dx, dy)));
}

std::int64_t heuristic(const Grid& grid, Point a, Point b, std::int64_t unit) {
  const std::int64_t dx = std::abs(a.x - b.x);
  const std::int64_t dy = std::abs(a.y - b.y);
  if (grid.movement() == Movement::Four) {
    return unit * kStraightCost * (dx + dy);
  }
  return octile(dx, dy, unit);
}

bool heap_after(const detail::HeapEntry& a, const detail::HeapEntry& b) { return a.f > b.f; }

void heap_push(std::vector<detail::HeapEntry>& heap, detail::HeapEntry entry) {
  heap.push_back(entry);
  std::ranges::push_heap(heap, heap_after);
}

detail::HeapEntry heap_pop(std::vector<detail::HeapEntry>& heap) {
  std::ranges::pop_heap(heap, heap_after);
  const detail::HeapEntry entry = heap.back();
  heap.pop_back();
  return entry;
}

}  // namespace

namespace detail {

struct SearchAccess {
  struct State {
    std::vector<std::int64_t>* g;
    std::vector<std::int32_t>* parent;
    std::vector<std::uint32_t>* seen;
    std::vector<std::uint32_t>* closed;
    std::vector<HeapEntry>* heap;
    std::uint32_t epoch;
  };

  static State begin(SearchBuffers& b, std::size_t cells) {
    if (b.g_.size() != cells) {
      b.g_.assign(cells, 0);
      b.parent_.assign(cells, kNoParent);
      b.seen_.assign(cells, 0U);
      b.closed_.assign(cells, 0U);
      b.epoch_ = 0;
    }
    if (++b.epoch_ == 0) {
      std::ranges::fill(b.seen_, 0U);
      std::ranges::fill(b.closed_, 0U);
      b.epoch_ = 1;
    }
    b.heap_.clear();
    if (b.heap_.capacity() < cells) {
      b.heap_.reserve(cells);
    }
    return State{
        .g = &b.g_,
        .parent = &b.parent_,
        .seen = &b.seen_,
        .closed = &b.closed_,
        .heap = &b.heap_,
        .epoch = b.epoch_,
    };
  }
};

}  // namespace detail

GridError::GridError(std::string code, const std::string& message)
    : std::invalid_argument(message), code_(std::move(code)) {}

const std::string& GridError::code() const noexcept { return code_; }

Grid::Grid(int width, int height, Movement movement, CornerRule rule)
    : width_(width), height_(height), movement_(movement), corner_rule_(rule) {
  if (width < 1 || height < 1 || width > kMaxDimension || height > kMaxDimension ||
      static_cast<std::int64_t>(width) * height > kMaxCells) {
    throw GridError("invalid_dimensions", "grid dimensions are out of range");
  }
  const auto cells = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  blocked_.assign(cells, 0);
  cost_.assign(cells, 1);
}

int Grid::width() const noexcept { return width_; }

int Grid::height() const noexcept { return height_; }

Movement Grid::movement() const noexcept { return movement_; }

CornerRule Grid::corner_rule() const noexcept { return corner_rule_; }

std::size_t Grid::index(Point p) const noexcept {
  return (static_cast<std::size_t>(p.y) * static_cast<std::size_t>(width_)) + static_cast<std::size_t>(p.x);
}

bool Grid::in_bounds(Point p) const noexcept { return p.x >= 0 && p.y >= 0 && p.x < width_ && p.y < height_; }

void Grid::set_blocked(Point p, bool blocked) {
  if (!in_bounds(p)) {
    throw GridError("out_of_bounds", "cell is outside the grid");
  }
  blocked_.at(index(p)) = blocked ? 1 : 0;
}

void Grid::set_cost(Point p, int cost) {
  if (!in_bounds(p)) {
    throw GridError("out_of_bounds", "cell is outside the grid");
  }
  if (cost < 1 || cost > 255) {
    throw GridError("invalid_cost", "cost must be from 1 to 255");
  }
  cost_.at(index(p)) = static_cast<std::uint8_t>(cost);
}

bool Grid::is_blocked(Point p) const { return !is_free(p); }

bool Grid::is_free(Point p) const { return in_bounds(p) && blocked_.at(index(p)) == 0; }

int Grid::cost(Point p) const {
  if (!in_bounds(p)) {
    throw GridError("out_of_bounds", "cell is outside the grid");
  }
  return cost_.at(index(p));
}

bool Grid::can_step(Point from, Point step) const {
  if (step.x < -1 || step.x > 1 || step.y < -1 || step.y > 1 || (step.x == 0 && step.y == 0)) {
    return false;
  }
  if (!is_free(from)) {
    return false;
  }
  const Point to{from.x + step.x, from.y + step.y};
  if (!is_free(to)) {
    return false;
  }
  if (step.x == 0 || step.y == 0) {
    return true;
  }
  if (movement_ == Movement::Four) {
    return false;
  }
  if (corner_rule_ == CornerRule::Allow) {
    return true;
  }
  return is_free(Point{to.x, from.y}) && is_free(Point{from.x, to.y});
}

std::int64_t Grid::step_cost(Point from, Point step) const {
  if (!can_step(from, step)) {
    throw GridError("illegal_step", "step is not allowed");
  }
  return base_cost(step) * cost(offset(from, step));
}

std::optional<int> Grid::uniform_cost() const {
  std::optional<int> seen;
  for (std::size_t i = 0; i < blocked_.size(); ++i) {
    if (blocked_.at(i) != 0) {
      continue;
    }
    const int c = cost_.at(i);
    if (!seen) {
      seen = c;
    } else if (*seen != c) {
      return std::nullopt;
    }
  }
  return seen.value_or(1);
}

void SearchBuffers::reserve(const Grid& grid) {
  static_cast<void>(detail::SearchAccess::begin(*this, cell_total(grid)));
}

std::size_t SearchBuffers::cell_capacity() const noexcept { return g_.size(); }

namespace {

using State = detail::SearchAccess::State;

std::int32_t parent_of(const State& s, std::int32_t i) { return s.parent->at(to_size(i)); }

void build_path(const State& s, std::int32_t goal, int width, Path& out) {
  std::size_t total = 1;
  for (std::int32_t i = goal; parent_of(s, i) != kNoParent; i = parent_of(s, i)) {
    const Point a = node_point(i, width);
    const Point b = node_point(parent_of(s, i), width);
    total += static_cast<std::size_t>(std::max(std::abs(a.x - b.x), std::abs(a.y - b.y)));
  }
  out.cells.resize(total);
  std::size_t k = total;
  out.cells.at(--k) = node_point(goal, width);
  for (std::int32_t i = goal; parent_of(s, i) != kNoParent; i = parent_of(s, i)) {
    const Point a = node_point(i, width);
    const Point b = node_point(parent_of(s, i), width);
    const Point step{sign(b.x - a.x), sign(b.y - a.y)};
    Point c = a;
    while (!(c == b)) {
      c = offset(c, step);
      out.cells.at(--k) = c;
    }
  }
}

Point perpendicular(Point d, int side) { return d.x == 0 ? Point{side, 0} : Point{0, side}; }

// A straight scan is forced to stop at p when the cell behind-and-aside is blocked and the cell aside is free:
// without the stop the sideways cell could only be reached through p.
bool forced_side(const Grid& grid, Point p, Point d, Point perp) {
  return !grid.is_free(Point{p.x - d.x + perp.x, p.y - d.y + perp.y}) && grid.is_free(offset(p, perp));
}

bool straight_jump(const Grid& grid, Point p, Point d, Point goal, Point& out) {
  while (grid.can_step(p, d)) {
    p = offset(p, d);
    if (p == goal || forced_side(grid, p, d, perpendicular(d, 1)) || forced_side(grid, p, d, perpendicular(d, -1))) {
      out = p;
      return true;
    }
  }
  return false;
}

bool jump(const Grid& grid, Point p, Point d, Point goal, Point& out) {
  if (d.x == 0 || d.y == 0) {
    return straight_jump(grid, p, d, goal, out);
  }
  Point scratch{};
  while (grid.can_step(p, d)) {
    p = offset(p, d);
    if (p == goal || straight_jump(grid, p, Point{d.x, 0}, goal, scratch) ||
        straight_jump(grid, p, Point{0, d.y}, goal, scratch)) {
      out = p;
      return true;
    }
  }
  return false;
}

std::size_t successor_directions(const Grid& grid, Point p, Point parent_dir, std::array<Point, 8>& out) {
  std::size_t n = 0;
  if (parent_dir.x == 0 && parent_dir.y == 0) {
    for (const Point d : kDirs) {
      out.at(n++) = d;
    }
    return n;
  }
  out.at(n++) = parent_dir;
  if (parent_dir.x != 0 && parent_dir.y != 0) {
    out.at(n++) = Point{parent_dir.x, 0};
    out.at(n++) = Point{0, parent_dir.y};
    return n;
  }
  for (const int side : {1, -1}) {
    const Point perp = perpendicular(parent_dir, side);
    if (forced_side(grid, p, parent_dir, perp)) {
      out.at(n++) = perp;
      out.at(n++) = offset(parent_dir, perp);
    }
  }
  return n;
}

std::int64_t jump_cost(Point a, Point b, std::int64_t unit) {
  return octile(std::abs(a.x - b.x), std::abs(a.y - b.y), unit);
}

bool run_search(const Grid& grid, Point start, Point goal, SearchBuffers& buffers, Path& out, bool use_jumps,
                std::int64_t unit) {
  out.cells.clear();
  out.cost = 0;
  out.expanded = 0;
  if (!grid.is_free(start) || !grid.is_free(goal)) {
    return false;
  }
  const State s = detail::SearchAccess::begin(buffers, cell_total(grid));
  const int width = grid.width();
  const std::int32_t start_node = node_index(grid, start);
  s.seen->at(to_size(start_node)) = s.epoch;
  s.g->at(to_size(start_node)) = 0;
  s.parent->at(to_size(start_node)) = kNoParent;
  heap_push(*s.heap, detail::HeapEntry{.f = heuristic(grid, start, goal, unit), .node = start_node});
  std::size_t expanded = 0;
  while (!s.heap->empty()) {
    const detail::HeapEntry entry = heap_pop(*s.heap);
    const std::size_t n = to_size(entry.node);
    if (s.closed->at(n) == s.epoch) {
      continue;
    }
    s.closed->at(n) = s.epoch;
    ++expanded;
    const Point p = node_point(entry.node, width);
    if (p == goal) {
      out.cost = s.g->at(n);
      out.expanded = expanded;
      build_path(s, entry.node, width, out);
      return true;
    }
    const auto relax = [&](Point q, std::int64_t step) {
      const std::int32_t qn = node_index(grid, q);
      const std::size_t qi = to_size(qn);
      if (s.closed->at(qi) == s.epoch) {
        return;
      }
      const std::int64_t candidate = s.g->at(n) + step;
      if (s.seen->at(qi) != s.epoch || candidate < s.g->at(qi)) {
        s.seen->at(qi) = s.epoch;
        s.g->at(qi) = candidate;
        s.parent->at(qi) = entry.node;
        heap_push(*s.heap, detail::HeapEntry{.f = candidate + heuristic(grid, q, goal, unit), .node = qn});
      }
    };
    if (use_jumps) {
      Point parent_dir{0, 0};
      const std::int32_t parent_node = s.parent->at(n);
      if (parent_node != kNoParent) {
        const Point pp = node_point(parent_node, width);
        parent_dir = Point{sign(p.x - pp.x), sign(p.y - pp.y)};
      }
      std::array<Point, 8> dirs{};
      const std::size_t count = successor_directions(grid, p, parent_dir, dirs);
      for (std::size_t i = 0; i < count; ++i) {
        Point jumped{};
        if (jump(grid, p, dirs.at(i), goal, jumped)) {
          relax(jumped, jump_cost(p, jumped, unit));
        }
      }
    } else {
      for (const Point d : kDirs) {
        if (grid.can_step(p, d)) {
          const Point q = offset(p, d);
          relax(q, base_cost(d) * grid.cost(q));
        }
      }
    }
  }
  return false;
}

std::optional<Path> wrap(bool found, Path& path) {
  if (!found) {
    return std::nullopt;
  }
  return std::move(path);
}

}  // namespace

bool astar(const Grid& grid, Point start, Point goal, SearchBuffers& buffers, Path& out) {
  return run_search(grid, start, goal, buffers, out, false, 1);
}

std::optional<Path> astar(const Grid& grid, Point start, Point goal, SearchBuffers& buffers) {
  Path path;
  const bool found = astar(grid, start, goal, buffers, path);
  return wrap(found, path);
}

std::optional<Path> astar(const Grid& grid, Point start, Point goal) {
  SearchBuffers buffers;
  return astar(grid, start, goal, buffers);
}

bool jump_point_search(const Grid& grid, Point start, Point goal, SearchBuffers& buffers, Path& out) {
  const std::optional<int> unit = grid.uniform_cost();
  if (!unit) {
    throw GridError("non_uniform_cost", "jump point search needs the same cost on all free cells");
  }
  const bool jumpable = grid.movement() == Movement::Eight && grid.corner_rule() == CornerRule::NoCutting;
  return run_search(grid, start, goal, buffers, out, jumpable, *unit);
}

std::optional<Path> jump_point_search(const Grid& grid, Point start, Point goal, SearchBuffers& buffers) {
  Path path;
  const bool found = jump_point_search(grid, start, goal, buffers, path);
  return wrap(found, path);
}

std::optional<Path> jump_point_search(const Grid& grid, Point start, Point goal) {
  SearchBuffers buffers;
  return jump_point_search(grid, start, goal, buffers);
}

FlowField FlowField::build(const Grid& grid, const std::vector<Point>& goals) {
  FlowField field;
  field.width_ = grid.width();
  field.height_ = grid.height();
  field.dist_.assign(cell_total(grid), unreachable);
  field.dir_.assign(cell_total(grid), -1);
  using Item = std::pair<std::int64_t, std::int32_t>;
  std::vector<Item> heap;
  const auto push = [&heap](Item item) {
    heap.push_back(item);
    std::ranges::push_heap(heap, std::greater<>{});
  };
  for (const Point goal : goals) {
    if (grid.is_free(goal) && field.dist_.at(field.index(goal)) != 0) {
      field.dist_.at(field.index(goal)) = 0;
      push(Item{0, node_index(grid, goal)});
    }
  }
  while (!heap.empty()) {
    std::ranges::pop_heap(heap, std::greater<>{});
    const Item item = heap.back();
    heap.pop_back();
    const Point v = node_point(item.second, grid.width());
    if (item.first != field.dist_.at(field.index(v))) {
      continue;
    }
    const std::int64_t enter = grid.cost(v);
    for (std::size_t k = 0; k < kDirs.size(); ++k) {
      const Point dir = kDirs.at(k);
      const Point u{v.x - dir.x, v.y - dir.y};
      if (!grid.can_step(u, dir)) {
        continue;
      }
      const std::int64_t candidate = item.first + (base_cost(dir) * enter);
      const std::size_t ui = field.index(u);
      if (candidate < field.dist_.at(ui)) {
        field.dist_.at(ui) = candidate;
        field.dir_.at(ui) = static_cast<std::int32_t>(k);
        push(Item{candidate, node_index(grid, u)});
      }
    }
  }
  return field;
}

int FlowField::width() const noexcept { return width_; }

int FlowField::height() const noexcept { return height_; }

std::size_t FlowField::index(Point p) const noexcept {
  return (static_cast<std::size_t>(p.y) * static_cast<std::size_t>(width_)) + static_cast<std::size_t>(p.x);
}

std::int64_t FlowField::cost(Point p) const {
  if (p.x < 0 || p.y < 0 || p.x >= width_ || p.y >= height_) {
    return unreachable;
  }
  return dist_.at(index(p));
}

bool FlowField::reachable(Point p) const { return cost(p) != unreachable; }

Point FlowField::direction(Point p) const {
  if (!reachable(p)) {
    return Point{0, 0};
  }
  const std::int32_t k = dir_.at(index(p));
  return k < 0 ? Point{0, 0} : kDirs.at(static_cast<std::size_t>(k));
}

std::optional<Path> FlowField::path_from(Point start) const {
  if (!reachable(start)) {
    return std::nullopt;
  }
  Path path;
  path.cost = cost(start);
  Point current = start;
  path.cells.push_back(current);
  while (path.cells.size() <= dist_.size()) {
    const Point step = direction(current);
    if (step.x == 0 && step.y == 0) {
      return path;
    }
    current = offset(current, step);
    path.cells.push_back(current);
  }
  return std::nullopt;
}

namespace {

std::optional<std::int64_t> walk_cost(const Grid& grid, Point from, Point to) {
  if (!grid.is_free(from) || !grid.is_free(to)) {
    return std::nullopt;
  }
  const int dx = std::abs(to.x - from.x);
  const int dy = std::abs(to.y - from.y);
  const int sx = from.x < to.x ? 1 : -1;
  const int sy = from.y < to.y ? 1 : -1;
  int err = dx - dy;
  Point current = from;
  std::int64_t total = 0;
  while (!(current == to)) {
    const int e2 = 2 * err;
    Point step{0, 0};
    if (e2 > -dy) {
      err -= dy;
      step.x = sx;
    }
    if (e2 < dx) {
      err += dx;
      step.y = sy;
    }
    if (!grid.can_step(current, step)) {
      return std::nullopt;
    }
    current = offset(current, step);
    total += base_cost(step) * grid.cost(current);
  }
  return total;
}

}  // namespace

bool line_of_sight(const Grid& grid, Point from, Point to) { return walk_cost(grid, from, to).has_value(); }

Path smooth(const Path& path, const Grid& grid) {
  Path out;
  out.expanded = path.expanded;
  const std::size_t n = path.cells.size();
  if (n == 0) {
    return out;
  }
  out.cells.push_back(path.cells.front());
  std::vector<std::int64_t> prefix(n, 0);
  for (std::size_t k = 1; k < n; ++k) {
    const auto step = walk_cost(grid, path.cells.at(k - 1), path.cells.at(k));
    if (!step) {
      throw GridError("invalid_path", "consecutive path cells cannot be walked");
    }
    prefix.at(k) = prefix.at(k - 1) + *step;
  }
  std::size_t anchor = 0;
  std::int64_t total = 0;
  while (anchor + 1 < n) {
    std::size_t best = anchor + 1;
    std::int64_t best_cost = prefix.at(best) - prefix.at(anchor);
    for (std::size_t j = n - 1; j > anchor + 1; --j) {
      const auto direct = walk_cost(grid, path.cells.at(anchor), path.cells.at(j));
      if (direct && *direct <= prefix.at(j) - prefix.at(anchor)) {
        best = j;
        best_cost = *direct;
        break;
      }
    }
    out.cells.push_back(path.cells.at(best));
    total += best_cost;
    anchor = best;
  }
  out.cost = total;
  return out;
}

}  // namespace trysac::grid_pathfinding
