/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Halim Djerroud.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/
#include <explore/hbug.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <tuple>
#include <utility>

namespace hbug
{
namespace
{
constexpr double INF = std::numeric_limits<double>::infinity();
constexpr double PI = 3.14159265358979323846;
const double SQRT2 = std::sqrt(2.0);
// 4-neighbours in the order of the Python prototype, written there as
// (row, col) with rows growing downwards: (-1, 0), (1, 0), (0, -1), (0, 1).
// Here y grows upwards, so row - 1 is y + 1.
constexpr int ORTHO[4][2] = {{0, 1}, {0, -1}, {-1, 0}, {1, 0}};
constexpr int DIAG[4][2] = {{-1, 1}, {1, 1}, {-1, -1}, {1, -1}};
}  // namespace

HBug::HBug(const Params& params) : params_(params)
{
  const double a = params_.heading_deg * PI / 180.0;
  dir_x_ = std::cos(a);
  dir_y_ = std::sin(a);
}

void HBug::reset()
{
  started_ = false;
  open_.clear();
  incons_.clear();
  dead_.clear();
  dead_zones_.clear();
}

void HBug::markDead(unsigned cell)
{
  dead_.insert(cell);
  if (params_.dead_radius_cells > 0) {
    dead_zones_.insert(cell);
  }
  open_.erase(cell);
  incons_.erase(cell);
}

void HBug::remap(const std::function<bool(unsigned, unsigned&)>& f)
{
  auto move = [&f](std::unordered_set<unsigned>& s) {
    std::unordered_set<unsigned> out;
    for (const unsigned c : s) {
      unsigned n;
      if (f(c, n)) {
        out.insert(n);
      }
    }
    s.swap(out);
  };
  move(open_);
  move(incons_);
  move(dead_);
  move(dead_zones_);
  if (started_) {
    unsigned n;
    if (f(start_, n)) {
      start_ = n;
    }
    // a start that left the map keeps its old index: h is then measured from
    // a shifted point; SLAM maps only grow, so this does not happen
  }
}

double HBug::angleDeg(double ux, double uy, double vx, double vy)
{
  const double nu = std::hypot(ux, uy), nv = std::hypot(vx, vy);
  if (nu == 0.0 || nv == 0.0) {
    return 0.0;
  }
  double c = (ux * vx + uy * vy) / (nu * nv);
  c = std::max(-1.0, std::min(1.0, c));
  return std::acos(c) * 180.0 / PI;
}

double HBug::h(const Grid& grid, unsigned cell) const
{
  if (!params_.heading_task) {
    return 0.0;
  }
  const int dx = static_cast<int>(cell % grid.width) - static_cast<int>(start_ % grid.width);
  const int dy = static_cast<int>(cell / grid.width) - static_cast<int>(start_ / grid.width);
  return -(dx * dir_x_ + dy * dir_y_);
}

void HBug::blockedCells(const Grid& grid, uint8_t free_below, int clearance_cells,
                        std::vector<uint8_t>& blocked)
{
  const int w = grid.width, hgt = grid.height;
  const size_t n = static_cast<size_t>(w) * hgt;
  // cells closer than clearance_cells to an obstacle: a disc stamped around
  // each obstacle cell (unknown cells are not obstacles)
  const int c = clearance_cells;
  blocked.assign(n, 0);
  if (c > 0) {
    std::vector<std::pair<int, int>> disc;
    for (int dy = -c; dy <= c; ++dy) {
      for (int dx = -c; dx <= c; ++dx) {
        if (dx * dx + dy * dy < c * c) {
          disc.emplace_back(dx, dy);
        }
      }
    }
    for (int y = 0; y < hgt; ++y) {
      for (int x = 0; x < w; ++x) {
        const uint8_t v = grid.cost[y * w + x];
        if (v < free_below || v == UNKNOWN) {
          continue;
        }
        for (const auto& [dx, dy] : disc) {
          const int nx = x + dx, ny = y + dy;
          if (nx >= 0 && ny >= 0 && nx < w && ny < hgt) {
            blocked[ny * w + nx] = 1;
          }
        }
      }
    }
  }
}

void HBug::nearUnknown(const Grid& grid, int margin_cells, std::vector<uint8_t>& mask)
{
  // a disc of radius margin_cells stamped around each unknown cell
  const int w = grid.width, hgt = grid.height, m = margin_cells;
  std::vector<std::pair<int, int>> disc;
  for (int dy = -m; dy <= m; ++dy) {
    for (int dx = -m; dx <= m; ++dx) {
      if (dx * dx + dy * dy < m * m) {
        disc.emplace_back(dx, dy);
      }
    }
  }
  for (int y = 0; y < hgt; ++y) {
    for (int x = 0; x < w; ++x) {
      if (grid.cost[y * w + x] != UNKNOWN) {
        continue;
      }
      for (const auto& [dx, dy] : disc) {
        const int nx = x + dx, ny = y + dy;
        if (nx >= 0 && ny >= 0 && nx < w && ny < hgt) {
          mask[ny * w + nx] = 1;
        }
      }
    }
  }
}

void HBug::distanceMap(const Grid& grid, unsigned source, uint8_t free_below,
                       std::vector<double>& dist, int clearance_cells,
                       const std::vector<uint8_t>* blocked_in)
{
  const int w = grid.width, hgt = grid.height;
  const size_t n = static_cast<size_t>(w) * hgt;
  dist.assign(n, INF);
  const int sx = source % w, sy = source / w;
  const int c = clearance_cells;
  std::vector<uint8_t> own;
  if (c > 0 && !blocked_in) {
    blockedCells(grid, free_below, c, own);
  }
  const std::vector<uint8_t>& blocked = blocked_in ? *blocked_in : own;
  auto free = [&](int x, int y) {
    if (x < 0 || y < 0 || x >= w || y >= hgt || grid.cost[y * w + x] >= free_below) {
      return false;
    }
    // near the robot, a blocked cell stays passable: the robot can leave a wall
    return c == 0 || !blocked[y * w + x] ||
           (std::abs(x - sx) <= c + 1 && std::abs(y - sy) <= c + 1);
  };
  if (!free(sx, sy)) {
    return;
  }
  using Item = std::pair<double, unsigned>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> heap;
  dist[source] = 0.0;
  heap.push({0.0, source});
  while (!heap.empty()) {
    const auto [d, s] = heap.top();
    heap.pop();
    if (d > dist[s]) {
      continue;
    }
    const int x = s % w, y = s / w;
    for (const auto& o : ORTHO) {
      const int nx = x + o[0], ny = y + o[1];
      if (free(nx, ny)) {
        const unsigned n = ny * w + nx;
        if (d + 1.0 < dist[n]) {
          dist[n] = d + 1.0;
          heap.push({dist[n], n});
        }
      }
    }
    for (const auto& o : DIAG) {
      const int nx = x + o[0], ny = y + o[1];
      // no corner cutting: both orthogonal cells must be free
      if (free(nx, ny) && free(nx, y) && free(x, ny)) {
        const unsigned n = ny * w + nx;
        if (d + SQRT2 < dist[n]) {
          dist[n] = d + SQRT2;
          heap.push({dist[n], n});
        }
      }
    }
  }
}

unsigned HBug::pullBack(const Grid& grid, const std::vector<double>& dist, unsigned from,
                        double length)
{
  const int w = grid.width, hgt = grid.height;
  auto finite = [&](int x, int y) {
    return x >= 0 && y >= 0 && x < w && y < hgt && std::isfinite(dist[y * w + x]);
  };
  unsigned c = from;
  double walked = 0.0;
  while (walked < length && dist[c] > 0.0) {
    const int x = c % w, y = c / w;
    bool moved = false;
    for (int k = 0; k < 8 && !moved; ++k) {
      const bool diag = k >= 4;
      const int dx = diag ? DIAG[k - 4][0] : ORTHO[k][0];
      const int dy = diag ? DIAG[k - 4][1] : ORTHO[k][1];
      const int nx = x + dx, ny = y + dy;
      if (!finite(nx, ny) || (diag && !(finite(nx, y) && finite(x, ny)))) {
        continue;
      }
      const double step = diag ? SQRT2 : 1.0;
      const unsigned n = ny * w + nx;
      if (std::abs(dist[n] + step - dist[c]) < 1e-9) {
        walked += step;
        c = n;
        moved = true;
      }
    }
    if (!moved) {
      break;  // not on a shortest path (should not happen)
    }
  }
  return c;
}

void HBug::frontierCells(const Grid& grid, const std::vector<double>& dist, int min_cells,
                         std::unordered_map<unsigned, FrontierCell>& out, int min_unknown_cells,
                         int min_unknown_depth_cells)
{
  const int w = grid.width, hgt = grid.height;
  const size_t n = static_cast<size_t>(w) * hgt;
  out.clear();
  // one pass over the map, no copy of it: 1 byte per cell
  // 0: not a frontier cell, 1: frontier cell not grouped yet, 2: grouped
  std::vector<uint8_t> mark(n, 0);
  for (int y = 0; y < hgt; ++y) {
    for (int x = 0; x < w; ++x) {
      const unsigned i = y * w + x;
      if (grid.cost[i] != UNKNOWN) {
        continue;
      }
      for (const auto& o : ORTHO) {
        const int nx = x + o[0], ny = y + o[1];
        if (nx >= 0 && ny >= 0 && nx < w && ny < hgt && std::isfinite(dist[ny * w + nx])) {
          mark[i] = 1;
          break;
        }
      }
    }
  }
  std::vector<unsigned> group, stack;
  if (min_unknown_cells > 0) {
    // size of the unknown region (8-connected) of each frontier cell, searched
    // only up to min_unknown_cells: 0 not visited, 1 small region, 2 large
    std::vector<uint8_t> region(n, 0);
    std::vector<unsigned> seen;
    for (unsigned i = 0; i < n; ++i) {
      if (mark[i] != 1 || region[i] != 0) {
        continue;
      }
      seen.assign(1, i);
      stack.assign(1, i);
      region[i] = 3;  // in the current search
      bool large = false;
      while (!stack.empty() && !large) {
        const unsigned c = stack.back();
        stack.pop_back();
        const int x = c % w, y = c / w;
        for (int dy = -1; dy <= 1 && !large; ++dy) {
          for (int dx = -1; dx <= 1 && !large; ++dx) {
            const int nx = x + dx, ny = y + dy;
            if (!(dx || dy) || nx < 0 || ny < 0 || nx >= w || ny >= hgt) {
              continue;
            }
            const unsigned m = ny * w + nx;
            if (grid.cost[m] != UNKNOWN || region[m] == 3 || region[m] == 1) {
              continue;
            }
            if (region[m] == 2) {
              large = true;  // joins a region already known to be large
              break;
            }
            region[m] = 3;
            seen.push_back(m);
            stack.push_back(m);
            if (static_cast<int>(seen.size()) >= min_unknown_cells) {
              large = true;
            }
          }
        }
      }
      for (const unsigned c : seen) {
        region[c] = large ? 2 : 1;
      }
    }
    for (unsigned i = 0; i < n; ++i) {
      if (mark[i] == 1 && region[i] == 1) {
        mark[i] = 0;  // a small unknown region: not a frontier
      }
    }
  }
  if (min_unknown_depth_cells > 0) {
    // depth of each unknown cell: steps (8-connected) from the nearest known
    // cell, counted up to min_unknown_depth_cells; -1 = beyond (or a region
    // with no known cell at all)
    const int dmax = min_unknown_depth_cells;
    std::vector<int> depth(n, -1);
    std::vector<unsigned> layer, next;
    for (unsigned i = 0; i < n; ++i) {
      if (grid.cost[i] != UNKNOWN) {
        depth[i] = 0;
        layer.push_back(i);
      }
    }
    for (int d = 1; d < dmax && !layer.empty(); ++d) {
      next.clear();
      for (const unsigned c : layer) {
        const int x = c % w, y = c / w;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx, ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= w || ny >= hgt) {
              continue;
            }
            const unsigned m = ny * w + nx;
            if (depth[m] < 0) {
              depth[m] = d;
              next.push_back(m);
            }
          }
        }
      }
      layer.swap(next);
    }
    // a region is thick if one of its cells was not reached (depth >= dmax);
    // verdict per region: 0 not visited, 1 thin, 2 thick
    std::vector<uint8_t> region(n, 0);
    std::vector<unsigned> seen;
    for (unsigned i = 0; i < n; ++i) {
      if (mark[i] != 1 || region[i] != 0) {
        continue;
      }
      seen.assign(1, i);
      stack.assign(1, i);
      region[i] = 3;
      bool thick = depth[i] < 0;
      while (!stack.empty() && !thick) {
        const unsigned c = stack.back();
        stack.pop_back();
        const int x = c % w, y = c / w;
        for (int dy = -1; dy <= 1 && !thick; ++dy) {
          for (int dx = -1; dx <= 1 && !thick; ++dx) {
            const int nx = x + dx, ny = y + dy;
            if (!(dx || dy) || nx < 0 || ny < 0 || nx >= w || ny >= hgt) {
              continue;
            }
            const unsigned m = ny * w + nx;
            if (grid.cost[m] != UNKNOWN || region[m] == 3 || region[m] == 1) {
              continue;
            }
            if (region[m] == 2 || depth[m] < 0) {
              thick = true;
              break;
            }
            region[m] = 3;
            seen.push_back(m);
            stack.push_back(m);
          }
        }
      }
      for (const unsigned c : seen) {
        region[c] = thick ? 2 : 1;
      }
    }
    for (unsigned i = 0; i < n; ++i) {
      if (mark[i] == 1 && region[i] == 1) {
        mark[i] = 0;  // a thin unknown region: not a frontier
      }
    }
  }
  for (unsigned i = 0; i < n; ++i) {
    if (mark[i] != 1) {
      continue;
    }
    group.clear();
    stack.assign(1, i);
    mark[i] = 2;
    while (!stack.empty()) {  // explicit stack, no recursion
      const unsigned c = stack.back();
      stack.pop_back();
      group.push_back(c);
      const int x = c % w, y = c / w;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx, ny = y + dy;
          if ((dx || dy) && nx >= 0 && ny >= 0 && nx < w && ny < hgt &&
              mark[ny * w + nx] == 1) {
            mark[ny * w + nx] = 2;
            stack.push_back(ny * w + nx);
          }
        }
      }
    }
    if (static_cast<int>(group.size()) < min_cells) {
      continue;
    }
    for (const unsigned c : group) {
      const int x = c % w, y = c / w;
      double best = INF;
      unsigned via = c;
      for (const auto& o : ORTHO) {
        const int nx = x + o[0], ny = y + o[1];
        if (nx >= 0 && ny >= 0 && nx < w && ny < hgt && dist[ny * w + nx] < best) {
          best = dist[ny * w + nx];
          via = ny * w + nx;
        }
      }
      out[c] = {via, best};
    }
  }
}

bool HBug::clearGoal(const Grid& grid, const std::vector<double>& dist, uint8_t free_below,
                     unsigned target, int range, unsigned& goal,
                     const std::vector<uint8_t>* blocked, int unknown_margin)
{
  const int w = grid.width, hgt = grid.height;
  // an unknown cell closer than unknown_margin cells to (x0, y0)
  const int um = unknown_margin;
  auto nearUnknownCell = [&](int x0, int y0) {
    for (int dy = -um; dy <= um; ++dy) {
      for (int dx = -um; dx <= um; ++dx) {
        const int x = x0 + dx, y = y0 + dy;
        if (dx * dx + dy * dy < um * um && x >= 0 && y >= 0 && x < w && y < hgt &&
            grid.cost[y * w + x] == UNKNOWN) {
          return true;
        }
      }
    }
    return false;
  };
  const int tx = target % w, ty = target / w;
  auto obstacle = [&](int x, int y) {
    const uint8_t c = grid.cost[y * w + x];
    return c != UNKNOWN && c >= free_below;
  };
  // line of sight: Bresenham from the candidate cell to the target, every
  // cell strictly between them known and free; a diagonal step does not pass
  // between two obstacle cells touching by a corner
  auto sight = [&](int x0, int y0) {
    int dx = std::abs(tx - x0), dy = -std::abs(ty - y0);
    const int sx = x0 < tx ? 1 : -1, sy = y0 < ty ? 1 : -1;
    int err = dx + dy, x = x0, y = y0;
    while (true) {
      const int e2 = 2 * err;
      const bool step_x = e2 >= dy, step_y = e2 <= dx;
      if (step_x && step_y && obstacle(x + sx, y) && obstacle(x, y + sy)) {
        return false;
      }
      if (step_x) {
        err += dy;
        x += sx;
      }
      if (step_y) {
        err += dx;
        y += sy;
      }
      if (x == tx && y == ty) {
        return true;
      }
      const uint8_t c = grid.cost[y * w + x];
      if (c == UNKNOWN || c >= free_below) {
        return false;
      }
    }
  };
  bool found = false;
  double best = 0.0;
  const long r2 = static_cast<long>(range) * range;
  for (int y = std::max(0, ty - range); y <= std::min(hgt - 1, ty + range); ++y) {
    for (int x = std::max(0, tx - range); x <= std::min(w - 1, tx + range); ++x) {
      const long ddx = x - tx, ddy = y - ty;
      const unsigned c = y * w + x;
      if (ddx * ddx + ddy * ddy >= r2 || c == target || !std::isfinite(dist[c]) ||
          (blocked && (*blocked)[c])) {
        continue;
      }
      if ((!found || dist[c] < best) && (um == 0 || !nearUnknownCell(x, y)) && sight(x, y)) {
        found = true;
        best = dist[c];
        goal = c;
      }
    }
  }
  return found;
}

Decision HBug::decide(const Grid& grid, unsigned robot)
{
  if (!started_) {
    started_ = true;
    start_ = robot;
  }
  const int w = grid.width;
  const size_t n = static_cast<size_t>(w) * grid.height;
  const bool clear_goal = params_.goal_range_cells > 0 && params_.clearance_cells > 0;
  if (clear_goal) {
    // computed once, for the clear distance map and for clearGoal
    blockedCells(grid, params_.free_below, params_.clearance_cells, blocked_);
    distanceMap(grid, robot, params_.free_below, dist_, 0);
    distanceMap(grid, robot, params_.free_below, dist_clear_, params_.clearance_cells,
                &blocked_);
  } else {
    distanceMap(grid, robot, params_.free_below, dist_, params_.clearance_cells);
  }
  const int margin = clear_goal ? params_.goal_unknown_margin_cells : 0;
  frontierCells(grid, dist_, params_.min_frontier_cells, front_, params_.min_unknown_cells,
                params_.min_unknown_depth_cells);

  // dead zones as a mask: one disc per zone, then one lookup per cell
  const int r = params_.dead_radius_cells;
  std::vector<std::pair<int, int>> disc;
  for (int dy = -r; dy <= r && r > 0; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      if (dx * dx + dy * dy < r * r) {
        disc.emplace_back(dx, dy);
      }
    }
  }
  dead_mask_.assign(n, 0);
  auto stamp = [&](unsigned z) {
    const int zx = z % w, zy = z / w;
    for (const auto& [dx, dy] : disc) {
      const int x = zx + dx, y = zy + dy;
      if (x >= 0 && y >= 0 && x < w && y < grid.height) {
        dead_mask_[y * w + x] = 1;
      }
    }
  };
  for (const unsigned z : dead_zones_) {
    stamp(z);
  }
  for (const unsigned c : dead_) {
    if (c < n) {
      dead_mask_[c] = 1;
    }
  }
  for (auto it = front_.begin(); it != front_.end();) {
    it = dead_mask_[it->first] ? front_.erase(it) : std::next(it);
  }
  // seen or dead cells leave INCONS; a deferred cell that is still unknown
  // stays there, even if it is not a reachable frontier cell right now
  for (auto it = incons_.begin(); it != incons_.end();) {
    const bool keep = *it < n && grid.cost[*it] == UNKNOWN && !dead_mask_[*it];
    it = keep ? std::next(it) : incons_.erase(it);
  }
  // new frontier cells enter OPEN
  open_.clear();
  for (const auto& kv : front_) {
    if (!incons_.count(kv.first)) {
      open_.insert(kv.first);
    }
  }
  auto vec = [w](unsigned from, unsigned to) {
    return std::make_pair(static_cast<double>(static_cast<int>(to % w) - static_cast<int>(from % w)),
                          static_cast<double>(static_cast<int>(to / w) - static_cast<int>(from / w)));
  };
  if (params_.cone_deg > 0.0 && params_.heading_task) {
    for (auto it = open_.begin(); it != open_.end();) {
      const auto v = vec(start_, *it);
      if (*it != start_ && angleDeg(v.first, v.second, dir_x_, dir_y_) > params_.cone_deg) {
        incons_.insert(*it);
        it = open_.erase(it);
      } else {
        ++it;
      }
    }
  }

  Decision d;
  // a target killed here: its dead zone applies at once, not at the next
  // decision, so that the frontier cells around it are not tried one by one
  auto kill = [&](unsigned target, int& cause) {
    ++cause;
    markDead(target);
    dead_mask_[target] = 1;
    if (r > 0) {
      stamp(target);
      for (auto* s : {&open_, &incons_}) {
        for (auto it = s->begin(); it != s->end();) {
          it = dead_mask_[*it] ? s->erase(it) : std::next(it);
        }
      }
    }
  };
  while (true) {
    const bool from_incons = open_.empty();
    const auto& pool = from_incons ? incons_ : open_;
    // smallest key (h, g, row, col), rows counted from the top of the map as
    // in the Python prototype, so that ties are broken the same way; only
    // the reachable frontier cells (INCONS may hold others)
    bool first = true;
    std::tuple<double, double, int, int> best;
    unsigned target = 0;
    for (const unsigned c : pool) {
      const auto f = front_.find(c);
      if (f == front_.end()) {
        continue;
      }
      const std::tuple<double, double, int, int> key{
          h(grid, c), f->second.g, grid.height - 1 - static_cast<int>(c / w),
          static_cast<int>(c % w)};
      if (first || key < best) {
        best = key;
        target = c;
        first = false;
      }
    }
    if (first) {
      d.status = Status::DONE;
      return d;
    }
    const FrontierCell& fc = front_.at(target);
    if (fc.approach == robot) {
      // a frontier cell next to the robot that the sensor cannot see
      kill(target, d.dead_next_to_robot);
      continue;
    }
    unsigned goal = fc.approach;
    bool goal_clear_path = true;
    if (clear_goal) {
      // a clear cell that sees the target, reached through clear cells;
      // otherwise a clear cell reached without clearance: the robot may have
      // gone through a door narrower than the clearance, which then cuts it
      // off from the rest. The target is dead only if no reachable clear
      // cell sees it, wherever the robot is.
      // The margin to the unknown is a preference: with no goal that keeps
      // it, a goal without margin rather than a dead target (the unknown
      // recedes as the robot comes closer; a dead target is dead for good).
      bool found = false;
      for (const int m : {margin, 0}) {
        if (clearGoal(grid, dist_clear_, params_.free_below, target, params_.goal_range_cells,
                      goal, nullptr, m)) {
          goal_clear_path = true;
          found = true;
        } else if (clearGoal(grid, dist_, params_.free_below, target, params_.goal_range_cells,
                             goal, &blocked_, m)) {
          goal_clear_path = false;
          found = true;
        }
        if (found || m == 0) {
          break;
        }
      }
      if (!found) {
        kill(target, d.dead_no_clear_goal);
        continue;
      }
      if (goal == robot) {
        kill(target, d.dead_goal_at_robot);
        continue;
      }
    }
    d.status = Status::MOVE;
    d.target = target;
    d.approach = fc.approach;
    d.goal = params_.goal_pullback_cells > 0.0
                 ? pullBack(grid, clear_goal && goal_clear_path ? dist_clear_ : dist_, goal,
                            params_.goal_pullback_cells)
                 : goal;
    d.g = fc.g;
    d.from_incons = from_incons;
    break;
  }
  if (d.from_incons) {
    incons_.erase(d.target);
    open_.insert(d.target);
  }
  if (params_.inconsistency) {
    const auto ref = vec(robot, d.target);
    for (auto it = open_.begin(); it != open_.end();) {
      const auto v = vec(robot, *it);
      if (*it != d.target &&
          angleDeg(v.first, v.second, ref.first, ref.second) >= params_.side_angle_deg - 1e-9) {
        incons_.insert(*it);
        it = open_.erase(it);
      } else {
        ++it;
      }
    }
  }
  return d;
}

}  // namespace hbug
