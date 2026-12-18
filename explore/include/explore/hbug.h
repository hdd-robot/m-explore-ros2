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
#ifndef EXPLORE_HBUG_H_
#define EXPLORE_HBUG_H_

#include <cstdint>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

/**
 * HBug (Heuristic Bug): directed frontier exploration.
 *
 * The frontier cells (unknown cells with a free, reachable 4-neighbour) are
 * ranked by the key (h, g): h is minus the progress along a heading (0 for a
 * full exploration), g the path length from the robot; the order is
 * lexicographic. The frontier cells on the sides of the chosen motion (at
 * side_angle or more from it) are deferred: they wait in INCONS and are taken
 * only when OPEN is empty. Optionally, the frontier cells outside a cone
 * around the heading, apex at the start, are deferred too.
 *
 * This class has no ROS dependency: it works on a cost array with the
 * conventions of nav2_costmap_2d (255 unknown, 0 free), indices
 * idx = y * width + x, x and y growing along the axes of the map frame.
 * It takes the same decisions as the Python prototype written for the
 * paper; the tests use the same scenes.
 */
namespace hbug
{
constexpr uint8_t UNKNOWN = 255;

struct Grid {
  int width = 0;
  int height = 0;
  const uint8_t* cost = nullptr;  // width * height cells
};

struct Params {
  bool heading_task = true;     // false: full exploration (h = 0)
  double heading_deg = 0.0;     // map frame, counterclockwise from +x
  double side_angle_deg = 90.0;
  double cone_deg = 0.0;        // > 0: defer the frontier cells outside the cone
  bool inconsistency = true;    // false: the greedy explorer by (h, g)
  int min_frontier_cells = 1;   // groups (8-connected) smaller are ignored
  uint8_t free_below = 1;       // a cell is free when cost < free_below
  // > 0: a free cell is passable only if no obstacle cell is closer than this
  // (cells, centre to centre; unknown cells are not obstacles), so that a
  // frontier in a gap narrower than the robot is not a target. The free cells
  // around the robot stay passable, so that it can leave a wall. 0: the
  // robot is a point, as in the Python prototype.
  int clearance_cells = 0;
  // > 0: a dead target (markDead) also kills, from then on, every frontier
  // cell closer than this (cells), as explore_lite's blacklist does; 0: only
  // the target cell, as in the Python prototype. On a fine map, one dead cell
  // is one cell of a long frontier: the next one is tried, and fails again.
  int dead_radius_cells = 0;
  // > 0: the goal to drive to is not the approach cell, next to the unknown,
  // but the cell this far back (cells, along the path) on a shortest path
  // from the robot: a known, clear place from which the sensor sees the
  // frontier. 0: the goal is the approach cell, as in the Python prototype.
  double goal_pullback_cells = 0.0;
  // > 0: a frontier cell counts only if the unknown region it belongs to
  // (8-connected unknown cells) has at least this many cells. Pockets inside
  // thick walls, holes between lidar rays and hidden corners are small
  // unknown regions: they are not frontiers. 0: every unknown region counts.
  int min_unknown_cells = 0;
  // > 0: a frontier cell counts only if the unknown region it belongs to has
  // a cell at least this far (cells, 8-connected steps) from every known
  // cell: a thick region, a room. The thin strips of unknown that a lidar
  // leaves along a wall it grazes are long (their area passes
  // min_unknown_cells) but thin: they are not frontiers. 0: no test.
  int min_unknown_depth_cells = 0;
  // > 0, with clearance_cells > 0: the clearance chooses the goal, not the
  // frontiers. Frontier cells are searched without clearance (as in the
  // Python prototype); the goal is the clear cell (clearance_cells), closest
  // to the robot along a clear path, from which the target cell is in line of
  // sight (known free cells in between) and closer than this (cells). With no
  // such cell, the target is dead. 0: the clearance also decides which
  // frontier cells exist (a frontier in a corner is never a target).
  int goal_range_cells = 0;
  // With goal_range_cells > 0: the goal also keeps this many cells (and
  // more) away from unknown cells when it can. Nav2's NavFn often fails to
  // extract the path to a goal next to the unknown ("a legal potential was
  // found"). A target seen only from cells near the unknown keeps a goal
  // without margin: it is not dead. 0: no margin.
  int goal_unknown_margin_cells = 0;
};

enum class Status { MOVE, DONE };

struct Decision {
  Status status = Status::DONE;
  unsigned target = 0;      // frontier cell chosen
  unsigned approach = 0;    // free neighbour of target to go to
  unsigned goal = 0;        // where to drive: approach, pulled back if asked
  double g = 0.0;           // path length to approach, in cells
  bool from_incons = false;
  // targets killed during this decision, by cause (each kill also kills the
  // frontier cells closer than dead_radius_cells)
  int dead_next_to_robot = 0;  // approach cell = robot cell, still unknown
  int dead_no_clear_goal = 0;  // no clear cell in goal range sees it
  int dead_goal_at_robot = 0;  // the clear goal is the robot cell
  int deadCount() const { return dead_next_to_robot + dead_no_clear_goal + dead_goal_at_robot; }
};

class HBug
{
public:
  explicit HBug(const Params& params = Params());

  /** Forget the start, the lists and the dead cells. */
  void reset();

  /** One decision, robot at cell index ``robot`` (taken as the start at
   *  the first decision after reset). A deferred cell stays in INCONS while
   *  it is unknown and not dead, even when it is not a reachable frontier
   *  cell for a while (a door seen occupied for one map update). */
  Decision decide(const Grid& grid, unsigned robot);

  /** A frontier cell the robot reached without seeing it, or could not
   *  reach: ignored from now on, with the frontier cells around it if
   *  dead_radius_cells > 0. */
  void markDead(unsigned cell);

  /** The map has been resized or moved (SLAM): ``f(old, new)`` gives the new
   *  index of a cell, or returns false if it left the map (it is dropped). */
  void remap(const std::function<bool(unsigned, unsigned&)>& f);

  const std::unordered_set<unsigned>& open() const { return open_; }
  const std::unordered_set<unsigned>& incons() const { return incons_; }
  const std::unordered_set<unsigned>& dead() const { return dead_; }
  const std::unordered_set<unsigned>& deadZones() const { return dead_zones_; }
  const Params& params() const { return params_; }
  bool started() const { return started_; }
  unsigned start() const { return start_; }

  /** Shortest path lengths (cells, 8-connected, no corner cutting) from
   *  ``source`` through passable cells (free, and clear of obstacles by
   *  ``clearance_cells``, see Params); infinity elsewhere. ``blocked``, if
   *  given, is blockedCells() for this clearance, computed by the caller. */
  static void distanceMap(const Grid& grid, unsigned source, uint8_t free_below,
                          std::vector<double>& dist, int clearance_cells = 0,
                          const std::vector<uint8_t>* blocked = nullptr);

  /** Cells closer than ``clearance_cells`` to an obstacle (cost at least
   *  ``free_below``, unknown excepted) set to 1, others to 0. */
  static void blockedCells(const Grid& grid, uint8_t free_below, int clearance_cells,
                           std::vector<uint8_t>& blocked);

  /** Cells closer than ``margin_cells`` to an unknown cell set to 1 in
   *  ``mask`` (others untouched). */
  static void nearUnknown(const Grid& grid, int margin_cells, std::vector<uint8_t>& mask);

  /** From ``from``, go back along a shortest path to the source of ``dist``
   *  (steepest descent, neighbours in a fixed order, no corner cutting) for
   *  at least ``length`` cells, or until the source. */
  static unsigned pullBack(const Grid& grid, const std::vector<double>& dist, unsigned from,
                           double length);

  /** The cell with the smallest finite ``dist`` closer than ``range`` cells
   *  to ``target``, from which ``target`` is in line of sight (every cell
   *  strictly between them known and free, and no diagonal step between two
   *  obstacle cells touching by a corner) and, if ``blocked`` is given,
   *  not blocked in it, and with no unknown cell closer than
   *  ``unknown_margin`` cells; false if there is none. */
  static bool clearGoal(const Grid& grid, const std::vector<double>& dist, uint8_t free_below,
                        unsigned target, int range, unsigned& goal,
                        const std::vector<uint8_t>* blocked = nullptr, int unknown_margin = 0);

  struct FrontierCell {
    unsigned approach;
    double g;
  };
  /** Frontier cells reachable in ``dist``, groups smaller than min_cells
   *  dropped, and cells of unknown regions smaller than min_unknown_cells
   *  dropped (0: none). */
  static void frontierCells(const Grid& grid, const std::vector<double>& dist,
                            int min_cells,
                            std::unordered_map<unsigned, FrontierCell>& out,
                            int min_unknown_cells = 0, int min_unknown_depth_cells = 0);

private:
  double h(const Grid& grid, unsigned cell) const;
  static double angleDeg(double ux, double uy, double vx, double vy);

  Params params_;
  bool started_ = false;
  unsigned start_ = 0;
  double dir_x_ = 1.0, dir_y_ = 0.0;
  std::unordered_set<unsigned> open_, incons_, dead_;
  std::unordered_set<unsigned> dead_zones_;  // centres, if dead_radius_cells > 0
  // buffers kept between decisions to avoid reallocating
  std::vector<double> dist_;
  std::vector<double> dist_clear_;  // with clearance, when goal_range_cells > 0
  std::vector<uint8_t> blocked_;    // cells too close to an obstacle, idem
  std::vector<uint8_t> dead_mask_;  // dead cells and dead zones
  std::unordered_map<unsigned, FrontierCell> front_;
};

}  // namespace hbug

#endif
