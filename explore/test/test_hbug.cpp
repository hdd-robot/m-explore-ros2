// Tests of the HBug core (no ROS), the same scenes as the tests of the Python
// prototype of the paper. The maps are written as in the
// prototype, rows from the top; row r is y = height - 1 - r here.
#include <explore/hbug.h>
#include <cmath>
#include <gtest/gtest.h>

#include <limits>
#include <set>
#include <utility>
#include <vector>

namespace
{
constexpr uint8_t FREE = 0, OCC = 254, UNK = hbug::UNKNOWN;
constexpr int H = 21, W = 31;

struct Map {
  std::vector<uint8_t> cost = std::vector<uint8_t>(H * W, OCC);
  void set(int r, int c, uint8_t v) { cost[(H - 1 - r) * W + c] = v; }
  void rect(int r0, int r1, int c0, int c1, uint8_t v)
  {
    for (int r = r0; r < r1; ++r)
      for (int c = c0; c < c1; ++c) set(r, c, v);
  }
  hbug::Grid grid() const { return {W, H, cost.data()}; }
};

unsigned idx(int r, int c) { return (H - 1 - r) * W + c; }
std::pair<int, int> rc(unsigned i) { return {H - 1 - static_cast<int>(i) / W, static_cast<int>(i) % W}; }

// A corridor going east (rows 9-11) with a side branch going north (cols 9-11)
Map cross()
{
  Map m;
  m.rect(9, 12, 2, 25, FREE);
  m.rect(3, 9, 9, 12, FREE);
  for (int r = 9; r < 12; ++r) m.set(r, 25, UNK);   // end of the corridor
  for (int c = 9; c < 12; ++c) m.set(2, c, UNK);    // end of the side branch
  return m;
}

hbug::HBug make(double heading, double cone = 0.0)
{
  hbug::Params p;
  p.heading_deg = heading;
  p.side_angle_deg = 45.0;  // the default of the Python tests
  p.cone_deg = cone;
  return hbug::HBug(p);
}
}  // namespace

TEST(HBug, FrontierCellsAndTheirApproach)
{
  Map m = cross();
  std::vector<double> dist;
  hbug::HBug::distanceMap(m.grid(), idx(10, 5), 1, dist);
  std::unordered_map<unsigned, hbug::HBug::FrontierCell> front;
  hbug::HBug::frontierCells(m.grid(), dist, 1, front);
  std::set<std::pair<int, int>> cells;
  for (const auto& kv : front) cells.insert(rc(kv.first));
  const std::set<std::pair<int, int>> want = {{9, 25}, {10, 25}, {11, 25}, {2, 9}, {2, 10}, {2, 11}};
  EXPECT_EQ(cells, want);
  EXPECT_EQ(rc(front[idx(10, 25)].approach), std::make_pair(10, 24));
  EXPECT_DOUBLE_EQ(front[idx(10, 25)].g, 19.0);
  hbug::HBug::frontierCells(m.grid(), dist, 4, front);
  EXPECT_TRUE(front.empty());
}

TEST(HBug, SideCellsGoToInconsAndWait)
{
  Map m = cross();
  auto hb = make(0.0);
  const auto d = hb.decide(m.grid(), idx(10, 10));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target).second, 25);
  EXPECT_EQ(rc(d.approach), std::make_pair(rc(d.target).first, 24));
  std::set<std::pair<int, int>> incons;
  for (const unsigned c : hb.incons()) incons.insert(rc(c));
  const std::set<std::pair<int, int>> want = {{2, 9}, {2, 10}, {2, 11}};
  EXPECT_EQ(incons, want);
  // once the corridor end is seen, OPEN is empty and INCONS is used
  for (int r = 9; r < 12; ++r) m.set(r, 25, OCC);
  const auto d2 = hb.decide(m.grid(), idx(10, 24));
  ASSERT_EQ(d2.status, hbug::Status::MOVE);
  EXPECT_TRUE(d2.from_incons);
  EXPECT_EQ(rc(d2.target).first, 2);
  // everything seen: done
  for (int c = 9; c < 12; ++c) m.set(2, c, OCC);
  EXPECT_EQ(hb.decide(m.grid(), idx(10, 24)).status, hbug::Status::DONE);
}

TEST(HBug, ConeDefersTheFrontiersOutsideIt)
{
  // heading 60 deg: the east end progresses further but is at 60 deg from
  // the heading; the north branch is at 30 deg
  Map m = cross();
  auto plain = make(60.0);
  EXPECT_EQ(rc(plain.decide(m.grid(), idx(10, 10)).target).second, 25);
  auto cone = make(60.0, 45.0);
  EXPECT_EQ(rc(cone.decide(m.grid(), idx(10, 10)).target).first, 2);
  for (int r = 9; r < 12; ++r) EXPECT_TRUE(cone.incons().count(idx(r, 25)));
}

TEST(HBug, DeadCellsAreIgnored)
{
  Map m = cross();
  auto hb = make(0.0);
  for (int r = 9; r < 12; ++r) hb.markDead(idx(r, 25));
  const auto d = hb.decide(m.grid(), idx(10, 10));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target).first, 2);
}

TEST(HBug, RemapFollowsAGrownMap)
{
  Map m = cross();
  auto hb = make(0.0);
  hb.decide(m.grid(), idx(10, 10));
  const size_t n = hb.incons().size();
  // the map grows by 5 columns on the left: x + 5
  hb.remap([](unsigned old, unsigned& out) {
    out = (old / W) * (W + 5) + old % W + 5;
    return true;
  });
  EXPECT_EQ(hb.incons().size(), n);
  EXPECT_TRUE(hb.incons().count((H - 1 - 2) * (W + 5) + 10 + 5));
}

namespace
{
// A room (rows 3-17, cols 2-20) with, to the east, a slot one cell wide (row
// 12) and a door five cells wide (rows 4-8), both leading to unknown cells
Map slotAndDoor()
{
  Map m;
  m.rect(3, 18, 2, 21, FREE);
  m.rect(12, 13, 21, 28, FREE);   // the slot
  m.set(12, 28, UNK);
  m.rect(4, 9, 21, 28, FREE);     // the door
  m.rect(4, 9, 28, 29, UNK);
  return m;
}

std::set<std::pair<int, int>> reachableFrontier(const Map& m, unsigned robot, int clearance)
{
  std::vector<double> dist;
  hbug::HBug::distanceMap(m.grid(), robot, 1, dist, clearance);
  std::unordered_map<unsigned, hbug::HBug::FrontierCell> front;
  hbug::HBug::frontierCells(m.grid(), dist, 1, front);
  std::set<std::pair<int, int>> cells;
  for (const auto& kv : front) cells.insert(rc(kv.first));
  return cells;
}
}  // namespace

TEST(HBugClearance, SlotIsAFrontierOnlyWithoutClearance)
{
  const Map m = slotAndDoor();
  const auto point = reachableFrontier(m, idx(10, 10), 0);
  EXPECT_TRUE(point.count({12, 28}));
  const auto disc = reachableFrontier(m, idx(10, 10), 2);
  EXPECT_FALSE(disc.count({12, 28}));
  // the door stays a frontier: its middle rows are clear of the walls
  EXPECT_TRUE(disc.count({6, 28}));
}

TEST(HBugClearance, RobotAgainstAWallCanLeaveIt)
{
  const Map m = slotAndDoor();
  // robot on the free cell next to the north wall of the room
  const auto cells = reachableFrontier(m, idx(3, 10), 2);
  EXPECT_TRUE(cells.count({6, 28}));
}

TEST(HBugClearance, DecisionAvoidsTheSlot)
{
  const Map m = slotAndDoor();
  hbug::Params p;
  p.heading_task = false;  // full exploration: the closest frontier first
  p.clearance_cells = 2;
  hbug::HBug hb(p);
  // the slot is closer to this start than the door
  const auto d = hb.decide(m.grid(), idx(12, 18));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_NE(rc(d.target).first, 12);
  hbug::Params p0 = p;
  p0.clearance_cells = 0;
  hbug::HBug point(p0);
  const auto d0 = point.decide(m.grid(), idx(12, 18));
  ASSERT_EQ(d0.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d0.target), std::make_pair(12, 28));
}

TEST(HBugDeadRadius, ADeadTargetKillsItsNeighboursOnlyWithARadius)
{
  const Map m = cross();
  for (int radius : {0, 3}) {
    hbug::Params p;
    p.heading_deg = 0.0;   // east: the end of the corridor first
    p.side_angle_deg = 45.0;
    p.dead_radius_cells = radius;
    hbug::HBug hb(p);
    const auto d = hb.decide(m.grid(), idx(10, 5));
    ASSERT_EQ(d.status, hbug::Status::MOVE);
    ASSERT_EQ(rc(d.target).second, 25);  // a cell of the end of the corridor
    hb.markDead(d.target);
    const auto next = hb.decide(m.grid(), idx(10, 5));
    ASSERT_EQ(next.status, hbug::Status::MOVE);
    if (radius == 0) {
      EXPECT_EQ(rc(next.target).second, 25) << "without a radius, the next cell of the same end";
    } else {
      EXPECT_EQ(rc(next.target).first, 2) << "with a radius, the side branch";
      EXPECT_EQ(hb.deadZones().size(), 1u);
    }
  }
}

TEST(HBugPullback, TheGoalGoesBackAlongThePath)
{
  const Map m = cross();
  for (double pullback : {0.0, 4.0, 100.0}) {
    hbug::Params p;
    p.heading_deg = 0.0;  // east: the end of the corridor
    p.side_angle_deg = 45.0;
    p.goal_pullback_cells = pullback;
    hbug::HBug hb(p);
    const auto d = hb.decide(m.grid(), idx(10, 5));
    ASSERT_EQ(d.status, hbug::Status::MOVE);
    EXPECT_EQ(rc(d.target), std::make_pair(10, 25));  // the target does not change
    EXPECT_EQ(rc(d.approach), std::make_pair(10, 24));
    if (pullback == 0.0) {
      EXPECT_EQ(d.goal, d.approach);
    } else if (pullback == 4.0) {
      EXPECT_EQ(rc(d.goal), std::make_pair(10, 20));
    } else {
      EXPECT_EQ(rc(d.goal), std::make_pair(10, 5));  // not beyond the robot
    }
  }
}

namespace
{
// A room (rows 3-17, cols 2-20); in its east wall, a pocket of two unknown
// cells (rows 10-11, col 21); a door (rows 5-7, cols 21-22) to a large
// unknown region (rows 3-17, cols 23-29)
Map pocketAndRoom()
{
  Map m;
  m.rect(3, 18, 2, 21, FREE);
  m.rect(10, 12, 21, 22, UNK);   // the pocket
  m.rect(5, 8, 21, 23, FREE);    // the door
  m.rect(3, 18, 23, 30, UNK);    // the unknown room behind it
  return m;
}
}  // namespace

TEST(HBugMinUnknown, APocketInAWallIsNotAFrontier)
{
  const Map m = pocketAndRoom();
  std::vector<double> dist;
  hbug::HBug::distanceMap(m.grid(), idx(10, 10), 1, dist);
  for (int min_unknown : {0, 10}) {
    std::unordered_map<unsigned, hbug::HBug::FrontierCell> front;
    hbug::HBug::frontierCells(m.grid(), dist, 1, front, min_unknown);
    std::set<std::pair<int, int>> cells;
    for (const auto& kv : front) cells.insert(rc(kv.first));
    EXPECT_TRUE(cells.count({6, 23})) << "the door stays a frontier";
    if (min_unknown == 0) {
      EXPECT_TRUE(cells.count({10, 21}));
    } else {
      EXPECT_FALSE(cells.count({10, 21}));
      EXPECT_FALSE(cells.count({11, 21}));
    }
  }
}

TEST(HBugMinUnknown, TheRegionIsMeasuredOnceForAllItsCells)
{
  // every cell of the large region is a frontier cell or behind one: all the
  // door cells must be kept, whatever the order the region is reached in
  const Map m = pocketAndRoom();
  std::vector<double> dist;
  hbug::HBug::distanceMap(m.grid(), idx(10, 10), 1, dist);
  std::unordered_map<unsigned, hbug::HBug::FrontierCell> front;
  hbug::HBug::frontierCells(m.grid(), dist, 1, front, 50);
  std::set<std::pair<int, int>> cells;
  for (const auto& kv : front) cells.insert(rc(kv.first));
  for (int r = 5; r < 8; ++r) EXPECT_TRUE(cells.count({r, 23}));
  EXPECT_FALSE(cells.count({10, 21}));
}

TEST(HBugGoalRange, TheClearanceChoosesTheGoalNotTheFrontier)
{
  // the slot, too narrow for the robot, stays a frontier: it is seen from a
  // clear cell of the room, in line with it. The robot starts where it does
  // not see the end of the slot (a target in sight of the robot and still
  // unknown is one the sensor cannot see: dead, as an approach cell under
  // the robot)
  const Map m = slotAndDoor();
  hbug::Params p;
  p.heading_task = false;
  p.clearance_cells = 2;
  p.goal_range_cells = 12;
  hbug::HBug hb(p);
  const auto d = hb.decide(m.grid(), idx(15, 10));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target), std::make_pair(12, 28));
  const auto g = rc(d.goal);
  EXPECT_EQ(g.first, 12);   // in line with the slot
  EXPECT_LE(g.second, 19);  // in the room, clear of the walls
  std::vector<double> clear;
  hbug::HBug::distanceMap(m.grid(), idx(15, 10), 1, clear, 2);
  EXPECT_TRUE(std::isfinite(clear[d.goal]));
  // without goal range, the clearance removes the slot
  p.goal_range_cells = 0;
  hbug::HBug old(p);
  EXPECT_NE(rc(old.decide(m.grid(), idx(15, 10)).target).first, 12);
}

TEST(HBugGoalRange, AFrontierSeenFromNoClearCellInRangeIsDead)
{
  const Map m = slotAndDoor();
  hbug::Params p;
  p.heading_task = false;
  p.clearance_cells = 2;
  p.goal_range_cells = 5;   // the room is 9 cells from the end of the slot
  hbug::HBug hb(p);
  const auto d = hb.decide(m.grid(), idx(15, 10));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target).second, 28);
  EXPECT_NE(rc(d.target).first, 12);  // the door, not the slot
  EXPECT_TRUE(hb.dead().count(idx(12, 28)));
}

TEST(HBugGoalRange, ARobotBehindADoorNarrowerThanTheClearanceKeepsItsTargets)
{
  // a large room (cols 2-18) whose west side is unknown, and a small room
  // (cols 22-28) joined to it by a door one cell wide (row 12): the robot,
  // in the small room, went through the door (Nav2 can) but no clear path
  // leads back. The targets of the large room are seen from clear cells of
  // the large room: they must not be killed (seen in Gazebo: one decision
  // killed every target and HBug stopped at half the building)
  Map m;
  m.rect(3, 18, 2, 19, FREE);
  m.rect(3, 18, 1, 2, UNK);
  m.rect(9, 16, 22, 29, FREE);
  m.rect(12, 13, 19, 22, FREE);
  hbug::Params p;
  p.heading_task = false;
  p.clearance_cells = 2;
  p.goal_range_cells = 6;
  hbug::HBug hb(p);
  std::vector<double> clear;
  hbug::HBug::distanceMap(m.grid(), idx(12, 25), 1, clear, 2);
  ASSERT_FALSE(std::isfinite(clear[idx(10, 10)]));  // the door is closed for the clearance
  const auto d = hb.decide(m.grid(), idx(12, 25));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target).second, 1);
  const auto g = rc(d.goal);
  EXPECT_LE(g.second, 7);   // a clear cell of the large room, in range
  EXPECT_GE(g.second, 2);
  std::vector<uint8_t> blocked;
  hbug::HBug::blockedCells(m.grid(), 1, 2, blocked);
  EXPECT_FALSE(blocked[d.goal]);
  EXPECT_TRUE(hb.dead().empty());
}

TEST(HBugGoalRange, TheGoalKeepsAMarginToTheUnknown)
{
  // the robot in the door, two cells from the unknown: the closest cell that
  // sees the door frontier touches the unknown; with a margin of three cells
  // the goal moves back from it (NavFn fails on goals next to the unknown)
  const Map m = slotAndDoor();
  std::vector<double> dist;
  hbug::HBug::distanceMap(m.grid(), idx(6, 26), 1, dist);
  std::vector<uint8_t> near(W * H, 0);
  hbug::HBug::nearUnknown(m.grid(), 3, near);
  unsigned plain = 0, margin = 0;
  ASSERT_TRUE(hbug::HBug::clearGoal(m.grid(), dist, 1, idx(6, 28), 12, plain));
  ASSERT_TRUE(hbug::HBug::clearGoal(m.grid(), dist, 1, idx(6, 28), 12, margin, nullptr, 3));
  EXPECT_TRUE(near[plain]);
  EXPECT_FALSE(near[margin]);
  EXPECT_LE(rc(margin).second, 25);  // three columns or more from column 28
  // in decide: the margin changes the goal, not the target
  hbug::Params p;
  p.heading_task = false;
  p.clearance_cells = 1;
  p.goal_range_cells = 12;
  hbug::HBug hb0(p);
  p.goal_unknown_margin_cells = 3;
  hbug::HBug hb3(p);
  const auto d0 = hb0.decide(m.grid(), idx(6, 24));
  const auto d3 = hb3.decide(m.grid(), idx(6, 24));
  ASSERT_EQ(d0.status, hbug::Status::MOVE);
  ASSERT_EQ(d3.status, hbug::Status::MOVE);
  EXPECT_EQ(d3.target, d0.target);
  EXPECT_FALSE(near[d3.goal]);
}

TEST(HBugGoalRange, ATargetSeenOnlyNearTheUnknownIsNotDead)
{
  // the end of the slot is seen only along the slot, one cell wide, every
  // cell of it next to the unknown: no goal keeps the margin, the target
  // keeps a goal without it (seen in Gazebo: targets killed for good this
  // way, HBug stopped at 60 % of the building)
  const Map m = slotAndDoor();
  hbug::Params p;
  p.heading_task = false;
  p.clearance_cells = 2;
  p.goal_range_cells = 12;
  p.goal_unknown_margin_cells = 30;  // no cell of the map keeps it
  hbug::HBug hb(p);
  const auto d = hb.decide(m.grid(), idx(15, 10));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target), std::make_pair(12, 28));
  EXPECT_TRUE(hb.dead().empty());
}

TEST(HBugGoalRange, TheGoalSeesTheTargetThroughKnownFreeCells)
{
  const Map m = slotAndDoor();
  unsigned goal = 0;
  std::vector<double> clear;
  hbug::HBug::distanceMap(m.grid(), idx(10, 10), 1, clear, 2);
  // the end of the slot is seen only along the slot (from far away, a
  // shallow line from the next row also enters it)
  for (int range : {10, 12}) {
    ASSERT_TRUE(hbug::HBug::clearGoal(m.grid(), clear, 1, idx(12, 28), range, goal));
    EXPECT_EQ(rc(goal).first, 12);
  }
  ASSERT_TRUE(hbug::HBug::clearGoal(m.grid(), clear, 1, idx(12, 28), 20, goal));
  EXPECT_NEAR(rc(goal).first, 12, 1);
  EXPECT_LE(rc(goal).second, 20);
  // the middle rows of the door (5 cells wide) are clear: a goal in the door
  ASSERT_TRUE(hbug::HBug::clearGoal(m.grid(), clear, 1, idx(6, 28), 3, goal));
  EXPECT_NEAR(rc(goal).first, 6, 1);
  EXPECT_GE(rc(goal).second, 25);
  // a target in a wall pocket, behind the wall, is seen from nowhere
  Map w = slotAndDoor();
  w.set(15, 22, UNK);  // unknown cell inside the east wall, not in sight
  EXPECT_FALSE(hbug::HBug::clearGoal(w.grid(), clear, 1, idx(15, 22), 12, goal));
}

namespace
{
// A room (rows 3-17, cols 2-19); along its east wall, a strip of unknown one
// cell wide (col 20, rows 4-15), as a lidar grazing the wall leaves it; a
// door (rows 8-12) through the strip and the wall (cols 20-22) to an unknown
// room 7 cells wide (cols 23-29)
Map stripAndRoom()
{
  Map m;
  m.rect(3, 18, 2, 20, FREE);
  m.rect(4, 16, 20, 21, UNK);    // the thin strip along the east wall
  m.rect(8, 13, 22, 23, FREE);   // a door in the east wall, below the strip...
  m.rect(8, 13, 20, 22, FREE);   // ... through the strip and the wall
  m.rect(2, 19, 23, 30, UNK);    // the room behind the door, 7 cells deep
  return m;
}

std::set<std::pair<int, int>> frontier(const Map& m, int min_area, int min_depth)
{
  std::vector<double> dist;
  hbug::HBug::distanceMap(m.grid(), idx(10, 10), 1, dist);
  std::unordered_map<unsigned, hbug::HBug::FrontierCell> front;
  hbug::HBug::frontierCells(m.grid(), dist, 1, front, min_area, min_depth);
  std::set<std::pair<int, int>> cells;
  for (const auto& kv : front) cells.insert(rc(kv.first));
  return cells;
}
}  // namespace

TEST(HBugMinUnknownDepth, AThinStripAlongAWallIsNotAFrontier)
{
  const Map m = stripAndRoom();
  // the door cuts the strip into two pieces of 4 and 3 cells: an area of 3
  // cells keeps them, as a long strip passes a larger area
  const auto area = frontier(m, 3, 0);
  EXPECT_TRUE(area.count({5, 20}));
  EXPECT_TRUE(area.count({10, 23}));
  const auto deep = frontier(m, 0, 2);
  EXPECT_FALSE(deep.count({5, 20}));
  EXPECT_FALSE(deep.count({14, 20}));
  EXPECT_TRUE(deep.count({10, 23})) << "the room behind the door stays";
  const auto none = frontier(m, 0, 0);
  EXPECT_TRUE(none.count({5, 20}));
}

TEST(HBugMinUnknownDepth, TheDepthMustBeReachedSomewhereInTheRegion)
{
  const Map m = stripAndRoom();
  // the room behind the door is 7 cells wide: depth 3 inside it; asking for
  // more than that removes it too
  EXPECT_TRUE(frontier(m, 0, 3).count({10, 23}));
  EXPECT_FALSE(frontier(m, 0, 5).count({10, 23}));
}

TEST(HBugDeadRadius, TheRadiusAppliesInTheDecisionThatKills)
{
  const Map m = cross();
  for (int radius : {0, 3}) {
    hbug::Params p;
    p.heading_deg = 0.0;   // east: the end of the corridor first
    p.side_angle_deg = 45.0;
    p.dead_radius_cells = radius;
    hbug::HBug hb(p);
    // the robot touches the end of the corridor: the cell in front of it has
    // the robot cell as approach, it is killed in the decision
    const auto d = hb.decide(m.grid(), idx(10, 24));
    ASSERT_EQ(d.status, hbug::Status::MOVE);
    EXPECT_EQ(d.dead_next_to_robot, 1);
    EXPECT_EQ(d.dead_no_clear_goal, 0);
    EXPECT_EQ(d.dead_goal_at_robot, 0);
    EXPECT_EQ(d.deadCount(), 1);
    EXPECT_TRUE(hb.dead().count(idx(10, 25)));
    if (radius == 0) {
      EXPECT_EQ(rc(d.target).second, 25) << "without a radius, the next cell of the same end";
    } else {
      EXPECT_EQ(rc(d.target).first, 2) << "with a radius, the side branch at once";
      EXPECT_EQ(hb.dead().size(), 1u) << "the neighbours are not killed one by one";
      EXPECT_EQ(hb.deadZones().size(), 1u);
      for (int r = 9; r < 12; ++r) {
        EXPECT_FALSE(hb.open().count(idx(r, 25)));
        EXPECT_FALSE(hb.incons().count(idx(r, 25)));
      }
    }
  }
}

TEST(HBug, ADeferredCellBehindADoorSeenOccupiedStaysInIncons)
{
  Map m = cross();
  auto hb = make(0.0);
  hb.decide(m.grid(), idx(10, 10));
  const std::set<unsigned> side = {idx(2, 9), idx(2, 10), idx(2, 11)};
  ASSERT_EQ(std::set<unsigned>(hb.incons().begin(), hb.incons().end()), side);
  // the side branch is seen occupied for one map update: its end is not a
  // reachable frontier any more, but it is still unknown
  m.rect(5, 6, 9, 12, OCC);
  auto d = hb.decide(m.grid(), idx(10, 2));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target).second, 25);
  EXPECT_EQ(std::set<unsigned>(hb.incons().begin(), hb.incons().end()), side);
  // the branch is free again: from here (2, 11) is less than the side angle
  // away from the target, as a new cell it would stay in OPEN
  m.rect(5, 6, 9, 12, FREE);
  d = hb.decide(m.grid(), idx(10, 2));
  ASSERT_EQ(d.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(d.target).second, 25);
  EXPECT_EQ(std::set<unsigned>(hb.incons().begin(), hb.incons().end()), side);
  for (const unsigned c : side) EXPECT_FALSE(hb.open().count(c));
  // a seen cell leaves INCONS
  m.set(2, 9, FREE);
  hb.decide(m.grid(), idx(10, 2));
  EXPECT_FALSE(hb.incons().count(idx(2, 9)));
  EXPECT_TRUE(hb.incons().count(idx(2, 10)));
}

TEST(HBug, DeferredCellsThatAreNotReachableFrontiersAreNotTargets)
{
  Map m = cross();
  auto hb = make(0.0);
  hb.decide(m.grid(), idx(10, 10));
  ASSERT_EQ(hb.incons().size(), 3u);
  m.rect(5, 6, 9, 12, OCC);                          // the side branch is closed
  for (int r = 9; r < 12; ++r) m.set(r, 25, OCC);    // the end of the corridor is seen
  const auto d = hb.decide(m.grid(), idx(10, 10));
  EXPECT_EQ(d.status, hbug::Status::DONE);
  EXPECT_EQ(hb.incons().size(), 3u);
  // the branch opens again: its end is taken from INCONS
  m.rect(5, 6, 9, 12, FREE);
  const auto next = hb.decide(m.grid(), idx(10, 10));
  ASSERT_EQ(next.status, hbug::Status::MOVE);
  EXPECT_EQ(rc(next.target).first, 2);
  EXPECT_TRUE(next.from_incons);
}

TEST(HBugGoalRange, TheLineOfSightDoesNotPassBetweenTwoObstaclesTouchingByACorner)
{
  Map m;
  m.rect(3, 18, 2, 29, FREE);
  m.set(10, 15, UNK);  // the target
  // only one candidate: (12, 13), two diagonal steps from the target
  std::vector<double> dist(H * W, std::numeric_limits<double>::infinity());
  dist[idx(12, 13)] = 1.0;
  unsigned goal = 0;
  ASSERT_TRUE(hbug::HBug::clearGoal(m.grid(), dist, 1, idx(10, 15), 5, goal));
  EXPECT_EQ(goal, idx(12, 13));
  // one obstacle beside the first diagonal step: the line still passes
  m.set(12, 14, OCC);
  EXPECT_TRUE(hbug::HBug::clearGoal(m.grid(), dist, 1, idx(10, 15), 5, goal));
  // two obstacles touching by a corner: it does not
  m.set(11, 13, OCC);
  EXPECT_FALSE(hbug::HBug::clearGoal(m.grid(), dist, 1, idx(10, 15), 5, goal));
  // unknown cells are not obstacles
  m.set(11, 13, UNK);
  EXPECT_TRUE(hbug::HBug::clearGoal(m.grid(), dist, 1, idx(10, 15), 5, goal));
  // the same beside the last step, onto the target
  m.set(12, 14, FREE);
  m.set(11, 13, FREE);
  m.set(11, 15, OCC);
  m.set(10, 14, OCC);
  EXPECT_FALSE(hbug::HBug::clearGoal(m.grid(), dist, 1, idx(10, 15), 5, goal));
}

TEST(HBugClearance, DistanceMapWithTheBlockedCellsGivenIsTheSame)
{
  const Map m = slotAndDoor();
  for (int clearance : {1, 2, 3}) {
    std::vector<double> own, given;
    std::vector<uint8_t> blocked;
    hbug::HBug::distanceMap(m.grid(), idx(10, 10), 1, own, clearance);
    hbug::HBug::blockedCells(m.grid(), 1, clearance, blocked);
    hbug::HBug::distanceMap(m.grid(), idx(10, 10), 1, given, clearance, &blocked);
    ASSERT_EQ(own.size(), given.size());
    int finite = 0;
    for (size_t i = 0; i < own.size(); ++i) {
      if (std::isfinite(own[i])) ++finite;
      EXPECT_TRUE(own[i] == given[i]) << "cell " << i << ", clearance " << clearance;
    }
    EXPECT_GT(finite, 0);
  }
}
