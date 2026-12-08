// Tests of the HBug core (no ROS), the same scenes as the tests of the Python
// prototype of the paper. The maps are written as in the
// prototype, rows from the top; row r is y = height - 1 - r here.
#include <explore/hbug.h>
#include <gtest/gtest.h>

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
