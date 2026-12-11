// C interface of the HBug core, without ROS, for the comparison with the
// Python prototype of the paper (loaded with ctypes).
// Built by CMake as libexplore_capi (BUILD_TESTING), or alone:
//   g++ -std=c++17 -O2 -shared -fPIC -I include test/hbug_capi.cpp src/hbug.cpp -o libhbug.so
#include <explore/hbug.h>

extern "C" {

void* hbug_new(int heading_task, double heading_deg, double side_angle_deg, double cone_deg,
               int inconsistency, int min_frontier_cells)
{
  hbug::Params p;
  p.heading_task = heading_task != 0;
  p.heading_deg = heading_deg;
  p.side_angle_deg = side_angle_deg;
  p.cone_deg = cone_deg;
  p.inconsistency = inconsistency != 0;
  p.min_frontier_cells = min_frontier_cells;
  return new hbug::HBug(p);
}

void hbug_free(void* h) { delete static_cast<hbug::HBug*>(h); }

void hbug_mark_dead(void* h, unsigned cell) { static_cast<hbug::HBug*>(h)->markDead(cell); }

// returns 1 (move) or 0 (done); out = {target, approach}
int hbug_decide(void* h, const unsigned char* cost, int width, int height, unsigned robot,
                unsigned* out)
{
  hbug::Grid g{width, height, cost};
  const hbug::Decision d = static_cast<hbug::HBug*>(h)->decide(g, robot);
  if (d.status == hbug::Status::DONE) {
    return 0;
  }
  out[0] = d.target;
  out[1] = d.approach;
  return 1;
}

// The same, with the settings added for RatBot (0 = as hbug_new); out of
// hbug_decide_ex = {target, approach, goal}
void* hbug_new_ex(int heading_task, double heading_deg, double side_angle_deg, double cone_deg,
                  int inconsistency, int min_frontier_cells, int clearance_cells,
                  int dead_radius_cells, double goal_pullback_cells, int min_unknown_cells,
                  int min_unknown_depth_cells, int goal_range_cells)
{
  auto* b = static_cast<hbug::HBug*>(hbug_new(heading_task, heading_deg, side_angle_deg,
                                              cone_deg, inconsistency, min_frontier_cells));
  hbug::Params p = b->params();
  delete b;
  p.clearance_cells = clearance_cells;
  p.dead_radius_cells = dead_radius_cells;
  p.goal_pullback_cells = goal_pullback_cells;
  p.min_unknown_cells = min_unknown_cells;
  p.min_unknown_depth_cells = min_unknown_depth_cells;
  p.goal_range_cells = goal_range_cells;
  return new hbug::HBug(p);
}

// The same, with the margin of the goal to the unknown (cells)
void* hbug_new_ex2(int heading_task, double heading_deg, double side_angle_deg, double cone_deg,
                   int inconsistency, int min_frontier_cells, int clearance_cells,
                   int dead_radius_cells, double goal_pullback_cells, int min_unknown_cells,
                   int min_unknown_depth_cells, int goal_range_cells, int goal_unknown_margin_cells)
{
  auto* b = static_cast<hbug::HBug*>(hbug_new_ex(
      heading_task, heading_deg, side_angle_deg, cone_deg, inconsistency, min_frontier_cells,
      clearance_cells, dead_radius_cells, goal_pullback_cells, min_unknown_cells,
      min_unknown_depth_cells, goal_range_cells));
  hbug::Params p = b->params();
  delete b;
  p.goal_unknown_margin_cells = goal_unknown_margin_cells;
  return new hbug::HBug(p);
}

int hbug_decide_ex(void* h, const unsigned char* cost, int width, int height, unsigned robot,
                   unsigned* out)
{
  hbug::Grid g{width, height, cost};
  const hbug::Decision d = static_cast<hbug::HBug*>(h)->decide(g, robot);
  if (d.status == hbug::Status::DONE) {
    return 0;
  }
  out[0] = d.target;
  out[1] = d.approach;
  out[2] = d.goal;
  return 1;
}

unsigned hbug_list_sizes(void* h, unsigned* out)
{
  auto* b = static_cast<hbug::HBug*>(h);
  out[0] = b->open().size();
  out[1] = b->incons().size();
  out[2] = b->dead().size();
  return 0;
}
}
