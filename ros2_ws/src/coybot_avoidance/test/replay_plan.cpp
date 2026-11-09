// Copyright 2026 Coybot AI, Inc.
// SPDX-License-Identifier: Apache-2.0
//
// Replays a saved planning problem (planner_node's dump_dir) offline and says where it fails:
//   replay_plan stuck_1.bin [key=value ...]   (keys: corridor_margin_m, rrt_timeout_s, horizon_m, max_vel,
//                                              max_tilt_rad, max_acc_ratio, corridor_margin_mid_m, leave_keepout_m;
//                                              inflate_m is fixed by the saved map)
// For each attempt that meets the map: is the bad sample inside a FIRI polytope (the corridor itself contains a
// blocked voxel) or outside every one (the trajectory left the corridor)? Judged against the polytopes that attempt
// was given (after its margin). Units: m, s.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>

#include "coybot_avoidance/local_planner.hpp"

using namespace coybot_avoidance;

static double depth_in(const Eigen::MatrixX4d &h, const Eigen::Vector3d &p)
{
  // max over faces of the signed distance (normalised): <= 0 inside
  const Eigen::ArrayXd n = h.leftCols<3>().rowwise().norm();
  return ((h.leftCols<3>() * p + h.col(3)).array() / n).maxCoeff();
}

int main(int argc, char **argv)
{
  if (argc < 2)
  {
    std::fprintf(stderr, "usage: replay_plan snapshot.bin [key=value ...]\n");
    return 2;
  }
  Params P;
  int repeats = 5;
  bool stuck = true, quiet = false;
  for (int i = 2; i < argc; i++)
  {
    const char *eq = std::strchr(argv[i], '=');
    if (!eq)
      continue;
    const std::string k(argv[i], eq - argv[i]);
    const double v = std::atof(eq + 1);
    if (k == "corridor_margin_m") P.corridor_margin_m = v;
    else if (k == "rrt_timeout_s") P.rrt_timeout_s = v;
    else if (k == "rrt_retry_timeout_s") P.rrt_retry_timeout_s = v;
    else if (k == "partial_route_goal") P.partial_route_goal = v != 0;
    else if (k == "stuck") stuck = v != 0;
    else if (k == "escape_timeout_s") P.escape_timeout_s = v;
    else if (k == "horizon_m") P.horizon_m = v;
    else if (k == "max_vel") P.max_vel = v;
    else if (k == "max_tilt_rad") P.max_tilt_rad = v;
    else if (k == "max_acc_ratio") P.max_acc_ratio = v;
    else if (k == "corridor_margin_mid_m") P.corridor_margin_mid_m = v;
    else if (k == "leave_keepout_m") P.leave_keepout_m = v;
    else if (k == "chi0") P.chi[0] = v;
    else if (k == "integral_intervs") P.integral_intervs = int(v);
    else if (k == "rel_cost_tol") P.rel_cost_tol = v;
    else if (k == "weight_t") P.weight_t = v;
    else if (k == "piece_m") P.piece_m = v;
    else if (k == "firi_z_step") P.firi_z_step = int(v);
    else if (k == "route_room_m") P.route_room_m = v;
    else if (k == "quiet") quiet = v != 0;
    else if (k == "repeats") repeats = int(v);
    else std::fprintf(stderr, "unknown key %s\n", k.c_str());
  }
  LocalPlanner pl(P);
  std::ifstream is(argv[1], std::ios::binary);
  double now;
  State odom;
  if (!pl.load(is, now, odom))
  {
    std::fprintf(stderr, "cannot read %s\n", argv[1]);
    return 1;
  }
  std::printf("goal [%.2f %.2f %.2f], odom [%.2f %.2f %.2f] at %.2f m/s\n", pl.goal()(0), pl.goal()(1), pl.goal()(2),
              odom.p(0), odom.p(1), odom.p(2), odom.v.norm());
  // Diagnosis: the points FIRI keeps corridors away from (every other z layer) and every grown boundary voxel.
  std::vector<Eigen::Vector3d> surf;
  pl.map().surface(pl.map().origin(), pl.map().origin() + pl.map().extent(), surf);
  const double res = pl.map().resolution();
  int passed = 0;
  double ms = 0.0;
  for (int r = 0; r < repeats; r++)  // OMPL's route search is random: replay a few times
  {
    Reference out;
    std::string why;
    PlanDebug dbg;
    dbg.stats = !quiet;
    const auto c0 = std::chrono::steady_clock::now();
    const bool ok = pl.replan(now, odom, out, why, dbg, stuck);
    ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count();
    passed += ok;
    double rl = 0;
    for (size_t i = 1; i < dbg.route.size(); i++)
      rl += (dbg.route[i] - dbg.route[i - 1]).norm();
    if (quiet)
      continue;
    std::printf("\n#%d %s%s\n  start [%.2f %.2f %.2f] (map %d), local goal [%.2f %.2f %.2f] (map %d)\n", r,
                ok ? "PLAN" : "no plan: ", ok ? "" : why.c_str(), dbg.start(0), dbg.start(1), dbg.start(2),
                pl.map().query(dbg.start), dbg.local_goal(0), dbg.local_goal(1), dbg.local_goal(2),
                pl.map().query(dbg.local_goal));
    std::printf("  FIRI: %d points given, %d inside the corridor; route in the grown map %.2f m\n", dbg.firi_points,
                dbg.firi_points_inside, dbg.route_blocked_m);
    if (!dbg.escape.empty())
      std::printf("  escaping: route to the goal %zu points\n", dbg.escape.size());
    std::printf("  route %zu points, %.1f m; corridor %zu polytopes; start depth in first %.3f m, goal in last %.3f m\n",
                dbg.route.size(), rl, dbg.corridor.size(),
                dbg.corridor.empty() ? NAN : depth_in(dbg.corridor.front(), dbg.start),
                dbg.corridor.empty() ? NAN : depth_in(dbg.corridor.back(), dbg.local_goal));
    for (const auto &at : dbg.attempts)
    {
      std::printf("  margin %.2f: %s", at.margin, at.why.empty() ? "passed" : at.why.c_str());
      if (at.bad_sample >= 0 && at.ref.ok())
      {
        const Eigen::Vector3d q = at.ref.p[at.bad_sample];
        double best = INFINITY;
        int k = -1;
        const auto &cor = at.corridor.empty() ? dbg.corridor : at.corridor;  // the polytopes it was given
        for (size_t j = 0; j < cor.size(); j++)
        {
          const double d = depth_in(cor[j], q);
          if (d < best)
            best = d, k = int(j);
        }
        std::printf("; bad sample t %.2f s of %.2f s at [%.2f %.2f %.2f], speed %.2f m/s; %s polytope %d by %.3f m",
                    at.bad_sample * at.ref.dt, at.ref.duration(), q(0), q(1), q(2), at.ref.v[at.bad_sample].norm(),
                    best <= 0 ? "INSIDE" : "outside nearest", k, std::abs(best));
        // which kind of voxel, how far the nearest FIRI input point is, and the z layer's parity (surface() skips odd)
        double ds = INFINITY;
        for (const auto &x : surf)
          ds = std::min(ds, (x - q).norm());
        const int zl = int(std::floor((q(2) - pl.map().origin()(2)) / res));
        std::printf("; map %d, nearest FIRI point %.2f m, z layer %s", pl.map().query(q), ds, zl % 2 ? "odd" : "even");
        if (at.margin == 0.0)
        {
          int inside = 0;
          for (const auto &x : surf)
            for (const auto &h : cor)
              if (depth_in(h, x) < -1e-6)
              {
                inside++;
                break;
              }
          std::printf("; FIRI points inside its corridor %d", inside);
        }
      }
      std::printf("\n");
    }
  }
  std::printf("\n%d of %d replays found a plan (%.1f ms per replan)\n", passed, repeats, ms / repeats);
  return 0;
}
