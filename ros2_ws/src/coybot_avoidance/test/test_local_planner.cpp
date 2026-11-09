// Copyright 2026 Coybot AI, Inc.
// SPDX-License-Identifier: Apache-2.0
//
// LocalPlanner without ROS: a synthetic forest of vertical cylinders, a simple depth sensor (points on the facing
// half of each trunk within range and field of view, no occlusion), and perfect tracking (the vehicle is where the
// reference says). Units: m, s.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "coybot_avoidance/local_planner.hpp"

using coybot_avoidance::LocalPlanner;
using coybot_avoidance::Outcome;
using coybot_avoidance::Params;
using coybot_avoidance::Reference;
using coybot_avoidance::State;
using Eigen::Vector3d;

namespace
{
struct Trunk
{
  double x, y, r;
};

// Points on the half of each trunk facing the sensor, every 5 cm around and 10 cm up, within range and +-45 deg of
// the heading, inserted twice (hit_count 2).
void sense(LocalPlanner &pl, const std::vector<Trunk> &trunks, const Vector3d &p, double heading, double range)
{
  for (const auto &t : trunks)
  {
    const Vector3d c(t.x, t.y, p(2));
    const Vector3d d = c - p;
    const double dist = std::hypot(d(0), d(1)) - t.r;
    if (dist > range)
      continue;
    double off = std::atan2(d(1), d(0)) - heading;
    off = std::atan2(std::sin(off), std::cos(off));
    if (std::abs(off) > M_PI / 4 + std::atan2(t.r, std::max(dist, 0.1)))
      continue;
    const double face = std::atan2(-d(1), -d(0));
    const int n = std::max(8, int(M_PI * t.r / 0.05));
    for (int i = 0; i <= n; i++)
    {
      const double a = face - M_PI / 2 + M_PI * i / n;
      for (double z = p(2) - 1.4; z <= p(2) + 1.4; z += 0.1)
      {
        const Vector3d q(t.x + t.r * std::cos(a), t.y + t.r * std::sin(a), z);
        pl.insertPoint(q);
        pl.insertPoint(q);
      }
    }
  }
}

// A passive stereo camera, as the bench's depth_noise.py (OAK-D Lite: HFOV 1.274 rad, f 432.5 px at 640 x 480,
// baseline 0.075 m): a depth image of the trunks and the ground rendered at a quarter of the resolution (160 x 120,
// the pixels skip_pixel 4 would use), then per pixel: disparity f B / z plus N(0, sigma_d) with sigma_d 0.32 px,
// rounded to 1/8 px; invalid (0) next to a depth jump of more than 10 % (1 px here, 4 px at full resolution), in the
// left band without stereo overlap, beyond 19 m or nearer than f B / 95. Camera level, facing the heading.
struct Stereo
{
  double sigma_d = 0.32, fb = 432.5 * 0.075, hfov = 1.274, max_m = 19.0;
  int W = 160, H = 120, scale = 4;
  std::mt19937 rng{1};
};
Stereo *g_stereo = nullptr;   // set by Bench.DenseForests (CAV_STEREO): fly() senses through it instead of sense()

void senseStereo(LocalPlanner &pl, const std::vector<Trunk> &trunks, const Vector3d &p, double heading, Stereo &S)
{
  const double f = (S.W / 2.0) / std::tan(S.hfov / 2.0);
  const double ch = std::cos(heading), sh = std::sin(heading);
  Eigen::Matrix3d R0, Rz;
  R0 << 0, 0, 1, -1, 0, 0, 0, -1, 0;   // optical (x right, y down, z forward) -> body (x forward, y left, z up)
  Rz << ch, -sh, 0, sh, ch, 0, 0, 0, 1;
  const Eigen::Matrix3d R = Rz * R0;
  std::vector<const Trunk *> near;
  for (const auto &t : trunks)
  {
    const double dx = t.x - p(0), dy = t.y - p(1), dist = std::hypot(dx, dy);
    if (dist - t.r > S.max_m + 1.0)
      continue;
    double off = std::atan2(dy, dx) - heading;
    off = std::atan2(std::sin(off), std::cos(off));
    if (dist > t.r && std::abs(off) > S.hfov / 2 + std::asin(std::min(1.0, t.r / dist)) + 0.05)
      continue;
    near.push_back(&t);
  }
  std::vector<double> z(size_t(S.W * S.H), INFINITY);
  for (int r = 0; r < S.H; r++)
    for (int c = 0; c < S.W; c++)
    {
      const Vector3d d = R * Vector3d((c + 0.5 - S.W / 2.0) / f, (r + 0.5 - S.H / 2.0) / f, 1.0);  // z along axis = 1
      double t_best = d(2) < 0 ? -p(2) / d(2) : INFINITY;   // the ground
      const double a = d(0) * d(0) + d(1) * d(1);
      for (const Trunk *k : near)
      {
        const double ox = p(0) - k->x, oy = p(1) - k->y;
        const double b = 2 * (ox * d(0) + oy * d(1)), cc = ox * ox + oy * oy - k->r * k->r;
        const double disc = b * b - 4 * a * cc;
        if (disc < 0)
          continue;
        const double t = (-b - std::sqrt(disc)) / (2 * a);
        if (t > 0 && t < t_best)
          t_best = t;
      }
      z[size_t(r * S.W + c)] = t_best;
    }
  std::vector<uint8_t> jump(z.size(), 0), bad(z.size(), 0);
  const auto differ = [](double u, double v) {
    if (std::isinf(u) != std::isinf(v)) return true;
    if (std::isinf(u)) return false;
    return std::abs(u - v) > 0.10 * std::min(u, v);
  };
  for (int r = 0; r < S.H; r++)
    for (int c = 0; c < S.W; c++)
    {
      const size_t i = size_t(r * S.W + c);
      if (c + 1 < S.W && differ(z[i], z[i + 1])) jump[i] = jump[i + 1] = 1;
      if (r + 1 < S.H && differ(z[i], z[i + S.W])) jump[i] = jump[i + S.W] = 1;
    }
  for (int r = 0; r < S.H; r++)
    for (int c = 0; c < S.W; c++)
      for (int dr = -1; dr <= 1; dr++)
        for (int dc = -1; dc <= 1; dc++)
        {
          const int rr = r + dr, cc = c + dc;
          if (rr >= 0 && rr < S.H && cc >= 0 && cc < S.W && jump[size_t(rr * S.W + cc)])
            bad[size_t(r * S.W + c)] = 1;
        }
  std::normal_distribution<double> n(0.0, S.sigma_d);
  std::vector<float> img(z.size(), 0.0f);
  for (int r = 0; r < S.H; r++)
    for (int c = 0; c < S.W; c++)
    {
      const size_t i = size_t(r * S.W + c);
      if (std::isinf(z[i]) || bad[i])
        continue;
      double disp = std::round((S.fb / z[i] + n(S.rng)) * 8.0) / 8.0;
      if (disp < 1.0 / 8 || disp > 95.0 || c * S.scale < disp)
        continue;
      const double zo = S.fb / disp;
      if (zo <= S.max_m)
        img[i] = float(zo);
    }
  coybot_avoidance::DepthView dv;
  dv.width = S.W, dv.height = S.H, dv.step = sizeof(float) * S.W, dv.float32 = true;
  dv.fx = dv.fy = f, dv.cx = S.W / 2.0 - 0.5, dv.cy = S.H / 2.0 - 0.5;
  dv.R_world_cam = R;
  dv.t_world_cam = p;
  dv.data = reinterpret_cast<const uint8_t *>(img.data());
  pl.insertDepth(dv);
}

double clearance(const std::vector<Trunk> &trunks, const Vector3d &p)
{
  double m = INFINITY;
  for (const auto &t : trunks)
    m = std::min(m, std::hypot(p(0) - t.x, p(1) - t.y) - t.r);
  return m;
}

// Every reference handed out must be finite and not degenerate (round G1's overshoot came from a 0.1 s plan with
// non-finite or all-zero samples near the goal).
void expectSane(const Reference &r, const Params &P, Outcome o)
{
  ASSERT_TRUE(r.ok());
  if (o == Outcome::Plan)
    EXPECT_GE(r.duration(), P.min_plan_s - 1e-9);
  for (size_t i = 0; i < r.p.size(); i++)
  {
    ASSERT_TRUE(r.p[i].allFinite() && r.v[i].allFinite() && r.a[i].allFinite()) << "sample " << i;
    EXPECT_LE(r.v[i].norm(), 1.1 * P.max_vel + 1e-6);
  }
}

struct Flight
{
  bool arrived = false;
  double min_clearance = INFINITY, t_end = 0;
  double ref_clearance_at_min = INFINITY, dev_at_min = 0, speed_at_min = 0, ref_speed_at_min = 0, t_min = 0;
  int plans = 0, brakes = 0;
  Vector3d end = Vector3d::Zero();
  std::string last;   // the planner's last outcome and reason
};

// A drone that does not follow the reference exactly, like an autopilot's position loop: acceleration =
// reference acceleration + kp (position error) + kd (velocity error), horizontal part capped at a_max, acting
// delay_s late; integrated every 0.01 s. Under-damped on purpose (kp 4, kd 1.6: damping 0.4), so it lags in
// hard turns and overshoots afterwards, as ArduCopter did on the held-out forests (up to 5.4 m/s at a 4 m/s cap).
struct Lag
{
  double kp = 4.0, kd = 1.6, a_max = 3.5, delay_s = 0.1;
};

Flight fly(LocalPlanner &pl, const std::vector<Trunk> &trunks, const Vector3d &start, const Vector3d &goal,
           double t_max, const Lag *lag = nullptr)
{
  Flight f;
  pl.setGoal(goal, start);
  State s;
  s.p = start;
  bool have_ref = false;
  std::vector<Vector3d> cmd_q;  // delayed acceleration commands
  for (double now = 0.0; now < t_max; now += 0.1)
  {
    if (have_ref && !lag)
    {
      Vector3d a;
      pl.reference().eval(now, s.p, s.v, a);
    }
    else if (have_ref)
    {
      const int nd = std::max(0, int(std::round(lag->delay_s / 0.01)));
      for (int k = 0; k < 10; k++)
      {
        const double t = now - 0.1 + 0.01 * (k + 1);
        Vector3d pr, vr, ar;
        pl.reference().eval(t, pr, vr, ar);
        Vector3d c = ar + lag->kp * (pr - s.p) + lag->kd * (vr - s.v);
        const double ch = c.head<2>().norm();
        if (ch > lag->a_max)
          c.head<2>() *= lag->a_max / ch;
        cmd_q.push_back(c);
        const Vector3d u = int(cmd_q.size()) > nd ? cmd_q[cmd_q.size() - 1 - nd] : Vector3d::Zero();
        s.p += s.v * 0.01 + 0.5 * u * 1e-4;
        s.v += u * 0.01;
        const double c_now = clearance(trunks, s.p);
        if (c_now < f.min_clearance)
        {
          f.min_clearance = c_now;
          f.ref_clearance_at_min = clearance(trunks, pr);
          f.dev_at_min = (pr - s.p).head<2>().norm();
          f.speed_at_min = s.v.head<2>().norm();
          f.ref_speed_at_min = vr.head<2>().norm();
          f.t_min = t;
        }
      }
    }
    const double heading = s.v.head<2>().norm() > 0.3 ? std::atan2(s.v(1), s.v(0))
                                                     : std::atan2(goal(1) - s.p(1), goal(0) - s.p(0));
    if (g_stereo)
      senseStereo(pl, trunks, s.p, heading, *g_stereo);
    else
      sense(pl, trunks, s.p, heading, pl.params().max_range_m);
    f.min_clearance = std::min(f.min_clearance, clearance(trunks, s.p));
    const auto r = pl.step(now, s);
    f.last = std::string(to_string(r.outcome)) + ": " + r.detail;
    if (r.outcome == Outcome::Plan || r.outcome == Outcome::Brake)
    {
      expectSane(pl.reference(), pl.params(), r.outcome);
      have_ref = true;
      (r.outcome == Outcome::Plan ? f.plans : f.brakes)++;
    }
    if (r.outcome == Outcome::Arrived)
    {
      f.arrived = true;
      f.t_end = now;
      break;
    }
  }
  f.end = s.p;
  // the whole followed path, finely, for clearance
  return f;
}

std::vector<Trunk> forest(unsigned seed, double spacing)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> jit(-0.35 * spacing, 0.35 * spacing), rad(0.15, 0.3);
  std::vector<Trunk> t;
  for (double x = 6.0; x < 62.0; x += spacing)
    for (double y = -12.0; y <= 12.0; y += spacing)
    {
      Trunk k{x + jit(rng), y + jit(rng), rad(rng)};
      if (std::hypot(k.x, k.y) > 3.0 && std::hypot(k.x - 70.0, k.y) > 3.0)
        t.push_back(k);
    }
  return t;
}
}  // namespace

TEST(LocalPlanner, OpenSpaceArrivesAndStops)
{
  Params P;
  LocalPlanner pl(P);
  const auto f = fly(pl, {}, Vector3d(0, 0, 2.5), Vector3d(30, 0, 2.5), 40.0);
  ASSERT_TRUE(f.arrived);
  EXPECT_LT((f.end - Vector3d(30, 0, 2.5)).norm(), P.arrive_m + 0.05);
  EXPECT_EQ(f.brakes, 0);
  // after arriving, nothing more happens
  State s;
  s.p = f.end;
  EXPECT_EQ(pl.step(f.t_end + 1.0, s).outcome, Outcome::Arrived);
}

TEST(LocalPlanner, ForestReachesGoalWithClearance)
{
  const char *only = std::getenv("CAV_ONLY_SEED");  // diagnosis: one dense case
  int dense_arrived = 0, sparse_arrived = 0;
  for (double spacing : {5.0, 3.5})
  for (unsigned seed : {1u, 2u, 3u})
    for (double v : {4.0, 8.0})
    {
      if (only && !(spacing == 3.5 && seed == unsigned(std::atoi(only)) && v == 4.0))
        continue;
      Params P;
      P.max_vel = v;
      LocalPlanner pl(P);
      const auto trunks = forest(seed, spacing);
      const auto f = fly(pl, trunks, Vector3d(0, 0, 2.5), Vector3d(70, 0, 2.5), 90.0);
      // Dense forests stall in about 1 flight in 10 (tight gaps where every plan meets the map; Bench.DenseForests
      // measures it): there, 5 of 6 must arrive. Sparse forests: all.
      (spacing < 4.0 ? dense_arrived : sparse_arrived) += f.arrived;
      if (spacing >= 4.0)
        EXPECT_TRUE(f.arrived) << "spacing " << spacing << " m, seed " << seed << " at " << v << " m/s, ended at " << f.end.transpose() << ", last: " << f.last;
      // keep-out 0.8 m in 0.1 m voxels: the centre can come to within a voxel diagonal of it
      EXPECT_GT(f.min_clearance, P.inflate_m - 0.2) << "seed " << seed << " at " << v << " m/s";
    }
  if (!only)
    EXPECT_GE(dense_arrived, 5) << "of 6 dense-forest flights";
  (void)sparse_arrived;
}

TEST(LocalPlanner, LocalGoalHasRoomAroundIt)
{
  // A trunk whose grown region ends 0.1 m past the 12 m point on the line: that point is free but cramped.
  Params P;
  LocalPlanner pl(P);
  const std::vector<Trunk> trunks{{12.0 + 0.1 + P.inflate_m + 1.0, 0.0, 1.0}};
  const Vector3d start(0, 0, 2.5), goal(40, 0, 2.5);
  pl.setGoal(goal, start);
  State s;
  s.p = start;
  sense(pl, trunks, start, 0.0, P.max_range_m);
  const auto r = pl.step(0.0, s);
  ASSERT_EQ(r.outcome, Outcome::Plan) << r.detail;
  const Vector3d end = pl.reference().p.back();
  for (int k = 0; k < 8; k++)
  {
    const double th = k * M_PI / 4;
    EXPECT_EQ(pl.map().query(end + P.goal_margin_m * Vector3d(std::cos(th), std::sin(th), 0)), 0) << "dir " << k;
  }
}

// A drone that has strayed into a trunk's keep-out (0.7 m from its surface, keep-out 0.8 m) still gets a plan: it
// starts at the nearest free point, on the side away from the trunk, and stays out of the keep-out from there.
TEST(LocalPlanner, PlansOutOfTheKeepOut)
{
  Params P;
  LocalPlanner pl(P);
  const Vector3d start(0, 0, 2.5), goal(20, 0, 2.5);
  pl.setGoal(goal, start);
  const std::vector<Trunk> trunk{{3.0, 0.9, 0.2}};
  State s;
  s.p = Vector3d(3.0, 0.0, 2.5);  // centre 0.7 m from the surface
  s.v = Vector3d(1.0, 0.0, 0.0);
  sense(pl, trunk, Vector3d(0, 0, 2.5), 0.0, P.max_range_m);
  ASSERT_EQ(pl.map().query(s.p), 2);
  const auto r = pl.step(0.0, s);
  ASSERT_EQ(r.outcome, Outcome::Plan) << r.detail;
  const auto &ref = pl.reference();
  EXPECT_EQ(pl.map().query(ref.p.front()), 0);
  EXPECT_LE((ref.p.front() - s.p).head<2>().norm(), P.leave_keepout_m + 0.2);
  EXPECT_LT(ref.p.front()(1), s.p(1));  // away from the trunk (it is at +y)
  for (const auto &q : ref.p)
    EXPECT_EQ(pl.map().query(q), 0);
  // and without the recovery, no plan
  Params Q = P;
  Q.leave_keepout_m = 0.0;
  LocalPlanner pq(Q);
  pq.setGoal(goal, start);
  sense(pq, trunk, Vector3d(0, 0, 2.5), 0.0, Q.max_range_m);
  EXPECT_NE(pq.step(0.0, s).outcome, Outcome::Plan);
}

TEST(LocalPlanner, StopsWhenTheWayIsShut)
{
  // Flying at 4 m/s in the open, a wall wider than the local-goal search appears 3 m ahead of its keep-out edge.
  // Either a planned stop or the straight brake is right; the vehicle must stop outside the keep-out.
  Params P;
  LocalPlanner pl(P);
  const Vector3d start(0, 0, 2.5), goal(60, 0, 2.5);
  pl.setGoal(goal, start);
  State s;
  s.p = start;
  double now = 0.0;
  for (; now < 20.0; now += 0.1)
  {
    if (pl.reference().ok())
    {
      Vector3d a;
      pl.reference().eval(now, s.p, s.v, a);
    }
    if (s.v.norm() > 3.5)
      break;
    pl.step(now, s);
  }
  ASSERT_GT(s.v.norm(), 3.5);
  const double wall_x = s.p(0) + 3.0 + P.inflate_m;
  for (double y = -20; y <= 20; y += 0.05)
    for (double z = 1.0; z <= 4.5; z += 0.1)
    {
      pl.insertPoint(Vector3d(wall_x, y, z));
      pl.insertPoint(Vector3d(wall_x, y, z));
    }
  double x_max = s.p(0);
  int brakes = 0;
  for (double t_end = now + 6.0; now < t_end; now += 0.1)
  {
    Vector3d a;
    pl.reference().eval(now, s.p, s.v, a);
    x_max = std::max(x_max, s.p(0));
    const auto r = pl.step(now, s);
    if (r.outcome == Outcome::Plan || r.outcome == Outcome::Brake)
      expectSane(pl.reference(), P, r.outcome);
    if (r.outcome == Outcome::Brake)
    {
      brakes++;
      const Reference &b = pl.reference();
      for (size_t i = 1; i < b.v.size(); i++)
        EXPECT_LE((b.v[i] - b.v[i - 1]).norm() / b.dt, P.brake_acc + 1e-6);
    }
  }
  EXPECT_LT(s.v.norm(), 0.05);
  EXPECT_LT(x_max, wall_x - P.inflate_m + P.map_res_m) << brakes << " brakes";
}

// A stop built after slow planning: timed from now + lead_s it starts before it exists; with brake_on_time it starts
// when it is ready (+0.05 s), continuing the reference from there. The fake clock makes every step take 0.3 s; the
// wall is too near for any plan to stop short of it, so the planner brakes.
TEST(LocalPlanner, StopStartsWhenReady)
{
  for (bool on_time : {false, true})
  {
    Params P;
    P.brake_on_time = on_time;
    LocalPlanner pl(P);
    double k = 0.0;
    pl.setClock([&k] { const double r = k; k += 0.3; return r; });  // step start, then the stop: 0.3 s apart
    const Vector3d start(0, 0, 2.5), goal(60, 0, 2.5);
    pl.setGoal(goal, start);
    State s;
    s.p = start;
    double now = 0.0;
    for (; now < 20.0 && s.v.norm() <= 3.5; now += 0.1)
    {
      if (pl.reference().ok())
      {
        Vector3d a;
        pl.reference().eval(now, s.p, s.v, a);
      }
      pl.step(now, s);
    }
    ASSERT_GT(s.v.norm(), 3.5);
    const double wall_x = s.p(0) + 1.5 + P.inflate_m;  // too near for a planned stop at 4 m/s
    for (double y = -20; y <= 20; y += 0.05)
      for (double z = 1.0; z <= 4.5; z += 0.1)
      {
        pl.insertPoint(Vector3d(wall_x, y, z));
        pl.insertPoint(Vector3d(wall_x, y, z));
      }
    int brakes = 0;
    for (double t_end = now + 6.0; now < t_end; now += 0.1)
    {
      Vector3d a;
      pl.reference().eval(now, s.p, s.v, a);
      const Reference before = pl.reference();
      const auto r = pl.step(now, s);
      if (r.outcome != Outcome::Brake)
        continue;
      brakes++;
      const Reference &b = pl.reference();
      EXPECT_NEAR(b.t0, on_time ? now + 0.35 : now + P.lead_s, 1e-9);
      Vector3d pb, vb, ab;
      before.eval(b.t0, pb, vb, ab);
      EXPECT_LT((b.p.front() - pb).norm(), 1e-6);  // continues the reference where the stop begins
      EXPECT_LT((b.v.front() - vb).norm(), 1e-6);
    }
    EXPECT_GT(brakes, 0) << (on_time ? "on time" : "lead_s");
  }
}

TEST(LocalPlanner, GetsOutOfADeadEnd)
{
  // A U of trunks opening towards the start, straight across the line to the goal: the straight-line local goal
  // sits behind its back wall. The vehicle has to leave the pocket and go round.
  Params P;
  std::vector<Trunk> trunks;
  for (double y = -4.0; y <= 4.0 + 1e-9; y += 0.5)
    trunks.push_back({20.0, y, 0.2});            // back wall
  for (double x = 12.0; x < 20.0; x += 0.5)
  {
    trunks.push_back({x, -4.0, 0.2});            // side walls
    trunks.push_back({x, 4.0, 0.2});
  }
  int arrived = 0;
  for (int k = 0; k < 3; k++)
  {
    LocalPlanner pl(P);
    const auto f = fly(pl, trunks, Vector3d(0, 0, 2.5), Vector3d(40, 0, 2.5), 90.0);
    arrived += f.arrived;
    EXPECT_GT(f.min_clearance, P.inflate_m - 0.2) << "try " << k;
  }
  EXPECT_GE(arrived, 2) << "of 3 tries";
}

// Diagnosis benchmark, skipped unless CAV_BENCH is set: dense forests (3.5 m spacing), seeds 1-10 at 4 and 8 m/s,
// Prints arrivals and, for stalls, the planner's last outcome.
// A trunk straight ahead inside the stopping distance (2.5 m at 4 m/s; a straight stop takes 2.7 m): the straight
// stop runs into it. With brake_choose the stop veers: it cannot clear the 0.8 m keep-out at 3 m/s^2, but it stays
// out of the trunk and spends less of the stop inside the keep-out.
TEST(LocalPlanner, StopVeersRoundATrunkAhead)
{
  int straight_bad = 0;
  for (int choose = 0; choose < 2; choose++)
  {
    Params P;
    P.brake_choose = choose;
    LocalPlanner pl(P);
    pl.setGoal(Vector3d(30, 0, 2.5), Vector3d(0, 0, 2.5));
    for (double z = 1.0; z <= 4.0; z += 0.05)
      for (double th = 0; th < 2 * M_PI; th += 0.1)
        for (int k = 0; k < 2; k++)
          pl.insertPoint(Vector3d(2.5 + 0.2 * std::cos(th), 0.2 * std::sin(th), z));
    const Reference r = pl.stopReference(Vector3d(0, 0, 2.5), Vector3d(4, 0, 0), 0.0);
    int occ = 0, keep = 0;
    for (const auto &q : r.p)
      occ += pl.map().query(q) == 1, keep += pl.map().query(q) == 2;
    ASSERT_GT(r.p.size(), 10u);
    EXPECT_LT(r.v.back().norm(), 0.05) << "ends at rest";
    for (size_t i = 0; i < r.a.size(); i++)
      EXPECT_LT(r.a[i].head<2>().norm(), 1.1 * P.brake_acc) << "sample " << i;
    if (choose)
    {
      EXPECT_EQ(occ, 0) << "veering stop runs into the trunk";
      EXPECT_LT(occ + keep, straight_bad) << "veering stop no better than straight";
    }
    else
    {
      EXPECT_GT(occ, 0) << "straight stop expected to run into the trunk";
      straight_bad = occ + keep;
    }
    std::printf("STOP choose %d: %d samples in the trunk, %d in the keep-out, ends at [%.2f %.2f] m\n", choose, occ,
                keep, r.p.back().x(), r.p.back().y());
  }
}

TEST(Bench, DenseForests)
{
  if (!std::getenv("CAV_BENCH"))
    GTEST_SKIP();
  // CAV_SPACING (default 3.5 m), CAV_SEEDS (first-last, default 1-10), CAV_LAG (a lagging drone, Lag),
  // CAV_OLD (the held-out stack's behaviour: no replanning from the drone, no smaller margin, no keep-out recovery)
  const double spacing = std::getenv("CAV_SPACING") ? std::atof(std::getenv("CAV_SPACING")) : 3.5;
  unsigned s0 = 1, s1 = 10;
  if (const char *e = std::getenv("CAV_SEEDS"))
    std::sscanf(e, "%u-%u", &s0, &s1);
  Lag lag;
  if (const char *e = std::getenv("CAV_LAG"))  // "1", or "kp,kd,a_max,delay_s"
    if (std::strchr(e, ','))
      std::sscanf(e, "%lf,%lf,%lf,%lf", &lag.kp, &lag.kd, &lag.a_max, &lag.delay_s);
  const Lag *lp = std::getenv("CAV_LAG") ? &lag : nullptr;
  const bool old = std::getenv("CAV_OLD") != nullptr;
  // CAV_STEREO: sense through a stereo camera with the bench's errors (Stereo), every pixel of 160 x 120
  Stereo stereo;
  g_stereo = std::getenv("CAV_STEREO") ? &stereo : nullptr;
  int ok = 0, n = 0, near = 0;
  for (unsigned seed = s0; seed <= s1; seed++)
    for (double v : {4.0, 8.0})
    {
      Params P;
      P.max_vel = v;
      if (old)
        P.replan_track_m = 0.0, P.replan_track_mps = 0.0, P.corridor_margin_mid_m = 0.0, P.leave_keepout_m = 0.0;
      // CAV_P="name=value,...": max_tilt_rad, max_acc_ratio, inflate_m, max_vel_scale
      if (const char *e = std::getenv("CAV_P"))
      {
        std::string str(e);
        size_t pos = 0;
        while (pos < str.size())
        {
          const size_t c = str.find(',', pos), q = str.find('=', pos);
          const std::string k = str.substr(pos, q - pos);
          const double x = std::atof(str.substr(q + 1, c - q - 1).c_str());
          if (k == "max_tilt_rad") P.max_tilt_rad = x;
          else if (k == "max_acc_ratio") P.max_acc_ratio = x;
          else if (k == "slow_vel_mps") P.slow_vel_mps = x;
          else if (k == "brake_choose") P.brake_choose = x != 0.0;
          else if (k == "brake_plan_speed") P.brake_plan_speed = x != 0.0;
          else if (k == "inflate_m") P.inflate_m = x;
          else if (k == "replan_track_m") P.replan_track_m = x;
          else if (k == "replan_track_mps") P.replan_track_mps = x;
          else if (k == "leave_keepout_m") P.leave_keepout_m = x;
          else if (k == "clear_stop_sigmas") P.clear_stop_sigmas = x;
          else if (k == "backfill_m") P.backfill_m = x;
          else ADD_FAILURE() << "CAV_P: unknown " << k;
          pos = c == std::string::npos ? str.size() : c + 1;
        }
      }
      if (g_stereo)
        P.skip_pixel = 1, stereo.rng.seed(seed * 2 + unsigned(v));
      LocalPlanner pl(P);
      const auto f = fly(pl, forest(seed, spacing), Vector3d(0, 0, 2.5), Vector3d(70, 0, 2.5), 90.0, lp);
      n++;
      ok += f.arrived;
      near += f.min_clearance < 0.59;
      std::printf("BENCH seed %u at %.0f m/s: arrived %d, min centre clearance %.2f m, plans %d, brakes %d%s%s\n",
                  seed, v, int(f.arrived), f.min_clearance, f.plans, f.brakes, f.arrived ? "" : "; last ",
                  f.arrived ? "" : f.last.c_str());
      if (lp)
        std::printf("BENCH   at the closest (t %.1f s): reference %.2f m clear, drone %.2f m off it, speed %.1f m/s "
                    "(reference %.1f m/s)\n", f.t_min, f.ref_clearance_at_min, f.dev_at_min, f.speed_at_min,
                    f.ref_speed_at_min);
    }
  std::printf("BENCH spacing %.1f%s%s%s: %d of %d arrived, %d closer than 0.59 m\n", spacing, lp ? " lag" : "",
              old ? " old" : "", g_stereo ? " stereo" : "", ok, n, near);
  g_stereo = nullptr;
}

// With a lagging, overshooting drone (Lag): planning from the drone when it is off the reference keeps it clear of
// the trunks; planning from the reference alone (replan_track_m 0, the held-out stack) lets it stray into them.
TEST(LocalPlanner, LaggingDroneKeepsClearance)
{
  const char *only = std::getenv("CAV_ONLY_SEED");
  Lag lag;
  int arrived = 0, n = 0, close[2] = {0, 0};
  for (int mode = 0; mode < 2; mode++)
    for (double spacing : {5.0, 3.5})
      for (unsigned seed : {1u, 2u, 3u, 4u})
        for (double v : {4.0, 8.0})
        {
          if (only && seed != unsigned(std::atoi(only)))
            continue;
          Params P;
          P.max_vel = v;
          if (mode == 0)
            P.replan_track_m = 0.0, P.replan_track_mps = 0.0;
          LocalPlanner pl(P);
          const auto f = fly(pl, forest(seed, spacing), Vector3d(0, 0, 2.5), Vector3d(70, 0, 2.5), 90.0, &lag);
          // the bench monitor's line: 0.2 m from the 0.39 m vehicle radius
          const bool near = f.min_clearance < 0.59;
          close[mode] += near;
          if (mode == 1)
          {
            n++, arrived += f.arrived;
            EXPECT_FALSE(near) << "spacing " << spacing << " seed " << seed << " at " << v << " m/s: centre "
                               << f.min_clearance << " m from a trunk surface";
          }
          std::printf("LAG %s spacing %.1f seed %u v %.0f: arrived %d, min centre clearance %.2f m\n",
                      mode ? "from-drone" : "from-ref  ", spacing, seed, v, int(f.arrived), f.min_clearance);
        }
  std::printf("LAG closer than 0.59 m: from the reference %d, from the drone %d; arrived (from the drone) %d of %d\n",
              close[0], close[1], arrived, n);
  if (!only)
    EXPECT_GE(arrived, n - 2);
}

TEST(VoxelMap, RaysClearAPhantomButNotATrunk)
{
  coybot_avoidance::VoxelMap m;
  m.init(Vector3d(0, -5, 0), Vector3d(20, 5, 5), 0.1, 0.8, 2);
  const Vector3d cam(0.5, 0, 2.5), phantom(6.05, 0.05, 2.55), trunk(10.05, 0.05, 2.55);
  m.hit(phantom);
  m.hit(phantom);                                   // two stray returns: occupied, with its keep-out
  ASSERT_EQ(m.query(phantom), 1);
  ASSERT_EQ(m.query(phantom + Vector3d(0, 0.5, 0)), 2);
  for (int f = 0; f < 4; f++)                       // frames that see the trunk behind it, through it
  {
    m.beginFrame();
    m.frameHit(trunk);
    m.frameRay(cam, trunk);
  }
  EXPECT_EQ(m.query(phantom), 0) << "the phantom is cleared";
  EXPECT_EQ(m.query(phantom + Vector3d(0, 0.5, 0)), 0) << "and its keep-out with it";
  EXPECT_EQ(m.query(trunk), 1) << "the trunk stays";
  EXPECT_EQ(m.query(trunk - Vector3d(0.5, 0, 0)), 2) << "with its keep-out";
}

namespace
{
// Frames of a flat wall at wall_m, depth noise sigma_m, through insertDepth (W x H image, 60 deg wide; returns, and
// rays if clear, from every skip-th pixel).
// Returns the share of voxels blocked in front of the wall, 1.5 m .. wall_m - 1.5 m ahead, in the altitude slab.
double phantomShare(bool clear, double wall_m, double sigma_m, int frames, int W = 160, int H = 120,
                    double *ms_per_frame = nullptr, int skip = 2, double backfill = 0.0)
{
  Params P;
  P.clear_rays = clear;
  P.backfill_m = backfill;
  P.skip_pixel = skip;
  LocalPlanner pl(P);
  pl.setGoal(Vector3d(30, 0, 2.5), Vector3d(0, 0, 2.5));
  const double f = (W / 2.0) / std::tan(M_PI / 6);
  std::mt19937 rng(7);
  std::normal_distribution<float> n(0.0f, float(sigma_m));
  std::vector<float> img(size_t(W * H));
  coybot_avoidance::DepthView d;
  d.width = W, d.height = H, d.step = sizeof(float) * W, d.float32 = true;
  d.fx = d.fy = f, d.cx = W / 2.0, d.cy = H / 2.0;
  d.R_world_cam << 0, 0, 1, -1, 0, 0, 0, -1, 0;    // optical (x right, y down, z forward) -> world (x forward)
  d.t_world_cam = Vector3d(0, 0, 2.5);
  double busy = 0.0;
  for (int k = 0; k < frames; k++)
  {
    for (int r = 0; r < H; r++)
      for (int c = 0; c < W; c++)
      {
        const double ray_x = std::sqrt(1 + std::pow((c - d.cx) / f, 2) + std::pow((r - d.cy) / f, 2));
        img[size_t(r * W + c)] = float(wall_m) + n(rng);   // depth = z along the optical axis: flat wall
        (void)ray_x;
      }
    d.data = reinterpret_cast<const uint8_t *>(img.data());
    const auto t0 = std::chrono::steady_clock::now();
    pl.insertDepth(d);
    busy += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }
  if (ms_per_frame)
    *ms_per_frame = 1e3 * busy / frames;
  int blocked = 0, total = 0;
  for (double x = 1.5; x < wall_m - 1.5; x += 0.1)
    for (double y = -0.5; y <= 0.5; y += 0.1)
      for (double z = 2.0; z <= 3.0; z += 0.1)
      {
        total++;
        blocked += pl.map().query(Vector3d(x, y, z)) != 0;
      }
  return double(blocked) / total;
}
}  // namespace

TEST(VoxelMap, NoisyWallLeavesNoPhantomsWithClearing)
{
  const double without = phantomShare(false, 8.0, 0.5, 30), with = phantomShare(true, 8.0, 0.5, 30);
  std::printf("blocked in front of a noisy wall: %.1f %% without clearing, %.1f %% with\n", 100 * without, 100 * with);
  double ms4 = 0, ms2 = 0;
  const double share4 = phantomShare(true, 8.0, 0.5, 10, 640, 480, &ms4, 4);
  phantomShare(true, 8.0, 0.5, 10, 640, 480, &ms2, 2);
  std::printf("640 x 480 frame: %.1f ms every 4th pixel (blocked %.1f %%), %.1f ms every 2nd\n", ms4, 100 * share4, ms2);
  EXPECT_LT(share4, 0.01);
  EXPECT_GT(without, 0.05) << "the test must produce phantoms when nothing clears them";
  EXPECT_LT(with, 0.01);
  const double filled = phantomShare(true, 8.0, 0.5, 30, 160, 120, nullptr, 2, 0.3);
  std::printf("with back-fill 0.3 m: %.1f %%\n", 100 * filled);
  EXPECT_LT(filled, 0.01) << "back-fill marks behind returns, never in front";
}

TEST(VoxelMap, BackfillMarksTheUnseenSideUntilSeen)
{
  coybot_avoidance::VoxelMap m;
  m.init(Vector3d(0, -5, 0), Vector3d(25, 5, 5), 0.1, 0.8, 2);
  const Vector3d cam(0.5, 0.05, 2.55), face(10.05, 0.05, 2.55), u(1, 0, 0);
  const Vector3d beside(10.25, 0.65, 2.55);           // a voxel behind the face line, but in the open beside it
  for (int f = 0; f < 3; f++)                          // the near face seen from the west, filled 0.3 m behind
  {
    m.beginFrame();
    m.frameHit(face);
    m.frameRay(cam, face);
    m.frameRay(cam, cam + 1.1 * (beside - cam));       // another ray of the same frame passes through `beside`
    for (double s = 0.1; s <= 0.3 + 1e-9; s += 0.1)
    {
      m.frameFill(face + s * u);
      m.frameFill(beside);                             // seen free this frame: must not be filled
    }
  }
  EXPECT_EQ(m.query(face + 0.3 * u), 1) << "the hidden side is occupied";
  EXPECT_EQ(m.query(face + 1.0 * u), 2) << "with its keep-out on the far side";
  EXPECT_NE(m.query(beside), 1) << "a voxel a ray of the same frame saw free is not filled";
  const Vector3d far_cam(20.5, 0.05, 2.55), back(10.05, 0.05, 2.55);  // a thin trunk: its back is the same voxel
  for (int f = 0; f < 8; f++)                          // seen from the east, the filled voxels are cleared
  {
    m.beginFrame();
    m.frameHit(back);
    m.frameRay(far_cam, back);
  }
  EXPECT_NE(m.query(face + 0.3 * u), 1) << "a view of the far side clears the fill";
  EXPECT_EQ(m.query(face), 1) << "the trunk itself stays";
}

// Round T11P dense_302: the first plan, made before any depth frame, ran through a trunk 5.9 m ahead.
TEST(LocalPlanner, FirstPlanWaitsForDepth)
{
  const std::vector<Trunk> trunks{{5.9, 0.0, 0.21}};
  const Vector3d start(0, 0, 2.5), goal(40, 0, 2.5);
  const auto through = [&](const LocalPlanner &pl) {   // smallest centre distance from the plan to the trunk
    double m = 1e9;
    for (const auto &p : pl.reference().p)
      m = std::min(m, std::hypot(p(0) - trunks[0].x, p(1) - trunks[0].y) - trunks[0].r);
    return m;
  };
  State s;
  s.p = start;
  Params P;
  {
    LocalPlanner pl(P);                                  // as before: plans at once, blind
    pl.setGoal(goal, start);
    ASSERT_EQ(pl.step(0.0, s).outcome, Outcome::Plan);
    EXPECT_LT(through(pl), 0.39) << "the test must show the blind plan hitting the trunk";
  }
  P.first_plan_frames = 3;
  LocalPlanner pl(P);
  pl.setGoal(goal, start);
  Stereo S;
  S.sigma_d = 0.0;                                       // perfect depth
  for (int k = 0; k < 3; k++)
  {
    EXPECT_EQ(pl.step(0.05 * k, s).outcome, Outcome::Idle) << "no plan after " << k << " frames";
    pl.setGoal(goal, start);                             // a repeated goal does not restart the count
    senseStereo(pl, trunks, start, 0.0, S);
  }
  const auto r = pl.step(0.2, s);
  ASSERT_EQ(r.outcome, Outcome::Plan) << r.detail;
  EXPECT_GT(through(pl), 0.39) << "the first plan keeps the vehicle off the trunk";
}

// A drone still at rest behind a blind plan that accelerates straight at a wall (round T11P dense_302): with no plan
// passing, the stopping distance at the drone's speed (0.5 m) keeps the plan; at the plan's speed before the wall
// (about 3.6 m/s, 3.7 m) it brakes. A wall farther than that is kept either way. Planning is switched off in the
// replay (zero search time) so only the stop rule is tested.
TEST(LocalPlanner, BrakesAtThePlanSpeedAhead)
{
  const Vector3d start(0, 0, 2.5), goal(40, 0, 2.5);
  State s;
  s.p = start;
  for (double wall_x : {4.0, 14.0})
    for (bool on : {false, true})
    {
      Params P;
      LocalPlanner a(P);
      a.setGoal(goal, start);
      ASSERT_EQ(a.step(0.0, s).outcome, Outcome::Plan);
      for (double y = -20; y <= 20; y += 0.05)
        for (double z = 1.0; z <= 4.5; z += 0.1)
        {
          a.insertPoint(Vector3d(wall_x, y, z));
          a.insertPoint(Vector3d(wall_x, y, z));
        }
      std::stringstream ss;
      a.save(ss, 0.6, s);
      P.rrt_timeout_s = 0.0, P.rrt_retry_timeout_s = 0.0, P.escape_timeout_s = 0.0;
      P.brake_plan_speed = on;
      LocalPlanner b(P);
      double now = 0.0;
      State o;
      ASSERT_TRUE(b.load(ss, now, o));
      const auto r = b.step(now, o);
      const Outcome want = on && wall_x < 10.0 ? Outcome::Brake : Outcome::Keep;
      EXPECT_EQ(r.outcome, want) << "wall at " << wall_x << " m, brake_plan_speed " << on << ": " << to_string(r.outcome)
                                 << " " << r.detail;
    }
}

// A wall of trunks across the way with two gaps: one straight ahead, open by only 0.2 m beyond the keep-out, and one
// 3 m to the side, open by 1.2 m. The route search alone threads the narrow one (here its plans still passed, 5 of 6;
// in the replays of stuck snapshots such plans mostly met the map); with route_room_m it takes the wide one.
TEST(LocalPlanner, RouteWithRoomTakesTheWideGap)
{
  const double r = 0.2;
  std::vector<double> ys{-1.1, 1.1, 1.4};
  for (double y = -2.9; y >= -12.0; y -= 1.8)
    ys.push_back(y);
  for (double y = 4.6; y <= 12.0; y += 1.8)
    ys.push_back(y);
  const Vector3d start(0, 0, 2.5), goal(20, 0, 2.5);
  int plans[2] = {0, 0}, wide[2] = {0, 0};
  const int tries = 6;
  for (int on = 0; on < 2; on++)
    for (int k = 0; k < tries; k++)
    {
      Params P;
      P.max_tilt_rad = 0.3, P.max_acc_ratio = 1.15;
      P.route_room_m = on ? 0.15 : 0.0;
      LocalPlanner pl(P);
      pl.setGoal(goal, start);
      for (double y : ys)
        for (double z = 1.0; z <= 4.5; z += 0.05)
          for (int a = 0; a < 24; a++)
          {
            const Vector3d q(8.0 + r * std::cos(a * M_PI / 12), y + r * std::sin(a * M_PI / 12), z);
            pl.insertPoint(q), pl.insertPoint(q);
          }
      State s;
      s.p = start;
      const auto res = pl.step(0.0, s);
      if (res.outcome != Outcome::Plan)
        continue;
      plans[on]++;
      for (const auto &p : pl.reference().p)
        ASSERT_EQ(pl.map().query(p), 0) << "a passed plan stays out of the keep-out";
      Vector3d at8 = pl.reference().p.back();
      for (const auto &p : pl.reference().p)
        if (p(0) >= 8.0)
        {
          at8 = p;
          break;
        }
      wide[on] += std::abs(at8(1) - 3.0) < 0.7;
    }
  std::printf("WIDE GAP plans without / with route_room_m: %d / %d of %d; through the wide gap %d / %d\n", plans[0],
              plans[1], tries, wide[0], wide[1]);
  EXPECT_GE(plans[1], tries - 1);
  EXPECT_GE(wide[1], plans[1] - 1);
  EXPECT_GE(plans[1], plans[0]);
}
