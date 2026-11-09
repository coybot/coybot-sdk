// Copyright 2026 Coybot AI, Inc.
// SPDX-License-Identifier: Apache-2.0
//
// Map-free local planner for multirotors: plans from a depth camera alone, no prior map.
//
// Each step():
//   start     = the current reference at now + lead_s (stitched), or the odometry for the first plan and
//               whenever the drone is off the reference by more than replan_track_m / replan_track_mps;
//   local goal = horizon_m along the straight line to the goal, moved to the nearest point with goal_margin_m of
//               free space around it if needed; when that fails after escape_after_s without a plan, horizon_m
//               along a route to the goal searched across the whole map;
//   route     = OMPL InformedRRT* in a box around start and local goal (GCOPTER's sfc_gen::planPath). OMPL
//               reports a partial route as solved; a route that stops short of the local goal is searched
//               again for longer, and then the local goal moves to its end (if roomy) or there is no plan;
//   corridor  = FIRI convex polytopes along the route (sfc_gen::convexCover + shortCut), each face moved
//               inward by corridor_margin_m (FIRI keeps voxel centres out; the check rejects whole voxels);
//   trajectory = GCOPTER_PolytopeSFC, ending at rest at the local goal, within speed, tilt, body-rate and thrust;
//   check     = sampled every check_dt_s against the grown map, rejected if it meets it, is not finite, is shorter
//               than min_plan_s or exceeds the speed cap by 10 %; on failure retried once with the unshrunk
//               corridor.
// No valid plan: keep the current reference while it is clear; if it meets the map nearer than the stopping
// distance v^2 / (2 brake_acc) + v brake_latency_s + brake_margin_m, replace it with a straight stop at brake_acc.
// The stop is timed from now + lead_s, or with brake_on_time from when it is ready (see Params).
//
// Map: voxels of map_res_m with log-odds occupancy (VoxelMap): depth returns mark voxels, rays through them clear
// them, so noisy returns do not stay as phantom obstacles. An occupied voxel blocks a sphere of inflate_m around it.
// The map covers a box around start and goal, fixed when the goal is set; outside it counts as blocked.
//
// Units: m, s, rad, kg, N; positions in one world frame (ENU in the ROS node), z up.
#pragma once

#include <Eigen/Eigen>
#include <cmath>
#include <cstdint>
#include <iosfwd>
#include <functional>
#include <string>
#include <vector>

namespace coybot_avoidance
{

struct Params
{
  double max_vel = 4.0;           // m/s, speed cap
  double slow_vel_mps = 0.0;      // when no plan passes at max_vel, try once more capped at this (0 = off)
  double horizon_m = 12.0;        // local goal distance
  double lead_s = 0.15;           // a new plan starts this far ahead on the current reference
  // The drone is not always where the reference says (an autopilot lags and overshoots): when it is more than
  // replan_track_m (horizontal) or replan_track_mps away from the reference now, the next plan starts from the
  // odometry instead (position lead_s ahead at its velocity, zero acceleration). 0 = always from the reference.
  double replan_track_m = 0.3;
  double replan_track_mps = 1.0;
  double map_res_m = 0.1;
  double inflate_m = 0.8;         // keep-out from any seen surface (vehicle radius included)
  int hit_count = 2;              // returns before an unknown voxel counts as occupied
  bool clear_rays = true;         // each return also clears the voxels its ray passes through
  // Clearing rays stop clear_stop_sigmas depth errors short of their return, the error of a stereo camera at depth z
  // being depth_sigma_per_m2 z^2 (sigma_disparity / (f B); 0.32 px / 32.4 m px = 0.0099 1/m for an OAK-D Lite). Without
  // it a trunk measured too far away clears the voxels where it really is. 0 = clear up to the return.
  double clear_stop_sigmas = 0.0;
  double depth_sigma_per_m2 = 0.0099;
  // A camera sees only the near face of a trunk: the far side counts as free until another view shows it. After the
  // clearing rays, each return also hits the voxels up to backfill_m behind it along its ray, except voxels any ray of
  // this frame passed through (those were just seen free). A later view of the far side clears what is not there.
  // 0 = off.
  double backfill_m = 0.0;
  // Depth is ignored until the first goal arrives, so a plan made at once is made on an empty map (unknown counts as
  // free): round T11P dense_302 flew its first plan, made 58 ms after the goal, into a trunk 5.9 m ahead. The first
  // plan waits for this many depth frames inserted after the first goal. 0 = plan at once.
  int first_plan_frames = 0;
  double max_range_m = 15.0;      // depth beyond this is ignored
  int skip_pixel = 4;             // use every n-th depth pixel in each direction (returns and clearing rays)
  double slab_m = 1.0;            // plans stay within +- slab_m of the goal altitude
  double rrt_timeout_s = 0.02;
  double rrt_retry_timeout_s = 0.1;  // second route search when the first does not reach the local goal
  bool partial_route_goal = true;    // if neither does, aim for the end of the partial route (if roomy)
  // The route search can thread gaps only just wider than the keep-out, where no corridor with a margin fits and every
  // trajectory meets the map (replays of the stuck snapshots: plans on a corridor face, within half a voxel of the
  // keep-out). With route_room_m > 0 the first search also needs this much more room around each route point
  // (sideways and up/down, not within 0.5 m of start and local goal); if it finds nothing, the searches run as before.
  double route_room_m = 0.0;
  // Escape from dead ends: after escape_after_s without a new plan, when the usual plan fails, try once more with a
  // local goal along a route to the goal itself searched across the whole map (escape_timeout_s); that route is
  // reused for escape_hold_s while it stays clear.
  double escape_after_s = 1.0;
  double escape_timeout_s = 0.3;
  double escape_hold_s = 8.0;
  double check_dt_s = 0.02;
  double min_plan_s = 0.3;        // shorter plans are rejected (degenerate near the goal)
  double goal_margin_m = 0.3;     // free space required around a local goal
  double corridor_margin_m = 0.15; // corridor faces moved inward by this before GCOPTER (0 = off); retried
                                  // without it if that fails
  double corridor_margin_mid_m = 0.08;  // tried between corridor_margin_m and none (0 = skip)
  double leave_keepout_m = 0.4;   // start inside the keep-out: plan from the nearest free point this close (0 = off)
  double final_approach_m = 1.5;  // no replanning this close to the goal when the reference already ends there
  double arrive_m = 0.3;
  double brake_acc = 3.0;         // m/s^2
  double brake_latency_s = 0.3;
  double brake_margin_m = 0.5;
  // Stopping: a straight stop along the velocity can run into the trunk a curving reference was going round. With
  // brake_choose, the stop is also tried along the kept reference and on arcs veering +-35 and +-60 deg (total
  // acceleration still brake_acc), and the one meeting the map least is flown.
  bool brake_choose = false;
  // A stop is only built after plan() and the escape search have failed, which can take longer than lead_s; timed
  // from now + lead_s it then reaches the vehicle after it should have begun, and the vehicle joins it part-way
  // (round T7: 20 of 83 ArduCopter stops, p95 0.24 s late). With brake_on_time it starts no earlier than when it is
  // ready plus 0.05 s, from where the reference is then.
  bool brake_on_time = false;
  // The stopping distance uses the drone's speed. With brake_plan_speed it uses the faster of that and the kept
  // reference's top speed before it meets the map, so a drone lagging its reference (ArduCopter, about 0.6 s at the
  // start) stops while slow instead of only once it has caught up with a reference already known to be blocked
  // (round T11P dense_302: a late swerve came at 3.4 m/s and could not be followed).
  bool brake_plan_speed = false;
  // GCOPTER vehicle model and weights (x500-class, 2.0 kg, no drag)
  double max_tilt_rad = 0.40;
  double max_acc_ratio = 0.0;    // reject plans whose horizontal acceleration exceeds this x g tan(max_tilt) (0 = off)
  double max_bodyrate = 2.1;      // rad/s
  double mass_kg = 2.0;
  double thrust_min_n = 5.0;
  double thrust_max_n = 40.0;
  double weight_t = 20.0;
  std::vector<double> chi{1e4, 1e4, 1e4, 1e4, 1e5};
  double smoothing_eps = 1e-2;
  int integral_intervs = 16;
  // FIRI is given the grown region's boundary on every firi_z_step-th 0.1 m layer. With 2 (as before) its corridors
  // can lean into the keep-out between those layers: replays of the stuck snapshots found plans inside their own
  // corridor meeting the map there. 1 gives it every layer (about twice the points).
  int firi_z_step = 2;
  double piece_m = 0.0;            // GCOPTER piece length: 0 = one piece per polytope (as upstream's example)
  double rel_cost_tol = 1e-5;
  double map_margin_xy_m = 15.0;  // map extent beyond the start-goal box
  double map_top_m = 2.5;         // map extends from z = 0 to goal altitude + this
};

// Occupancy grid with clearing and growth. Each voxel holds a log-odds occupancy (OctoMap's model): a depth return
// adds l_hit, a ray passing through adds l_miss, clamped to [l_min, l_max]; a voxel is occupied when its log-odds
// exceeds (hit_count - 0.5) l_hit, i.e. hit_count returns from an unknown start. Each voxel also counts the
// occupied voxels within inflate_m; query(): 0 free or unknown, 1 occupied, 2 within inflate_m of an occupied voxel.
// Voxels freed by clearing take their keep-out with them.
struct LogOdds
{
  double hit = 0.85, miss = -0.4, min = -2.0, max = 3.5;  // OctoMap defaults: P 0.7 / 0.4, clamp 0.12 / 0.97
};

class VoxelMap
{
public:
  bool ready() const { return !lo_.empty(); }
  void init(const Eigen::Vector3d &lo, const Eigen::Vector3d &hi, double res, double inflate, int hit_count,
            const LogOdds &l = LogOdds());
  // One return at p (no clearing).
  void hit(const Eigen::Vector3d &p);
  // A depth frame: hits first (each voxel once per frame), then rays clear the voxels they pass through, except
  // the end voxel and any voxel hit in this frame.
  void beginFrame();
  void frameHit(const Eigen::Vector3d &p);
  void frameRay(const Eigen::Vector3d &from, const Eigen::Vector3d &to);
  // A hit on a voxel this frame has not touched (neither hit nor cleared); call after the frame's rays.
  void frameFill(const Eigen::Vector3d &p);
  // 0 = free (sfc_gen::planPath's convention); outside the map counts as blocked.
  int query(const Eigen::Vector3d &p) const;
  // Occupied voxels within inflate_m of p (a proximity measure); 65535 when p is occupied or outside the map.
  int crowd(const Eigen::Vector3d &p) const;
  // Boundary voxels of the grown region inside a box (the points FIRI keeps corridors away from), every z_step-th z
  // layer from the box's bottom.
  void surface(const Eigen::Vector3d &lo, const Eigen::Vector3d &hi, std::vector<Eigen::Vector3d> &pts,
               int z_step = 2) const;
  const Eigen::Vector3d &origin() const { return o_; }
  // Binary snapshot of the grid (for offline replay of a planning problem).
  void save(std::ostream &os) const;
  bool load(std::istream &is);
  Eigen::Vector3d extent() const { return n_.cast<double>() * res_; }
  double resolution() const { return res_; }

private:
  bool in(const Eigen::Vector3i &id) const { return (id.array() >= 0).all() && (id.array() < n_.array()).all(); }
  size_t at(const Eigen::Vector3i &id) const
  {
    return size_t(id(0)) + size_t(n_(0)) * (size_t(id(1)) + size_t(n_(1)) * size_t(id(2)));
  }
  Eigen::Vector3i idx(const Eigen::Vector3d &p) const { return ((p - o_) / res_).array().floor().cast<int>(); }
  Eigen::Vector3d centre(const Eigen::Vector3i &id) const
  {
    return o_ + (id.cast<double>().array() + 0.5).matrix() * res_;
  }
  void update(const Eigen::Vector3i &id, int dq);   // add dq (quantised log-odds) and keep the growth counts
  bool occupied(size_t a) const { return lo_[a] > occ_q_; }
  Eigen::Vector3d o_ = Eigen::Vector3d::Zero();
  double res_ = 0.1;
  Eigen::Vector3i n_ = Eigen::Vector3i::Zero();
  // log-odds quantised in 1/16 (int8: -8 .. 7.9), growth counts, last frame that touched the voxel
  std::vector<int8_t> lo_;
  std::vector<uint16_t> grow_;
  std::vector<uint8_t> seen_;
  uint8_t frame_ = 0;
  int hit_q_ = 14, miss_q_ = -6, min_q_ = -32, max_q_ = 56, occ_q_ = 20;
  std::vector<Eigen::Vector3i> ball_;
};

// A reference sampled every dt from t0: position, velocity, acceleration, clamped at the ends (at rest after).
struct Reference
{
  double t0 = 0.0, dt = 0.01;
  std::vector<Eigen::Vector3d> p, v, a;
  bool ok() const { return !p.empty(); }
  double duration() const { return p.size() > 1 ? dt * double(p.size() - 1) : 0.0; }
  void eval(double t, Eigen::Vector3d &pp, Eigen::Vector3d &vv, Eigen::Vector3d &aa) const;
};

// One depth image in the planner's world frame. Depth is 32FC1 in m, or 16UC1 in mm.
struct DepthView
{
  const uint8_t *data = nullptr;
  int width = 0, height = 0;
  size_t step = 0;                // bytes per row
  bool float32 = true;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  Eigen::Matrix3d R_world_cam = Eigen::Matrix3d::Identity();   // camera optical frame (z forward) to world
  Eigen::Vector3d t_world_cam = Eigen::Vector3d::Zero();
};

struct State
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero();
};

enum class Outcome
{
  Idle,       // no goal, or no map yet
  Plan,       // a new reference: publish it
  Keep,       // no new plan, the current reference is still clear (or this is the final approach)
  Brake,      // a straight stop replaced the reference: publish it
  Stuck,      // no new plan, nothing to keep, already braking or at rest
  Arrived,    // at the goal; nothing more until a new goal
};
const char *to_string(Outcome o);

// What one planning attempt produced, for offline diagnosis (filled only when LocalPlanner::debug is set).
struct PlanDebug
{
  Eigen::Vector3d start = Eigen::Vector3d::Zero(), local_goal = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> route, escape;    // escape: the route to the goal, when escaping
  std::vector<Eigen::MatrixX4d> corridor;          // as FIRI built it (before any margin)
  bool stats = true;                               // compute the two counts below (slow; off when timing)
  int firi_points = 0, firi_points_inside = 0;     // points FIRI was given, and how many its corridor contains
  double route_blocked_m = 0.0;                    // length of the route (as straight segments) in the grown map
  struct Attempt
  {
    double margin = 0.0;
    std::string why;                               // empty when it passed
    Reference ref;
    int bad_sample = -1;                           // index into ref.p where it met the map, if it did
    std::vector<Eigen::MatrixX4d> corridor;          // the polytopes this attempt was given (after its margin)
  };
  std::vector<Attempt> attempts;
};

struct StepResult
{
  Outcome outcome = Outcome::Idle;
  std::string detail;             // why no plan, when there is none
};

class LocalPlanner
{
public:
  explicit LocalPlanner(const Params &p);
  // Sets the goal; the first goal also sizes the map around start and goal.
  void setGoal(const Eigen::Vector3d &goal, const Eigen::Vector3d &start);
  bool hasGoal() const { return have_goal_; }
  bool arrived() const { return done_; }
  const Eigen::Vector3d &goal() const { return goal_; }
  // Adds one depth image (pixels outside 0.2 m .. max_range_m, or outside the altitude slab, are ignored).
  void insertDepth(const DepthView &d);
  // Adds one world point (for other sensors and tests).
  void insertPoint(const Eigen::Vector3d &p) { map_.hit(p); }
  // One planning cycle at time now (the clock the reference is timed in). odom is the latest estimate.
  StepResult step(double now, const State &odom);
  // The reference to follow (valid after a Plan or Brake outcome).
  const Reference &reference() const { return cur_; }
  // The stop flown when the way ahead is blocked and no plan passes, from p at velocity v, timed from ts.
  Reference stopReference(const Eigen::Vector3d &p, const Eigen::Vector3d &v, double ts) const;
  const VoxelMap &map() const { return map_; }
  // Snapshot of the planning problem at time now (map, goal, reference, odometry) and its replay: plan once from
  // the snapshot's start state without changing anything, filling dbg.
  void save(std::ostream &os, double now, const State &odom) const;
  bool load(std::istream &is, double &now, State &odom);
  // stuck: as if no plan had passed for longer than escape_after_s (so the escape search runs). With no reference
  // (a snapshot taken before the first plan) it plans from odom at rest.
  bool replan(double now, const State &odom, Reference &out, std::string &why, PlanDebug &dbg, bool stuck);
  const Params &params() const { return P_; }
  // Seconds on a steady clock, for timing a stop from when it is ready (brake_on_time); replaceable for tests.
  void setClock(std::function<double()> c) { clock_ = std::move(c); }

private:
  bool roomy(const Eigen::Vector3d &q) const;
  bool plan(const Eigen::Vector3d &p, const Eigen::Vector3d &v, const Eigen::Vector3d &a, double ts, Reference &out,
            std::string &why, bool escape);
  bool trajectory(const std::vector<Eigen::MatrixX4d> &hpolys, const Eigen::Matrix3d &ini,
                  const Eigen::Matrix3d &fin, double ts, Reference &out, std::string &why) const;
  bool optimise(const std::vector<Eigen::MatrixX4d> &hpolys, const Eigen::Matrix3d &ini, const Eigen::Matrix3d &fin,
                double ts, Reference &out, std::string &why) const;
  // Path length from time t along r to where it meets the map (INFINITY: never); vmax: its top speed until then.
  double blockedAhead(const Reference &r, double t, double *vmax = nullptr) const;
  bool record(bool ok, double margin, const std::vector<Eigen::MatrixX4d> &polys, const Reference &r,
              const std::string &why) const;

  Params P_;
  std::function<double()> clock_;
  PlanDebug *dbg_ = nullptr;
  mutable double vcap_ = 0.0;                  // speed cap of the current attempt (max_vel or slow_vel_mps)
  double last_ok_t_ = -INFINITY;               // last time a plan passed (or the first step)
  std::vector<Eigen::Vector3d> escape_;         // route to the goal, while escaping
  double escape_t_ = -INFINITY;
  bool escapeGoal(const Eigen::Vector3d &p, const Eigen::Vector3d &ps, double ts, Eigen::Vector3d &lg);
  VoxelMap map_;
  Reference cur_;
  Eigen::Vector3d goal_ = Eigen::Vector3d::Zero();
  bool have_goal_ = false, done_ = false, braking_ = false;
  int frames_since_goal_ = 0;   // depth frames inserted since the first goal (saturates)
};

}  // namespace coybot_avoidance
