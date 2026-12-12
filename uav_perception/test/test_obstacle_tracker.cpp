// The tracker: a box walking through space the map has seen free is found moving and its
// points flagged; static objects are not, also when the drone circles them and sees other
// faces; walls are never tracked; lost tracks are dropped.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "uav_nav_core/occupancy_map.hpp"
#include "uav_perception/obstacle_tracker.hpp"

using uav_perception::ObstacleTracker;
using uav_perception::TrackerOptions;

namespace
{

// The faces of an axis-aligned box that a sensor at `eye` sees (points every 5 cm).
void visibleFaces(
  const Eigen::Vector3d & centre, const Eigen::Vector3d & size, const Eigen::Vector3d & eye,
  std::vector<Eigen::Vector3d> & out)
{
  const Eigen::Vector3d h = 0.5 * size;
  for (int axis = 0; axis < 2; ++axis) {
    for (int sign : {-1, 1}) {
      const double face = centre[axis] + sign * h[axis];
      if ((eye[axis] - face) * sign <= 0) {continue;}  // facing away
      const int u = 1 - axis;
      for (double a = -h[u]; a <= h[u] + 1e-9; a += 0.05) {
        for (double z = -h.z(); z <= h.z() + 1e-9; z += 0.05) {
          Eigen::Vector3d p = centre;
          p[axis] = face;
          p[u] += a;
          p.z() += z;
          out.push_back(p);
        }
      }
    }
  }
}

// A map of an empty field the drone has scanned from `eye`: everything around is seen free.
std::shared_ptr<const uav_nav_core::OccupancySnapshot> emptyFieldMap(const Eigen::Vector3d & eye)
{
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> far;
  for (int i = 0; i < 1500; ++i) {
    const double az = 2.0 * M_PI * i / 1500.0;
    for (double el = -0.6; el <= 0.1; el += 0.025) {
      far.push_back(eye + 25.0 * Eigen::Vector3d(std::cos(az) * std::cos(el), std::sin(az) * std::cos(el), std::sin(el)));
    }
  }
  map.insert(far, eye);
  return map.snapshot();
}

}  // namespace

TEST(ObstacleTracker, WalkingBoxIsMovingAndItsPointsFlagged)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const Eigen::Vector3d size(0.5, 0.5, 1.6);
  std::vector<uint8_t> flags;
  std::vector<Eigen::Vector3d> pts;
  double worst = 0.0;
  // From y = -3 to +3 in front of the sensor: the faces in view change halfway.
  for (int k = 0; k < 60; ++k) {
    const double t = 0.1 * k;
    const Eigen::Vector3d person(6.0, -3.0 + 1.0 * t, 1.1);  // 1 m/s along y
    pts.clear();
    visibleFaces(person, size, eye, pts);
    flags = tracker.update(t, pts, eye, map);
    // Once it has settled, the velocity stays close while the faces in view change.
    if (k >= 10 && !tracker.tracks().empty()) {
      worst = std::max(worst, (tracker.tracks()[0].velocity - Eigen::Vector3d(0.0, 1.0, 0.0)).norm());
    }
  }
  EXPECT_LT(worst, 0.3);
  const auto moving = tracker.moving();
  ASSERT_EQ(moving.size(), 1u);
  EXPECT_NEAR(moving[0].velocity.y(), 1.0, 0.15);
  EXPECT_NEAR(moving[0].velocity.x(), 0.0, 0.15);
  EXPECT_NEAR(moving[0].centre.y(), -3.0 + 5.9, 0.1);
  EXPECT_NEAR(moving[0].centre.x(), 6.0, 0.1);
  EXPECT_NEAR(moving[0].size.x(), 0.5, 0.06);
  size_t flagged = 0;
  for (const auto f : flags) {flagged += f;}
  EXPECT_EQ(flagged, pts.size());
  // Its trail reaches back about trail_time.
  const auto trail = moving[0].trailBox();
  EXPECT_LT(trail.min().y(), -3.0 + 5.9 - 1.5);
}

TEST(ObstacleTracker, StaticObjectsSeenFromAroundAreNotMoving)
{
  // A crate and a pillar, seen while the drone circles them: the visible faces change, so the
  // centroids slide, but nothing stands in space seen free.
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  ObstacleTracker tracker;
  const Eigen::Vector3d crate(5.0, 0.0, 1.0), crate_size(1.5, 1.5, 1.5);
  const Eigen::Vector3d pillar(-4.0, 3.0, 2.5), pillar_size(0.6, 0.6, 5.0);
  TrackerOptions o;
  for (int k = 0; k < 80; ++k) {
    const double t = 0.1 * k;
    const double a = 0.08 * k;
    const Eigen::Vector3d eye(8.0 * std::cos(a), 8.0 * std::sin(a), 2.0);
    std::vector<Eigen::Vector3d> pts;
    visibleFaces(crate, crate_size, eye, pts);
    visibleFaces(pillar, pillar_size, eye, pts);
    tracker.update(t, pts, eye, map.snapshot());
    map.insert(pts, eye);  // the map server maps the static scan
  }
  EXPECT_TRUE(tracker.moving().empty());
  EXPECT_GE(tracker.tracks().size(), 1u);  // they are tracked, just not moving
}

TEST(ObstacleTracker, WallsAreNotTrackedAndLostTracksAreDropped)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  std::vector<Eigen::Vector3d> wall;
  visibleFaces({5.0, 0.0, 2.5}, {0.3, 10.0, 5.0}, eye, wall);
  for (int k = 0; k < 5; ++k) {tracker.update(0.1 * k, wall, eye, map);}
  EXPECT_TRUE(tracker.tracks().empty());
  ASSERT_FALSE(tracker.clusters().empty());
  EXPECT_FALSE(tracker.clusters()[0].trackable);

  std::vector<Eigen::Vector3d> box;
  visibleFaces({3.0, 3.0, 1.0}, {0.5, 0.5, 1.0}, eye, box);
  tracker.update(1.0, box, eye, map);
  EXPECT_EQ(tracker.tracks().size(), 1u);
  tracker.update(1.5, {}, eye, map);
  EXPECT_EQ(tracker.tracks().size(), 1u);
  tracker.update(2.1, {}, eye, map);  // max_missed_time 1 s
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST(ObstacleTracker, MovingTracksCoastOutOfView)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  for (int k = 0; k < 20; ++k) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + 0.1 * k, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(0.1 * k, pts, eye, map);
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  // Out of view for 1.5 s: still there, where it should be by now.
  for (int k = 20; k < 35; ++k) {tracker.update(0.1 * k, {}, eye, map);}
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_NEAR(tracker.moving()[0].predicted(3.4).y(), -3.0 + 3.4, 0.25);
  // Gone after coast_time.
  tracker.update(4.5, {}, eye, map);
  EXPECT_TRUE(tracker.moving().empty());
}

TEST(ObstacleTracker, PointsJustAboveAWallTopAreNotInFreeSpace)
{
  // The top of a wall seen from above, its visible part sliding: the points sit in the voxel
  // just above the top, which rays grazing over the wall had seen free.
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> top, grazing;
  for (double x = 7.9; x <= 8.2; x += 0.05) {
    for (double y = -0.6; y <= 0.6; y += 0.05) {top.emplace_back(x, y, 3.95);}
  }
  for (double y = -2.0; y <= 2.0; y += 0.05) {
    for (double z = 4.05; z <= 4.35; z += 0.05) {grazing.emplace_back(16.0, y, z);}
  }
  const Eigen::Vector3d low(0.0, 0.0, 4.2), high(0.0, 0.0, 5.0);
  for (int i = 0; i < 3; ++i) {
    map.insert(top, high);
    map.insert(grazing, low);  // rays over the top: free above it
  }
  ObstacleTracker tracker;
  for (int k = 0; k < 40; ++k) {
    std::vector<Eigen::Vector3d> pts;
    for (const auto & p : top) {pts.push_back(p + Eigen::Vector3d(0.0, 0.05 * k, 0.12));}
    tracker.update(0.1 * k, pts, high, map.snapshot());
  }
  // The voxel above the top was seen free (what the 4-neighbour test alone would accept).
  const auto snap = map.snapshot();
  ASSERT_TRUE(snap->isSeen({40, 0, 20}) && !snap->isOccupied({40, 0, 20}));
  ASSERT_TRUE(snap->isOccupied({40, 0, 19}));
  ASSERT_FALSE(tracker.tracks().empty());
  EXPECT_TRUE(tracker.moving().empty());
}

TEST(ObstacleTracker, WithoutAMapNothingIsConfirmed)
{
  ObstacleTracker tracker;
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  for (int k = 0; k < 30; ++k) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + 0.1 * k, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(0.1 * k, pts, eye, nullptr);
  }
  EXPECT_TRUE(tracker.moving().empty());
  EXPECT_EQ(tracker.tracks().size(), 1u);
}

TEST(ObstacleTracker, WallPiecePushedOffItsFaceIsNotMoving)
{
  // A 1.2 m wide piece of wall is mapped; later scans show its visible part sliding sideways
  // (the drone moves) and, from pose jitter, a voxel in front of its face, in seen free space.
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  std::vector<Eigen::Vector3d> wall;
  for (double y = -0.6; y <= 0.6; y += 0.05) {
    for (double z = 1.0; z <= 3.0; z += 0.05) {wall.emplace_back(8.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(wall, eye);}
  ObstacleTracker tracker;
  for (int k = 0; k < 40; ++k) {
    std::vector<Eigen::Vector3d> pts;
    const double shift = 0.05 * k;  // the visible part slides at 0.5 m/s
    for (const auto & p : wall) {
      pts.push_back(p + Eigen::Vector3d(-0.15, shift, 0.0));
    }
    tracker.update(0.1 * k, pts, eye, map.snapshot());
  }
  ASSERT_FALSE(tracker.tracks().empty());
  EXPECT_TRUE(tracker.moving().empty());
}

TEST(ObstacleTracker, TrackBornOnAnEmptyMapIsStillConfirmed)
{
  // The map is reset at takeoff: a person already walking is first tracked on an empty map,
  // and must be recognised once the map has seen the space it walks into.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto empty = std::make_shared<const uav_nav_core::OccupancySnapshot>(0.2, true);
  const auto field = emptyFieldMap(eye);
  ObstacleTracker tracker;
  for (int k = 0; k < 60; ++k) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + 0.1 * k, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(0.1 * k, pts, eye, k < 10 ? empty : field);
    if (k == 20) {EXPECT_TRUE(tracker.moving().empty());}  // the field map is not 2 s old yet
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_EQ(tracker.tracks().size(), 1u);  // the same track all along
}

namespace
{

// The walking box of the first test, tracked until it is moving; returns the time reached.
double walkUntilMoving(
  ObstacleTracker & tracker, const std::shared_ptr<const uav_nav_core::OccupancySnapshot> & map,
  const Eigen::Vector3d & eye, double x, double speed)
{
  double t = 0.0;
  for (int k = 0; k < 30; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({x, -4.0 + speed * t, 0.95}, {0.5, 0.5, 1.7}, eye, pts);
    tracker.update(t, pts, eye, map);
  }
  return t;
}

}  // namespace

TEST(ObstacleTracker, PartialViewsMoveTheTrackSidewaysOnly)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = walkUntilMoving(tracker, map, eye, 6.0, 1.0);  // ends near (6, -1), going +y
  ASSERT_EQ(tracker.moving().size(), 1u);
  const Eigen::Vector3d size0 = tracker.moving()[0].size;
  const double z0 = tracker.moving()[0].centre.z();
  // Now only its top 0.3 m is in view, for 3 s (longer than coast_time). Half way it turns
  // and walks towards the sensor (-x): the track follows it, as it would not coasting.
  Eigen::Vector2d at(6.0, -4.0 + t);
  for (int k = 0; k < 30; ++k, t += 0.1) {
    at += k < 15 ? Eigen::Vector2d(0.0, 0.1) : Eigen::Vector2d(-0.1, 0.0);
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({at.x(), at.y(), 0.95}, {0.5, 0.5, 1.7}, eye, pts);
    std::vector<Eigen::Vector3d> top;
    for (const auto & p : pts) {
      if (p.z() > 1.5) {top.push_back(p);}
    }
    tracker.update(t, top, eye, map);
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  const auto tr = tracker.moving()[0];
  EXPECT_EQ(tr.partial_views, 30);
  EXPECT_LT((tr.predicted(t - 0.1).head<2>() - at).norm(), 0.35);
  EXPECT_LT(tr.velocity.x(), -0.5);  // it turned
  // Its height and size are what the full views showed.
  EXPECT_NEAR(tr.centre.z(), z0, 0.05);
  EXPECT_LT((tr.size - size0).norm(), 1e-9);
}

TEST(ObstacleTracker, SomethingSmallAboveATrackIsNotAPartialViewOfIt)
{
  const Eigen::Vector3d eye(0.0, 0.0, 3.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = walkUntilMoving(tracker, map, eye, 6.0, 1.0);
  ASSERT_EQ(tracker.moving().size(), 1u);
  const uint32_t id = tracker.moving()[0].id;
  // A small object 0.8 m over the walker's head, right above it: not the walker's top.
  std::vector<Eigen::Vector3d> pts;
  visibleFaces({6.0, -4.0 + t, 2.75}, {0.3, 0.3, 0.3}, eye, pts);
  tracker.update(t, pts, eye, map);
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_EQ(tracker.moving()[0].id, id);
  EXPECT_EQ(tracker.moving()[0].partial_views, 0);
}

// A walker confirmed moving goes out of view for 1 s and comes back having turned round:
// 1.4 m from where its track predicts it, past the 1 m gate. Returns that view.
std::vector<Eigen::Vector3d> walkHideAndTurn(
  ObstacleTracker & tracker, const std::shared_ptr<const uav_nav_core::OccupancySnapshot> & map,
  const Eigen::Vector3d & eye, const Eigen::Vector3d & size, double * t)
{
  *t = walkUntilMoving(tracker, map, eye, 6.0, 1.0);  // last seen at y = -1.1 going +y
  for (int k = 0; k < 10; ++k, *t += 0.1) {tracker.update(*t, {}, eye, map);}
  std::vector<Eigen::Vector3d> pts;
  visibleFaces({6.0, -1.4, 0.95}, size, eye, pts);  // predicted near y = 0
  return pts;
}

TEST(ObstacleTracker, AMovingTrackUnseenForAWhileIsFoundAgainPastTheGate)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  TrackerOptions o;
  o.coast_gate_growth = 0.5;  // 1 + 0.5 * 1 m/s * 1.1 s: 1.55 m
  ObstacleTracker tracker(o);
  double t = 0.0;
  const auto pts = walkHideAndTurn(tracker, map, eye, {0.5, 0.5, 1.7}, &t);
  ASSERT_EQ(tracker.moving().size(), 1u);
  const uint32_t id = tracker.moving()[0].id;
  tracker.update(t, pts, eye, map);
  ASSERT_EQ(tracker.tracks().size(), 1u);  // no new track
  EXPECT_EQ(tracker.tracks()[0].id, id);
  EXPECT_TRUE(tracker.tracks()[0].moving);
  EXPECT_DOUBLE_EQ(tracker.tracks()[0].last_time, t);
  // Without the growth it is a new track, which has to be confirmed again.
  ObstacleTracker fixed_gate;
  const auto pts2 = walkHideAndTurn(fixed_gate, map, eye, {0.5, 0.5, 1.7}, &t);
  fixed_gate.update(t, pts2, eye, map);
  EXPECT_EQ(fixed_gate.tracks().size(), 2u);
}

TEST(ObstacleTracker, PastTheGateAMovingTrackDoesNotTakeAWallOrAPost)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  TrackerOptions o;
  o.coast_gate_growth = 0.5;
  // Something much wider than the walker, where it turned.
  {
    const auto map = emptyFieldMap(eye);
    ObstacleTracker tracker(o);
    double t = 0.0;
    const auto wide = walkHideAndTurn(tracker, map, eye, {0.3, 2.0, 1.7}, &t);
    tracker.update(t, wide, eye, map);
    EXPECT_EQ(tracker.tracks().size(), 2u);
  }
  // A post of the walker's size beside its path, 1.1 m from where the track predicts it:
  // taken if it were not in the map, not when the map has it.
  const Eigen::Vector3d post_at(7.0, -0.5, 0.95);
  for (const bool mapped : {false, true}) {
    uav_nav_core::MapOptions mo;
    mo.min_z = -10.0;
    uav_nav_core::OccupancyMap m(mo);
    std::vector<Eigen::Vector3d> scan;
    for (int i = 0; i < 1500; ++i) {
      const double az = 2.0 * M_PI * i / 1500.0;
      for (double el = -0.6; el <= 0.1; el += 0.025) {
        scan.push_back(eye + 25.0 * Eigen::Vector3d(
          std::cos(az) * std::cos(el), std::sin(az) * std::cos(el), std::sin(el)));
      }
    }
    std::vector<Eigen::Vector3d> post;
    visibleFaces(post_at, {0.5, 0.5, 1.7}, eye, post);
    if (mapped) {scan.insert(scan.end(), post.begin(), post.end());}
    m.insert(scan, eye);
    const auto map = m.snapshot();
    ObstacleTracker tracker(o);
    double t = 0.0;
    walkHideAndTurn(tracker, map, eye, {0.5, 0.5, 1.7}, &t);
    ASSERT_EQ(tracker.moving().size(), 1u);
    tracker.update(t, post, eye, map);
    EXPECT_EQ(tracker.tracks().size(), mapped ? 2u : 1u) << (mapped ? "mapped" : "not mapped");
  }
}

TEST(ObstacleTracker, PeopleHiddenBelowTheViewAreKeptLonger)
{
  // Sensor 3 m up: a 1.7 m tall box closer than ~4.6 m horizontally is below its 15 deg view.
  const Eigen::Vector3d eye(0.0, 0.0, 3.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = walkUntilMoving(tracker, map, eye, 1.0, 0.5);  // ends near (1, -2.5)
  ASSERT_EQ(tracker.moving().size(), 1u);
  ASSERT_TRUE(tracker.hiddenBelowView(tracker.moving()[0], t, eye));
  // Out of view for 3.5 s (more than coast_time): still there, predicted under the sensor.
  for (int k = 0; k < 35; ++k, t += 0.1) {tracker.update(t, {}, eye, map);}
  ASSERT_EQ(tracker.moving().size(), 1u);
  // Seen from far above it would not be hidden: dropped after coast_time.
  ObstacleTracker far_tracker;
  const Eigen::Vector3d low(0.0, 0.0, 2.0);
  double t2 = walkUntilMoving(far_tracker, emptyFieldMap(low), low, 9.0, 0.5);
  ASSERT_EQ(far_tracker.moving().size(), 1u);
  EXPECT_FALSE(far_tracker.hiddenBelowView(far_tracker.moving()[0], t2, low));
  for (int k = 0; k < 35; ++k, t2 += 0.1) {far_tracker.update(t2, {}, low, map);}
  EXPECT_TRUE(far_tracker.moving().empty());
}

TEST(ObstacleTracker, UnsteadyScansDoNotVote)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = 0.0;
  for (int k = 0; k < 40; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + t, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(t, pts, eye, map, false);  // the drone turns fast all along
  }
  EXPECT_TRUE(tracker.moving().empty());
  for (int k = 0; k < 4; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + t, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(t, pts, eye, map, true);
  }
  EXPECT_EQ(tracker.moving().size(), 1u);
}

TEST(ObstacleTracker, AFailedScanTakesOneVoteAway)
{
  using uav_perception::nextVotes;
  // Pass, pass, fail, pass, pass: 3 votes (a reset on the failure would leave 2).
  int v = 0;
  for (bool pass : {true, true, false, true, true}) {v = nextVotes(v, pass, true);}
  EXPECT_EQ(v, 3);
  // A static surface that passes once in a while stays near 0.
  v = 0;
  for (int k = 0; k < 30; ++k) {v = nextVotes(v, k % 3 == 0, true);}
  EXPECT_LE(v, 1);
  EXPECT_EQ(nextVotes(0, false, true), 0);
  // Unsteady scans change nothing.
  EXPECT_EQ(nextVotes(2, false, false), 2);
  EXPECT_EQ(nextVotes(2, true, false), 2);
}

TEST(ObstacleTracker, OtherSensorsPointsInMovingObjectsAreFlagged)
{
  // A walking box found moving from the lidar; points of the depth camera's scan inside its
  // box (where it is predicted, plus the margin) are flagged, the ground and a wall are not.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = 0.0;
  for (int k = 0; k < 40; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + t, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(t, pts, eye, map);
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  const double t_cam = t + 0.05;  // between two lidar scans: where it is predicted then
  const double y = -3.0 + t_cam;
  const std::vector<Eigen::Vector3d> cam = {
    {5.8, y, 1.0}, {6.0, y + 0.2, 1.7},  // on the person
    {6.0, y + 0.4, 1.0},                 // just beside: within the 0.2 m margin
    // The ground beside it (under it is in its box: seen with its bottom at the edge of the
    // view, it reaches down to the ground), a wall, farther along.
    {7.0, y, 0.0}, {9.0, 0.0, 1.0}, {6.0, y + 1.5, 1.0}};
  const auto flags = tracker.inMovingObjects(cam, t_cam, 0.2);
  ASSERT_EQ(flags.size(), cam.size());
  EXPECT_EQ(flags[0], 1);
  EXPECT_EQ(flags[1], 1);
  EXPECT_EQ(flags[2], 1);
  EXPECT_EQ(flags[3], 0);
  EXPECT_EQ(flags[4], 0);
  EXPECT_EQ(flags[5], 0);
  // Nothing moving: nothing flagged.
  ObstacleTracker empty;
  const auto none = empty.inMovingObjects(cam, t_cam, 0.2);
  EXPECT_EQ(std::count(none.begin(), none.end(), 1), 0);
}

namespace
{

// A box moving at 1 m/s along y, `range` m in front of a sensor at z = 2, for 3 s; `under`
// adds a post below it (something standing under it). The track's floating flag at the end.
bool floatingAfterFlight(
  double range, const Eigen::Vector3d & size, double centre_z, bool under = false,
  double cut_below = -100.0)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  std::vector<Eigen::Vector3d> pts;
  for (int k = 0; k < 30; ++k) {
    const double t = 0.1 * k;
    const Eigen::Vector3d c(range, -1.5 + t, centre_z);
    pts.clear();
    visibleFaces(c, size, eye, pts);
    if (under) {
      // A post from the ground to 0.3 m under the box.
      const double top = c.z() - 0.5 * size.z() - 0.3;
      visibleFaces(Eigen::Vector3d(c.x(), c.y(), 0.5 * (0.3 + top)), {0.3, 0.3, top - 0.3}, eye, pts);
    }
    // The lidar's view cut: no points below cut_below (the lower edge up close).
    pts.erase(
      std::remove_if(pts.begin(), pts.end(), [&](const Eigen::Vector3d & p) {return p.z() < cut_below;}),
      pts.end());
    tracker.update(t, pts, eye, map);
  }
  for (const auto & tr : tracker.tracks()) {
    if (tr.floating) {return true;}
  }
  return false;
}

}  // namespace

TEST(ObstacleTracker, AnObjectFlyingWithNothingUnderItIsFloating)
{
  // A 0.6 m ball-sized box at 2.2 m, 10 m away: the view reaches the ground there, empty.
  EXPECT_TRUE(floatingAfterFlight(10.0, {0.6, 0.6, 0.6}, 2.2));
  // A person (from the ground up): not floating.
  EXPECT_FALSE(floatingAfterFlight(10.0, {0.5, 0.5, 1.6}, 1.1));
  // The same flying box with a post under it: not floating.
  EXPECT_FALSE(floatingAfterFlight(10.0, {0.6, 0.6, 0.6}, 2.2, true));
  // Too low to fly under (bottom under floating_clearance): not floating.
  EXPECT_FALSE(floatingAfterFlight(10.0, {0.6, 0.6, 0.4}, 1.0));
}

TEST(ObstacleTracker, AStrayPointUnderAFlyingObjectDoesNotGroundIt)
{
  // The ball-sized box flying at 2.2 m, 10 m away. One scan with a point under it (noise, a
  // bird) leaves it flying; floating_confirm scans in a row with something under it do not.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const Eigen::Vector3d size(0.6, 0.6, 0.6);
  auto scan = [&](int k, bool under) {
      const double t = 0.1 * k;
      const Eigen::Vector3d c(10.0, -1.5 + t, 2.2);
      std::vector<Eigen::Vector3d> pts;
      visibleFaces(c, size, eye, pts);
      if (under) {
        // A post from the ground to 0.6 m under the box (not one cluster with it).
        const double top = c.z() - 0.5 * size.z() - 0.6;
        visibleFaces(Eigen::Vector3d(c.x(), c.y(), 0.5 * (0.3 + top)), {0.3, 0.3, top - 0.3}, eye, pts);
      }
      tracker.update(t, pts, eye, map);
    };
  auto floating = [&]() {
      for (const auto & tr : tracker.tracks()) {
        if (tr.floating) {return true;}
      }
      return false;
    };
  int k = 0;
  for (; k < 20; ++k) {scan(k, false);}
  ASSERT_TRUE(floating());
  scan(k++, true);
  EXPECT_TRUE(floating());  // one scan: still flying
  for (int i = 0; i < 2; ++i) {scan(k++, false);}
  scan(k++, true);
  scan(k++, true);
  EXPECT_TRUE(floating());  // two in a row: still flying
  scan(k++, true);
  EXPECT_FALSE(floating());  // three (floating_confirm) in a row: from the ground up
}

TEST(ObstacleTracker, AnObjectOutOfViewIsPublishedFromWhereItWasLastSeen)
{
  uav_perception::Track tr;
  tr.centre = {5.0, 0.0, 2.0};
  tr.size = {0.6, 0.6, 0.6};
  tr.velocity = {0.0, 1.5, 0.3};
  tr.last_time = 10.0;
  // Seen now: its box and velocity, the 0.3 m/s vertical speed taken as 0.
  auto p = uav_perception::publishedObstacle(tr, 10.0, 0.5, 0.5);
  EXPECT_LT((p.centre - tr.centre).norm(), 1e-9);
  EXPECT_LT((p.size - tr.size).norm(), 1e-9);
  EXPECT_LT((p.velocity - Eigen::Vector3d(0.0, 1.5, 0.0)).norm(), 1e-9);
  // Unseen for 1 s: from y -0.3 (last seen) to 1.8 (predicted), grown by 0.5 * 1.5 * 1 m per
  // side horizontally; height as it was (no vertical speed).
  p = uav_perception::publishedObstacle(tr, 11.0, 0.5, 0.5);
  const Eigen::AlignedBox3d box(p.centre - 0.5 * p.size, p.centre + 0.5 * p.size);
  EXPECT_NEAR(box.min().y(), -0.3 - 0.75, 1e-9);
  EXPECT_NEAR(box.max().y(), 1.8 + 0.75, 1e-9);
  EXPECT_NEAR(box.min().x(), 4.7 - 0.75, 1e-9);
  EXPECT_NEAR(box.min().z(), 1.7, 1e-9);
  EXPECT_NEAR(box.max().z(), 2.3, 1e-9);
  // A vertical speed above the dead band is kept, and the box reaches up to where it goes.
  tr.velocity.z() = 0.8;
  p = uav_perception::publishedObstacle(tr, 11.0, 0.5, 0.5);
  EXPECT_NEAR(p.velocity.z(), 0.8, 1e-9);
  EXPECT_NEAR(p.centre.z() + 0.5 * p.size.z(), 2.3 + 0.8, 1e-9);
}

TEST(ObstacleTracker, ThePartOfAPersonAboveTheViewIsNotFloating)
{
  // 3 m away the lower edge of the view is at 2 - 3 tan(15 deg) = 1.2 m: only the top of a
  // person is seen, from there up, and it ends at the edge of the view: it cannot tell.
  const double edge = 2.0 - 2.75 * std::tan(0.2618);
  EXPECT_FALSE(floatingAfterFlight(3.0, {0.5, 0.5, 1.8}, 0.9, false, edge));
}

namespace
{

// What the lidar at `eye` sees of a box: its visible faces above the lower edge of the view
// (fov_down 15 deg below horizontal), as for a person close to the drone.
std::vector<Eigen::Vector3d> inView(
  const Eigen::Vector3d & centre, const Eigen::Vector3d & size, const Eigen::Vector3d & eye)
{
  std::vector<Eigen::Vector3d> pts, kept;
  visibleFaces(centre, size, eye, pts);
  for (const auto & p : pts) {
    if (p.z() >= eye.z() - (p - eye).head<2>().norm() * std::tan(0.2618)) {kept.push_back(p);}
  }
  return kept;
}

// An object moving 1 m/s along y at x = 10 m (from y = -2.5) through space its own earlier
// passes left in the map (occupied, as before it was called moving): whether the tracker calls
// it moving after 4 s. `speed` 0: it stays where it is.
bool movingThroughItsOwnTrail(
  const Eigen::Vector3d & size, double centre_z, double speed, const TrackerOptions & options = {})
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> far, trail;
  for (int i = 0; i < 1500; ++i) {
    const double az = 2.0 * M_PI * i / 1500.0;
    for (double el = -0.6; el <= 0.1; el += 0.025) {
      far.push_back(eye + 25.0 * Eigen::Vector3d(std::cos(az) * std::cos(el), std::sin(az) * std::cos(el), std::sin(el)));
    }
  }
  map.insert(far, eye);
  // Its earlier pass over the whole way, mapped.
  for (double y = -2.5; y <= 2.5; y += 0.1) {visibleFaces({10.0, y, centre_z}, size, eye, trail);}
  map.insert(trail, eye);
  const auto snapshot = map.snapshot();
  ObstacleTracker tracker(options);
  std::vector<Eigen::Vector3d> pts;
  for (int k = 0; k < 40; ++k) {
    const double t = 0.1 * k;
    pts.clear();
    visibleFaces({10.0, -2.5 + speed * t, centre_z}, size, eye, pts);
    tracker.update(t, pts, eye, snapshot);
  }
  return !tracker.moving().empty();
}

}  // namespace

TEST(ObstacleTracker, ATrackBornFromATopCutByTheViewHasTheObjectsHeight)
{
  // A 1.8 m person 2.5 m from a lidar at 2 m: the view's lower edge there is at 1.3 m.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  const Eigen::Vector3d size(0.5, 0.5, 1.8);
  const Eigen::Vector3d centre(2.75, 0.0, 0.9);
  for (const bool cut : {true, false}) {
    TrackerOptions o;
    o.cut_to_ground = cut;
    ObstacleTracker tracker(o);
    tracker.update(0.0, inView(centre, size, eye), eye, map);
    ASSERT_EQ(tracker.tracks().size(), 1u);
    const auto & tr = tracker.tracks()[0];
    if (cut) {
      // Down to the ground: the person's height and centre.
      EXPECT_NEAR(tr.size.z(), 1.8, 0.06);
      EXPECT_NEAR(tr.centre.z(), 0.9, 0.06);
    } else {
      EXPECT_LT(tr.size.z(), 0.7);
      EXPECT_GT(tr.centre.z(), 1.4);
    }
  }
  // The whole person in view later (the drone climbed): the same track, same height.
  ObstacleTracker tracker;
  tracker.update(0.0, inView(centre, size, eye), eye, map);
  const uint32_t id = tracker.tracks()[0].id;
  std::vector<Eigen::Vector3d> all;
  visibleFaces(centre, size, eye, all);
  tracker.update(0.1, all, eye, map);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks()[0].id, id);
  EXPECT_NEAR(tracker.tracks()[0].centre.z(), 0.9, 0.06);
}

TEST(ObstacleTracker, OnlyATopAtTheEdgeOfTheViewIsTakenDownToTheGround)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  // A box flying at 2.2 m, 3 m away (bottom 1.9 m, well above the view's edge at 1.2 m),
  // and a crate on the ground 8 m away (the view reaches the ground there): as they are.
  std::vector<Eigen::Vector3d> pts = inView({3.0, -2.0, 2.2}, {0.6, 0.6, 0.6}, eye);
  const auto crate = inView({8.0, 3.0, 0.3}, {0.6, 0.6, 0.6}, eye);
  pts.insert(pts.end(), crate.begin(), crate.end());
  tracker.update(0.0, pts, eye, map);
  ASSERT_EQ(tracker.tracks().size(), 2u);
  for (const auto & tr : tracker.tracks()) {EXPECT_NEAR(tr.size.z(), 0.6, 0.06);}
}

TEST(ObstacleTracker, AFloatingTrackIsNotTakenDownToTheGround)
{
  // A ball confirmed flying far away, then seen at the edge of the view up close (its bottom
  // cut, as the drone sinks past it): it keeps its own height, not one down to the ground.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const Eigen::Vector3d size(0.6, 0.6, 0.6);
  double t = 0.0;
  for (int k = 0; k < 20; ++k, t += 0.1) {
    tracker.update(t, inView({10.0, -1.5 + t, 2.2}, size, eye), eye, map);
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  ASSERT_TRUE(tracker.tracks()[0].floating);
  const Eigen::Vector3d low_eye(0.0, 0.0, 4.7);  // high above: its bottom at the view's edge
  for (int k = 0; k < 5; ++k, t += 0.1) {
    const Eigen::Vector3d c(10.0, -1.5 + t, 2.2);
    std::vector<Eigen::Vector3d> pts;
    visibleFaces(c, size, eye, pts);
    std::vector<Eigen::Vector3d> top;
    for (const auto & p : pts) {
      if (p.z() > 2.1) {top.push_back(p);}
    }
    tracker.update(t, top, low_eye, map);
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_LT(tracker.tracks()[0].size.z(), 0.7);
  EXPECT_GT(tracker.tracks()[0].centre.z(), 1.8);
}

TEST(ObstacleTracker, AnObjectFoundFlyingAfterAllDropsTheHeightsTakenDownToTheGround)
{
  // First seen up close with its bottom at the edge of the view (taken down to the ground),
  // then from afar with empty space under it: once floating, its box is its own.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const Eigen::Vector3d size(0.6, 0.6, 0.6);
  // 2.5 m away the edge is at 1.33 m; a box from 1.3 to 1.9 m, its bottom cut there.
  tracker.update(0.0, inView({2.75, 0.0, 1.6}, size, eye), eye, map);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_GT(tracker.tracks()[0].size.z(), 1.5);
  EXPECT_TRUE(tracker.tracks()[0].height_guessed);
  // It flies away from the drone at 1 m/s: from about 3.8 m on, its bottom is above the
  // view's edge, with empty space under it.
  double t = 0.1;
  for (int k = 0; k < 25; ++k, t += 0.1) {
    tracker.update(t, inView({2.75 + 0.1 * (k + 1), 0.0, 1.6}, size, eye), eye, map);
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_FALSE(tracker.tracks()[0].height_guessed);
  bool found = false;
  for (const auto & tr : tracker.tracks()) {
    if (!tr.floating) {continue;}
    found = true;
    EXPECT_LT(tr.size.z(), 0.7);
    EXPECT_NEAR(tr.centre.z(), 1.6, 0.06);
  }
  EXPECT_TRUE(found);
}

TEST(ObstacleTracker, ACameraScanDropsNoTrack)
{
  // A walker confirmed moving goes out of every view. Camera scans (not primary) for longer
  // than coast_time keep it; the next lidar scan drops it.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = walkUntilMoving(tracker, map, eye, 6.0, 1.0);
  ASSERT_EQ(tracker.moving().size(), 1u);
  uav_perception::ScanSource camera;
  camera.fov_down = 0.567;
  camera.primary = false;
  for (int k = 0; k < 30; ++k, t += 0.1) {tracker.update(t, {}, eye, map, true, camera);}
  EXPECT_EQ(tracker.moving().size(), 1u);
  tracker.update(t, {}, eye, map);
  EXPECT_TRUE(tracker.moving().empty());
}

TEST(ObstacleTracker, AnObjectSeenByTwoSensorsIsOneTrack)
{
  // A walker seen in turn by the lidar (at 2 m) and a camera (0.12 m ahead, lower): one track,
  // found moving, updated by both.
  const Eigen::Vector3d lidar(0.0, 0.0, 2.0), cam(0.12, 0.0, 1.75);
  const auto map = emptyFieldMap(lidar);
  ObstacleTracker tracker;
  uav_perception::ScanSource camera;
  camera.fov_down = 0.567;
  camera.primary = false;
  double t = 0.0;
  for (int k = 0; k < 30; ++k, t += 0.05) {
    std::vector<Eigen::Vector3d> pts;
    const bool by_lidar = k % 2 == 0;
    visibleFaces({5.0, -2.0 + t, 0.85}, {0.5, 0.5, 1.7}, by_lidar ? lidar : cam, pts);
    if (by_lidar) {
      tracker.update(t, pts, lidar, map);
    } else {
      tracker.update(t, pts, cam, map, true, camera);
    }
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_TRUE(tracker.tracks()[0].moving);
  EXPECT_EQ(tracker.tracks()[0].hits, 30);
  EXPECT_NEAR(tracker.tracks()[0].velocity.y(), 1.0, 0.2);
}

TEST(ObstacleTracker, ALateScanDoesNotMoveATrackBack)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const double t = walkUntilMoving(tracker, map, eye, 6.0, 1.0);
  ASSERT_EQ(tracker.moving().size(), 1u);
  const auto before = tracker.moving()[0];
  // Another sensor's scan from 0.25 s before the last update, the walker where it was then.
  uav_perception::ScanSource camera;
  camera.primary = false;
  std::vector<Eigen::Vector3d> pts;
  visibleFaces({6.0, -4.0 + (t - 0.25), 0.95}, {0.5, 0.5, 1.7}, eye, pts);
  const auto flags = tracker.update(t - 0.25, pts, eye, map, true, camera);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const auto & after = tracker.tracks()[0];
  EXPECT_DOUBLE_EQ(after.last_time, before.last_time);
  EXPECT_LT((after.position - before.position).norm(), 1e-12);
  EXPECT_EQ(after.hits, before.hits);
  // Its points are still the moving object's.
  EXPECT_GT(std::count(flags.begin(), flags.end(), 1), 0);
}

TEST(ObstacleTracker, EachScanUsesItsOwnSensorsViewEdge)
{
  // A person 2.5 m from a sensor at 2 m, seen from 1.0 m up: the lidar's edge (15 deg) is at
  // 1.33 m there, the camera's (32.5 deg) at 0.41 m. The same view with the bottom at 1.0 m is
  // cut at the lidar's edge only.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  std::vector<Eigen::Vector3d> pts, top;
  visibleFaces({2.75, 0.0, 0.9}, {0.5, 0.5, 1.8}, eye, pts);
  for (const auto & p : pts) {
    if (p.z() >= 1.3) {top.push_back(p);}
  }
  ObstacleTracker by_lidar;
  by_lidar.update(0.0, top, eye, map);
  ASSERT_EQ(by_lidar.tracks().size(), 1u);
  EXPECT_NEAR(by_lidar.tracks()[0].size.z(), 1.8, 0.06);  // down to the ground
  ObstacleTracker by_camera;
  uav_perception::ScanSource camera;
  camera.fov_down = 0.567;
  camera.primary = false;
  by_camera.update(0.0, top, eye, map, true, camera);
  ASSERT_EQ(by_camera.tracks().size(), 1u);
  EXPECT_LT(by_camera.tracks()[0].size.z(), 0.6);  // its bottom is in the camera's view
}

TEST(ObstacleTracker, ATurningTrackIsPredictedAlongItsArc)
{
  uav_perception::Track tr;
  tr.centre = {0.0, 0.0, 1.0};
  tr.velocity = {1.0, 0.0, 0.0};
  tr.last_time = 0.0;
  // No turn rate: the straight prediction.
  EXPECT_LT((tr.predictedTurning(2.0) - Eigen::Vector3d(2.0, 0.0, 1.0)).norm(), 1e-12);
  // pi/2 rad/s at 1 m/s: a circle of radius 2/pi; after 1 s a quarter of it.
  tr.turn_rate = M_PI / 2.0;
  const double r = 2.0 / M_PI;
  EXPECT_LT((tr.predictedTurning(1.0) - Eigen::Vector3d(r, r, 1.0)).norm(), 1e-9);
  // Published out of view: the box covers both the straight and the turning prediction.
  tr.size = {0.5, 0.5, 1.7};
  const auto p = uav_perception::publishedObstacle(tr, 1.0, 0.0, 0.5);
  const Eigen::AlignedBox3d box(p.centre - 0.5 * p.size, p.centre + 0.5 * p.size);
  EXPECT_TRUE(box.contains(Eigen::Vector3d(1.0, 0.0, 1.0)));
  EXPECT_TRUE(box.contains(Eigen::Vector3d(r, r, 1.0)));
}

TEST(ObstacleTracker, AWalkerOnACircleGetsItsTurnRate)
{
  // A walker on a 3 m circle at 1 m/s (1/3 rad/s) around (6, 0), seen for 6 s, then unseen
  // for 1.8 s (within coast_time), then seen again: the track learnt the turn, and it is the
  // same track, published out of view over where the walker went.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const double R = 3.0, w = 1.0 / 3.0;
  auto at = [&](double t) {
      return Eigen::Vector3d(
        6.0 + R * std::cos(-M_PI / 2 + w * t), R * std::sin(-M_PI / 2 + w * t), 0.95);
    };
  double t = 0.0;
  for (; t < 6.0; t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces(at(t), {0.5, 0.5, 1.7}, eye, pts);
    tracker.update(t, pts, eye, map);
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_NEAR(tracker.moving()[0].turn_rate, w, 0.12);
  const uint32_t id = tracker.moving()[0].id;
  for (; t < 7.8; t += 0.1) {tracker.update(t, {}, eye, map);}
  // Out of view: the published box covers where the walker is now.
  const auto p = uav_perception::publishedObstacle(tracker.moving()[0], t, 0.0, 0.5);
  const Eigen::AlignedBox3d box(p.centre - 0.5 * p.size, p.centre + 0.5 * p.size);
  Eigen::Vector3d now = at(t);
  now.z() = p.centre.z();
  EXPECT_TRUE(box.contains(now));
  std::vector<Eigen::Vector3d> pts;
  visibleFaces(at(t), {0.5, 0.5, 1.7}, eye, pts);
  tracker.update(t, pts, eye, map);
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_EQ(tracker.moving()[0].id, id);
}

TEST(ObstacleTracker, AFlyingObjectInItsOwnTrailIsMovingOnceItHasTravelled)
{
  // A ball swinging back and forth through the same space: its earlier passes, mapped before
  // it was called moving, fail the free-space and structure tests every time.
  const Eigen::Vector3d ball(0.6, 0.6, 0.6);
  TrackerOptions off;
  off.floating_min_displacement = 0.0;
  EXPECT_FALSE(movingThroughItsOwnTrail(ball, 2.2, 1.0, off));
  // Floating, ball-sized, travelled 1.5 m: moving all the same.
  EXPECT_TRUE(movingThroughItsOwnTrail(ball, 2.2, 1.0));
  // The same ball hanging where it is: not moving.
  EXPECT_FALSE(movingThroughItsOwnTrail(ball, 2.2, 0.0));
  // A person walking (from the ground up, not floating) still needs the free-space test.
  EXPECT_FALSE(movingThroughItsOwnTrail({0.5, 0.5, 1.6}, 1.1, 1.0));
  // Larger than floating_max_size: not by this rule either.
  EXPECT_FALSE(movingThroughItsOwnTrail({1.6, 1.6, 0.6}, 2.2, 1.0));
}
