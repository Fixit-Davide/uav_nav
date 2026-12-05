#include "uav_perception/obstacle_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace uav_perception
{

using Bonxai::CoordT;
using uav_nav_core::CoordHash;

Eigen::AlignedBox3d Track::trailBox() const
{
  Eigen::AlignedBox3d b = box();
  for (const auto & [t, tb] : trail) {b.extend(tb);}
  return b;
}

namespace
{
double wrapAngle(double a) {return std::atan2(std::sin(a), std::cos(a));}
}  // namespace

Eigen::Vector3d Track::predictedTurning(double t) const
{
  const double dt = std::max(0.0, t - last_time);
  const double w = turn_rate;
  if (std::abs(w) < 1e-3 || dt <= 0.0) {return predicted(t);}
  // Along the arc: the horizontal velocity turned by w per second, speed and climb kept.
  const double vx = velocity.x(), vy = velocity.y();
  const double s = std::sin(w * dt), c = 1.0 - std::cos(w * dt);
  Eigen::Vector3d p = centre;
  p.x() += (vx * s - vy * c) / w;
  p.y() += (vy * s + vx * c) / w;
  p.z() += velocity.z() * dt;
  return p;
}

PublishedObstacle publishedObstacle(
  const Track & tr, double t, double coast_growth, double vertical_deadband)
{
  PublishedObstacle o;
  o.velocity = tr.velocity;
  if (std::abs(o.velocity.z()) < vertical_deadband) {o.velocity.z() = 0.0;}
  const double unseen = std::max(0.0, t - tr.last_time);
  Eigen::AlignedBox3d box = tr.box();
  const Eigen::Vector3d c = tr.centre + o.velocity * unseen;
  box.extend(Eigen::AlignedBox3d(c - 0.5 * tr.size, c + 0.5 * tr.size));
  if (std::abs(tr.turn_rate) > 1e-3 && unseen > 0.0) {
    Eigen::Vector3d ct = tr.predictedTurning(t);
    ct.z() = c.z();  // the vertical as for the straight prediction (dead band)
    box.extend(Eigen::AlignedBox3d(ct - 0.5 * tr.size, ct + 0.5 * tr.size));
  }
  const double unsure = coast_growth * tr.velocity.head<2>().norm() * unseen;
  box.min().head<2>().array() -= unsure;
  box.max().head<2>().array() += unsure;
  o.centre = box.center();
  o.size = box.sizes();
  return o;
}

ObstacleTracker::ObstacleTracker(const TrackerOptions & options)
: options_(options)
{}

void ObstacleTracker::reset()
{
  tracks_.clear();
  clusters_.clear();
  maps_.clear();
}

std::shared_ptr<const uav_nav_core::OccupancySnapshot> ObstacleTracker::laggedMap(
  double t, double * map_time) const
{
  for (auto it = maps_.rbegin(); it != maps_.rend(); ++it) {
    if (t - it->first >= options_.map_lag) {
      if (map_time) {*map_time = it->first;}
      return it->second;
    }
  }
  return nullptr;
}

bool ObstacleTracker::touchesStructure(
  const Cluster & c, const uav_nav_core::OccupancySnapshot * map) const
{
  if (!map) {return false;}
  const double inv = 1.0 / map->resolution();
  const Eigen::Vector3d m = Eigen::Vector3d::Constant(options_.structure_margin);
  const Eigen::Vector3d lo = (c.min - m) * inv, hi = (c.max + m) * inv;
  return map->anyOccupied(
    {static_cast<int32_t>(std::floor(lo.x())), static_cast<int32_t>(std::floor(lo.y())),
      static_cast<int32_t>(std::floor(lo.z()))},
    {static_cast<int32_t>(std::floor(hi.x())), static_cast<int32_t>(std::floor(hi.y())),
      static_cast<int32_t>(std::floor(hi.z()))});
}

void ObstacleTracker::cluster(const std::vector<Eigen::Vector3d> & points)
{
  clusters_.clear();
  const double inv = 1.0 / options_.cluster_resolution;
  // Points per grid cell, then connected components over the 26 neighbours.
  std::unordered_map<CoordT, std::vector<size_t>, CoordHash> cells;
  cells.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const Eigen::Vector3d & p = points[i];
    const CoordT c{
      static_cast<int32_t>(std::floor(p.x() * inv)), static_cast<int32_t>(std::floor(p.y() * inv)),
      static_cast<int32_t>(std::floor(p.z() * inv))};
    cells[c].push_back(i);
  }
  std::unordered_map<CoordT, bool, CoordHash> visited;
  visited.reserve(cells.size());
  std::vector<CoordT> stack;
  for (const auto & [start, idx0] : cells) {
    if (visited[start]) {continue;}
    Cluster cl;
    stack.assign(1, start);
    visited[start] = true;
    while (!stack.empty()) {
      const CoordT c = stack.back();
      stack.pop_back();
      const auto & idx = cells.at(c);
      cl.points.insert(cl.points.end(), idx.begin(), idx.end());
      for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const CoordT n{c.x + dx, c.y + dy, c.z + dz};
            if (!cells.count(n)) {continue;}
            bool & v = visited[n];
            if (!v) {
              v = true;
              stack.push_back(n);
            }
          }
        }
      }
    }
    if (cl.points.size() < options_.min_points) {continue;}
    cl.min = cl.max = points[cl.points.front()];
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const size_t i : cl.points) {
      cl.min = cl.min.cwiseMin(points[i]);
      cl.max = cl.max.cwiseMax(points[i]);
      sum += points[i];
    }
    cl.centroid = sum / static_cast<double>(cl.points.size());
    const Eigen::Vector3d ext = cl.max - cl.min;
    cl.trackable = ext.x() <= options_.max_size_xy && ext.y() <= options_.max_size_xy &&
      ext.z() <= options_.max_size_z && std::max(ext.x(), ext.y()) >= options_.min_size_xy;
    clusters_.push_back(std::move(cl));
  }
}

Eigen::Vector3d ObstacleTracker::boxCentre(
  const Eigen::AlignedBox3d & c, const Eigen::Vector3d & size, const Eigen::Vector3d & sensor)
{
  Eigen::Vector3d centre = c.center();
  for (int a = 0; a < 2; ++a) {
    const double ext = c.max()[a] - c.min()[a];
    if (ext >= size[a] - 1e-6) {continue;}  // all of it in view
    // Part of it is hidden: the face nearest the sensor is a real face of the box.
    if (sensor[a] < c.min()[a]) {
      centre[a] = c.min()[a] + 0.5 * size[a];
    } else if (sensor[a] > c.max()[a]) {
      centre[a] = c.max()[a] - 0.5 * size[a];
    }
  }
  return centre;
}

double ObstacleTracker::viewLow(
  const Eigen::Vector3d & lo, const Eigen::Vector3d & hi, const Eigen::Vector3d & sensor) const
{
  const Eigen::Vector2d d = ((0.5 * (lo + hi) - sensor).head<2>().cwiseAbs() -
    0.5 * (hi - lo).head<2>()).cwiseMax(Eigen::Vector2d::Zero());
  return sensor.z() - d.norm() * std::tan(view_fov_down_);
}

bool ObstacleTracker::cutByView(const Cluster & c, const Eigen::Vector3d & sensor) const
{
  // Down at the ground, or ending above the edge of the view: all of it is in view.
  return c.min.z() > options_.ground_z + options_.cluster_resolution &&
         c.min.z() < viewLow(c.min, c.max, sensor) + options_.view_margin;
}

Eigen::AlignedBox3d ObstacleTracker::seenBox(
  const Cluster & c, const Eigen::Vector3d & sensor, bool floating, bool * cut) const
{
  Eigen::AlignedBox3d b(c.min, c.max);
  const bool down = options_.cut_to_ground && !floating && cutByView(c, sensor);
  if (down) {b.min().z() = options_.ground_z;}
  if (cut) {*cut = down;}
  return b;
}

double ObstacleTracker::freeFraction(
  const Cluster & c, const std::vector<Eigen::Vector3d> & points,
  const uav_nav_core::OccupancySnapshot * map) const
{
  if (!map || !map->tracksSeen() || c.points.empty()) {return 0.0;}
  const double inv = 1.0 / map->resolution();
  const auto seen_free = [map](const CoordT & v) {return map->isSeen(v) && !map->isOccupied(v);};
  // Above and below, unseen is fine (the gaps between the lidar's rings), occupied is not
  // (a point just above the top of a wall).
  const auto not_occupied = [map](const CoordT & v) {return !map->isOccupied(v);};
  size_t free = 0;
  for (const size_t i : c.points) {
    const Eigen::Vector3d & p = points[i];
    const CoordT v{
      static_cast<int32_t>(std::floor(p.x() * inv)), static_cast<int32_t>(std::floor(p.y() * inv)),
      static_cast<int32_t>(std::floor(p.z() * inv))};
    free += seen_free(v) && seen_free({v.x + 1, v.y, v.z}) && seen_free({v.x - 1, v.y, v.z}) &&
      seen_free({v.x, v.y + 1, v.z}) && seen_free({v.x, v.y - 1, v.z}) &&
      not_occupied({v.x, v.y, v.z + 1}) && not_occupied({v.x, v.y, v.z - 1});
  }
  return static_cast<double>(free) / static_cast<double>(c.points.size());
}

int ObstacleTracker::emptyBelow(
  const Cluster & c, const std::vector<Eigen::Vector3d> & points,
  const Eigen::Vector3d & sensor) const
{
  const double bottom = c.min.z();
  if (bottom < options_.ground_z + options_.floating_clearance) {return -1;}
  // Lower edge of the view at the nearest side of the footprint: the highest it is there.
  const double view_low = viewLow(c.min, c.max, sensor);
  if (bottom < view_low + options_.view_margin) {return 0;}  // it may end at the view's edge
  // Any point of the scan under its footprint, between the view's edge and its bottom?
  const double margin = options_.cluster_resolution;
  const Eigen::AlignedBox3d under(
    Eigen::Vector3d(c.min.x() - margin, c.min.y() - margin, view_low),
    Eigen::Vector3d(c.max.x() + margin, c.max.y() + margin, bottom - margin));
  if (under.isEmpty()) {return 0;}
  for (const auto & p : points) {
    if (under.contains(p)) {return -1;}
  }
  return 1;
}

void ObstacleTracker::updateTurnRate(Track & tr, double dt) const
{
  // Heading change per second, low-pass filtered over turn_filter_time, while it is fast
  // enough to have a heading; over a gap of half a second or more (unseen) it starts again.
  if (!(options_.turn_rate_limit > 0.0) || tr.velocity.head<2>().norm() < options_.turn_min_speed) {
    tr.heading.reset();
    return;
  }
  const double h = std::atan2(tr.velocity.y(), tr.velocity.x());
  if (tr.heading && dt > 1e-6 && dt < 0.5) {
    const double measured = wrapAngle(h - *tr.heading) / dt;
    const double k = std::min(1.0, dt / std::max(options_.turn_filter_time, 1e-3));
    tr.turn_rate = std::clamp(
      tr.turn_rate + k * (measured - tr.turn_rate), -options_.turn_rate_limit,
      options_.turn_rate_limit);
  }
  tr.heading = h;
}

bool ObstacleTracker::partialView(
  const Cluster & c, const Track & tr, const Eigen::Vector3d & sensor) const
{
  // A guessed height (taken down to the ground from a view cut at the edge of the view) is
  // replaced by the first view not cut there, however small.
  if (tr.height_guessed && !cutByView(c, sensor)) {return false;}
  // Within its height: not a different object above or below it. The box's height stays as
  // it was while only part of it is seen, so its last centre is good enough here.
  constexpr double margin = 0.3;  // [m]
  return tr.hits >= 2 &&
    c.max.z() - c.min.z() < options_.partial_view_fraction * tr.size.z() &&
    c.min.z() >= tr.centre.z() - 0.5 * tr.size.z() - margin &&
    c.max.z() <= tr.centre.z() + 0.5 * tr.size.z() + margin;
}

bool ObstacleTracker::hiddenBelowView(
  const Track & tr, double t, const Eigen::Vector3d & sensor) const
{
  const Eigen::Vector3d c = tr.predicted(t);
  const double top = c.z() + 0.5 * tr.size.z();
  // Distance from the sensor to the nearest side of the box, horizontally.
  const Eigen::Vector2d d = ((c - sensor).head<2>().cwiseAbs() - 0.5 * tr.size.head<2>())
    .cwiseMax(Eigen::Vector2d::Zero());
  return top < sensor.z() - d.norm() * std::tan(options_.fov_down);
}

std::vector<uint8_t> ObstacleTracker::update(
  double t, const std::vector<Eigen::Vector3d> & points, const Eigen::Vector3d & sensor,
  const std::shared_ptr<const uav_nav_core::OccupancySnapshot> & map, bool steady)
{
  ScanSource source;
  source.fov_down = options_.fov_down;
  return update(t, points, sensor, map, steady, source);
}

std::vector<uint8_t> ObstacleTracker::update(
  double t, const std::vector<Eigen::Vector3d> & points, const Eigen::Vector3d & sensor,
  const std::shared_ptr<const uav_nav_core::OccupancySnapshot> & map, bool steady,
  const ScanSource & source)
{
  view_fov_down_ = source.fov_down;
  cluster(points);
  std::vector<uint8_t> dynamic(points.size(), 0);
  // The maps of the last map_lag seconds and the newest one older than that.
  if (map && (maps_.empty() || maps_.back().second != map)) {maps_.emplace_back(t, map);}
  while (maps_.size() > 1 && t - maps_[1].first >= options_.map_lag) {maps_.pop_front();}
  double lagged_time = 0.0;
  const auto lagged = laggedMap(t, &lagged_time);

  // ---- match clusters to tracks: closest predicted position first ----
  struct Pair {double d; size_t track, cluster;};
  std::vector<Pair> pairs;
  // Beyond the gate only a cluster clear of the lagged map's structure is taken (a post or a
  // wall end of about the same size is not a person who turned). -1: not computed yet.
  std::vector<int8_t> clear_of_structure(clusters_.size(), -1);
  auto clearOfStructure = [&](size_t c) {
    if (clear_of_structure[c] < 0) {
      clear_of_structure[c] = lagged && touchesStructure(clusters_[c], lagged.get()) ? 0 : 1;
    }
    return clear_of_structure[c] == 1;
  };
  for (size_t k = 0; k < tracks_.size(); ++k) {
    const Track & tr = tracks_[k];
    const double unseen = t - tr.last_time;
    const Eigen::Vector3d predicted = tr.position + tr.velocity * unseen;
    // Where its turn rate takes it (out of view a while): the nearer of the two counts.
    const Eigen::Vector3d turned = predicted + (tr.predictedTurning(t) - tr.predicted(t));
    const bool turning = std::abs(tr.turn_rate) > 1e-3 && unseen > 1e-6;
    // The longer a moving track goes unseen, the less sure its prediction (coast_gate_growth).
    const double wide_gate = tr.moving ? std::min(
      std::max(options_.gate, options_.max_gate),
      options_.gate + options_.coast_gate_growth * tr.velocity.head<2>().norm() * unseen) :
      options_.gate;
    const double max_width = tr.size.head<2>().maxCoeff() + 0.5;
    for (size_t c = 0; c < clusters_.size(); ++c) {
      const Cluster & cl = clusters_[c];
      if (!cl.trackable) {continue;}
      // A partial view's centre is not at the box's height: compare horizontally.
      const Eigen::Vector3d seen = boxCentre(seenBox(cl, sensor, tr.floating), tr.size, sensor);
      const bool partial = partialView(cl, tr, sensor);
      auto dist = [&](const Eigen::Vector3d & to) {
          const Eigen::Vector3d r = seen - to;
          return partial ? r.head<2>().norm() : r.norm();
        };
      const double d = turning ? std::min(dist(predicted), dist(turned)) : dist(predicted);
      if (d <= options_.gate ||
        (d <= wide_gate && (cl.max - cl.min).head<2>().maxCoeff() <= max_width &&
        clearOfStructure(c)))
      {
        pairs.push_back({d, k, c});
      }
    }
  }
  std::sort(pairs.begin(), pairs.end(), [](const Pair & a, const Pair & b) {return a.d < b.d;});
  std::vector<int> track_of(clusters_.size(), -1);
  std::vector<uint8_t> track_used(tracks_.size(), 0);
  for (const auto & p : pairs) {
    if (track_used[p.track] || track_of[p.cluster] >= 0) {continue;}
    track_used[p.track] = 1;
    track_of[p.cluster] = static_cast<int>(p.track);
  }

  // ---- update matched tracks, start new ones ----
  for (size_t c = 0; c < clusters_.size(); ++c) {
    const Cluster & cl = clusters_[c];
    if (!cl.trackable) {continue;}
    if (track_of[c] < 0) {
      Track tr;
      tr.id = next_id_++;
      const Eigen::AlignedBox3d seen = seenBox(cl, sensor, false, &tr.height_guessed);
      tr.size = seen.sizes();
      tr.centre = seen.center();
      tr.position = tr.first_position = tr.centre;
      tr.first_time = tr.last_time = t;
      tr.hits = 1;
      tr.birth_map = map;
      tr.birth_map_time = t;
      tr.extents.emplace_back(t, tr.size);
      track_of[c] = static_cast<int>(tracks_.size());
      tracks_.push_back(std::move(tr));
      track_used.push_back(1);
      continue;
    }
    Track & tr = tracks_[static_cast<size_t>(track_of[c])];
    // A scan older than the track's last update (another sensor's, delivered late): its points
    // are the track's, but it does not move the track back in time.
    if (t < tr.last_time - 1e-6) {continue;}
    // Only part of its height in view (its top, above the lidar's lower edge as the drone
    // comes close): it shows where the object is horizontally, not its height or size. The
    // track follows it sideways and is not coasting; size, votes and the floating test wait
    // for a full view (a top alone looks like an object with empty space under it).
    if (partialView(cl, tr, sensor)) {
      ++tr.partial_views;
      const double dt = t - tr.last_time;
      if (dt > 1e-6) {
        const Eigen::Vector2d mid = 0.5 * (cl.min + cl.max).head<2>();
        const Eigen::Vector3d predicted = tr.position + tr.velocity * dt;
        Eigen::Vector3d r = Eigen::Vector3d::Zero();
        r.head<2>() = mid - predicted.head<2>();
        tr.position = predicted + options_.alpha * r;
        Eigen::Vector3d dv = (options_.beta / dt) * r;
        const double dv_max = options_.max_accel * dt;
        if (dv.norm() > dv_max) {dv *= dv_max / dv.norm();}
        tr.velocity += dv;
        const double v = tr.velocity.norm();
        if (v > options_.max_speed) {tr.velocity *= options_.max_speed / v;}
        updateTurnRate(tr, dt);
        tr.centre.head<2>() = tr.position.head<2>();
        tr.centre.z() += tr.velocity.z() * dt;
        tr.last_time = t;
      }
      continue;
    }
    // Largest extent over trail_time: the size of the object, whatever is in view now.
    bool cut = false;
    const Eigen::AlignedBox3d seen = seenBox(cl, sensor, tr.floating, &cut);
    if (tr.height_guessed && !cut) {
      // The first view not cut at the edge: its height replaces the guessed one.
      tr.extents.clear();
      tr.height_guessed = false;
    }
    tr.extents.emplace_back(t, seen.sizes());
    while (t - tr.extents.front().first > options_.trail_time) {tr.extents.pop_front();}
    tr.size = Eigen::Vector3d::Zero();
    for (const auto & [te, e] : tr.extents) {tr.size = tr.size.cwiseMax(e);}
    tr.centre = boxCentre(seen, tr.size, sensor);
    const double dt = t - tr.last_time;
    if (dt > 1e-6) {
      const Eigen::Vector3d predicted = tr.position + tr.velocity * dt;
      const Eigen::Vector3d r = tr.centre - predicted;
      tr.position = predicted + options_.alpha * r;
      // People and vehicles do not jump: the velocity changes by max_accel * dt at most.
      Eigen::Vector3d dv = (options_.beta / dt) * r;
      const double dv_max = options_.max_accel * dt;
      if (tr.hits >= 3 && dv.norm() > dv_max) {dv *= dv_max / dv.norm();}
      tr.velocity += dv;
      const double v = tr.velocity.norm();
      if (v > options_.max_speed) {tr.velocity *= options_.max_speed / v;}
      updateTurnRate(tr, dt);
      tr.last_time = t;
    }
    ++tr.hits;
    // Free in the lagged map or in the one when the track started (older for a slow object,
    // empty right after a map reset); structure from the lagged one, which knows more.
    const auto * ref = lagged ? lagged.get() : tr.birth_map.get();
    tr.free_fraction = std::max(
      freeFraction(cl, points, ref),
      lagged_time < tr.birth_map_time ? freeFraction(cl, points, tr.birth_map.get()) : 0.0);
    tr.near_structure = touchesStructure(cl, ref);
    const int below = emptyBelow(cl, points, sensor);
    if (below > 0) {
      ++tr.floating_scans;
      tr.grounded_scans = 0;
      if (!tr.floating && tr.floating_scans >= options_.floating_confirm) {
        // Flying after all: the heights taken down to the ground from views at the edge of
        // the view were not its own. Its size starts again from this view.
        tr.floating = true;
        tr.extents.assign(1, {t, cl.max - cl.min});
        tr.height_guessed = false;
        tr.size = cl.max - cl.min;
        tr.centre = boxCentre(Eigen::AlignedBox3d(cl.min, cl.max), tr.size, sensor);
        tr.position.z() = tr.centre.z();
        tr.velocity.z() = 0.0;
      }
    } else if (below < 0) {
      ++tr.grounded_scans;
      tr.floating_scans = 0;
      tr.floating = tr.floating && tr.grounded_scans < options_.floating_confirm;
    }
    const double speed = tr.velocity.head<2>().norm();
    const double travelled = (tr.position - tr.first_position).head<2>().norm();
    // A floating, object-sized track that has travelled far: moving whatever its own trail
    // left in the map (TrackerOptions::floating_min_displacement).
    const bool flew = options_.floating_min_displacement > 0.0 && tr.floating &&
      speed >= options_.min_speed && travelled >= options_.floating_min_displacement &&
      tr.size.head<2>().maxCoeff() <= options_.floating_max_size;
    const bool vote = flew || (speed >= options_.min_speed &&
      travelled >= options_.min_displacement &&
      tr.free_fraction >= options_.min_free_fraction && !tr.near_structure);
    // While the sensor pose is unsteady (fast turn or climb) the scan may be misplaced by a
    // voxel or two: such a scan neither adds nor takes away a vote.
    tr.votes = nextVotes(tr.votes, vote, steady);
    if (!tr.moving && tr.hits >= options_.confirm_hits && tr.votes >= options_.confirm_votes) {
      tr.moving = true;
    }
  }

  // ---- flag the points of moving objects, keep the trails, drop lost tracks ----
  for (size_t c = 0; c < clusters_.size(); ++c) {
    if (track_of[c] < 0 || !tracks_[static_cast<size_t>(track_of[c])].moving) {continue;}
    for (const size_t i : clusters_[c].points) {dynamic[i] = 1;}
  }
  for (auto & tr : tracks_) {
    if (tr.last_time == t) {tr.trail.emplace_back(t, tr.box());}
    while (!tr.trail.empty() && t - tr.trail.front().first > options_.trail_time) {tr.trail.pop_front();}
  }
  // Only the primary (all-round) sensor's scans drop tracks: an object out of a forward
  // camera's view may be right beside the drone.
  if (!source.primary) {return dynamic;}
  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(),
      [&](const Track & tr) {
        if (!tr.moving) {return t - tr.last_time > options_.max_missed_time;}
        // Hidden below the lidar's view (a person close under the drone): kept longer.
        const double limit = hiddenBelowView(tr, t, sensor) ?
          std::max(options_.hidden_coast_time, options_.coast_time) : options_.coast_time;
        return t - tr.last_time > std::max(limit, options_.max_missed_time);
      }),
    tracks_.end());
  return dynamic;
}

std::vector<uint8_t> ObstacleTracker::inMovingObjects(
  const std::vector<Eigen::Vector3d> & points, double t, double margin, double coast_growth) const
{
  std::vector<uint8_t> flags(points.size(), 0);
  std::vector<Eigen::AlignedBox3d> boxes;
  for (const auto & tr : tracks_) {
    if (!tr.moving) {continue;}
    const double unsure =
      coast_growth * tr.velocity.head<2>().norm() * std::max(0.0, t - tr.last_time);
    const Eigen::Vector3d half = 0.5 * tr.size + Eigen::Vector3d(
      margin + unsure, margin + unsure, std::max(margin, 0.0));
    const Eigen::Vector3d c = tr.predicted(t);
    Eigen::AlignedBox3d b(c - half, c + half);
    if (std::abs(tr.turn_rate) > 1e-3) {
      const Eigen::Vector3d ct = tr.predictedTurning(t);
      b.extend(Eigen::AlignedBox3d(ct - half, ct + half));
    }
    boxes.push_back(b);
  }
  if (boxes.empty()) {return flags;}
  for (size_t i = 0; i < points.size(); ++i) {
    for (const auto & b : boxes) {
      if (b.contains(points[i])) {
        flags[i] = 1;
        break;
      }
    }
  }
  return flags;
}

std::vector<Track> ObstacleTracker::moving() const
{
  std::vector<Track> out;
  for (const auto & tr : tracks_) {
    if (tr.moving) {out.push_back(tr);}
  }
  return out;
}

}  // namespace uav_perception
