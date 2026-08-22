#include "amet_lidar_perception/obstacle_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

namespace amet_lidar_perception
{

ObstacleTracker::ObstacleTracker(
  double association_distance, int confirm_hit_count,
  double miss_timeout_sec, double obstacle_radius)
: association_distance_(association_distance),
  confirm_hit_count_(confirm_hit_count),
  miss_timeout_sec_(miss_timeout_sec),
  obstacle_radius_(obstacle_radius)
{
  if (!std::isfinite(association_distance_) || association_distance_ <= 0.0 ||
    confirm_hit_count_ < 1 || !std::isfinite(miss_timeout_sec_) || miss_timeout_sec_ <= 0.0 ||
    !std::isfinite(obstacle_radius_) || obstacle_radius_ <= 0.0)
  {
    throw std::invalid_argument("tracker parameters must be finite and positive");
  }
}

std::vector<TrackDebugState> ObstacleTracker::DebugTracks() const
{
  std::vector<TrackDebugState> output;
  output.reserve(tracks_.size());
  for (const auto & track : tracks_) {
    output.push_back(TrackDebugState{
      track.id, track.position, track.hit_count, track.miss_count, track.confirmed});
  }
  return output;
}

void ObstacleTracker::ResetForTimeJump(double current_stamp_sec)
{
  tracks_.clear();
  last_update_stamp_sec_ = current_stamp_sec;
  // IDs remain monotonic even across a rosbag loop or clock reset.
}

std::vector<TrackedObstacle> ObstacleTracker::Update(
  const std::vector<Point2D> & detections, double current_stamp_sec)
{
  if (!std::isfinite(current_stamp_sec)) {
    throw std::invalid_argument("tracker timestamp must be finite");
  }
  if (has_last_update_ && current_stamp_sec < last_update_stamp_sec_) {
    ResetForTimeJump(current_stamp_sec);
  }
  has_last_update_ = true;
  last_update_stamp_sec_ = current_stamp_sec;

  using MatchCandidate = std::tuple<double, std::size_t, std::size_t>;
  std::vector<MatchCandidate> candidates;
  for (std::size_t track_index = 0; track_index < tracks_.size(); ++track_index) {
    for (std::size_t detection_index = 0; detection_index < detections.size(); ++detection_index) {
      const double dx = tracks_[track_index].position.x - detections[detection_index].x;
      const double dy = tracks_[track_index].position.y - detections[detection_index].y;
      const double distance = std::hypot(dx, dy);
      if (distance <= association_distance_) {
        candidates.emplace_back(distance, track_index, detection_index);
      }
    }
  }
  std::sort(candidates.begin(), candidates.end());

  std::vector<bool> track_matched(tracks_.size(), false);
  std::vector<bool> detection_matched(detections.size(), false);
  for (const auto & [distance, track_index, detection_index] : candidates) {
    (void)distance;
    if (track_matched[track_index] || detection_matched[detection_index]) {
      continue;
    }
    auto & track = tracks_[track_index];
    track.position = detections[detection_index];
    ++track.hit_count;
    track.miss_count = 0;
    track.last_seen_stamp_sec = current_stamp_sec;
    if (track.hit_count >= confirm_hit_count_) {
      track.confirmed = true;
    }
    track_matched[track_index] = true;
    detection_matched[detection_index] = true;
  }

  for (std::size_t index = 0; index < tracks_.size(); ++index) {
    if (!track_matched[index]) {
      ++tracks_[index].miss_count;
      // Keep confirmed true through short misses to tolerate occlusion and blind spots.
    }
  }
  for (std::size_t index = 0; index < detections.size(); ++index) {
    if (!detection_matched[index]) {
      tracks_.push_back(Track{
        next_id_++, detections[index], 1, 0, current_stamp_sec,
        confirm_hit_count_ == 1});
    }
  }

  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(),
      [this, current_stamp_sec](const Track & track) {
        return current_stamp_sec - track.last_seen_stamp_sec > miss_timeout_sec_;
      }),
    tracks_.end());

  std::vector<TrackedObstacle> output;
  for (const auto & track : tracks_) {
    if (!track.confirmed) {
      continue;
    }
    output.push_back(TrackedObstacle{
      track.id, track.position.x, track.position.y, obstacle_radius_,
      std::min(1.0, static_cast<double>(track.hit_count) / confirm_hit_count_)});
  }
  return output;
}

}  // namespace amet_lidar_perception
