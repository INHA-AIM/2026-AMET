#ifndef AMET_LIDAR_PERCEPTION__OBSTACLE_TRACKER_HPP_
#define AMET_LIDAR_PERCEPTION__OBSTACLE_TRACKER_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

#include "amet_lidar_perception/types.hpp"

namespace amet_lidar_perception
{

/// Track a single known obstacle class using temporal consistency.
///
/// The course contains only uniform traffic cones, so repeated lidar observations are used
/// instead of camera-based identity confirmation. Once confirmed, a track remains confirmed
/// across brief misses to tolerate occlusion and momentary lidar blind spots.
class ObstacleTracker
{
public:
  ObstacleTracker(
    double association_distance, int confirm_hit_count,
    double miss_timeout_sec, double obstacle_radius);

  std::vector<TrackedObstacle> Update(
    const std::vector<Point2D> & detections, double current_stamp_sec);

  std::size_t track_count() const noexcept {return tracks_.size();}
  std::vector<TrackDebugState> DebugTracks() const;

private:
  struct Track
  {
    int32_t id;
    Point2D position;
    int hit_count;
    int miss_count;
    double last_seen_stamp_sec;
    bool confirmed;
  };

  void ResetForTimeJump(double current_stamp_sec);

  double association_distance_;
  int confirm_hit_count_;
  double miss_timeout_sec_;
  double obstacle_radius_;
  int32_t next_id_{1};
  double last_update_stamp_sec_{0.0};
  bool has_last_update_{false};
  std::vector<Track> tracks_;
};

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__OBSTACLE_TRACKER_HPP_
