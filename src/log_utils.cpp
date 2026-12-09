// Trajectory and timing output; called after the backend workers have stopped.
#include "lio_dpc/lio_dpc.h"
#include "lio_dpc/vis_utils.h"
#include <boost/filesystem.hpp>
#include <fstream>
#include <iomanip>

namespace lio_dpc {
namespace {
bool SavePathTum(const std::string& filename, const nav_msgs::msg::Path& path) {
  std::ofstream file(filename);
  if (!file.is_open()) return false;
  file << std::fixed << std::setprecision(9);
  for (const auto& pose : path.poses) {
    const auto& p = pose.pose.position;
    const auto& q = pose.pose.orientation;
    file << rclcpp::Time(pose.header.stamp).seconds() << ' ' << p.x << ' ' << p.y << ' ' << p.z << ' '
         << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w << '\n';
  }
  file.flush();
  return file.good();
}
}  // namespace

void DPC::SaveTrajectory() {
  if (!save_trajectory_ || original_path_.poses.empty()) return;
  const boost::filesystem::path directory = boost::filesystem::path(log_dir_) / dataset_;
  boost::system::error_code error;
  boost::filesystem::create_directories(directory, error);
  if (error) {
    RCLCPP_ERROR_STREAM(node_->get_logger(), "Cannot create trajectory directory " << directory << ": " << error.message());
    return;
  }
  const nav_msgs::msg::Path optimized = ChainToPath(chain_.Snapshot(), world_frame_id_);
  const bool original_saved = SavePathTum((directory / "ori_path.txt").string(), original_path_);
  const bool optimized_saved = SavePathTum((directory / "opt_path.txt").string(), optimized);
  std::ofstream runtime((directory / "run_time_log.csv").string());
  runtime << "timestamp,stage,time_ms\n" << std::fixed << std::setprecision(9);
  for (const auto& entry : runtime_entries_) {
    runtime << entry.timestamp << ',' << entry.stage << ',' << entry.milliseconds << '\n';
  }
  runtime.flush();
  if (!original_saved || !optimized_saved || !runtime.good()) {
    RCLCPP_ERROR_STREAM(node_->get_logger(), "Trajectory save failed in " << directory);
  } else {
    RCLCPP_INFO_STREAM(node_->get_logger(), "Saved " << original_path_.poses.size() << " filter poses and " << optimized.poses.size()
                    << " optimized keyframes to " << directory);
  }
}

}  // namespace lio_dpc
