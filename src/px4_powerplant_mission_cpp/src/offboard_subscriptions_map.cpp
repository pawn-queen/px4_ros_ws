#include "px4_powerplant_mission_cpp/offboard.hpp"
namespace powerplant {
void OffboardMissionNode::subscribe_map() {
#define SUB(Type, parameter, qos, body)                                        \
  subscriptions_.push_back(create_subscription<Type>(                          \
      s(parameter), qos, [this](Type::ConstSharedPtr m) body))
  SUB(nav_msgs::msg::OccupancyGrid, "occupancy_grid_topic", reliable_qos(),
      { on_grid(*m); });
  SUB(std_msgs::msg::String, "map_fusion_status_topic", reliable_qos(),
      { on_fusion(m->data); });
  SUB(sensor_msgs::msg::PointCloud2, "observed_voxels_topic", reliable_qos(), {
    maps_.cloud = m;
    try {
      consume_map_commit();
      schedule_map_commit();
    } catch (const std::exception &e) {
      RCLCPP_WARN(get_logger(), "invalid voxel snapshot: %s", e.what());
    }
  });
  SUB(sensor_msgs::msg::PointCloud2, "ray_evidence_topic", reliable_qos(), {
    ray_clouds_.push_back(std::move(m));
    if (ray_clouds_.size() > 3)
      ray_clouds_.pop_front();
    schedule_ray_commit();
  });
  SUB(px4_msgs::msg::BatteryStatus, "battery_status_topic", px4_qos(), {
    battery_connected_ = m->connected;
    battery_fraction_ = m->remaining;
    battery_time_ = m->time_remaining_s;
    battery_stamp_ = ns();
  });
#undef SUB
}
} // namespace powerplant
