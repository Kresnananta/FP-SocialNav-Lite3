#include "lite3_social_nav/asymmetric_social_layer.h"

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(lite3_social_nav::AsymmetricSocialLayer, costmap_2d::Layer)

namespace lite3_social_nav {

void AsymmetricSocialLayer::onInitialize() {
  ros::NodeHandle nh("~/" + name_);
  current_ = true;

  std::string tracks_topic;
  nh.param<std::string>("tracks_topic", tracks_topic, "/social_nav/tracked_persons");
  tracks_sub_ = nh.subscribe(tracks_topic, 5, &AsymmetricSocialLayer::tracksCallback, this);

  dsrv_ = std::make_unique<dynamic_reconfigure::Server<lite3_social_nav::AsymmetricSocialLayerConfig>>(nh);
  auto cb = boost::bind(&AsymmetricSocialLayer::reconfigureCB, this, _1, _2);
  dsrv_->setCallback(cb);

  ROS_INFO("AsymmetricSocialLayer initialized (tracks_topic=%s)", tracks_topic.c_str());
}

void AsymmetricSocialLayer::tracksCallback(const lite3_social_nav::TrackedPersons::ConstPtr& msg) {
  std::lock_guard<std::mutex> lock(tracks_mutex_);
  active_tracks_ = msg->tracks;
  last_tracks_stamp_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
  tracks_frame_id_ = msg->header.frame_id;
}

void AsymmetricSocialLayer::reconfigureCB(lite3_social_nav::AsymmetricSocialLayerConfig& config,
                                          uint32_t /*level*/) {
  std::lock_guard<std::mutex> lock(tracks_mutex_);
  cfg_ = config;
  enabled_ = config.enabled;
}

void AsymmetricSocialLayer::matchSize() {
  // Stateless overlay layer writes directly into master_grid during updateCosts.
}

void AsymmetricSocialLayer::reset() {
  std::lock_guard<std::mutex> lock(tracks_mutex_);
  active_tracks_.clear();
  current_ = true;
}

void AsymmetricSocialLayer::updateBounds(double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
                                         double* /*min_x*/, double* /*min_y*/,
                                         double* /*max_x*/, double* /*max_y*/) {
  if (!enabled_) {
    return;
  }
  // Full asymmetric proxemics bounds expansion will be implemented in Sub-phase 4.1.
}

void AsymmetricSocialLayer::updateCosts(costmap_2d::Costmap2D& /*master_grid*/,
                                        int /*min_i*/, int /*min_j*/,
                                        int /*max_i*/, int /*max_j*/) {
  if (!enabled_) {
    return;
  }
  // Full asymmetric 2D Gaussian + left-passing + group-space cost logic in Sub-phase 4.1.
}

}  // namespace lite3_social_nav
