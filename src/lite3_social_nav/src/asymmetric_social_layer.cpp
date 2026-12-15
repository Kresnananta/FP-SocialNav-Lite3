#include "lite3_social_nav/asymmetric_social_layer.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

PLUGINLIB_EXPORT_CLASS(lite3_social_nav::AsymmetricSocialLayer, costmap_2d::Layer)

namespace lite3_social_nav {

namespace {

SocialCostParams paramsFromConfig(const lite3_social_nav::AsymmetricSocialLayerConfig& cfg) {
  SocialCostParams p;
  p.intimate_radius = cfg.intimate_radius;
  p.personal_sigma = cfg.personal_sigma;
  p.rear_sigma = cfg.rear_sigma;
  p.side_sigma = cfg.side_sigma;
  p.velocity_scale = cfg.velocity_scale;
  p.max_social_cost = cfg.max_social_cost;
  p.passing_side = cfg.passing_side;
  p.passing_bias_gain = cfg.passing_bias_gain;
  p.enable_group_space = cfg.enable_group_space;
  p.group_distance_threshold = cfg.group_distance_threshold;
  return p;
}

inline void expandBounds(double x, double y,
                         double* min_x, double* min_y,
                         double* max_x, double* max_y) {
  *min_x = std::min(*min_x, x);
  *min_y = std::min(*min_y, y);
  *max_x = std::max(*max_x, x);
  *max_y = std::max(*max_y, y);
}

}  // namespace

std::vector<GroupSpace2D> computeGroupSpaces(const std::vector<SocialPerson2D>& persons,
                                             const SocialCostParams& params) {
  std::vector<GroupSpace2D> groups;
  if (!params.enable_group_space || persons.size() < 2) {
    return groups;
  }

  for (std::size_t i = 0; i < persons.size(); ++i) {
    if (!persons[i].is_stationary && persons[i].speed >= 0.20) {
      continue;
    }
    for (std::size_t j = i + 1; j < persons.size(); ++j) {
      if (!persons[j].is_stationary && persons[j].speed >= 0.20) {
        continue;
      }
      const double dist = std::hypot(persons[i].x - persons[j].x, persons[i].y - persons[j].y);
      if (dist > 0.10 && dist <= params.group_distance_threshold) {
        GroupSpace2D g;
        g.x = 0.5 * (persons[i].x + persons[j].x);
        g.y = 0.5 * (persons[i].y + persons[j].y);
        g.sigma = std::max(0.30, 0.45 * dist);
        groups.push_back(g);
      }
    }
  }
  return groups;
}

double personInfluenceRadius(const SocialPerson2D& person, const SocialCostParams& params) {
  const bool moving = (!person.is_stationary && person.speed >= 0.10);
  const double s_fwd = moving
      ? std::min(2.2, params.personal_sigma + params.velocity_scale * person.speed)
      : params.personal_sigma;
  const double s_lat = params.side_sigma * (1.0 + std::max(0.0, params.passing_bias_gain));
  const double max_s = std::max({s_fwd, params.rear_sigma, s_lat});
  return std::max(params.intimate_radius + 0.10, 3.0 * max_s);
}

unsigned char computePersonSocialCost(double wx, double wy,
                                      const SocialPerson2D& person,
                                      double robot_x, double robot_y, double robot_yaw,
                                      const SocialCostParams& params) {
  const double dx = wx - person.x;
  const double dy = wy - person.y;
  const double r = std::hypot(dx, dy);

  if (r <= params.intimate_radius) {
    return costmap_2d::LETHAL_OBSTACLE;
  }

  // Unit vector from robot to person defines consistent left/right passing sides
  // for both head-on and overtaking encounters.
  const double rpx = person.x - robot_x;
  const double rpy = person.y - robot_y;
  const double rp_dist = std::hypot(rpx, rpy);
  double ux = 0.0;
  double uy = 0.0;
  if (rp_dist > 0.05) {
    ux = rpx / rp_dist;
    uy = rpy / rp_dist;
  } else {
    ux = std::cos(robot_yaw);
    uy = std::sin(robot_yaw);
  }

  // Signed lateral offset along the robot's LEFT side of the person.
  const double lat_robot_left = dx * (-uy) + dy * ux;

  const double g = std::max(0.0, std::min(1.0, params.passing_bias_gain));
  double lateral_scale = 1.0;
  if (g > 1e-6 && (params.passing_side == 0 || params.passing_side == 1)) {
    // passing_side == 0 (left): penalize robot's right (lat_robot_left < 0).
    // passing_side == 1 (right): penalize robot's left (lat_robot_left > 0).
    const double sign_disc = (params.passing_side == 0) ? -1.0 : 1.0;
    const double alpha = 0.5 * (1.0 + std::tanh(sign_disc * lat_robot_left / 0.20));
    const double s_pos = 1.0 + g;
    const double s_neg = std::max(0.55, 1.0 - 0.35 * g);
    lateral_scale = s_neg + alpha * (s_pos - s_neg);
  }

  const bool moving = (!person.is_stationary && person.speed >= 0.10);
  double exponent = 0.0;
  if (moving) {
    const double ch = std::cos(person.heading);
    const double sh = std::sin(person.heading);
    const double lx = dx * ch + dy * sh;
    const double ly = -dx * sh + dy * ch;

    const double sigma_fwd = std::min(2.2, params.personal_sigma + params.velocity_scale * person.speed);
    const double sigma_x = std::max(0.05, (lx >= 0.0) ? sigma_fwd : params.rear_sigma);
    const double sigma_y = std::max(0.05, params.side_sigma * lateral_scale);
    exponent = -0.5 * ((lx * lx) / (sigma_x * sigma_x) + (ly * ly) / (sigma_y * sigma_y));
  } else {
    const double ax = dx * ux + dy * uy;
    const double ay = lat_robot_left;
    const double sigma_ax = std::max(0.05, params.personal_sigma);
    const double sigma_ay = std::max(0.05, params.side_sigma * lateral_scale);
    exponent = -0.5 * ((ax * ax) / (sigma_ax * sigma_ax) + (ay * ay) / (sigma_ay * sigma_ay));
  }

  const int cap = std::max(0, std::min(252, params.max_social_cost));
  const int val = static_cast<int>(std::lround(static_cast<double>(cap) * std::exp(exponent)));
  return static_cast<unsigned char>(std::max(0, std::min(cap, val)));
}

unsigned char computeTotalSocialCost(double wx, double wy,
                                     const std::vector<SocialPerson2D>& persons,
                                     const std::vector<GroupSpace2D>& groups,
                                     double robot_x, double robot_y, double robot_yaw,
                                     const SocialCostParams& params) {
  unsigned char max_cost = 0;
  for (const auto& person : persons) {
    const unsigned char c = computePersonSocialCost(
        wx, wy, person, robot_x, robot_y, robot_yaw, params);
    if (c == costmap_2d::LETHAL_OBSTACLE) {
      return costmap_2d::LETHAL_OBSTACLE;
    }
    if (c > max_cost) {
      max_cost = c;
    }
  }

  if (params.enable_group_space) {
    const int cap = std::max(0, std::min(252, params.max_social_cost));
    for (const auto& group : groups) {
      const double gx = wx - group.x;
      const double gy = wy - group.y;
      const double sigma = std::max(0.05, group.sigma);
      const double exponent = -0.5 * (gx * gx + gy * gy) / (sigma * sigma);
      const int gval = static_cast<int>(std::lround(static_cast<double>(cap) * std::exp(exponent)));
      const unsigned char clamped = static_cast<unsigned char>(std::max(0, std::min(cap, gval)));
      if (clamped > max_cost) {
        max_cost = clamped;
      }
    }
  }

  return max_cost;
}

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
  transformed_tracks_.clear();
  active_groups_.clear();
  has_last_bounds_ = false;
  current_ = true;
}

void AsymmetricSocialLayer::updateBounds(double robot_x, double robot_y, double robot_yaw,
                                         double* min_x, double* min_y,
                                         double* max_x, double* max_y) {
  std::lock_guard<std::mutex> lock(tracks_mutex_);

  // Touch previous bounds so moving/expired/disabled humans clear stale costs cleanly.
  if (has_last_bounds_) {
    expandBounds(last_min_x_, last_min_y_, min_x, min_y, max_x, max_y);
    expandBounds(last_max_x_, last_max_y_, min_x, min_y, max_x, max_y);
  }

  robot_x_ = robot_x;
  robot_y_ = robot_y;
  robot_yaw_ = robot_yaw;
  params_snapshot_ = paramsFromConfig(cfg_);
  transformed_tracks_.clear();
  active_groups_.clear();

  if (!enabled_) {
    has_last_bounds_ = false;
    return;
  }

  const ros::Time now = ros::Time::now();
  const double age = last_tracks_stamp_.isZero()
      ? std::numeric_limits<double>::infinity()
      : (now - last_tracks_stamp_).toSec();

  if (age < -0.5) {
    // Handle rosbag --loop / sim-time backward jump cleanly.
    active_tracks_.clear();
    has_last_bounds_ = false;
    return;
  }

  if (active_tracks_.empty() || age > cfg_.track_timeout) {
    has_last_bounds_ = false;
    return;
  }

  const std::string global_frame = layered_costmap_->getGlobalFrameID();
  const bool need_tf = (!tracks_frame_id_.empty() && tracks_frame_id_ != global_frame);

  geometry_msgs::TransformStamped tf_stamped;
  double tf_yaw = 0.0;
  if (need_tf) {
    if (tf_ == nullptr) {
      ROS_WARN_THROTTLE(2.0, "AsymmetricSocialLayer: tf_ buffer is null; cannot transform from %s to %s",
                        tracks_frame_id_.c_str(), global_frame.c_str());
      has_last_bounds_ = false;
      return;
    }
    try {
      tf_stamped = tf_->lookupTransform(global_frame, tracks_frame_id_, ros::Time(0), ros::Duration(0.1));
      tf_yaw = tf2::getYaw(tf_stamped.transform.rotation);
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(2.0, "AsymmetricSocialLayer TF error (%s -> %s): %s",
                        tracks_frame_id_.c_str(), global_frame.c_str(), ex.what());
      has_last_bounds_ = false;
      return;
    }
  }

  const double c_yaw = std::cos(tf_yaw);
  const double s_yaw = std::sin(tf_yaw);

  double new_min_x = std::numeric_limits<double>::infinity();
  double new_min_y = std::numeric_limits<double>::infinity();
  double new_max_x = -std::numeric_limits<double>::infinity();
  double new_max_y = -std::numeric_limits<double>::infinity();

  for (const auto& t : active_tracks_) {
    SocialPerson2D p;
    p.track_id = t.track_id;
    p.speed = t.speed;
    p.is_stationary = t.is_stationary;

    if (need_tf) {
      geometry_msgs::PointStamped pt_in, pt_out;
      pt_in.header.frame_id = tracks_frame_id_;
      pt_in.point = t.position;
      tf2::doTransform(pt_in, pt_out, tf_stamped);
      p.x = pt_out.point.x;
      p.y = pt_out.point.y;
      p.vx = t.velocity.x * c_yaw - t.velocity.y * s_yaw;
      p.vy = t.velocity.x * s_yaw + t.velocity.y * c_yaw;
      p.heading = t.heading + tf_yaw;
    } else {
      p.x = t.position.x;
      p.y = t.position.y;
      p.vx = t.velocity.x;
      p.vy = t.velocity.y;
      p.heading = t.heading;
    }

    transformed_tracks_.push_back(p);

    const double rad = personInfluenceRadius(p, params_snapshot_);
    new_min_x = std::min(new_min_x, p.x - rad);
    new_min_y = std::min(new_min_y, p.y - rad);
    new_max_x = std::max(new_max_x, p.x + rad);
    new_max_y = std::max(new_max_y, p.y + rad);
  }

  active_groups_ = computeGroupSpaces(transformed_tracks_, params_snapshot_);
  for (const auto& g : active_groups_) {
    const double grad = 3.0 * g.sigma;
    new_min_x = std::min(new_min_x, g.x - grad);
    new_min_y = std::min(new_min_y, g.y - grad);
    new_max_x = std::max(new_max_x, g.x + grad);
    new_max_y = std::max(new_max_y, g.y + grad);
  }

  if (!transformed_tracks_.empty()) {
    expandBounds(new_min_x, new_min_y, min_x, min_y, max_x, max_y);
    expandBounds(new_max_x, new_max_y, min_x, min_y, max_x, max_y);
    last_min_x_ = new_min_x;
    last_min_y_ = new_min_y;
    last_max_x_ = new_max_x;
    last_max_y_ = new_max_y;
    has_last_bounds_ = true;
  } else {
    has_last_bounds_ = false;
  }
}

void AsymmetricSocialLayer::updateCosts(costmap_2d::Costmap2D& master_grid,
                                        int min_i, int min_j,
                                        int max_i, int max_j) {
  std::lock_guard<std::mutex> lock(tracks_mutex_);
  if (!enabled_ || transformed_tracks_.empty()) {
    return;
  }

  const int size_x = static_cast<int>(master_grid.getSizeInCellsX());
  const int size_y = static_cast<int>(master_grid.getSizeInCellsY());
  const int start_i = std::max(0, min_i);
  const int start_j = std::max(0, min_j);
  const int end_i = std::min(size_x, max_i);
  const int end_j = std::min(size_y, max_j);

  std::vector<double> radii;
  radii.reserve(transformed_tracks_.size());
  for (const auto& p : transformed_tracks_) {
    radii.push_back(personInfluenceRadius(p, params_snapshot_));
  }

  for (int j = start_j; j < end_j; ++j) {
    for (int i = start_i; i < end_i; ++i) {
      const unsigned char old_cost = master_grid.getCost(i, j);
      if (old_cost == costmap_2d::NO_INFORMATION || old_cost == costmap_2d::LETHAL_OBSTACLE) {
        continue;
      }

      double wx = 0.0;
      double wy = 0.0;
      master_grid.mapToWorld(i, j, wx, wy);

      bool near_any = false;
      for (std::size_t idx = 0; idx < transformed_tracks_.size(); ++idx) {
        const double rad = radii[idx];
        if (std::abs(wx - transformed_tracks_[idx].x) <= rad &&
            std::abs(wy - transformed_tracks_[idx].y) <= rad) {
          near_any = true;
          break;
        }
      }
      if (!near_any && params_snapshot_.enable_group_space) {
        for (const auto& g : active_groups_) {
          const double grad = 3.0 * g.sigma;
          if (std::abs(wx - g.x) <= grad && std::abs(wy - g.y) <= grad) {
            near_any = true;
            break;
          }
        }
      }
      if (!near_any) {
        continue;
      }

      const unsigned char social_cost = computeTotalSocialCost(
          wx, wy, transformed_tracks_, active_groups_,
          robot_x_, robot_y_, robot_yaw_, params_snapshot_);
      if (social_cost > old_cost) {
        master_grid.setCost(i, j, social_cost);
      }
    }
  }
}

}  // namespace lite3_social_nav
