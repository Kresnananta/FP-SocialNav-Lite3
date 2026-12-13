#ifndef LITE3_SOCIAL_NAV_ASYMMETRIC_SOCIAL_LAYER_H
#define LITE3_SOCIAL_NAV_ASYMMETRIC_SOCIAL_LAYER_H

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/layered_costmap.h>
#include <dynamic_reconfigure/server.h>

#include <lite3_social_nav/AsymmetricSocialLayerConfig.h>
#include <lite3_social_nav/TrackedPersons.h>

namespace lite3_social_nav {

/**
 * @brief Asymmetric proxemics costmap layer supporting left-passing bias and group spaces.
 */
class AsymmetricSocialLayer : public costmap_2d::Layer {
public:
  AsymmetricSocialLayer() = default;
  ~AsymmetricSocialLayer() override = default;

  void onInitialize() override;
  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double* min_x, double* min_y, double* max_x, double* max_y) override;
  void updateCosts(costmap_2d::Costmap2D& master_grid,
                   int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  void matchSize() override;

private:
  void tracksCallback(const lite3_social_nav::TrackedPersons::ConstPtr& msg);
  void reconfigureCB(lite3_social_nav::AsymmetricSocialLayerConfig& config, uint32_t level);

  ros::Subscriber tracks_sub_;
  std::mutex tracks_mutex_;
  std::vector<lite3_social_nav::TrackedPerson> active_tracks_;
  ros::Time last_tracks_stamp_;
  std::string tracks_frame_id_;

  std::unique_ptr<dynamic_reconfigure::Server<lite3_social_nav::AsymmetricSocialLayerConfig>> dsrv_;
  lite3_social_nav::AsymmetricSocialLayerConfig cfg_;
};

}  // namespace lite3_social_nav

#endif  // LITE3_SOCIAL_NAV_ASYMMETRIC_SOCIAL_LAYER_H
