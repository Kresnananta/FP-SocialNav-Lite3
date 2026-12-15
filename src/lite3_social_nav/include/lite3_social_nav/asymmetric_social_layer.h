#ifndef LITE3_SOCIAL_NAV_ASYMMETRIC_SOCIAL_LAYER_H
#define LITE3_SOCIAL_NAV_ASYMMETRIC_SOCIAL_LAYER_H

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/cost_values.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/layered_costmap.h>
#include <dynamic_reconfigure/server.h>

#include <lite3_social_nav/AsymmetricSocialLayerConfig.h>
#include <lite3_social_nav/TrackedPersons.h>

namespace lite3_social_nav {

/**
 * @brief Pure parameter bundle for asymmetric proxemics cost computation.
 */
struct SocialCostParams {
  double intimate_radius = 0.45;
  double personal_sigma = 0.55;
  double rear_sigma = 0.40;
  double side_sigma = 0.50;
  double velocity_scale = 0.90;
  int max_social_cost = 200;
  int passing_side = 0;  // 0 = left, 1 = right, 2 = none
  double passing_bias_gain = 0.35;
  bool enable_group_space = true;
  double group_distance_threshold = 1.5;
};

/**
 * @brief Lightweight 2D representation of a tracked human in the costmap global frame.
 */
struct SocialPerson2D {
  std::uint32_t track_id = 0;
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double heading = 0.0;
  double speed = 0.0;
  bool is_stationary = true;
};

/**
 * @brief Isotropic interaction space centered between two nearby stationary people.
 */
struct GroupSpace2D {
  double x = 0.0;
  double y = 0.0;
  double sigma = 0.45;
};

/**
 * @brief Compute pairwise group interaction spaces among stationary people.
 */
std::vector<GroupSpace2D> computeGroupSpaces(const std::vector<SocialPerson2D>& persons,
                                             const SocialCostParams& params);

/**
 * @brief Compute conservative 3-sigma spatial influence radius (meters) for a person.
 */
double personInfluenceRadius(const SocialPerson2D& person, const SocialCostParams& params);

/**
 * @brief Compute asymmetric proxemics cost at world coordinate (wx, wy) for one person.
 */
unsigned char computePersonSocialCost(double wx, double wy,
                                      const SocialPerson2D& person,
                                      double robot_x, double robot_y, double robot_yaw,
                                      const SocialCostParams& params);

/**
 * @brief Compute combined social cost across all tracked humans and group interaction spaces.
 */
unsigned char computeTotalSocialCost(double wx, double wy,
                                     const std::vector<SocialPerson2D>& persons,
                                     const std::vector<GroupSpace2D>& groups,
                                     double robot_x, double robot_y, double robot_yaw,
                                     const SocialCostParams& params);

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

  std::vector<SocialPerson2D> transformed_tracks_;
  std::vector<GroupSpace2D> active_groups_;
  SocialCostParams params_snapshot_;
  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  double robot_yaw_ = 0.0;
  bool has_last_bounds_ = false;
  double last_min_x_ = 0.0;
  double last_min_y_ = 0.0;
  double last_max_x_ = 0.0;
  double last_max_y_ = 0.0;
};

}  // namespace lite3_social_nav

#endif  // LITE3_SOCIAL_NAV_ASYMMETRIC_SOCIAL_LAYER_H
