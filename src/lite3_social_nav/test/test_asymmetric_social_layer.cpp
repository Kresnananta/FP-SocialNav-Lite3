#include <cmath>
#include <gtest/gtest.h>

#include "lite3_social_nav/asymmetric_social_layer.h"

namespace lite3_social_nav {
namespace {

TEST(AsymmetricSocialLayerTest, IntimateZoneIsLethal) {
  SocialCostParams params;
  params.intimate_radius = 0.45;
  params.max_social_cost = 200;

  SocialPerson2D p;
  p.x = 2.0;
  p.y = 0.0;
  p.is_stationary = true;

  EXPECT_EQ(computePersonSocialCost(2.0, 0.0, p, 0.0, 0.0, 0.0, params),
            costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(computePersonSocialCost(2.44, 0.0, p, 0.0, 0.0, 0.0, params),
            costmap_2d::LETHAL_OBSTACLE);

  const unsigned char just_outside =
      computePersonSocialCost(2.50, 0.0, p, 0.0, 0.0, 0.0, params);
  EXPECT_LE(just_outside, static_cast<unsigned char>(params.max_social_cost));
  EXPECT_LT(just_outside, costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_GT(just_outside, 0);
}

TEST(AsymmetricSocialLayerTest, ForwardElongationExceedsRear) {
  SocialCostParams params;
  params.intimate_radius = 0.45;
  params.personal_sigma = 0.55;
  params.rear_sigma = 0.40;
  params.velocity_scale = 0.90;
  params.max_social_cost = 200;

  SocialPerson2D p;
  p.x = 3.0;
  p.y = 0.0;
  p.vx = -0.8;
  p.vy = 0.0;
  p.speed = 0.8;
  p.heading = M_PI;
  p.is_stationary = false;

  // 1.0 m in front of person (toward robot at x=2.0) vs 1.0 m behind person (x=4.0)
  const unsigned char front_cost =
      computePersonSocialCost(2.0, 0.0, p, 0.0, 0.0, 0.0, params);
  const unsigned char rear_cost =
      computePersonSocialCost(4.0, 0.0, p, 0.0, 0.0, 0.0, params);

  EXPECT_GT(front_cost, rear_cost);
  EXPECT_LT(front_cost, costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
}

TEST(AsymmetricSocialLayerTest, LeftPassingBiasHeadOn) {
  SocialCostParams params;
  params.passing_side = 0;  // left (Indonesia)
  params.passing_bias_gain = 0.35;
  params.max_social_cost = 200;

  // Robot at (0, 0) facing +x; head-on human at (3, 0) walking -x toward robot.
  SocialPerson2D p;
  p.x = 3.0;
  p.y = 0.0;
  p.vx = -0.8;
  p.vy = 0.0;
  p.speed = 0.8;
  p.heading = M_PI;
  p.is_stationary = false;

  // Robot's left is +y (3.0, +0.75); robot's right is -y (3.0, -0.75).
  // Left-passing convention must penalize robot's right more so planner goes left (+y).
  const unsigned char robot_left_cost =
      computePersonSocialCost(3.0, 0.75, p, 0.0, 0.0, 0.0, params);
  const unsigned char robot_right_cost =
      computePersonSocialCost(3.0, -0.75, p, 0.0, 0.0, 0.0, params);

  EXPECT_GT(robot_right_cost, robot_left_cost);
}

TEST(AsymmetricSocialLayerTest, LeftPassingBiasOvertaking) {
  SocialCostParams params;
  params.passing_side = 0;  // left (Indonesia)
  params.passing_bias_gain = 0.35;
  params.max_social_cost = 200;

  // Robot at (0, 0) facing +x; overtaken human at (2, 0) walking slowly +x.
  SocialPerson2D p;
  p.x = 2.0;
  p.y = 0.0;
  p.vx = 0.3;
  p.vy = 0.0;
  p.speed = 0.3;
  p.heading = 0.0;
  p.is_stationary = false;

  // Robot's left is still +y; robot's right is still -y.
  const unsigned char robot_left_cost =
      computePersonSocialCost(2.0, 0.75, p, 0.0, 0.0, 0.0, params);
  const unsigned char robot_right_cost =
      computePersonSocialCost(2.0, -0.75, p, 0.0, 0.0, 0.0, params);

  EXPECT_GT(robot_right_cost, robot_left_cost);
}

TEST(AsymmetricSocialLayerTest, RightAndNonePassingModes) {
  SocialCostParams params;
  params.passing_bias_gain = 0.35;
  params.max_social_cost = 200;

  SocialPerson2D p;
  p.x = 3.0;
  p.y = 0.0;
  p.vx = -0.6;
  p.vy = 0.0;
  p.speed = 0.6;
  p.heading = M_PI;
  p.is_stationary = false;

  params.passing_side = 1;  // right
  const unsigned char right_mode_left =
      computePersonSocialCost(3.0, 0.75, p, 0.0, 0.0, 0.0, params);
  const unsigned char right_mode_right =
      computePersonSocialCost(3.0, -0.75, p, 0.0, 0.0, 0.0, params);
  EXPECT_GT(right_mode_left, right_mode_right);

  params.passing_side = 2;  // none (symmetric)
  const unsigned char none_mode_left =
      computePersonSocialCost(3.0, 0.75, p, 0.0, 0.0, 0.0, params);
  const unsigned char none_mode_right =
      computePersonSocialCost(3.0, -0.75, p, 0.0, 0.0, 0.0, params);
  EXPECT_EQ(none_mode_left, none_mode_right);
}

TEST(AsymmetricSocialLayerTest, StaticHumanApproachWithLeftBias) {
  SocialCostParams params;
  params.passing_side = 0;
  params.passing_bias_gain = 0.35;
  params.max_social_cost = 200;

  SocialPerson2D p;
  p.x = 2.0;
  p.y = 0.0;
  p.is_stationary = true;
  p.speed = 0.0;

  // Front/rear distances for stationary human use isotropic personal_sigma
  const unsigned char front_cost =
      computePersonSocialCost(1.30, 0.0, p, 0.0, 0.0, 0.0, params);
  const unsigned char rear_cost =
      computePersonSocialCost(2.70, 0.0, p, 0.0, 0.0, 0.0, params);
  EXPECT_EQ(front_cost, rear_cost);

  // Left-passing bias still applies relative to robot approach
  const unsigned char left_cost =
      computePersonSocialCost(2.0, 0.75, p, 0.0, 0.0, 0.0, params);
  const unsigned char right_cost =
      computePersonSocialCost(2.0, -0.75, p, 0.0, 0.0, 0.0, params);
  EXPECT_GT(right_cost, left_cost);
}

TEST(AsymmetricSocialLayerTest, GroupInteractionSpaceBridge) {
  SocialCostParams params;
  params.enable_group_space = true;
  params.group_distance_threshold = 1.5;
  params.max_social_cost = 200;

  SocialPerson2D p1;
  p1.track_id = 1;
  p1.x = 2.0;
  p1.y = -0.6;
  p1.is_stationary = true;

  SocialPerson2D p2;
  p2.track_id = 2;
  p2.x = 2.0;
  p2.y = 0.6;
  p2.is_stationary = true;

  const std::vector<SocialPerson2D> persons{p1, p2};
  const auto groups = computeGroupSpaces(persons, params);
  ASSERT_EQ(groups.size(), 1u);
  EXPECT_NEAR(groups[0].x, 2.0, 1e-6);
  EXPECT_NEAR(groups[0].y, 0.0, 1e-6);

  const unsigned char with_group =
      computeTotalSocialCost(2.0, 0.0, persons, groups, 0.0, 0.0, 0.0, params);

  params.enable_group_space = false;
  const auto no_groups = computeGroupSpaces(persons, params);
  EXPECT_TRUE(no_groups.empty());
  const unsigned char without_group =
      computeTotalSocialCost(2.0, 0.0, persons, no_groups, 0.0, 0.0, 0.0, params);

  EXPECT_GT(with_group, without_group);
  EXPECT_LE(with_group, static_cast<unsigned char>(params.max_social_cost));

  // People farther apart than threshold should not form a group
  params.enable_group_space = true;
  SocialPerson2D p3 = p2;
  p3.y = 1.5;  // separation 2.1 m > 1.5 m
  EXPECT_TRUE(computeGroupSpaces({p1, p3}, params).empty());
}

TEST(AsymmetricSocialLayerTest, CostNeverExceedsInscribedOutsideIntimate) {
  SocialCostParams params;
  params.intimate_radius = 0.45;
  params.max_social_cost = 252;  // worst-case allowed setting
  params.passing_bias_gain = 1.0;

  SocialPerson2D p1;
  p1.x = 2.0;
  p1.y = 0.0;
  p1.vx = -1.2;
  p1.speed = 1.2;
  p1.heading = M_PI;
  p1.is_stationary = false;

  SocialPerson2D p2;
  p2.x = 2.0;
  p2.y = 1.0;
  p2.is_stationary = true;

  SocialPerson2D p3;
  p3.x = 2.0;
  p3.y = -0.2;
  p3.is_stationary = true;

  const std::vector<SocialPerson2D> persons{p1, p2, p3};
  const auto groups = computeGroupSpaces(persons, params);

  for (double wx = -0.5; wx <= 4.5; wx += 0.1) {
    for (double wy = -2.0; wy <= 2.5; wy += 0.1) {
      bool in_intimate = false;
      for (const auto& p : persons) {
        if (std::hypot(wx - p.x, wy - p.y) <= params.intimate_radius) {
          in_intimate = true;
          break;
        }
      }
      const unsigned char c =
          computeTotalSocialCost(wx, wy, persons, groups, 0.0, 0.0, 0.0, params);
      if (in_intimate) {
        EXPECT_EQ(c, costmap_2d::LETHAL_OBSTACLE);
      } else {
        EXPECT_LT(c, costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
      }
    }
  }
}

}  // namespace
}  // namespace lite3_social_nav

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
