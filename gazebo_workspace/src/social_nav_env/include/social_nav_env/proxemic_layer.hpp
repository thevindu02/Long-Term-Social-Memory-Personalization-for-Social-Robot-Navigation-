#ifndef SOCIAL_NAV_ENV__PROXEMIC_LAYER_HPP_
#define SOCIAL_NAV_ENV__PROXEMIC_LAYER_HPP_

#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "std_msgs/msg/string.hpp"
#include "hunav_msgs/msg/agents.hpp"

namespace social_nav_env
{

/**
 * @class ProxemicLayer
 * @brief Identity-aware layered costmap plugin (Lu, Hershberger & Smart, IROS 2014).
 *
 * Inflates soft traversal costs ONLY around detected/tracked humans from /human_states
 * according to per-identity target distances d_hat_u received on /proxemic_targets,
 * with optional anisotropic front/rear sector scaling (Torta et al. 2013; Neggers et al. 2022).
 * Walls and narrow doorways are NOT inflated by this layer.
 */
class ProxemicLayer : public nav2_costmap_2d::Layer
{
public:
  ProxemicLayer();
  ~ProxemicLayer() override = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void reset() override;
  bool isClearable() override { return false; }

private:
  struct TrackedHuman
  {
    std::string name;
    double x;
    double y;
    double yaw;
    double d_hat;
  };

  void agentsCallback(const hunav_msgs::msg::Agents::SharedPtr msg);
  void targetsCallback(const std_msgs::msg::String::SharedPtr msg);
  void parseTargetsJson(const std::string & data);
  double lookupTargetDistanceLocked(const std::string & agent_name) const;

  rclcpp::Subscription<hunav_msgs::msg::Agents>::SharedPtr agents_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr targets_sub_;

  mutable std::mutex mutex_;
  hunav_msgs::msg::Agents::SharedPtr latest_agents_;
  std::vector<TrackedHuman> transformed_humans_;

  bool runtime_enabled_{true};
  double default_d_hat_{0.0};
  double outer_margin_{0.35};
  double contact_radius_{0.58};
  int max_proxemic_cost_{235};
  int boundary_cost_{185};
  double front_scale_{1.10};
  double rear_scale_{1.10};

  std::unordered_map<std::string, double> per_agent_d_hat_;
  double prev_min_x_{1e9};
  double prev_min_y_{1e9};
  double prev_max_x_{-1e9};
  double prev_max_y_{-1e9};
  bool had_bounds_{false};
};

}  // namespace social_nav_env

#endif  // SOCIAL_NAV_ENV__PROXEMIC_LAYER_HPP_
