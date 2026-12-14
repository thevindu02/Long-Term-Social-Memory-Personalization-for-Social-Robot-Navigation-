#include "social_nav_env/proxemic_layer.hpp"

#include <algorithm>
#include <cmath>
#include <regex>

#include "nav2_costmap_2d/costmap_math.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace social_nav_env
{

namespace
{
inline double wrapToPi(double a)
{
  while (a <= -M_PI) {
    a += 2.0 * M_PI;
  }
  while (a > M_PI) {
    a -= 2.0 * M_PI;
  }
  return a;
}
}  // namespace

ProxemicLayer::ProxemicLayer()
{
}

void ProxemicLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock lifecycle node in ProxemicLayer::onInitialize");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("default_d_hat", rclcpp::ParameterValue(0.0));
  declareParameter("outer_margin", rclcpp::ParameterValue(0.35));
  declareParameter("contact_radius", rclcpp::ParameterValue(0.58));
  declareParameter("max_proxemic_cost", rclcpp::ParameterValue(235));
  declareParameter("boundary_cost", rclcpp::ParameterValue(185));
  declareParameter("front_scale", rclcpp::ParameterValue(1.10));
  declareParameter("rear_scale", rclcpp::ParameterValue(1.10));

  node->get_parameter(name_ + "." + "enabled", enabled_);
  node->get_parameter(name_ + "." + "default_d_hat", default_d_hat_);
  node->get_parameter(name_ + "." + "outer_margin", outer_margin_);
  node->get_parameter(name_ + "." + "contact_radius", contact_radius_);
  node->get_parameter(name_ + "." + "max_proxemic_cost", max_proxemic_cost_);
  node->get_parameter(name_ + "." + "boundary_cost", boundary_cost_);
  node->get_parameter(name_ + "." + "front_scale", front_scale_);
  node->get_parameter(name_ + "." + "rear_scale", rear_scale_);

  max_proxemic_cost_ = std::clamp(max_proxemic_cost_, 1, 252);
  boundary_cost_ = std::clamp(boundary_cost_, 1, max_proxemic_cost_);

  agents_sub_ = node->create_subscription<hunav_msgs::msg::Agents>(
    "/human_states", rclcpp::SensorDataQoS(),
    std::bind(&ProxemicLayer::agentsCallback, this, std::placeholders::_1));

  rclcpp::QoS latched_qos(1);
  latched_qos.transient_local().reliable();
  targets_sub_ = node->create_subscription<std_msgs::msg::String>(
    "/proxemic_targets", latched_qos,
    std::bind(&ProxemicLayer::targetsCallback, this, std::placeholders::_1));

  current_ = true;
  RCLCPP_INFO(
    logger_,
    "ProxemicLayer [%s] initialized (default_d_hat=%.2f, outer_margin=%.2f, max_cost=%d)",
    name_.c_str(), default_d_hat_, outer_margin_, max_proxemic_cost_);
}

void ProxemicLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_agents_.reset();
  transformed_humans_.clear();
  had_bounds_ = false;
  current_ = true;
}

void ProxemicLayer::agentsCallback(const hunav_msgs::msg::Agents::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_agents_ = msg;
}

void ProxemicLayer::targetsCallback(const std_msgs::msg::String::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  parseTargetsJson(msg->data);
}

void ProxemicLayer::parseTargetsJson(const std::string & data)
{
  // Lightweight dependency-free parser for JSON payloads such as:
  // {"enabled": true, "default_d_hat": 1.2, "front_scale": 1.15, "rear_scale": 1.1,
  //  "agents": {"agent1": {"d_hat": 1.35, "v_hat": 0.25}}}
  static const std::regex re_enabled("\"enabled\"\\s*:\\s*(true|false)");
  static const std::regex re_default_d("\"default_d_hat\"\\s*:\\s*([0-9]+(?:\\.[0-9]+)?)");
  static const std::regex re_front("\"front_scale\"\\s*:\\s*([0-9]+(?:\\.[0-9]+)?)");
  static const std::regex re_rear("\"rear_scale\"\\s*:\\s*([0-9]+(?:\\.[0-9]+)?)");
  static const std::regex re_agent_obj(
    "\"(agent[0-9A-Za-z_]*)\"\\s*:\\s*\\{[^\\}]*?\"d_hat\"\\s*:\\s*([0-9]+(?:\\.[0-9]+)?)");
  static const std::regex re_agent_num(
    "\"(agent[0-9A-Za-z_]*)\"\\s*:\\s*([0-9]+(?:\\.[0-9]+)?)");

  std::smatch m;
  if (std::regex_search(data, m, re_enabled)) {
    runtime_enabled_ = (m[1].str() == "true");
  }
  if (std::regex_search(data, m, re_default_d)) {
    default_d_hat_ = std::stod(m[1].str());
  }
  if (std::regex_search(data, m, re_front)) {
    front_scale_ = std::max(0.8, std::stod(m[1].str()));
  }
  if (std::regex_search(data, m, re_rear)) {
    rear_scale_ = std::max(0.8, std::stod(m[1].str()));
  }

  per_agent_d_hat_.clear();
  for (auto it = std::sregex_iterator(data.begin(), data.end(), re_agent_obj);
       it != std::sregex_iterator(); ++it)
  {
    per_agent_d_hat_[(*it)[1].str()] = std::stod((*it)[2].str());
  }
  for (auto it = std::sregex_iterator(data.begin(), data.end(), re_agent_num);
       it != std::sregex_iterator(); ++it)
  {
    const std::string key = (*it)[1].str();
    if (per_agent_d_hat_.find(key) == per_agent_d_hat_.end()) {
      per_agent_d_hat_[key] = std::stod((*it)[2].str());
    }
  }
}

double ProxemicLayer::lookupTargetDistanceLocked(const std::string & agent_name) const
{
  auto it = per_agent_d_hat_.find(agent_name);
  if (it != per_agent_d_hat_.end()) {
    return it->second;
  }
  return default_d_hat_;
}

void ProxemicLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<std::mutex> lock(mutex_);
  transformed_humans_.clear();

  // Always include previous frame's bounds so cleared regions get refreshed
  if (had_bounds_) {
    *min_x = std::min(*min_x, prev_min_x_);
    *min_y = std::min(*min_y, prev_min_y_);
    *max_x = std::max(*max_x, prev_max_x_);
    *max_y = std::max(*max_y, prev_max_y_);
    had_bounds_ = false;
  }

  if (!enabled_ || !runtime_enabled_ || !latest_agents_ || latest_agents_->agents.empty()) {
    return;
  }

  const std::string global_frame = layered_costmap_->getGlobalFrameID();
  std::string src_frame = latest_agents_->header.frame_id;
  if (src_frame.empty()) {
    src_frame = "map";
  }

  geometry_msgs::msg::TransformStamped tf_stamped;
  bool need_tf = (src_frame != global_frame);
  if (need_tf) {
    try {
      tf_stamped = tf_->lookupTransform(global_frame, src_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "ProxemicLayer TF lookup (%s -> %s) failed: %s",
        src_frame.c_str(), global_frame.c_str(), ex.what());
      return;
    }
  }

  double cur_min_x = 1e9;
  double cur_min_y = 1e9;
  double cur_max_x = -1e9;
  double cur_max_y = -1e9;
  const double max_aniso = std::max({1.0, front_scale_, rear_scale_});

  for (const auto & ag : latest_agents_->agents) {
    double d_hat = lookupTargetDistanceLocked(ag.name);
    if (d_hat <= 0.05) {
      continue;
    }

    double hx = ag.position.position.x;
    double hy = ag.position.position.y;
    double hyaw = ag.yaw;

    if (need_tf) {
      geometry_msgs::msg::PoseStamped p_in, p_out;
      p_in.header.frame_id = src_frame;
      p_in.pose = ag.position;
      tf2::Quaternion q_in;
      q_in.setRPY(0.0, 0.0, ag.yaw);
      p_in.pose.orientation = tf2::toMsg(q_in);
      tf2::doTransform(p_in, p_out, tf_stamped);
      hx = p_out.pose.position.x;
      hy = p_out.pose.position.y;
      hyaw = tf2::getYaw(p_out.pose.orientation);
    }

    transformed_humans_.push_back(TrackedHuman{ag.name, hx, hy, hyaw, d_hat});

    const double reach = (d_hat + outer_margin_) * max_aniso + 0.10;
    cur_min_x = std::min(cur_min_x, hx - reach);
    cur_min_y = std::min(cur_min_y, hy - reach);
    cur_max_x = std::max(cur_max_x, hx + reach);
    cur_max_y = std::max(cur_max_y, hy + reach);
  }

  if (!transformed_humans_.empty()) {
    *min_x = std::min(*min_x, cur_min_x);
    *min_y = std::min(*min_y, cur_min_y);
    *max_x = std::max(*max_x, cur_max_x);
    *max_y = std::max(*max_y, cur_max_y);
    prev_min_x_ = cur_min_x;
    prev_min_y_ = cur_min_y;
    prev_max_x_ = cur_max_x;
    prev_max_y_ = cur_max_y;
    had_bounds_ = true;
  }
}

void ProxemicLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_ || !runtime_enabled_ || transformed_humans_.empty()) {
    return;
  }

  const double res = master_grid.getResolution();
  const double max_aniso = std::max({1.0, front_scale_, rear_scale_});

  for (const auto & h : transformed_humans_) {
    const double r_outer_max = (h.d_hat + outer_margin_) * max_aniso;
    int h_min_i, h_min_j, h_max_i, h_max_j;
    master_grid.worldToMapEnforceBounds(
      h.x - r_outer_max, h.y - r_outer_max, h_min_i, h_min_j);
    master_grid.worldToMapEnforceBounds(
      h.x + r_outer_max, h.y + r_outer_max, h_max_i, h_max_j);

    const int i0 = std::max(min_i, h_min_i);
    const int j0 = std::max(min_j, h_min_j);
    const int i1 = std::min(max_i, h_max_i + 1);
    const int j1 = std::min(max_j, h_max_j + 1);

    for (int j = j0; j < j1; ++j) {
      for (int i = i0; i < i1; ++i) {
        unsigned char old_cost = master_grid.getCost(i, j);
        if (old_cost == nav2_costmap_2d::NO_INFORMATION ||
            old_cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        {
          continue;
        }

        double wx, wy;
        master_grid.mapToWorld(i, j, wx, wy);
        const double dx = wx - h.x;
        const double dy = wy - h.y;
        const double r = std::hypot(dx, dy);

        // Direction-dependent (anisotropic) scale factor in human's frame:
        // frontal (|bearing| <= 60 deg) and rear (|bearing| >= 135 deg) gently elongated
        double dir_scale = 1.0;
        if (r > res) {
          const double rel = std::abs(wrapToPi(std::atan2(dy, dx) - h.yaw));
          if (rel <= (M_PI / 3.0)) {
            const double w = 0.5 * (1.0 + std::cos(3.0 * rel));
            dir_scale = 1.0 + (front_scale_ - 1.0) * w;
          } else if (rel >= (3.0 * M_PI / 4.0)) {
            const double w = (rel - 3.0 * M_PI / 4.0) / (M_PI / 4.0);
            dir_scale = 1.0 + (rear_scale_ - 1.0) * std::clamp(w, 0.0, 1.0);
          }
        }

        const double d_eff = h.d_hat * dir_scale;
        const double r_outer = d_eff + outer_margin_;
        if (r >= r_outer) {
          continue;
        }

        int new_cost = 0;
        if (r <= contact_radius_) {
          new_cost = max_proxemic_cost_;
        } else if (r <= d_eff) {
          const double t = (r - contact_radius_) / std::max(1e-3, d_eff - contact_radius_);
          new_cost = static_cast<int>(std::round(
            max_proxemic_cost_ - t * (max_proxemic_cost_ - boundary_cost_)));
        } else {
          const double t = (r - d_eff) / std::max(1e-3, outer_margin_);
          const double smooth = (1.0 - t) * (1.0 - t);
          new_cost = static_cast<int>(std::round(boundary_cost_ * smooth));
        }

        if (new_cost > static_cast<int>(old_cost)) {
          master_grid.setCost(i, j, static_cast<unsigned char>(std::min(252, new_cost)));
        }
      }
    }
  }
}

}  // namespace social_nav_env

PLUGINLIB_EXPORT_CLASS(social_nav_env::ProxemicLayer, nav2_costmap_2d::Layer)
