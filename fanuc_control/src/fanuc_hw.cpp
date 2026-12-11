#include "fanuc_control/fanuc_hw.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace fanuc
{
namespace
{
void to_lower_inplace(std::string & text)
{
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
}

std::string get_hw_param(
  const hardware_interface::HardwareInfo & info, const std::string & key,
  const std::string & fallback = "")
{
  const auto it = info.hardware_parameters.find(key);
  if (it == info.hardware_parameters.end()) {
    return fallback;
  }
  return it->second;
}
}  // namespace

JointComms::JointComms() : Node("fanuc_hw")
{
  cmd_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/cmd_j_pos", 10);
  fb_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/fb_j_pos", 10);
  cart_fb_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/fb_c_pos", 10);
}

CallbackReturn FanucHw::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  RCLCPP_INFO(logger_, "init fanuc_hw");
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  std::string ro = get_hw_param(info_, "read_only", "false");
  to_lower_inplace(ro);
  RCLCPP_INFO_STREAM(logger_, "\n RO::" << ro);
  read_only_ = (ro == "true");
  if (read_only_) {
    RCLCPP_INFO_STREAM(
      logger_,
      "\n read only mode active. the robot can be moved from this hardware interface ");
  }

  std::string rmi = get_hw_param(info_, "use_rmi", "false");
  to_lower_inplace(rmi);
  useRMI_ = (rmi == "true");

  if (useRMI_) {
    RCLCPP_INFO_STREAM(logger_, "\n Using RMI to control the robot !   ");
  } else {
    RCLCPP_INFO_STREAM(logger_, "\n Using Ethernet/IP to control the robot !   ");
  }

  try {
    flag_register_ = std::stoi(get_hw_param(info_, "flag_register", "1"));
    // cmd_pos_register: older name of target_pr, still accepted; target_pr wins if both are set.
    std::string pr = get_hw_param(info_, "target_pr");
    if (pr.empty()) {
      pr = get_hw_param(info_, "cmd_pos_register", "2");
    }
    target_pr_ = std::stoi(pr);
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "flag_register and target_pr must be integers");
    return CallbackReturn::ERROR;
  }
  if (flag_register_ < 1 || target_pr_ < 1) {
    RCLCPP_ERROR(logger_, "flag_register and target_pr must be >= 1");
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "TP program flag R[%d], target PR[%d]", flag_register_, target_pr_);

  try {
    external_motion_threshold_ =
      std::stod(get_hw_param(info_, "external_motion_threshold", "0.02"));
  } catch (const std::exception &) {
    RCLCPP_ERROR(logger_, "external_motion_threshold must be a number (rad)");
    return CallbackReturn::ERROR;
  }

  const std::string robot_ip = get_hw_param(info_, "robot_ip");
  RCLCPP_INFO_STREAM(logger_, "\n\n\nIP : " << robot_ip << "\n\n\n\n ");

  if (useRMI_) {
    if (!rmi_driver_.init(robot_ip, 6)) {
      RCLCPP_ERROR_STREAM(logger_, "RMI non initialized. Robot ip: " << robot_ip);
    }
    RCLCPP_INFO_STREAM(logger_, "RMI  initialized. Robot ip: " << robot_ip);
  } else {
    EIP_driver_ = std::make_shared<fanuc_eth_ip>(robot_ip);
    if (!EIP_driver_->connected()) {
      RCLCPP_ERROR_STREAM(logger_, "No EtherNet/IP connection to " << robot_ip);
      return CallbackReturn::ERROR;
    }
    EIP_driver_->set_registers(flag_register_, target_pr_);
    RCLCPP_INFO_STREAM(logger_, "Initialized EIP driver at ip: " << robot_ip);
    RCLCPP_INFO(
      logger_, "Joint commands go to PR[%d] while R[%d]=1; the TP program on the controller "
      "must use the same registers.", target_pr_, flag_register_);
  }

  std::vector<double> j_pos = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  joint_position_.resize(6, 0.0);
  joint_position_prev_.resize(6, 0.0);
  joint_velocities_.resize(6, 0.0);
  joint_position_command_.resize(6, 0.0);

  joint_names_.resize(joint_position_.size());
  for (size_t j = 0; j < joint_position_.size(); ++j) {
    joint_names_.at(j) = info_.joints[j].name;
    RCLCPP_DEBUG_STREAM(logger_, info_.joints[j].name);
  }

  if (useRMI_) {
    j_pos = rmi_driver_.getPosition();
    for (size_t i = 0; i < j_pos.size(); i++) {
      RCLCPP_WARN_STREAM(logger_, j_pos.at(i));
    }
  } else {
    // Read only here. PR and flag writes happen in on_activate(), and never in read_only.
    j_pos = EIP_driver_->get_current_joint_pos();
    if (j_pos.size() != 6) {
      RCLCPP_ERROR(logger_, "Could not read the current joint position (CURJPOS)");
      return CallbackReturn::ERROR;
    }
  }

  for (size_t i = 0; i < joint_position_.size(); i++) {
    joint_position_command_.at(i) = j_pos.at(i);
    joint_position_.at(i) = j_pos.at(i);
    joint_position_prev_.at(i) = j_pos.at(i);
  }

  if (useRMI_) {
    rmi_driver_.setTargetPosition(joint_position_command_);
  }

  comms_ = std::make_shared<JointComms>();
  if (auto exec = params.executor.lock()) {
    exec->add_node(comms_);
  } else {
    executor_.add_node(comms_);
    std::thread([this]() { executor_.spin(); }).detach();
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn FanucHw::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (useRMI_ || read_only_) {
    return CallbackReturn::SUCCESS;
  }
  // Same order as before: target PR = current pose first, then the run flag, so the
  // TP program never sees the flag with a stale target.
  const auto j = EIP_driver_->get_current_joint_pos();
  if (j.size() != 6 || !EIP_driver_->write_pos_register(j)) {
    RCLCPP_ERROR(logger_, "on_activate: could not set PR[%d] to the current pose", target_pr_);
    return CallbackReturn::ERROR;
  }
  joint_position_command_ = j;
  last_cmd_.clear();
  stale_cmd_.clear();
  if (!EIP_driver_->write_register(StatusEnum::Ros)) {
    RCLCPP_ERROR(logger_, "on_activate: could not write R[%d] = 1", flag_register_);
    return CallbackReturn::ERROR;
  }
  flag_set_ = true;
  RCLCPP_INFO(logger_, "PR[%d] = current pose, R[%d] = 1", target_pr_, flag_register_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn FanucHw::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!useRMI_ && flag_set_) {
    if (EIP_driver_->write_register(StatusEnum::Inactive)) {
      RCLCPP_INFO(logger_, "R[%d] = 0", flag_register_);
    } else {
      RCLCPP_ERROR(logger_, "on_deactivate: could not clear R[%d]; clear it on the pendant", flag_register_);
    }
    flag_set_ = false;
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> FanucHw::export_state_interfaces()
{
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < 6; ++i) {
    state_interfaces.emplace_back(info_.joints[i].name, "position", &joint_position_[i]);
  }
  for (size_t i = 0; i < 6; ++i) {
    state_interfaces.emplace_back(info_.joints[i].name, "velocity", &joint_velocities_[i]);
  }
  return state_interfaces;
#pragma GCC diagnostic pop
}

std::vector<hardware_interface::CommandInterface> FanucHw::export_command_interfaces()
{
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < 6; ++i) {
    command_interfaces.emplace_back(info_.joints[i].name, "position", &joint_position_command_[i]);
  }
  return command_interfaces;
#pragma GCC diagnostic pop
}

return_type FanucHw::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const auto begin = std::chrono::steady_clock::now();
  std::vector<double> jp(6, 0.0);
  std::vector<double> cp(6, 0.0);

  if (useRMI_) {
    jp = rmi_driver_.getPosition();

    rclcpp::Rate rate2(100);
    while (!rmi_driver_.instruction_parsed_ && rclcpp::ok()) {
      rate2.sleep();
    }
    rmi_driver_.instruction_parsed_ = false;
  } else {
    jp = EIP_driver_->get_current_joint_pos();
    if (jp.size() != 6) {
      RCLCPP_ERROR(logger_, "read: CURJPOS failed");
      return return_type::ERROR;
    }
    cp = EIP_driver_->get_current_pose();
  }

  const double dt = period.seconds();
  for (size_t j = 0; j < joint_position_command_.size(); ++j) {
    joint_position_[j] = jp[j];
    joint_velocities_[j] = (dt > 0.0) ? (jp[j] - joint_position_prev_[j]) / dt : 0.0;
    joint_position_prev_[j] = jp[j];
    RCLCPP_DEBUG_STREAM(logger_, jp[j]);
  }

  {
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = comms_->get_clock()->now();
    msg.name = joint_names_;
    msg.position = joint_position_;
    msg.velocity = joint_velocities_;
    comms_->fb_pub_->publish(msg);
  }
  {
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = comms_->get_clock()->now();
    msg.name = {"x", "y", "z", "Rx", "Ry", "Rz"};
    msg.position = cp;
    comms_->cart_fb_pub_->publish(msg);
  }

  const auto end = std::chrono::steady_clock::now();
  RCLCPP_DEBUG_STREAM(
    logger_, "READ time:  = "
               << std::chrono::duration_cast<std::chrono::microseconds>(end - begin).count()
               << "[microseconds]");

  return return_type::OK;
}

namespace
{
double max_abs_diff(const std::vector<double> & a, const std::vector<double> & b)
{
  double d = 0.0;
  for (size_t i = 0; i < a.size() && i < b.size(); ++i) {
    d = std::max(d, std::abs(a[i] - b[i]));
  }
  return d;
}
}  // namespace

bool FanucHw::external_motion(const std::vector<double> & cmd)
{
  constexpr double kSameCmd = 1e-6;  // rad: the controller wrote the same command again

  if (!stale_cmd_.empty()) {
    if (max_abs_diff(cmd, stale_cmd_) < kSameCmd) {
      return true;  // still the stale command: keep holding the measured pose
    }
    RCLCPP_INFO(logger_, "New command after external motion, following ROS again");
    stale_cmd_.clear();
    last_cmd_.clear();
  }

  const double dist = max_abs_diff(cmd, joint_position_);
  if (last_cmd_.empty() || max_abs_diff(cmd, last_cmd_) >= kSameCmd) {
    // Command is moving (or first cycle): restart tracking. While it stays put, the arm can only
    // approach it; moving away by more than the threshold means someone else moved the arm.
    last_cmd_ = cmd;
    hold_min_dist_ = dist;
    return false;
  }
  hold_min_dist_ = std::min(hold_min_dist_, dist);
  if (dist > hold_min_dist_ + external_motion_threshold_) {
    stale_cmd_ = cmd;
    RCLCPP_WARN(
      logger_, "Arm moved %.3f rad away from an unchanged command (jog / TP stopped?): "
      "PR[%d] now holds the measured pose instead of the stale target", dist - hold_min_dist_,
      target_pr_);
    return true;
  }
  return false;
}

return_type FanucHw::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  const auto begin = std::chrono::steady_clock::now();
  if (!read_only_) {
    if (useRMI_) {
      rmi_driver_.setTargetPosition(joint_position_command_);
    } else {
      bool ok;
      if (EIP_driver_->read_register(flag_register_) == StatusEnum::Ros) {
        RCLCPP_DEBUG_STREAM(logger_, "DPM INACTIVE");
        if (external_motion(joint_position_command_)) {
          // Hold where the arm is. The command interface gets the measured pose too, so an
          // open-loop JTC starts its next trajectory from here and not from the stale target.
          joint_position_command_ = joint_position_;
        }
        ok = EIP_driver_->write_pos_register(joint_position_command_);
      } else {
        joint_position_command_ = joint_position_;
        ok = EIP_driver_->write_pos_register(joint_position_command_);
        RCLCPP_DEBUG_STREAM(logger_, "DPM ACTIVE");
      }
      if (!ok) {
        RCLCPP_ERROR(logger_, "write: PR[%d] write failed", target_pr_);
        return return_type::ERROR;
      }
    }
  }

  auto msg = sensor_msgs::msg::JointState();
  msg.header.stamp = comms_->get_clock()->now();
  msg.name = joint_names_;
  msg.position = joint_position_command_;
  comms_->cmd_pub_->publish(msg);
  const auto end = std::chrono::steady_clock::now();
  RCLCPP_DEBUG_STREAM(
    logger_, "WRITE time:  = "
               << std::chrono::duration_cast<std::chrono::microseconds>(end - begin).count()
               << "[microseconds]");

  return return_type::OK;
}

}  // namespace fanuc

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fanuc::FanucHw, hardware_interface::SystemInterface)
