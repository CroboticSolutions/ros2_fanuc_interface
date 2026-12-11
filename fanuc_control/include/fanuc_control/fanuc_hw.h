# pragma once

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <rclcpp/executors.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>
#include "sensor_msgs/msg/joint_state.hpp"

#include <fanuc_eth_ip/fanuc_eth_ip.hpp>
#include <fanuc_rmi/rmi_driver.h>

using hardware_interface::return_type;

namespace fanuc
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class JointComms : public rclcpp::Node
{
public:
  JointComms();

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr fb_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr cart_fb_pub_;
};

class FanucHw : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
#pragma GCC diagnostic pop

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  std::vector<double> joint_position_command_;
  std::vector<double> joint_position_;
  std::vector<double> joint_position_prev_;
  std::vector<double> joint_velocities_;

private:
  rclcpp::Logger logger_ = rclcpp::get_logger("fanuc_hw");
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<JointComms> comms_;
  std::vector<std::string> joint_names_;
  std::shared_ptr<fanuc_eth_ip> EIP_driver_;
  rmi::RMIDriver rmi_driver_;

  bool useRMI_{false};
  bool read_only_{false};
  int flag_register_{1};   // TP program run flag, R[flag_register_]
  int target_pr_{2};       // PR the TP program moves to
  bool flag_set_{false};   // we wrote R[flag_register_] = 1 and must clear it

  // A-013: the arm moved away from a command that has not changed (TP stopped + jog, or a
  // HOLD/E-stop then jog). The stale command must not stay in the target PR, or restarting
  // the TP program drives the arm back to it with no ROS goal.
  bool external_motion(const std::vector<double> & cmd);
  double external_motion_threshold_{0.02};  // rad, any joint
  std::vector<double> last_cmd_;            // command seen in the previous write()
  double hold_min_dist_{0.0};               // closest the arm got to the unchanged command
  std::vector<double> stale_cmd_;           // non-empty while the command is overridden
};

}  // namespace fanuc
