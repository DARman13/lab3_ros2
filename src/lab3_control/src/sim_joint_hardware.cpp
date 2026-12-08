#include "lab3_control/sim_joint_hardware.hpp"

#include <cmath>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace lab3_control {

hardware_interface::CallbackReturn SimJointHardware::on_init(
    const hardware_interface::HardwareInfo &info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 1) {
    RCLCPP_ERROR(rclcpp::get_logger("SimJointHardware"), "Очікується рівно один суглоб");
    return hardware_interface::CallbackReturn::ERROR;
  }
  joint_name_ = info_.joints[0].name;

  auto get = [&](const std::string &key, double def) {
    auto it = info_.hardware_parameters.find(key);
    return it == info_.hardware_parameters.end() ? def : std::stod(it->second);
  };
  params_.a_max = get("a_max", 0.5);
  params_.actuation_delay = get("actuation_delay", 0.1);
  params_.feedback_delay = get("feedback_delay", 0.05);
  params_.dt = 0.001;
  sim_ = std::make_unique<JointDelaySimulator>(params_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> SimJointHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> s;
  s.emplace_back(joint_name_, hardware_interface::HW_IF_POSITION, &pos_state_);
  s.emplace_back(joint_name_, hardware_interface::HW_IF_VELOCITY, &vel_state_);
  return s;
}

std::vector<hardware_interface::CommandInterface> SimJointHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> c;
  c.emplace_back(joint_name_, hardware_interface::HW_IF_VELOCITY, &vel_command_);
  return c;
}

hardware_interface::CallbackReturn SimJointHardware::on_activate(const rclcpp_lifecycle::State &) {
  sim_ = std::make_unique<JointDelaySimulator>(params_);
  sim_time_ = 0.0;
  pos_state_ = vel_state_ = vel_command_ = 0.0;
  return hardware_interface::CallbackReturn::SUCCESS;
}

// Просуваємо фізику на період циклу і віддаємо контролеру ЗАТРИМАНИЙ (енкодерний) стан
hardware_interface::return_type SimJointHardware::read(const rclcpp::Time &,
                                                      const rclcpp::Duration &period) {
  const long long steps = std::llround(period.seconds() / params_.dt);
  for (long long i = 0; i < steps; ++i) {
    sim_->step_physics(sim_time_);
    sim_time_ += params_.dt;
  }
  const auto [x_meas, v_meas] = sim_->measured();
  pos_state_ = x_meas;
  vel_state_ = v_meas;
  return hardware_interface::return_type::OK;
}

// Команда швидкості потрапляє у чергу актуації і набуде чинності через actuation_delay
hardware_interface::return_type SimJointHardware::write(const rclcpp::Time &,
                                                       const rclcpp::Duration &) {
  sim_->push_command(sim_time_, vel_command_);
  return hardware_interface::return_type::OK;
}

}  // namespace lab3_control

PLUGINLIB_EXPORT_CLASS(lab3_control::SimJointHardware, hardware_interface::SystemInterface)
