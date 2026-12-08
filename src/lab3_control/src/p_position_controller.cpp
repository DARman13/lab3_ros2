#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace lab3_control {

// П-регулятор положення з опціональним лінійним предиктором затримки.
// Читає joint1/position, joint1/velocity, пише joint1/velocity.
class PPositionController : public controller_interface::ControllerInterface {
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::INDIVIDUAL, {"joint1/velocity"}};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
            {"joint1/position", "joint1/velocity"}};
  }

  controller_interface::CallbackReturn on_init() override {
    try {
      auto_declare<double>("kp", 5.0);
      auto_declare<double>("target", 0.05);
      auto_declare<double>("loop_delay", 0.15);
      auto_declare<bool>("compensate", false);
    } catch (const std::exception &e) {
      fprintf(stderr, "Помилка оголошення параметрів: %s\n", e.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    kp_ = get_node()->get_parameter("kp").as_double();
    target_ = get_node()->get_parameter("target").as_double();
    loop_delay_ = get_node()->get_parameter("loop_delay").as_double();
    compensate_ = get_node()->get_parameter("compensate").as_bool();

    target_sub_ = get_node()->create_subscription<std_msgs::msg::Float64>(
        "~/target", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) { target_ = msg->data; });
    state_pub_ = get_node()->create_publisher<std_msgs::msg::Float64MultiArray>("~/state", 10);
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    command_interfaces_[0].set_value(0.0);
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    command_interfaces_[0].set_value(0.0);
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override {
    const double x_meas = state_interfaces_[0].get_value();
    const double v_meas = state_interfaces_[1].get_value();
    // x_pred = x_meas + v_meas * Δt_loop;  e_comp = x_target - x_pred
    const double x_pred = compensate_ ? (x_meas + v_meas * loop_delay_) : x_meas;
    const double error = target_ - x_pred;
    const double cmd_vel = kp_ * error;

    command_interfaces_[0].set_value(cmd_vel);

    std_msgs::msg::Float64MultiArray msg;
    msg.data = {x_meas, v_meas, x_pred, error, cmd_vel};
    state_pub_->publish(msg);
    return controller_interface::return_type::OK;
  }

private:
  double kp_ = 5.0, target_ = 0.05, loop_delay_ = 0.15;
  bool compensate_ = false;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
};

}  // namespace lab3_control

PLUGINLIB_EXPORT_CLASS(lab3_control::PPositionController, controller_interface::ControllerInterface)
