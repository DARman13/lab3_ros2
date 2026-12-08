// Оркестратор місії на базі BehaviorTree.CPP v4. Дерево описано у trees/hotel_cleaning.xml.
// Листки ExecuteTask асинхронні: onStart() надсилає ціль Action-серверу і повертає RUNNING,
// onRunning() повертає RUNNING доти, доки не надійде результат - дерево ніколи не блокується.
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "lab3_interfaces/action/execute_task.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using ExecuteTask = lab3_interfaces::action::ExecuteTask;
using GoalHandle = rclcpp_action::ClientGoalHandle<ExecuteTask>;

class ExecuteTaskNode : public BT::StatefulActionNode {
public:
  ExecuteTaskNode(const std::string &name, const BT::NodeConfig &config,
                  rclcpp::Node::SharedPtr node,
                  rclcpp_action::Client<ExecuteTask>::SharedPtr client)
      : BT::StatefulActionNode(name, config), node_(node), client_(client) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("task"), BT::InputPort<std::string>("arg")};
  }

  BT::NodeStatus onStart() override {
    std::string task, arg;
    getInput("task", task);
    getInput("arg", arg);

    ExecuteTask::Goal goal_msg;
    goal_msg.task_name = task;
    goal_msg.argument = arg;

    // Окремий стан на кожен запуск: запізніла відповідь старої цілі не зіпсує нову
    run_ = std::make_shared<RunState>();
    auto run = run_;

    auto options = rclcpp_action::Client<ExecuteTask>::SendGoalOptions();
    options.goal_response_callback = [run](const GoalHandle::SharedPtr &handle) {
      if (!handle) {
        run->success = false;
        run->done = true;  // ціль відхилено
      } else {
        run->handle = handle;
      }
    };
    options.result_callback = [run](const GoalHandle::WrappedResult &wrapped) {
      run->success = (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) && wrapped.result &&
                     wrapped.result->success;
      run->done = true;
    };
    client_->async_send_goal(goal_msg, options);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    if (!run_->done) return BT::NodeStatus::RUNNING;
    return run_->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  void onHalted() override {
    if (run_ && !run_->done && run_->handle) client_->async_cancel_goal(run_->handle);
  }

private:
  struct RunState {
    std::atomic<bool> done{false};
    std::atomic<bool> success{false};
    GoalHandle::SharedPtr handle;
  };
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<ExecuteTask>::SharedPtr client_;
  std::shared_ptr<RunState> run_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("bt_orchestrator");
  node->declare_parameter<std::string>("season", "winter");
  node->declare_parameter<std::string>(
      "tree_file",
      ament_index_cpp::get_package_share_directory("lab3_hotel") + "/trees/hotel_cleaning.xml");
  const std::string season = node->get_parameter("season").as_string();
  const std::string tree_file = node->get_parameter("tree_file").as_string();

  auto client = rclcpp_action::create_client<ExecuteTask>(node, "/execute_task");
  if (!client->wait_for_action_server(std::chrono::seconds(10))) {
    RCLCPP_ERROR(node->get_logger(), "Action-сервер /execute_task недоступний");
    rclcpp::shutdown();
    return 1;
  }

  BT::BehaviorTreeFactory factory;
  BT::NodeBuilder builder = [node, client](const std::string &name, const BT::NodeConfig &config) {
    return std::make_unique<ExecuteTaskNode>(name, config, node, client);
  };
  factory.registerBuilder<ExecuteTaskNode>("ExecuteTask", builder);
  factory.registerBehaviorTreeFromFile(tree_file);
  auto tree = factory.createTree("CleanRoom");
  tree.rootBlackboard()->set("season", season);
  BT::StdCoutLogger logger(tree);

  RCLCPP_INFO(node->get_logger(), "Старт місії прибирання (season=%s)", season.c_str());
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    status = tree.tickOnce();
    rclcpp::spin_some(node);  // обробка колбеків Action-клієнта
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  if (status == BT::NodeStatus::SUCCESS)
    RCLCPP_INFO(node->get_logger(), "МІСІЯ ЗАВЕРШЕНА УСПІШНО (SUCCESS)");
  else
    RCLCPP_ERROR(node->get_logger(), "МІСІЯ ПРОВАЛЕНА (FAILURE)");

  rclcpp::shutdown();
  return status == BT::NodeStatus::SUCCESS ? 0 : 2;
}
