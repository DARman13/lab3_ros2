#pragma once
// Клієнт SMACC2 до Action-сервера /execute_task та клієнтська поведінка CbExecuteTask.
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <lab3_interfaces/action/execute_task.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <smacc2/smacc.hpp>

namespace lab3_hotel_fsm {

using ExecuteTask = lab3_interfaces::action::ExecuteTask;

// Клієнт має власний вузол і потік-виконавець, тому не залежить від спінінгу вузла автомата.
class ClHotelTask : public smacc2::ISmaccClient {
public:
  ClHotelTask() {
    node_ = rclcpp::Node::make_shared("hotel_task_client");
    season_ = node_->declare_parameter<std::string>("season", "winter");
    client_ = rclcpp_action::create_client<ExecuteTask>(node_, "/execute_task");
    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() { executor_.spin(); });
  }

  ~ClHotelTask() override {
    executor_.cancel();
    if (spin_thread_.joinable()) spin_thread_.join();
  }

  // Сезонна ковдра: winter -> тепла, summer -> легка, spring/autumn -> всесезонна
  std::string blanketForSeason() const {
    if (season_ == "winter") return "warm_duvet";
    if (season_ == "summer") return "light_blanket";
    return "all_season_duvet";
  }

  // Асинхронне надсилання цілі; on_done(true/false) викликається при отриманні результату
  void sendTask(const std::string &task, const std::string &arg, std::function<void(bool)> on_done) {
    if (!client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(node_->get_logger(), "Action-сервер /execute_task недоступний");
      on_done(false);
      return;
    }
    ExecuteTask::Goal goal;
    goal.task_name = task;
    goal.argument = arg;

    auto options = rclcpp_action::Client<ExecuteTask>::SendGoalOptions();
    options.goal_response_callback =
        [on_done](const rclcpp_action::ClientGoalHandle<ExecuteTask>::SharedPtr &handle) {
          if (!handle) on_done(false);  // ціль відхилено
        };
    options.result_callback =
        [on_done](const rclcpp_action::ClientGoalHandle<ExecuteTask>::WrappedResult &wrapped) {
          on_done(wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped.result &&
                  wrapped.result->success);
        };
    client_->async_send_goal(goal, options);
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp_action::Client<ExecuteTask>::SharedPtr client_;
  std::thread spin_thread_;
  std::string season_ = "winter";
};

// Поведінка: виконати навичку і повідомити автомат подією EvCbSuccess / EvCbFailure.
class CbExecuteTask : public smacc2::SmaccAsyncClientBehavior {
public:
  CbExecuteTask(std::string task, std::string arg) : task_(std::move(task)), arg_(std::move(arg)) {}

  void onEntry() override {
    ClHotelTask *client = nullptr;
    this->requiresClient(client);

    // "@season" - аргумент визначається сезоном (параметр season)
    const std::string arg = (arg_ == "@season") ? client->blanketForSeason() : arg_;
    client->sendTask(task_, arg, [this](bool ok) {
      if (ok)
        this->postSuccessEvent();
      else
        this->postFailureEvent();
    });
  }

  void onExit() override {}

private:
  std::string task_;
  std::string arg_;
};

}  // namespace lab3_hotel_fsm
