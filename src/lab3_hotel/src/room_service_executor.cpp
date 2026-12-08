// Виконавець навичок: Action-сервер /execute_task. Імітує фізичні дії робота-прибиральника.
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "lab3_interfaces/action/execute_task.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using ExecuteTask = lab3_interfaces::action::ExecuteTask;
using GoalHandleExecuteTask = rclcpp_action::ServerGoalHandle<ExecuteTask>;

class RoomServiceExecutor : public rclcpp::Node {
public:
  RoomServiceExecutor() : Node("room_service_executor") {
    // Скільки перших спроб очищення плями завершаться невдачею
    this->declare_parameter<int>("cleaning_failures", 2);
    max_failures_ = this->get_parameter("cleaning_failures").as_int();

    action_server_ = rclcpp_action::create_server<ExecuteTask>(
        this, "/execute_task",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteTask::Goal> goal) {
          RCLCPP_INFO(this->get_logger(), "Отримано ціль: task='%s' argument='%s'",
                      goal->task_name.c_str(), goal->argument.c_str());
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<GoalHandleExecuteTask>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandleExecuteTask> goal_handle) {
          std::thread{std::bind(&RoomServiceExecutor::execute, this, goal_handle)}.detach();
        });

    RCLCPP_INFO(this->get_logger(), "Виконавець навичок запущено (action: /execute_task), "
                                    "невдалих спроб очищення: %d", max_failures_);
  }

private:
  rclcpp_action::Server<ExecuteTask>::SharedPtr action_server_;
  std::mutex mutex_;
  bool has_pillow_ = false;
  bool has_sheet_ = false;
  int stain_attempts_ = 0;
  int max_failures_ = 2;

  void execute(const std::shared_ptr<GoalHandleExecuteTask> goal_handle) {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<ExecuteTask::Result>();
    result->success = false;

    auto feedback = std::make_shared<ExecuteTask::Feedback>();
    feedback->status = "виконується: " + goal->task_name;
    goal_handle->publish_feedback(feedback);

    // Імітація тривалості фізичної операції
    std::this_thread::sleep_for(std::chrono::milliseconds(700));

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (goal->task_name == "check_bedding") {
        result->success = has_pillow_ && has_sheet_;
        if (result->success) {
          result->message = "Комплект повний (подушки та простирадла)";
        } else {
          result->message = std::string("Бракує:") + (has_pillow_ ? "" : " pillow") +
                            (has_sheet_ ? "" : " sheet");
        }
      } else if (goal->task_name == "restock_bedding") {
        has_pillow_ = true;
        has_sheet_ = true;
        result->success = true;
        result->message = "Доставлено з візка: " + goal->argument;
      } else if (goal->task_name == "clean_stain") {
        stain_attempts_++;
        if (stain_attempts_ <= max_failures_) {
          result->success = false;
          result->message = "Пляма залишилась (спроба " + std::to_string(stain_attempts_) + ")";
        } else {
          result->success = true;
          result->message = "Пляму видалено (спроба " + std::to_string(stain_attempts_) + ")";
        }
      } else if (goal->task_name == "replace_linen") {
        result->success = true;
        result->message = "Постільну білизну замінено";
      } else if (goal->task_name == "replace_blanket") {
        result->success = true;
        result->message = "Встановлено ковдру: " + goal->argument;
      } else if (goal->task_name == "report_issue") {
        result->success = true;
        result->message = "Персонал повідомлено: пляму не вдалося вивести";
      } else {
        result->success = false;
        result->message = "Невідома навичка: " + goal->task_name;
      }
    }

    if (result->success)
      RCLCPP_INFO(this->get_logger(), "[SUCCESS] %s: %s", goal->task_name.c_str(), result->message.c_str());
    else
      RCLCPP_WARN(this->get_logger(), "[FAILURE] %s: %s", goal->task_name.c_str(), result->message.c_str());

    goal_handle->succeed(result);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RoomServiceExecutor>());
  rclcpp::shutdown();
  return 0;
}
