#pragma once
#include <boost/mpl/list.hpp>

#include "lab3_hotel_fsm/sm_hotel_cleaning.hpp"

namespace lab3_hotel_fsm {

using smacc2::Transition;
using smacc2::default_events::EvCbFailure;
using smacc2::default_events::EvCbSuccess;
using namespace smacc2::default_transition_tags;

// Події завершення навички (успіх / невдача) для лінії OrRobot
using EvOk = EvCbSuccess<CbExecuteTask, OrRobot>;
using EvFail = EvCbFailure<CbExecuteTask, OrRobot>;

// 1. Перевірка комплекту: повний -> чистка плями, бракує -> поповнення
struct StCheckBedding : smacc2::SmaccState<StCheckBedding, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StCleanStain1, SUCCESS>,
                           Transition<EvFail, StRestockBedding, ABORT>>
      reactions;
  static void staticConfigure() { configure_orthogonal<OrRobot, CbExecuteTask>("check_bedding", ""); }
};

struct StRestockBedding : smacc2::SmaccState<StRestockBedding, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StCleanStain1, SUCCESS>,
                           Transition<EvFail, StMissionFailed, ABORT>>
      reactions;
  static void staticConfigure() {
    configure_orthogonal<OrRobot, CbExecuteTask>("restock_bedding", "pillow,sheet");
  }
};

// 2. Очищення плями: до 3 спроб. Кожна спроба - окремий стан (у FSM лічильник повторів
//    доводиться "розгортати" у стани, на відміну від RetryUntilSuccessful у BT).
struct StCleanStain1 : smacc2::SmaccState<StCleanStain1, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StReplaceLinen, SUCCESS>,
                           Transition<EvFail, StCleanStain2, ABORT>>
      reactions;
  static void staticConfigure() { configure_orthogonal<OrRobot, CbExecuteTask>("clean_stain", ""); }
};

struct StCleanStain2 : smacc2::SmaccState<StCleanStain2, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StReplaceLinen, SUCCESS>,
                           Transition<EvFail, StCleanStain3, ABORT>>
      reactions;
  static void staticConfigure() { configure_orthogonal<OrRobot, CbExecuteTask>("clean_stain", ""); }
};

struct StCleanStain3 : smacc2::SmaccState<StCleanStain3, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StReplaceLinen, SUCCESS>,
                           Transition<EvFail, StReportIssue, ABORT>>
      reactions;
  static void staticConfigure() { configure_orthogonal<OrRobot, CbExecuteTask>("clean_stain", ""); }
};

// Виклик персоналу після 3 невдалих спроб -> аварійне завершення місії
struct StReportIssue : smacc2::SmaccState<StReportIssue, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StMissionFailed, SUCCESS>,
                           Transition<EvFail, StMissionFailed, ABORT>>
      reactions;
  static void staticConfigure() { configure_orthogonal<OrRobot, CbExecuteTask>("report_issue", ""); }
};

// 3. Заміна білизни
struct StReplaceLinen : smacc2::SmaccState<StReplaceLinen, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StReplaceBlanket, SUCCESS>,
                           Transition<EvFail, StMissionFailed, ABORT>>
      reactions;
  static void staticConfigure() { configure_orthogonal<OrRobot, CbExecuteTask>("replace_linen", ""); }
};

// 4. Ковдра за сезоном ("@season" розв'язується клієнтом за параметром season)
struct StReplaceBlanket : smacc2::SmaccState<StReplaceBlanket, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<Transition<EvOk, StMissionComplete, SUCCESS>,
                           Transition<EvFail, StMissionFailed, ABORT>>
      reactions;
  static void staticConfigure() {
    configure_orthogonal<OrRobot, CbExecuteTask>("replace_blanket", "@season");
  }
};

// Кінцеві стани
struct StMissionComplete : smacc2::SmaccState<StMissionComplete, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<> reactions;
  void onEntry() { RCLCPP_INFO(getLogger(), "МІСІЯ ЗАВЕРШЕНА УСПІШНО (StMissionComplete)"); }
};

struct StMissionFailed : smacc2::SmaccState<StMissionFailed, SmHotelCleaning> {
  using SmaccState::SmaccState;
  typedef boost::mpl::list<> reactions;
  void onEntry() { RCLCPP_ERROR(getLogger(), "МІСІЯ ПРОВАЛЕНА (StMissionFailed)"); }
};

}  // namespace lab3_hotel_fsm
