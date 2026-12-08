#pragma once
#include <smacc2/smacc.hpp>

#include "lab3_hotel_fsm/clients/cl_hotel_task.hpp"

namespace lab3_hotel_fsm {

// Попередні оголошення станів (потрібні для таблиць переходів)
struct StCheckBedding;
struct StRestockBedding;
struct StCleanStain1;
struct StCleanStain2;
struct StCleanStain3;
struct StReportIssue;
struct StReplaceLinen;
struct StReplaceBlanket;
struct StMissionComplete;
struct StMissionFailed;

// Ортогональна лінія "робот": єдиний клієнт до виконавця навичок
class OrRobot : public smacc2::Orthogonal<OrRobot> {
public:
  void onInitialize() override { this->createClient<ClHotelTask>(); }
};

// Автомат місії прибирання номера; початковий стан - StCheckBedding
struct SmHotelCleaning
    : public smacc2::SmaccStateMachineBase<SmHotelCleaning, StCheckBedding> {
  using SmaccStateMachineBase::SmaccStateMachineBase;

  void onInitialize() override { this->createOrthogonal<OrRobot>(); }
};

}  // namespace lab3_hotel_fsm
