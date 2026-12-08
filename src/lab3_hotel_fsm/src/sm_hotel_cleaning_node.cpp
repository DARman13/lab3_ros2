#include <rclcpp/rclcpp.hpp>
#include <smacc2/smacc.hpp>

#include "lab3_hotel_fsm/sm_hotel_cleaning.hpp"
#include "lab3_hotel_fsm/states.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  smacc2::run<lab3_hotel_fsm::SmHotelCleaning>();
  return 0;
}
