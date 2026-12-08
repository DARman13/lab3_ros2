# Лабораторна робота №3 — ROS 2 Jazzy (BT.CPP, SMACC2, ros2_control)

## 0. Що потрібно встановити (Ubuntu 24.04 + ROS 2 Jazzy, або Docker-образ ros:jazzy)
```bash
sudo apt update
sudo apt install ros-jazzy-behaviortree-cpp ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
                 ros-jazzy-ros2controlcli ros-jazzy-controller-manager ros-jazzy-xacro \
                 python3-matplotlib python3-colcon-common-extensions git
```
SMACC2 (немає в apt) — зібрати з вихідників у цей самий робочий простір:
```bash
cd ~/ros2_ws/src
git clone https://github.com/robosoft-ai/SMACC2.git     # оберіть гілку, сумісну з Jazzy
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -r -y
```
Якщо SMACC2 не збирається — пакет `lab3_hotel_fsm` можна тимчасово прибрати
(`touch src/lab3_hotel_fsm/COLCON_IGNORE`); решта пакетів від нього не залежать.

## 1. Збирання
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

## 2. Завдання 3.1 (потрібні 2 термінали, у кожному `source install/setup.bash`)
```bash
# BT:  виконавця перезапускати перед КОЖНИМ прогоном
ros2 run lab3_hotel room_service_executor
ros2 run lab3_hotel bt_orchestrator --ros-args -p season:=winter     # Рис. 2
ros2 run lab3_hotel bt_orchestrator --ros-args -p season:=summer     # Рис. 3
ros2 run lab3_hotel room_service_executor --ros-args -p cleaning_failures:=5
ros2 run lab3_hotel bt_orchestrator --ros-args -p season:=winter     # Рис. 4 (FAILURE)
# FSM
ros2 run lab3_hotel room_service_executor
ros2 run lab3_hotel_fsm sm_hotel_cleaning_node --ros-args -p season:=summer   # Рис. 5
ros2 run lab3_hotel room_service_executor --ros-args -p cleaning_failures:=5
ros2 run lab3_hotel_fsm sm_hotel_cleaning_node --ros-args -p season:=winter   # Рис. 6
```

## 3. Завдання 3.2
```bash
mkdir -p ~/ros2_ws/results && cd ~/ros2_ws/results
ros2 run lab3_control delay_sim --ros-args -p output_csv:=no_delay.csv
ros2 run lab3_control delay_sim --ros-args -p actuation_delay:=0.1 -p feedback_delay:=0.05 -p output_csv:=delay.csv
ros2 run lab3_control delay_sim --ros-args -p actuation_delay:=0.1 -p feedback_delay:=0.05 -p compensate:=true -p output_csv:=compensated.csv   # Рис. 7
ros2 run lab3_control plot_results.py fig_compensation.png no_delay.csv:"Без затримок" delay.csv:"Затримка 150 мс" compensated.csv:"З предиктором"
ros2 run lab3_control delay_sim --ros-args -p sweep:=true -p output_csv:=sweep.csv                                                        # Рис. 9

# ros2_control (термінал 1)
ros2 launch lab3_control control.launch.py
# термінал 2
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /p_controller/state std_msgs/msg/Float64MultiArray --once          # Рис. 11
ros2 control set_controller_state p_controller_compensated active                    # Рис. 12 (відмова)
ros2 control set_controller_state p_controller inactive
ros2 control set_controller_state p_controller_compensated active
ros2 topic pub --once /p_controller_compensated/target std_msgs/msg/Float64 "{data: 0.1}"
ros2 topic echo /p_controller_compensated/state std_msgs/msg/Float64MultiArray --once
ros2 control switch_controllers --deactivate p_controller_compensated --activate p_controller   # Рис. 13
```
Папка `results/` містить CSV та графіки, отримані при розробці з тим самим кодом `joint_sim.hpp`
(перевірте, що ваші числа збігаються: 0.0 % / 59.8 % / 15.8 %).
