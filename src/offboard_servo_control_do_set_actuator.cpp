// #include <rclcpp/rclcpp.hpp>

// #include <px4_msgs/msg/offboard_control_mode.hpp>
// #include <px4_msgs/msg/vehicle_command.hpp>

// #include <chrono>
// #include <cmath>   // NAN

// using namespace std::chrono_literals;
// using px4_msgs::msg::OffboardControlMode;
// using px4_msgs::msg::VehicleCommand;

// class OffboardServoControl : public rclcpp::Node
// {
// public:
//     OffboardServoControl()
//     : Node("offboard_servo_control_do_set_actuator")
//     {
//         offboard_control_mode_pub_ =
//             create_publisher<OffboardControlMode>(
//                 "/fmu/in/offboard_control_mode", 10);

//         vehicle_command_pub_ =
//             create_publisher<VehicleCommand>(
//                 "/fmu/in/vehicle_command", 10);

//         timer_ = create_wall_timer(
//             20ms, std::bind(&OffboardServoControl::loop, this));

//         RCLCPP_INFO(
//             get_logger(),
//             "Started: offboard_servo_control_do_set_actuator (Servo1 test)");
//     }

// private:
//     rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
//     rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_pub_;
//     rclcpp::TimerBase::SharedPtr timer_;

//     uint64_t counter_{0};

//     uint64_t ts_us()
//     {
//         return this->get_clock()->now().nanoseconds() / 1000;
//     }

//     void publish_offboard_control_mode()
//     {
//         OffboardControlMode msg{};
//         msg.timestamp = ts_us();

//         // 不声明任何位置/姿态控制，避免健康检查
//         msg.position = false;
//         msg.velocity = false;
//         msg.acceleration = false;
//         msg.attitude = false;
//         msg.body_rate = false;

//         // 你当前 px4_msgs 使用 actuator 字段
//         msg.actuator = false;

//         offboard_control_mode_pub_->publish(msg);
//     }

//     void publish_vehicle_command(uint16_t command,
//                                  float p1 = NAN, float p2 = NAN, float p3 = NAN,
//                                  float p4 = NAN, float p5 = NAN, float p6 = NAN,
//                                  float p7 = NAN)
//     {
//         VehicleCommand msg{};
//         msg.timestamp = ts_us();
//         msg.command = command;

//         msg.param1 = p1;
//         msg.param2 = p2;
//         msg.param3 = p3;
//         msg.param4 = p4;
//         msg.param5 = p5;
//         msg.param6 = p6;
//         msg.param7 = p7;

//         msg.target_system = 1;
//         msg.target_component = 1;
//         msg.source_system = 1;
//         msg.source_component = 1;
//         msg.from_external = true;

//         vehicle_command_pub_->publish(msg);
//     }

//     void arm()
//     {
//         publish_vehicle_command(
//             VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
//     }

//     void set_offboard_mode()
//     {
//         // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
//         // PX4_CUSTOM_MAIN_MODE = 6 (OFFBOARD)
//         publish_vehicle_command(
//             VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
//     }

//     void set_servo1(float servo1_norm)
//     {
//         // VEHICLE_CMD_DO_SET_ACTUATOR
//         // param1 -> Actuator 1 (Servo1 / AUX1)
//         // param7 -> Actuator Set index = 1
//         publish_vehicle_command(
//             VehicleCommand::VEHICLE_CMD_DO_SET_ACTUATOR,
//             servo1_norm,   // Actuator 1
//             NAN,
//             NAN,
//             NAN,
//             NAN,
//             NAN,
//             1.0f           // Actuator Set 1
//         );
//     }

//     void loop()
//     {
//         counter_++;

//         // 必须持续发送
//         publish_offboard_control_mode();

//         // 先等 1 秒再切 Offboard + Arm
//         if (counter_ == 50) {
//             set_offboard_mode();
//             arm();
//             RCLCPP_INFO(get_logger(), "Sent OFFBOARD + ARM");
//         }

//         // 1Hz 方波：每秒在 -0.8 / +0.8 之间切换
//         float servo1 = ((counter_ / 50) % 2 == 0) ? -0.8f : 0.8f;

//         // 只控制 Servo1
//         set_servo1(servo1);
//     }
// };

// int main(int argc, char **argv)
// {
//     rclcpp::init(argc, argv);
//     rclcpp::spin(std::make_shared<OffboardServoControl>());
//     rclcpp::shutdown();
//     return 0;
// }
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>

#include <chrono>
#include <iostream>

using namespace std::chrono_literals;
using namespace px4_msgs::msg;

class OffboardControl : public rclcpp::Node
{
public:
    OffboardControl() : Node("offboard_servo_control_do_set_actuator") // 保持你的节点名
    {
        offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
        trajectory_setpoint_publisher_ = this->create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
        vehicle_command_publisher_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);

        offboard_setpoint_counter_ = 0;

        auto timer_callback = [this]() -> void {
            
            // --- 必须持续发送心跳和位置点，否则无法维持 Offboard ---
            this->publish_offboard_control_mode();
            this->publish_trajectory_setpoint();

            if (offboard_setpoint_counter_ == 10) {
                // 1. 切换模式
                this->publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
                // 2. 解锁
                this->arm();
            }

            // --- 舵机 6 控制逻辑 ---
            // 根据你的需求，counter 到达一定值后开始动
            if (offboard_setpoint_counter_ >= 10) {
                // 产生方波：1秒换一次位置
                float servo_value = ((offboard_setpoint_counter_ / 10) % 2 == 0) ? -1.0f : 1.0f;
                
                // 控制 Servo 6 (注意：param7 是 index)
                // 在 PX4 v1.14+ 中，如果你想控制物理上的第 6 个引脚，
                // 通常需要 param1 对应值，flags 逻辑里处理参数。
                this->publish_servo_command(servo_value);
            }

            if (offboard_setpoint_counter_ < 1000) { // 持续运行，不再卡在 11
                offboard_setpoint_counter_++;
            }
        };
        
        timer_ = this->create_wall_timer(100ms, timer_callback); // 10Hz
    }

    void arm();

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_publisher_;

    uint64_t offboard_setpoint_counter_;

    void publish_offboard_control_mode();
    void publish_trajectory_setpoint();
    void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);
    
    // 专门为舵机定制的命令函数
    void publish_servo_command(float value) {
        VehicleCommand msg{};
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        msg.command = VehicleCommand::VEHICLE_CMD_DO_SET_ACTUATOR;
        
        // 控制逻辑：
        // 如果你想控制 Servo 6，且你在 QGC 将其设为 "Offboard Actuator Set 1"
        // 那么你应该控制第一个参数。
        msg.param1 = value; // Actuator 1
        msg.param2 = NAN;  // Actuator 2
        msg.param3 = NAN;
        msg.param4 = NAN;
        msg.param5 = NAN;
        msg.param6 = NAN;
        msg.param7 = 0;     // Index 0 (代表第一个分配组)
        
        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;
        vehicle_command_publisher_->publish(msg);
    }
};

void OffboardControl::arm() {
    publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
    RCLCPP_INFO(this->get_logger(), "Arm command sent");
}

void OffboardControl::publish_offboard_control_mode() {
    OffboardControlMode msg{};
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    msg.position = true;
    msg.velocity = false;
    msg.acceleration = false;
    msg.attitude = false;
    msg.body_rate = false;
    msg.actuator = true; // 必须加上这一行，允许执行器控制
    offboard_control_mode_publisher_->publish(msg);
}

void OffboardControl::publish_trajectory_setpoint() {
    TrajectorySetpoint msg{};
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    msg.position = {0.0, 0.0, -2.0}; // 悬停在 2m
    msg.yaw = 0.0;
    trajectory_setpoint_publisher_->publish(msg);
}

void OffboardControl::publish_vehicle_command(uint16_t command, float param1, float param2) {
    VehicleCommand msg{};
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    msg.command = command;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    vehicle_command_publisher_->publish(msg);
}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OffboardControl>());
    rclcpp::shutdown();
    return 0;
}