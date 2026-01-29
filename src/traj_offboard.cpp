#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <vector>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;

class TrajOffboard : public rclcpp::Node {
public:
    TrajOffboard() : Node("traj_offboard"), offboard_setpoint_counter_(0), segment_(0) {
        offboard_control_mode_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
        traj_setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
        vehicle_cmd_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);

        // 建议增加起飞点 (0,0,-1.29) 确保起飞平稳
        waypoints_ = {
            Eigen::Vector3d(-0.58, 0.0, -1.29), 
            Eigen::Vector3d(-0.58, -0.08, -1.29),
            Eigen::Vector3d(0.58, -0.08, -1.29),
            Eigen::Vector3d(1.2, -0.08, -1.29)
        };

        // 20Hz 运行 (50ms)
        timer_ = create_wall_timer(50ms, std::bind(&TrajOffboard::onTimer, this));
        RCLCPP_INFO(get_logger(), "PX4 TrajOffboard Node Initialized");
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr traj_setpoint_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_cmd_pub_;

    uint64_t offboard_setpoint_counter_;
    bool armed_ = false;
    bool offboard_enabled_ = false;
    rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
    size_t segment_;
    double segment_duration_ = 4.0; 
    std::vector<Eigen::Vector3d> waypoints_;

    void onTimer() {
        // 1. 始终保持发送 Offboard 控制模式心跳
        publish_offboard_control_mode();

        if (offboard_setpoint_counter_ < 15) {
            // 2. 先发几个 Setpoint，让 PX4 准备好
            publish_static_setpoint();
            offboard_setpoint_counter_++;
            return;
        }

        // 3. 满足心跳后尝试切模式和解锁
        if (!offboard_enabled_) {
            set_offboard_mode();
            offboard_enabled_ = true;
            return;
        }
        
        if (!armed_) {
            arm_vehicle();
            armed_ = true;
            start_time_ = now(); // 解锁后开始计时
            return;
        }

        // 4. 执行轨迹
        publish_trajectory_setpoint();
    }

    void publish_static_setpoint() {
        TrajectorySetpoint msg{};
        msg.position = {0.0f, 0.0f, -1.29f}; // 初始悬停点
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        traj_setpoint_pub_->publish(msg);
    }

    void publish_offboard_control_mode() {
        OffboardControlMode msg{};
        msg.position = true;
        msg.velocity = false;
        msg.acceleration = false;
        msg.attitude = false;
        msg.body_rate = false;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        offboard_control_mode_pub_->publish(msg);
    }

    void publish_trajectory_setpoint() {
        if (waypoints_.empty()) return;
        
        double t = (now() - start_time_).seconds();
        Eigen::Vector3d pos;

        if (segment_ < waypoints_.size() - 1) {
            double s = t / segment_duration_;
            if (s > 1.0) s = 1.0;

            // 五次多项式插值 (Quintic)
            double h = 10*s*s*s - 15*s*s*s*s + 6*s*s*s*s*s;
            pos = waypoints_[segment_] + h * (waypoints_[segment_+1] - waypoints_[segment_]);

            if (t >= segment_duration_) {
                segment_++;
                start_time_ = now();
                RCLCPP_INFO(get_logger(), "Moving to segment %zu", segment_);
            }
        } else {
            pos = waypoints_.back();
        }

        TrajectorySetpoint msg{};
        msg.position = {float(pos.x()), float(pos.y()), float(pos.z())};
        msg.yaw = 0.0f;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        traj_setpoint_pub_->publish(msg);
    }

    void arm_vehicle() {
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
        RCLCPP_INFO(get_logger(), "Arming...");
    }

    void set_offboard_mode() {
        // Base mode 1, custom mode 6 (PX4 Offboard)
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
        RCLCPP_INFO(get_logger(), "Switching to Offboard...");
    }

    void publish_vehicle_command(uint16_t command, float p1 = 0.0f, float p2 = 0.0f) {
        VehicleCommand cmd{};
        cmd.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        cmd.command = command;
        cmd.param1 = p1;
        cmd.param2 = p2;
        cmd.target_system = 1;
        cmd.target_component = 1;
        cmd.source_system = 1;
        cmd.source_component = 1;
        cmd.from_external = true;
        vehicle_cmd_pub_->publish(cmd);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TrajOffboard>());
    rclcpp::shutdown();
    return 0;
}