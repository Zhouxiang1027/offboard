#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;

class TrajOffboard : public rclcpp::Node {
public:
    TrajOffboard() : Node("traj_offboard"), offboard_setpoint_counter_(0) {
        offboard_control_mode_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
        traj_setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
        vehicle_cmd_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);

        // 只保留两个点：直线起点和终点 (NED: x北 y东 z下)
        start_p_ = Eigen::Vector3d(-0.58, -0.08, -1.29);
        end_p_   = Eigen::Vector3d( 1.2 , -0.08, -1.29);

        speed_ = 0.5; // m/s（你也可以改快一点）
        double dist = (end_p_ - start_p_).norm();
        total_time_ = (speed_ > 1e-3) ? dist / speed_ : 5.0;

        // 建议 50Hz 更稳（20ms）
        timer_ = create_wall_timer(20ms, std::bind(&TrajOffboard::onTimer, this));
        RCLCPP_INFO(get_logger(), "PX4 TrajOffboard (2-point straight line) Initialized");
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr traj_setpoint_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_cmd_pub_;

    uint64_t offboard_setpoint_counter_;
    bool armed_ = false;
    bool offboard_enabled_ = false;
    bool mission_started_ = false;

    Eigen::Vector3d start_p_, end_p_;
    rclcpp::Time mission_start_time_{0, 0, RCL_ROS_TIME};
    double speed_ = 0.5;
    double total_time_ = 5.0;

    void onTimer() {
        // 1) Offboard 心跳必须一直发
        publish_offboard_control_mode();

        // 2) 先预热：发一段 setpoint（用起点，避免切换瞬间跳变）
        if (offboard_setpoint_counter_ < 20) {
            publish_trajectory_setpoint(start_p_);
            offboard_setpoint_counter_++;
            return;
        }

        // 3) 切 Offboard
        if (!offboard_enabled_) {
            set_offboard_mode();
            offboard_enabled_ = true;
            return;
        }

        // 4) 解锁
        if (!armed_) {
            arm_vehicle();
            armed_ = true;
            return;
        }

        // 5) 开始任务计时（只在第一次 armed 后触发）
        if (!mission_started_) {
            mission_start_time_ = now();
            mission_started_ = true;
            RCLCPP_INFO(get_logger(), "Mission started: straight line from start to end.");
        }

        // 6) 直线插值
        double t = (now() - mission_start_time_).seconds();
        double s = (total_time_ > 1e-6) ? (t / total_time_) : 1.0;
        if (s > 1.0) s = 1.0;
        if (s < 0.0) s = 0.0;

        Eigen::Vector3d pos = start_p_ + s * (end_p_ - start_p_);
        publish_trajectory_setpoint(pos);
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

    void publish_trajectory_setpoint(const Eigen::Vector3d &pos) {
        TrajectorySetpoint msg{};
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        msg.position = {float(pos.x()), float(pos.y()), float(pos.z())};
        msg.yaw = 0.0f;
        traj_setpoint_pub_->publish(msg);
    }

    void arm_vehicle() {
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
        RCLCPP_INFO(get_logger(), "Arming...");
    }

    void set_offboard_mode() {
        // PX4: param1=1 (custom), param2=6 (Offboard)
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
