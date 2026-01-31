#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>

#include <chrono>
#include <limits>
#include <algorithm>
#include <csignal>
#include <atomic>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;

// 全局指针用于信号处理（退出时 release）
static std::atomic<bool> g_exit_requested{false};
static std::weak_ptr<rclcpp::Node> g_node_weak;

class TrajOffboardServoOnce : public rclcpp::Node {
public:
    TrajOffboardServoOnce()
    : Node("traj_offboard_servo_once"),
      offboard_setpoint_counter_(0)
    {
        offboard_control_mode_pub_ =
            create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
        traj_setpoint_pub_ =
            create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);
        vehicle_cmd_pub_ =
            create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);

        // 轨迹：两点直线（NED）
        start_p_ = Eigen::Vector3d(-0.58, -0.08, -1.4);
        end_p_   = Eigen::Vector3d( 1.7 , -0.08, -1.4);

        speed_ = 0.5;
        double dist = (end_p_ - start_p_).norm();
        total_time_ = (speed_ > 1e-3) ? dist / speed_ : 5.0;

        // 50Hz
        timer_ = create_wall_timer(20ms, std::bind(&TrajOffboardServoOnce::onTimer, this));
        //RCLCPP_INFO(get_logger(), "Initialized (hold 1500 during flight, release on finish or Ctrl+C).");
    }

    // 退出前调用：释放舵机 + 可选切回非Offboard
    void safe_release_before_exit() {
        RCLCPP_WARN(get_logger(), "SAFE EXIT: releasing servos (NaN) ...");
        send_servo_release_all();

        // 可选：切回某个非 Offboard 模式（如果你确定模式号再打开）
        // set_position_mode();

        // 可选：如果你希望退出时也自动 disarm（危险，谨慎使用）
        // disarm_vehicle();
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr traj_setpoint_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_cmd_pub_;

    uint64_t offboard_setpoint_counter_;
    bool offboard_enabled_ = false;
    bool armed_ = false;
    bool mission_started_ = false;
    bool released_ = false;

    Eigen::Vector3d start_p_, end_p_;
    rclcpp::Time mission_start_time_{0, 0, RCL_ROS_TIME};
    double speed_ = 0.5;
    double total_time_ = 5.0;

private:
    inline uint64_t now_us() {
        return static_cast<uint64_t>(this->now().nanoseconds() / 1000ULL);
    }

    void onTimer() {
        // 如果收到了 Ctrl+C 请求，尽快释放并关闭
        if (g_exit_requested.load()) {
            safe_release_before_exit();
            rclcpp::shutdown();
            return;
        }

        publish_offboard_control_mode();

        if (offboard_setpoint_counter_ < 20) {
            publish_trajectory_setpoint(start_p_);
            offboard_setpoint_counter_++;
            return;
        }

        if (!offboard_enabled_) {
            set_offboard_mode();
            offboard_enabled_ = true;
            return;
        }

        if (!armed_) {
            arm_vehicle();
            armed_ = true;
            return;
        }

        if (!mission_started_) {
            mission_start_time_ = now();
            mission_started_ = true;
            RCLCPP_INFO(get_logger(), "Mission started.");
        }

        // 直线插值
        double t = (now() - mission_start_time_).seconds();
        double s = (total_time_ > 1e-6) ? (t / total_time_) : 1.0;
        s = std::clamp(s, 0.0, 1.0);

        Eigen::Vector3d pos = start_p_ + s * (end_p_ - start_p_);
        publish_trajectory_setpoint(pos);

        // 舵机：飞行中压 1500，结束 release
        if (s < 1.0) {
            send_servo_hold_1500_all4();
        } else if (!released_) {
            send_servo_release_all();
            released_ = true;
            RCLCPP_INFO(get_logger(), "Trajectory finished. Servo released (NaN).");
        }
    }

    // ================= Offboard =================
    void publish_offboard_control_mode() {
        OffboardControlMode msg{};
        msg.timestamp = now_us();
        msg.position = true;
        msg.velocity = false;
        msg.acceleration = false;
        msg.attitude = false;
        msg.body_rate = false;
        msg.actuator = true;
        offboard_control_mode_pub_->publish(msg);
    }

    void publish_trajectory_setpoint(const Eigen::Vector3d &pos) {
        TrajectorySetpoint msg{};
        msg.timestamp = now_us();
        msg.position = {float(pos.x()), float(pos.y()), float(pos.z())};
        msg.yaw = 0.0f;
        traj_setpoint_pub_->publish(msg);
    }

    void set_offboard_mode() {
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
        RCLCPP_INFO(get_logger(), "Switching to OFFBOARD");
    }

    // 可选：切回 Position（模式编号不同固件可能不一致，谨慎使用）
    void set_position_mode() {
        // 常见是 param1=1, param2=3/4/… 具体取决于固件与模式映射
        // 如果你不确定，先不要用这行；release 足够解决“卡 1500”
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 3.0f);
        RCLCPP_WARN(get_logger(), "Requested switch to POSCTL (check your PX4 mode mapping).");
    }

    void arm_vehicle() {
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f);
        RCLCPP_INFO(get_logger(), "Arming");
    }

    void disarm_vehicle() {
        publish_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f, 0.0f);
        RCLCPP_WARN(get_logger(), "Disarming");
    }

    void publish_vehicle_command(uint16_t command, float p1, float p2) {
        VehicleCommand cmd{};
        cmd.timestamp = now_us();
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

    // ================= 舵机：PWM(us) -> [-1,1] =================
    static float pwm_to_norm(float pwm, float min, float max) {
        const float mid  = 0.5f * (min + max);
        const float half = 0.5f * (max - min);
        if (half < 1e-6f) return 0.0f;
        float n = (pwm - mid) / half;
        return std::clamp(n, -1.0f, 1.0f);
    }

    void send_servo_hold_1500_all4() {
        const float NaN = std::numeric_limits<float>::quiet_NaN();

        // 你的通道范围（用于 norm 映射）
        const float s1_min=1100, s1_max=2000;
        const float s2_min=1100, s2_max=2000;
        const float s3_min=1000, s3_max=1900;
        const float s4_min=1000, s4_max=1900;

        const float s1_us = 1400.0f;
        const float s2_us = 1400.0f;
        //const float s3_us = 1700.0f;
        //const float s4_us = 1700.0f;

        VehicleCommand msg{};
        msg.timestamp = now_us();
        msg.command = VehicleCommand::VEHICLE_CMD_DO_SET_ACTUATOR;

        msg.param1 = pwm_to_norm(s1_us, s1_min, s1_max);
        msg.param2 = pwm_to_norm(s2_us, s2_min, s2_max);
        msg.param3 = pwm_to_norm(s1_us, s1_min, s1_max);
        msg.param4 = pwm_to_norm(s1_us, s1_min, s1_max);
        msg.param5 = NaN;
        msg.param6 = NaN;
        msg.param7 = 0.0f;

        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;

        vehicle_cmd_pub_->publish(msg);

        // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
        //     "HOLD 1500us (norm): [%.3f %.3f %.3f %.3f]",
        //     msg.param1, msg.param2, msg.param3, msg.param4);
    }

    void send_servo_release_all() {
        const float NaN = std::numeric_limits<float>::quiet_NaN();

        VehicleCommand msg{};
        msg.timestamp = now_us();
        msg.command = VehicleCommand::VEHICLE_CMD_DO_SET_ACTUATOR;

        msg.param1 = -1.0f;
        msg.param2 = -1.0f;
        msg.param3 = -1.0f;
        msg.param4 = -1.0f;
        msg.param5 = NaN;
        msg.param6 = NaN;
        msg.param7 = 0.0f;

        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;

        vehicle_cmd_pub_->publish(msg);
        RCLCPP_WARN(get_logger(), "Servo released (NaN).");
    }
};

// 只设置标志位，不在信号回调里直接发 ROS 消息（避免线程/上下文问题）
static void sig_handler(int) {
    g_exit_requested.store(true);
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<TrajOffboardServoOnce>();
    g_node_weak = node;

    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);

    rclcpp::spin(node);

    // 如果是正常退出，保险起见也 release 一次
    if (rclcpp::ok()) {
        node->safe_release_before_exit();
    }

    rclcpp::shutdown();
    return 0;
}
