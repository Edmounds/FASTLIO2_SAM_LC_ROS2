#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <string>

class PoseLogger : public rclcpp::Node
{
public:
    PoseLogger();
    ~PoseLogger() override;

private:
    void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
    void timerCallback();

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::ofstream file_;
    std::string file_path_;
    std::mutex mutex_;
    nav_msgs::msg::Odometry last_odom_;
    bool has_odom_ = false;
};

PoseLogger::PoseLogger() : Node("pose_logger_node")
{
    file_path_ = this->declare_parameter<std::string>("output_path", "pose_log.txt");
    if (file_path_.size() >= 2 && file_path_[0] == '~' && file_path_[1] == '/')
    {
        const char *home = std::getenv("HOME");
        file_path_ = std::string(home ? home : "/tmp") + file_path_.substr(1);
    }

    file_.open(file_path_, std::ios::out);
    if (!file_.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to open file: %s", file_path_.c_str());
        rclcpp::shutdown();
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Logging pose to file: %s", file_path_.c_str());
    file_ << "ROS_Time,X,Y,Z" << std::endl;

    auto odom_qos = rclcpp::SensorDataQoS().keep_last(10);
    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/slam_odom", odom_qos, std::bind(&PoseLogger::odomCallback, this, std::placeholders::_1));
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&PoseLogger::timerCallback, this));
}

PoseLogger::~PoseLogger()
{
    if (file_.is_open())
    {
        file_.close();
        RCLCPP_INFO(this->get_logger(), "Log file closed.");
    }
}

void PoseLogger::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    last_odom_ = *msg;
    has_odom_ = true;
}

void PoseLogger::timerCallback()
{
    if (!has_odom_)
    {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = static_cast<double>(last_odom_.header.stamp.sec) +
                     static_cast<double>(last_odom_.header.stamp.nanosec) * 1e-9;
    const auto &position = last_odom_.pose.pose.position;
    file_.precision(6);
    file_.setf(std::ios::fixed, std::ios::floatfield);
    file_ << t << "," << position.x << "," << position.y << "," << position.z << std::endl;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PoseLogger>();
    if (rclcpp::ok())
    {
        rclcpp::spin(node);
    }
    rclcpp::shutdown();
    return 0;
}
