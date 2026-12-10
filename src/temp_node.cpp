#include "commons.h"
#include "lio_builder/lio_builder.h"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("temp_node");
    tf2_ros::TransformBroadcaster br(*node);

    ImuData imu_data;
    LivoxData livox_data;
    std::string local_frame = "local";
    std::string body_frame = "body";

    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1000);
    auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(
        "/livox/imu", sensor_qos, std::bind(&ImuData::callback, &imu_data, std::placeholders::_1));
    auto sub_livox = node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "/livox/lidar", sensor_qos, std::bind(&LivoxData::callback, &livox_data, std::placeholders::_1));

    auto pub_local_cloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("local_cloud", rclcpp::QoS(100).reliable());
    auto pub_body_cloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", rclcpp::QoS(100).reliable());

    rclcpp::WallRate rate(50.0);
    fastlio::LioParams params;
    params.align_gravity = true;
    fastlio::LIOBuilder lio_builder(params);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    MeasureGroup meas;
    while (rclcpp::ok())
    {
        executor.spin_some();

        if (!meas.syncPackage(imu_data, livox_data))
        {
            rate.sleep();
            continue;
        }

        lio_builder.mapping(meas);

        if (lio_builder.currentStatus() == fastlio::Status::INITIALIZE)
        {
            continue;
        }

        fastlio::state_ikfom state = lio_builder.currentState();
        double stamp = meas.lidar_time_end;

        br.sendTransform(eigen2Transform(state.rot.toRotationMatrix(), state.pos,
                                         local_frame, body_frame, stamp));

        pub_local_cloud->publish(pcl2msg(lio_builder.cloudWorld(), local_frame, stamp, node->now()));
        pub_body_cloud->publish(pcl2msg(lio_builder.cloudUndistortedBody(), body_frame, stamp, node->now()));
    }

    rclcpp::shutdown();
    return 0;
}
