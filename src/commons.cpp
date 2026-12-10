#include "commons.h"

namespace fastlio
{
    bool esti_plane(Eigen::Vector4d &out, const PointVector &points, const double &thresh)
    {
        Eigen::Matrix<double, NUM_MATCH_POINTS, 3> A;
        Eigen::Matrix<double, NUM_MATCH_POINTS, 1> b;
        A.setZero();
        b.setOnes();
        b *= -1.0f;

        for (int j = 0; j < NUM_MATCH_POINTS; j++)
        {
            A(j, 0) = points[j].x;
            A(j, 1) = points[j].y;
            A(j, 2) = points[j].z;
        }

        Eigen::Matrix<double, 3, 1> normvec = A.colPivHouseholderQr().solve(b);

        double n = normvec.norm();
        out(0) = normvec(0) / n;
        out(1) = normvec(1) / n;
        out(2) = normvec(2) / n;
        out(3) = 1.0 / n;

        for (int j = 0; j < NUM_MATCH_POINTS; j++)
        {
            if (fabs(out(0) * points[j].x + out(1) * points[j].y + out(2) * points[j].z + out(3)) > thresh)
            {
                return false;
            }
        }
        return true;
    }

    float sq_dist(const PointType &p1, const PointType &p2)
    {
        return (p1.x - p2.x) * (p1.x - p2.x) +
               (p1.y - p2.y) * (p1.y - p2.y) +
               (p1.z - p2.z) * (p1.z - p2.z);
    }

    MTK::get_cov<process_noise_ikfom>::type process_noise_cov()
    {
        MTK::get_cov<process_noise_ikfom>::type cov;
        cov.setZero();
        MTK::setDiagonal<process_noise_ikfom, vect3, 0>(cov, &process_noise_ikfom::ng, 0.0001);
        MTK::setDiagonal<process_noise_ikfom, vect3, 3>(cov, &process_noise_ikfom::na, 0.0001);
        MTK::setDiagonal<process_noise_ikfom, vect3, 6>(cov, &process_noise_ikfom::nbg, 0.00001);
        MTK::setDiagonal<process_noise_ikfom, vect3, 9>(cov, &process_noise_ikfom::nba, 0.00001);
        return cov;
    }

    Eigen::Matrix<double, 24, 1> get_f(state_ikfom &s, const input_ikfom &in)
    {
        Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
        vect3 omega;
        in.gyro.boxminus(omega, s.bg);
        vect3 a_inertial = s.rot * (in.acc - s.ba);
        for (int i = 0; i < 3; i++)
        {
            res(i) = s.vel[i];
            res(i + 3) = omega[i];
            res(i + 12) = a_inertial[i] + s.grav[i];
        }
        return res;
    }

    Eigen::Matrix<double, 24, 23> df_dx(state_ikfom &s, const input_ikfom &in)
    {
        Eigen::Matrix<double, 24, 23> cov = Eigen::Matrix<double, 24, 23>::Zero();
        cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
        vect3 acc_;
        in.acc.boxminus(acc_, s.ba);
        vect3 omega;
        in.gyro.boxminus(omega, s.bg);
        cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix() * MTK::hat(acc_);
        cov.template block<3, 3>(12, 18) = -s.rot.toRotationMatrix();
        Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
        Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
        s.S2_Mx(grav_matrix, vec, 21);
        cov.template block<3, 2>(12, 21) = grav_matrix;
        cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity();
        return cov;
    }

    Eigen::Matrix<double, 24, 12> df_dw(state_ikfom &s, const input_ikfom &in)
    {
        (void)in;
        Eigen::Matrix<double, 24, 12> cov = Eigen::Matrix<double, 24, 12>::Zero();
        cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix();
        cov.template block<3, 3>(3, 0) = -Eigen::Matrix3d::Identity();
        cov.template block<3, 3>(15, 6) = Eigen::Matrix3d::Identity();
        cov.template block<3, 3>(18, 9) = Eigen::Matrix3d::Identity();
        return cov;
    }
}

Eigen::Vector3d rotate2rpy(Eigen::Matrix3d &rot)
{
    double roll = atan2(rot(2, 1), rot(2, 2));
    double pitch = asin(-rot(2, 0));
    double yaw = atan2(rot(1, 0), rot(0, 0));

    Eigen::Vector3d euler;
    euler << roll, pitch, yaw;
    return euler;
}

nav_msgs::msg::Odometry eigen2Odometry(const Eigen::Matrix3d &rot, const Eigen::Vector3d &pos, const std::string &frame_id, const std::string &child_frame_id, const double &timestamp)
{
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = frame_id;
    odom.header.stamp = secToRosTime(timestamp);
    odom.child_frame_id = child_frame_id;

    Eigen::Quaterniond q(rot);
    odom.pose.pose.position.x = pos(0);
    odom.pose.pose.position.y = pos(1);
    odom.pose.pose.position.z = pos(2);
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    return odom;
}

geometry_msgs::msg::TransformStamped eigen2Transform(const Eigen::Matrix3d &rot, const Eigen::Vector3d &pos, const std::string &frame_id, const std::string &child_frame_id, const double &timestamp)
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = frame_id;
    transform.header.stamp = secToRosTime(timestamp);
    transform.child_frame_id = child_frame_id;

    transform.transform.translation.x = pos(0);
    transform.transform.translation.y = pos(1);
    transform.transform.translation.z = pos(2);
    Eigen::Quaterniond q(rot);
    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    transform.transform.rotation.w = q.w();
    return transform;
}

sensor_msgs::msg::PointCloud2 pcl2msg(fastlio::PointCloudXYZI::Ptr inp, const std::string &frame_id, const double &timestamp, const rclcpp::Time &fallback_now)
{
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*inp, msg);
    msg.header.stamp = (timestamp < 0.0) ? static_cast<builtin_interfaces::msg::Time>(fallback_now) : secToRosTime(timestamp);
    msg.header.frame_id = frame_id;
    return msg;
}

void ImuData::callback(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex);
    double timestamp = rosTimeToSec(msg->header.stamp);
    if (timestamp < last_timestamp)
    {
        RCLCPP_WARN(rclcpp::get_logger("fastlio_ros2"), "imu loop back, clear buffer, last_timestamp: %f  current_timestamp: %f", last_timestamp, timestamp);
        buffer.clear();
    }
    last_timestamp = timestamp;

    buffer.emplace_back(timestamp,
                        msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z,
                        msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
}

void LivoxData::callback(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex);
    double timestamp = rosTimeToSec(msg->header.stamp);
    if (timestamp < last_timestamp)
    {
        RCLCPP_WARN(rclcpp::get_logger("fastlio_ros2"), "livox loop back, clear buffer, last_timestamp: %f  current_timestamp: %f", last_timestamp, timestamp);
        buffer.clear();
        time_buffer.clear();
    }
    last_timestamp = timestamp;

    fastlio::PointCloudXYZI::Ptr cloud(new fastlio::PointCloudXYZI());
    livox2pcl(msg, cloud);
    buffer.push_back(cloud);
    time_buffer.push_back(timestamp);
}

void LivoxData::livox2pcl(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, fastlio::PointCloudXYZI::Ptr &out)
{
    const int point_count = msg->point_num;
    out->clear();
    out->points.reserve(point_count / filter_num + 1);

    uint32_t cnt = 0;
    for (int i = 0; i < point_count; i++)
    {
        const livox_ros_driver2::msg::CustomPoint &pt = msg->points[i];
        if (pt.line < 4 && (pt.tag & 0x20) == 0)
        {
            cnt++;
            if (cnt % filter_num == 0)
            {
                fastlio::PointType p;
                p.x = pt.x;
                p.y = pt.y;
                p.z = pt.z;
                p.intensity = pt.reflectivity;
                p.curvature = pt.offset_time / 1e6;
                if (blind * blind < p.x * p.x + p.y * p.y + p.z * p.z)
                {
                    out->push_back(p);
                }
            }
        }
    }
}

bool MeasureGroup::syncPackage(ImuData &imu_data, LivoxData &livox_data)
{
    std::lock_guard<std::mutex> imu_lock(imu_data.mutex);
    std::lock_guard<std::mutex> livox_lock(livox_data.mutex);
    if (imu_data.buffer.empty() || livox_data.buffer.empty())
    {
        return false;
    }

    if (!lidar_pushed)
    {
        lidar = livox_data.buffer.front();
        if (lidar->points.empty())
        {
            livox_data.buffer.pop_front();
            livox_data.time_buffer.pop_front();
            return false;
        }
        lidar_time_begin = livox_data.time_buffer.front();
        lidar_time_end = lidar_time_begin + lidar->points.back().curvature / 1000.0;
        lidar_pushed = true;
    }

    if (imu_data.last_timestamp < lidar_time_end)
    {
        return false;
    }

    imus.clear();
    while (!imu_data.buffer.empty() && imu_data.buffer.front().timestamp <= lidar_time_end)
    {
        imus.push_back(imu_data.buffer.front());
        imu_data.buffer.pop_front();
    }

    livox_data.buffer.pop_front();
    livox_data.time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}
