#pragma once
#include <mutex>
#include <atomic>
#include <memory>
#include <vector>
#include <string>
#include <queue>
#include <deque>
#include <utility>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "IKFoM_toolkit/esekfom/esekfom.hpp"

#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl_conversions/pcl_conversions.h>

namespace fastlio
{
#define NUM_MATCH_POINTS (5)

#define SKEW_SYM_MATRX(v) 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0

#define NUM_MAX_POINTS (10000)
    const double G_m_s2 = 9.81;
    typedef pcl::PointXYZINormal PointType;
    typedef pcl::PointCloud<PointType> PointCloudXYZI;
    typedef std::vector<PointType, Eigen::aligned_allocator<PointType>> PointVector;

    struct IMU
    {
        IMU() : acc(Eigen::Vector3d::Zero()), gyro(Eigen::Vector3d::Zero()) {}
        IMU(double t, Eigen::Vector3d a, Eigen::Vector3d g)
            : timestamp(t), acc(a), gyro(g) {}
        IMU(double t, double a1, double a2, double a3, double g1, double g2, double g3)
            : timestamp(t), acc(a1, a2, a3), gyro(g1, g2, g3) {}
        double timestamp = 0.0;
        Eigen::Vector3d acc;
        Eigen::Vector3d gyro;
    };

    bool esti_plane(Eigen::Vector4d &out, const PointVector &points, const double &thresh);

    float sq_dist(const PointType &p1, const PointType &p2);

    typedef MTK::vect<3, double> vect3;
    typedef MTK::SO3<double> SO3;
    typedef MTK::S2<double, 98090, 10000, 1> S2;
    typedef MTK::vect<1, double> vect1;
    typedef MTK::vect<2, double> vect2;
    MTK_BUILD_MANIFOLD(state_ikfom,
                       ((vect3, pos))((SO3, rot))((SO3, offset_R_L_I))((vect3, offset_T_L_I))((vect3, vel))((vect3, bg))((vect3, ba))((S2, grav)));

    MTK_BUILD_MANIFOLD(input_ikfom,
                       ((vect3, acc))((vect3, gyro)));

    MTK_BUILD_MANIFOLD(process_noise_ikfom,
                       ((vect3, ng))((vect3, na))((vect3, nbg))((vect3, nba)));

    MTK::get_cov<process_noise_ikfom>::type process_noise_cov();
    Eigen::Matrix<double, 24, 1> get_f(state_ikfom &s, const input_ikfom &in);
    Eigen::Matrix<double, 24, 23> df_dx(state_ikfom &s, const input_ikfom &in);
    Eigen::Matrix<double, 24, 12> df_dw(state_ikfom &s, const input_ikfom &in);

    template <typename T, typename Ts>
    Eigen::Matrix<T, 3, 3> Exp(const Eigen::Matrix<T, 3, 1> &ang_vel, const Ts &dt)
    {
        T ang_vel_norm = ang_vel.norm();
        Eigen::Matrix<T, 3, 3> Eye3 = Eigen::Matrix<T, 3, 3>::Identity();

        if (ang_vel_norm > 0.0000001)
        {
            Eigen::Matrix<T, 3, 1> r_axis = ang_vel / ang_vel_norm;
            Eigen::Matrix<T, 3, 3> K;

            K << SKEW_SYM_MATRX(r_axis);

            T r_ang = ang_vel_norm * dt;

            return Eye3 + std::sin(r_ang) * K + (1.0 - std::cos(r_ang)) * K * K;
        }
        else
        {
            return Eye3;
        }
    }
}

struct ImuData
{
    std::string topic;
    std::mutex mutex;
    std::deque<fastlio::IMU> buffer;
    double last_timestamp = 0;
    void callback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
};

struct LivoxData
{
    std::string topic;
    std::mutex mutex;
    std::deque<fastlio::PointCloudXYZI::Ptr> buffer;
    std::deque<double> time_buffer;
    double blind = 0.5;
    int filter_num = 3;
    double last_timestamp = 0;
    void callback(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg);
    void livox2pcl(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, fastlio::PointCloudXYZI::Ptr &out);
};

struct MeasureGroup
{
    double lidar_time_begin = 0.0;
    double lidar_time_end = 0.0;
    bool lidar_pushed = false;
    fastlio::PointCloudXYZI::Ptr lidar;
    std::deque<fastlio::IMU> imus;
    bool syncPackage(ImuData &imu_data, LivoxData &livox_data);
};

inline builtin_interfaces::msg::Time secToRosTime(double timestamp)
{
    builtin_interfaces::msg::Time msg;
    if (timestamp <= 0.0)
    {
        msg.sec = 0;
        msg.nanosec = 0;
        return msg;
    }
    const int64_t ns = static_cast<int64_t>(timestamp * 1e9 + 0.5);
    msg.sec = static_cast<int32_t>(ns / 1000000000LL);
    msg.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    return msg;
}

inline double rosTimeToSec(const builtin_interfaces::msg::Time &stamp)
{
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

nav_msgs::msg::Odometry eigen2Odometry(const Eigen::Matrix3d &rot, const Eigen::Vector3d &pos, const std::string &frame_id, const std::string &child_frame_id, const double &timestamp);

geometry_msgs::msg::TransformStamped eigen2Transform(const Eigen::Matrix3d &rot, const Eigen::Vector3d &pos, const std::string &frame_id, const std::string &child_frame_id, const double &timestamp);

sensor_msgs::msg::PointCloud2 pcl2msg(fastlio::PointCloudXYZI::Ptr inp, const std::string &frame_id, const double &timestamp, const rclcpp::Time &fallback_now = rclcpp::Time(0, 0, RCL_ROS_TIME));

Eigen::Vector3d rotate2rpy(Eigen::Matrix3d &rot);

namespace fastlio { class LIOBuilder; }

struct Pose6D
{
    Pose6D()
    {
        idx = 0;
        offset = 0.0;
        local_rot = Eigen::Matrix3d::Identity();
        local_pos = Eigen::Vector3d::Zero();
        global_rot = Eigen::Matrix3d::Identity();
        global_pos = Eigen::Vector3d::Zero();
    }
    Pose6D(int _idx, double _offset, const Eigen::Matrix3d &_rot, const Eigen::Vector3d &_pos)
        : idx(_idx), offset(_offset), local_rot(_rot), local_pos(_pos),
          global_rot(_rot), global_pos(_pos) {}

    void addOffset(const Eigen::Matrix3d &rot_add, const Eigen::Vector3d &pos_add)
    {
        global_rot = rot_add * local_rot;
        global_pos = rot_add * local_pos + pos_add;
    }

    void getOffset(Eigen::Matrix3d &rot_out, Eigen::Vector3d &pos_out) const
    {
        rot_out = global_rot * local_rot.transpose();
        pos_out = global_pos - rot_out * local_pos;
    }

    int idx;
    double offset;
    Eigen::Matrix3d local_rot;
    Eigen::Vector3d local_pos;
    Eigen::Matrix3d global_rot;
    Eigen::Vector3d global_pos;
};

struct LoopPair
{
    LoopPair() = default;
    LoopPair(int _from, int _to, float _score, const Eigen::Matrix3d &_rot, const Eigen::Vector3d &_pos)
        : idx_from(_from), idx_to(_to), score(_score), rot(_rot), pos(_pos) {}

    int idx_from = 0;
    int idx_to = 0;
    Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    double score = 0.0;
};

struct LoopParams
{
    bool activate = true;
    double rad_thresh = 0.4;
    double dist_thresh = 2.5;
    double time_thresh = 30.0;
    double loop_pose_search_radius = 10.0;
    int loop_pose_index_thresh = 5;
    double submap_resolution = 0.2;
    int submap_search_num = 20;
    double loop_icp_thresh = 0.3;
};

struct SharedDataBase
{
    bool key_pose_added = false;
    std::mutex mutex;
    Eigen::Matrix3d offset_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d offset_pos = Eigen::Vector3d::Zero();
    std::vector<Pose6D> key_poses;
    std::vector<LoopPair> loop_pairs;
    std::vector<std::pair<int, int>> loop_indices;
    std::vector<fastlio::PointCloudXYZI::Ptr> key_clouds;

    bool local_ready = false;
    bool reloc_requested = false;
    bool init_reloc_flag = false;
    bool reloc_success = false;
    std::string reloc_pcd_path;
    Eigen::Matrix3d local_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d local_pos = Eigen::Vector3d::Zero();
    Eigen::Matrix4d reloc_init_guess = Eigen::Matrix4d::Identity();
    fastlio::PointCloudXYZI::Ptr local_cloud;
    bool reset_flag = false;
    bool halt_flag = false;

    SharedDataBase()
    {
        local_cloud.reset(new fastlio::PointCloudXYZI());
    }
};
