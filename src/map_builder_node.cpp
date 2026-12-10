#include "commons.h"
#include "lio_builder/lio_builder.h"
#include "localizer/icp_localizer.h"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <signal.h>
#include <cstring>
#include <cstdlib>
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>
#include <cstdint>

#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>
#include <pcl/common/transforms.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <fastlio_ros2/srv/save_map.hpp>

#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

static std::atomic<bool> terminate_flag(false);

void signalHandler(int sig)
{
    (void)sig;
    std::cout << "SHUTTING DOWN MAPPING NODE!" << std::endl;
    terminate_flag = true;
}

struct SharedData
{
    bool key_pose_added = false;
    std::mutex mutex;
    Eigen::Matrix3d offset_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d offset_pos = Eigen::Vector3d::Zero();
    std::vector<Pose6D> key_poses;
    std::vector<LoopPair> loop_pairs;
    std::vector<std::pair<int, int>> loop_indices;
    std::vector<fastlio::PointCloudXYZI::Ptr> key_clouds;
    std::uint64_t map_revision = 0;
};

class LoopClosureThread
{
public:
    LoopClosureThread() = default;

    void init();
    void loopCheck();
    void addOdomFactor();
    void addLoopFactor();
    void smoothAndUpdate();
    fastlio::PointCloudXYZI::Ptr getSubMaps(std::vector<Pose6D> &poses,
                                           std::vector<fastlio::PointCloudXYZI::Ptr> &clouds,
                                           int idx, int search_num);

    void operator()()
    {
        while (rclcpp::ok() && !terminate_flag)
        {
            if (loop_rate_)
            {
                loop_rate_->sleep();
            }
            if (terminate_flag)
            {
                break;
            }
            if (!loop_params_.activate)
            {
                continue;
            }

            bool has_new = false;
            {
                std::lock_guard<std::mutex> lock(shared_data_->mutex);
                if (static_cast<int>(shared_data_->key_poses.size()) >= loop_params_.loop_pose_index_thresh &&
                    shared_data_->key_pose_added)
                {
                    local_key_poses_ = shared_data_->key_poses;
                    local_key_clouds_ = shared_data_->key_clouds;
                    shared_data_->key_pose_added = false;
                    has_new = true;
                }
            }

            if (!has_new || local_key_poses_.empty())
            {
                continue;
            }

            loopCheck();
            addOdomFactor();
            addLoopFactor();
            smoothAndUpdate();
        }
    }

    std::shared_ptr<SharedData> shared_data_;
    LoopParams loop_params_;
    std::shared_ptr<rclcpp::WallRate> loop_rate_;
    rclcpp::Logger logger_{rclcpp::get_logger("map_builder_node")};

private:
    std::vector<Pose6D> local_key_poses_;
    std::vector<fastlio::PointCloudXYZI::Ptr> local_key_clouds_;
    int last_added_idx_ = 0;
    int latest_idx_ = 0;
    bool loop_checked_ = false;

    gtsam::Values initial_estimate_;
    gtsam::Values corrected_estimate_;
    std::shared_ptr<gtsam::ISAM2> isam_;
    gtsam::NonlinearFactorGraph gtSAMgraph_;

    pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kdtree_history_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr history_key_cloud_;
    pcl::VoxelGrid<fastlio::PointType>::Ptr voxel_filter_;
    pcl::IterativeClosestPoint<fastlio::PointType, fastlio::PointType>::Ptr icp_;
};

void LoopClosureThread::init()
{
    gtsam::ISAM2Params isam_params;
    isam_params.relinearizeThreshold = 0.1;
    isam_params.relinearizeSkip = 1;
    isam_params.factorization = gtsam::ISAM2Params::CHOLESKY;
    isam_params.cacheLinearizedFactors = false;
    isam_ = std::make_shared<gtsam::ISAM2>(isam_params);

    kdtree_history_.reset(new pcl::KdTreeFLANN<pcl::PointXYZ>());
    history_key_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>());

    voxel_filter_.reset(new pcl::VoxelGrid<fastlio::PointType>());
    voxel_filter_->setLeafSize(loop_params_.submap_resolution,
                               loop_params_.submap_resolution,
                               loop_params_.submap_resolution);

    icp_.reset(new pcl::IterativeClosestPoint<fastlio::PointType, fastlio::PointType>());
    icp_->setMaximumIterations(50);
    icp_->setTransformationEpsilon(1e-6);
    icp_->setEuclideanFitnessEpsilon(1e-6);
    icp_->setMaxCorrespondenceDistance(100.0);
}

inline fastlio::PointCloudXYZI::Ptr LoopClosureThread::getSubMaps(std::vector<Pose6D> &poses,
                                                                 std::vector<fastlio::PointCloudXYZI::Ptr> &clouds,
                                                                 int idx, int search_num)
{
    fastlio::PointCloudXYZI::Ptr submap_cloud(new fastlio::PointCloudXYZI());
    int n = static_cast<int>(poses.size());
    int start_idx = std::max(0, idx - search_num);
    int end_idx = std::min(n - 1, idx + search_num);

    for (int i = start_idx; i <= end_idx; i++)
    {
        const Pose6D &pf = poses[i];
        if (pf.idx < 0 || pf.idx >= static_cast<int>(clouds.size()) || !clouds[pf.idx] || clouds[pf.idx]->empty())
        {
            continue;
        }
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T.block<3, 3>(0, 0) = pf.global_rot;
        T.block<3, 1>(0, 3) = pf.global_pos;
        fastlio::PointCloudXYZI::Ptr transformed(new fastlio::PointCloudXYZI());
        pcl::transformPointCloud(*clouds[pf.idx], *transformed, T);
        *submap_cloud += *transformed;
    }

    voxel_filter_->setInputCloud(submap_cloud);
    voxel_filter_->filter(*submap_cloud);
    return submap_cloud;
}

void LoopClosureThread::loopCheck()
{
    if (local_key_poses_.empty())
    {
        return;
    }

    latest_idx_ = static_cast<int>(local_key_poses_.size()) - 1;
    history_key_cloud_->clear();
    for (const auto &p : local_key_poses_)
    {
        pcl::PointXYZ pt;
        pt.x = static_cast<float>(p.global_pos(0));
        pt.y = static_cast<float>(p.global_pos(1));
        pt.z = static_cast<float>(p.global_pos(2));
        history_key_cloud_->push_back(pt);
    }

    kdtree_history_->setInputCloud(history_key_cloud_);
    std::vector<int> point_idx;
    std::vector<float> point_dist;
    kdtree_history_->radiusSearch(history_key_cloud_->back(),
                                  loop_params_.loop_pose_search_radius,
                                  point_idx, point_dist);

    int loop_candidate = -1;
    for (int idx : point_idx)
    {
        if (std::fabs(local_key_poses_[idx].offset - local_key_poses_.back().offset) > loop_params_.time_thresh)
        {
            loop_candidate = idx;
            break;
        }
    }

    if (loop_candidate == -1 || loop_candidate == latest_idx_ ||
        (latest_idx_ - loop_candidate) < loop_params_.loop_pose_index_thresh)
    {
        return;
    }

    auto submap_cur = getSubMaps(local_key_poses_, local_key_clouds_, latest_idx_, 0);
    auto submap_old = getSubMaps(local_key_poses_, local_key_clouds_, loop_candidate, loop_params_.submap_search_num);

    if (!submap_old || submap_old->empty() || !submap_cur || submap_cur->empty())
    {
        return;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr old_xyzi(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointCloud<pcl::PointXYZI>::Ptr cur_xyzi(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::copyPointCloud(*submap_old, *old_xyzi);
    pcl::copyPointCloud(*submap_cur, *cur_xyzi);
    fastlio::PointCloudXYZI::Ptr old_norm = fastlio::IcpLocalizer::addNorm(old_xyzi);
    fastlio::PointCloudXYZI::Ptr cur_norm = fastlio::IcpLocalizer::addNorm(cur_xyzi);

    icp_->setInputSource(cur_norm);
    icp_->setInputTarget(old_norm);
    fastlio::PointCloudXYZI::Ptr aligned(new fastlio::PointCloudXYZI());
    icp_->align(*aligned);

    float fitness = static_cast<float>(icp_->getFitnessScore());
    if (!icp_->hasConverged() || !(fitness <= loop_params_.loop_icp_thresh))
    {
        return;
    }

    RCLCPP_INFO(logger_, "Detected LOOP: %d %d %f", loop_candidate, latest_idx_, fitness);

    Eigen::Matrix4d T_icp = icp_->getFinalTransformation().cast<double>();
    Eigen::Matrix3d R_icp = T_icp.block<3, 3>(0, 0);
    Eigen::Vector3d t_icp = T_icp.block<3, 1>(0, 3);

    const Pose6D &p_old = local_key_poses_[loop_candidate];
    const Pose6D &p_cur = local_key_poses_[latest_idx_];

    Eigen::Matrix3d R_cur_corr = R_icp * p_cur.global_rot;
    Eigen::Vector3d t_cur_corr = R_icp * p_cur.global_pos + t_icp;

    Eigen::Matrix3d rel_rot = p_old.global_rot.transpose() * R_cur_corr;
    Eigen::Vector3d rel_pos = p_old.global_rot.transpose() * (t_cur_corr - p_old.global_pos);

    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        shared_data_->loop_indices.emplace_back(loop_candidate, latest_idx_);
        shared_data_->loop_pairs.emplace_back(loop_candidate, latest_idx_, fitness, rel_rot, rel_pos);
    }
    loop_checked_ = true;
}

void LoopClosureThread::addOdomFactor()
{
    int n = static_cast<int>(local_key_poses_.size());
    for (int i = last_added_idx_; i < n; i++)
    {
        const Pose6D &cur = local_key_poses_[i];
        const gtsam::Pose3 p_cur(gtsam::Rot3(cur.local_rot), gtsam::Point3(cur.local_pos));
        initial_estimate_.insert(i, p_cur);
        if (i == 0)
        {
            gtsam::noiseModel::Diagonal::shared_ptr prior_noise =
                gtsam::noiseModel::Diagonal::Variances(Eigen::VectorXd::Constant(6, 1e-12));
            gtSAMgraph_.add(gtsam::PriorFactor<gtsam::Pose3>(0, p_cur, prior_noise));
            continue;
        }

        const Pose6D &prev = local_key_poses_[i - 1];
        const Eigen::Matrix3d rel_rot = prev.local_rot.transpose() * cur.local_rot;
        const Eigen::Vector3d rel_pos = prev.local_rot.transpose() * (cur.local_pos - prev.local_pos);
        Eigen::VectorXd odom_var(6);
        odom_var << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-6;
        gtsam::noiseModel::Diagonal::shared_ptr odom_noise =
            gtsam::noiseModel::Diagonal::Variances(odom_var);
        const gtsam::Pose3 rel{gtsam::Rot3(rel_rot), gtsam::Point3(rel_pos)};
        gtSAMgraph_.add(gtsam::BetweenFactor<gtsam::Pose3>(i - 1, i, rel, odom_noise));
    }
    last_added_idx_ = n;
}

void LoopClosureThread::addLoopFactor()
{
    if (!loop_checked_)
    {
        return;
    }

    std::vector<LoopPair> pairs;
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        pairs.swap(shared_data_->loop_pairs);
    }

    for (const auto &lp : pairs)
    {
        gtsam::Pose3 rel(gtsam::Rot3(lp.rot), gtsam::Point3(lp.pos));
        gtsam::noiseModel::Diagonal::shared_ptr loop_noise =
            gtsam::noiseModel::Diagonal::Variances(Eigen::Matrix<double, 6, 1>::Constant(lp.score));
        gtSAMgraph_.add(gtsam::BetweenFactor<gtsam::Pose3>(lp.idx_from, lp.idx_to, rel, loop_noise));
    }
}

void LoopClosureThread::smoothAndUpdate()
{
    isam_->update(gtSAMgraph_, initial_estimate_);
    isam_->update();
    if (loop_checked_)
    {
        isam_->update();
        isam_->update();
        isam_->update();
        isam_->update();
        isam_->update();
        loop_checked_ = false;
    }

    gtSAMgraph_.resize(0);
    initial_estimate_.clear();

    corrected_estimate_ = isam_->calculateBestEstimate();

    gtsam::Pose3 p_last = corrected_estimate_.at<gtsam::Pose3>(latest_idx_);
    local_key_poses_[latest_idx_].global_rot = p_last.rotation().matrix();
    local_key_poses_[latest_idx_].global_pos = p_last.translation();

    Eigen::Matrix3d offset_rot;
    Eigen::Vector3d offset_pos;
    local_key_poses_[latest_idx_].getOffset(offset_rot, offset_pos);

    std::lock_guard<std::mutex> lock(shared_data_->mutex);
    shared_data_->offset_rot = offset_rot;
    shared_data_->offset_pos = offset_pos;

    for (int i = 0; i <= latest_idx_; i++)
    {
        gtsam::Pose3 p = corrected_estimate_.at<gtsam::Pose3>(i);
        shared_data_->key_poses[i].global_rot = p.rotation().matrix();
        shared_data_->key_poses[i].global_pos = p.translation();
    }
    for (size_t i = latest_idx_ + 1; i < shared_data_->key_poses.size(); i++)
    {
        shared_data_->key_poses[i].addOffset(offset_rot, offset_pos);
    }
    ++shared_data_->map_revision;
}

class MapBuilderROS : public rclcpp::Node
{
public:
    explicit MapBuilderROS(std::shared_ptr<SharedData> shared_data);
    ~MapBuilderROS() override = default;

    void run(rclcpp::executors::SingleThreadedExecutor &executor);

private:
    void initPatams();
    void initPublishers();
    void initSubscribers();
    void addKeyPose();
    void publishLocalPath();
    void publishGlobalPath();
    void publishLoopMark();
    void publishMap();
    void saveMapToFile(const std::string &path, double resolution);
    void saveMapCallback(const std::shared_ptr<fastlio_ros2::srv::SaveMap::Request> req,
                         std::shared_ptr<fastlio_ros2::srv::SaveMap::Response> res);

    std::string map_frame_, local_frame_, body_frame_;
    double current_time_ = 0.0;
    fastlio::state_ikfom current_state_;

    ImuData imu_data_;
    LivoxData livox_data_;

    fastlio::LioParams lio_params_;
    std::shared_ptr<fastlio::LIOBuilder> lio_builder_;
    std::shared_ptr<SharedData> shared_data_;

    std::shared_ptr<rclcpp::WallRate> local_rate_;
    std::shared_ptr<rclcpp::WallRate> loop_rate_;
    LoopClosureThread loop_closure_thread_;
    std::shared_ptr<std::thread> loop_thread_;

    tf2_ros::TransformBroadcaster br_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_livox_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_body_, pub_cloud_local_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_loop_mark_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_local_path_, pub_global_path_;
    rclcpp::Service<fastlio_ros2::srv::SaveMap>::SharedPtr srv_save_map_;

    bool autosave_activate_ = true;
    std::string autosave_path_;
    double autosave_resolution_ = 0.2;
    pcl::PCDWriter pcd_writer_;
};

void MapBuilderROS::initPatams()
{
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    local_frame_ = this->declare_parameter<std::string>("local_frame", "local");
    body_frame_ = this->declare_parameter<std::string>("body_frame", "body");
    imu_data_.topic = this->declare_parameter<std::string>("imu_topic", "/livox/imu");
    livox_data_.topic = this->declare_parameter<std::string>("livox_topic", "/livox/lidar");

    double local_rate_hz = this->declare_parameter<double>("local_rate", 20.0);
    double loop_rate_hz = this->declare_parameter<double>("loop_rate", 1.0);
    local_rate_ = std::make_shared<rclcpp::WallRate>(local_rate_hz);
    loop_rate_ = std::make_shared<rclcpp::WallRate>(loop_rate_hz);

    lio_params_.det_range = this->declare_parameter<double>("lio_builder.det_range", 100.0);
    lio_params_.cube_len = this->declare_parameter<double>("lio_builder.cube_len", 500.0);
    lio_params_.resolution = this->declare_parameter<double>("lio_builder.resolution", 0.1);
    lio_params_.move_thresh = this->declare_parameter<double>("lio_builder.move_thresh", 1.5);
    lio_params_.align_gravity = this->declare_parameter<bool>("lio_builder.align_gravity", true);
    lio_params_.imu_ext_rot = this->declare_parameter<std::vector<double>>("lio_builder.imu_ext_rot", std::vector<double>());
    lio_params_.imu_ext_pos = this->declare_parameter<std::vector<double>>("lio_builder.imu_ext_pos", std::vector<double>());

    loop_closure_thread_.loop_params_.activate = this->declare_parameter<bool>("loop_closure.activate", true);
    loop_closure_thread_.loop_params_.rad_thresh = this->declare_parameter<double>("loop_closure.rad_thresh", 0.4);
    loop_closure_thread_.loop_params_.dist_thresh = this->declare_parameter<double>("loop_closure.dist_thresh", 2.5);
    loop_closure_thread_.loop_params_.time_thresh = this->declare_parameter<double>("loop_closure.time_thresh", 30.0);
    loop_closure_thread_.loop_params_.loop_pose_search_radius = this->declare_parameter<double>("loop_closure.loop_pose_search_radius", 10.0);
    loop_closure_thread_.loop_params_.loop_pose_index_thresh = this->declare_parameter<int>("loop_closure.loop_pose_index_thresh", 5);
    loop_closure_thread_.loop_params_.submap_resolution = this->declare_parameter<double>("loop_closure.submap_resolution", 0.2);
    loop_closure_thread_.loop_params_.submap_search_num = this->declare_parameter<int>("loop_closure.submap_search_num", 20);
    loop_closure_thread_.loop_params_.loop_icp_thresh = this->declare_parameter<double>("loop_closure.loop_icp_thresh", 0.3);

    autosave_activate_ = this->declare_parameter<bool>("autosave.activate", true);
    autosave_path_ = this->declare_parameter<std::string>("autosave.save_path", "/tmp/map.pcd");
    if (autosave_path_.size() >= 2 && autosave_path_[0] == '~' && autosave_path_[1] == '/')
    {
        const char *home = std::getenv("HOME");
        autosave_path_ = std::string(home ? home : "/tmp") + autosave_path_.substr(1);
    }
    autosave_resolution_ = this->declare_parameter<double>("autosave.resolution", 0.2);

    RCLCPP_INFO(this->get_logger(), "Autosave on shutdown: %s", autosave_activate_ ? "Enabled" : "Disabled");
    if (autosave_activate_)
    {
        RCLCPP_INFO(this->get_logger(), "Autosave path: %s", autosave_path_.c_str());
        RCLCPP_INFO(this->get_logger(), "Autosave resolution: %f", autosave_resolution_);
    }
}

void MapBuilderROS::initSubscribers()
{
    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1000);
    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
        imu_data_.topic, sensor_qos, std::bind(&ImuData::callback, &imu_data_, std::placeholders::_1));
    sub_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        livox_data_.topic, sensor_qos, std::bind(&LivoxData::callback, &livox_data_, std::placeholders::_1));
}

void MapBuilderROS::initPublishers()
{
    pub_cloud_local_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("local_cloud", rclcpp::QoS(100).reliable());
    pub_cloud_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", rclcpp::QoS(100).reliable());
    pub_map_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("global_map", rclcpp::QoS(1).reliable().transient_local());
    pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("slam_odom", rclcpp::QoS(1000).reliable());
    pub_loop_mark_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("loop_mark", rclcpp::QoS(1000).reliable());
    pub_local_path_ = this->create_publisher<nav_msgs::msg::Path>("local_path", rclcpp::QoS(100).reliable());
    pub_global_path_ = this->create_publisher<nav_msgs::msg::Path>("global_path", rclcpp::QoS(100).reliable());
}

MapBuilderROS::MapBuilderROS(std::shared_ptr<SharedData> shared_data)
    : Node("map_builder_node"), shared_data_(shared_data), br_(*this)
{
    initPatams();
    initSubscribers();
    initPublishers();

    srv_save_map_ = this->create_service<fastlio_ros2::srv::SaveMap>(
        "save_map", std::bind(&MapBuilderROS::saveMapCallback, this, std::placeholders::_1, std::placeholders::_2));

    lio_builder_ = std::make_shared<fastlio::LIOBuilder>(lio_params_);
    loop_closure_thread_.loop_rate_ = loop_rate_;
    loop_closure_thread_.shared_data_ = shared_data_;
    loop_closure_thread_.logger_ = this->get_logger();
    loop_closure_thread_.init();
    loop_thread_ = std::make_shared<std::thread>(std::ref(loop_closure_thread_));
}

void MapBuilderROS::addKeyPose()
{
    int idx = static_cast<int>(shared_data_->key_poses.size());
    if (shared_data_->key_poses.empty())
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        shared_data_->key_poses.emplace_back(idx, current_time_, current_state_.rot.toRotationMatrix(), current_state_.pos);
        shared_data_->key_poses.back().addOffset(shared_data_->offset_rot, shared_data_->offset_pos);
        shared_data_->key_pose_added = true;
        shared_data_->key_clouds.push_back(lio_builder_->cloudUndistortedBody());
        ++shared_data_->map_revision;
        return;
    }

    const Pose6D &last = shared_data_->key_poses.back();
    Eigen::Matrix3d cur_rot = current_state_.rot.toRotationMatrix();
    Eigen::Matrix3d delta_rot = last.local_rot.transpose() * cur_rot;
    Eigen::Vector3d delta_pos = last.local_rot.transpose() * (current_state_.pos - last.local_pos);
    Eigen::Vector3d rpy = rotate2rpy(delta_rot);

    if (delta_pos.norm() > loop_closure_thread_.loop_params_.dist_thresh ||
        std::fabs(rpy(0)) > loop_closure_thread_.loop_params_.rad_thresh ||
        std::fabs(rpy(1)) > loop_closure_thread_.loop_params_.rad_thresh ||
        std::fabs(rpy(2)) > loop_closure_thread_.loop_params_.rad_thresh)
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        shared_data_->key_poses.emplace_back(idx, current_time_, current_state_.rot.toRotationMatrix(), current_state_.pos);
        shared_data_->key_poses.back().addOffset(shared_data_->offset_rot, shared_data_->offset_pos);
        shared_data_->key_pose_added = true;
        shared_data_->key_clouds.push_back(lio_builder_->cloudUndistortedBody());
        ++shared_data_->map_revision;
    }
}

void MapBuilderROS::publishLocalPath()
{
    if (pub_local_path_->get_subscription_count() == 0)
    {
        return;
    }
    std::vector<Pose6D> poses;
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        poses = shared_data_->key_poses;
    }
    if (poses.empty())
    {
        return;
    }
    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = secToRosTime(current_time_);
    for (const auto &p : poses)
    {
        geometry_msgs::msg::PoseStamped ps;
        ps.header.frame_id = map_frame_;
        ps.header.stamp = secToRosTime(current_time_);
        ps.pose.position.x = p.local_pos(0);
        ps.pose.position.y = p.local_pos(1);
        ps.pose.position.z = p.local_pos(2);
        Eigen::Quaterniond q(p.local_rot);
        ps.pose.orientation.x = q.x();
        ps.pose.orientation.y = q.y();
        ps.pose.orientation.z = q.z();
        ps.pose.orientation.w = q.w();
        path.poses.push_back(ps);
    }
    pub_local_path_->publish(path);
}

void MapBuilderROS::publishGlobalPath()
{
    if (pub_global_path_->get_subscription_count() == 0)
    {
        return;
    }
    std::vector<Pose6D> poses;
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        poses = shared_data_->key_poses;
    }
    if (poses.empty())
    {
        return;
    }
    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = secToRosTime(current_time_);
    for (const auto &p : poses)
    {
        geometry_msgs::msg::PoseStamped ps;
        ps.header.frame_id = map_frame_;
        ps.header.stamp = secToRosTime(current_time_);
        ps.pose.position.x = p.global_pos(0);
        ps.pose.position.y = p.global_pos(1);
        ps.pose.position.z = p.global_pos(2);
        Eigen::Quaterniond q(p.global_rot);
        ps.pose.orientation.x = q.x();
        ps.pose.orientation.y = q.y();
        ps.pose.orientation.z = q.z();
        ps.pose.orientation.w = q.w();
        path.poses.push_back(ps);
    }
    pub_global_path_->publish(path);
}

void MapBuilderROS::publishLoopMark()
{
    if (pub_loop_mark_->get_subscription_count() == 0)
    {
        return;
    }
    std::vector<Pose6D> poses;
    std::vector<std::pair<int, int>> loops;
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        poses = shared_data_->key_poses;
        loops = shared_data_->loop_indices;
    }
    if (loops.empty())
    {
        return;
    }

    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker nodes_marker;
    nodes_marker.header.frame_id = map_frame_;
    nodes_marker.header.stamp = secToRosTime(current_time_);
    nodes_marker.ns = "loop_nodes";
    nodes_marker.id = 0;
    nodes_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    nodes_marker.action = visualization_msgs::msg::Marker::ADD;
    nodes_marker.scale.x = 0.3;
    nodes_marker.scale.y = 0.3;
    nodes_marker.scale.z = 0.3;
    nodes_marker.color.r = 1.0;
    nodes_marker.color.g = 0.0;
    nodes_marker.color.b = 0.8;
    nodes_marker.color.a = 1.0;

    visualization_msgs::msg::Marker edges_marker;
    edges_marker.header.frame_id = map_frame_;
    edges_marker.header.stamp = secToRosTime(current_time_);
    edges_marker.ns = "loop_edges";
    edges_marker.id = 1;
    edges_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    edges_marker.action = visualization_msgs::msg::Marker::ADD;
    edges_marker.scale.x = 0.1;
    edges_marker.color.r = 0.0;
    edges_marker.color.g = 0.8;
    edges_marker.color.b = 1.0;
    edges_marker.color.a = 1.0;

    for (const auto &pair : loops)
    {
        const Pose6D &p0 = poses[pair.first];
        const Pose6D &p1 = poses[pair.second];
        geometry_msgs::msg::Point pt0, pt1;
        pt0.x = p0.global_pos(0); pt0.y = p0.global_pos(1); pt0.z = p0.global_pos(2);
        pt1.x = p1.global_pos(0); pt1.y = p1.global_pos(1); pt1.z = p1.global_pos(2);
        nodes_marker.points.push_back(pt0);
        nodes_marker.points.push_back(pt1);
        edges_marker.points.push_back(pt0);
        edges_marker.points.push_back(pt1);
    }

    marker_array.markers.push_back(nodes_marker);
    marker_array.markers.push_back(edges_marker);
    pub_loop_mark_->publish(marker_array);
}

static fastlio::PointCloudXYZI::Ptr buildMapCloud(
    const std::vector<Pose6D> &poses,
    const std::vector<fastlio::PointCloudXYZI::Ptr> &clouds,
    double resolution)
{
    fastlio::PointCloudXYZI::Ptr combined(new fastlio::PointCloudXYZI());
    fastlio::PointCloudXYZI transformed;
    for (const auto &p : poses)
    {
        if (p.idx < 0 || p.idx >= static_cast<int>(clouds.size()) || !clouds[p.idx] || clouds[p.idx]->empty())
        {
            continue;
        }
        const Eigen::Quaternionf rotation(p.global_rot.cast<float>());
        const Eigen::Vector3f translation = p.global_pos.cast<float>();
        pcl::transformPointCloud(*clouds[p.idx], transformed, translation, rotation);
        *combined += transformed;
    }

    if (!combined->empty() && resolution > 0.0)
    {
        pcl::VoxelGrid<fastlio::PointType> voxel;
        voxel.setLeafSize(resolution, resolution, resolution);
        voxel.setInputCloud(combined);
        voxel.filter(*combined);
    }
    return combined;
}

void MapBuilderROS::publishMap()
{
    rclcpp::WallRate rate(1.0);
    std::uint64_t published_revision = 0;
    while (rclcpp::ok() && !terminate_flag)
    {
        if (pub_map_->get_subscription_count() > 0)
        {
            std::vector<Pose6D> poses;
            std::vector<fastlio::PointCloudXYZI::Ptr> clouds;
            std::uint64_t revision;
            {
                std::lock_guard<std::mutex> lock(shared_data_->mutex);
                revision = shared_data_->map_revision;
                if (revision != published_revision)
                {
                    poses = shared_data_->key_poses;
                    clouds = shared_data_->key_clouds;
                }
            }
            if (!poses.empty())
            {
                try
                {
                    const auto map = buildMapCloud(poses, clouds, lio_params_.resolution);
                    if (!map->empty())
                    {
                        pub_map_->publish(pcl2msg(map, map_frame_, poses.back().offset, this->now()));
                        published_revision = revision;
                    }
                }
                catch (const std::exception &e)
                {
                    RCLCPP_ERROR(this->get_logger(), "Failed to publish map: %s", e.what());
                }
            }
        }
        rate.sleep();
    }
}

void MapBuilderROS::saveMapToFile(const std::string &path, double resolution)
{
    std::vector<Pose6D> poses;
    std::vector<fastlio::PointCloudXYZI::Ptr> clouds;
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        poses = shared_data_->key_poses;
        clouds = shared_data_->key_clouds;
    }
    if (poses.empty())
    {
        RCLCPP_WARN(this->get_logger(), "No key poses, map is empty. Nothing to save.");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Start generating final map...");
    if (resolution > 0.0)
    {
        RCLCPP_INFO(this->get_logger(), "Downsampling final map with resolution: %f", resolution);
    }
    const auto combined = buildMapCloud(poses, clouds, resolution);
    if (combined->empty())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to generate map: combined cloud is empty.");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Saving final map to: %s", path.c_str());
    if (pcd_writer_.writeBinaryCompressed(path, *combined) != 0)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to save map.");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Map saved successfully!");
}

void MapBuilderROS::saveMapCallback(const std::shared_ptr<fastlio_ros2::srv::SaveMap::Request> req,
                                    std::shared_ptr<fastlio_ros2::srv::SaveMap::Response> res)
{
    try
    {
        if (req->save_path.empty())
        {
            res->status = 0;
            res->message = "Failed to save map.";
            return;
        }
        saveMapToFile(req->save_path, req->resolution);
        res->status = 1;
        res->message = "Save map success!";
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to save map: %s", e.what());
        res->status = 0;
        res->message = "Failed to save map.";
    }
}

void MapBuilderROS::run(rclcpp::executors::SingleThreadedExecutor &executor)
{
    std::thread map_thread(&MapBuilderROS::publishMap, this);
    MeasureGroup meas;
    while (rclcpp::ok() && !terminate_flag)
    {
        // In Humble, spin_some handles at most one sample per subscription per call.
        executor.spin_all(std::chrono::milliseconds(5));
        if (terminate_flag)
        {
            break;
        }

        if (!meas.syncPackage(imu_data_, livox_data_))
        {
            // Wait for input instead of sleeping through new IMU samples.
            executor.spin_once(local_rate_->period());
            continue;
        }

        lio_builder_->mapping(meas);
        if (lio_builder_->currentStatus() == fastlio::Status::INITIALIZE)
        {
            continue;
        }

        current_time_ = meas.lidar_time_end;
        current_state_ = lio_builder_->currentState();

        {
            std::lock_guard<std::mutex> lock(shared_data_->mutex);
            br_.sendTransform(eigen2Transform(shared_data_->offset_rot, shared_data_->offset_pos,
                                              map_frame_, local_frame_, current_time_));
        }

        Eigen::Matrix3d rot = current_state_.rot.toRotationMatrix();
        br_.sendTransform(eigen2Transform(rot, current_state_.pos,
                                          local_frame_, body_frame_, current_time_));

        if (pub_odom_->get_subscription_count() > 0)
        {
            pub_odom_->publish(eigen2Odometry(rot, current_state_.pos,
                                              local_frame_, body_frame_, current_time_));
        }

        addKeyPose();

        if (pub_cloud_body_->get_subscription_count() > 0)
        {
            pub_cloud_body_->publish(pcl2msg(lio_builder_->cloudUndistortedBody(), body_frame_, current_time_, this->now()));
        }
        if (pub_cloud_local_->get_subscription_count() > 0)
        {
            pub_cloud_local_->publish(pcl2msg(lio_builder_->cloudWorld(), local_frame_, current_time_, this->now()));
        }

        publishLocalPath();
        publishGlobalPath();
        publishLoopMark();
    }

    map_thread.join();
    if (loop_thread_ && loop_thread_->joinable())
    {
        loop_thread_->join();
    }
    std::cout << "MAPPING NODE IS DOWN!" << std::endl;

    if (autosave_activate_ && !autosave_path_.empty())
    {
        try
        {
            saveMapToFile(autosave_path_, autosave_resolution_);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Autosave failed: %s", e.what());
        }
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = signalHandler;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    auto shared_data = std::make_shared<SharedData>();
    auto node = std::make_shared<MapBuilderROS>(shared_data);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    node->run(executor);
    rclcpp::shutdown();
    return 0;
}
