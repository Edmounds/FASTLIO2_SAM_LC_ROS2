#include "commons.h"
#include "lio_builder/lio_builder.h"
#include "localizer/icp_localizer.h"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <signal.h>
#include <cstring>
#include <thread>
#include <mutex>
#include <atomic>

#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <fastlio_ros2/srv/slam_start.hpp>
#include <fastlio_ros2/srv/slam_hold.hpp>
#include <fastlio_ros2/srv/slam_re_loc.hpp>
#include <fastlio_ros2/srv/slam_reloc_check.hpp>
#include <fastlio_ros2/srv/map_convert.hpp>

static std::atomic<bool> terminate_flag(false);

void signalHandler(int sig)
{
    (void)sig;
    std::cout << "SHUTTING DOWN LOCALIZER NODE!" << std::endl;
    terminate_flag = true;
}

struct SharedData
{
    std::mutex mutex;
    std::mutex local_mutex;
    bool local_ready = false;
    bool reloc_requested = false;
    bool init_reloc_flag = false;
    bool reloc_success = false;
    std::string reloc_pcd_path;
    Eigen::Matrix3d offset_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d offset_pos = Eigen::Vector3d::Zero();
    Eigen::Matrix3d local_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d local_pos = Eigen::Vector3d::Zero();
    Eigen::Matrix4d reloc_init_guess = Eigen::Matrix4d::Identity();
    fastlio::PointCloudXYZI::Ptr local_cloud;
    bool reset_flag = false;
    bool halt_flag = false;
};

class LocalizerThread
{
public:
    LocalizerThread() = default;

    void setLoopRate(std::shared_ptr<rclcpp::WallRate> rate) { loop_rate_ = rate; }
    void setSharedData(std::shared_ptr<SharedData> data) { shared_data_ = data; }
    void setLocalizer(std::shared_ptr<fastlio::IcpLocalizer> localizer) { icp_localizer_ = localizer; }

    void operator()()
    {
        scan_.reset(new pcl::PointCloud<pcl::PointXYZI>());
        while (rclcpp::ok() && !terminate_flag)
        {
            loop_rate_->sleep();
            if (terminate_flag)
            {
                return;
            }

            if (shared_data_->halt_flag ||
                !shared_data_->reloc_requested ||
                !shared_data_->local_ready)
            {
                continue;
            }

            transform_.setIdentity();
            Eigen::Matrix4d tracking_guess = Eigen::Matrix4d::Identity();

            {
                std::lock_guard<std::mutex> lock(shared_data_->local_mutex);
                shared_data_->local_ready = false;
                local_rot_ = shared_data_->local_rot;
                local_pos_ = shared_data_->local_pos;
                tracking_guess.block<3, 3>(0, 0) = shared_data_->offset_rot * local_rot_;
                tracking_guess.block<3, 1>(0, 3) = shared_data_->offset_rot * local_pos_ + shared_data_->offset_pos;
                if (!shared_data_->local_cloud || shared_data_->local_cloud->empty())
                {
                    continue;
                }
                pcl::copyPointCloud(*shared_data_->local_cloud, *scan_);
            }

            if (shared_data_->init_reloc_flag)
            {
                std::lock_guard<std::mutex> lock(shared_data_->mutex);
                shared_data_->init_reloc_flag = false;
                icp_localizer_->init(shared_data_->reloc_pcd_path, false);
                transform_ = icp_localizer_->multi_align_sync(scan_, shared_data_->reloc_init_guess);
                if (icp_localizer_->isSuccess())
                {
                    shared_data_->reloc_requested = true;
                    shared_data_->reloc_success = true;
                }
                else
                {
                    shared_data_->reloc_requested = false;
                    shared_data_->reloc_success = false;
                    continue;
                }
            }
            else
            {
                transform_ = icp_localizer_->align(scan_, tracking_guess);
                if (!icp_localizer_->isSuccess())
                {
                    continue;
                }
            }

            std::lock_guard<std::mutex> lock(shared_data_->local_mutex);
            shared_data_->offset_rot = transform_.block<3, 3>(0, 0) * local_rot_.transpose();
            shared_data_->offset_pos = -transform_.block<3, 3>(0, 0) * local_rot_.transpose() * local_pos_ +
                                       transform_.block<3, 1>(0, 3);
        }
    }

private:
    std::shared_ptr<SharedData> shared_data_;
    std::shared_ptr<fastlio::IcpLocalizer> icp_localizer_;
    std::shared_ptr<rclcpp::WallRate> loop_rate_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr scan_;
    Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
    Eigen::Matrix3d local_rot_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d local_pos_ = Eigen::Vector3d::Zero();
};

class LocalizerROS : public rclcpp::Node
{
public:
    explicit LocalizerROS(std::shared_ptr<SharedData> shared_data);
    ~LocalizerROS() override = default;

    void run(rclcpp::executors::SingleThreadedExecutor &executor);

private:
    void initParams();
    void initSubscribers();
    void initPublishers();
    void initServices();
    void relocCallback(const std::shared_ptr<fastlio_ros2::srv::SlamReLoc::Request> req,
                       std::shared_ptr<fastlio_ros2::srv::SlamReLoc::Response> res);
    void mapConvertCallback(const std::shared_ptr<fastlio_ros2::srv::MapConvert::Request> req,
                            std::shared_ptr<fastlio_ros2::srv::MapConvert::Response> res);
    void slamHoldCallback(const std::shared_ptr<fastlio_ros2::srv::SlamHold::Request> req,
                          std::shared_ptr<fastlio_ros2::srv::SlamHold::Response> res);
    void slamStartCallback(const std::shared_ptr<fastlio_ros2::srv::SlamStart::Request> req,
                           std::shared_ptr<fastlio_ros2::srv::SlamStart::Response> res);
    void slamRelocCheckCallback(const std::shared_ptr<fastlio_ros2::srv::SlamRelocCheck::Request> req,
                                std::shared_ptr<fastlio_ros2::srv::SlamRelocCheck::Response> res);

    std::string map_frame_, local_frame_, body_frame_;
    double current_time_ = 0.0;
    bool publish_map_cloud_ = false;

    ImuData imu_data_;
    LivoxData livox_data_;
    MeasureGroup meas_;

    std::shared_ptr<SharedData> shared_data_;
    std::shared_ptr<rclcpp::WallRate> local_rate_;
    std::shared_ptr<rclcpp::WallRate> loop_rate_;
    tf2_ros::TransformBroadcaster br_;

    fastlio::LioParams lio_params_;
    fastlio::LocalizerParams localizer_params_;
    std::shared_ptr<fastlio::LIOBuilder> lio_builder_;
    std::shared_ptr<fastlio::IcpLocalizer> icp_localizer_;

    LocalizerThread localizer_thread_obj_;
    std::shared_ptr<std::thread> localizer_thread_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_livox_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_body_, pub_cloud_local_, pub_map_cloud_;
    rclcpp::Service<fastlio_ros2::srv::SlamReLoc>::SharedPtr srv_reloc_;
    rclcpp::Service<fastlio_ros2::srv::MapConvert>::SharedPtr srv_map_convert_;
    rclcpp::Service<fastlio_ros2::srv::SlamHold>::SharedPtr srv_hold_;
    rclcpp::Service<fastlio_ros2::srv::SlamStart>::SharedPtr srv_start_;
    rclcpp::Service<fastlio_ros2::srv::SlamRelocCheck>::SharedPtr srv_reloc_check_;

    Eigen::Matrix3d offset_rot_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d offset_pos_ = Eigen::Vector3d::Zero();
    fastlio::PointCloudXYZI::Ptr current_cloud_body_;
};

inline void LocalizerROS::initParams()
{
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    local_frame_ = this->declare_parameter<std::string>("local_frame", "local");
    body_frame_ = this->declare_parameter<std::string>("body_frame", "body");
    imu_data_.topic = this->declare_parameter<std::string>("imu_topic", "/livox/imu");
    livox_data_.topic = this->declare_parameter<std::string>("livox_topic", "/livox/lidar");
    publish_map_cloud_ = this->declare_parameter<bool>("publish_map_cloud", false);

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

    localizer_params_.refine_resolution = this->declare_parameter<double>("localizer.refine_resolution", 0.2);
    localizer_params_.rough_resolution = this->declare_parameter<double>("localizer.rough_resolution", 0.5);
    localizer_params_.refine_iter = static_cast<double>(this->declare_parameter<int>("localizer.refine_iter", 5));
    localizer_params_.rough_iter = static_cast<double>(this->declare_parameter<int>("localizer.rough_iter", 10));
    localizer_params_.thresh = this->declare_parameter<double>("localizer.thresh", 0.15);
    localizer_params_.xy_offset = this->declare_parameter<double>("localizer.xy_offset", 2.0);
    localizer_params_.yaw_resolution = this->declare_parameter<double>("localizer.yaw_resolution", 0.5);
    localizer_params_.yaw_offset = this->declare_parameter<int>("localizer.yaw_offset", 1);
}

inline void LocalizerROS::initSubscribers()
{
    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1000);
    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
        imu_data_.topic, sensor_qos, std::bind(&ImuData::callback, &imu_data_, std::placeholders::_1));
    sub_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        livox_data_.topic, sensor_qos, std::bind(&LivoxData::callback, &livox_data_, std::placeholders::_1));
}

inline void LocalizerROS::initPublishers()
{
    pub_cloud_local_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("local_cloud", rclcpp::QoS(100).reliable());
    pub_cloud_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", rclcpp::QoS(100).reliable());
    pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("slam_odom", rclcpp::QoS(1000).reliable());
    pub_map_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_cloud", rclcpp::QoS(100).reliable());
}

inline void LocalizerROS::initServices()
{
    srv_reloc_ = this->create_service<fastlio_ros2::srv::SlamReLoc>(
        "slam_reloc", std::bind(&LocalizerROS::relocCallback, this, std::placeholders::_1, std::placeholders::_2));
    srv_map_convert_ = this->create_service<fastlio_ros2::srv::MapConvert>(
        "map_convert", std::bind(&LocalizerROS::mapConvertCallback, this, std::placeholders::_1, std::placeholders::_2));
    srv_hold_ = this->create_service<fastlio_ros2::srv::SlamHold>(
        "slam_hold", std::bind(&LocalizerROS::slamHoldCallback, this, std::placeholders::_1, std::placeholders::_2));
    srv_start_ = this->create_service<fastlio_ros2::srv::SlamStart>(
        "slam_start", std::bind(&LocalizerROS::slamStartCallback, this, std::placeholders::_1, std::placeholders::_2));
    srv_reloc_check_ = this->create_service<fastlio_ros2::srv::SlamRelocCheck>(
        "slam_reloc_check", std::bind(&LocalizerROS::slamRelocCheckCallback, this, std::placeholders::_1, std::placeholders::_2));
}

void LocalizerROS::relocCallback(const std::shared_ptr<fastlio_ros2::srv::SlamReLoc::Request> req,
                                 std::shared_ptr<fastlio_ros2::srv::SlamReLoc::Response> res)
{
    const std::string pcd_path = req->pcd_path;
    const Eigen::Vector3f translation(req->x, req->y, req->z);
    const Eigen::AngleAxisf pitch(req->pitch, Eigen::Vector3f::UnitY());
    const Eigen::AngleAxisf roll(req->roll, Eigen::Vector3f::UnitX());
    const Eigen::AngleAxisf yaw(req->yaw, Eigen::Vector3f::UnitZ());
    const Eigen::Quaternionf rotation = pitch * roll * yaw;

    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        shared_data_->reloc_pcd_path = pcd_path;
        shared_data_->reloc_init_guess.block<3, 3>(0, 0) = rotation.toRotationMatrix().cast<double>();
        shared_data_->reloc_init_guess.block<3, 1>(0, 3) = translation.cast<double>();
        shared_data_->halt_flag = false;
        shared_data_->reloc_requested = true;
        shared_data_->init_reloc_flag = true;
    }

    res->status = 1;
    res->message = "RELOCALIZE CALLED!";
}

static bool validConvertPaths(const fastlio_ros2::srv::MapConvert::Request &req)
{
    return !req.map_path.empty() && !req.save_path.empty();
}

inline void LocalizerROS::mapConvertCallback(const std::shared_ptr<fastlio_ros2::srv::MapConvert::Request> req,
                                             std::shared_ptr<fastlio_ros2::srv::MapConvert::Response> res)
{
    const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
    if (!validConvertPaths(*req) || pcl::io::loadPCDFile<pcl::PointXYZI>(req->map_path, *cloud) < 0 || cloud->empty())
    {
        res->status = 0;
        res->message = "load failed";
        return;
    }

    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setLeafSize(req->resolution, req->resolution, req->resolution);
    voxel.setInputCloud(cloud);
    voxel.filter(*cloud);

    const fastlio::PointCloudXYZI::Ptr cloud_with_norm = fastlio::IcpLocalizer::addNorm(cloud);
    pcl::PCDWriter writer;
    const bool saved = writer.writeBinaryCompressed(req->save_path, *cloud_with_norm) == 0;
    res->message = saved ? "CONVERT SUCCESS!" : "save failed";
    res->status = saved ? 1 : 0;
}

inline void LocalizerROS::slamHoldCallback(const std::shared_ptr<fastlio_ros2::srv::SlamHold::Request> req,
                                           std::shared_ptr<fastlio_ros2::srv::SlamHold::Response> res)
{
    (void)req;
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        shared_data_->reset_flag = true;
        shared_data_->halt_flag = true;
    }
    res->message = "SLAM HALT!";
    res->status = 1;
}

inline void LocalizerROS::slamStartCallback(const std::shared_ptr<fastlio_ros2::srv::SlamStart::Request> req,
                                            std::shared_ptr<fastlio_ros2::srv::SlamStart::Response> res)
{
    (void)req;
    {
        std::lock_guard<std::mutex> lock(shared_data_->mutex);
        shared_data_->halt_flag = false;
    }
    res->message = "SLAM START!";
    res->status = 1;
}

inline void LocalizerROS::slamRelocCheckCallback(const std::shared_ptr<fastlio_ros2::srv::SlamRelocCheck::Request> req,
                                                 std::shared_ptr<fastlio_ros2::srv::SlamRelocCheck::Response> res)
{
    (void)req;
    std::lock_guard<std::mutex> lock(shared_data_->mutex);
    res->status = shared_data_->reloc_success;
}

inline LocalizerROS::LocalizerROS(std::shared_ptr<SharedData> shared_data)
    : Node("localizer_node"), shared_data_(shared_data), br_(*this)
{
    initParams();
    initSubscribers();
    initPublishers();
    initServices();

    lio_builder_ = std::make_shared<fastlio::LIOBuilder>(lio_params_);
    icp_localizer_ = std::make_shared<fastlio::IcpLocalizer>(
        localizer_params_.refine_resolution,
        localizer_params_.rough_resolution,
        static_cast<int>(localizer_params_.refine_iter),
        static_cast<int>(localizer_params_.rough_iter),
        localizer_params_.thresh);
    icp_localizer_->setSearchParams(localizer_params_.xy_offset,
                                    localizer_params_.yaw_offset,
                                    localizer_params_.yaw_resolution);

    localizer_thread_obj_.setLoopRate(loop_rate_);
    localizer_thread_obj_.setSharedData(shared_data);
    localizer_thread_obj_.setLocalizer(icp_localizer_);
    localizer_thread_ = std::make_shared<std::thread>(std::ref(localizer_thread_obj_));
}

inline void LocalizerROS::run(rclcpp::executors::SingleThreadedExecutor &executor)
{
    while (rclcpp::ok() && !terminate_flag)
    {
        executor.spin_some();
        if (terminate_flag)
        {
            break;
        }

        if (!meas_.syncPackage(imu_data_, livox_data_))
        {
            local_rate_->sleep();
            continue;
        }

        bool halted = false;
        bool do_reset = false;
        {
            std::lock_guard<std::mutex> lock(shared_data_->mutex);
            halted = shared_data_->halt_flag;
            do_reset = shared_data_->reset_flag;
        }
        if (halted)
        {
            continue;
        }

        if (do_reset)
        {
            offset_rot_.setIdentity();
            offset_pos_.setZero();
            {
                std::lock_guard<std::mutex> lock(shared_data_->local_mutex);
                shared_data_->offset_rot.setIdentity();
                shared_data_->offset_pos.setZero();
            }
            {
                std::lock_guard<std::mutex> lock(shared_data_->mutex);
                shared_data_->reloc_success = false;
            }
            lio_builder_->reset();
            {
                std::lock_guard<std::mutex> lock(shared_data_->mutex);
                shared_data_->reset_flag = false;
            }
        }

        lio_builder_->mapping(meas_);
        if (lio_builder_->currentStatus() == fastlio::Status::INITIALIZE)
        {
            continue;
        }

        current_time_ = meas_.lidar_time_end;
        fastlio::state_ikfom state = lio_builder_->currentState();
        Eigen::Matrix3d rot = state.rot.toRotationMatrix();
        current_cloud_body_ = lio_builder_->cloudUndistortedBody();

        {
            std::lock_guard<std::mutex> lock(shared_data_->local_mutex);
            shared_data_->local_rot = rot;
            shared_data_->local_pos = state.pos;
            shared_data_->local_cloud = current_cloud_body_;
            offset_rot_ = shared_data_->offset_rot;
            offset_pos_ = shared_data_->offset_pos;
            shared_data_->local_ready = true;
        }

        br_.sendTransform(eigen2Transform(rot, state.pos, local_frame_, body_frame_, current_time_));
        br_.sendTransform(eigen2Transform(offset_rot_, offset_pos_, map_frame_, local_frame_, current_time_));

        if (pub_odom_->get_subscription_count() > 0)
        {
            pub_odom_->publish(eigen2Odometry(rot, state.pos, local_frame_, body_frame_, current_time_));
        }
        if (pub_cloud_body_->get_subscription_count() > 0)
        {
            pub_cloud_body_->publish(pcl2msg(current_cloud_body_, body_frame_, current_time_, this->now()));
        }
        if (pub_cloud_local_->get_subscription_count() > 0)
        {
            pub_cloud_local_->publish(pcl2msg(lio_builder_->cloudWorld(), local_frame_, current_time_, this->now()));
        }
        if (publish_map_cloud_ && pub_map_cloud_->get_subscription_count() > 0)
        {
            fastlio::PointCloudXYZI::Ptr map;
            {
                std::lock_guard<std::mutex> lock(shared_data_->mutex);
                if (icp_localizer_->isInitialized())
                {
                    map = icp_localizer_->getRoughMap();
                }
            }
            if (map)
            {
                pub_map_cloud_->publish(pcl2msg(map, map_frame_, current_time_, this->now()));
            }
        }
    }

    if (localizer_thread_ && localizer_thread_->joinable())
    {
        localizer_thread_->join();
    }
    std::cout << "LOCALIZER NODE IS DOWN!" << std::endl;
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
    auto node = std::make_shared<LocalizerROS>(shared_data);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    node->run(executor);
    rclcpp::shutdown();
    return 0;
}
