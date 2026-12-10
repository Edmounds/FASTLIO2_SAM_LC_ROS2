#include "localizer/icp_localizer.h"
#include <limits>

namespace fastlio
{
    void IcpLocalizer::init(const std::string &pcd_path, bool with_norm)
    {
        if (initialized_ && pcd_path_ == pcd_path)
        {
            return;
        }
        initialized_ = false;

        if (with_norm)
        {
            refine_map_.reset(new PointCloudXYZI());
            if (pcl::io::loadPCDFile<PointType>(pcd_path, *refine_map_) < 0 || refine_map_->empty())
            {
                return;
            }
        }
        else
        {
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
            if (pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_path, *cloud) < 0 || cloud->empty())
            {
                return;
            }
            voxel_refine_filter_.setInputCloud(cloud);
            voxel_refine_filter_.filter(*cloud);
            refine_map_ = addNorm(cloud);
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr refine_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr rough_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::copyPointCloud(*refine_map_, *refine_cloud);
        voxel_rough_filter_.setInputCloud(refine_cloud);
        voxel_rough_filter_.filter(*rough_cloud);
        rough_map_ = addNorm(rough_cloud);

        if (rough_map_->empty() || refine_map_->empty())
        {
            return;
        }

        icp_rough_.setMaximumIterations(rough_iter_);
        icp_rough_.setInputTarget(rough_map_);

        icp_refine_.setMaximumIterations(refine_iter_);
        icp_refine_.setInputTarget(refine_map_);

        pcd_path_ = pcd_path;
        initialized_ = true;
    }

    PointCloudXYZI::Ptr IcpLocalizer::addNorm(pcl::PointCloud<pcl::PointXYZI>::Ptr cloud)
    {
        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());
        pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>());
        tree->setInputCloud(cloud);

        pcl::NormalEstimation<pcl::PointXYZI, pcl::Normal> norm_est;
        norm_est.setInputCloud(cloud);
        norm_est.setSearchMethod(tree);
        norm_est.setKSearch(15);
        norm_est.compute(*normals);

        PointCloudXYZI::Ptr cloud_with_norm(new PointCloudXYZI());
        pcl::concatenateFields(*cloud, *normals, *cloud_with_norm);
        return cloud_with_norm;
    }

    [[gnu::noinline]] static bool validAlignInput(bool initialized, const pcl::PointCloud<pcl::PointXYZI>::Ptr &source, double &score)
    {
        if (!initialized || !source || source->empty())
        {
            if (initialized && source)
                score = std::numeric_limits<double>::max();
            return false;
        }
        return true;
    }

    Eigen::Matrix4d IcpLocalizer::align(pcl::PointCloud<pcl::PointXYZI>::Ptr source, Eigen::Matrix4d init_guess)
    {
        success_ = false;
        if (!validAlignInput(initialized_, source, score_))
        {
            return Eigen::Matrix4d::Zero();
        }
        Eigen::Matrix4d transformation = Eigen::Matrix4d::Zero();

        pcl::PointCloud<pcl::PointXYZI>::Ptr rough_src(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr refine_src(new pcl::PointCloud<pcl::PointXYZI>());
        voxel_rough_filter_.setInputCloud(source);
        voxel_rough_filter_.filter(*rough_src);
        voxel_refine_filter_.setInputCloud(source);
        voxel_refine_filter_.filter(*refine_src);

        PointCloudXYZI::Ptr rough_norm = addNorm(rough_src);
        PointCloudXYZI::Ptr refine_norm = addNorm(refine_src);

        PointCloudXYZI::Ptr aligned;
        aligned.reset(new PointCloudXYZI());
        icp_rough_.setInputSource(rough_norm);
        const Eigen::Matrix4f rough_guess = init_guess.cast<float>();
        icp_rough_.align(*aligned, rough_guess);
        score_ = icp_rough_.getFitnessScore();

        if (icp_rough_.hasConverged())
        {
            icp_refine_.setInputSource(refine_norm);
            const Eigen::Matrix4f refine_guess = icp_rough_.getFinalTransformation();
            icp_refine_.align(*aligned, refine_guess);
            score_ = icp_refine_.getFitnessScore();

            if (icp_refine_.hasConverged() && score_ <= thresh_)
            {
                success_ = true;
                transformation = icp_refine_.getFinalTransformation().cast<double>();
            }
        }

        return transformation;
    }


    Eigen::Matrix4d IcpLocalizer::multi_align_sync(pcl::PointCloud<pcl::PointXYZI>::Ptr source, Eigen::Matrix4d init_guess)
    {
        success_ = false;
        if (!initialized_ || !source || source->empty())
        {
            return Eigen::Matrix4d::Zero();
        }

        Eigen::Matrix3d init_rot = init_guess.block<3, 3>(0, 0);
        Eigen::Vector3d rpy = rotate2rpy(init_rot);
        double x0 = init_guess(0, 3);
        double y0 = init_guess(1, 3);
        double z0 = init_guess(2, 3);

        std::vector<Eigen::Matrix4f> guesses;
        for (int xi = -1; xi <= 1; xi++)
        {
            for (int yi = -1; yi <= 1; yi++)
            {
                for (int yaw_i = -yaw_offset_; yaw_i <= yaw_offset_; yaw_i++)
                {
                    Eigen::AngleAxisf roll_aa((float)rpy(0), Eigen::Vector3f::UnitX());
                    Eigen::AngleAxisf pitch_aa((float)rpy(1), Eigen::Vector3f::UnitY());
                    Eigen::AngleAxisf yaw_aa((float)(rpy(2) + yaw_i * yaw_resolution_), Eigen::Vector3f::UnitZ());
                    Eigen::Matrix4f g = Eigen::Matrix4f::Identity();
                    g.block<3, 3>(0, 0) = (yaw_aa * pitch_aa * roll_aa).toRotationMatrix();
                    g(0, 3) = (float)(x0 + xi * xy_offset_);
                    g(1, 3) = (float)(y0 + yi * xy_offset_);
                    g(2, 3) = (float)z0;
                    guesses.push_back(g);
                }
            }
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr rough_src(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr refine_src(new pcl::PointCloud<pcl::PointXYZI>());
        voxel_rough_filter_.setInputCloud(source);
        voxel_rough_filter_.filter(*rough_src);
        voxel_refine_filter_.setInputCloud(source);
        voxel_refine_filter_.filter(*refine_src);

        PointCloudXYZI::Ptr rough_norm = addNorm(rough_src);
        PointCloudXYZI::Ptr refine_norm = addNorm(refine_src);
        PointCloudXYZI::Ptr aligned(new PointCloudXYZI());

        bool found = false;
        double best_score = 10.0;
        Eigen::Matrix4f best_rough = Eigen::Matrix4f::Identity();

        for (const auto &g : guesses)
        {
            icp_rough_.setInputSource(rough_norm);
            icp_rough_.align(*aligned, g);
            if (!icp_rough_.hasConverged())
            {
                continue;
            }
            double s = icp_rough_.getFitnessScore();
            if (s <= 2.0 * thresh_ && s < best_score)
            {
                best_score = s;
                best_rough = icp_rough_.getFinalTransformation();
                found = true;
            }
        }

        if (!found)
        {
            return Eigen::Matrix4d::Zero();
        }

        icp_refine_.setInputSource(refine_norm);
        icp_refine_.align(*aligned, best_rough);
        score_ = icp_refine_.getFitnessScore();
        if (!icp_refine_.hasConverged() || score_ >= thresh_)
        {
            return Eigen::Matrix4d::Zero();
        }

        success_ = true;
        return icp_refine_.getFinalTransformation().cast<double>();
    }

    void IcpLocalizer::setParams(double refine_resolution, double rough_resolution, int refine_iter, int rough_iter, double thresh)
    {
        refine_iter_ = refine_iter;
        rough_iter_ = rough_iter;
        refine_resolution_ = refine_resolution;
        rough_resolution_ = rough_resolution;
        thresh_ = thresh;
        voxel_rough_filter_.setLeafSize(rough_resolution_, rough_resolution_, rough_resolution_);
        voxel_refine_filter_.setLeafSize(refine_resolution_, refine_resolution_, refine_resolution_);
    }

    void IcpLocalizer::setSearchParams(double xy_offset, int yaw_offset, double yaw_res)
    {
        yaw_offset_ = yaw_offset;
        xy_offset_ = xy_offset;
        yaw_resolution_ = yaw_res;
    }

    void IcpLocalizer::writePCDToFile(const std::string &path, bool detail)
    {
        if (!initialized_)
        {
            return;
        }

        if (detail)
        {
            pcl::io::savePCDFileBinary(path, *refine_map_);
        }
        else
        {
            pcl::io::savePCDFileBinary(path, *rough_map_);
        }
    }
}
