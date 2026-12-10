#include <cstdio>
#include "lio_builder/lio_builder.h"

namespace fastlio
{
    [[gnu::noinline]] static void growMeasurementBuffers(
        size_t point_count, PointCloudXYZI &world, PointCloudXYZI &normals,
        PointCloudXYZI &selected, PointCloudXYZI &selected_normals,
        std::vector<PointVector> &nearest, std::vector<bool> &selected_flags)
    {
        if (point_count > world.points.size())
        {
            world.points.resize(point_count);
            world.width = point_count;
            normals.points.resize(point_count);
            selected.points.resize(point_count);
            selected_normals.points.resize(point_count);
            nearest.resize(point_count);
            selected_flags.resize(point_count, false);
        }
    }

    LIOBuilder::LIOBuilder(LioParams &params)
        : params_(params)
    {
        status = Status::INITIALIZE;

        kf_ = std::make_shared<esekfom::esekf<state_ikfom, 12, input_ikfom>>();
        ikdtree_ = std::make_shared<KD_TREE<PointType>>();

        imu_processor_ = std::make_shared<IMUProcessor>(kf_);

        Eigen::Matrix3d rot_ext = Eigen::Matrix3d::Identity();
        Eigen::Vector3d pos_ext = Eigen::Vector3d::Zero();
        if (params_.imu_ext_rot.size() == 9)
        {
            rot_ext << params_.imu_ext_rot[0], params_.imu_ext_rot[1], params_.imu_ext_rot[2],
                params_.imu_ext_rot[3], params_.imu_ext_rot[4], params_.imu_ext_rot[5],
                params_.imu_ext_rot[6], params_.imu_ext_rot[7], params_.imu_ext_rot[8];
        }
        else if (params_.imu_ext_rot.size() == 3)
        {
            Eigen::Vector3d rpy(params_.imu_ext_rot[0], params_.imu_ext_rot[1], params_.imu_ext_rot[2]);
            rot_ext = Eigen::AngleAxisd(rpy(2), Eigen::Vector3d::UnitZ()) *
                      Eigen::AngleAxisd(rpy(1), Eigen::Vector3d::UnitY()) *
                      Eigen::AngleAxisd(rpy(0), Eigen::Vector3d::UnitX()) *
                      rot_ext;
        }
        if (params_.imu_ext_pos.size() == 3)
        {
            pos_ext << params_.imu_ext_pos[0], params_.imu_ext_pos[1], params_.imu_ext_pos[2];
        }
        imu_processor_->setCov(params_.imu_gyro_cov, params_.imu_acc_cov, params_.imu_gyro_bias_cov, params_.imu_acc_bias_cov);
        imu_processor_->setExtParams(rot_ext, pos_ext);
        imu_processor_->setAlignGravity(params_.align_gravity);

        down_size_filter_.setLeafSize(params_.resolution, params_.resolution, params_.resolution);

        local_map_.cube_len = params_.cube_len;
        local_map_.det_range = params_.det_range;
        local_map_.move_thresh = params_.move_thresh;
        local_map_.is_initialed = false;

        extrinsic_est_en_ = params_.extrinsic_est_en;

        double limit[23];
        for (int i = 0; i < 23; i++)
        {
            limit[i] = 0.001;
        }
        kf_->init_dyn_share(get_f, df_dx, df_dw,
                            [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
                            { sharedUpdateFunc(s, ekfom_data); },
                            params_.esikf_max_iteration, limit);

        ikdtree_->set_downsample_param(params_.resolution);

        cloud_undistorted_lidar_.reset(new PointCloudXYZI());
        cloud_down_lidar_.reset(new PointCloudXYZI());
        cloud_down_world_.reset(new PointCloudXYZI(NUM_MAX_POINTS, 1));
        norm_vec_.reset(new PointCloudXYZI(NUM_MAX_POINTS, 1));
        effect_cloud_lidar_.reset(new PointCloudXYZI(NUM_MAX_POINTS, 1));
        effect_norm_vec_.reset(new PointCloudXYZI(NUM_MAX_POINTS, 1));
        nearest_points_.resize(NUM_MAX_POINTS);
        point_selected_flag_.resize(NUM_MAX_POINTS, false);
    }

    void LIOBuilder::reset()
    {
        status = Status::INITIALIZE;
        imu_processor_->reset();
        state_ikfom state = kf_->get_x();
        state.rot.setIdentity();
        state.pos.setZero();
        state.vel.setZero();
        state.offset_R_L_I.setIdentity();
        state.offset_T_L_I.setZero();
        state.ba.setZero();
        state.bg.setZero();
        kf_->change_x(state);
        ikdtree_.reset(new KD_TREE<PointType>());
        local_map_.is_initialed = false;
    }

    void LIOBuilder::mapping(const MeasureGroup &meas)
    {
        if (!imu_processor_->operator()(meas, cloud_undistorted_lidar_))
        {
            return;
        }

        down_size_filter_.setInputCloud(cloud_undistorted_lidar_);
        down_size_filter_.filter(*cloud_down_lidar_);

        if (status == Status::INITIALIZE)
        {
            ikdtree_->Build(transformToWorld(cloud_down_lidar_)->points);
            status = Status::MAPPING;
            return;
        }

        trimMap();

        growMeasurementBuffers(cloud_down_lidar_.get()->points.size(), *cloud_down_world_.get(), *norm_vec_.get(),
                               *effect_cloud_lidar_.get(), *effect_norm_vec_.get(),
                               nearest_points_, point_selected_flag_);

        double solve_time = 0.0;
        kf_->update_iterated_dyn_share_modified(0.001, solve_time);

        increaseMap();
    }

    PointCloudXYZI::Ptr LIOBuilder::transformToWorld(const PointCloudXYZI::Ptr cloud)
    {
        PointCloudXYZI::Ptr cloud_world(new PointCloudXYZI());
        const state_ikfom &state = kf_->get_x();
        const Eigen::Matrix3d rotation = state.rot.toRotationMatrix();
        const Eigen::Matrix3d rotation_ext = state.offset_R_L_I.toRotationMatrix();
        const Eigen::Vector3d translation = state.pos;
        const Eigen::Vector3d translation_ext = state.offset_T_L_I;
        cloud_world->points.reserve(cloud->points.size());
        for (const PointType &point : cloud->points)
        {
            const Eigen::Vector3d body = rotation_ext * Eigen::Vector3d(point.x, point.y, point.z) + translation_ext;
            const Eigen::Vector3d position = rotation * body + translation;
            PointType world_point;
            world_point.x = position.x();
            world_point.y = position.y();
            world_point.z = position.z();
            world_point.intensity = point.intensity;
            cloud_world->points.push_back(world_point);
        }
        cloud_world->width = static_cast<uint32_t>(cloud_world->points.size());
        cloud_world->height = 1;
        cloud_world->is_dense = true;
        return cloud_world;
    }

    PointCloudXYZI::Ptr LIOBuilder::cloudUndistortedBody()
    {
        PointCloudXYZI::Ptr cloud_body(new PointCloudXYZI());
        const state_ikfom &state = kf_->get_x();
        const Eigen::Matrix3d rotation = state.offset_R_L_I.toRotationMatrix();
        const Eigen::Vector3d translation = state.offset_T_L_I;
        cloud_body->points.reserve(cloud_undistorted_lidar_->points.size());
        for (const PointType &point : cloud_undistorted_lidar_->points)
        {
            const Eigen::Vector3d position = rotation * Eigen::Vector3d(point.x, point.y, point.z) + translation;
            PointType body_point;
            body_point.x = position.x();
            body_point.y = position.y();
            body_point.z = position.z();
            body_point.intensity = point.intensity;
            cloud_body->points.push_back(body_point);
        }
        cloud_body->width = static_cast<uint32_t>(cloud_body->points.size());
        cloud_body->height = 1;
        cloud_body->is_dense = true;
        return cloud_body;
    }

    PointCloudXYZI::Ptr LIOBuilder::cloudDownBody()
    {
        PointCloudXYZI::Ptr cloud_body(new PointCloudXYZI());
        const state_ikfom &state = kf_->get_x();
        const Eigen::Matrix3d rotation = state.offset_R_L_I.toRotationMatrix();
        const Eigen::Vector3d translation = state.offset_T_L_I;
        cloud_body->points.reserve(cloud_down_lidar_->points.size());
        for (const PointType &point : cloud_down_lidar_->points)
        {
            const Eigen::Vector3d position = rotation * Eigen::Vector3d(point.x, point.y, point.z) + translation;
            PointType body_point;
            body_point.x = position.x();
            body_point.y = position.y();
            body_point.z = position.z();
            body_point.intensity = point.intensity;
            cloud_body->points.push_back(body_point);
        }
        cloud_body->width = static_cast<uint32_t>(cloud_body->points.size());
        cloud_body->height = 1;
        cloud_body->is_dense = true;
        return cloud_body;
    }

    void LIOBuilder::increaseMap()
    {
        if (status == Status::INITIALIZE)
        {
            return;
        }
        if (cloud_down_lidar_->points.empty())
        {
            return;
        }

        int feats_down_size = cloud_down_lidar_->points.size();
        PointVector points_to_add;
        PointVector points_no_need_downsample;
        points_to_add.reserve(feats_down_size);
        points_no_need_downsample.reserve(feats_down_size);

        state_ikfom state = kf_->get_x();
        Eigen::Matrix3d rot = state.rot.toRotationMatrix();
        Eigen::Matrix3d rot_ext = state.offset_R_L_I.toRotationMatrix();
        Eigen::Vector3d pos_ext = state.offset_T_L_I;

        for (int i = 0; i < feats_down_size; i++)
        {
            const PointType &p_lidar = cloud_down_lidar_->points[i];
            Eigen::Vector3d pl(p_lidar.x, p_lidar.y, p_lidar.z);
            Eigen::Vector3d pw = rot * (rot_ext * pl + pos_ext) + state.pos;

            PointType &p_world = cloud_down_world_->points[i];
            p_world.x = pw(0);
            p_world.y = pw(1);
            p_world.z = pw(2);
            p_world.intensity = p_lidar.intensity;

            PointVector &points_near = nearest_points_[i];
            if (!points_near.empty())
            {
                bool need_add = true;
                PointType mid_point;
                mid_point.x = floor(p_world.x / params_.resolution) * params_.resolution + 0.5 * params_.resolution;
                mid_point.y = floor(p_world.y / params_.resolution) * params_.resolution + 0.5 * params_.resolution;
                mid_point.z = floor(p_world.z / params_.resolution) * params_.resolution + 0.5 * params_.resolution;

                if (fabs(points_near[0].x - mid_point.x) > 0.5 * params_.resolution &&
                    fabs(points_near[0].y - mid_point.y) > 0.5 * params_.resolution &&
                    fabs(points_near[0].z - mid_point.z) > 0.5 * params_.resolution)
                {
                    points_no_need_downsample.push_back(p_world);
                    continue;
                }

                float dist = sq_dist(p_world, mid_point);
                for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i++)
                {
                    if (points_near.size() < NUM_MATCH_POINTS)
                    {
                        break;
                    }
                    if (sq_dist(points_near[readd_i], mid_point) < dist)
                    {
                        need_add = false;
                        break;
                    }
                }
                if (need_add)
                {
                    points_to_add.push_back(p_world);
                }
            }
            else
            {
                points_to_add.push_back(p_world);
            }
        }

        ikdtree_->Add_Points(points_to_add, true);
        ikdtree_->Add_Points(points_no_need_downsample, false);
    }

    void LIOBuilder::trimMap()
    {
        local_map_.cub_to_rm.clear();

        state_ikfom state = kf_->get_x();
        Eigen::Vector3d pos = state.rot.toRotationMatrix() * state.offset_T_L_I + state.pos;

        const double cube_len = local_map_.cube_len;
        const double det_range = local_map_.det_range;
        const double move_thresh = local_map_.move_thresh;

        if (!local_map_.is_initialed)
        {
            local_map_.is_initialed = true;
            double half = cube_len * 0.5;
            for (int i = 0; i < 3; i++)
            {
                local_map_.local_map_corner.vertex_max[i] = pos(i) + half;
                local_map_.local_map_corner.vertex_min[i] = pos(i) - half;
            }
            return;
        }

        const double thresh = move_thresh * det_range;
        float dist_to_map_edge[3][2];
        bool need_move = false;
        for (int i = 0; i < 3; i++)
        {
            dist_to_map_edge[i][0] = fabs(pos(i) - local_map_.local_map_corner.vertex_min[i]);
            dist_to_map_edge[i][1] = fabs(pos(i) - local_map_.local_map_corner.vertex_max[i]);
            if (dist_to_map_edge[i][0] <= thresh || dist_to_map_edge[i][1] <= thresh)
            {
                need_move = true;
            }
        }
        if (!need_move)
        {
            return;
        }

        const double cube_max = (cube_len - det_range * (move_thresh * 2.0)) * 0.5 * 0.9;
        double shrink = std::max((move_thresh - 1.0) * det_range, cube_max);
        const float shrink_f = (float)shrink;

        BoxPointType new_corner = local_map_.local_map_corner;
        for (int i = 0; i < 3; i++)
        {
            BoxPointType tmp = local_map_.local_map_corner;
            if (dist_to_map_edge[i][0] <= thresh)
            {
                new_corner.vertex_max[i] -= shrink_f;
                new_corner.vertex_min[i] -= shrink_f;
                tmp.vertex_min[i] = local_map_.local_map_corner.vertex_max[i] - shrink_f;
                local_map_.cub_to_rm.push_back(tmp);
            }
            else if (dist_to_map_edge[i][1] <= thresh)
            {
                new_corner.vertex_max[i] += shrink_f;
                new_corner.vertex_min[i] += shrink_f;
                tmp.vertex_max[i] = local_map_.local_map_corner.vertex_min[i] + shrink_f;
                local_map_.cub_to_rm.push_back(tmp);
            }
        }
        local_map_.local_map_corner = new_corner;

        PointVector points_history;
        ikdtree_->acquire_removed_points(points_history);
        if (!local_map_.cub_to_rm.empty())
        {
            ikdtree_->Delete_Point_Boxes(local_map_.cub_to_rm);
        }
    }

    void LIOBuilder::sharedUpdateFunc(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
    {
        int feats_down_size = cloud_down_lidar_->points.size();

        /*** closest surface search and residual computation ***/
        omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
        for (int i = 0; i < feats_down_size; i++)
        {
            PointType &point_body = cloud_down_lidar_->points[i];
            PointType &point_world = cloud_down_world_->points[i];

            /* transform to world frame */
            Eigen::Vector3d p_body(point_body.x, point_body.y, point_body.z);
            Eigen::Vector3d p_global(s.rot * (s.offset_R_L_I * p_body + s.offset_T_L_I) + s.pos);
            point_world.x = p_global(0);
            point_world.y = p_global(1);
            point_world.z = p_global(2);
            point_world.intensity = point_body.intensity;

            vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

            auto &points_near = nearest_points_[i];

            if (ekfom_data.converge)
            {
                /** Find the closest surfaces in the map **/
                ikdtree_->Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
                point_selected_flag_[i] = points_near.size() < NUM_MATCH_POINTS ? false
                                           : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false
                                                                                       : true;
            }

            if (!point_selected_flag_[i])
            {
                continue;
            }

            point_selected_flag_[i] = false;
            Eigen::Vector4d pabcd;
            if (esti_plane(pabcd, points_near, 0.1))
            {
                float pd2 = pabcd(0) * p_global(0) + pabcd(1) * p_global(1) +
                            pabcd(2) * p_global(2) + pabcd(3);
                float sc = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

                if (sc > 0.9)
                {
                    point_selected_flag_[i] = true;
                    norm_vec_->points[i].x = pabcd(0);
                    norm_vec_->points[i].y = pabcd(1);
                    norm_vec_->points[i].z = pabcd(2);
                    norm_vec_->points[i].intensity = pd2;
                }
            }
        }

        int effect_feat_num = 0;
        for (int i = 0; i < feats_down_size; i++)
        {
            if (point_selected_flag_[i])
            {
                effect_cloud_lidar_->points[effect_feat_num] = cloud_down_lidar_->points[i];
                effect_norm_vec_->points[effect_feat_num] = norm_vec_->points[i];
                effect_feat_num++;
            }
        }

        if (effect_feat_num < 1)
        {
            ekfom_data.valid = false;
            RCLCPP_INFO(rclcpp::get_logger("fastlio_ros2"), "NO Effective Points!");
            return;
        }

        /*** Computation of Measurement Jacobian matrix H and measurement vector ***/
        ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_feat_num, 12);
        ekfom_data.h.resize(effect_feat_num);

        for (int i = 0; i < effect_feat_num; i++)
        {
            const PointType &laser_p = effect_cloud_lidar_->points[i];
            Eigen::Vector3d point_this_be(laser_p.x, laser_p.y, laser_p.z);
            Eigen::Matrix3d point_be_crossmat;
            point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
            Eigen::Vector3d point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
            Eigen::Matrix3d point_crossmat;
            point_crossmat << SKEW_SYM_MATRX(point_this);

            /*** get the normal vector of closest surface ***/
            const PointType &norm_p = effect_norm_vec_->points[i];
            Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);

            /*** calculate the Measurement Jacobian matrix H ***/
            Eigen::Vector3d C(s.rot.toRotationMatrix().transpose() * -norm_vec);
            Eigen::Vector3d A(-(point_crossmat * C));
            ekfom_data.h_x.block<1, 3>(i, 0) = norm_vec.transpose();
            ekfom_data.h_x.block<1, 3>(i, 3) = A.transpose();
            if (extrinsic_est_en_)
            {
                Eigen::Vector3d B(-(point_be_crossmat * (s.offset_R_L_I.toRotationMatrix().transpose() * C)));
                ekfom_data.h_x.block<1, 3>(i, 6) = B.transpose();
                ekfom_data.h_x.block<1, 3>(i, 9) = (s.rot.toRotationMatrix().transpose() * norm_vec).transpose();
            }

            /*** Measurement: distance to the closest surface ***/
            ekfom_data.h(i) = -norm_p.intensity;
        }
    }
}
