#include "lio_builder/imu_processor.h"
#include <algorithm>

namespace fastlio
{
    IMUProcessor::IMUProcessor(std::shared_ptr<esekfom::esekf<state_ikfom, 12, input_ikfom>> kf)
        : rot_ext_(Eigen::Matrix3d::Identity()), pos_ext_(Eigen::Vector3d::Zero()), kf_(kf),
          mean_acc_(Eigen::Vector3d::Zero()), mean_gyro_(Eigen::Vector3d::Zero()),
          last_acc_(Eigen::Vector3d::Zero()), last_gyro_(Eigen::Vector3d::Zero()), last_lidar_time_end_(0.0),
          gyro_cov_(Eigen::Vector3d::Constant(0.1)), acc_cov_(Eigen::Vector3d::Constant(0.1)),
          gyro_bias_cov_(Eigen::Vector3d::Constant(0.0001)), acc_bias_cov_(Eigen::Vector3d::Constant(0.0001))
    {
        std::fill_n(Q_.data(), Q_.size(), 0.0);
        Q_ = process_noise_cov();
    }

    void IMUProcessor::setExtParams(Eigen::Matrix3d &rot_ext, Eigen::Vector3d &pos_ext)
    {
        rot_ext_ = rot_ext;
        pos_ext_ = pos_ext;
    }

    void IMUProcessor::setCov(Eigen::Vector3d gyro_cov, Eigen::Vector3d acc_cov, Eigen::Vector3d gyro_bias_cov, Eigen::Vector3d acc_bias_cov)
    {
        gyro_cov_ = gyro_cov;
        acc_cov_ = acc_cov;
        gyro_bias_cov_ = gyro_bias_cov;
        acc_bias_cov_ = acc_bias_cov;
    }

    void IMUProcessor::setCov(double gyro_cov, double acc_cov, double gyro_bias_cov, double acc_bias_cov)
    {
        gyro_cov_ = Eigen::Vector3d(gyro_cov, gyro_cov, gyro_cov);
        acc_cov_ = Eigen::Vector3d(acc_cov, acc_cov, acc_cov);
        gyro_bias_cov_ = Eigen::Vector3d(gyro_bias_cov, gyro_bias_cov, gyro_bias_cov);
        acc_bias_cov_ = Eigen::Vector3d(acc_bias_cov, acc_bias_cov, acc_bias_cov);
    }

    void IMUProcessor::reset()
    {
        init_count_ = 0;
        init_flag_ = false;
        mean_acc_.setZero();
        mean_gyro_.setZero();
    }

    void IMUProcessor::init(const MeasureGroup &meas)
    {
        if (meas.imus.empty())
        {
            return;
        }

        for (const auto &imu : meas.imus)
        {
            init_count_++;
            double n = (double)init_count_;
            mean_acc_ += (imu.acc - mean_acc_) / n;
            mean_gyro_ += (imu.gyro - mean_gyro_) / n;
        }

        // 采样数不足则继续累积，不初始化滤波器
        if (init_count_ < max_init_count_)
        {
            last_imu_ = meas.imus.back();
            return;
        }

        state_ikfom init_state = kf_->get_x();

        if (align_gravity_)
        {
            init_state.rot = Eigen::Quaterniond::FromTwoVectors((-mean_acc_).normalized(), Eigen::Vector3d(0.0, 0.0, -1.0));
            init_state.grav = S2(Eigen::Vector3d(0, 0, -9.809));
        }
        else
        {
            init_state.grav = S2(-mean_acc_ / mean_acc_.norm() * 9.809);
        }

        init_state.bg = mean_gyro_;
        init_state.offset_T_L_I = pos_ext_;
        init_state.offset_R_L_I = SO3(rot_ext_);
        kf_->change_x(init_state);

        esekfom::esekf<state_ikfom, 12, input_ikfom>::cov init_P = kf_->get_P();
        init_P.setIdentity();
        // P 尺寸 = state_ikfom::DOF = 23，索引 0..22（由 imu_processor.cpp.o 反编译确认）：
        //   6..8   offset_R_L_I = 1e-5
        //   9..11  offset_T_L_I = 1e-5
        //   15..17 bg           = 1e-4
        //   18..20 ba           = 1e-3
        //   21..22 grav         = 1e-5
        for (int i = 6; i <= 11; i++) init_P(i, i) = 1e-05;
        for (int i = 15; i <= 17; i++) init_P(i, i) = 1e-04;
        for (int i = 18; i <= 20; i++) init_P(i, i) = 1e-03;
        init_P(21, 21) = 1e-05;
        init_P(22, 22) = 1e-05;
        kf_->change_P(init_P);

        last_imu_ = meas.imus.back();
        last_acc_ = last_imu_.acc;
        last_gyro_ = last_imu_.gyro;


        init_flag_ = true;
    }

    void IMUProcessor::undistortPointcloud(const MeasureGroup &meas, PointCloudXYZI::Ptr &out)
    {
        std::deque<IMU> v_imu(meas.imus.begin(), meas.imus.end());
        v_imu.push_front(last_imu_);

        const double imu_beg_time = v_imu.front().timestamp;
        const double imu_end_time = v_imu.back().timestamp;

        double pcl_beg_time = meas.lidar_time_begin;
        double pcl_end_time = meas.lidar_time_end;

        // 原版实测（反汇编 0x3a74..0x3adf）：
        //   3abd: movups %xmm0,(%rdi)       → out 整体赋值 shared_ptr（浅拷贝）
        //   3ac8: lock subl $0x1,0x8(%rsi)  → 释放旧引用
        //   而非 `*out = *meas.lidar`（深拷贝）——深拷贝会解引用空的 out 导致崩溃
        out = meas.lidar;
        std::sort(out->points.begin(), out->points.end(),
                  [](PointType &a, PointType &b)
                  { return a.curvature < b.curvature; });

        state_ikfom imu_state = kf_->get_x();
        imu_poses_.clear();
        imu_poses_.emplace_back(0.0, last_acc_, last_gyro_, imu_state.vel, imu_state.pos, imu_state.rot.toRotationMatrix());

        Eigen::Vector3d angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
        Eigen::Matrix3d R_imu;

        double dt = 0.0;
        input_ikfom in;

        for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++)
        {
            auto &&head = *(it_imu);
            auto &&tail = *(it_imu + 1);

            if (tail.timestamp < last_lidar_time_end_)
            {
                continue;
            }

            angvel_avr << 0.5 * (head.gyro.x() + tail.gyro.x()),
                0.5 * (head.gyro.y() + tail.gyro.y()),
                0.5 * (head.gyro.z() + tail.gyro.z());
            acc_avr << 0.5 * (head.acc.x() + tail.acc.x()),
                0.5 * (head.acc.y() + tail.acc.y()),
                0.5 * (head.acc.z() + tail.acc.z());

            acc_avr = acc_avr * 9.81 / mean_acc_.norm();

            // dt 必须夹到上一帧结束时刻之后，避免时间重叠
            double head_ts = head.timestamp;
            if (head_ts < last_lidar_time_end_)
            {
                head_ts = last_lidar_time_end_;
            }
            dt = tail.timestamp - head_ts;

            in.acc = acc_avr;
            in.gyro = angvel_avr;

            // 每次预测前重建过程噪声（与原版一致的 4 组对角块）
            Q_.setZero();
            for (int k = 0; k < 3; k++)
            {
                Q_(k, k) = gyro_cov_[k];
                Q_(3 + k, 3 + k) = acc_cov_[k];
                Q_(6 + k, 6 + k) = gyro_bias_cov_[k];
                Q_(9 + k, 9 + k) = acc_bias_cov_[k];
            }

            kf_->predict(dt, Q_, in);

            imu_state = kf_->get_x();
            last_gyro_ = angvel_avr - imu_state.bg;
            last_acc_ = imu_state.rot * (acc_avr - imu_state.ba);
            for (int i = 0; i < 3; i++)
            {
                last_acc_[i] += imu_state.grav[i];
            }

            double offs_t = tail.timestamp - pcl_beg_time;
            imu_poses_.emplace_back(offs_t, last_acc_, last_gyro_, imu_state.vel, imu_state.pos, imu_state.rot.toRotationMatrix());
        }

        dt = pcl_end_time - imu_end_time;
        kf_->predict(dt, Q_, in);

        imu_state = kf_->get_x();
        if (!meas.imus.empty())
        {
            last_imu_ = meas.imus.back();
        }
        last_lidar_time_end_ = pcl_end_time;

        if (out->points.empty() || imu_poses_.size() < 2)
        {
            return;
        }

        auto it_pcl = out->points.end() - 1;
        for (auto it_kp = imu_poses_.end() - 1; it_kp != imu_poses_.begin(); it_kp--)
        {
            auto head = it_kp - 1;
            auto tail = it_kp;

            R_imu << head->rot;
            vel_imu << head->vel;
            pos_imu << head->pos;
            acc_imu << tail->acc;
            angvel_avr << tail->gyro;

            for (; it_pcl->curvature / double(1000) > head->offset; it_pcl--)
            {
                dt = it_pcl->curvature / double(1000) - head->offset;

                Eigen::Matrix3d R_i(R_imu * Exp(angvel_avr, dt));

                Eigen::Vector3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
                Eigen::Vector3d T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - imu_state.pos);
                Eigen::Vector3d P_compensate = imu_state.offset_R_L_I.conjugate() * (imu_state.rot.conjugate() * (R_i * (imu_state.offset_R_L_I * P_i + imu_state.offset_T_L_I) + T_ei) - imu_state.offset_T_L_I);

                it_pcl->x = P_compensate(0);
                it_pcl->y = P_compensate(1);
                it_pcl->z = P_compensate(2);

                if (it_pcl == out->points.begin())
                {
                    break;
                }
            }
        }
    }

    bool IMUProcessor::operator()(const MeasureGroup &meas, PointCloudXYZI::Ptr &out)
    {
        if (!init_flag_)
        {
            init(meas);
            return false;
        }

        undistortPointcloud(meas, out);
        return true;
    }
}
