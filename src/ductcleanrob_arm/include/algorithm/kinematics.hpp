#pragma once

#include <cmath>
#include <iostream>
#include "core/system_context.hpp"

namespace algorithm {

    struct Point3D {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    struct JointAngles {
        float q1 = 0.0f;
        float q2 = 0.0f;
        float q3 = 0.0f; // 中空电机
    };

    enum class TargetFace {
        TOP,        // 扫顶部
        BOTTOM,     // 扫底部
        LEFT,       // 扫左侧
        RIGHT,      // 扫右侧
        NONE        // 不贴壁（比如归位、待机时）
    };

    struct TrackingResult {
        float m1_target_pos;
        float m2_target_pos;
        bool is_valid; // 如果雷达数据异常，返回 false
    };

    class Kinematics {
    private:
        // 机械臂固有物理参数 (完全继承自你的原版代码)
        const float L2 = 0.65f;           // 第二段长度
        const float d1 = 0.012524f;       
        const float heigh_car = 0.014f;
        const float rad_init = 0.43633230555f; // 25 / 180 * M_PI
        const float arm_length = 0.670f;       // 逆解用的臂长
        const float arm_length_no_q2 = 0.70f;  

    public:
        Kinematics() = default;

        // 1. 正运动学
        bool forward_kinematics(float q1, float q2, float q3, Point3D& out_pose) const;

        // 2. 逆运动学 (带 q2)
        bool inverse_kinematics(float data_lidar, float q2, float& out_q1) const;

        // 3. 逆运动学 (不带 q2)
        bool inverse_kinematics_without_q2(float data_lidar, float& out_q1) const;

        // 4. 计算最大旋转角度
        float calculateMaxRotationAngle(float L, float w, float d) const;

        // 5. 角度归一化辅助函数
        double normalizeAngleDifference(double diff) const;
        double normalizeAngle_0_to_360(double diff) const;

        // 传入需要伸出的横向距离 (dieta_length)
        // 返回机械臂 M1 允许偏航的最大相对角度极限 (绝对值，弧度)
        float get_m1_limit_by_ik(float dieta_length);
    };

    class WallTracker {
    private:
        // 核心机械参数 (从你原代码提取)
        static constexpr float ARM_LENGTH = 0.70f;           // 机械臂等效长度
        static constexpr float DIS_MOVEOVER_ARM = 0.50f;     // 局部避障超越距离

        // 内部封装：原版的逆运动学计算
        static bool inverse_kinematics_wihtout_q2(float data_lidar, float& q1);
    public:
        // 核心计算接口
        static TrackingResult calculate_m1_angle(
            TargetFace face, 
            const core::PerceptionData& perception, 
            float pipeline_width,
            int8_t car_move_area
        );
    };

} // namespace algorithm