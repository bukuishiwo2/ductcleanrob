#include "algorithm/kinematics.hpp"

namespace algorithm {

    bool Kinematics::forward_kinematics(float q1, float q2, float q3, Point3D& out_pose) const {
        if(std::abs(q1) <= M_PI_2){
            out_pose.x = L2 * std::sin(-q1) * std::cos(q2 - rad_init);
            out_pose.y = L2 * std::cos(-q1) * std::cos(q2 - rad_init);
        }
        else{
            out_pose.x = L2 * std::sin(q1) * std::cos(q2 - rad_init);
            out_pose.y = L2 * std::cos(q1) * std::cos(q2 - rad_init);
        }
        out_pose.z = heigh_car + d1 + L2 * std::sin(q2 - rad_init);
        return true;
    }

    bool Kinematics::inverse_kinematics(float data_lidar, float q2, float& out_q1) const {
        float rad_jiajiao = q2 - rad_init;  
        float arm_length_offset = arm_length * std::cos(rad_jiajiao); 

        // 安全保护，防止 asin 出现 NaN (超出量程)
        float ratio = data_lidar / arm_length_offset;
        if (ratio > 1.0f) ratio = 1.0f;
        if (ratio < -1.0f) ratio = -1.0f;

        out_q1 = std::asin(ratio);
        return true;
    }

    bool Kinematics::inverse_kinematics_without_q2(float data_lidar, float& out_q1) const {
        float ratio = data_lidar / arm_length_no_q2;
        if (ratio > 1.0f) ratio = 1.0f;
        if (ratio < -1.0f) ratio = -1.0f;

        out_q1 = std::asin(ratio);
        return true;
    }

    float Kinematics::calculateMaxRotationAngle(float L, float w, float d) const {
        float R_denominator = std::sqrt(L * L + w * w);
        float sin_arg = d / R_denominator;
        
        if (sin_arg > 1.0f) return M_PI / 2.0f; 
        if (sin_arg < -1.0f) return -M_PI / 2.0f; 

        float term1 = std::asin(sin_arg);
        if (L == 0.0f) {
            return (w > 0) ? M_PI / 2.0f : -M_PI / 2.0f; 
        }
        float term2 = std::atan(w / L);
        return term1 - term2;
    }

    double Kinematics::normalizeAngleDifference(double diff) const {
        while (diff > 180.0) diff -= 360.0;
        while (diff <= -180.0) diff += 360.0;
        return diff;
    }

    double Kinematics::normalizeAngle_0_to_360(double diff) const {
        double result = std::fmod(diff, 360.0);
        if (result < 0.0) result += 360.0;
        return result;
    }

    float Kinematics::get_m1_limit_by_ik(float dieta_length) {
        float limit_angle = 0.0f;
        float ratio = dieta_length / arm_length_no_q2;
        if (ratio > 1.0f) ratio = 1.0f;
        if (ratio < -1.0f) ratio = -1.0f;

        limit_angle = std::asin(ratio);
        
        return std::abs(limit_angle); // 确保吐出的是一个正数的偏角幅值
    }

} // namespace algorithm