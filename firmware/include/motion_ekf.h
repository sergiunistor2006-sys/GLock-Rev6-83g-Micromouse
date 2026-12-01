#pragma once
/**
 * G-LOCK TEAM — MAZE REV 6: 4 kHz SENSOR-FUSED POSE ESTIMATOR (ENCODERS + ICM-42688-P + IR EDGE + DUAL ToF)
 *
 * - Propagates (x_mm, y_mm, theta_rad, v_mms) at 4 kHz using Pololu #3081 encoders (0.41888 mm/tick)
 *   fused with ICM-42688-P Z-gyro yaw rate (placed at exact axle center (0, -15.0) -> 0 centripetal bias!).
 * - Snaps longitudinal coordinate on 4 kHz IR falling-edge wall post detections (eliminating tire slip drift!).
 * - Aligns heading & front wall distance using dual front Pololu #3692 VL53L4CD sensors (21.0 mm baseline!).
 */
#include "board_pins.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rev6 {

struct Pose2D {
    float x_mm       = 0.0f;
    float y_mm       = 0.0f;
    float theta_rad  = 0.0f;   // 0 = +Y (North), +pi/2 = -X (West), -pi/2 = +X (East)
    float v_mms      = 0.0f;
    float omega_rads = 0.0f;
};

class MotionEstimator4kHz {
public:
    static float wrap_pi(float a) {
        while (a >  3.14159265f) a -= 6.28318530f;
        while (a < -3.14159265f) a += 6.28318530f;
        return a;
    }

    void reset(float x0_mm = 0.0f, float y0_mm = 0.0f, float theta0_rad = 0.0f) {
        pose_ = {x0_mm, y0_mm, theta0_rad, 0.0f, 0.0f};
    }

    const Pose2D& update_4khz(int32_t d_ticks_l, int32_t d_ticks_r, float gyro_z_rads) {
        const float dl_mm = static_cast<float>(d_ticks_l) * MM_PER_ENCODER_TICK;
        const float dr_mm = static_cast<float>(d_ticks_r) * MM_PER_ENCODER_TICK;
        const float ds_mm = 0.5f * (dl_mm + dr_mm);
        const float dtheta_enc = (dr_mm - dl_mm) / WHEEL_TRACK_MM;
        const float dtheta_gyr = gyro_z_rads * CONTROL_DT_S;

        const float dtheta = 0.96f * dtheta_gyr + 0.04f * dtheta_enc;
        const float mid_th = pose_.theta_rad + 0.5f * dtheta;

        pose_.x_mm      -= ds_mm * std::sin(mid_th);
        pose_.y_mm      += ds_mm * std::cos(mid_th);
        pose_.theta_rad  = wrap_pi(pose_.theta_rad + dtheta);
        pose_.v_mms      = 0.80f * pose_.v_mms + 0.20f * (ds_mm * static_cast<float>(CONTROL_LOOP_HZ));
        pose_.omega_rads = gyro_z_rads;
        return pose_;
    }

    bool fuse_front_dual_tof(uint16_t tof_0l_mm, uint16_t tof_0r_mm,
                             float& out_front_dist_mm, float& out_wall_yaw_err_rad) {
        constexpr float BASELINE_MM = 21.00f;
        if (tof_0l_mm < 20U || tof_0l_mm > 260U || tof_0r_mm < 20U || tof_0r_mm > 260U) {
            return false;
        }
        const float diff = static_cast<float>(static_cast<int32_t>(tof_0r_mm) - static_cast<int32_t>(tof_0l_mm));
        if (std::fabs(diff) > 18.0f) {
            return false;
        }
        out_front_dist_mm    = 0.5f * static_cast<float>(tof_0l_mm + tof_0r_mm);
        out_wall_yaw_err_rad = std::atan2(diff, BASELINE_MM);
        return true;
    }

    void snap_longitudinal_on_post_edge(float cell_size_mm, float post_offset_in_cell_mm) {
        const float th = pose_.theta_rad;
        if (std::fabs(th) < 0.26f || std::fabs(std::fabs(th) - 3.14159265f) < 0.26f) {
            const float cell_idx = std::floor(pose_.y_mm / cell_size_mm);
            const float snapped  = cell_idx * cell_size_mm + post_offset_in_cell_mm;
            if (std::fabs(snapped - pose_.y_mm) < 35.0f) {
                pose_.y_mm = 0.35f * pose_.y_mm + 0.65f * snapped;
            }
        } else if (std::fabs(std::fabs(th) - 1.5707963f) < 0.26f) {
            const float cell_idx = std::floor(pose_.x_mm / cell_size_mm);
            const float snapped  = cell_idx * cell_size_mm + post_offset_in_cell_mm;
            if (std::fabs(snapped - pose_.x_mm) < 35.0f) {
                pose_.x_mm = 0.35f * pose_.x_mm + 0.65f * snapped;
            }
        }
    }

    const Pose2D& pose() const { return pose_; }

private:
    Pose2D pose_{};
};

} // namespace rev6
