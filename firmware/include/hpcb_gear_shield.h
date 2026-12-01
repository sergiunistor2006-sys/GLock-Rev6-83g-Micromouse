#pragma once
/**
 * G-LOCK TEAM — MAZE REV 6: POLOLU #4787 (15:1 HPCB 6V) BRASS-GEARBOX 3-LAYER SHIELD
 *
 * Layer 1 (Hardware): DRV8874 R_IPROPI = 4.02 kOhm (C17663) -> I_TRIP = 1.804 A cycle-by-cycle chop!
 * Layer 2 (Voltage):  Battery-compensated PWM clamp caps motor RMS voltage <= 7.50 V (Speed) / 6.50 V (Explore)
 *                     even on a fresh 8.70 V 2S LiHV pack!
 * Layer 3 (Thermal/Stall): 4 kHz I^2*t accumulator + encoder-vs-current stall detector -> instant safe stop!
 */
#include "board_pins.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rev6 {

struct ShieldOutput {
    float   duty_l       = 0.0f;   // [-1.0 .. +1.0] TIM1_CH1/CH2
    float   duty_r       = 0.0f;   // [-1.0 .. +1.0] TIM8_CH3/CH4
    int16_t v_eff_l_mv   = 0;
    int16_t v_eff_r_mv   = 0;
    bool    overload_trip = false;
};

class HpcbGearShield {
public:
    void reset() {
        i2t_l_       = 0.0f;
        i2t_r_       = 0.0f;
        stall_ticks_ = 0U;
        tripped_     = false;
    }

    ShieldOutput update_4khz(float v_req_l, float v_req_r,
                             float vbat_v,
                             float i_meas_l_a, float i_meas_r_a,
                             float wheel_speed_l_mms, float wheel_speed_r_mms,
                             bool speed_run_mode) {
        ShieldOutput out{};
        if (tripped_ || vbat_v < VBAT_LOW_CUTOFF_V) {
            tripped_ = true;
            out.overload_trip = true;
            return out;
        }

        const float v_cap = speed_run_mode ? 7.50f : 6.50f;
        const float v_l   = std::clamp(v_req_l, -v_cap, v_cap);
        const float v_r   = std::clamp(v_req_r, -v_cap, v_cap);

        // Integrate I^2*t above continuous 0.85 A rating (time constant ~0.35 s)
        constexpr float I_CONT_A   = 0.85f;
        constexpr float I2T_LIMIT  = 0.55f; // A^2 * s
        const float dl = (i_meas_l_a * i_meas_l_a - I_CONT_A * I_CONT_A) * CONTROL_DT_S;
        const float dr = (i_meas_r_a * i_meas_r_a - I_CONT_A * I_CONT_A) * CONTROL_DT_S;
        i2t_l_ = std::max(0.0f, i2t_l_ + dl);
        i2t_r_ = std::max(0.0f, i2t_r_ + dr);

        // Locked-rotor wall-crash detection: high current (>1.45 A) with near-zero wheel motion (<25 mm/s) for >35 ms
        const bool locked_l = (i_meas_l_a > 1.45f) && (std::fabs(wheel_speed_l_mms) < 25.0f);
        const bool locked_r = (i_meas_r_a > 1.45f) && (std::fabs(wheel_speed_r_mms) < 25.0f);
        if (locked_l || locked_r) {
            ++stall_ticks_;
        } else if (stall_ticks_ > 0U) {
            --stall_ticks_;
        }

        if (i2t_l_ > I2T_LIMIT || i2t_r_ > I2T_LIMIT || stall_ticks_ >= 140U) { // 140 ticks @ 4kHz = 35 ms!
            tripped_ = true;
            out.overload_trip = true;
            return out;
        }

        const float inv_vbat = 1.0f / std::max(vbat_v, 6.0f);
        out.duty_l     = std::clamp(v_l * inv_vbat, -1.0f, 1.0f);
        out.duty_r     = std::clamp(v_r * inv_vbat, -1.0f, 1.0f);
        out.v_eff_l_mv = static_cast<int16_t>(std::lround(out.duty_l * vbat_v * 1000.0f));
        out.v_eff_r_mv = static_cast<int16_t>(std::lround(out.duty_r * vbat_v * 1000.0f));
        return out;
    }

    bool is_tripped() const { return tripped_; }

private:
    float    i2t_l_       = 0.0f;
    float    i2t_r_       = 0.0f;
    uint16_t stall_ticks_ = 0U;
    bool     tripped_     = false;
};

} // namespace rev6
