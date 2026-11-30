#pragma once
/**
 * ECHIPA 6 — MAZE REV 6: SYNCHRONIZED 4 kHz PULSED ON-OFF ANALOG IR DRIVER
 *
 * Eliminates stadium spotlight / daylight drift completely:
 *   For each channel i in {90L, 45L, 45R, 90R} sequentially across 4x 62.5us slots (250us = 4 kHz):
 *     1. Sample ADC with IR LED OFF -> raw_ambient_lsb
 *     2. Turn ON 2N7002 gate (PA8/PA9/PA10/PB3) -> 77.5 mA pulse from 5.11V buck (0 mA load on 3.3V LDO!)
 *     3. Wait 35 us for PT204-6B + 2.2kOhm collector settling
 *     4. Sample ADC with IR LED ON  -> raw_lit_lsb
 *     5. Turn OFF 2N7002 gate immediately -> delta_lsb = max(0, raw_lit_lsb - raw_ambient_lsb)
 *     6. Convert delta_lsb via inverse power-law calibration to millimeter wall distance + sub-mm corner edge trigger!
 */
#include "board_pins.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace rev6 {

enum IrIdx : uint8_t { IR_90L = 0, IR_45L = 1, IR_45R = 2, IR_90R = 3, IR_COUNT = 4 };

struct IrChannelCal {
    float k_scale        = 42000.0f;  // Calibrated d_mm = (k_scale / max(delta_lsb, 8))^exp_b + offset_mm
    float exp_b          = 0.56f;
    float offset_mm      = -6.0f;
    uint16_t wall_on_lsb = 145U;      // Hysteresis threshold: wall present
    uint16_t wall_off_lsb= 105U;      // Hysteresis threshold: wall disappeared -> instant corner edge!
};

struct IrSampleFrame {
    std::array<uint16_t, IR_COUNT> ambient_lsb{};
    std::array<uint16_t, IR_COUNT> lit_lsb{};
    std::array<uint16_t, IR_COUNT> delta_lsb{};
    std::array<float,    IR_COUNT> filt_delta{};
    std::array<float,    IR_COUNT> dist_mm{};
    std::array<bool,     IR_COUNT> wall_present{};
    std::array<bool,     IR_COUNT> falling_edge_triggered{}; // Sub-ms corner post detection @ 4 kHz!
};

class PulsedIrSensorBank {
public:
    PulsedIrSensorBank() {
        dist_mm_default();
    }

    void set_calibration(IrIdx idx, const IrChannelCal& cal) {
        cal_[idx] = cal;
    }

    /**
     * Processes one 4 kHz ON-OFF differential reading for all 4 IR channels.
     */
    const IrSampleFrame& update_4khz(const std::array<uint16_t, IR_COUNT>& adc_off,
                                     const std::array<uint16_t, IR_COUNT>& adc_on) {
        for (uint8_t i = 0; i < IR_COUNT; ++i) {
            frame_.ambient_lsb[i] = adc_off[i];
            frame_.lit_lsb[i]     = adc_on[i];
            const uint16_t diff   = (adc_on[i] > adc_off[i]) ? static_cast<uint16_t>(adc_on[i] - adc_off[i]) : 0U;
            frame_.delta_lsb[i]   = diff;

            // Fast 1-pole IIR (alpha = 0.55 -> <0.35 ms group delay at 4 kHz!)
            const float f_prev    = frame_.filt_delta[i];
            const float f_now     = (f_prev <= 0.01f)
                                    ? static_cast<float>(diff)
                                    : (0.45f * f_prev + 0.55f * static_cast<float>(diff));
            frame_.filt_delta[i]  = f_now;

            const auto& c = cal_[i];
            const float clamped = std::max(f_now, 8.0f);
            const float d_est   = c.k_scale * std::pow(clamped, -c.exp_b) + c.offset_mm;
            frame_.dist_mm[i]   = std::clamp(d_est, 12.0f, 320.0f);

            const bool prev_wall = frame_.wall_present[i];
            bool now_wall = prev_wall;
            if (!prev_wall && f_now >= static_cast<float>(c.wall_on_lsb)) {
                now_wall = true;
            } else if (prev_wall && f_now <= static_cast<float>(c.wall_off_lsb)) {
                now_wall = false;
            }
            frame_.wall_present[i]           = now_wall;
            frame_.falling_edge_triggered[i] = (prev_wall && !now_wall);
        }
        return frame_;
    }

    /**
     * Computes lateral corridor centering error (mm, + = robot shifted left of center -> steer right)
     * from 90L & 90R walls (falling back to single wall against nominal half-corridor target).
     */
    float compute_lateral_error_mm(float corridor_width_mm = CELL_SIZE_RRC_MM,
                                   float sensor_half_span_mm = 39.0f) const {
        const float nominal_side_mm = 0.5f * corridor_width_mm - sensor_half_span_mm;
        const bool wl = frame_.wall_present[IR_90L];
        const bool wr = frame_.wall_present[IR_90R];
        if (wl && wr) {
            return 0.5f * (frame_.dist_mm[IR_90R] - frame_.dist_mm[IR_90L]);
        } else if (wl) {
            return nominal_side_mm - frame_.dist_mm[IR_90L];
        } else if (wr) {
            return frame_.dist_mm[IR_90R] - nominal_side_mm;
        }
        return 0.0f;
    }

    const IrSampleFrame& frame() const { return frame_; }

private:
    void dist_mm_default() {
        frame_.dist_mm.fill(320.0f);
    }

    std::array<IrChannelCal, IR_COUNT> cal_{};
    IrSampleFrame frame_{};
};

} // namespace rev6
