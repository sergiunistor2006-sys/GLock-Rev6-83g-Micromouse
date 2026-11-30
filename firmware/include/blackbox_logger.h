#pragma once
/**
 * ECHIPA 6 — MAZE REV 6: MILLISECOND VIDEO + 500 Hz BLACKBOX FLIGHT RECORDER
 *
 * - Packed 40-byte frame (2,400 frames = 96,000 bytes in STM32G474 128 KB SRAM -> 4.80 s @ 500 Hz,
 *   or 19.2 s @ 125 Hz full-maze exploration!).
 * - Exports clean CSV header + rows over USB-C CDC or 921,600-baud J_UART (wireless BLE/ESP32-C3).
 * - Encodes top-visible WS2812B RGB camera state colors so phone slow-mo video syncs 1:1 with CSV!
 */
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace rev6 {

enum class RunState : uint8_t {
    IDLE_SAFE       = 0,  // RGB: Blue      (0,  40, 255)
    EXPLORE_STRAIGHT= 1,  // RGB: Green     (0, 220,  30)
    EXPLORE_TURN    = 2,  // RGB: Yellow    (255,190,  0)
    CORNER_EDGE_HIT = 3,  // RGB: Cyan      (0, 240, 255) -> Instant visual flash in phone video on IR edge!
    SPEED_RUN_EDF   = 4,  // RGB: Magenta   (255,  0, 220)
    FAULT_OR_KILL   = 5   // RGB: Red       (255,  0,   0)
};

struct RgbColor {
    uint8_t r, g, b;
};

constexpr RgbColor state_to_camera_rgb(RunState st) {
    switch (st) {
        case RunState::IDLE_SAFE:        return {  0,  40, 255};
        case RunState::EXPLORE_STRAIGHT: return {  0, 220,  30};
        case RunState::EXPLORE_TURN:     return {255, 190,   0};
        case RunState::CORNER_EDGE_HIT:  return {  0, 240, 255};
        case RunState::SPEED_RUN_EDF:    return {255,   0, 220};
        case RunState::FAULT_OR_KILL:    return {255,   0,   0};
    }
    return {0, 0, 0};
}

#pragma pack(push, 1)
struct BlackboxFrame40B {
    uint32_t t_us;          //  4 B: Microsecond timestamp since run start
    int16_t  x_tenth_mm;    //  2 B: Pose X (0.1 mm units, +/-3276.7 mm covers 3000mm RRC!)
    int16_t  y_tenth_mm;    //  2 B: Pose Y (0.1 mm units)
    int16_t  theta_mrad;    //  2 B: Heading (milliradians)
    int16_t  v_ref_mms;     //  2 B: Target linear speed (mm/s)
    int16_t  v_real_mms;    //  2 B: Measured linear speed (mm/s)
    int16_t  gyro_z_mrads;  //  2 B: ICM-42688-P Z yaw rate (mrad/s)
    uint16_t ir_delta[4];   //  8 B: Pulsed ON-OFF IR deltas {90L, 45L, 45R, 90R} (LSB)
    uint16_t tof_0l_mm;     //  2 B: Front-Left VL53L4CD #3692 distance (mm)
    uint16_t tof_0r_mm;     //  2 B: Front-Right VL53L4CD #3692 distance (mm)
    int16_t  v_cmd_l_mv;    //  2 B: Left motor voltage command (mV)
    int16_t  v_cmd_r_mv;    //  2 B: Right motor voltage command (mV)
    uint16_t i_mot_l_ma;    //  2 B: Left DRV8874 IPROPI current (mA)
    uint16_t i_mot_r_ma;    //  2 B: Right DRV8874 IPROPI current (mA)
    uint16_t vbat_mv;       //  2 B: 2S LiHV battery voltage (mV)
    uint8_t  edf_pct;       //  1 B: EDF throttle (0..100 %)
    uint8_t  run_state;     //  1 B: RunState enum (matches WS2812B camera color!)
};
#pragma pack(pop)

static_assert(sizeof(BlackboxFrame40B) == 40, "BlackboxFrame40B MUST be exactly 40 bytes!");

template <std::size_t CapacityFrames = 2400>
class BlackboxRecorder {
public:
    void clear() {
        write_idx_ = 0;
        count_     = 0;
    }

    void record(const BlackboxFrame40B& f) {
        buf_[write_idx_] = f;
        write_idx_ = (write_idx_ + 1U) % CapacityFrames;
        if (count_ < CapacityFrames) {
            ++count_;
        }
    }

    std::size_t size() const { return count_; }

    const BlackboxFrame40B& at_chronological(std::size_t i) const {
        const std::size_t oldest = (count_ == CapacityFrames) ? write_idx_ : 0U;
        return buf_[(oldest + i) % CapacityFrames];
    }

    static const char* csv_header() {
        return "t_ms,x_mm,y_mm,theta_rad,v_ref_mms,v_real_mms,gyro_z_rads,"
               "ir_90l,ir_45l,ir_45r,ir_90r,tof_0l_mm,tof_0r_mm,"
               "vl_mv,vr_mv,il_ma,ir_ma,vbat_mv,edf_pct,state\n";
    }

    static int format_csv_row(const BlackboxFrame40B& f, char* out, std::size_t out_sz) {
        return std::snprintf(
            out, out_sz,
            "%.3f,%.1f,%.1f,%.3f,%d,%d,%.3f,%u,%u,%u,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u\n",
            static_cast<double>(f.t_us) * 0.001,
            static_cast<double>(f.x_tenth_mm) * 0.1,
            static_cast<double>(f.y_tenth_mm) * 0.1,
            static_cast<double>(f.theta_mrad) * 0.001,
            static_cast<int>(f.v_ref_mms),
            static_cast<int>(f.v_real_mms),
            static_cast<double>(f.gyro_z_mrads) * 0.001,
            static_cast<unsigned>(f.ir_delta[0]),
            static_cast<unsigned>(f.ir_delta[1]),
            static_cast<unsigned>(f.ir_delta[2]),
            static_cast<unsigned>(f.ir_delta[3]),
            static_cast<unsigned>(f.tof_0l_mm),
            static_cast<unsigned>(f.tof_0r_mm),
            static_cast<int>(f.v_cmd_l_mv),
            static_cast<int>(f.v_cmd_r_mv),
            static_cast<unsigned>(f.i_mot_l_ma),
            static_cast<unsigned>(f.i_mot_r_ma),
            static_cast<unsigned>(f.vbat_mv),
            static_cast<unsigned>(f.edf_pct),
            static_cast<unsigned>(f.run_state)
        );
    }

private:
    std::array<BlackboxFrame40B, CapacityFrames> buf_{};
    std::size_t write_idx_ = 0;
    std::size_t count_     = 0;
};

} // namespace rev6
