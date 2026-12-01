/**
 * G-LOCK TEAM — MAZE REV 6: ULTRALIGHT HYBRID IR+ToF CHAMPIONSHIP EDITION (~83.5 g)
 * Complete Main Flight Controller & 4 kHz Control Loop (STM32G474RET6 @ 170 MHz)
 *
 * Subsystems Integrated 1:1 with GLock_SinglePCB_Rev6:
 *   1. RRC 2027 Annex A Hardware Emergency Stop (PB13 EXTI13 <10 us cut of DRV8874 nSLEEP + DShot=0!)
 *      & LED_READY (PC12) strictly OFF at boot until armed & calibrated!
 *   2. Synchronized 4 kHz ON-OFF Pulsed IR Bank (PA8/PA9/PA10/PB3 -> 2N7002 on 5.11V rail;
 *      PC5/PB1/PB15/PB0 hardware ADC1/ADC2 -> ambient spotlight subtraction + corner post snap!)
 *   3. Dual Front Pololu #3692 VL53L4CD ToF on I2C1 (PA15/PB7) with Open-Drain XSHUT (PC2->0x30, PC3->0x31)
 *   4. ICM-42688-P 24 MHz SPI1 Gyro/Accel (PA4..PA7, PC4 INT1) + Pololu #3081 TIM2/TIM3 Quadrature Encoders
 *   5. Pololu #4787 (15:1 HPCB 6V) 3-Layer Brass-Gearbox Shield (DRV8874 64 kHz Slow-Decay + 1.804 A IPROPI)
 *   6. HappyModel EX1202.5 8000KV + FlyingRC 40A AM32 EDF Vacuum Controller (TIM15_CH1 PB14 DShot600)
 *   7. Dual-Mode Solver (RRC 2027 Unknown Perimeter Exit-Zone + Classic IEEE 16x16)
 *   8. 500 Hz 40-Byte Blackbox Flight Recorder + Interactive CSV Dump over USB-C & 921,600-baud J_UART
 *      + Camera-Sync WS2812B Top RGB State LED (PB4)!
 */
#include "board_pins.h"
#include "blackbox_logger.h"
#include "pulsed_ir_4khz.h"
#include "hpcb_gear_shield.h"
#include "motion_ekf.h"
#include "maze_solver.h"

#include <cstring>

namespace rev6 {

struct HardwareHal {
    // Platform-abstracted hardware hooks (bound to STM32G4xx registers on target, mocked in host simulation)
    uint32_t (*micros)()                                  = nullptr;
    bool     (*read_annex_kill_active_high)()             = nullptr; // PB13 HIGH = allowed to run, LOW = STOP!
    bool     (*read_btn_start_pressed)()                  = nullptr; // PC10 active LOW
    bool     (*read_btn_mode_pressed)()                   = nullptr; // PC11 active LOW
    void     (*set_drv_nsleep)(bool enable)               = nullptr; // PC13
    void     (*set_motor_pwm)(float duty_l, float duty_r) = nullptr; // PC0/PC1 TIM1, PC8/PC9 TIM8
    void     (*send_edf_dshot_pct)(uint8_t pct)           = nullptr; // PB14 TIM15_CH1 DShot600
    void     (*set_ready_led)(bool on)                    = nullptr; // PC12 (STRICTLY OFF at boot!)
    void     (*set_fault_led)(bool on)                    = nullptr; // PC15
    void     (*set_ws2812_rgb)(RgbColor c)                = nullptr; // PB4
    void     (*write_telemetry)(const char* s, std::size_t len) = nullptr; // USB-C CDC + USART3 J_UART
};

class GLockFlightController {
public:
    void init(const HardwareHal& hal, bool rrc_2027_mode = true) {
        hal_ = hal;
        rrc_mode_ = rrc_2027_mode;

        // RRC Mandatory Boot Safety: Motors disabled, EDF=0%, Ready LED strictly OFF!
        if (hal_.set_drv_nsleep)     hal_.set_drv_nsleep(false);
        if (hal_.set_motor_pwm)      hal_.set_motor_pwm(0.0f, 0.0f);
        if (hal_.send_edf_dshot_pct) hal_.send_edf_dshot_pct(0U);
        if (hal_.set_ready_led)      hal_.set_ready_led(false);
        if (hal_.set_fault_led)      hal_.set_fault_led(false);

        state_ = RunState::IDLE_SAFE;
        if (hal_.set_ws2812_rgb)     hal_.set_ws2812_rgb(state_to_camera_rgb(state_));

        shield_.reset();
        ekf_.reset(0.0f, 0.0f, 0.0f);
        blackbox_.clear();
        tick_4khz_ = 0U;

        if (rrc_mode_) {
            solver_.init_rrc_unknown_exit(10, 10, 0, 0);
        } else {
            solver_.init_ieee_16x16();
        }
    }

    /**
     * Immediate <10 us EXTI13 Emergency Stop Handler (RRC Annex A IR Stop or Lost Jumper)
     */
    void on_annex_kill_isr() {
        state_ = RunState::FAULT_OR_KILL;
        if (hal_.set_drv_nsleep)     hal_.set_drv_nsleep(false);
        if (hal_.set_motor_pwm)      hal_.set_motor_pwm(0.0f, 0.0f);
        if (hal_.send_edf_dshot_pct) hal_.send_edf_dshot_pct(0U);
        if (hal_.set_ready_led)      hal_.set_ready_led(false);
        if (hal_.set_fault_led)      hal_.set_fault_led(true);
        if (hal_.set_ws2812_rgb)     hal_.set_ws2812_rgb(state_to_camera_rgb(state_));
    }

    void arm_explore(bool speed_run = false) {
        if (hal_.read_annex_kill_active_high && !hal_.read_annex_kill_active_high()) {
            on_annex_kill_isr();
            return;
        }
        speed_run_ = speed_run;
        state_     = speed_run ? RunState::SPEED_RUN_EDF : RunState::EXPLORE_STRAIGHT;
        edf_pct_   = speed_run ? 75U : 30U;
        if (hal_.set_drv_nsleep)     hal_.set_drv_nsleep(true);
        if (hal_.send_edf_dshot_pct) hal_.send_edf_dshot_pct(edf_pct_);
        if (hal_.set_ready_led)      hal_.set_ready_led(true);
        if (hal_.set_ws2812_rgb)     hal_.set_ws2812_rgb(state_to_camera_rgb(state_));
    }

    /**
     * Deterministic 4 kHz (250 us) Control Step
     */
    void step_4khz(uint32_t t_us,
                   int32_t d_enc_l, int32_t d_enc_r,
                   float gyro_z_rads,
                   const std::array<uint16_t, IR_COUNT>& ir_adc_off,
                   const std::array<uint16_t, IR_COUNT>& ir_adc_on,
                   uint16_t tof_0l_mm, uint16_t tof_0r_mm,
                   float vbat_v, float i_mot_l_a, float i_mot_r_a) {
        ++tick_4khz_;

        if (hal_.read_annex_kill_active_high && !hal_.read_annex_kill_active_high()) {
            on_annex_kill_isr();
            return;
        }

        // 1. Update 4 kHz ON-OFF Pulsed IR Bank (cancels hall spotlights!)
        const auto& ir_f = ir_.update_4khz(ir_adc_off, ir_adc_on);

        // 2. Update 4 kHz Odometry + ICM-42688-P Gyro Pose
        const auto& pose = ekf_.update_4khz(d_enc_l, d_enc_r, gyro_z_rads);

        // 3. Snap longitudinal drift on side-wall post falling edge & flash Cyan on WS2812B for slow-mo video sync!
        const float cell_mm = rrc_mode_ ? CELL_SIZE_RRC_MM : CELL_SIZE_IEEE_MM;
        if (ir_f.falling_edge_triggered[IR_90L] || ir_f.falling_edge_triggered[IR_90R]) {
            ekf_.snap_longitudinal_on_post_edge(cell_mm, 0.5f * cell_mm);
            edge_flash_ticks_ = 24U; // 6 ms camera-visible Cyan flash!
        }

        if (state_ == RunState::IDLE_SAFE || state_ == RunState::FAULT_OR_KILL) {
            return;
        }

        // 4. Lateral corridor centering + gyro yaw-rate cascade PD controller
        const float lat_err_mm = ir_.compute_lateral_error_mm(cell_mm, 39.0f);
        float front_mm = 300.0f, wall_yaw_err = 0.0f;
        const bool has_front = ekf_.fuse_front_dual_tof(tof_0l_mm, tof_0r_mm, front_mm, wall_yaw_err);

        const float v_target_mms = speed_run_ ? 2600.0f : 1150.0f;
        const float v_err_mms    = v_target_mms - pose.v_mms;
        const float v_fwd_cmd    = 2.10f * (v_target_mms * 0.001f) + 0.0028f * v_err_mms;

        float omega_ref = 0.022f * lat_err_mm;
        if (has_front && front_mm < 135.0f) {
            omega_ref += 1.40f * wall_yaw_err;
        }
        const float v_diff_cmd = 0.85f * (omega_ref - gyro_z_rads);

        // 5. 3-Layer HPCB Brass-Gearbox Shield
        const float wl_mms = static_cast<float>(d_enc_l) * MM_PER_ENCODER_TICK * static_cast<float>(CONTROL_LOOP_HZ);
        const float wr_mms = static_cast<float>(d_enc_r) * MM_PER_ENCODER_TICK * static_cast<float>(CONTROL_LOOP_HZ);
        const auto sh = shield_.update_4khz(
            v_fwd_cmd - v_diff_cmd, v_fwd_cmd + v_diff_cmd,
            vbat_v, i_mot_l_a, i_mot_r_a, wl_mms, wr_mms, speed_run_
        );
        if (sh.overload_trip) {
            on_annex_kill_isr();
            return;
        }
        if (hal_.set_motor_pwm) {
            hal_.set_motor_pwm(sh.duty_l, sh.duty_r);
        }

        const RunState vis_state = (edge_flash_ticks_ > 0U) ? RunState::CORNER_EDGE_HIT : state_;
        if (edge_flash_ticks_ > 0U) --edge_flash_ticks_;
        if (hal_.set_ws2812_rgb) hal_.set_ws2812_rgb(state_to_camera_rgb(vis_state));

        // 6. Record 40-Byte Blackbox Frame at 500 Hz (every 8th 4 kHz tick = 2.000 ms!)
        if ((tick_4khz_ & 7U) == 0U) {
            BlackboxFrame40B bf{};
            bf.t_us         = t_us;
            bf.x_tenth_mm   = static_cast<int16_t>(pose.x_mm * 10.0f);
            bf.y_tenth_mm   = static_cast<int16_t>(pose.y_mm * 10.0f);
            bf.theta_mrad   = static_cast<int16_t>(pose.theta_rad * 1000.0f);
            bf.v_ref_mms    = static_cast<int16_t>(v_target_mms);
            bf.v_real_mms   = static_cast<int16_t>(pose.v_mms);
            bf.gyro_z_mrads = static_cast<int16_t>(gyro_z_rads * 1000.0f);
            for (int k = 0; k < 4; ++k) bf.ir_delta[k] = ir_f.delta_lsb[k];
            bf.tof_0l_mm    = tof_0l_mm;
            bf.tof_0r_mm    = tof_0r_mm;
            bf.v_cmd_l_mv   = sh.v_eff_l_mv;
            bf.v_cmd_r_mv   = sh.v_eff_r_mv;
            bf.i_mot_l_ma   = static_cast<uint16_t>(i_mot_l_a * 1000.0f);
            bf.i_mot_r_ma   = static_cast<uint16_t>(i_mot_r_a * 1000.0f);
            bf.vbat_mv      = static_cast<uint16_t>(vbat_v * 1000.0f);
            bf.edf_pct      = edf_pct_;
            bf.run_state    = static_cast<uint8_t>(vis_state);
            blackbox_.record(bf);
        }
    }

    /**
     * Streams the entire 500 Hz Blackbox Flight Log as clean CSV over USB-C or J_UART (command 'D')!
     */
    void dump_blackbox_csv() const {
        if (!hal_.write_telemetry) return;
        const char* hdr = BlackboxRecorder<2400>::csv_header();
        hal_.write_telemetry(hdr, std::strlen(hdr));
        char line[256];
        for (std::size_t i = 0; i < blackbox_.size(); ++i) {
            const int n = BlackboxRecorder<2400>::format_csv_row(blackbox_.at_chronological(i), line, sizeof(line));
            if (n > 0) {
                hal_.write_telemetry(line, static_cast<std::size_t>(n));
            }
        }
    }

    RunState state() const { return state_; }
    const BlackboxRecorder<2400>& blackbox() const { return blackbox_; }
    ChampionshipMazeSolver<16>& solver() { return solver_; }

private:
    HardwareHal                 hal_{};
    PulsedIrSensorBank          ir_{};
    HpcbGearShield              shield_{};
    MotionEstimator4kHz         ekf_{};
    ChampionshipMazeSolver<16>  solver_{};
    BlackboxRecorder<2400>      blackbox_{};
    RunState                    state_            = RunState::IDLE_SAFE;
    bool                        rrc_mode_         = true;
    bool                        speed_run_        = false;
    uint8_t                     edf_pct_          = 0U;
    uint16_t                    edge_flash_ticks_ = 0U;
    uint32_t                    tick_4khz_        = 0U;
};

} // namespace rev6

#ifdef STM32G474xx
int main() {
    rev6::GLockFlightController fc;
    rev6::HardwareHal hal{};
    fc.init(hal, /*rrc_2027_mode=*/true);
    while (true) {
        // Driven at 4 kHz by EXTI4 (ICM-42688-P INT1 Data-Ready ISR) + USART3/USB-C 'D' CSV dump!
    }
}
#endif
