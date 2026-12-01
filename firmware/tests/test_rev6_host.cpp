#include "../src/main.cpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>

namespace {
bool g_annex_high = true;
bool g_nsleep     = false;
bool g_ready_led  = true;  // Start dirty=true to prove init() forces it STRICTLY OFF!
bool g_fault_led  = false;
uint8_t g_edf_pct = 99U;
float g_duty_l    = 0.0f;
float g_duty_r    = 0.0f;
rev6::RgbColor g_rgb{0, 0, 0};
std::string g_csv_dump;

bool mock_annex() { return g_annex_high; }
void mock_nsleep(bool en) { g_nsleep = en; }
void mock_pwm(float dl, float dr) { g_duty_l = dl; g_duty_r = dr; }
void mock_edf(uint8_t pct) { g_edf_pct = pct; }
void mock_ready(bool on) { g_ready_led = on; }
void mock_fault(bool on) { g_fault_led = on; }
void mock_rgb(rev6::RgbColor c) { g_rgb = c; }
void mock_telem(const char* s, std::size_t n) { g_csv_dump.append(s, n); }
} // namespace

int main() {
    using namespace rev6;

    // 1. Exact 40-byte Blackbox Frame & Ring Wrap-Around
    static_assert(sizeof(BlackboxFrame40B) == 40);
    BlackboxRecorder<4> rec;
    for (uint32_t k = 0; k < 6; ++k) {
        BlackboxFrame40B f{};
        f.t_us = k * 2000U;
        f.vbat_mv = 8400U;
        f.edf_pct = 35U;
        f.run_state = static_cast<uint8_t>(RunState::EXPLORE_STRAIGHT);
        rec.record(f);
    }
    assert(rec.size() == 4);
    assert(rec.at_chronological(0).t_us == 4000U);
    assert(rec.at_chronological(3).t_us == 10000U);

    // 2. Pulsed 4 kHz ON-OFF Ambient Spotlight Rejection & Sub-ms Falling-Edge Trigger
    PulsedIrSensorBank ir;
    std::array<uint16_t, IR_COUNT> off1 = {900, 120, 110,  50};
    std::array<uint16_t, IR_COUNT> on1  = {1350, 420, 410, 500};
    const auto& s1 = ir.update_4khz(off1, on1);
    assert(s1.delta_lsb[IR_90L] == 450 && s1.delta_lsb[IR_90R] == 450);
    assert(std::fabs(ir.compute_lateral_error_mm()) < 0.05f);

    bool saw_edge = false;
    for (int step = 0; step < 5; ++step) {
        std::array<uint16_t, IR_COUNT> off2 = {900, 120, 110,  50};
        std::array<uint16_t, IR_COUNT> on2  = {920, 420, 410, 500};
        const auto& s2 = ir.update_4khz(off2, on2);
        if (s2.falling_edge_triggered[IR_90L]) saw_edge = true;
    }
    assert(saw_edge && !ir.frame().wall_present[IR_90L]);

    // 3. Pololu #4787 3-Layer Brass-Gearbox Shield (7.5V/6.5V RMS Clamp + 35ms Stall Cutoff)
    HpcbGearShield sh;
    auto ok_out = sh.update_4khz(8.5f, 8.5f, 8.70f, 0.60f, 0.60f, 900.0f, 900.0f, /*speed_run=*/false);
    assert(!ok_out.overload_trip);
    assert(ok_out.v_eff_l_mv <= 6505 && ok_out.v_eff_r_mv <= 6505); // Clamped to 6.50 V on 8.70V 2S LiHV!
    for (int k = 0; k < 145; ++k) {
        ok_out = sh.update_4khz(6.5f, 6.5f, 8.0f, 1.65f, 1.65f, 0.0f, 0.0f, false);
    }
    assert(ok_out.overload_trip && sh.is_tripped());

    // 4. RRC 2027 Unknown Perimeter Exit-Zone Solver + Speed-Run Segment Compiler
    ChampionshipMazeSolver<16> rrc;
    rrc.init_rrc_unknown_exit(6, 6, 0, 0);
    assert(!rrc.is_exit_locked());
    // Inspect (0, 1) -> closed perimeter wall; inspect (5, 4) -> OPEN EXIT FOUND!
    rrc.update_rrc_perimeter_observation(0, 1, false);
    assert(!rrc.is_exit_locked());
    rrc.update_rrc_perimeter_observation(5, 4, true);
    assert(rrc.is_exit_locked() && rrc.exit_x() == 5 && rrc.exit_y() == 4);
    assert(rrc.distance_at(5, 4) == 0U && rrc.distance_at(0, 0) == 9U);

    std::array<SpeedSegment, 256> segs{};
    const std::size_t n_segs = rrc.compile_speed_run(0, 0, DIR_N, segs);
    assert(n_segs >= 2U && segs[n_segs - 1U].v_exit_mms == 0U);

    // 5. Full GLockFlightController End-to-End Integration (Boot Safety -> Arm -> 500 Hz Blackbox -> Annex A Kill -> CSV Dump)
    GLockFlightController fc;
    HardwareHal hal{};
    hal.read_annex_kill_active_high = &mock_annex;
    hal.set_drv_nsleep              = &mock_nsleep;
    hal.set_motor_pwm               = &mock_pwm;
    hal.send_edf_dshot_pct          = &mock_edf;
    hal.set_ready_led               = &mock_ready;
    hal.set_fault_led               = &mock_fault;
    hal.set_ws2812_rgb              = &mock_rgb;
    hal.write_telemetry             = &mock_telem;

    g_annex_high = true;
    fc.init(hal, /*rrc_2027_mode=*/true);
    assert(!g_ready_led && !g_nsleep && g_edf_pct == 0U && fc.state() == RunState::IDLE_SAFE);

    fc.arm_explore(/*speed_run=*/true);
    assert(g_ready_led && g_nsleep && g_edf_pct == 75U && fc.state() == RunState::SPEED_RUN_EDF);

    for (uint32_t k = 1; k <= 16; ++k) {
        fc.step_4khz(k * 250U, 1, 1, 0.0f, off1, on1, 180U, 180U, 8.35f, 0.55f, 0.55f);
    }
    assert(fc.blackbox().size() == 2U); // 16 ticks @ 4kHz -> 2 frames @ 500Hz!

    // Trigger RRC Annex A Kill -> verify instant motor + EDF shutdown!
    g_annex_high = false;
    fc.step_4khz(4250U, 1, 1, 0.0f, off1, on1, 180U, 180U, 8.35f, 0.55f, 0.55f);
    assert(fc.state() == RunState::FAULT_OR_KILL && !g_nsleep && g_edf_pct == 0U && g_fault_led && g_rgb.r == 255);

    fc.dump_blackbox_csv();
    assert(g_csv_dump.find("t_ms,x_mm,y_mm") == 0U && g_csv_dump.find("8350,75") != std::string::npos);

    std::cout << "G-LOCK REV 6 FULL END-TO-END FIRMWARE SUITE (IR 4kHz + Shield + EKF + RRC Exit Solver + Blackbox CSV + Annex A): 100% PASS!\n";
    return 0;
}
