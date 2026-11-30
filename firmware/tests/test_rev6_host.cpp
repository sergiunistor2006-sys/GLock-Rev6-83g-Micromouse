#include "../include/board_pins.h"
#include "../include/pulsed_ir_4khz.h"
#include "../include/blackbox_logger.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>

int main() {
    using namespace rev6;

    // 1. Verify exact 40-byte packed Blackbox frame & chronological ring wrap-around
    static_assert(sizeof(BlackboxFrame40B) == 40);
    BlackboxRecorder<4> rec;
    for (uint32_t k = 0; k < 6; ++k) {
        BlackboxFrame40B f{};
        f.t_us = k * 2000U;
        f.x_tenth_mm = static_cast<int16_t>(k * 10);
        f.ir_delta[0] = static_cast<uint16_t>(200 + k);
        f.tof_0l_mm = 148U;
        f.tof_0r_mm = 150U;
        f.vbat_mv = 8400U;
        f.edf_pct = 35U;
        f.run_state = static_cast<uint8_t>(RunState::EXPLORE_STRAIGHT);
        rec.record(f);
    }
    assert(rec.size() == 4);
    assert(rec.at_chronological(0).t_us == 4000U);
    assert(rec.at_chronological(3).t_us == 10000U);

    char csv_buf[256]{};
    const int len = BlackboxRecorder<4>::format_csv_row(rec.at_chronological(3), csv_buf, sizeof(csv_buf));
    assert(len > 20 && std::strstr(csv_buf, "8400,35,1") != nullptr);

    // 2. Verify Pulsed 4 kHz ON-OFF ambient spotlight rejection & falling-edge corner trigger!
    PulsedIrSensorBank ir;
    // Huge 900 LSB spotlight on left wall (90L) vs 50 LSB dark on right wall (90R), identical +450 LSB wall reflection:
    std::array<uint16_t, IR_COUNT> off1 = {900, 120, 110,  50};
    std::array<uint16_t, IR_COUNT> on1  = {1350, 420, 410, 500};
    const auto& s1 = ir.update_4khz(off1, on1);
    assert(s1.delta_lsb[IR_90L] == 450 && s1.delta_lsb[IR_90R] == 450);
    assert(std::fabs(s1.dist_mm[IR_90L] - s1.dist_mm[IR_90R]) < 0.05f);
    assert(s1.wall_present[IR_90L] && s1.wall_present[IR_90R]);
    assert(std::fabs(ir.compute_lateral_error_mm()) < 0.05f);

    // Wall suddenly disappears on 90L (corner post passed at speed!) -> verify instant falling_edge_triggered!
    for (int step = 0; step < 5; ++step) {
        std::array<uint16_t, IR_COUNT> off2 = {900, 120, 110,  50};
        std::array<uint16_t, IR_COUNT> on2  = {920, 420, 410, 500}; // Only +20 LSB on 90L!
        const auto& s2 = ir.update_4khz(off2, on2);
        if (!s2.wall_present[IR_90L]) {
            assert(s2.falling_edge_triggered[IR_90L]);
            break;
        }
    }
    assert(!ir.frame().wall_present[IR_90L]);

    // 3. Verify WS2812B Camera-Sync RGB distinct states
    assert(state_to_camera_rgb(RunState::CORNER_EDGE_HIT).b == 255);
    assert(state_to_camera_rgb(RunState::FAULT_OR_KILL).r == 255);

    std::cout << "REV 6 HOST FIRMWARE TESTS (Blackbox 40B + Pulsed 4kHz ON-OFF IR + RGB Sync): 100% PASS!\n";
    return 0;
}
