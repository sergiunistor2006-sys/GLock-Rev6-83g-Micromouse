#pragma once
/**
 * G-LOCK TEAM — MAZE REV 6: DUAL-MODE CHAMPIONSHIP FLOOD-FILL & SPEED-RUN SOLVER
 *
 * Supports BOTH official competition formats out-of-the-box:
 *   1. RRC 2027 (Relativity Robotics Challenge, Buzau — 300 mm cells, up to 12x12 grid):
 *      - Unknown Boundary Exit-Zone Exploration: starts at perimeter entry (sx, sy), dynamically floods
 *        toward all unblocked outer-perimeter exit candidates until front dual VL53L4CD detects open sky
 *        (> 420 mm = missing outer perimeter wall!), locks exact exit cell (gx, gy), maps optimal return,
 *        and compiles a 4.00 G EDF vacuum speed-run trajectory!
 *   2. Classic IEEE Micromouse (16x16 grid, 180 mm cells, center 2x2 goal (7..8, 7..8)).
 */
#include "board_pins.h"
#include <algorithm>
#include <array>
#include <cstdint>

namespace rev6 {

enum WallBit : uint8_t {
    WALL_N = 1 << 0,  // +Y
    WALL_E = 1 << 1,  // +X
    WALL_S = 1 << 2,  // -Y
    WALL_W = 1 << 3   // -X
};

enum HeadingDir : uint8_t { DIR_N = 0, DIR_E = 1, DIR_S = 2, DIR_W = 3 };

struct SpeedSegment {
    uint8_t  dir        = DIR_N;
    uint8_t  cells      = 1;
    uint16_t v_peak_mms = 1200;
    uint16_t v_exit_mms = 800;
};

template <uint8_t N = 16>
class ChampionshipMazeSolver {
public:
    static constexpr uint16_t INF_DIST = 0xFFFFU;

    void init_ieee_16x16() {
        grid_w_ = 16;
        grid_h_ = 16;
        rrc_exit_mode_ = false;
        exit_locked_   = true;
        clear_walls_with_closed_perimeter();
        goal_mask_clear();
        for (uint8_t x : {7, 8}) {
            for (uint8_t y : {7, 8}) {
                is_goal_[y][x] = true;
            }
        }
        recompute_flood();
    }

    /**
     * Initializes RRC 2027 Unknown Perimeter Exit-Zone Mode (w x h cells of 300 mm):
     * Every perimeter cell EXCEPT the start cell (sx, sy) begins as a candidate exit cell until
     * inspected and found walled-off, or confirmed open (>420 mm ToF)!
     */
    void init_rrc_unknown_exit(uint8_t w, uint8_t h, uint8_t sx = 0, uint8_t sy = 0) {
        grid_w_ = std::min<uint8_t>(w, N);
        grid_h_ = std::min<uint8_t>(h, N);
        rrc_exit_mode_ = true;
        exit_locked_   = false;
        for (uint8_t y = 0; y < N; ++y) {
            for (uint8_t x = 0; x < N; ++x) {
                walls_[y][x]   = 0U;
                visited_[y][x] = false;
                is_goal_[y][x] = false;
            }
        }
        // Start cell rear wall is closed; all other outer perimeter cells are candidate exits!
        set_wall(sx, sy, DIR_S);
        for (uint8_t y = 0; y < grid_h_; ++y) {
            for (uint8_t x = 0; x < grid_w_; ++x) {
                const bool on_perim = (x == 0 || y == 0 || x + 1 == grid_w_ || y + 1 == grid_h_);
                if (on_perim && !(x == sx && y == sy)) {
                    is_goal_[y][x] = true;
                }
            }
        }
        recompute_flood();
    }

    void set_wall(uint8_t x, uint8_t y, HeadingDir d) {
        if (x >= grid_w_ || y >= grid_h_) return;
        walls_[y][x] |= static_cast<uint8_t>(1U << d);
        if (d == DIR_N && y + 1 < grid_h_) walls_[y + 1][x] |= WALL_S;
        if (d == DIR_S && y > 0)           walls_[y - 1][x] |= WALL_N;
        if (d == DIR_E && x + 1 < grid_w_) walls_[y][x + 1] |= WALL_W;
        if (d == DIR_W && x > 0)           walls_[y][x - 1] |= WALL_E;
    }

    /**
     * Called in RRC mode when robot reaches a perimeter cell (x, y):
     *   - If open_exit_found == true (front VL53L4CD > 420 mm looking outside grid!), locks (x, y) as THE single exit!
     *   - Otherwise marks all perimeter walls present and removes (x, y) from candidate exits.
     */
    void update_rrc_perimeter_observation(uint8_t x, uint8_t y, bool open_exit_found) {
        if (!rrc_exit_mode_ || x >= grid_w_ || y >= grid_h_) return;
        visited_[y][x] = true;
        if (open_exit_found) {
            goal_mask_clear();
            is_goal_[y][x] = true;
            exit_locked_   = true;
            exit_x_        = x;
            exit_y_        = y;
        } else if (!exit_locked_) {
            is_goal_[y][x] = false;
        }
        recompute_flood();
    }

    void recompute_flood() {
        for (uint8_t y = 0; y < grid_h_; ++y) {
            for (uint8_t x = 0; x < grid_w_; ++x) {
                dist_[y][x] = INF_DIST;
            }
        }
        std::array<std::pair<uint8_t, uint8_t>, N * N> q{};
        std::size_t qh = 0, qt = 0;
        for (uint8_t y = 0; y < grid_h_; ++y) {
            for (uint8_t x = 0; x < grid_w_; ++x) {
                if (is_goal_[y][x]) {
                    dist_[y][x] = 0U;
                    q[qt++] = {x, y};
                }
            }
        }
        while (qh < qt) {
            const auto [cx, cy] = q[qh++];
            const uint16_t nd   = static_cast<uint16_t>(dist_[cy][cx] + 1U);
            const uint8_t  w    = walls_[cy][cx];
            if (!(w & WALL_N) && cy + 1 < grid_h_ && dist_[cy + 1][cx] > nd) { dist_[cy + 1][cx] = nd; q[qt++] = {cx, static_cast<uint8_t>(cy + 1)}; }
            if (!(w & WALL_E) && cx + 1 < grid_w_ && dist_[cy][cx + 1] > nd) { dist_[cy][cx + 1] = nd; q[qt++] = {static_cast<uint8_t>(cx + 1), cy}; }
            if (!(w & WALL_S) && cy > 0           && dist_[cy - 1][cx] > nd) { dist_[cy - 1][cx] = nd; q[qt++] = {cx, static_cast<uint8_t>(cy - 1)}; }
            if (!(w & WALL_W) && cx > 0           && dist_[cy][cx - 1] > nd) { dist_[cy][cx - 1] = nd; q[qt++] = {static_cast<uint8_t>(cx - 1), cy}; }
        }
    }

    HeadingDir best_next_heading(uint8_t x, uint8_t y, HeadingDir cur_dir) const {
        HeadingDir best_d = cur_dir;
        uint16_t   best_v = INF_DIST;
        // Prefer continuing straight on ties for smooth speed!
        const HeadingDir order[4] = {
            cur_dir,
            static_cast<HeadingDir>((cur_dir + 1) & 3),
            static_cast<HeadingDir>((cur_dir + 3) & 3),
            static_cast<HeadingDir>((cur_dir + 2) & 3),
        };
        for (HeadingDir d : order) {
            if (walls_[y][x] & (1U << d)) continue;
            int nx = static_cast<int>(x) + (d == DIR_E ? 1 : (d == DIR_W ? -1 : 0));
            int ny = static_cast<int>(y) + (d == DIR_N ? 1 : (d == DIR_S ? -1 : 0));
            if (nx < 0 || nx >= grid_w_ || ny < 0 || ny >= grid_h_) continue;
            if (dist_[ny][nx] < best_v) {
                best_v = dist_[ny][nx];
                best_d = d;
            }
        }
        return best_d;
    }

    /**
     * Compiles run-length merged high-G vacuum speed-run segments from (sx, sy) to locked goal!
     */
    std::size_t compile_speed_run(uint8_t sx, uint8_t sy, HeadingDir start_dir,
                                  std::array<SpeedSegment, N * N>& out_segs) const {
        if (dist_[sy][sx] == INF_DIST) return 0U;
        std::size_t n_segs = 0U;
        uint8_t cx = sx, cy = sy;
        HeadingDir d = start_dir;
        uint16_t guard = 0U;
        while (dist_[cy][cx] > 0U && guard++ < N * N) {
            const HeadingDir nd = best_next_heading(cx, cy, d);
            if (n_segs > 0U && out_segs[n_segs - 1U].dir == nd) {
                ++out_segs[n_segs - 1U].cells;
                out_segs[n_segs - 1U].v_peak_mms = std::min<uint16_t>(3300U, static_cast<uint16_t>(1800U + 450U * out_segs[n_segs - 1U].cells));
            } else {
                out_segs[n_segs++] = SpeedSegment{nd, 1U, 2220U, 2220U}; // 2.22 m/s safe R150 vacuum arc turn!
            }
            d = nd;
            cx = static_cast<uint8_t>(static_cast<int>(cx) + (nd == DIR_E ? 1 : (nd == DIR_W ? -1 : 0)));
            cy = static_cast<uint8_t>(static_cast<int>(cy) + (nd == DIR_N ? 1 : (nd == DIR_S ? -1 : 0)));
        }
        if (n_segs > 0U) {
            out_segs[n_segs - 1U].v_exit_mms = 0U; // Full stop inside goal / exit zone
        }
        return n_segs;
    }

    uint16_t distance_at(uint8_t x, uint8_t y) const { return dist_[y][x]; }
    bool is_exit_locked() const { return exit_locked_; }
    uint8_t exit_x() const { return exit_x_; }
    uint8_t exit_y() const { return exit_y_; }

private:
    void goal_mask_clear() {
        for (auto& row : is_goal_) row.fill(false);
    }

    void clear_walls_with_closed_perimeter() {
        for (uint8_t y = 0; y < grid_h_; ++y) {
            for (uint8_t x = 0; x < grid_w_; ++x) {
                uint8_t w = 0U;
                if (y + 1 == grid_h_) w |= WALL_N;
                if (y == 0)           w |= WALL_S;
                if (x + 1 == grid_w_) w |= WALL_E;
                if (x == 0)           w |= WALL_W;
                walls_[y][x]   = w;
                visited_[y][x] = false;
            }
        }
    }

    uint8_t grid_w_ = 16;
    uint8_t grid_h_ = 16;
    bool    rrc_exit_mode_ = false;
    bool    exit_locked_   = false;
    uint8_t exit_x_        = 0;
    uint8_t exit_y_        = 0;
    std::array<std::array<uint8_t,  N>, N> walls_{};
    std::array<std::array<uint16_t, N>, N> dist_{};
    std::array<std::array<bool,     N>, N> is_goal_{};
    std::array<std::array<bool,     N>, N> visited_{};
};

} // namespace rev6
