#include "encoder_driver.h"
#include <Arduino.h>
#include <cmath>
#include "driver/pulse_cnt.h"
#include "../config.h"

namespace robot_fw {

namespace {
constexpr int kHist = 4; // timestamps of the last 4 accepted ticks per wheel
constexpr int kPcntHighLimit = 30000;
constexpr int kPcntLowLimit  = -1000;
constexpr uint32_t kPcntGlitchNs = 10000; // 10 us hardware glitch filter

pcnt_unit_handle_t g_pcnt_unit[2] = {nullptr, nullptr};
pcnt_channel_handle_t g_pcnt_chan[2] = {nullptr, nullptr};
int g_prev_hw[2] = {0, 0};
uint32_t g_total_ticks[2] = {0, 0};
uint32_t g_tick_us[2][kHist] = {{0, 0, 0, 0}, {0, 0, 0, 0}}; // [wheel][0=newest]
uint32_t g_last_sample_us[2] = {0, 0};

float g_filt_mps[2] = {0.0f, 0.0f};
int8_t g_held_dir[2] = {0, 0};
uint32_t g_last_cmd_ms[2] = {0, 0};

// After a stop command, keep counting coast-down ticks in the last direction for this long.
constexpr uint32_t kCoastWindowMs = 350;

void setup_pcnt_wheel(int w, int gpio_pin) {
    if (g_pcnt_unit[w] != nullptr) return;

    pcnt_unit_config_t unit_cfg = {};
    unit_cfg.low_limit = kPcntLowLimit;
    unit_cfg.high_limit = kPcntHighLimit;
    if (pcnt_new_unit(&unit_cfg, &g_pcnt_unit[w]) != ESP_OK) {
        g_pcnt_unit[w] = nullptr;
        return;
    }

    pcnt_glitch_filter_config_t filter_cfg = {};
    filter_cfg.max_glitch_ns = kPcntGlitchNs;
    pcnt_unit_set_glitch_filter(g_pcnt_unit[w], &filter_cfg);

    pcnt_chan_config_t chan_cfg = {};
    chan_cfg.edge_gpio_num = gpio_pin;
    chan_cfg.level_gpio_num = -1;
    if (pcnt_new_channel(g_pcnt_unit[w], &chan_cfg, &g_pcnt_chan[w]) != ESP_OK) {
        pcnt_del_unit(g_pcnt_unit[w]);
        g_pcnt_unit[w] = nullptr;
        g_pcnt_chan[w] = nullptr;
        return;
    }

    pcnt_channel_set_edge_action(
        g_pcnt_chan[w],
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_HOLD);
    pcnt_channel_set_level_action(
        g_pcnt_chan[w],
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP);

    pcnt_unit_enable(g_pcnt_unit[w]);
    pcnt_unit_clear_count(g_pcnt_unit[w]);
    pcnt_unit_start(g_pcnt_unit[w]);
}

inline void push_tick_ts(int w, uint32_t ts_us) {
    for (int i = kHist - 1; i > 0; --i) g_tick_us[w][i] = g_tick_us[w][i - 1];
    g_tick_us[w][0] = ts_us;
}
} // namespace

void EncoderDriver::begin() {
    pinMode(robot_config::PIN_LEFT_ENCODER, INPUT_PULLUP);
    pinMode(robot_config::PIN_RIGHT_ENCODER, INPUT_PULLUP);
    // Hardware PCNT counts edges without CPU interrupts, preventing ISR storms if a wheel
    // stops on a noisy optical slot edge or an encoder wire chatters.
    Serial.println("[BOOT] 1a-1 left pcnt"); delay(4);
    setup_pcnt_wheel(0, robot_config::PIN_LEFT_ENCODER);
    Serial.println("[BOOT] 1a-2 right pcnt"); delay(4);
    setup_pcnt_wheel(1, robot_config::PIN_RIGHT_ENCODER);
    reset_counters();
    Serial.println("[BOOT] 1a-ok"); delay(4);
}

void EncoderDriver::reset_counters() {
    const uint32_t now_us = micros();
    for (int w = 0; w < 2; ++w) {
        if (g_pcnt_unit[w] != nullptr) {
            pcnt_unit_clear_count(g_pcnt_unit[w]);
        }
        g_prev_hw[w] = 0;
        g_total_ticks[w] = 0;
        g_filt_mps[w] = 0.0f;
        g_held_dir[w] = 0;
        g_last_sample_us[w] = now_us;
        for (int i = 0; i < kHist; ++i) g_tick_us[w][i] = 0;
    }
}

EncoderSample EncoderDriver::sample(int8_t left_dir, int8_t right_dir, float dt_s) {
    const uint32_t now_us = micros();
    const uint32_t now_ms = millis();
    const float m_per_tick =
        (3.14159265f * robot_config::WHEEL_DIAMETER_M) /
        static_cast<float>(robot_config::ENCODER_SLOTS_PER_REV);

    const int8_t cmd_dir[2] = {left_dir, right_dir};
    uint32_t ticks[2] = {0, 0};
    int32_t delta[2] = {0, 0};
    int8_t eff_dir[2] = {0, 0};
    float speed[2] = {0.0f, 0.0f};

    for (int w = 0; w < 2; ++w) {
        int32_t d = 0;
        if (g_pcnt_unit[w] != nullptr) {
            int hw_cnt = 0;
            pcnt_unit_get_count(g_pcnt_unit[w], &hw_cnt);
            d = hw_cnt - g_prev_hw[w];
            if (d < 0) d += kPcntHighLimit;
            g_prev_hw[w] = hw_cnt;
        }
        // Reject physically impossible EMI/chatter bursts (> 8 ticks in one 20 ms step ~ 4 m/s).
        if (d > 8) d = 0;
        if (d > 0) {
            g_total_ticks[w] += static_cast<uint32_t>(d);
            const uint32_t span = (g_last_sample_us[w] != 0 && now_us > g_last_sample_us[w])
                                      ? (now_us - g_last_sample_us[w])
                                      : 20000UL;
            const uint32_t step = span / static_cast<uint32_t>(d);
            for (int k = d - 1; k >= 0; --k) {
                push_tick_ts(w, now_us - static_cast<uint32_t>(k) * step);
            }
        }
        g_last_sample_us[w] = now_us;
        delta[w] = d;
        ticks[w] = g_total_ticks[w];

        if (cmd_dir[w] != 0) {
            g_held_dir[w] = cmd_dir[w];
            g_last_cmd_ms[w] = now_ms;
            eff_dir[w] = cmd_dir[w];
        } else if (d > 0 && (now_ms - g_last_cmd_ms[w]) <= kCoastWindowMs) {
            eff_dir[w] = g_held_dir[w]; // coasting after a stop: still moving the same way
        } else {
            eff_dir[w] = 0;
        }

        // Speed from tick *periods* (accurate at low speed, where counting ticks in a 20 ms
        // window only ever sees 0 or 1 tick). Use the span of up to 3 most recent intervals.
        float v = 0.0f;
        const uint32_t newest = g_tick_us[w][0];
        if (newest != 0 && eff_dir[w] != 0) {
            const uint32_t age_us = now_us - newest;
            int n = 0;
            uint32_t span_us = 0;
            for (int i = 1; i < kHist; ++i) {
                if (g_tick_us[w][i] == 0) break;
                const uint32_t s = newest - g_tick_us[w][i];
                if (s > 300000UL) break; // older than 300 ms: not representative
                span_us = s;
                n = i;
            }
            if (n > 0 && span_us > 0) {
                v = (static_cast<float>(n) * m_per_tick) / (static_cast<float>(span_us) * 1e-6f);
            }
            // Slowing / stalling: the gap since the last tick caps the speed estimate.
            if (age_us > 0) {
                const float v_cap = m_per_tick / (static_cast<float>(age_us) * 1e-6f);
                if (n == 0 || v_cap < v) v = v_cap;
            }
            if (age_us > 250000UL) v = 0.0f;
            v *= static_cast<float>(eff_dir[w]);
        }
        // Light smoothing only; the period method is already low-noise.
        g_filt_mps[w] = (eff_dir[w] == 0) ? 0.0f : (g_filt_mps[w] + 0.5f * (v - g_filt_mps[w]));
        speed[w] = g_filt_mps[w];
    }
    (void)dt_s;

    EncoderSample out;
    out.delta_left_ticks = delta[0];
    out.delta_right_ticks = delta[1];
    out.total_left_ticks = ticks[0];
    out.total_right_ticks = ticks[1];
    out.left_mps = speed[0];
    out.right_mps = speed[1];
    out.eff_left_dir = eff_dir[0];
    out.eff_right_dir = eff_dir[1];
    return out;
}

} // namespace robot_fw
