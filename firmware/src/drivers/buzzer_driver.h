#pragma once

#include <cstdint>

namespace robot_fw {

enum class BuzzerPattern : uint8_t {
    NONE = 0,
    ITEM_PRESENT,
    ITEM_REMOVED,
    TABLE_ARRIVED,
    REMINDER_WAIT,
    HOME_ARRIVED,
    WARN_ALERT,
    TEST_BEEP
};

struct BuzzerStep {
    bool on;
    uint16_t duration_ms;
    uint16_t freq_hz;
};

// Non-blocking buzzer pattern player for GPIO 41.
// Supports both Active buzzers (digitalWrite HIGH) and Passive piezo buzzers (LEDC tone).
class BuzzerDriver {
public:
    void begin();
    void set_enabled(bool enabled);
    void set_passive_tone(bool passive_tone);

    bool enabled() const { return enabled_; }
    bool passive_tone() const { return passive_tone_; }
    bool is_beeping() const { return output_on_; }

    void play(BuzzerPattern pattern, uint32_t now_ms);
    void stop();
    void update(uint32_t now_ms);

private:
    void apply_output(bool on, uint16_t freq_hz);

    bool enabled_ = true;
    bool passive_tone_ = false;
    bool ledc_attached_ = false;
    bool output_on_ = false;

    const BuzzerStep* active_steps_ = nullptr;
    uint8_t step_count_ = 0;
    uint8_t step_idx_ = 0;
    uint32_t step_started_ms_ = 0;
};

} // namespace robot_fw
