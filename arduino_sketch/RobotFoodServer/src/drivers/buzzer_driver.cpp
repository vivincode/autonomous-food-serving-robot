#include "buzzer_driver.h"
#include <Arduino.h>
#include "../config.h"

namespace robot_fw {

namespace {
constexpr uint32_t kDefaultToneHz = 2400;
constexpr uint32_t kHighToneHz = 2900;
constexpr uint32_t kWarnToneHz = 1800;

constexpr BuzzerStep kStepsItemPresent[] = {
    {true, 140, kHighToneHz},
};
constexpr BuzzerStep kStepsItemRemoved[] = {
    {true, 90, kDefaultToneHz},
    {false, 70, 0},
    {true, 160, kHighToneHz},
};
constexpr BuzzerStep kStepsTableArrived[] = {
    {true, 140, kDefaultToneHz},
    {false, 90, 0},
    {true, 140, kHighToneHz},
};
constexpr BuzzerStep kStepsReminderWait[] = {
    {true, 70, kDefaultToneHz},
};
constexpr BuzzerStep kStepsHomeArrived[] = {
    {true, 200, kHighToneHz},
};
constexpr BuzzerStep kStepsWarnAlert[] = {
    {true, 80, kWarnToneHz},
    {false, 65, 0},
    {true, 80, kWarnToneHz},
    {false, 65, 0},
    {true, 80, kWarnToneHz},
};
constexpr BuzzerStep kStepsTestBeep[] = {
    {true, 120, kDefaultToneHz},
    {false, 80, 0},
    {true, 140, kHighToneHz},
};
} // namespace

void BuzzerDriver::begin() {
    pinMode(robot_config::PIN_BUZZER, OUTPUT);
    digitalWrite(robot_config::PIN_BUZZER, LOW);
    ledc_attached_ = false;
    output_on_ = false;
    active_steps_ = nullptr;
    step_count_ = 0;
    step_idx_ = 0;
}

void BuzzerDriver::set_enabled(bool enabled) {
    enabled_ = enabled;
    if (!enabled_) {
        stop();
    }
}

void BuzzerDriver::set_passive_tone(bool passive_tone) {
    if (passive_tone_ == passive_tone) return;
    stop();
    if (!passive_tone && ledc_attached_) {
        ledcDetach(robot_config::PIN_BUZZER);
        ledc_attached_ = false;
        pinMode(robot_config::PIN_BUZZER, OUTPUT);
        digitalWrite(robot_config::PIN_BUZZER, LOW);
    }
    passive_tone_ = passive_tone;
}

void BuzzerDriver::apply_output(bool on, uint16_t freq_hz) {
    if (!on || !enabled_) {
        if (ledc_attached_) {
            ledcWriteTone(robot_config::PIN_BUZZER, 0);
            ledcWrite(robot_config::PIN_BUZZER, 0);
        }
        digitalWrite(robot_config::PIN_BUZZER, LOW);
        output_on_ = false;
        return;
    }

    if (passive_tone_) {
        if (!ledc_attached_) {
            ledc_attached_ = ledcAttach(robot_config::PIN_BUZZER, kDefaultToneHz, 8);
        }
        if (ledc_attached_) {
            ledcWriteTone(robot_config::PIN_BUZZER, (freq_hz > 200) ? freq_hz : kDefaultToneHz);
        } else {
            digitalWrite(robot_config::PIN_BUZZER, HIGH);
        }
    } else {
        if (ledc_attached_) {
            ledcDetach(robot_config::PIN_BUZZER);
            ledc_attached_ = false;
            pinMode(robot_config::PIN_BUZZER, OUTPUT);
        }
        digitalWrite(robot_config::PIN_BUZZER, HIGH);
    }
    output_on_ = true;
}

void BuzzerDriver::stop() {
    active_steps_ = nullptr;
    step_count_ = 0;
    step_idx_ = 0;
    apply_output(false, 0);
}

void BuzzerDriver::play(BuzzerPattern pattern, uint32_t now_ms) {
    if (!enabled_ || pattern == BuzzerPattern::NONE) {
        stop();
        return;
    }

    const BuzzerStep* seq = nullptr;
    uint8_t n = 0;
    switch (pattern) {
        case BuzzerPattern::ITEM_PRESENT:
            seq = kStepsItemPresent;
            n = sizeof(kStepsItemPresent) / sizeof(kStepsItemPresent[0]);
            break;
        case BuzzerPattern::ITEM_REMOVED:
            seq = kStepsItemRemoved;
            n = sizeof(kStepsItemRemoved) / sizeof(kStepsItemRemoved[0]);
            break;
        case BuzzerPattern::TABLE_ARRIVED:
            seq = kStepsTableArrived;
            n = sizeof(kStepsTableArrived) / sizeof(kStepsTableArrived[0]);
            break;
        case BuzzerPattern::REMINDER_WAIT:
            seq = kStepsReminderWait;
            n = sizeof(kStepsReminderWait) / sizeof(kStepsReminderWait[0]);
            break;
        case BuzzerPattern::HOME_ARRIVED:
            seq = kStepsHomeArrived;
            n = sizeof(kStepsHomeArrived) / sizeof(kStepsHomeArrived[0]);
            break;
        case BuzzerPattern::WARN_ALERT:
            seq = kStepsWarnAlert;
            n = sizeof(kStepsWarnAlert) / sizeof(kStepsWarnAlert[0]);
            break;
        case BuzzerPattern::TEST_BEEP:
            seq = kStepsTestBeep;
            n = sizeof(kStepsTestBeep) / sizeof(kStepsTestBeep[0]);
            break;
        default:
            stop();
            return;
    }

    active_steps_ = seq;
    step_count_ = n;
    step_idx_ = 0;
    step_started_ms_ = now_ms;
    apply_output(active_steps_[0].on, active_steps_[0].freq_hz);
}

void BuzzerDriver::update(uint32_t now_ms) {
    if (!enabled_ || !active_steps_ || step_idx_ >= step_count_) {
        if (output_on_) apply_output(false, 0);
        return;
    }
    if ((now_ms - step_started_ms_) < active_steps_[step_idx_].duration_ms) {
        return;
    }
    ++step_idx_;
    if (step_idx_ >= step_count_) {
        stop();
        return;
    }
    step_started_ms_ = now_ms;
    apply_output(active_steps_[step_idx_].on, active_steps_[step_idx_].freq_hz);
}

} // namespace robot_fw
