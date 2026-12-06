#include <unity.h>
#include <cstring>
#include "log_buffer.h"

using namespace robot_core;

void setUp() {}
void tearDown() {}

void test_log_buffer_overflow_drops_oldest_and_counts() {
    LogBuffer buf(3);
    buf.set_profile(LogProfile::NORMAL);

    TEST_ASSERT_TRUE(buf.push(10, LogLevel::INFO, LogType::EVENT, "\"msg\":\"one\""));
    TEST_ASSERT_TRUE(buf.push(20, LogLevel::INFO, LogType::EVENT, "\"msg\":\"two\""));
    TEST_ASSERT_TRUE(buf.push(30, LogLevel::INFO, LogType::EVENT, "\"msg\":\"three\""));
    TEST_ASSERT_EQUAL_UINT32(0, buf.dropped_count());

    // Pushing a 4th drops "one"
    TEST_ASSERT_TRUE(buf.push(40, LogLevel::INFO, LogType::EVENT, "\"msg\":\"four\""));
    TEST_ASSERT_EQUAL_UINT32(1, buf.dropped_count());
    TEST_ASSERT_EQUAL_UINT32(3, buf.size());

    std::string line;
    TEST_ASSERT_TRUE(buf.pop(line));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"seq\":2"));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"msg\":\"two\""));
}

void test_log_buffer_profile_filtering() {
    LogBuffer buf(8);
    buf.set_profile(LogProfile::OFF);
    TEST_ASSERT_FALSE(buf.push(10, LogLevel::ERROR, LogType::SAFETY, "\"estop\":true"));

    buf.set_profile(LogProfile::EVENTS);
    TEST_ASSERT_FALSE(buf.push(20, LogLevel::INFO, LogType::MOTOR, "\"pwm\":50"));
    TEST_ASSERT_TRUE(buf.push(30, LogLevel::INFO, LogType::IR_TRAY, "\"raw\":0"));
    TEST_ASSERT_TRUE(buf.push(40, LogLevel::WARN, LogType::MOTOR, "\"stall\":true"));
}

void test_ir_tray_jsonl_formatting() {
    const std::string fields = format_ir_tray_fields(
        0, "ITEM_PRESENT", "WAITING_FOR_ITEM", "DELIVERY_READY", "confirmed", 820, "none");
    LogBuffer buf(4);
    TEST_ASSERT_TRUE(buf.push(1234, LogLevel::INFO, LogType::IR_TRAY, fields));

    std::string line;
    TEST_ASSERT_TRUE(buf.pop(line));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"type\":\"ir_tray\""));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"raw\":0"));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"confirmed\":\"ITEM_PRESENT\""));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"debounce\":\"confirmed\""));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"duration_ms\":820"));
    TEST_ASSERT_NOT_NULL(strstr(line.c_str(), "\"fault\":\"none\""));
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_log_buffer_overflow_drops_oldest_and_counts);
    RUN_TEST(test_log_buffer_profile_filtering);
    RUN_TEST(test_ir_tray_jsonl_formatting);
    return UNITY_END();
}
