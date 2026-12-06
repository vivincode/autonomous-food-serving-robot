// Autonomous Food-Serving Robot (ESP-32-S3-N16R8, Arduino-ESP32 3.x)
// Generated from firmware/ and web/ by tools/export_arduino_sketch.py.
// Required Libraries: ArduinoJson (7.x), ESP32Servo (3.x), ESPAsyncWebServer + AsyncTCP (ESP32Async).
// Tools -> Board: ESP32S3 Dev Module | Flash Size: 16MB (128Mb) | Flash Mode: QIO 80MHz
//          PSRAM: OPI PSRAM | Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)

#include "src/robot_app.h"

void setup() {
    robot_app_setup();
}

void loop() {
    robot_app_loop();
}
