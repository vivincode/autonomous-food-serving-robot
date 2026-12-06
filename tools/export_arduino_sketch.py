#!/usr/bin/env python3
"""Export an Arduino-IDE-ready sketch folder from firmware/ and web/.

Creates arduino_sketch/RobotFoodServer/RobotFoodServer.ino + src/ with embedded
web assets in PROGMEM so http://192.168.4.1 works immediately after Upload.
"""

import os
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FW_SRC = os.path.join(ROOT, "firmware", "src")
FW_LIB = os.path.join(ROOT, "firmware", "lib", "robot_core")
WEB_DIR = os.path.join(ROOT, "web")
SKETCH_DIR = os.path.join(ROOT, "arduino_sketch", "RobotFoodServer")
SKETCH_SRC = os.path.join(SKETCH_DIR, "src")

PARENT_HEADERS = [
    "config.h",
    "robot_core.h",
    "grid.h",
    "odometry.h",
    "planner.h",
    "pid.h",
    "tray_presence.h",
    "state_machine.h",
    "log_buffer.h",
    "ultrasonic_filter.h",
    "turn_controller.h",
    "web_assets.h",
]


def rewrite_subfolder_includes(text: str) -> str:
    for hdr in PARENT_HEADERS:
        text = text.replace(f'#include "{hdr}"', f'#include "../{hdr}"')
    for sub in ("core/", "drivers/", "net/"):
        text = text.replace(f'#include "{sub}', f'#include "../{sub}')
    return text


def build_web_assets_header() -> str:
    files = [
        ("WEB_INDEX_HTML", "index.html"),
        ("WEB_STYLE_CSS", "style.css"),
        ("WEB_APP_JS", "app.js"),
        ("WEB_MAP_RENDERER_JS", "map_renderer.js"),
        ("WEB_JOYSTICK_JS", "joystick.js"),
        ("WEB_EXPO_DEMO_JS", "expo_demo.js"),
        ("WEB_EXPO_MAP_JSON", "expo_map.json"),
    ]
    lines = ["#pragma once", "#include <pgmspace.h>", ""]
    for sym, fname in files:
        with open(os.path.join(WEB_DIR, fname), "r", encoding="utf-8") as f:
            content = f.read()
        if "WEBASSET" in content:
            raise ValueError(f"Delimiter collision in {fname}")
        lines.append(f'static const char {sym}[] PROGMEM = R"WEBASSET({content})WEBASSET";')
        lines.append("")
    return "\n".join(lines)


def patch_wifi_portal_for_arduino(dst_cpp: str) -> None:
    content = """#include "wifi_portal.h"
#include <LittleFS.h>
#include <WiFi.h>
#include "../web_assets.h"

namespace robot_fw {

namespace {
constexpr const char* kApSsid = "RobotFoodServer-AP";
constexpr const char* kApPass = "robot1234"; // Never logged in LogCore
} // namespace

void WifiPortal::begin(CommandHandler on_cmd, SessionHeaderFn on_log_connect) {
    on_cmd_ = on_cmd;
    on_log_connect_ = on_log_connect;

    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);
    WiFi.softAP(kApSsid, kApPass);

    ws_.onEvent([this](AsyncWebSocket* /*srv*/, AsyncWebSocketClient* /*client*/,
                       AwsEventType type, void* arg, uint8_t* data, size_t len) {
        if (type == WS_EVT_CONNECT) {
            ws_.cleanupClients(4);
            new_client_.store(true);
            return;
        }
        if (type == WS_EVT_DISCONNECT || type == WS_EVT_ERROR) {
            ws_.cleanupClients(4);
            return;
        }
        if (type == WS_EVT_DATA) {
            AwsFrameInfo* info = static_cast<AwsFrameInfo*>(arg);
            if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
                if (on_cmd_) {
                    on_cmd_(std::string(reinterpret_cast<const char*>(data), len));
                }
            }
        }
    });
    server_.addHandler(&ws_);

    sse_.onConnect([this](AsyncEventSourceClient* client) {
        if (on_log_connect_) {
            client->send(on_log_connect_().c_str(), "log", millis(), 1000);
        }
    });
    server_.addHandler(&sse_);

    // Serve compiled PROGMEM web assets with no-store caching so browser always
    // receives the UI matching the flashed firmware.
    auto send_asset = [](AsyncWebServerRequest* req, const char* mime, const char* body) {
        AsyncWebServerResponse* res = req->beginResponse(200, mime, body);
        res->addHeader("Cache-Control", "no-store");
        req->send(res);
    };
    server_.on("/", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "text/html", WEB_INDEX_HTML);
    });
    server_.on("/index.html", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "text/html", WEB_INDEX_HTML);
    });
    server_.on("/style.css", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "text/css", WEB_STYLE_CSS);
    });
    server_.on("/app.js", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "application/javascript", WEB_APP_JS);
    });
    server_.on("/map_renderer.js", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "application/javascript", WEB_MAP_RENDERER_JS);
    });
    server_.on("/joystick.js", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "application/javascript", WEB_JOYSTICK_JS);
    });
    server_.on("/expo_demo.js", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "application/javascript", WEB_EXPO_DEMO_JS);
    });
    server_.on("/expo_map.json", HTTP_GET, [send_asset](AsyncWebServerRequest* req) {
        send_asset(req, "application/json", WEB_EXPO_MAP_JSON);
    });
    server_.begin();
}

void WifiPortal::broadcast_ws(const std::string& json) {
    ws_.cleanupClients(4);
    if (ws_.count() == 0 || !ws_.availableForWriteAll()) return;
    ws_.textAll(json.c_str(), json.size());
}

void WifiPortal::send_sse_log(const std::string& jsonl) {
    if (sse_.count() == 0) return;
    sse_.send(jsonl.c_str(), "log", millis());
}

} // namespace robot_fw
"""
    with open(dst_cpp, "w", encoding="utf-8") as f:
        f.write(content)


def export() -> None:
    os.makedirs(SKETCH_DIR, exist_ok=True)
    if os.path.exists(SKETCH_SRC):
        shutil.rmtree(SKETCH_SRC)
    os.makedirs(SKETCH_SRC, exist_ok=True)

    shutil.copy2(os.path.join(FW_SRC, "config.h"), os.path.join(SKETCH_SRC, "config.h"))
    for sub in ("core", "drivers", "net"):
        src_sub = os.path.join(FW_SRC, sub)
        dst_sub = os.path.join(SKETCH_SRC, sub)
        os.makedirs(dst_sub, exist_ok=True)
        for fname in os.listdir(src_sub):
            if fname.endswith((".h", ".cpp")):
                with open(os.path.join(src_sub, fname), "r", encoding="utf-8") as f:
                    text = rewrite_subfolder_includes(f.read())
                with open(os.path.join(dst_sub, fname), "w", encoding="utf-8") as f:
                    f.write(text)

    for fname in os.listdir(FW_LIB):
        if fname.endswith((".h", ".cpp")):
            shutil.copy2(os.path.join(FW_LIB, fname), os.path.join(SKETCH_SRC, fname))

    with open(os.path.join(SKETCH_SRC, "web_assets.h"), "w", encoding="utf-8") as f:
        f.write(build_web_assets_header())
    patch_wifi_portal_for_arduino(os.path.join(SKETCH_SRC, "net", "wifi_portal.cpp"))

    with open(os.path.join(SKETCH_SRC, "robot_app.h"), "w", encoding="utf-8") as f:
        f.write("#pragma once\n\nvoid robot_app_setup();\nvoid robot_app_loop();\n")

    with open(os.path.join(FW_SRC, "main.cpp"), "r", encoding="utf-8") as f:
        main_cpp = f.read()
    main_cpp = main_cpp.replace("void setup() {", '#include "robot_app.h"\n\nvoid robot_app_setup() {', 1)
    main_cpp = main_cpp.replace("void loop() {", "void robot_app_loop() {", 1)
    with open(os.path.join(SKETCH_SRC, "robot_app.cpp"), "w", encoding="utf-8") as f:
        f.write(main_cpp)

    ino = """// Autonomous Food-Serving Robot (ESP-32-S3-N16R8, Arduino-ESP32 3.x)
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
"""
    with open(os.path.join(SKETCH_DIR, "RobotFoodServer.ino"), "w", encoding="utf-8") as f:
        f.write(ino)

    print(f"Exported Arduino sketch to {SKETCH_DIR}")


if __name__ == "__main__":
    export()
