#include "wifi_portal.h"
#include <LittleFS.h>
#include <WiFi.h>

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

    server_.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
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
