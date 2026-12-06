#include "wifi_portal.h"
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
