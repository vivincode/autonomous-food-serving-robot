#pragma once

#include <ESPAsyncWebServer.h>
#include <atomic>
#include <functional>
#include <string>

namespace robot_fw {

class WifiPortal {
public:
    using CommandHandler = std::function<void(const std::string&)>;
    using SessionHeaderFn = std::function<std::string()>;

    void begin(CommandHandler on_cmd, SessionHeaderFn on_log_connect);
    void broadcast_ws(const std::string& json);
    void send_sse_log(const std::string& jsonl);
    bool consume_new_client() { return new_client_.exchange(false); }
    AsyncWebServer& server() { return server_; }

private:
    AsyncWebServer server_{80};
    AsyncWebSocket ws_{"/ws"};
    AsyncEventSource sse_{"/logs"};
    CommandHandler on_cmd_;
    SessionHeaderFn on_log_connect_;
    std::atomic<bool> new_client_{false};
};

} // namespace robot_fw
