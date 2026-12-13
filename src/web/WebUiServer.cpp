#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include "WebUiServer.hpp"

#include <WebServer.h>
#include <WiFi.h>

#include <string>

#include "WebUiHtml.hpp"

namespace RouterLift {

namespace {

std::string httpMethodToString(HTTPMethod method) {
    switch (method) {
        case HTTP_GET:     return "GET";
        case HTTP_POST:    return "POST";
        case HTTP_PUT:     return "PUT";
        case HTTP_DELETE:  return "DELETE";
        case HTTP_OPTIONS: return "OPTIONS";
        default:           return "OTHER";
    }
}

} // namespace

WebUiServer::WebUiServer(StorageManager& storage,
                         const MotionController& controller,
                         const HomingOrchestrator& homing,
                         const ProbeOrchestrator& probe,
                         uint16_t port)
    : storage_(storage),
      router_(storage, controller, homing, probe, this),
      port_(port) {}

WebUiServer::~WebUiServer() {
    setEnabled(false);
}

bool WebUiServer::isEnabled() const {
    return running_.load();
}

WifiRuntimeStatus WebUiServer::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

void WebUiServer::setStatus(const WifiRuntimeStatus& next) {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = next;
}

bool WebUiServer::setEnabled(bool enable) {
    if (enable) {
        if (running_.load()) {
            return true;
        }
        stopRequested_.store(false);
        running_.store(true);
        setStatus({true, false, false, "STARTING", "", ""});

        TaskHandle_t handle = nullptr;
        const BaseType_t created = xTaskCreatePinnedToCore(
            taskTrampoline,
            "web_ui_task",
            8192,
            this,
            1, // Low priority on Core 0 so Core 1 safety/motion/OLED never stalls
            &handle,
            0);
        if (created != pdPASS) {
            running_.store(false);
            setStatus(WifiRuntimeStatus{});
            return false;
        }
        taskHandle_ = handle;
        return true;
    }

    if (!running_.load()) {
        return true;
    }
    stopRequested_.store(true);
    for (int i = 0; i < 50 && running_.load(); ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return !running_.load();
}

bool WebUiServer::resetToDefaultAp() {
    SystemConfig cfg = storage_.getConfig();
    const bool keepBootFlag = cfg.wifi.enabledOnBoot;
    cfg.wifi = WifiConfig{};
    cfg.wifi.enabledOnBoot = keepBootFlag;
    if (!storage_.updateConfig(cfg).ok) {
        return false;
    }
    if (isEnabled()) {
        setEnabled(false);
        return setEnabled(true);
    }
    return true;
}

void WebUiServer::taskTrampoline(void* arg) {
    auto* self = static_cast<WebUiServer*>(arg);
    if (self) {
        self->runTask();
    } else {
        vTaskDelete(nullptr);
    }
}

void WebUiServer::dispatchRequest(WebServer& server) {
    const std::string method = httpMethodToString(server.method());
    const std::string path = server.uri().c_str();
    const std::string body = server.hasArg("plain")
                                 ? std::string(server.arg("plain").c_str())
                                 : std::string();

    const HttpResponse resp = router_.handleRequest({method, path, body});
    server.sendHeader("Cache-Control", "no-store");
    server.send(resp.statusCode, resp.contentType.c_str(), resp.body.c_str());
}

void WebUiServer::runTask() {
    const WifiConfig cfg = storage_.getConfig().wifi;
    bool attemptedSta = false;
    bool staConnected = false;

    if (cfg.mode == WifiMode::STA && !cfg.staSsid.empty() && !stopRequested_.load()) {
        attemptedSta = true;
        setStatus({true, false, false, "STA (Connecting)", cfg.staSsid, ""});

        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(false);
        WiFi.begin(cfg.staSsid.c_str(), cfg.staPassword.c_str());

        constexpr uint32_t kStaConnectTimeoutMs = 8000;
        uint32_t waitedMs = 0;
        while (!stopRequested_.load() && waitedMs < kStaConnectTimeoutMs) {
            if (WiFi.status() == WL_CONNECTED) {
                staConnected = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            waitedMs += 100;
        }

        if (staConnected) {
            setStatus({true,
                       false,
                       true,
                       "STA",
                       cfg.staSsid,
                       std::string(WiFi.localIP().toString().c_str())});
        }
    }

    if (!staConnected && !stopRequested_.load()) {
        WiFi.disconnect(true, false);
        WiFi.mode(WIFI_AP);
        const std::string apSsid = cfg.apSsid.empty() ? "RouterLift-Setup" : cfg.apSsid;
        const char* apPass = cfg.apPassword.empty() ? nullptr : cfg.apPassword.c_str();
        WiFi.softAP(apSsid.c_str(), apPass);

        setStatus({true,
                   true,
                   false,
                   attemptedSta ? "AP (Fallback)" : "AP",
                   apSsid,
                   std::string(WiFi.softAPIP().toString().c_str())});
    }

    if (!stopRequested_.load()) {
        WebServer server(port_);
        server.on("/", HTTP_GET, [&server]() {
            server.sendHeader("Cache-Control", "no-store");
            server.send_P(200,
                          "text/html; charset=utf-8",
                          kWebUiIndexHtml,
                          sizeof(kWebUiIndexHtml) - 1);
        });

        auto handleApi = [this, &server]() {
            dispatchRequest(server);
        };
        server.on("/api/status", HTTP_ANY, handleApi);
        server.on("/api/config", HTTP_ANY, handleApi);
        server.on("/api/config/reset", HTTP_ANY, handleApi);
        server.on("/api/tools", HTTP_ANY, handleApi);
        server.on("/api/presets", HTTP_ANY, handleApi);
        server.onNotFound(handleApi);

        server.begin();
        while (!stopRequested_.load()) {
            server.handleClient();
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        server.stop();
    }

    WiFi.softAPdisconnect(true);
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_OFF);

    setStatus(WifiRuntimeStatus{});
    taskHandle_ = nullptr;
    running_.store(false);
    vTaskDelete(nullptr);
}

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
