#pragma once

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <atomic>
#include <cstdint>
#include <mutex>

#include "../core/HomingOrchestrator.hpp"
#include "../core/MotionController.hpp"
#include "../core/ProbeOrchestrator.hpp"
#include "../storage/StorageManager.hpp"
#include "WebApiRouter.hpp"
#include "WebApiTypes.hpp"

class WebServer;

namespace RouterLift {

/// Low-priority Core 0 Wi-Fi (AP/STA with fallback) and embedded WebServer controller.
class WebUiServer : public IWifiControl {
public:
    WebUiServer(StorageManager& storage,
                const MotionController& controller,
                const HomingOrchestrator& homing,
                const ProbeOrchestrator& probe,
                uint16_t port = 80);
    ~WebUiServer() override;

    bool isEnabled() const override;
    bool setEnabled(bool enable) override;
    WifiRuntimeStatus status() const override;
    bool resetToDefaultAp() override;

private:
    static void taskTrampoline(void* arg);
    void runTask();
    void dispatchRequest(WebServer& server);
    void setStatus(const WifiRuntimeStatus& next);

    StorageManager& storage_;
    WebApiRouter router_;
    uint16_t port_ = 80;

    mutable std::mutex mutex_;
    WifiRuntimeStatus status_ {};

    std::atomic<bool> running_ {false};
    std::atomic<bool> stopRequested_ {false};
    TaskHandle_t taskHandle_ = nullptr;
};

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
