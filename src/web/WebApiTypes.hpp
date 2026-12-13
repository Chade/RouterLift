#pragma once

#include <string>

namespace RouterLift {

/// Runtime status of the Wi-Fi / Web UI networking subsystem.
struct WifiRuntimeStatus {
    bool enabled = false;
    bool apActive = false;
    bool staConnected = false;
    std::string mode = "OFF"; // "OFF", "STARTING", "STA (Connecting)", "STA", "AP", "AP (Fallback)"
    std::string ssid;
    std::string ip;
};

/// Interface used by UI and REST API to query and control runtime Wi-Fi state.
class IWifiControl {
public:
    virtual ~IWifiControl() = default;

    virtual bool isEnabled() const = 0;
    virtual bool setEnabled(bool enable) = 0;
    virtual WifiRuntimeStatus status() const = 0;
    virtual bool resetToDefaultAp() = 0;
};

/// Platform-independent HTTP request abstraction for unit-tested REST routing.
struct HttpRequest {
    std::string method;
    std::string path;
    std::string body;
};

/// Platform-independent HTTP response abstraction for unit-tested REST routing.
struct HttpResponse {
    int statusCode = 200;
    std::string contentType = "application/json";
    std::string body;
};

} // namespace RouterLift
