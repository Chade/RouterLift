#pragma once

#include <string>

#include "../core/HomingOrchestrator.hpp"
#include "../core/MotionController.hpp"
#include "../core/ProbeOrchestrator.hpp"
#include "../storage/StorageManager.hpp"
#include "WebApiTypes.hpp"

namespace RouterLift {

/// Pure C++ REST API router for configuration, libraries, backup/restore, and read-only status.
/// Intentionally holds only const references to motion orchestrators: no remote actuation endpoints exist.
class WebApiRouter {
public:
    WebApiRouter(StorageManager& storage,
                 const MotionController& controller,
                 const HomingOrchestrator& homing,
                 const ProbeOrchestrator& probe,
                 const IWifiControl* wifi = nullptr);

    HttpResponse handleRequest(const HttpRequest& req) const;
    std::string buildStatusJson() const;

private:
    StorageManager& storage_;
    const MotionController& controller_;
    const HomingOrchestrator& homing_;
    const ProbeOrchestrator& probe_;
    const IWifiControl* wifi_ = nullptr;
};

} // namespace RouterLift
