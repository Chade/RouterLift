#include "WebApiRouter.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

namespace RouterLift {

namespace {

std::string normalizePath(const std::string& rawPath) {
    const size_t q = rawPath.find('?');
    std::string p = (q == std::string::npos) ? rawPath : rawPath.substr(0, q);
    while (p.size() > 1 && p.back() == '/') {
        p.pop_back();
    }
    return p;
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s) {
        switch (c) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

std::string jsonFloat(float v) {
    if (!std::isfinite(v)) {
        return "0.0";
    }
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.3f", static_cast<double>(v));
    return std::string(buf);
}

const char* jsonBool(bool b) {
    return b ? "true" : "false";
}

std::string jsonStringLiteral(const std::string& s) {
    return "\"" + jsonEscape(s) + "\"";
}

std::string jsonErrorList(const std::vector<std::string>& errors) {
    std::string out = "{\"ok\":false,\"errors\":[";
    for (size_t i = 0; i < errors.size(); ++i) {
        if (i > 0) {
            out += ",";
        }
        out += jsonStringLiteral(errors[i]);
    }
    out += "]}";
    return out;
}

HttpResponse jsonOk() {
    return {200, "application/json", "{\"ok\":true}"};
}

HttpResponse methodNotAllowed() {
    return {405, "application/json", "{\"ok\":false,\"error\":\"method not allowed\"}"};
}

HttpResponse handleValidationResult(const ValidationResult& vr) {
    if (vr.ok) {
        return jsonOk();
    }
    if (vr.errors.empty()) {
        return {400, "application/json", "{\"ok\":false,\"errors\":[\"validation failed\"]}"};
    }
    return {400, "application/json", jsonErrorList(vr.errors)};
}

} // namespace

WebApiRouter::WebApiRouter(StorageManager& storage,
                           const MotionController& controller,
                           const HomingOrchestrator& homing,
                           const ProbeOrchestrator& probe,
                           const IWifiControl* wifi)
    : storage_(storage),
      controller_(controller),
      homing_(homing),
      probe_(probe),
      wifi_(wifi) {}

std::string WebApiRouter::buildStatusJson() const {
    const SystemStatusSnapshot snap = controller_.snapshot();
    const HomingStatus hom = homing_.status();
    const ProbeStatus prb = probe_.status();
    const WifiRuntimeStatus wifi = wifi_ ? wifi_->status() : WifiRuntimeStatus{};

    std::string out;
    out.reserve(1024);
    out += "{";
    out += "\"state\":" + jsonStringLiteral(systemStateToString(snap.state)) + ",";
    out += "\"active_axis\":" + jsonStringLiteral(axisIdToString(snap.activeAxis)) + ",";
    out += "\"control_mode\":" + jsonStringLiteral(controlModeToString(snap.controlMode)) + ",";
    out += "\"jog_accuracy\":" + jsonStringLiteral(jogAccuracyToString(snap.jogAccuracy)) + ",";
    out += "\"active_step_mm\":" + jsonFloat(snap.activeStepMm) + ",";
    out += "\"abs_target_display_mm\":" + jsonFloat(snap.absTargetDisplayMm) + ",";
    out += "\"recalibrate_prompt_pending\":" + std::string(jsonBool(snap.recalibratePromptPending)) + ",";
    out += "\"last_block_reason\":" + jsonStringLiteral(blockReasonToString(snap.lastBlockReason)) + ",";
    out += "\"last_notice\":" + jsonStringLiteral(snap.lastNotice) + ",";

    out += "\"lift\":{";
    out += "\"mach_mm\":" + jsonFloat(snap.liftMachMm) + ",";
    out += "\"display_mm\":" + jsonFloat(snap.liftDisplayMm) + ",";
    out += "\"ref_mode\":" + jsonStringLiteral(snap.liftRefMode == LiftRefMode::TableReal ? "TBL" : "WRK") + ",";
    out += "\"real_zero_set\":" + std::string(jsonBool(snap.liftRealZeroSet)) + ",";
    out += "\"homed\":" + std::string(jsonBool(snap.liftHomed)) + ",";
    out += "\"moving\":" + std::string(jsonBool(snap.liftMoving)) + ",";
    out += "\"paused\":" + std::string(jsonBool(snap.liftPaused)) + ",";
    out += "\"endstop_min\":" + std::string(jsonBool(snap.liftEndstopMin)) + ",";
    out += "\"endstop_max\":" + std::string(jsonBool(snap.liftEndstopMax));
    out += "},";

    out += "\"fence\":{";
    out += "\"mach_mm\":" + jsonFloat(snap.fenceMachMm) + ",";
    out += "\"display_mm\":" + jsonFloat(snap.fenceDisplayMm) + ",";
    out += "\"ref_mode\":" + jsonStringLiteral(snap.fenceRefMode == FenceRefMode::SpindleCenter ? "CTR" : "OD") + ",";
    out += "\"homed\":" + std::string(jsonBool(snap.fenceHomed)) + ",";
    out += "\"moving\":" + std::string(jsonBool(snap.fenceMoving)) + ",";
    out += "\"paused\":" + std::string(jsonBool(snap.fencePaused)) + ",";
    out += "\"endstop_min\":" + std::string(jsonBool(snap.fenceEndstopMin)) + ",";
    out += "\"endstop_max\":" + std::string(jsonBool(snap.fenceEndstopMax));
    out += "},";

    if (snap.activeTool.has_value()) {
        out += "\"active_tool\":{";
        out += "\"id\":" + std::to_string(snap.activeTool->id) + ",";
        out += "\"name\":" + jsonStringLiteral(snap.activeTool->name) + ",";
        out += "\"diameter_mm\":" + jsonFloat(snap.activeTool->diameterMm);
        out += "},";
    } else {
        out += "\"active_tool\":null,";
    }

    out += "\"safety\":{";
    out += "\"estop_active\":" + std::string(jsonBool(snap.safety.estopActive)) + ",";
    out += "\"probe_triggered\":" + std::string(jsonBool(snap.safety.probeTriggered)) + ",";
    out += "\"spindle_running\":" + std::string(jsonBool(snap.safety.spindleRunning));
    out += "},";

    out += "\"homing\":{";
    out += "\"state\":" + jsonStringLiteral(homingSequenceStateToString(hom.state)) + ",";
    out += "\"homing_both\":" + std::string(jsonBool(hom.homingBoth)) + ",";
    out += "\"current_axis\":" + jsonStringLiteral(axisIdToString(hom.currentAxis)) + ",";
    out += "\"last_block_reason\":" + jsonStringLiteral(blockReasonToString(hom.lastBlockReason)) + ",";
    out += "\"message\":" + jsonStringLiteral(hom.message);
    out += "},";

    out += "\"probe\":{";
    out += "\"stage\":" + jsonStringLiteral(probeStageToString(prb.stage)) + ",";
    out += "\"stage1_contact_mach_mm\":" + jsonFloat(prb.stage1ContactMachMm) + ",";
    out += "\"stage2_contact_mach_mm\":" + jsonFloat(prb.stage2ContactMachMm) + ",";
    out += "\"computed_real_zero_mach_mm\":" + jsonFloat(prb.computedRealZeroMachMm) + ",";
    out += "\"last_block_reason\":" + jsonStringLiteral(blockReasonToString(prb.lastBlockReason)) + ",";
    out += "\"message\":" + jsonStringLiteral(prb.message);
    out += "},";

    out += "\"wifi\":{";
    out += "\"enabled\":" + std::string(jsonBool(wifi.enabled)) + ",";
    out += "\"ap_active\":" + std::string(jsonBool(wifi.apActive)) + ",";
    out += "\"sta_connected\":" + std::string(jsonBool(wifi.staConnected)) + ",";
    out += "\"mode\":" + jsonStringLiteral(wifi.mode) + ",";
    out += "\"ssid\":" + jsonStringLiteral(wifi.ssid) + ",";
    out += "\"ip\":" + jsonStringLiteral(wifi.ip);
    out += "}";

    out += "}";
    return out;
}

HttpResponse WebApiRouter::handleRequest(const HttpRequest& req) const {
    const std::string path = normalizePath(req.path);

    if (path == "/api/status") {
        if (req.method == "GET") {
            return {200, "application/json", buildStatusJson()};
        }
        return methodNotAllowed();
    }

    if (path == "/api/config") {
        if (req.method == "GET") {
            return {200, "application/json", storage_.exportConfigJson()};
        }
        if (req.method == "PUT" || req.method == "POST") {
            return handleValidationResult(storage_.importConfigJson(req.body));
        }
        return methodNotAllowed();
    }

    if (path == "/api/config/reset") {
        if (req.method == "POST") {
            if (storage_.resetConfigToDefaults()) {
                return jsonOk();
            }
            return {500, "application/json", "{\"ok\":false,\"errors\":[\"failed to reset config\"]}"};
        }
        return methodNotAllowed();
    }

    if (path == "/api/tools") {
        if (req.method == "GET") {
            return {200, "application/json", storage_.exportToolsJson()};
        }
        if (req.method == "PUT" || req.method == "POST") {
            return handleValidationResult(storage_.importToolsJson(req.body));
        }
        return methodNotAllowed();
    }

    if (path == "/api/presets") {
        if (req.method == "GET") {
            return {200, "application/json", storage_.exportPresetsJson()};
        }
        if (req.method == "PUT" || req.method == "POST") {
            return handleValidationResult(storage_.importPresetsJson(req.body));
        }
        return methodNotAllowed();
    }

    return {404, "application/json", "{\"ok\":false,\"error\":\"not found\"}"};
}

} // namespace RouterLift
