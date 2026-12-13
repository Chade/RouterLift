#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdlib>
#include <string>
#include <vector>

#include "src/core/HomingOrchestrator.hpp"
#include "src/core/MotionController.hpp"
#include "src/core/ProbeOrchestrator.hpp"
#include "src/hal/AxisManager.hpp"
#include "src/hal/IndicatorManager.hpp"
#include "src/hal/InputManager.hpp"
#include "src/hal/U8g2Display.hpp"
#include "src/storage/JsonCodec.hpp"
#include "src/storage/LittleFsFileSystem.hpp"
#include "src/storage/StorageManager.hpp"
#include "src/ui/UiEngine.hpp"
#include "src/web/WebUiServer.hpp"

namespace {

constexpr uint32_t kUiRefreshIntervalMs = 40;

RouterLift::LittleFsFileSystem gFs(true);
RouterLift::JsonCodec gCodec;
RouterLift::StorageManager gStorage(gFs, gCodec);
RouterLift::AxisManager gAxes;
RouterLift::InputManager gInputs;
RouterLift::IndicatorManager gIndicators;
RouterLift::U8g2Display gDisplay;
RouterLift::MotionController gController(gAxes, gStorage);
RouterLift::HomingOrchestrator gHoming(gAxes, gController, gStorage);
RouterLift::ProbeOrchestrator gProbe(gAxes, gController, gStorage);
RouterLift::WebUiServer gWebServer(gStorage, gController, gHoming, gProbe);
RouterLift::UiEngine gUi(gDisplay, gController, gHoming, gProbe, gStorage, &gWebServer);

bool gStorageReady = false;
bool gLastWizardDone = false;
uint32_t gLastUiRenderMs = 0;
RouterLift::HomingSequenceState gLastHomingState = RouterLift::HomingSequenceState::Idle;
std::string gSerialBuffer;
std::vector<RouterLift::InputEvent> gEventBuffer;

void printBootSummary() {
    const auto cfg = gStorage.getConfig();
    const auto tools = gStorage.getTools();
    const auto presets = gStorage.getAllPresets();

    Serial.println("=== RouterLift System Summary (ESP32-S3 N16R8) ===");
    Serial.printf("Schema version : %u\n", static_cast<unsigned>(cfg.schemaVersion));
    Serial.printf("Lift limits    : [%.2f, %.2f] mm (homing=%s, backoff=%.2f mm)\n",
                  cfg.lift.minMm, cfg.lift.maxMm,
                  RouterLift::homingStrategyToString(cfg.lift.homing.strategy),
                  cfg.lift.homing.backoffMm);
    Serial.printf("Fence limits   : [%.2f, %.2f] mm (homing=%s, backoff=%.2f mm, maxEndstop=%s)\n",
                  cfg.fence.minMm, cfg.fence.maxMm,
                  RouterLift::homingStrategyToString(cfg.fence.homing.strategy),
                  cfg.fence.homing.backoffMm,
                  cfg.fence.hasMaxEndstop ? "true" : "false");
    Serial.printf("Tools stored   : %u\n", static_cast<unsigned>(tools.size()));
    Serial.printf("Presets stored : lift=%u, fence=%u\n",
                  static_cast<unsigned>(presets.lift.size()),
                  static_cast<unsigned>(presets.fence.size()));
    const auto wifiSt = gWebServer.status();
    Serial.printf("HAL status     : axes=%s | wifi=%s (%s %s)\n",
                  gAxes.isReady() ? "ready" : "failed",
                  wifiSt.mode.c_str(),
                  wifiSt.ssid.c_str(),
                  wifiSt.ip.c_str());
}

void printWifiStatus() {
    const auto st = gWebServer.status();
    Serial.println("=== Wi-Fi Web UI Status ===");
    Serial.printf("Enabled : %s\n", st.enabled ? "yes" : "no");
    Serial.printf("Mode    : %s\n", st.mode.c_str());
    Serial.printf("SSID    : %s\n", st.ssid.empty() ? "-" : st.ssid.c_str());
    Serial.printf("IP      : %s\n", st.ip.empty() ? "-" : st.ip.c_str());
}

void printPinMap() {
    const auto p = gStorage.getConfig().pins;
    Serial.println("=== Configurable Pin Map ===");
    Serial.printf("Lift  : step=%d dir=%d en=%d min=%d max=%d\n",
                  p.liftStep, p.liftDir, p.liftEnable, p.liftEndstopMin, p.liftEndstopMax);
    Serial.printf("Fence : step=%d dir=%d en=%d min=%d max=%d\n",
                  p.fenceStep, p.fenceDir, p.fenceEnable, p.fenceEndstopMin, p.fenceEndstopMax);
    Serial.printf("UI    : sda=%d scl=%d encA=%d encB=%d encSw=%d menu=%d swap=%d zero=%d\n",
                  p.oledSda, p.oledScl, p.encoderA, p.encoderB, p.encoderSw, p.btnMenuBack, p.btnAxisSwap, p.btnZero);
    Serial.printf("Safety: estop=%d probe=%d spindle=%d\n",
                  p.estop, p.probe, p.spindleRun);
    Serial.printf("LEDs  : menu=%d swap=%d status(G)=%d fault(R)=%d zero=%d rgb=%d\n",
                  p.ledMenuBack, p.ledAxisSwap, p.ledStatus, p.ledStatusFault, p.ledZero, p.ledOnboardRgb);
}

void printHwStatus() {
    const auto safety = gInputs.safetySnapshot();
    Serial.println("=== Hardware Status ===");
    Serial.printf("Safety: estop=%d probe=%d spindle=%d\n",
                  safety.estopActive ? 1 : 0,
                  safety.probeTriggered ? 1 : 0,
                  safety.spindleRunning ? 1 : 0);
    for (auto id : {RouterLift::AxisId::Lift, RouterLift::AxisId::Fence}) {
        Serial.printf("%s: pos=%.3f mm limits=[%.2f, %.2f] homed=%d moving=%d paused=%d estop=%d minSw=%d maxSw=%d\n",
                      RouterLift::axisIdToString(id),
                      gAxes.getPositionMm(id),
                      gAxes.getMinLimitMm(id),
                      gAxes.getMaxLimitMm(id),
                      gAxes.isHomed(id) ? 1 : 0,
                      gAxes.isMoving(id) ? 1 : 0,
                      gAxes.isPaused(id) ? 1 : 0,
                      gAxes.isEmergencyStopped(id) ? 1 : 0,
                      gAxes.isEndstopTriggered(id, false) ? 1 : 0,
                      gAxes.isEndstopTriggered(id, true) ? 1 : 0);
    }
}

void printControllerState() {
    const auto s = gController.snapshot();
    const auto h = gHoming.status();
    const auto p = gProbe.status();
    Serial.println("=== Controller State ===");
    Serial.printf("State=%s Axis=%s Mode=%s Step=%s(%.2f mm) Target=%.2f mm UI=%u\n",
                  RouterLift::systemStateToString(s.state),
                  RouterLift::axisIdToString(s.activeAxis),
                  RouterLift::controlModeToString(s.controlMode),
                  RouterLift::jogAccuracyToString(s.jogAccuracy),
                  s.activeStepMm,
                  s.absTargetDisplayMm,
                  static_cast<unsigned>(gUi.screen()));
    Serial.printf("Lift : disp=%.3f mm (%s, realZero=%d) mach=%.3f mm homed=%d\n",
                  s.liftDisplayMm,
                  (s.liftRefMode == RouterLift::LiftRefMode::TableReal) ? "TBL" : "WRK",
                  s.liftRealZeroSet ? 1 : 0,
                  s.liftMachMm,
                  s.liftHomed ? 1 : 0);
    Serial.printf("Fence: disp=%.3f mm (%s) mach=%.3f mm homed=%d tool=%s\n",
                  s.fenceDisplayMm,
                  RouterLift::fenceRefModeToTag(s.fenceRefMode),
                  s.fenceMachMm,
                  s.fenceHomed ? 1 : 0,
                  s.activeTool.has_value() ? s.activeTool->name.c_str() : "none");
    Serial.printf("Homing=%s (%s) | Probe=%s (%s)\n",
                  RouterLift::homingSequenceStateToString(h.state),
                  h.message.c_str(),
                  RouterLift::probeStageToString(p.stage),
                  p.message.c_str());
    if (s.recalibratePromptPending) {
        Serial.println("Notice: Recalibration recommended (tool/tool-change used).");
    }
    if (s.lastBlockReason != RouterLift::BlockReason::None) {
        Serial.printf("LastBlock: %s\n", RouterLift::blockReasonToString(s.lastBlockReason));
    }
}

void printProbeStatus() {
    const auto p = gProbe.status();
    Serial.println("=== Probe Status ===");
    Serial.printf("Stage      : %s (%s)\n",
                  RouterLift::probeStageToString(p.stage), p.message.c_str());
    Serial.printf("Contacts   : stage1=%.3f mm, stage2=%.3f mm\n",
                  p.stage1ContactMachMm, p.stage2ContactMachMm);
    Serial.printf("Table Zero : %.3f mm (machine coord)\n", p.computedRealZeroMachMm);
    if (p.lastBlockReason != RouterLift::BlockReason::None) {
        Serial.printf("LastBlock  : %s\n", RouterLift::blockReasonToString(p.lastBlockReason));
    }
}

void runSerialSelfTest() {
    Serial.println("Running Phase 1 storage self-test...");

    uint32_t toolId = 0;
    std::string err;
    if (!gStorage.addTool("__SelfTestBit", 12.7f, &toolId, &err)) {
        Serial.printf("FAIL addTool: %s\n", err.c_str());
        return;
    }
    if (!gStorage.upsertPreset(RouterLift::AxisId::Lift, "__SelfTestZ", 15.0f, &err)) {
        Serial.printf("FAIL upsertPreset: %s\n", err.c_str());
        gStorage.removeTool(toolId);
        return;
    }

    RouterLift::StorageManager verifyMgr(gFs, gCodec);
    const bool reloaded = verifyMgr.begin() &&
                          verifyMgr.findToolById(toolId).has_value() &&
                          verifyMgr.findPresetByName(RouterLift::AxisId::Lift, "__SelfTestZ").has_value();

    gStorage.removeTool(toolId);
    gStorage.removePreset(RouterLift::AxisId::Lift, "__SelfTestZ");

    Serial.println(reloaded ? "PASS: LittleFS persistence self-test succeeded"
                            : "FAIL: LittleFS persistence verification failed");
}

void applyLedDirectives(uint32_t nowMs) {
    const auto dir = gUi.computeLedDirective(nowMs);
    gIndicators.setPattern(RouterLift::LedId::MenuBack, dir.menuBack);
    gIndicators.setPattern(RouterLift::LedId::AxisSwap, dir.axisSwap);
    gIndicators.setPattern(RouterLift::LedId::Status, dir.status);
    gIndicators.setPattern(RouterLift::LedId::StatusFault, dir.statusFault);
    gIndicators.setPattern(RouterLift::LedId::Zero, dir.zero);
    gIndicators.setRgbColor(dir.onboardRgb);
    gIndicators.update(nowMs);
}

void logSafetyEvents(const std::vector<RouterLift::InputEvent>& events) {
    for (const auto& ev : events) {
        switch (ev.type) {
            case RouterLift::InputEventType::EstopTriggered:
                Serial.println("[SAFETY] E-Stop TRIGGERED");
                break;
            case RouterLift::InputEventType::EstopReleased:
                Serial.println("[SAFETY] E-Stop RELEASED");
                break;
            case RouterLift::InputEventType::ProbeTriggered:
                Serial.println("[IN] Probe TRIGGERED");
                break;
            case RouterLift::InputEventType::ProbeReleased:
                Serial.println("[IN] Probe RELEASED");
                break;
            case RouterLift::InputEventType::SpindleStarted:
                Serial.println("[SAFETY] Spindle RUNNING");
                break;
            case RouterLift::InputEventType::SpindleStopped:
                Serial.println("[SAFETY] Spindle STOPPED");
                break;
            default:
                break;
        }
    }
}

void abortAllSequences() {
    gHoming.abort();
    gProbe.abort();
    gController.abortMotion();
}

bool parseAxisArg(const std::string& arg, RouterLift::AxisId& outAxis) {
    if (arg == "lift")  { outAxis = RouterLift::AxisId::Lift;  return true; }
    if (arg == "fence") { outAxis = RouterLift::AxisId::Fence; return true; }
    return false;
}

void printBlockResult(const char* action, RouterLift::BlockReason reason) {
    if (reason == RouterLift::BlockReason::None) {
        Serial.printf("%s -> OK\n", action);
    } else {
        Serial.printf("%s -> BLOCKED (%s)\n", action, RouterLift::blockReasonToString(reason));
    }
}

void handleSerialCommand(const std::string& cmd) {
    if (cmd.empty()) {
        return;
    }
    if (cmd == "help") {
        Serial.println("Commands: help | status | state | pins | hw-status | led-test | wifi <on|off|status|reset-ap> | wizard | axis <lift|fence> | mode <rel|abs> | step | jog <lift|fence> <mm> | goto <mm> | home <lift|fence|both> | probe | probe-confirm | probe-cancel | probe-status | recal-dismiss | zero-real | zero-work | recall-real | tool-add <name> <dia> | tool-select <id|none> | fence-ref <center|od> | tool-change | preset-save <name> | preset-go <name> | pause | abort | stop | estop | clear-estop | dump-config | dump-tools | dump-presets | reset-defaults | self-test");
    } else if (cmd == "status") {
        printBootSummary();
    } else if (cmd == "state") {
        printControllerState();
    } else if (cmd == "pins") {
        printPinMap();
    } else if (cmd == "hw-status") {
        printHwStatus();
    } else if (cmd == "led-test") {
        gIndicators.setPattern(RouterLift::LedId::MenuBack, RouterLift::LedPattern::Pulse);
        gIndicators.setPattern(RouterLift::LedId::AxisSwap, RouterLift::LedPattern::SlowBlink);
        gIndicators.setPattern(RouterLift::LedId::Status, RouterLift::LedPattern::FastBlink);
        gIndicators.setPattern(RouterLift::LedId::StatusFault, RouterLift::LedPattern::SolidOn);
        gIndicators.setPattern(RouterLift::LedId::Zero, RouterLift::LedPattern::SlowBlink);
        gIndicators.update(millis());
        Serial.println("LED test patterns applied.");
    } else if (cmd.rfind("axis ", 0) == 0) {
        RouterLift::AxisId axisId = RouterLift::AxisId::Lift;
        if (!parseAxisArg(cmd.substr(5), axisId)) {
            Serial.println("Usage: axis <lift|fence>");
            return;
        }
        gController.setActiveAxis(axisId);
        Serial.printf("Active axis -> %s\n", RouterLift::axisIdToString(axisId));
    } else if (cmd.rfind("mode ", 0) == 0) {
        const std::string arg = cmd.substr(5);
        if (arg == "rel") {
            printBlockResult("Mode REL", gController.setControlMode(RouterLift::ControlMode::Relative));
        } else if (arg == "abs") {
            printBlockResult("Mode ABS", gController.setControlMode(RouterLift::ControlMode::Absolute));
        } else {
            Serial.println("Usage: mode <rel|abs>");
        }
    } else if (cmd == "step") {
        const auto acc = gController.toggleJogAccuracy();
        Serial.printf("Step accuracy -> %s\n", RouterLift::jogAccuracyToString(acc));
    } else if (cmd.rfind("jog ", 0) == 0) {
        const auto sp = cmd.find(' ', 4);
        RouterLift::AxisId axisId = RouterLift::AxisId::Lift;
        if (sp == std::string::npos || !parseAxisArg(cmd.substr(4, sp - 4), axisId)) {
            Serial.println("Usage: jog <lift|fence> <mm>");
            return;
        }
        const float mm = std::strtof(cmd.substr(sp + 1).c_str(), nullptr);
        printBlockResult("Jog", gController.jogRelative(axisId, mm));
    } else if (cmd.rfind("goto ", 0) == 0) {
        const float mm = std::strtof(cmd.substr(5).c_str(), nullptr);
        const auto axisId = gController.snapshot().activeAxis;
        printBlockResult("Goto", gController.moveToDisplayPosition(axisId, mm));
    } else if (cmd.rfind("home ", 0) == 0) {
        const std::string arg = cmd.substr(5);
        if (arg == "both") {
            printBlockResult("Home Both", gHoming.startHomeBoth());
        } else {
            RouterLift::AxisId axisId = RouterLift::AxisId::Lift;
            if (!parseAxisArg(arg, axisId)) {
                Serial.println("Usage: home <lift|fence|both>");
                return;
            }
            printBlockResult(axisId == RouterLift::AxisId::Lift ? "Home Lift" : "Home Fence",
                             gHoming.startHomeAxis(axisId));
        }
    } else if (cmd == "probe") {
        const auto reason = gProbe.requestProbe();
        printBlockResult("Request Probe", reason);
        if (reason == RouterLift::BlockReason::None) {
            Serial.println("Confirm router OFF & touch block ready -> type 'probe-confirm' or 'probe-cancel'");
        }
    } else if (cmd == "probe-confirm") {
        printBlockResult("Start Auto-Probe", gProbe.confirmAndStart());
    } else if (cmd == "probe-cancel") {
        gProbe.cancelPendingConfirm();
        Serial.println("Probe confirmation cancelled.");
    } else if (cmd == "probe-status") {
        printProbeStatus();
    } else if (cmd == "recal-dismiss") {
        gController.dismissRecalibratePrompt();
        Serial.println("Recalibration prompt dismissed.");
    } else if (cmd == "zero-real") {
        gController.setLiftRealZeroHere();
        Serial.println("Lift Real Table Zero set at current position.");
    } else if (cmd == "zero-work") {
        gController.setLiftTempWorkZeroHere();
        Serial.println("Lift Temporary Work Zero set at current position.");
    } else if (cmd == "recall-real") {
        gController.recallLiftRealZero();
        Serial.println("Recalled Lift Real Table Zero reference.");
    } else if (cmd.rfind("tool-add ", 0) == 0) {
        const auto sp = cmd.rfind(' ');
        if (sp <= 9) {
            Serial.println("Usage: tool-add <name> <dia_mm>");
            return;
        }
        const std::string name = cmd.substr(9, sp - 9);
        const float dia = std::strtof(cmd.substr(sp + 1).c_str(), nullptr);
        uint32_t id = 0;
        std::string err;
        if (gStorage.addTool(name, dia, &id, &err)) {
            Serial.printf("Added tool id=%u (%s, %.2f mm)\n", static_cast<unsigned>(id), name.c_str(), dia);
        } else {
            Serial.printf("Failed to add tool: %s\n", err.c_str());
        }
    } else if (cmd.rfind("tool-select ", 0) == 0) {
        const std::string arg = cmd.substr(12);
        if (arg == "none") {
            gController.clearActiveTool();
            Serial.println("Cleared active tool (Fence ref -> Spindle Center).");
        } else {
            const uint32_t id = static_cast<uint32_t>(std::strtoul(arg.c_str(), nullptr, 10));
            Serial.println(gController.selectToolById(id) ? "Tool selected." : "Tool ID not found.");
        }
    } else if (cmd.rfind("fence-ref ", 0) == 0) {
        const std::string arg = cmd.substr(10);
        if (arg == "center") {
            gController.setFenceRefMode(RouterLift::FenceRefMode::SpindleCenter);
            Serial.println("Fence ref -> Spindle Center");
        } else if (arg == "od") {
            Serial.println(gController.setFenceRefMode(RouterLift::FenceRefMode::ToolOuterDiameter)
                               ? "Fence ref -> Tool Outer Diameter"
                               : "Select a tool before using Outer Diameter reference.");
        } else {
            Serial.println("Usage: fence-ref <center|od>");
        }
    } else if (cmd == "tool-change") {
        printBlockResult("Tool Change Position", gController.goToToolChangePosition());
    } else if (cmd.rfind("preset-save ", 0) == 0) {
        const auto axisId = gController.snapshot().activeAxis;
        std::string err;
        if (gController.saveCurrentPositionAsPreset(axisId, cmd.substr(12), &err)) {
            Serial.println("Preset saved.");
        } else {
            Serial.printf("Failed to save preset: %s\n", err.c_str());
        }
    } else if (cmd.rfind("preset-go ", 0) == 0) {
        const auto axisId = gController.snapshot().activeAxis;
        printBlockResult("Recall Preset", gController.recallPreset(axisId, cmd.substr(10)));
    } else if (cmd == "pause") {
        Serial.println(gController.togglePauseResume() ? "Toggled pause/resume." : "No active/paused motion.");
    } else if (cmd == "abort" || cmd == "stop") {
        abortAllSequences();
        Serial.println("Aborted/stopped all motion.");
    } else if (cmd == "estop") {
        gAxes.emergencyStopAll(false);
        Serial.println("Emergency stop latched on all axes.");
    } else if (cmd == "clear-estop") {
        printBlockResult("Clear E-Stop", gController.acknowledgeEstopClear(false));
    } else if (cmd == "dump-config") {
        Serial.println(gStorage.exportConfigJson().c_str());
    } else if (cmd == "dump-tools") {
        Serial.println(gStorage.exportToolsJson().c_str());
    } else if (cmd == "dump-presets") {
        Serial.println(gStorage.exportPresetsJson().c_str());
    } else if (cmd == "reset-defaults") {
        if (gStorage.resetConfigToDefaults()) {
            gUi.startSetupWizard();
            Serial.println("Config reset to defaults (Setup Wizard started).");
        } else {
            Serial.println("Failed to reset config.");
        }
    } else if (cmd == "wizard") {
        gUi.startSetupWizard();
        Serial.println("Setup Wizard started on OLED.");
    } else if (cmd.rfind("wifi ", 0) == 0) {
        const std::string arg = cmd.substr(5);
        if (arg == "on") {
            Serial.println(gWebServer.setEnabled(true) ? "Wi-Fi Web UI starting on Core 0."
                                                       : "Failed to start Wi-Fi Web UI task.");
        } else if (arg == "off") {
            Serial.println(gWebServer.setEnabled(false) ? "Wi-Fi Web UI stopped."
                                                        : "Timed out waiting for Wi-Fi stop.");
        } else if (arg == "status") {
            printWifiStatus();
        } else if (arg == "reset-ap") {
            Serial.println(gWebServer.resetToDefaultAp() ? "Wi-Fi AP reset to defaults."
                                                         : "Failed to reset Wi-Fi AP.");
        } else {
            Serial.println("Usage: wifi <on|off|status|reset-ap>");
        }
    } else if (cmd == "self-test") {
        runSerialSelfTest();
    } else {
        Serial.printf("Unknown command '%s' (type 'help')\n", cmd.c_str());
    }
}

void pollSerialCommands() {
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\r' || ch == '\n') {
            if (!gSerialBuffer.empty()) {
                handleSerialCommand(gSerialBuffer);
                gSerialBuffer.clear();
            }
        } else if (gSerialBuffer.size() < 128) {
            gSerialBuffer.push_back(ch);
        }
    }
}

} // namespace

void setup() {
    Serial.begin(115200);
    Serial.setDebugOutput(true);

    gStorageReady = gStorage.begin();
    if (!gStorageReady) {
        Serial.println("ERROR: StorageManager initialization failed!");
    } else {
        const auto cfg = gStorage.getConfig();
        if (!gAxes.begin(cfg)) {
            Serial.println("ERROR: AxisManager initialization failed!");
        }
        if (!gInputs.begin(cfg)) {
            Serial.println("ERROR: InputManager initialization failed!");
        }
        gInputs.setProbeCallback([](bool triggered) {
            gProbe.onProbeEdge(triggered);
        });
        if (!gIndicators.begin(cfg)) {
            Serial.println("ERROR: IndicatorManager initialization failed!");
        }
        if (!gDisplay.begin(cfg.pins)) {
            Serial.println("WARN: OLED display initialization failed!");
        }
        gUi.setConfigAppliedCallback([](const RouterLift::SystemConfig& appliedCfg) {
            abortAllSequences();
            if (!gAxes.begin(appliedCfg)) {
                Serial.println("ERROR: Failed to re-initialize AxisManager with updated kinematics!");
            } else {
                Serial.println("Axis kinematics updated and applied live.");
            }
            gController.update(gInputs.safetySnapshot());
        });
        gLastWizardDone = cfg.setupWizardDone;
        if (gUi.startSetupWizardIfNeeded()) {
            Serial.println("First-boot Setup Wizard started on OLED.");
        }
        const uint32_t nowMs = millis();
        gController.update(gInputs.safetySnapshot());
        applyLedDirectives(nowMs);
        gUi.render(nowMs);
        gLastUiRenderMs = nowMs;
        if (cfg.wifi.enabledOnBoot) {
            if (gWebServer.setEnabled(true)) {
                Serial.println("Wi-Fi Web UI starting (enabled_on_boot=true)...");
            } else {
                Serial.println("WARN: Failed to start Wi-Fi Web UI task on boot.");
            }
        }
        printBootSummary();
    }
    Serial.println("Setup complete (type 'help' for serial commands)");
}

void loop() {
    if (gStorageReady) {
        const uint32_t nowMs = millis();
        gInputs.setMenuHoldProgressEnabled(gUi.wantsMenuExitHoldBar());

        gEventBuffer.clear();
        gInputs.poll(nowMs, gEventBuffer);
        const auto safety = gInputs.safetySnapshot();
        gController.update(safety);
        gHoming.update(safety);
        const auto homingNow = gHoming.status();
        if (homingNow.state != gLastHomingState) {
            Serial.printf("[HOMING] %s (%s) | liftHomed=%d fenceHomed=%d\n",
                          RouterLift::homingSequenceStateToString(homingNow.state),
                          homingNow.message.c_str(),
                          gAxes.isHomed(RouterLift::AxisId::Lift) ? 1 : 0,
                          gAxes.isHomed(RouterLift::AxisId::Fence) ? 1 : 0);
            if (homingNow.state == RouterLift::HomingSequenceState::Succeeded) {
                Serial.printf("[HOMING] Calibrated Lift=[%.2f, %.2f] pos=%.2f mm | Fence=[%.2f, %.2f] pos=%.2f mm\n",
                              gAxes.getMinLimitMm(RouterLift::AxisId::Lift),
                              gAxes.getMaxLimitMm(RouterLift::AxisId::Lift),
                              gAxes.getPositionMm(RouterLift::AxisId::Lift),
                              gAxes.getMinLimitMm(RouterLift::AxisId::Fence),
                              gAxes.getMaxLimitMm(RouterLift::AxisId::Fence),
                              gAxes.getPositionMm(RouterLift::AxisId::Fence));
            }
            gLastHomingState = homingNow.state;
        }
        gProbe.update(safety);

        if (!gEventBuffer.empty()) {
            logSafetyEvents(gEventBuffer);
            for (const auto& ev : gEventBuffer) {
                gUi.handleEvent(ev, nowMs);
            }
        }

        applyLedDirectives(nowMs);

        const bool wizDone = gStorage.getConfig().setupWizardDone;
        if (gLastWizardDone && !wizDone && gUi.screen() != RouterLift::UiScreen::SetupWizard) {
            gUi.startSetupWizard();
        }
        gLastWizardDone = wizDone;

        if (!gEventBuffer.empty() || (nowMs - gLastUiRenderMs) >= kUiRefreshIntervalMs) {
            gUi.render(nowMs);
            gLastUiRenderMs = nowMs;
        }

        pollSerialCommands();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
}
