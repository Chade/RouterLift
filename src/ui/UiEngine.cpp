#include "UiEngine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace RouterLift {

namespace {

std::string formatFloat(float val, int decimals = 2) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, static_cast<double>(val));
    return std::string(buf);
}

std::string formatSignedMm(float val, int decimals = 1) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%+.*f mm", decimals, static_cast<double>(val));
    return std::string(buf);
}

int decimalsForStep(float stepMm) {
    if (!std::isfinite(stepMm) || stepMm <= 0.0f) {
        return 2;
    }
    double scale = 10.0;
    for (int d = 1; d <= 3; ++d, scale *= 10.0) {
        const double scaled = static_cast<double>(stepMm) * scale;
        const double nearest = std::round(scaled);
        if (nearest >= 1.0 && std::fabs(scaled - nearest) < 1e-3) {
            return d;
        }
    }
    return 3;
}

struct Xbm16 {
    uint8_t bytes[32];
};

constexpr Xbm16 makeXbm16(const char* const (&rows)[16]) {
    Xbm16 out {};
    for (int y = 0; y < 16; ++y) {
        uint8_t lo = 0;
        uint8_t hi = 0;
        for (int x = 0; x < 8; ++x) {
            if (rows[y][x] == '#') {
                lo = static_cast<uint8_t>(lo | (1U << x));
            }
            if (rows[y][8 + x] == '#') {
                hi = static_cast<uint8_t>(hi | (1U << x));
            }
        }
        out.bytes[y * 2] = lo;
        out.bytes[y * 2 + 1] = hi;
    }
    return out;
}

constexpr Xbm16 kIconHome16 = makeXbm16({
    ".......##.......",
    "......####......",
    ".....######.....",
    "....########....",
    "...##########...",
    "..############..",
    ".##############.",
    "####..####..####",
    "..############..",
    "..############..",
    "..####....####..",
    "..####....####..",
    "..####....####..",
    "..####....####..",
    "..############..",
    "................"
});

constexpr Xbm16 kIconProbe16 = makeXbm16({
    ".....######.....",
    ".....######.....",
    ".....######.....",
    ".....######.....",
    "......####......",
    "......####......",
    ".......##.......",
    "..#....##....#..",
    "...##..##..##...",
    "....########....",
    ".....######.....",
    "......####......",
    "................",
    ".##############.",
    ".##############.",
    "................"
});

constexpr Xbm16 kIconZero16 = makeXbm16({
    ".......##.......",
    ".......##.......",
    "....########....",
    "...##..##..##...",
    "..##........##..",
    "..#..........#..",
    "..#..........#..",
    "####...##...####",
    "####...##...####",
    "..#..........#..",
    "..#..........#..",
    "..##........##..",
    "...##..##..##...",
    "....########....",
    ".......##.......",
    ".......##......."
});

constexpr Xbm16 kIconSettings16 = makeXbm16({
    "......####......",
    "......####......",
    "..##.######.##..",
    "..############..",
    "...##########...",
    "...###....###...",
    "#####......#####",
    "#####......#####",
    "#####......#####",
    "#####......#####",
    "...###....###...",
    "...##########...",
    "..############..",
    "..##.######.##..",
    "......####......",
    "......####......"
});

constexpr uint32_t kWizardStepsPerRevChoices[] = {100U, 200U, 400U};
constexpr uint8_t kWizardMicrostepChoices[] = {1U, 2U, 4U, 8U, 16U, 32U, 64U, 128U};

template <typename T, size_t N>
T stepChoice(T current, int32_t delta, const T (&choices)[N]) {
    size_t bestIdx = 0;
    uint32_t bestDiff = 0xFFFFFFFFU;
    for (size_t i = 0; i < N; ++i) {
        const uint32_t diff = (current >= choices[i])
                                  ? static_cast<uint32_t>(current - choices[i])
                                  : static_cast<uint32_t>(choices[i] - current);
        if (diff < bestDiff) {
            bestDiff = diff;
            bestIdx = i;
        }
    }
    const int32_t nextIdx = std::clamp<int32_t>(
        static_cast<int32_t>(bestIdx) + delta, 0, static_cast<int32_t>(N) - 1);
    return choices[nextIdx];
}

} // namespace

UiEngine::UiEngine(IDisplayCanvas& canvas,
                   MotionController& controller,
                   HomingOrchestrator& homing,
                   ProbeOrchestrator& probe,
                   StorageManager& storage,
                   IWifiControl* wifi)
    : canvas_(canvas),
      controller_(controller),
      homing_(homing),
      probe_(probe),
      storage_(storage),
      wifi_(wifi) {}

void UiEngine::setConfigAppliedCallback(ConfigAppliedCallback cb) {
    onConfigApplied_ = std::move(cb);
}

void UiEngine::startSetupWizard() {
    wizardDraft_ = storage_.getConfig();
    wizardStep_ = 0;
    enterScreen(UiScreen::SetupWizard, 0);
}

bool UiEngine::startSetupWizardIfNeeded() {
    if (!storage_.getConfig().setupWizardDone) {
        startSetupWizard();
        return true;
    }
    return false;
}

bool UiEngine::wantsMenuExitHoldBar() const {
    return screen_ == UiScreen::QuickMenu;
}

void UiEngine::enterScreen(UiScreen next, size_t selected) {
    screen_ = next;
    selectedIndex_ = selected;
    scrollOffset_ = 0;
    holdActive_ = false;
    holdProgressPct_ = 0;
}

void UiEngine::showToast(const std::string& msg, uint32_t nowMs, uint32_t durationMs) {
    const uint32_t effectiveMs = (durationMs > 0U)
                                     ? durationMs
                                     : storage_.getConfig().ui.toastDurationMs;
    toastText_ = msg;
    toastExpireMs_ = nowMs + effectiveMs;
}

void UiEngine::recordSpindleBlock(uint32_t nowMs) {
    hasSpindleBlock_ = true;
    lastSpindleBlockMs_ = nowMs;
}

void UiEngine::notifyBlockReason(BlockReason reason, uint32_t nowMs) {
    if (reason == BlockReason::None) {
        return;
    }
    if (reason == BlockReason::SpindleRunning) {
        recordSpindleBlock(nowMs);
    }
    showToast(blockReasonToString(reason), nowMs);
}

void UiEngine::openNumberEditor(const std::string& title,
                                const std::string& unit,
                                float initialValue,
                                float step,
                                float minVal,
                                float maxVal,
                                UiScreen returnScreen,
                                std::function<bool(float, std::string&)> onCommit) {
    editorTitle_ = title;
    editorUnit_ = unit;
    editorValue_ = std::clamp(initialValue, minVal, maxVal);
    editorStep_ = step;
    editorMin_ = minVal;
    editorMax_ = maxVal;
    editorReturnScreen_ = returnScreen;
    editorOnCommit_ = std::move(onCommit);
    enterScreen(UiScreen::NumberEditor, 0);
}

void UiEngine::openConfirmDialog(const std::string& title,
                                 const std::string& line1,
                                 const std::string& line2,
                                 UiScreen returnScreen,
                                 std::function<void()> onConfirm,
                                 std::function<void()> onCancel) {
    confirmTitle_ = title;
    confirmLine1_ = line1;
    confirmLine2_ = line2;
    confirmYes_ = false; // Default to No for safety.
    confirmReturnScreen_ = returnScreen;
    confirmOnYes_ = std::move(onConfirm);
    confirmOnCancel_ = std::move(onCancel);
    enterScreen(UiScreen::ConfirmDialog, 0);
}

UiScreen UiEngine::parentScreenFor(UiScreen s) const {
    switch (s) {
        case UiScreen::TopMenu:
            return UiScreen::QuickMenu;
        case UiScreen::PresetsMenu:
        case UiScreen::ZeroMenu:
        case UiScreen::ToolsMenu:
        case UiScreen::SettingsMenu:
        case UiScreen::InputTestMenu:
            return UiScreen::TopMenu;
        case UiScreen::PresetDeleteMenu:
            return UiScreen::PresetsMenu;
        case UiScreen::ToolSelectMenu:
        case UiScreen::ToolDeleteMenu:
            return UiScreen::ToolsMenu;
        case UiScreen::WifiMenu:
            return UiScreen::SettingsMenu;
        case UiScreen::NumberEditor:
            return editorReturnScreen_;
        case UiScreen::ConfirmDialog:
            return confirmReturnScreen_;
        default:
            return UiScreen::MainOperating;
    }
}

uint16_t UiEngine::softKeyBarHeight() const {
    return static_cast<uint16_t>(canvas_.lineHeight(FontSize::Small) + 4);
}

size_t UiEngine::visibleListRows() const {
    const uint16_t headerH = canvas_.lineHeight(FontSize::Small) + 3;
    const uint16_t footerH = softKeyBarHeight() + 1;
    const uint16_t rowH = canvas_.lineHeight(FontSize::Small) + 1;
    const uint16_t usableH = (canvas_.height() > headerH + footerH)
                                 ? (canvas_.height() - headerH - footerH)
                                 : rowH;
    return std::max<size_t>(1, usableH / rowH);
}

void UiEngine::renderSoftKeys(const char* leftLabel,
                              const char* rightLabel,
                              bool leftInverted,
                              bool rightInverted) {
    const uint16_t w = canvas_.width();
    const uint16_t h = canvas_.height();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const int16_t barH = static_cast<int16_t>(softKeyBarHeight());
    const int16_t barY = static_cast<int16_t>(h > static_cast<uint16_t>(barH) ? h - barH : 0);

    constexpr int16_t kGap = 2;
    const int16_t leftW = static_cast<int16_t>(w > kGap ? (w - kGap) / 2 : w / 2);
    const int16_t rightX = static_cast<int16_t>(leftW + kGap);
    const int16_t rightW = static_cast<int16_t>(w > static_cast<uint16_t>(rightX) ? w - rightX : 0);

    canvas_.setDrawColor(0);
    canvas_.drawBox(0, barY, static_cast<int16_t>(w), barH);
    canvas_.setDrawColor(1);

    auto drawKey = [&](int16_t x, int16_t bw, const char* label, bool inverted) {
        if (bw <= 0) {
            return;
        }
        if (inverted) {
            canvas_.setDrawColor(1);
            canvas_.drawBox(x, barY, bw, barH);
            canvas_.setDrawColor(0);
        } else {
            canvas_.setDrawColor(1);
            canvas_.drawFrame(x, barY, bw, barH);
        }
        if (label && label[0] != '\0') {
            const uint16_t tw = canvas_.textWidth(FontSize::Small, label);
            const int16_t tx = static_cast<int16_t>(
                x + (bw > static_cast<int16_t>(tw) ? (bw - static_cast<int16_t>(tw)) / 2 : 1));
            const int16_t ty = static_cast<int16_t>(
                barY + (barH > static_cast<int16_t>(smallH) ? (barH - static_cast<int16_t>(smallH)) / 2 : 1));
            canvas_.drawText(tx, ty, FontSize::Small, label);
        }
        canvas_.setDrawColor(1);
    };

    drawKey(0, leftW, leftLabel, leftInverted);
    drawKey(rightX, rightW, rightLabel, rightInverted);
}

void UiEngine::adjustScroll(size_t itemCount, size_t visibleRows) {
    if (itemCount == 0) {
        selectedIndex_ = 0;
        scrollOffset_ = 0;
        return;
    }
    if (selectedIndex_ >= itemCount) {
        selectedIndex_ = itemCount - 1;
    }
    if (selectedIndex_ < scrollOffset_) {
        scrollOffset_ = selectedIndex_;
    } else if (selectedIndex_ >= scrollOffset_ + visibleRows) {
        scrollOffset_ = selectedIndex_ - visibleRows + 1;
    }
}

void UiEngine::handleEvent(const InputEvent& ev, uint32_t nowMs) {
    const SystemStatusSnapshot snap = controller_.snapshot();
    if (!snap.recalibratePromptPending) {
        recalPromptHandled_ = false;
    }

    if (ev.type == InputEventType::SpindleStarted) {
        showToast("Spindle RUNNING", nowMs);
        return;
    }

    // Highest-priority E-Stop modal handling (InputTestMenu stays visible so user can inspect inputs)
    if (snap.state == SystemState::Estop && screen_ != UiScreen::InputTestMenu) {
        if (ev.type == InputEventType::ButtonShortPress && ev.button == ButtonId::EncoderSw) {
            const BlockReason reason = controller_.acknowledgeEstopClear(false);
            if (reason != BlockReason::None) {
                notifyBlockReason(reason, nowMs);
            } else {
                showToast("E-Stop cleared", nowMs);
            }
        }
        return;
    }

    // Active Homing or Probing sequence: only Pause/Resume or Abort are allowed.
    if (homing_.isActive() || probe_.isActive()) {
        if (ev.type == InputEventType::ButtonShortPress && ev.button == ButtonId::MenuBack) {
            homing_.abort();
            probe_.abort();
            controller_.abortMotion();
            showToast("Sequence aborted", nowMs);
        } else if (ev.type == InputEventType::ButtonShortPress &&
                   ev.button == ButtonId::EncoderSw &&
                   probe_.isActive()) {
            controller_.togglePauseResume();
        }
        return;
    }

    switch (screen_) {
        case UiScreen::MainOperating:
            handleMainEvent(ev, snap, nowMs);
            break;
        case UiScreen::QuickMenu:
            handleQuickMenuEvent(ev, nowMs);
            break;
        case UiScreen::TopMenu:
            handleTopMenuEvent(ev, nowMs);
            break;
        case UiScreen::PresetsMenu:
        case UiScreen::PresetDeleteMenu:
        case UiScreen::ZeroMenu:
        case UiScreen::ToolsMenu:
        case UiScreen::ToolSelectMenu:
        case UiScreen::ToolDeleteMenu:
        case UiScreen::SettingsMenu:
        case UiScreen::WifiMenu:
            handleListMenuEvent(ev, parentScreenFor(screen_), nowMs);
            break;
        case UiScreen::InputTestMenu:
            handleInputTestEvent(ev, snap, nowMs);
            break;
        case UiScreen::SetupWizard:
            handleSetupWizardEvent(ev, nowMs);
            break;
        case UiScreen::NumberEditor:
            handleNumberEditorEvent(ev, nowMs);
            break;
        case UiScreen::ConfirmDialog:
            handleConfirmDialogEvent(ev);
            break;
        case UiScreen::RecalibratePrompt:
            handleRecalibratePromptEvent(ev, nowMs);
            break;
    }
}

void UiEngine::handleMainEvent(const InputEvent& ev, const SystemStatusSnapshot& snap, uint32_t nowMs) {
    const bool movingOrPaused = (snap.state == SystemState::Moving || snap.state == SystemState::Paused);

    if (movingOrPaused) {
        if (ev.type == InputEventType::ButtonShortPress && ev.button == ButtonId::EncoderSw) {
            controller_.togglePauseResume();
        } else if (ev.type == InputEventType::ButtonShortPress && ev.button == ButtonId::MenuBack) {
            controller_.abortMotion();
            showToast("Move aborted", nowMs);
        }
        return;
    }

    switch (ev.type) {
        case InputEventType::EncoderDelta: {
            const BlockReason reason = controller_.handleEncoderDelta(ev.value);
            if (reason != BlockReason::None) {
                notifyBlockReason(reason, nowMs);
            }
            break;
        }
        case InputEventType::ButtonShortPress:
            if (ev.button == ButtonId::EncoderSw) {
                if (snap.controlMode == ControlMode::Relative) {
                    const JogAccuracy acc = controller_.toggleJogAccuracy();
                    showToast(std::string("Step: ") + jogAccuracyToString(acc), nowMs);
                } else {
                    const BlockReason reason = controller_.executeAbsoluteTarget();
                    if (reason != BlockReason::None) {
                        notifyBlockReason(reason, nowMs);
                    }
                }
            } else if (ev.button == ButtonId::MenuBack) {
                enterScreen(UiScreen::QuickMenu, 0);
            } else if (ev.button == ButtonId::AxisSwap) {
                const AxisId next = controller_.toggleActiveAxis();
                showToast(std::string("Axis: ") + axisIdToString(next), nowMs);
            } else if (ev.button == ButtonId::Zero) {
                controller_.setActiveAxisWorkZeroHere();
                showToast(std::string(axisIdToString(snap.activeAxis)) + " Work Zero", nowMs);
            }
            break;
        case InputEventType::ButtonLongPress:
            if (ev.button == ButtonId::EncoderSw) {
                ControlMode mode = ControlMode::Relative;
                const BlockReason reason = controller_.toggleControlMode(&mode);
                if (reason == BlockReason::AxisNotHomed) {
                    showToast(std::string(axisIdToString(snap.activeAxis)) + " not homed", nowMs);
                } else if (reason != BlockReason::None) {
                    notifyBlockReason(reason, nowMs);
                } else {
                    showToast(std::string(axisIdToString(snap.activeAxis)) + " -> " +
                                  controlModeToString(mode),
                              nowMs);
                }
            } else if (ev.button == ButtonId::Zero) {
                if (snap.activeAxis == AxisId::Lift) {
                    if (!snap.liftRealZeroSet) {
                        controller_.setLiftRealZeroHere();
                        showToast("Real Zero set", nowMs);
                    } else {
                        controller_.recallLiftRealZero();
                        showToast("Table Zero active", nowMs);
                    }
                } else {
                    controller_.recallFenceBaseRef();
                    showToast("Fence Ref active", nowMs);
                }
            }
            break;
        default:
            break;
    }
}

std::vector<UiEngine::QuickTileItem> UiEngine::buildQuickMenuItems(uint32_t nowMs) {
    // Clockwise order for 4 tiles: 0=Upper-Left, 1=Upper-Right, 2=Lower-Right, 3=Lower-Left
    std::vector<QuickTileItem> items;
    items.push_back({
        "Home",
        "Home",
        kIconHome16.bytes,
        [this, nowMs]() {
            const BlockReason r = homing_.startHomeAxis(controller_.snapshot().activeAxis);
            if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
            } else {
                enterScreen(UiScreen::MainOperating, 0);
            }
        }
    });
    items.push_back({
        "Probe",
        "Probe",
        kIconProbe16.bytes,
        [this, nowMs]() {
            const BlockReason r = probe_.requestProbe();
            if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
                return;
            }
            openConfirmDialog(
                "Auto-Probe",
                "Router OFF & block",
                "clear above bit?",
                UiScreen::QuickMenu,
                [this, nowMs]() {
                    const BlockReason sr = probe_.confirmAndStart();
                    if (sr != BlockReason::None) {
                        notifyBlockReason(sr, nowMs);
                    } else {
                        enterScreen(UiScreen::MainOperating, 0);
                    }
                },
                [this]() { probe_.cancelPendingConfirm(); });
        }
    });
    items.push_back({
        "Menu",
        "Settings",
        kIconSettings16.bytes,
        [this]() { enterScreen(UiScreen::TopMenu, 0); }
    });
    items.push_back({
        "Zero",
        "RealZero",
        kIconZero16.bytes,
        [this, nowMs]() {
            controller_.setLiftRealZeroHere();
            enterScreen(UiScreen::MainOperating, 0);
            showToast("Real Zero set", nowMs);
        }
    });
    return items;
}

void UiEngine::handleQuickMenuEvent(const InputEvent& ev, uint32_t nowMs) {
    switch (ev.type) {
        case InputEventType::ButtonHoldStart:
            if (ev.button == ButtonId::MenuBack) {
                holdActive_ = true;
                holdProgressPct_ = 0;
                toastText_.clear();
                toastExpireMs_ = 0;
            }
            break;
        case InputEventType::ButtonHoldProgress:
            if (ev.button == ButtonId::MenuBack) {
                holdActive_ = true;
                holdProgressPct_ = ev.progressPct;
            }
            break;
        case InputEventType::ButtonHoldCancel:
            if (ev.button == ButtonId::MenuBack) {
                holdActive_ = false;
                holdProgressPct_ = 0;
            }
            break;
        case InputEventType::ButtonLongPress:
            if (ev.button == ButtonId::MenuBack) {
                toastText_.clear();
                toastExpireMs_ = 0;
                enterScreen(UiScreen::MainOperating, 0);
            }
            break;
        case InputEventType::ButtonShortPress:
            if (ev.button == ButtonId::MenuBack) {
                showToast("Hold Back to exit", nowMs);
                return;
            }
            if (ev.button == ButtonId::AxisSwap) {
                const AxisId next = controller_.toggleActiveAxis();
                showToast(std::string("Axis: ") + axisIdToString(next), nowMs);
                return;
            }
            if (ev.button == ButtonId::EncoderSw) {
                auto items = buildQuickMenuItems(nowMs);
                if (!items.empty() && selectedIndex_ < items.size() && items[selectedIndex_].onSelect) {
                    items[selectedIndex_].onSelect();
                }
            }
            break;
        case InputEventType::EncoderDelta: {
            const auto items = buildQuickMenuItems(nowMs);
            if (!items.empty() && ev.value != 0) {
                const int32_t n = static_cast<int32_t>(items.size());
                int32_t next = (static_cast<int32_t>(selectedIndex_) + ev.value) % n;
                if (next < 0) {
                    next += n;
                }
                selectedIndex_ = static_cast<size_t>(next);
            }
            break;
        }
        default:
            break;
    }
}

void UiEngine::handleTopMenuEvent(const InputEvent& ev, uint32_t nowMs) {
    handleListMenuEvent(ev, UiScreen::QuickMenu, nowMs);
}

void UiEngine::handleListMenuEvent(const InputEvent& ev, UiScreen backScreen, uint32_t nowMs) {
    auto items = buildActiveMenuItems(nowMs);
    if (ev.type == InputEventType::EncoderDelta && !items.empty()) {
        const int32_t count = static_cast<int32_t>(items.size());
        int32_t next = static_cast<int32_t>(selectedIndex_) + ev.value;
        next = std::clamp<int32_t>(next, 0, count - 1);
        selectedIndex_ = static_cast<size_t>(next);
        adjustScroll(items.size(), visibleListRows());
        return;
    }

    if (ev.type == InputEventType::ButtonShortPress) {
        if (ev.button == ButtonId::MenuBack) {
            enterScreen(backScreen, 0);
        } else if (ev.button == ButtonId::EncoderSw && selectedIndex_ < items.size()) {
            if (items[selectedIndex_].onSelect) {
                items[selectedIndex_].onSelect();
            }
        } else if (ev.button == ButtonId::AxisSwap) {
            const AxisId next = controller_.toggleActiveAxis();
            if (screen_ == UiScreen::PresetsMenu || screen_ == UiScreen::PresetDeleteMenu) {
                selectedIndex_ = 0;
                scrollOffset_ = 0;
            }
            showToast(std::string("Axis: ") + axisIdToString(next), nowMs);
        }
    }
}

void UiEngine::handleNumberEditorEvent(const InputEvent& ev, uint32_t nowMs) {
    if (ev.type == InputEventType::EncoderDelta) {
        editorValue_ = std::clamp(editorValue_ + (static_cast<float>(ev.value) * editorStep_),
                                  editorMin_, editorMax_);
        return;
    }
    if (ev.type == InputEventType::ButtonShortPress) {
        if (ev.button == ButtonId::MenuBack) {
            enterScreen(editorReturnScreen_, 0);
        } else if (ev.button == ButtonId::EncoderSw) {
            std::string err;
            if (!editorOnCommit_ || editorOnCommit_(editorValue_, err)) {
                enterScreen(editorReturnScreen_, 0);
            } else {
                showToast(err.empty() ? "Invalid value" : err, nowMs);
            }
        }
    }
}

void UiEngine::handleConfirmDialogEvent(const InputEvent& ev) {
    if (ev.type == InputEventType::EncoderDelta) {
        confirmYes_ = !confirmYes_;
        return;
    }
    if (ev.type == InputEventType::ButtonShortPress) {
        if (ev.button == ButtonId::MenuBack || (ev.button == ButtonId::EncoderSw && !confirmYes_)) {
            auto onCancel = std::move(confirmOnCancel_);
            enterScreen(confirmReturnScreen_, 0);
            if (onCancel) onCancel();
        } else if (ev.button == ButtonId::EncoderSw && confirmYes_) {
            auto onYes = std::move(confirmOnYes_);
            enterScreen(confirmReturnScreen_, 0);
            if (onYes) onYes();
        }
    }
}

void UiEngine::handleRecalibratePromptEvent(const InputEvent& ev, uint32_t nowMs) {
    if (ev.type == InputEventType::EncoderDelta) {
        int32_t next = static_cast<int32_t>(selectedIndex_) + ev.value;
        selectedIndex_ = static_cast<size_t>(std::clamp<int32_t>(next, 0, 2));
        return;
    }
    if (ev.type == InputEventType::ButtonShortPress) {
        if (ev.button == ButtonId::MenuBack) {
            recalPromptHandled_ = true;
            controller_.dismissRecalibratePrompt();
            enterScreen(UiScreen::MainOperating, 0);
            return;
        }
        if (ev.button == ButtonId::EncoderSw) {
            recalPromptHandled_ = true;
            if (selectedIndex_ == 0) {
                controller_.dismissRecalibratePrompt();
                enterScreen(UiScreen::MainOperating, 0);
            } else if (selectedIndex_ == 1) {
                controller_.setLiftRealZeroHere();
                enterScreen(UiScreen::MainOperating, 0);
                showToast("Table Zero set", nowMs);
            } else {
                controller_.dismissRecalibratePrompt();
                const BlockReason r = probe_.requestProbe();
                if (r != BlockReason::None) {
                    enterScreen(UiScreen::MainOperating, 0);
                    notifyBlockReason(r, nowMs);
                } else {
                    openConfirmDialog(
                        "Auto-Probe",
                        "Router OFF & block",
                        "clear above bit?",
                        UiScreen::MainOperating,
                        [this, nowMs]() {
                            const BlockReason startRes = probe_.confirmAndStart();
                            if (startRes != BlockReason::None) {
                                notifyBlockReason(startRes, nowMs);
                            }
                        },
                        [this]() { probe_.cancelPendingConfirm(); });
                }
            }
        }
    }
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildActiveMenuItems(uint32_t nowMs) {
    switch (screen_) {
        case UiScreen::TopMenu:          return buildTopMenuItems(nowMs);
        case UiScreen::PresetsMenu:      return buildPresetsMenuItems(nowMs);
        case UiScreen::PresetDeleteMenu: return buildPresetDeleteItems(nowMs);
        case UiScreen::ZeroMenu:         return buildZeroMenuItems(nowMs);
        case UiScreen::ToolsMenu:        return buildToolsMenuItems(nowMs);
        case UiScreen::ToolSelectMenu:   return buildToolSelectItems(nowMs);
        case UiScreen::ToolDeleteMenu:   return buildToolDeleteItems(nowMs);
        case UiScreen::SettingsMenu:     return buildSettingsMenuItems(nowMs);
        case UiScreen::WifiMenu:         return buildWifiMenuItems(nowMs);
        case UiScreen::InputTestMenu:    return buildInputTestItems(nowMs);
        default:                         return {};
    }
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildTopMenuItems(uint32_t nowMs) {
    const auto snap = controller_.snapshot();
    std::vector<MenuActionItem> items;
    items.push_back({
        std::string("Axis: ") + axisIdToString(snap.activeAxis),
        [this, nowMs]() {
            const AxisId next = controller_.toggleActiveAxis();
            showToast(std::string("Axis -> ") + axisIdToString(next), nowMs);
        }
    });
    items.push_back({
        std::string("Mode: ") + controlModeToString(snap.controlMode),
        [this, snap, nowMs]() {
            ControlMode mode = ControlMode::Relative;
            const BlockReason r = controller_.toggleControlMode(&mode);
            if (r == BlockReason::AxisNotHomed) {
                showToast(std::string(axisIdToString(snap.activeAxis)) + " not homed", nowMs);
            } else if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
            } else {
                showToast(std::string("Mode -> ") + controlModeToString(mode), nowMs);
            }
        }
    });
    items.push_back({
        std::string("Presets (") + axisIdToString(snap.activeAxis) + ")",
        [this]() { enterScreen(UiScreen::PresetsMenu, 0); }
    });
    items.push_back({
        "Zero & Calibrate",
        [this]() { enterScreen(UiScreen::ZeroMenu, 0); }
    });
    items.push_back({
        "Tools & Change",
        [this]() { enterScreen(UiScreen::ToolsMenu, 0); }
    });
    items.push_back({
        "Settings",
        [this]() { enterScreen(UiScreen::SettingsMenu, 0); }
    });
    items.push_back({
        "Input Test",
        [this]() { enterScreen(UiScreen::InputTestMenu, 0); }
    });
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildPresetsMenuItems(uint32_t nowMs) {
    const auto snap = controller_.snapshot();
    const AxisId axis = snap.activeAxis;
    const auto presets = storage_.getPresets(axis);
    std::vector<MenuActionItem> items;

    for (const auto& p : presets) {
        const std::string name = p.name;
        items.push_back({
            name + " (" + formatFloat(p.positionMm, 1) + ")",
            [this, axis, name, nowMs]() {
                const BlockReason r = controller_.recallPreset(axis, name);
                if (r != BlockReason::None) {
                    notifyBlockReason(r, nowMs);
                } else {
                    enterScreen(UiScreen::MainOperating, 0);
                }
            }
        });
    }

    items.push_back({
        "+ Save Current Pos",
        [this, axis, nowMs]() {
            std::string candidate;
            for (int n = 1; n <= 99; ++n) {
                candidate = "Preset " + std::to_string(n);
                if (!storage_.findPresetByName(axis, candidate).has_value()) {
                    break;
                }
            }
            std::string err;
            if (controller_.saveCurrentPositionAsPreset(axis, candidate, &err)) {
                showToast("Saved " + candidate, nowMs);
            } else {
                showToast(err.empty() ? "Save failed" : err, nowMs);
            }
        }
    });

    if (!presets.empty()) {
        items.push_back({
            "Delete Preset...",
            [this]() { enterScreen(UiScreen::PresetDeleteMenu, 0); }
        });
    }
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildPresetDeleteItems(uint32_t nowMs) {
    const AxisId axis = controller_.snapshot().activeAxis;
    const auto presets = storage_.getPresets(axis);
    std::vector<MenuActionItem> items;
    for (const auto& p : presets) {
        const std::string name = p.name;
        items.push_back({
            "Del: " + name,
            [this, axis, name, nowMs]() {
                storage_.removePreset(axis, name);
                showToast("Deleted " + name, nowMs);
                enterScreen(UiScreen::PresetsMenu, 0);
            }
        });
    }
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildZeroMenuItems(uint32_t nowMs) {
    std::vector<MenuActionItem> items;
    items.push_back({
        "Home Lift",
        [this, nowMs]() {
            const BlockReason r = homing_.startHomeAxis(AxisId::Lift);
            if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
            } else {
                enterScreen(UiScreen::MainOperating, 0);
            }
        }
    });
    items.push_back({
        "Home Fence",
        [this, nowMs]() {
            const BlockReason r = homing_.startHomeAxis(AxisId::Fence);
            if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
            } else {
                enterScreen(UiScreen::MainOperating, 0);
            }
        }
    });
    items.push_back({
        "Home Both Axes",
        [this, nowMs]() {
            const BlockReason r = homing_.startHomeBoth();
            if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
            } else {
                enterScreen(UiScreen::MainOperating, 0);
            }
        }
    });
    items.push_back({
        "Auto Tool Probe",
        [this, nowMs]() {
            const BlockReason r = probe_.requestProbe();
            if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
                return;
            }
            openConfirmDialog(
                "Auto-Probe",
                "Router OFF & block",
                "clear above bit?",
                UiScreen::ZeroMenu,
                [this, nowMs]() {
                    const BlockReason sr = probe_.confirmAndStart();
                    if (sr != BlockReason::None) {
                        notifyBlockReason(sr, nowMs);
                    } else {
                        enterScreen(UiScreen::MainOperating, 0);
                    }
                },
                [this]() { probe_.cancelPendingConfirm(); });
        }
    });
    items.push_back({
        "Set Real Zero (Tbl=0)",
        [this, nowMs]() {
            controller_.setLiftRealZeroHere();
            showToast("Real Zero set", nowMs);
        }
    });
    items.push_back({
        "Recall Real Zero",
        [this, nowMs]() {
            if (controller_.snapshot().activeAxis == AxisId::Lift) {
                controller_.recallLiftRealZero();
                showToast("Table Zero active", nowMs);
            } else {
                controller_.recallFenceBaseRef();
                showToast("Fence Ref active", nowMs);
            }
        }
    });
    items.push_back({
        "Set Temp Work Zero",
        [this, nowMs]() {
            controller_.setActiveAxisWorkZeroHere();
            showToast("Work Zero set", nowMs);
        }
    });
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildToolsMenuItems(uint32_t nowMs) {
    const auto snap = controller_.snapshot();
    const auto tools = storage_.getTools();
    std::vector<MenuActionItem> items;

    items.push_back({
        std::string("Tool: ") + (snap.activeTool ? snap.activeTool->name : "None"),
        [this]() { enterScreen(UiScreen::ToolSelectMenu, 0); }
    });
    items.push_back({
        std::string("Fence Ref: ") + fenceRefModeToTag(snap.fenceRefMode),
        [this, nowMs]() {
            if (!controller_.snapshot().activeTool.has_value()) {
                showToast("Select a tool first", nowMs);
                return;
            }
            const FenceRefMode mode = controller_.toggleFenceRefMode();
            showToast(std::string("Ref -> ") +
                          ((mode == FenceRefMode::SpindleCenter) ? "Center" : "Outer Dia"),
                      nowMs);
        }
    });
    items.push_back({
        "Tool Change Pos",
        [this, nowMs]() {
            const BlockReason r = controller_.goToToolChangePosition();
            if (r != BlockReason::None) {
                notifyBlockReason(r, nowMs);
            } else {
                enterScreen(UiScreen::MainOperating, 0);
            }
        }
    });
    items.push_back({
        "+ Add Tool (mm)",
        [this, nowMs]() {
            openNumberEditor(
                "New Tool Dia",
                "mm",
                6.0f,
                0.5f,
                0.5f,
                100.0f,
                UiScreen::ToolsMenu,
                [this, nowMs](float val, std::string& err) {
                    const std::string name = formatFloat(val, 1) + "mm Bit";
                    const bool ok = storage_.addTool(name, val, nullptr, &err);
                    if (ok) {
                        showToast("Added " + name, nowMs);
                    }
                    return ok;
                });
        }
    });
    if (!tools.empty()) {
        items.push_back({
            "Delete Tool...",
            [this]() { enterScreen(UiScreen::ToolDeleteMenu, 0); }
        });
    }
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildToolSelectItems(uint32_t nowMs) {
    const auto tools = storage_.getTools();
    std::vector<MenuActionItem> items;
    items.push_back({
        "None (Center)",
        [this, nowMs]() {
            controller_.clearActiveTool();
            showToast("Tool cleared", nowMs);
            enterScreen(UiScreen::ToolsMenu, 0);
        }
    });
    for (const auto& t : tools) {
        const uint32_t id = t.id;
        const std::string label = t.name + " (" + formatFloat(t.diameterMm, 1) + ")";
        items.push_back({
            label,
            [this, id, nowMs]() {
                controller_.selectToolById(id);
                showToast("Tool selected", nowMs);
                enterScreen(UiScreen::ToolsMenu, 0);
            }
        });
    }
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildToolDeleteItems(uint32_t nowMs) {
    const auto tools = storage_.getTools();
    std::vector<MenuActionItem> items;
    for (const auto& t : tools) {
        const uint32_t id = t.id;
        const std::string name = t.name;
        items.push_back({
            "Del: " + name,
            [this, id, name, nowMs]() {
                const auto active = controller_.snapshot().activeTool;
                storage_.removeTool(id);
                if (active && active->id == id) {
                    controller_.clearActiveTool();
                }
                showToast("Deleted " + name, nowMs);
                enterScreen(UiScreen::ToolsMenu, 0);
            }
        });
    }
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildSettingsMenuItems(uint32_t nowMs) {
    const SystemConfig cfg = storage_.getConfig();
    std::vector<MenuActionItem> items;

    auto addFloatSetting = [this, &items, nowMs](const std::string& label,
                                                 const std::string& title,
                                                 float current,
                                                 float step,
                                                 float minVal,
                                                 float maxVal,
                                                 std::function<void(SystemConfig&, float)> setter) {
        items.push_back({
            label,
            [this, title, current, step, minVal, maxVal, setter, nowMs]() {
                openNumberEditor(title, "mm", current, step, minVal, maxVal,
                    UiScreen::SettingsMenu,
                    [this, setter, nowMs](float v, std::string& err) {
                        SystemConfig next = storage_.getConfig();
                        setter(next, v);
                        const ValidationResult vr = storage_.updateConfig(next);
                        if (!vr.ok) {
                            err = vr.errors.empty() ? "Invalid config" : vr.errors.front();
                            return false;
                        }
                        showToast("Setting saved", nowMs);
                        return true;
                    });
            }
        });
    };

    auto addBoolSetting = [this, &items, nowMs](const std::string& label,
                                                const char* okToast,
                                                std::function<void(SystemConfig&)> toggler) {
        items.push_back({
            label,
            [this, okToast, toggler, nowMs]() {
                SystemConfig next = storage_.getConfig();
                toggler(next);
                const auto vr = storage_.updateConfig(next);
                showToast(vr.ok ? okToast : "Save failed", nowMs);
            }
        });
    };

    addFloatSetting("Coarse: " + formatFloat(cfg.ui.coarseStepMm, 2) + "mm",
                    "Coarse Step", cfg.ui.coarseStepMm, 0.5f, 0.1f, 20.0f,
                    [](SystemConfig& c, float v) { c.ui.coarseStepMm = v; });

    addFloatSetting("Fine: " + formatFloat(cfg.ui.fineStepMm, 2) + "mm",
                    "Fine Step", cfg.ui.fineStepMm, 0.05f,
                    std::max(0.01f, cfg.ui.ultrafineStepMm), cfg.ui.coarseStepMm,
                    [](SystemConfig& c, float v) { c.ui.fineStepMm = v; });

    addFloatSetting("Ultrafine: " + formatFloat(cfg.ui.ultrafineStepMm,
                                                std::max(2, decimalsForStep(cfg.ui.ultrafineStepMm))) + "mm",
                    "Ultrafine Step", cfg.ui.ultrafineStepMm, 0.01f, 0.01f, cfg.ui.fineStepMm,
                    [](SystemConfig& c, float v) { c.ui.ultrafineStepMm = v; });

    items.push_back({
        "Toast: " + formatFloat(static_cast<float>(cfg.ui.toastDurationMs) / 1000.0f, 1) + "s",
        [this, cfg, nowMs]() {
            openNumberEditor(
                "Toast Timeout", "s",
                static_cast<float>(cfg.ui.toastDurationMs) / 1000.0f,
                0.25f, 0.25f, 10.0f,
                UiScreen::SettingsMenu,
                [this, nowMs](float v, std::string& err) {
                    SystemConfig next = storage_.getConfig();
                    next.ui.toastDurationMs = static_cast<uint32_t>(std::lround(v * 1000.0f));
                    const ValidationResult vr = storage_.updateConfig(next);
                    if (!vr.ok) {
                        err = vr.errors.empty() ? "Invalid config" : vr.errors.front();
                        return false;
                    }
                    showToast("Setting saved", nowMs);
                    return true;
                });
        }
    });

    addBoolSetting(std::string("Lift BL: ") + (cfg.lift.backlash.enabled ? "ON" : "OFF"),
                   "Lift BL toggled",
                   [](SystemConfig& c) { c.lift.backlash.enabled = !c.lift.backlash.enabled; });

    addFloatSetting("Lift BL: " + formatFloat(cfg.lift.backlash.overshootMm, 2) + "mm",
                    "Lift Overshoot", cfg.lift.backlash.overshootMm, 0.1f, 0.0f, 10.0f,
                    [](SystemConfig& c, float v) { c.lift.backlash.overshootMm = v; });

    addBoolSetting(std::string("Fence BL: ") + (cfg.fence.backlash.enabled ? "ON" : "OFF"),
                   "Fence BL toggled",
                   [](SystemConfig& c) { c.fence.backlash.enabled = !c.fence.backlash.enabled; });

    addFloatSetting("Fence BL: " + formatFloat(cfg.fence.backlash.overshootMm, 2) + "mm",
                    "Fence Overshoot", cfg.fence.backlash.overshootMm, 0.1f, 0.0f, 10.0f,
                    [](SystemConfig& c, float v) { c.fence.backlash.overshootMm = v; });

    addFloatSetting("Probe Offset: " + formatFloat(cfg.probe.offsetMm, 1),
                    "Probe Offset", cfg.probe.offsetMm, 0.5f, -50.0f, 100.0f,
                    [](SystemConfig& c, float v) { c.probe.offsetMm = v; });

    addFloatSetting("Probe Retract: " + formatFloat(cfg.probe.retractMm, 1),
                    "Probe Retract", cfg.probe.retractMm, 0.5f, 0.0f, 50.0f,
                    [](SystemConfig& c, float v) { c.probe.retractMm = v; });

    addFloatSetting("Fence Safe: " + formatFloat(cfg.fence.safePosMm, 1),
                    "Fence Safe Pos", cfg.fence.safePosMm, 1.0f, cfg.fence.minMm, cfg.fence.maxMm,
                    [](SystemConfig& c, float v) { c.fence.safePosMm = v; });

    addBoolSetting(std::string("Spindle Blk Jog: ") +
                       (cfg.safety.blockJogWhileSpindleRunning ? "ON" : "OFF"),
                   "Safety updated",
                   [](SystemConfig& c) {
                       c.safety.blockJogWhileSpindleRunning = !c.safety.blockJogWhileSpindleRunning;
                   });

    items.push_back({
        "Wi-Fi & Web UI...",
        [this]() { enterScreen(UiScreen::WifiMenu, 0); }
    });

    items.push_back({
        "Reset Defaults",
        [this, nowMs]() {
            openConfirmDialog(
                "Reset Config?",
                "Restore default",
                "settings?",
                UiScreen::SettingsMenu,
                [this, nowMs]() {
                    if (storage_.resetConfigToDefaults()) {
                        startSetupWizard();
                        showToast("Defaults restored", nowMs);
                    } else {
                        showToast("Reset failed", nowMs);
                    }
                });
        }
    });

    items.push_back({
        "Setup Wizard",
        [this]() { startSetupWizard(); }
    });
    return items;
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildWifiMenuItems(uint32_t nowMs) {
    const SystemConfig cfg = storage_.getConfig();
    std::vector<MenuActionItem> items;

    if (wifi_) {
        const WifiRuntimeStatus st = wifi_->status();
        items.push_back({
            std::string("WiFi: ") + (st.enabled ? "ON" : "OFF"),
            [this, nowMs]() {
                const bool target = !wifi_->isEnabled();
                if (wifi_->setEnabled(target)) {
                    showToast(target ? "WiFi starting..." : "WiFi stopped", nowMs);
                } else {
                    showToast("WiFi failed", nowMs);
                }
            }
        });
        if (st.enabled && !st.ip.empty()) {
            items.push_back({
                "IP: " + st.ip,
                [this, st, nowMs]() { showToast("http://" + st.ip, nowMs); }
            });
        }
        if (st.enabled && !st.ssid.empty()) {
            items.push_back({
                "SSID: " + st.ssid,
                [this, st, nowMs]() { showToast(st.ssid, nowMs); }
            });
        }
        items.push_back({
            "Mode: " + st.mode,
            [this, st, nowMs]() {
                if (!st.enabled) {
                    showToast("WiFi is OFF", nowMs);
                } else if (!st.ip.empty()) {
                    showToast("http://" + st.ip, nowMs);
                } else {
                    showToast("WiFi starting...", nowMs);
                }
            }
        });
    }

    items.push_back({
        std::string("WiFi Boot: ") + (cfg.wifi.enabledOnBoot ? "ON" : "OFF"),
        [this, nowMs]() {
            SystemConfig next = storage_.getConfig();
            next.wifi.enabledOnBoot = !next.wifi.enabledOnBoot;
            const auto vr = storage_.updateConfig(next);
            showToast(vr.ok ? "WiFi boot saved" : "Save failed", nowMs);
        }
    });

    if (wifi_) {
        items.push_back({
            "Reset AP Defaults",
            [this, nowMs]() {
                openConfirmDialog(
                    "Reset WiFi AP?",
                    "Restore AP SSID",
                    "& password?",
                    UiScreen::WifiMenu,
                    [this, nowMs]() {
                        showToast(wifi_->resetToDefaultAp() ? "AP reset" : "AP reset failed", nowMs);
                    });
            }
        });
    }

    return items;
}

void UiEngine::handleInputTestEvent(const InputEvent& ev,
                                    const SystemStatusSnapshot& snap,
                                    uint32_t nowMs) {
    if (ev.type == InputEventType::EncoderDelta) {
        const auto items = buildInputTestItems(nowMs);
        if (!items.empty()) {
            const int32_t count = static_cast<int32_t>(items.size());
            int32_t next = static_cast<int32_t>(selectedIndex_) + ev.value;
            next = std::clamp<int32_t>(next, 0, count - 1);
            selectedIndex_ = static_cast<size_t>(next);
            adjustScroll(items.size(), visibleListRows());
        }
        return;
    }

    if (ev.type == InputEventType::ButtonShortPress) {
        if (ev.button == ButtonId::MenuBack) {
            enterScreen(UiScreen::TopMenu, 0);
        } else if (ev.button == ButtonId::EncoderSw && snap.state == SystemState::Estop) {
            const BlockReason reason = controller_.acknowledgeEstopClear(false);
            if (reason != BlockReason::None) {
                notifyBlockReason(reason, nowMs);
            } else {
                showToast("E-Stop cleared", nowMs);
            }
        }
    }
}

std::vector<UiEngine::MenuActionItem> UiEngine::buildInputTestItems(uint32_t) {
    const SystemStatusSnapshot snap = controller_.snapshot();
    const SystemConfig cfg = storage_.getConfig();
    std::vector<MenuActionItem> items;

    items.push_back({std::string("Lift Min:  ") + (snap.liftEndstopMin ? "TRIG" : "open"), {}});
    items.push_back({std::string("Lift Max:  ") + (snap.liftEndstopMax ? "TRIG" : "open"), {}});
    items.push_back({std::string("Fence Min: ") + (snap.fenceEndstopMin ? "TRIG" : "open"), {}});

    if (!cfg.fence.hasMaxEndstop || cfg.pins.fenceEndstopMax < 0) {
        items.push_back({"Fence Max: N/A", {}});
    } else {
        items.push_back({std::string("Fence Max: ") + (snap.fenceEndstopMax ? "TRIG" : "open"), {}});
    }

    items.push_back({
        std::string("E-Stop:    ") + (snap.safety.estopActive ? "TRIG" : "open") +
            (snap.state == SystemState::Estop ? "*" : ""),
        {}
    });
    items.push_back({std::string("Spindle:   ") + (snap.safety.spindleRunning ? "RUN" : "stop"), {}});
    items.push_back({std::string("Probe:     ") + (snap.safety.probeTriggered ? "TRIG" : "open"), {}});

    if (cfg.pins.btnAxisSwap < 0) {
        items.push_back({"Axis Btn:  N/A", {}});
    } else {
        items.push_back({std::string("Axis Btn:  ") + (snap.safety.btnAxisSwapPressed ? "HELD" : "open"), {}});
    }
    items.push_back({std::string("Enc Btn:   ") + (snap.safety.btnEncoderSwPressed ? "HELD" : "open"), {}});
    if (cfg.pins.btnZero < 0) {
        items.push_back({"Zero Btn:  N/A", {}});
    } else {
        items.push_back({std::string("Zero Btn:  ") + (snap.safety.btnZeroPressed ? "HELD" : "open"), {}});
    }
    return items;
}

void UiEngine::render(uint32_t nowMs) {
    const SystemStatusSnapshot snap = controller_.snapshot();
    const HomingStatus homing = homing_.status();
    const ProbeStatus probe = probe_.status();

    const bool homingActive = homing_.isActive();
    const bool probeActive = probe_.isActive();
    if (wasHomingActive_ && !homingActive) {
        if (homing.state == HomingSequenceState::Succeeded) {
            showToast("Homing OK!", nowMs);
        } else if (homing.state == HomingSequenceState::Failed) {
            showToast(homing.message.empty() ? "Homing failed!" : homing.message, nowMs);
        } else if (homing.state == HomingSequenceState::Aborted) {
            showToast(homing.message.empty() ? "Homing aborted" : homing.message, nowMs);
        }
    }
    if (wasProbeActive_ && !probeActive) {
        if (probe.stage == ProbeStage::Succeeded) {
            showToast("Probe OK!", nowMs);
        } else if (probe.stage == ProbeStage::Failed) {
            showToast(probe.message.empty() ? "Probe failed!" : probe.message, nowMs);
        } else if (probe.stage == ProbeStage::Aborted) {
            showToast(probe.message.empty() ? "Probe aborted" : probe.message, nowMs);
        }
    }
    wasHomingActive_ = homingActive;
    wasProbeActive_ = probeActive;

    if (!snap.recalibratePromptPending) {
        recalPromptHandled_ = false;
    } else if (screen_ == UiScreen::MainOperating &&
               snap.state == SystemState::Idle &&
               !homingActive &&
               !probeActive &&
               !recalPromptHandled_) {
        enterScreen(UiScreen::RecalibratePrompt, 0);
    }

    canvas_.clear();
    canvas_.setDrawColor(1);

    if (snap.state == SystemState::Estop && screen_ != UiScreen::InputTestMenu) {
        renderEstopOverlay(snap);
    } else if (homing_.isActive() || probe_.isActive()) {
        renderSequenceProgress(snap, homing, probe);
    } else {
        switch (screen_) {
            case UiScreen::MainOperating:
                renderMainOperating(snap);
                break;
            case UiScreen::QuickMenu: {
                const auto items = buildQuickMenuItems(nowMs);
                renderQuickMenu(items);
                break;
            }
            case UiScreen::TopMenu: {
                const auto items = buildTopMenuItems(nowMs);
                renderListMenu("MENU", items, "Select", "Back");
                break;
            }
            case UiScreen::PresetsMenu: {
                const auto items = buildPresetsMenuItems(nowMs);
                const std::string title = std::string("PRESETS: ") + axisIdToString(snap.activeAxis);
                renderListMenu(title.c_str(), items, "Go/Save", "Back");
                break;
            }
            case UiScreen::PresetDeleteMenu: {
                const auto items = buildPresetDeleteItems(nowMs);
                renderListMenu("DELETE PRESET", items, "Delete", "Back");
                break;
            }
            case UiScreen::ZeroMenu: {
                const auto items = buildZeroMenuItems(nowMs);
                renderListMenu("ZERO & CALIBRATE", items, "Run", "Back");
                break;
            }
            case UiScreen::ToolsMenu: {
                const auto items = buildToolsMenuItems(nowMs);
                renderListMenu("TOOLS & CHANGE", items, "Select", "Back");
                break;
            }
            case UiScreen::ToolSelectMenu: {
                const auto items = buildToolSelectItems(nowMs);
                renderListMenu("SELECT TOOL", items, "Use", "Back");
                break;
            }
            case UiScreen::ToolDeleteMenu: {
                const auto items = buildToolDeleteItems(nowMs);
                renderListMenu("DELETE TOOL", items, "Delete", "Back");
                break;
            }
            case UiScreen::SettingsMenu: {
                const auto items = buildSettingsMenuItems(nowMs);
                renderListMenu("SETTINGS", items, "Edit", "Back");
                break;
            }
            case UiScreen::WifiMenu: {
                const auto items = buildWifiMenuItems(nowMs);
                renderListMenu("WI-FI & WEB UI", items, "Toggle", "Back");
                break;
            }
            case UiScreen::InputTestMenu: {
                const auto items = buildInputTestItems(nowMs);
                const bool estopLatched = (snap.state == SystemState::Estop);
                const char* leftKey = (estopLatched && !snap.safety.estopActive) ? "ClrEstop" : "";
                renderListMenu(estopLatched ? "INPUT TEST [ESTOP]" : "INPUT TEST",
                               items,
                               leftKey,
                               "Back");
                break;
            }
            case UiScreen::SetupWizard:
                renderSetupWizard();
                break;
            case UiScreen::NumberEditor:
                renderNumberEditor();
                break;
            case UiScreen::ConfirmDialog:
                renderConfirmDialog();
                break;
            case UiScreen::RecalibratePrompt:
                renderRecalibratePrompt();
                break;
        }
    }

    if (screen_ == UiScreen::QuickMenu && holdActive_) {
        renderHoldExitBar();
    } else {
        renderToast(nowMs);
    }

    canvas_.sendBuffer();
}

void UiEngine::renderQuickMenu(const std::vector<QuickTileItem>& items) {
    const uint16_t w = canvas_.width();
    const uint16_t h = canvas_.height();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t barH = softKeyBarHeight();
    const int16_t barY = static_cast<int16_t>(h > barH ? h - barH : 0);
    const int16_t areaH = static_cast<int16_t>(barY > 2 ? barY - 2 : barY);

    const size_t count = items.size();
    const size_t cols = (count <= 4U) ? 2U : 3U;
    const size_t rows = (count <= 2U) ? 1U : 2U;
    constexpr int16_t kGap = 2;

    const int16_t totalGapX = static_cast<int16_t>((cols - 1U) * static_cast<size_t>(kGap));
    const int16_t totalGapY = static_cast<int16_t>((rows - 1U) * static_cast<size_t>(kGap));
    const int16_t baseTileW = static_cast<int16_t>(
        w > static_cast<uint16_t>(totalGapX) ? (w - totalGapX) / cols : w / cols);
    const int16_t baseTileH = static_cast<int16_t>(
        areaH > totalGapY ? (areaH - totalGapY) / static_cast<int16_t>(rows) : areaH);

    for (size_t idx = 0; idx < count && idx < 6U; ++idx) {
        // Cyclic clockwise perimeter order: top row left->right, bottom row right->left
        size_t row = 0;
        size_t col = 0;
        if (rows == 1U || idx < cols) {
            row = 0;
            col = idx;
        } else {
            row = 1;
            const size_t offset = idx - cols;
            col = (cols - 1U) - std::min(offset, cols - 1U);
        }

        const int16_t tx = static_cast<int16_t>(col * static_cast<size_t>(baseTileW + kGap));
        const int16_t ty = static_cast<int16_t>(row * static_cast<size_t>(baseTileH + kGap));
        const int16_t tw = (col + 1U == cols) ? static_cast<int16_t>(w - tx) : baseTileW;
        const int16_t th = (row + 1U == rows) ? static_cast<int16_t>(areaH - ty) : baseTileH;

        const bool selected = (idx == selectedIndex_);
        if (selected) {
            canvas_.setDrawColor(0);
            canvas_.drawBox(tx, ty, tw, th);
            canvas_.setDrawColor(1);
            canvas_.drawFrame(tx, ty, tw, th);
        } else {
            canvas_.setDrawColor(1);
            canvas_.drawBox(tx, ty, tw, th);
            canvas_.setDrawColor(0);
        }

        const QuickTileItem& item = items[idx];
        constexpr int16_t kIconSize = 16;
        constexpr int16_t kIconTextGap = 3;
        const uint16_t labelW = (item.tileLabel && item.tileLabel[0] != '\0')
                                    ? canvas_.textWidth(FontSize::Small, item.tileLabel)
                                    : 0U;

        if (item.iconXbm != nullptr) {
            const bool showLabel = (labelW > 0U) &&
                                   (kIconSize + kIconTextGap + static_cast<int16_t>(labelW) <= tw - 4);
            const int16_t contentW = showLabel
                                         ? static_cast<int16_t>(kIconSize + kIconTextGap + labelW)
                                         : kIconSize;
            const int16_t cx = static_cast<int16_t>(tx + (tw > contentW ? (tw - contentW) / 2 : 1));
            const int16_t iy = static_cast<int16_t>(ty + (th > kIconSize ? (th - kIconSize) / 2 : 0));
            canvas_.drawXbm(cx, iy, kIconSize, kIconSize, item.iconXbm);
            if (showLabel) {
                const int16_t ly = static_cast<int16_t>(
                    ty + (th > static_cast<int16_t>(smallH) ? (th - static_cast<int16_t>(smallH)) / 2 : 0));
                canvas_.drawText(static_cast<int16_t>(cx + kIconSize + kIconTextGap),
                                 ly,
                                 FontSize::Small,
                                 item.tileLabel);
            }
        } else if (labelW > 0U) {
            const int16_t lx = static_cast<int16_t>(tx + (tw > static_cast<int16_t>(labelW) ? (tw - static_cast<int16_t>(labelW)) / 2 : 1));
            const int16_t ly = static_cast<int16_t>(ty + (th > static_cast<int16_t>(smallH) ? (th - static_cast<int16_t>(smallH)) / 2 : 0));
            canvas_.drawText(lx, ly, FontSize::Small, item.tileLabel);
        }
        canvas_.setDrawColor(1);
    }

    const char* leftKey = (!items.empty() && selectedIndex_ < items.size())
                              ? items[selectedIndex_].softKeyLabel
                              : "Select";
    renderSoftKeys(leftKey, "Hold:Exit");
}

void UiEngine::renderMainOperating(const SystemStatusSnapshot& snap) {
    const uint16_t w = canvas_.width();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t largeH = canvas_.lineHeight(FontSize::Large);

    const bool isLift = (snap.activeAxis == AxisId::Lift);
    const float pos = isLift ? snap.liftDisplayMm : snap.fenceDisplayMm;
    const bool homed = isLift ? snap.liftHomed : snap.fenceHomed;
    const char* refTag = isLift
                             ? ((snap.liftRefMode == LiftRefMode::TableReal) ? "TBL" : "WRK")
                             : fenceRefModeToTag(snap.fenceRefMode);

    // Header bar
    std::string left = std::string(isLift ? "[LIFT]" : "[FENCE]") + " " +
                       controlModeToString(snap.controlMode) +
                       (homed ? " H" : " !");
    if (snap.safety.spindleRunning) {
        left += " SPN";
    }
    canvas_.drawText(0, 0, FontSize::Small, left.c_str());

    const char* stateStr = systemStateToString(snap.state);
    const uint16_t stateW = canvas_.textWidth(FontSize::Small, stateStr);
    canvas_.drawText(static_cast<int16_t>(w > stateW ? w - stateW : 0), 0, FontSize::Small, stateStr);
    canvas_.drawHLine(0, static_cast<int16_t>(smallH + 1), static_cast<int16_t>(w));

    // Always display enough decimal places to resolve the configured ultrafine step
    const int droDecimals = decimalsForStep(storage_.getConfig().ui.ultrafineStepMm);
    const int16_t droY = static_cast<int16_t>(smallH + 3);
    const std::string droText = formatSignedMm(pos, droDecimals);
    canvas_.drawText(0, droY, FontSize::Large, droText.c_str());

    const uint16_t refW = canvas_.textWidth(FontSize::Small, refTag);
    canvas_.drawText(static_cast<int16_t>(w > refW ? w - refW : 0), droY, FontSize::Small, refTag);

    if (snap.activeTool.has_value()) {
        const std::string toolTag = "D" + formatFloat(snap.activeTool->diameterMm, 1);
        const uint16_t droW = canvas_.textWidth(FontSize::Large, droText.c_str());
        const uint16_t toolW = canvas_.textWidth(FontSize::Small, toolTag.c_str());
        if (droW + toolW + 2U <= w) {
            canvas_.drawText(static_cast<int16_t>(w - toolW),
                             static_cast<int16_t>(droY + smallH),
                             FontSize::Small,
                             toolTag.c_str());
        }
    }

    // Secondary line above soft-key bar
    const int16_t line2Y = static_cast<int16_t>(droY + largeH + 2);
    if (snap.controlMode == ControlMode::Relative) {
        const std::string stepLine = std::string("Step: ") +
                                     formatFloat(snap.activeStepMm, droDecimals) + "mm (" +
                                     jogAccuracyToString(snap.jogAccuracy) + ")";
        canvas_.drawText(0, line2Y, FontSize::Small, stepLine.c_str());
    } else {
        const std::string tgtLine = "Tgt: " + formatSignedMm(snap.absTargetDisplayMm, droDecimals);
        canvas_.drawText(0, line2Y, FontSize::Small, tgtLine.c_str());
    }

    if (snap.state == SystemState::Moving) {
        renderSoftKeys("Pause", "Abort");
    } else if (snap.state == SystemState::Paused) {
        renderSoftKeys("Resume", "Abort");
    } else if (snap.controlMode == ControlMode::Relative) {
        renderSoftKeys("StepSize", "Menu");
    } else {
        renderSoftKeys("Move", "Menu");
    }
}

void UiEngine::renderSequenceProgress(const SystemStatusSnapshot& snap,
                                      const HomingStatus& homing,
                                      const ProbeStatus& probe) {
    const uint16_t w = canvas_.width();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t medH = canvas_.lineHeight(FontSize::Medium);

    const bool isProbe = probe_.isActive();
    canvas_.drawText(0, 0, FontSize::Medium, isProbe ? "AUTO PROBING" : "HOMING AXES");
    canvas_.drawHLine(0, static_cast<int16_t>(medH + 1), static_cast<int16_t>(w));

    const std::string statusMsg = isProbe ? probe.message : homing.message;
    canvas_.drawText(0, static_cast<int16_t>(medH + 5), FontSize::Small, statusMsg.c_str());

    const std::string posLine = "Z:" + formatFloat(snap.liftMachMm, 1) +
                                " X:" + formatFloat(snap.fenceMachMm, 1);
    canvas_.drawText(0, static_cast<int16_t>(medH + smallH + 9), FontSize::Small, posLine.c_str());

    if (isProbe && snap.state == SystemState::Paused) {
        renderSoftKeys("Resume", "Abort");
    } else if (isProbe) {
        renderSoftKeys("Pause", "Abort");
    } else {
        renderSoftKeys("", "Abort");
    }
}

void UiEngine::renderEstopOverlay(const SystemStatusSnapshot& snap) {
    const uint16_t w = canvas_.width();
    const uint16_t h = canvas_.height();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t medH = canvas_.lineHeight(FontSize::Medium);
    const uint16_t barH = softKeyBarHeight();
    const int16_t barY = static_cast<int16_t>(h > barH ? h - barH : 0);
    const int16_t upperH = static_cast<int16_t>(barY > 1 ? barY - 1 : barY);

    canvas_.drawFrame(0, 0, static_cast<int16_t>(w), upperH);
    canvas_.drawBox(0, 0, static_cast<int16_t>(w), static_cast<int16_t>(medH + 3));
    canvas_.setDrawColor(0);
    constexpr const char* kTitle = "!! E-STOP !!";
    const uint16_t titleW = canvas_.textWidth(FontSize::Medium, kTitle);
    const int16_t titleX = static_cast<int16_t>(w > titleW ? (w - titleW) / 2 : 0);
    canvas_.drawText(titleX, 2, FontSize::Medium, kTitle);
    canvas_.setDrawColor(1);

    canvas_.drawText(4, static_cast<int16_t>(medH + 5), FontSize::Small,
                     snap.safety.estopActive ? "Release E-Stop sw" : "Switch released");
    canvas_.drawText(4, static_cast<int16_t>(medH + smallH + 7), FontSize::Small,
                     "Re-homing required");

    renderSoftKeys(snap.safety.estopActive ? "" : "Clear", "");
}

void UiEngine::renderListMenu(const char* title,
                              const std::vector<MenuActionItem>& items,
                              const char* leftKey,
                              const char* rightKey) {
    const uint16_t w = canvas_.width();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t rowH = smallH + 1;
    const size_t visRows = visibleListRows();

    adjustScroll(items.size(), visRows);

    canvas_.drawText(0, 0, FontSize::Small, title);
    canvas_.drawHLine(0, static_cast<int16_t>(smallH + 1), static_cast<int16_t>(w));

    const int16_t listTop = static_cast<int16_t>(smallH + 3);
    for (size_t r = 0; r < visRows && (scrollOffset_ + r) < items.size(); ++r) {
        const size_t idx = scrollOffset_ + r;
        const int16_t y = static_cast<int16_t>(listTop + static_cast<int16_t>(r * rowH));
        const bool selected = (idx == selectedIndex_);
        if (selected) {
            canvas_.drawBox(0, y, static_cast<int16_t>(w), static_cast<int16_t>(rowH));
            canvas_.setDrawColor(0);
        }
        canvas_.drawText(2, y, FontSize::Small, items[idx].label.c_str());
        if (selected) {
            canvas_.setDrawColor(1);
        }
    }

    renderSoftKeys(leftKey, rightKey);
}

void UiEngine::renderNumberEditor() {
    const uint16_t w = canvas_.width();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t largeH = canvas_.lineHeight(FontSize::Large);

    canvas_.drawText(0, 0, FontSize::Small, editorTitle_.c_str());
    canvas_.drawHLine(0, static_cast<int16_t>(smallH + 1), static_cast<int16_t>(w));

    const std::string valStr = formatFloat(editorValue_, 2) + " " + editorUnit_;
    canvas_.drawText(4, static_cast<int16_t>(smallH + 4), FontSize::Large, valStr.c_str());

    const std::string rangeStr = "[" + formatFloat(editorMin_, 1) + " .. " + formatFloat(editorMax_, 1) + "]";
    canvas_.drawText(0, static_cast<int16_t>(smallH + largeH + 6), FontSize::Small, rangeStr.c_str());

    renderSoftKeys("Save", "Cancel");
}

void UiEngine::renderConfirmDialog() {
    const uint16_t w = canvas_.width();
    const uint16_t h = canvas_.height();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t medH = canvas_.lineHeight(FontSize::Medium);
    const uint16_t barH = softKeyBarHeight();
    const int16_t barY = static_cast<int16_t>(h > barH ? h - barH : 0);
    const int16_t upperH = static_cast<int16_t>(barY > 1 ? barY - 1 : barY);

    canvas_.drawFrame(0, 0, static_cast<int16_t>(w), upperH);
    canvas_.drawText(4, 2, FontSize::Medium, confirmTitle_.c_str());
    canvas_.drawHLine(0, static_cast<int16_t>(medH + 3), static_cast<int16_t>(w));

    canvas_.drawText(4, static_cast<int16_t>(medH + 6), FontSize::Small, confirmLine1_.c_str());
    canvas_.drawText(4, static_cast<int16_t>(medH + smallH + 8), FontSize::Small, confirmLine2_.c_str());

    renderSoftKeys(confirmYes_ ? "YES" : "No (Turn)", "Cancel", confirmYes_, false);
}

void UiEngine::renderRecalibratePrompt() {
    const std::vector<MenuActionItem> items = {
        {"Dismiss (Keep Zero)", {}},
        {"Set Zero Here", {}},
        {"Auto-Probe Bit", {}}
    };
    renderListMenu("RECALIBRATE Z?", items, "Select", "Keep Z");
}

void UiEngine::handleSetupWizardEvent(const InputEvent& ev, uint32_t nowMs) {
    if (ev.type == InputEventType::EncoderDelta) {
        if (ev.value == 0) {
            return;
        }
        switch (wizardStep_) {
            case 1:
                wizardDraft_.lift.stepsPerRev =
                    stepChoice(wizardDraft_.lift.stepsPerRev, ev.value, kWizardStepsPerRevChoices);
                break;
            case 2:
                wizardDraft_.lift.microsteps =
                    stepChoice(wizardDraft_.lift.microsteps, ev.value, kWizardMicrostepChoices);
                break;
            case 3:
                wizardDraft_.lift.gearRatio = std::clamp(
                    wizardDraft_.lift.gearRatio + static_cast<float>(ev.value) * 0.05f,
                    0.10f, 20.00f);
                break;
            case 4:
                wizardDraft_.lift.mmPerRev = std::clamp(
                    wizardDraft_.lift.mmPerRev + static_cast<float>(ev.value) * 0.25f,
                    0.25f, 100.00f);
                break;
            case 5:
                wizardDraft_.fence.stepsPerRev =
                    stepChoice(wizardDraft_.fence.stepsPerRev, ev.value, kWizardStepsPerRevChoices);
                break;
            case 6:
                wizardDraft_.fence.microsteps =
                    stepChoice(wizardDraft_.fence.microsteps, ev.value, kWizardMicrostepChoices);
                break;
            case 7:
                wizardDraft_.fence.gearRatio = std::clamp(
                    wizardDraft_.fence.gearRatio + static_cast<float>(ev.value) * 0.05f,
                    0.10f, 20.00f);
                break;
            case 8:
                wizardDraft_.fence.mmPerRev = std::clamp(
                    wizardDraft_.fence.mmPerRev + static_cast<float>(ev.value) * 0.25f,
                    0.25f, 100.00f);
                break;
            default:
                break;
        }
        return;
    }

    if (ev.type != InputEventType::ButtonShortPress) {
        return;
    }

    if (ev.button == ButtonId::MenuBack) {
        if (wizardStep_ == 0) {
            wizardDraft_.setupWizardDone = true;
            storage_.updateConfig(wizardDraft_, true);
            enterScreen(UiScreen::MainOperating, 0);
            showToast("Using defaults", nowMs);
        } else {
            --wizardStep_;
        }
        return;
    }

    if (ev.button == ButtonId::EncoderSw) {
        if (wizardStep_ < 9) {
            ++wizardStep_;
            return;
        }
        wizardDraft_.setupWizardDone = true;
        const ValidationResult vr = storage_.updateConfig(wizardDraft_, true);
        if (!vr.ok) {
            showToast(vr.errors.empty() ? "Invalid config" : vr.errors.front(), nowMs);
            return;
        }
        if (onConfigApplied_) {
            onConfigApplied_(wizardDraft_);
        }
        enterScreen(UiScreen::MainOperating, 0);
        showToast("Setup saved!", nowMs);
    }
}

void UiEngine::renderSetupWizard() {
    const uint16_t w = canvas_.width();
    const uint16_t smallH = canvas_.lineHeight(FontSize::Small);
    const uint16_t medH = canvas_.lineHeight(FontSize::Medium);

    if (wizardStep_ == 0) {
        canvas_.drawText(0, 0, FontSize::Small, "SETUP WIZARD");
        canvas_.drawHLine(0, static_cast<int16_t>(smallH + 1), static_cast<int16_t>(w));
        canvas_.drawText(0, static_cast<int16_t>(smallH + 6), FontSize::Small, "Configure Lift & Fence");
        canvas_.drawText(0, static_cast<int16_t>(smallH * 2 + 10), FontSize::Small, "steps, gear & mm/rev");
        renderSoftKeys("Start", "Skip");
        return;
    }

    if (wizardStep_ >= 1 && wizardStep_ <= 8) {
        const bool isLift = (wizardStep_ <= 4);
        const uint8_t fieldIdx = static_cast<uint8_t>((wizardStep_ - 1) % 4);
        char header[32];
        std::snprintf(header, sizeof(header), "SETUP %u/8: %s",
                      static_cast<unsigned>(wizardStep_), isLift ? "Lift" : "Fence");
        canvas_.drawText(0, 0, FontSize::Small, header);
        canvas_.drawHLine(0, static_cast<int16_t>(smallH + 1), static_cast<int16_t>(w));

        const char* paramLabel = "";
        std::string valStr;
        if (fieldIdx == 0) {
            paramLabel = "Steps / Rev (motor)";
            valStr = std::to_string(isLift ? wizardDraft_.lift.stepsPerRev
                                           : wizardDraft_.fence.stepsPerRev);
        } else if (fieldIdx == 1) {
            paramLabel = "Driver Microsteps";
            valStr = std::to_string(isLift ? wizardDraft_.lift.microsteps
                                           : wizardDraft_.fence.microsteps);
        } else if (fieldIdx == 2) {
            paramLabel = "Gear Ratio";
            valStr = formatFloat(isLift ? wizardDraft_.lift.gearRatio
                                        : wizardDraft_.fence.gearRatio, 2);
        } else {
            paramLabel = "mm / Revolution";
            valStr = formatFloat(isLift ? wizardDraft_.lift.mmPerRev
                                        : wizardDraft_.fence.mmPerRev, 2) + " mm";
        }

        canvas_.drawText(0, static_cast<int16_t>(smallH + 4), FontSize::Small, paramLabel);
        canvas_.drawText(4, static_cast<int16_t>(smallH * 2 + 6), FontSize::Large, valStr.c_str());
        renderSoftKeys("Next", "Prev");
        return;
    }

    // Step 9: Summary & Confirm
    canvas_.drawText(0, 0, FontSize::Small, "SETUP: CONFIRM");
    canvas_.drawHLine(0, static_cast<int16_t>(smallH + 1), static_cast<int16_t>(w));

    char liftLine[32];
    char fenceLine[32];
    std::snprintf(liftLine, sizeof(liftLine), "Z:%u/%u g%.1f %.2f",
                  static_cast<unsigned>(wizardDraft_.lift.stepsPerRev),
                  static_cast<unsigned>(wizardDraft_.lift.microsteps),
                  static_cast<double>(wizardDraft_.lift.gearRatio),
                  static_cast<double>(wizardDraft_.lift.mmPerRev));
    std::snprintf(fenceLine, sizeof(fenceLine), "X:%u/%u g%.1f %.2f",
                  static_cast<unsigned>(wizardDraft_.fence.stepsPerRev),
                  static_cast<unsigned>(wizardDraft_.fence.microsteps),
                  static_cast<double>(wizardDraft_.fence.gearRatio),
                  static_cast<double>(wizardDraft_.fence.mmPerRev));

    canvas_.drawText(0, static_cast<int16_t>(medH), FontSize::Small, liftLine);
    canvas_.drawText(0, static_cast<int16_t>(medH + smallH + 4), FontSize::Small, fenceLine);
    renderSoftKeys("Save", "Prev");
}

void UiEngine::renderHoldExitBar() {
    const uint16_t w = canvas_.width();
    const uint16_t h = canvas_.height();
    const int16_t boxH = static_cast<int16_t>(softKeyBarHeight());
    const int16_t boxY = static_cast<int16_t>(h > static_cast<uint16_t>(boxH) ? h - boxH : 0);

    canvas_.setDrawColor(0);
    canvas_.drawBox(0, boxY, static_cast<int16_t>(w), boxH);
    canvas_.setDrawColor(1);
    canvas_.drawFrame(0, boxY, static_cast<int16_t>(w), boxH);

    const int16_t innerW = static_cast<int16_t>(w > 2 ? w - 2 : w);
    const int16_t fillW = static_cast<int16_t>((static_cast<int32_t>(innerW) * holdProgressPct_) / 100);
    if (fillW > 0 && boxH > 2) {
        canvas_.drawBox(1, static_cast<int16_t>(boxY + 1), fillW, static_cast<int16_t>(boxH - 2));
    }

    // XOR draw mode (2) inverts text pixels covered by the filled bar while keeping
    // uncovered text white-on-black, with zero vertical shifting.
    canvas_.setDrawColor(2);
    canvas_.drawText(3, static_cast<int16_t>(boxY + 2), FontSize::Small, "Hold to exit menu...");
    canvas_.setDrawColor(1);
}

void UiEngine::renderToast(uint32_t nowMs) {
    if (toastText_.empty() || static_cast<int32_t>(toastExpireMs_ - nowMs) <= 0) {
        return;
    }
    const uint16_t w = canvas_.width();
    const uint16_t h = canvas_.height();
    const int16_t toastH = static_cast<int16_t>(softKeyBarHeight());
    const int16_t toastY = static_cast<int16_t>(h > static_cast<uint16_t>(toastH) ? h - toastH : 0);

    canvas_.setDrawColor(0);
    canvas_.drawBox(0, toastY, static_cast<int16_t>(w), toastH);
    canvas_.setDrawColor(1);
    canvas_.drawFrame(0, toastY, static_cast<int16_t>(w), toastH);
    canvas_.drawText(3, toastY + 2, FontSize::Small, toastText_.c_str());
}

UiLedDirective UiEngine::computeLedDirective(uint32_t nowMs) const {
    const SystemStatusSnapshot snap = controller_.snapshot();
    const bool activeSeq = homing_.isActive() || probe_.isActive();
    const bool estopOrError = (snap.state == SystemState::Estop ||
                               snap.state == SystemState::Error);
    const bool paused = (snap.state == SystemState::Paused);
    const bool moving = activeSeq ||
                        snap.state == SystemState::Moving ||
                        snap.state == SystemState::Homing ||
                        snap.state == SystemState::Probing;
    const bool recentSpindleBlock = hasSpindleBlock_ &&
                                    ((nowMs - lastSpindleBlockMs_) < 2000U);
    const bool spindleInterlock = recentSpindleBlock || snap.safety.spindleRunning;

    UiLedDirective dir;

    // Menu/Back button LED (LED_MENU_BACK)
    if (screen_ == UiScreen::QuickMenu && holdActive_) {
        dir.menuBack = LedPattern::Pulse;
    } else if (screen_ != UiScreen::MainOperating) {
        dir.menuBack = LedPattern::SolidOn;
    } else {
        dir.menuBack = LedPattern::Off;
    }

    // Axis switch button LED (LED_AXIS_SWAP)
    dir.axisSwap = (snap.activeAxis == AxisId::Fence) ? LedPattern::SolidOn : LedPattern::Off;

    // Zero button LED (LED_ZERO): SolidOn when temporary Work Zero is active for the currently selected axis
    const bool activeWorkZero = (snap.activeAxis == AxisId::Lift)
                                    ? (snap.liftRefMode == LiftRefMode::WorkTemp)
                                    : (snap.fenceRefMode == FenceRefMode::WorkTemp);
    dir.zero = activeWorkZero ? LedPattern::SolidOn : LedPattern::Off;

    // eStop Green LED (LED_STATUS)
    if (estopOrError) {
        dir.status = LedPattern::Off;
    } else if (paused) {
        dir.status = LedPattern::SolidOn;
    } else if (moving) {
        dir.status = LedPattern::FastBlink;
    } else if (spindleInterlock) {
        dir.status = LedPattern::Off;
    } else if (snap.liftHomed && snap.fenceHomed) {
        dir.status = LedPattern::SolidOn;
    } else {
        dir.status = LedPattern::Pulse;
    }

    // eStop Red LED (LED_STATUS_FAULT)
    if (estopOrError) {
        dir.statusFault = LedPattern::Pulse;
    } else if (spindleInterlock) {
        dir.statusFault = LedPattern::FastBlink;
    } else if (paused) {
        dir.statusFault = LedPattern::SolidOn;
    } else {
        dir.statusFault = LedPattern::Off;
    }

    // Onboard RGB mirror
    if (estopOrError) {
        dir.onboardRgb = {255, 0, 0};
    } else if (spindleInterlock) {
        dir.onboardRgb = {255, 40, 0};
    } else if (paused) {
        dir.onboardRgb = {220, 140, 0};
    } else if (moving) {
        dir.onboardRgb = {0, 80, 255};
    } else if (snap.liftHomed && snap.fenceHomed) {
        dir.onboardRgb = {0, 180, 0};
    } else {
        dir.onboardRgb = {180, 100, 0};
    }

    return dir;
}

} // namespace RouterLift
