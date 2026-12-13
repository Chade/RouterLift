#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "../core/HomingOrchestrator.hpp"
#include "../core/MotionController.hpp"
#include "../core/ProbeOrchestrator.hpp"
#include "../hal/IndicatorTypes.hpp"
#include "../hal/InputTypes.hpp"
#include "../storage/StorageManager.hpp"
#include "../web/WebApiTypes.hpp"
#include "IDisplayCanvas.hpp"

namespace RouterLift {

/// Screens and modal overlays managed by UiEngine.
enum class UiScreen : uint8_t {
    MainOperating = 0,
    QuickMenu,
    TopMenu,
    PresetsMenu,
    PresetDeleteMenu,
    ZeroMenu,
    ToolsMenu,
    ToolSelectMenu,
    ToolDeleteMenu,
    SettingsMenu,
    WifiMenu,
    InputTestMenu,
    SetupWizard,
    NumberEditor,
    ConfirmDialog,
    RecalibratePrompt
};

/// Desired LED patterns and onboard RGB color computed from UI and system state.
struct UiLedDirective {
    LedPattern menuBack = LedPattern::Off;
    LedPattern axisSwap = LedPattern::Off;
    LedPattern status = LedPattern::Pulse;
    LedPattern statusFault = LedPattern::Off;
    LedPattern zero = LedPattern::Off;
    RgbColor onboardRgb {180, 100, 0};
};

/// Resolution-independent OLED UI state machine, menu tree, dialogs, and LED pattern policy.
class UiEngine {
public:
    using ConfigAppliedCallback = std::function<void(const SystemConfig&)>;

    UiEngine(IDisplayCanvas& canvas,
             MotionController& controller,
             HomingOrchestrator& homing,
             ProbeOrchestrator& probe,
             StorageManager& storage,
             IWifiControl* wifi = nullptr);

    /// Registers a callback invoked when the Setup Wizard saves a new configuration.
    void setConfigAppliedCallback(ConfigAppliedCallback cb);

    /// Launches the first-boot / config-reset axis kinematics setup wizard.
    void startSetupWizard();

    /// Launches the Setup Wizard only if setupWizardDone is false; returns true if started.
    bool startSetupWizardIfNeeded();

    /// Processes a single logical input event from InputManager.
    void handleEvent(const InputEvent& ev, uint32_t nowMs);

    /// Renders the active screen, modal, hold-to-exit bar, and transient toast to IDisplayCanvas.
    void render(uint32_t nowMs);

    /// True only when TopMenu is active so MenuBack uses hold-to-exit progress semantics.
    bool wantsMenuExitHoldBar() const;

    /// Computes desired discrete LED patterns and onboard RGB color for IndicatorManager.
    UiLedDirective computeLedDirective(uint32_t nowMs) const;

    UiScreen screen() const { return screen_; }

private:
    struct MenuActionItem {
        std::string label;
        std::function<void()> onSelect;
    };

    struct QuickTileItem {
        const char* tileLabel = "";
        const char* softKeyLabel = "";
        const uint8_t* iconXbm = nullptr;
        std::function<void()> onSelect;
    };

    void enterScreen(UiScreen next, size_t selected = 0);
    void showToast(const std::string& msg, uint32_t nowMs, uint32_t durationMs = 0);
    void recordSpindleBlock(uint32_t nowMs);
    void notifyBlockReason(BlockReason reason, uint32_t nowMs);
    void openNumberEditor(const std::string& title,
                          const std::string& unit,
                          float initialValue,
                          float step,
                          float minVal,
                          float maxVal,
                          UiScreen returnScreen,
                          std::function<bool(float, std::string&)> onCommit);
    void openConfirmDialog(const std::string& title,
                           const std::string& line1,
                           const std::string& line2,
                           UiScreen returnScreen,
                           std::function<void()> onConfirm,
                           std::function<void()> onCancel = nullptr);

    void handleMainEvent(const InputEvent& ev, const SystemStatusSnapshot& snap, uint32_t nowMs);
    void handleQuickMenuEvent(const InputEvent& ev, uint32_t nowMs);
    void handleTopMenuEvent(const InputEvent& ev, uint32_t nowMs);
    void handleListMenuEvent(const InputEvent& ev, UiScreen backScreen, uint32_t nowMs);
    void handleNumberEditorEvent(const InputEvent& ev, uint32_t nowMs);
    void handleConfirmDialogEvent(const InputEvent& ev);
    void handleRecalibratePromptEvent(const InputEvent& ev, uint32_t nowMs);
    void handleInputTestEvent(const InputEvent& ev, const SystemStatusSnapshot& snap, uint32_t nowMs);
    void handleSetupWizardEvent(const InputEvent& ev, uint32_t nowMs);

    std::vector<MenuActionItem> buildActiveMenuItems(uint32_t nowMs);
    std::vector<QuickTileItem> buildQuickMenuItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildTopMenuItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildPresetsMenuItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildPresetDeleteItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildZeroMenuItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildToolsMenuItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildToolSelectItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildToolDeleteItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildSettingsMenuItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildWifiMenuItems(uint32_t nowMs);
    std::vector<MenuActionItem> buildInputTestItems(uint32_t nowMs);
    UiScreen parentScreenFor(UiScreen s) const;

    void adjustScroll(size_t itemCount, size_t visibleRows);
    size_t visibleListRows() const;
    uint16_t softKeyBarHeight() const;
    void renderSoftKeys(const char* leftLabel,
                        const char* rightLabel,
                        bool leftInverted = false,
                        bool rightInverted = false);

    void renderMainOperating(const SystemStatusSnapshot& snap);
    void renderQuickMenu(const std::vector<QuickTileItem>& items);
    void renderSequenceProgress(const SystemStatusSnapshot& snap,
                                const HomingStatus& homing,
                                const ProbeStatus& probe);
    void renderEstopOverlay(const SystemStatusSnapshot& snap);
    void renderListMenu(const char* title,
                        const std::vector<MenuActionItem>& items,
                        const char* leftKey,
                        const char* rightKey);
    void renderNumberEditor();
    void renderConfirmDialog();
    void renderRecalibratePrompt();
    void renderSetupWizard();
    void renderHoldExitBar();
    void renderToast(uint32_t nowMs);

    IDisplayCanvas& canvas_;
    MotionController& controller_;
    HomingOrchestrator& homing_;
    ProbeOrchestrator& probe_;
    StorageManager& storage_;
    IWifiControl* wifi_ = nullptr;

    UiScreen screen_ = UiScreen::MainOperating;
    size_t selectedIndex_ = 0;
    size_t scrollOffset_ = 0;

    bool holdActive_ = false;
    uint8_t holdProgressPct_ = 0;

    std::string toastText_;
    uint32_t toastExpireMs_ = 0;
    uint32_t lastSpindleBlockMs_ = 0;
    bool hasSpindleBlock_ = false;
    bool recalPromptHandled_ = false;
    bool wasHomingActive_ = false;
    bool wasProbeActive_ = false;

    // NumberEditor state
    std::string editorTitle_;
    std::string editorUnit_;
    float editorValue_ = 0.0f;
    float editorStep_ = 0.1f;
    float editorMin_ = -100.0f;
    float editorMax_ = 100.0f;
    UiScreen editorReturnScreen_ = UiScreen::SettingsMenu;
    std::function<bool(float, std::string&)> editorOnCommit_;

    // ConfirmDialog state
    std::string confirmTitle_;
    std::string confirmLine1_;
    std::string confirmLine2_;
    bool confirmYes_ = false;
    UiScreen confirmReturnScreen_ = UiScreen::MainOperating;
    std::function<void()> confirmOnYes_;
    std::function<void()> confirmOnCancel_;

    // SetupWizard state
    ConfigAppliedCallback onConfigApplied_;
    SystemConfig wizardDraft_ = SystemConfig::makeDefaults();
    uint8_t wizardStep_ = 0;
};

} // namespace RouterLift
