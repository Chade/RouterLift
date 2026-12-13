# RouterLift — Software Architecture & Project Outline

> **Status:** Implementation Complete (Phases 1–6 Integrated)  
> **Target Platform:** ESP32-S3 N16R8 DevKitC (`esp32:esp32:esp32s3`, Arduino-ESP32 `3.3.11`, FreeRTOS)  
> **Stepper Library:** `ESP32_ModularStepper` (`0.1.0`)  
> **Scope:** Software architecture, motion/safety logic, user interface, and configuration specification. Mechanical design and `ESP32_ModularStepper` internals are out of scope.

---

## 1. Project Overview & Scope

**RouterLift** is an ESP32-based dual-axis controller for a woodworking router table, managing:
- **Router Lift Axis (`Z`):** Vertical positioning of the router bit relative to the table surface.
- **Router Fence Axis (`X`):** Horizontal positioning of the fence relative to the router bit.

The project builds on an existing project skeleton (`RouterLift.ino`, `sketch.yaml`) and integrates directly with **`ESP32_ModularStepper` (`v0.1.0`)**, which handles hardware pulse generation and axis kinematics via:
- **`Stepper::ESP32::LinearAxisAssembly`:** RAII factory composing `Pin`s → `ESP32::MCPWM::Driver` → `ESP32::Generator` → `Generic::Motor` → optional `ESP32::Endstop`s → `Generic::LinearAxis`, with automatic registration to `StopController`.
- **`Stepper::Generic::LinearAxis`:** Non-blocking relative & absolute moves in `float` `mm`, `mm/s`, and `mm/s²`; built-in `isHomed()` check for absolute moves; built-in soft-limit clamping; `pause()`, `resume()`, `fastStop()`, `emergencyStop()`, and `clearEmergencyStop()`.
- **`Stepper::ESP32::Homing`:** Asynchronous FreeRTOS homing via `homeAsync()`, supporting `Strategy::Min`, `Max`, `MinThenMax`, and `MaxThenMin` (with automatic travel-limit calibration on dual-endstop axes).
- **`Stepper::Generic::StopController` + `Stepper::ESP32::StopEventLoop`:** Thread-safe per-axis and broadcast (`ALL_TARGETS`) pause, resume, fast-stop, and E-stop handling, including ISR-safe `stopEventPostISR()`.

### Core Design Goals
1. **Single-Encoder Ergonomics:** Control both axes, adjust step resolution, and navigate all OLED menus using one rotary encoder plus dedicated safety/navigation buttons.
2. **Fail-Safe Workshop Operation:** Dedicated physical E-stop, non-intrusive spindle-running sensing to block unsafe operations, hardware limit awareness, and deliberate menu-exit guards to prevent accidental jogging.
3. **Flexible Zeroing & Tool Compensation:** Persistent (per-session) "Real" table-surface zero paired with a temporary work zero for Lift, plus Spindle-Center vs. Outer-Diameter cutting-depth reference and a persistent Tool Library for Fence.
4. **Resolution-Independent UI, Visual Feedback & Web Config:** Hardware-abstracted OLED UI so multiple screen resolutions can be tested, clear status feedback via **indicator LEDs and illuminated pushbuttons**, and human-readable JSON configs on ESP32 flash (`LittleFS`) editable via OLED menus and a Wi-Fi Web UI.

---

## 2. Hardware Interfaces & Peripherals

### 2.1 Stepper Axes
`ESP32_ModularStepper` configures each axis via `Stepper::Generic::LinearAxisConfig` (`endstopMin`, `endstopMax` using `EndstopConfig { enabled, pin, debounceUs, limitProtection }`, optional `sharedEnablePin`, and `mcpwmGroupId = -1` for automatic MCPWM hardware group selection):

| Axis | Symbol | `StopController` ID | Limit Switches | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Router Lift** | `Z` | `0` (`AXIS_ID_LIFT`) | Min + Max | Hardware limit-protected on both ends; supports `Homing::Strategy::MinThenMax` / `MaxThenMin` for automatic travel-limit calibration. |
| **Router Fence** | `X` | `1` (`AXIS_ID_FENCE`) | Configurable (Min and/or Max — **TBD**) | Software and config support Min-only (`Strategy::Min`) or Min+Max (`MinThenMax`) via `fence.has_max_endstop`. |

### 2.2 Sensors & Safety Inputs
- **Tool-Length Probe:**
  - Configured by default for a **Normally Closed (NC) fail-safe contact/loop wired to GND** with internal `INPUT_PULLUP` (`probe.active_low = false`, `probe.pull_up = true`): closed (`LOW`) in normal state, opens (`HIGH`) on contact or wire break.
  - Reuses `Stepper::ESP32::Pin` + `Stepper::ESP32::Endstop` (hardware GPIO ISR + FreeRTOS debounce task + edge callbacks) for immediate, low-latency contact detection and lift stop.
  - Configurable input polarity (`active_low`), internal pull mode (`pull_up`), debounce time, and vertical offset (`probe_offset_mm`) relative to the table surface.
- **Spindle-Running Detection Input:**
  - Low-voltage digital input driven by an external current/amp-meter sensor circuit (chosen deliberately instead of switching mains AC currents).
  - Indicates whether the router spindle is currently powered/spinning; configurable active polarity (`spindle_sensor_active_low`), internal pull mode (`spindle_sensor_pull_up`), and debounce.
- **Emergency Stop (E-Stop):**
  - Dedicated physical **Normally Closed (NC) E-stop switch wired to GND** with internal `INPUT_PULLUP` (`estop_active_low = false`, `estop_pull_up = true`) on a high-priority GPIO input (`Stepper::ESP32::Pin` + ISR posting `StopEventId::EMERGENCY_STOP_EVENT` via `stopEventPostISR()`).
  - Opening the switch or breaking the wire pulls the pin `HIGH`, immediately invoking driver E-stop on both axes and latching the system into a safe `ESTOP` state.

### 2.3 User Controls
- **Single Rotary Encoder (with integrated push button):**
  - Shared across Lift jogging, Fence jogging, Absolute target preselection, and OLED menu navigation.
- **Menu / Back / Abort Button (Dedicated physical button):**
  - Enters the OLED menu from the main operating screen.
  - Acts as **Back** (up one menu level) inside menus.
  - Acts as **Abort** when a move, homing, or probing sequence is active or paused.
  - Requires deliberate confirmation / hold-to-exit at the top-level menu to return to live axis control.
- **Axis Switch Control (*Open Decision*):**
  - Can be mapped either to a **dedicated physical Axis button** or to an **encoder gesture** (e.g., long press or double click) plus a top-level menu entry.
  - Input handling must remain abstracted behind logical UI events so the physical mapping can be changed without altering state-machine logic.

### 2.4 Indicator LEDs & Illuminated Pushbuttons
- **Integrated Pushbutton LEDs:**
  - `LED_MENU_BACK` (integrated in Menu / Back / Abort pushbutton):
    - **Off** on the main operating screen.
    - **Solid On** while navigating inside OLED menus.
    - **Pulse** during the hold-to-exit countdown from the top menu.
  - `LED_AXIS_SWAP` (optional dedicated Axis Switch illuminated pushbutton):
    - Reflects the currently active axis (**Off** = Lift active, **Solid On** = Fence active).
  - `LED_ZERO` (optional dedicated Zero illuminated pushbutton, default `GPIO3`):
    - Reflects whether temporary Work Zero (`WRK`) is active for the currently selected axis (**Solid On** = Work Zero active, **Off** = Real Zero / base reference active).
- **Dual-LED E-Stop & Status Indicators (Optional / Configurable):**
  - `LED_STATUS` (**E-Stop Green LED**): **Pulse** = Idle, not homed yet; **Fast Blink** = Moving / Homing / Probing; **Solid On** = Idle (both homed) or Paused; **Off** = Not ready to move (E-Stop latched, Error, or Spindle interlock).
  - `LED_STATUS_FAULT` (**E-Stop Red LED**): **Pulse** = E-Stop latched / Error; **Fast Blink** = Spindle interlock active or blocked; **Solid On** = Paused; **Off** = Ready / moving normally.
  - `LED_ONBOARD_RGB` (optional): Onboard addressable WS2812 RGB LED (`GPIO48` on DevKitC-1 v1.0 / `GPIO38` on v1.1) usable as a compact multi-color status indicator.
- **LED Patterns & Electrical Drive Notes:**
  - Non-blocking pattern engine supporting `Off`, `On`, `SlowBlink`, `FastBlink`, and optional LEDC PWM brightness/pulse with configurable `active_high`/`active_low` polarity.
  - **Electrical Drive:** Drive 3.3 V pushbutton/status LEDs through an appropriate current-limiting series resistor (keeping per-GPIO current modest, e.g., ≤ 12 mA). If the illuminated pushbuttons contain internal 5 V / 12 V / 24 V LED circuits, switch them via a low-side N-MOSFET or NPN transistor driver rather than connecting directly to an ESP32-S3 GPIO.

### 2.5 Display
- **OLED Display (Resolved — 128×64 SSD1309 I²C via `U8g2`):** Uses a `128×64` SSD1309 monochrome OLED over hardware I²C (`U8G2_SSD1309_128X64_NONAME0_F_HW_I2C`, configurable `oled_sda`/`oled_scl`).
- **Resolution-Independent Abstraction:** `UiEngine` renders strictly against `IDisplayCanvas` (`width()`, `height()`, `lineHeight()`, `textWidth()`), keeping UI layouts portable across different display controllers or resolutions.

### 2.6 Logical GPIO Signal Map (Configurable Defaults for ESP32-S3 N16R8)
All pins below are runtime-configurable via `/config.json` (`"pins"` section); `-1` disables optional signals.

| Signal Group | Logical Signal | Direction | Active State / Config | Default GPIO (N16R8) |
| :--- | :--- | :--- | :--- | :--- |
| **Lift Stepper** | `LIFT_STEP`, `LIFT_DIR`, `LIFT_EN` (opt.) | Output | Managed by `MCPWM::Driver` (`PinConfig`, shared EN with Fence) | `GPIO4`, `GPIO5`, `GPIO6` |
| **Lift Endstops** | `LIFT_ENDSTOP_MIN`, `LIFT_ENDSTOP_MAX` | Input | `EndstopConfig` (NC to GND, `pull_up=true`, `active_low=false`) | `GPIO15`, `GPIO16` |
| **Fence Stepper** | `FENCE_STEP`, `FENCE_DIR`, `FENCE_EN` (opt./shared) | Output | Shared `GPIO6` with `LIFT_EN` (frees `GPIO12`) | `GPIO10`, `GPIO11`, `GPIO6` |
| **Fence Endstops** | `FENCE_ENDSTOP_MIN`, `FENCE_ENDSTOP_MAX` (opt.) | Input | `EndstopConfig` (NC to GND, `pull_up=true`, `active_low=false`) | `GPIO17`, `-1` (`GPIO18` spare) |
| **Rotary Encoder** | `ENC_A`, `ENC_B` | Input | Quadrature, pull-up | `GPIO1`, `GPIO2` |
| **Encoder Button** | `ENC_SW` | Input | Active-low, debounced | `GPIO7` |
| **Menu / Back / Abort** | `BTN_MENU_BACK` | Input | Active-low, debounced | `GPIO13` |
| **Menu Button LED** | `LED_MENU_BACK` | Output | Configurable polarity / PWM | `GPIO41` |
| **Axis Switch (Optional)** | `BTN_AXIS_SWAP` | Input | Active-low, debounced (`-1` to disable) | `GPIO14` |
| **Axis Button LED (Opt.)** | `LED_AXIS_SWAP` | Output | Configurable polarity / PWM | `GPIO42` |
| **Zero Button (Optional)** | `BTN_ZERO` | Input | Active-low, debounced (`-1` to disable) | `GPIO12` |
| **Zero Button LED (Opt.)** | `LED_ZERO` | Output | Configurable polarity / PWM | `GPIO3` |
| **E-Stop Green LED (Opt.)** | `LED_STATUS` | Output | Configurable polarity / PWM | `GPIO38` |
| **E-Stop Red LED (Opt.)** | `LED_STATUS_FAULT` | Output | Configurable polarity / PWM | `GPIO47` |
| **Onboard RGB LED (Opt.)** | `LED_ONBOARD_RGB` | Output | WS2812 (`GPIO48` on N16R8 DevKitC-1) | `GPIO48` |
| **Emergency Stop** | `ESTOP_IN` | Input | NC to GND (`pull_up=true`, `active_low=false`), ISR → `StopEventLoop` | `GPIO21` |
| **Tool-Length Probe** | `PROBE_IN` | Input | `ESP32::Endstop`, NC to GND (`pull_up=true`, `active_low=false`) | `GPIO39` |
| **Spindle Sensor** | `SPINDLE_RUN_IN` | Input | Active-low (`pull_up=true`, `active_low=true`), configurable | `GPIO40` |
| **OLED Display** | `SDA`, `SCL` (I²C) | Output | Configurable I²C bus | `GPIO8`, `GPIO9` |

### 2.7 ESP32-S3 DevBoard Available Pins Reference Table (N16R8 Defaults)
Complete reference of all **45 physical ESP32-S3 GPIOs** (`GPIO0`–`GPIO21` and `GPIO26`–`GPIO48`; note that `GPIO22`–`GPIO25` do not exist on ESP32-S3 silicon).

| GPIO | Status | Key Peripherals / Notes | Assigned Signal (Default) |
| :--- | :--- | :--- | :--- |
| `GPIO0` | **Caution (Strapping)** | Boot mode strapping + onboard `BOOT` button; avoid pulling LOW at reset | `Reserved (Boot)` |
| `GPIO1` | **Safe GP** | `ADC1_CH0`, Touch, RTC GPIO | `ENC_A` |
| `GPIO2` | **Safe GP** | `ADC1_CH1`, Touch, RTC GPIO | `ENC_B` |
| `GPIO3` | **Caution (Strapping)** | JTAG source strapping, `ADC1_CH2`, RTC GPIO; usable if not strongly pulled at boot | `LED_ZERO` |
| `GPIO4` | **Safe GP** | `ADC1_CH3`, Touch, RTC GPIO | `LIFT_STEP` |
| `GPIO5` | **Safe GP** | `ADC1_CH4`, Touch, RTC GPIO | `LIFT_DIR` |
| `GPIO6` | **Safe GP** | `ADC1_CH5`, Touch, RTC GPIO | `LIFT_EN` + `FENCE_EN` (shared) |
| `GPIO7` | **Safe GP** | `ADC1_CH6`, Touch, RTC GPIO | `ENC_SW` |
| `GPIO8` | **Safe GP** | `ADC1_CH7`, Touch, RTC GPIO (common I²C `SDA`) | `OLED_SDA` |
| `GPIO9` | **Safe GP** | `ADC1_CH8`, Touch, RTC GPIO (common I²C `SCL`) | `OLED_SCL` |
| `GPIO10` | **Safe GP** | `ADC1_CH9`, SPI2 `CS` (`FSPICS0`), RTC GPIO | `FENCE_STEP` |
| `GPIO11` | **Safe GP** | `ADC2_CH0` *(avoid ADC2 when Wi-Fi active)*, SPI2 `MOSI`, RTC GPIO | `FENCE_DIR` |
| `GPIO12` | **Safe GP** | `ADC2_CH1` *(avoid ADC2 when Wi-Fi active)*, SPI2 `CLK`, RTC GPIO | `BTN_ZERO` |
| `GPIO13` | **Safe GP** | `ADC2_CH2` *(avoid ADC2 when Wi-Fi active)*, SPI2 `MISO`, RTC GPIO | `BTN_MENU_BACK` |
| `GPIO14` | **Safe GP** | `ADC2_CH3` *(avoid ADC2 when Wi-Fi active)*, RTC GPIO | `BTN_AXIS_SWAP` |
| `GPIO15` | **Safe GP** | `ADC2_CH4`, RTC GPIO (optional 32 kHz `XTAL_32K_P`) | `LIFT_ENDSTOP_MIN` |
| `GPIO16` | **Safe GP** | `ADC2_CH5`, RTC GPIO (optional 32 kHz `XTAL_32K_N`) | `LIFT_ENDSTOP_MAX` |
| `GPIO17` | **Safe GP** | `ADC2_CH6`, `UART1 TX`, RTC GPIO | `FENCE_ENDSTOP_MIN` |
| `GPIO18` | **Safe GP** | `ADC2_CH7`, `UART1 RX`, RTC GPIO | `Spare (e.g. FENCE_ENDSTOP_MAX)` |
| `GPIO19` | **Reserved (USB)** | Native USB `D-` (`USB_D-` for USB-Serial/JTAG), `ADC2_CH8` | `Reserved (USB)` |
| `GPIO20` | **Reserved (USB)** | Native USB `D+` (`USB_D+` for USB-Serial/JTAG), `ADC2_CH9` | `Reserved (USB)` |
| `GPIO21` | **Safe GP** | General-purpose digital I/O, RTC GPIO | `ESTOP_IN` |
| `GPIO26` | **Do Not Use** | Internal SPI Flash / PSRAM (`SPICS1` / bus) — unavailable | `Unavailable` |
| `GPIO27` | **Do Not Use** | Internal SPI Flash / PSRAM (`SPIHD`) — unavailable | `Unavailable` |
| `GPIO28` | **Do Not Use** | Internal SPI Flash / PSRAM (`SPIWP`) — unavailable | `Unavailable` |
| `GPIO29` | **Do Not Use** | Internal SPI Flash / PSRAM (`SPICS0`) — unavailable | `Unavailable` |
| `GPIO30` | **Do Not Use** | Internal SPI Flash / PSRAM (`SPICLK`) — unavailable | `Unavailable` |
| `GPIO31` | **Do Not Use** | Internal SPI Flash / PSRAM (`SPIQ`) — unavailable | `Unavailable` |
| `GPIO32` | **Do Not Use** | Internal SPI Flash / PSRAM (`SPID`) — unavailable | `Unavailable` |
| `GPIO33` | **Reserved (N16R8 OPI)** | Octal SPI PSRAM (`N8R8`, `N16R8`) — unavailable on N16R8 | `Unavailable (OPI PSRAM)` |
| `GPIO34` | **Reserved (N16R8 OPI)** | Octal SPI PSRAM (`N8R8`, `N16R8`) — unavailable on N16R8 | `Unavailable (OPI PSRAM)` |
| `GPIO35` | **Reserved (N16R8 OPI)** | Octal SPI PSRAM (`N8R8`, `N16R8`) — unavailable on N16R8 | `Unavailable (OPI PSRAM)` |
| `GPIO36` | **Reserved (N16R8 OPI)** | Octal SPI PSRAM (`N8R8`, `N16R8`) — unavailable on N16R8 | `Unavailable (OPI PSRAM)` |
| `GPIO37` | **Reserved (N16R8 OPI)** | Octal SPI PSRAM (`N8R8`, `N16R8`) — unavailable on N16R8 | `Unavailable (OPI PSRAM)` |
| `GPIO38` | **Safe GP** | Digital I/O; onboard WS2812 RGB on DevKitC-1 v1.1 | `LED_STATUS` (eStop Green) |
| `GPIO39` | **Safe GP** | Default `MTCK` (JTAG); free for general I/O when using native USB-JTAG | `PROBE_IN` |
| `GPIO40` | **Safe GP** | Default `MTDO` (JTAG); free for general I/O when using native USB-JTAG | `SPINDLE_RUN_IN` |
| `GPIO41` | **Safe GP** | Default `MTDI` (JTAG); free for general I/O when using native USB-JTAG | `LED_MENU_BACK` |
| `GPIO42` | **Safe GP** | Default `MTMS` (JTAG); free for general I/O when using native USB-JTAG | `LED_AXIS_SWAP` |
| `GPIO43` | **Reserved (UART0)** | `U0TXD` connected to USB-UART bridge on DevKitC-1 | `Reserved (Serial)` |
| `GPIO44` | **Reserved (UART0)** | `U0RXD` connected to USB-UART bridge on DevKitC-1 | `Reserved (Serial)` |
| `GPIO45` | **Caution (Strapping)** | `VDD_SPI` voltage strapping — **must stay LOW at boot** for 3.3 V flash; avoid | `Avoid` |
| `GPIO46` | **Caution (Strapping)** | Boot mode / ROM log strapping — **must stay LOW at boot**; avoid | `Avoid` |
| `GPIO47` | **Safe GP** | General-purpose digital I/O | `LED_STATUS_FAULT` (eStop Red) |
| `GPIO48` | **Safe GP** | Digital I/O; **onboard WS2812 RGB LED** on DevKitC-1 v1.0 | `LED_ONBOARD_RGB` |

**Pin Budget Summary:**
- **Available Safe GPIOs:** **25 pins** (or **23 pins** if keeping `GPIO38`/`GPIO48` reserved for the onboard RGB LED), plus **5 extra pins** (`GPIO33`–`GPIO37`) if using a non-Octal PSRAM module.
- **Estimated Project Usage:** ~**19–24 GPIOs** total (6 stepper signals [or 5 with shared `EN`], 3–4 endstops, 3 encoder, 1–2 buttons, 2–4 indicator LEDs, 1 E-stop, 1 probe, 1 spindle sensor, 2 I²C OLED pins). This fits comfortably within the 23–25 safe GPIOs without needing strapping pins (`0`, `3`, `45`, `46`) or UART0/USB pins.
- **MCPWM Fit:** ESP32-S3 provides 2 MCPWM peripheral groups (`0` and `1`), matching Lift (`Z`) and Fence (`X`) directly (`mcpwmGroupId = -1` auto-allocation).

### 2.8 Hardware Wiring & Connection Table (`+3.3V` vs. `GND`)
All mechanical switches and buttons use internal **`INPUT_PULLUP`** resistors enabled on the ESP32-S3 (`pull_up = true`), so **none of the mechanical switches wire directly to `+3.3V`**. Safety inputs (**E-Stop**, **Tool Probe**, **Endstops**) default to **Normally Closed (NC) fail-safe wiring to `GND`** (`active_low = false`, `pull_up = true`), while user pushbuttons and encoder switches default to **Normally Open (NO) to `GND`** (`active_low = true`).

| Signal | Default GPIO | Switch / Sensor Type | Internal Pull | Triggered Level | Physical Connection (`GND` vs. `+3.3V`) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`ESTOP_IN`** | `GPIO21` | **NC** switch *(fail-safe)* | `INPUT_PULLUP` | `HIGH` (open / broken wire) | Wire NC contacts between **`GPIO21`** and **`GND`** |
| **`PROBE_IN`** | `GPIO39` | **NC** probe / loop *(fail-safe)* | `PullUp` | `HIGH` (open / broken wire) | Wire NC probe switch/loop between **`GPIO39`** and **`GND`** |
| **`LIFT_ENDSTOP_MIN`** | `GPIO15` | **NC** limit switch *(fail-safe)* | `PullUp` | `HIGH` (open / broken wire) | Wire `COM`→**`GND`**, `NC`→**`GPIO15`** |
| **`LIFT_ENDSTOP_MAX`** | `GPIO16` | **NC** limit switch *(fail-safe)* | `PullUp` | `HIGH` (open / broken wire) | Wire `COM`→**`GND`**, `NC`→**`GPIO16`** |
| **`FENCE_ENDSTOP_MIN`** | `GPIO17` | **NC** limit switch *(fail-safe)* | `PullUp` | `HIGH` (open / broken wire) | Wire `COM`→**`GND`**, `NC`→**`GPIO17`** |
| **`FENCE_ENDSTOP_MAX`** | `-1` (`GPIO18` spare) | **NC** limit switch *(optional)* | `PullUp` | `HIGH` (open / broken wire) | Wire `COM`→**`GND`**, `NC`→assigned GPIO (`18`) when enabled |
| **`SPINDLE_RUN_IN`** | `GPIO40` | Open-collector / relay (`active_low=true`) | `INPUT_PULLUP` | `LOW` (pulled to GND) | Output pulls **`GPIO40`** to **`GND`** when running *(power sensor board via `+3.3V` / `GND` as required)* |
| **`ENC_A` / `ENC_B`** | `GPIO1`, `GPIO2` | Quadrature encoder | `INPUT_PULLUP` | `LOW` pulses | Common pin `C` → **`GND`**, `A`/`B` → **`GPIO1`/`GPIO2`** *(only connect module `VCC` to **`+3.3V`** if it has onboard pull-ups)* |
| **`ENC_SW`** | `GPIO7` | **NO** pushbutton | `INPUT_PULLUP` | `LOW` (pressed) | Wire switch between **`GPIO7`** and **`GND`** |
| **`BTN_MENU_BACK`** | `GPIO13` | **NO** pushbutton | `INPUT_PULLUP` | `LOW` (pressed) | Wire switch between **`GPIO13`** and **`GND`** |
| **`BTN_AXIS_SWAP`** | `GPIO14` | **NO** pushbutton *(optional)* | `INPUT_PULLUP` | `LOW` (pressed) | Wire switch between **`GPIO14`** and **`GND`** |
| **`BTN_ZERO`** | `GPIO12` | **NO** pushbutton *(optional)* | `INPUT_PULLUP` | `LOW` (pressed) | Wire switch between **`GPIO12`** and **`GND`** |
| **`OLED_SDA` / `OLED_SCL`** | `GPIO8`, `GPIO9` | SSD1309 I²C OLED | I²C pull-ups | — | `VCC` → **`+3.3V`**, `GND` → **`GND`**, `SDA` → **`GPIO8`**, `SCL` → **`GPIO9`** |

#### Polarity & Pull-Mode Configuration Matrix (`/config.json` & Web UI)
| Wiring Style | `*_active_low` | `*_pull_up` | ESP32 Pin Mode | Behavior |
| :--- | :--- | :--- | :--- | :--- |
| **NC switch to `GND`** *(default for E-Stop, Probe, Endstops)* | `false` | `true` | `INPUT_PULLUP` | Closed=`LOW` (normal); Open/cut wire=`HIGH` (**triggered**) |
| **NO switch / NPN sensor to `GND`** *(default for Spindle, Buttons)* | `true` | `true` | `INPUT_PULLUP` | Open=`HIGH` (normal); Closed=`LOW` (**triggered**) |
| **NO switch / PNP sensor to `+3.3V`** | `false` | `false` | `INPUT_PULLDOWN` | Open=`LOW` (normal); Driven to `+3.3V`=`HIGH` (**triggered**) |
| **NC switch to `+3.3V`** | `true` | `false` | `INPUT_PULLDOWN` | Closed=`HIGH` (normal); Open=`LOW` (**triggered**) |

> [!WARNING]
> **3.3 V GPIO Limit:** Never connect `+5V` (or higher) logic signals or switches powered from `5V` directly to any ESP32-S3 GPIO pin. Only use **`+3.3V`** for sensor pull-ups/VCC or add level shifting / opto-isolation.

---

## 3. Coordinate Systems, Zeroing & Tool Library

### 3.1 Startup & Reboot Policy
- **Runtime Reset on Boot:** After every power cycle or reboot, runtime axis positions, `homed` flags, active Real Zero, and Temporary Work Zero are **reset to zero / uncalibrated**. No stale physical position is assumed across reboots.
- **Persistent Data:** Configuration parameters, the Tool Library, and Lift/Fence presets are loaded from `LittleFS` on startup.

### 3.2 Homing Policy
- **Absolute Operations Require Homing:** Both Lift and Fence **must be homed** before any absolute move, preset recall, tool-change positioning, or auto tool-length probing is permitted.
- **Native Enforcement:** `LinearAxis::run()` natively rejects absolute moves when `!isHomed_` (`!task.moveRelative && !isHomed_`) and permits un-homed relative moves (`task.moveRelative == true`) while enforcing hardware limit protection (`limitProtection`).

### 3.3 Lift Axis (`Z`) — Three-Layer Coordinate Model
`LinearAxis` always remains in **Machine Coordinates** (`getPositionMm()`); the application's `Coordinate & Backlash Engine` translates user zero offsets on top **without** calling `LinearAxis::setPositionMm()` after homing. This preserves `LinearAxis`'s calibrated soft limits (`minLimit_`, `maxLimit_`) and machine-referenced presets.

1. **Machine Coordinate (`Z_mach`):**
   - Established when the Lift completes homing (`LinearAxis::getPositionMm()`). Used internally for soft limits, tool-change position, and probing bounds.
2. **"Real" Zero / Table Surface Zero (`Z_real_zero`):**
   - `0.0 mm` = router bit tip flush with the router table surface (`Z_table = Z_mach - Z_real_zero`).
   - Positive (`+mm`) = bit protruding above the table surface (cut height).
   - Negative (`-mm`) = bit retracted below the table surface.
   - Established via manual zeroing at the table surface or via the Auto Tool-Length Probe.
   - Stored in session runtime state and **always recallable** even after setting a temporary work zero.
3. **Temporary / Work Zero (`Z_work_offset`):**
   - Allows the user to zero the display at any arbitrary current height (`Z_work = Z_table - Z_work_offset`) to step/measure relative to a workpiece or setup point, **without overwriting `Z_real_zero`**.
   - The user can recall/return to the Real Zero reference at any time.
   - The OLED main screen must explicitly indicate whether `TBL` (Real Table Zero) or `WRK` (Temporary Work Zero) reference is currently displayed.

### 3.4 Fence Axis (`X`) — Dual Reference Modes
Like Lift, the Fence `LinearAxis` stays in **Machine Coordinates** (`X_mach`), while the `Coordinate & Backlash Engine` converts between machine coordinates and the active user reference:

1. **Spindle Center Reference (Default):**
   - `0.0 mm` aligns with the centerline of the router spindle (via calibrated `spindle_center_mach_mm` / home offset).
   - Automatically active as the default whenever **no tool is selected**.
2. **Tool Outer Diameter (Cutting Edge) Reference:**
   - Available when a tool with diameter $D$ is selected from the Tool Library.
   - `0.0 mm` = fence face flush with the outer circumference (workpiece-facing edge) of the router bit (`0 mm` cutting depth).
   - `+5.0 mm` = `5.0 mm` cutting depth into the workpiece (`+10.0 mm` = `10.0 mm` cutting depth, etc.).
   - Mathematical relationship (with configurable machine direction sign `fence_dir_sign` $\in \{+1, -1\}$):
     $$\text{cutting\_depth\_mm} = \text{spindle\_center\_mm} + \frac{D}{2}$$
     (i.e., moving to a cutting depth of `d` places the fence at `spindle_center_mm = d - D / 2` relative to the calibrated spindle center and `fence_dir_sign`, ensuring `0.0 mm` sits flush against the outer bit edge and `+d` increases the cut depth by `d`).

### 3.5 Tool Library
- Persistent list of `(name, diameter_mm)` entries for commonly used router bits (e.g., `"6mm Straight"`, `"12mm Rabbet"`, `"19mm Dado"`).
- Full CRUD (select, add, edit, delete) available via both the OLED menu and the Wi-Fi Web UI.
- Quick-access selection list on the OLED for fast switching at the router table.

### 3.6 Tool Change Workflow
- **Tool Change Position Action:**
  - Dedicated preset/action moving the Lift (and optionally Fence) to a configurable **Tool Change Position** (e.g., Lift at max height for easy collet access).
  - Blocked if the spindle-running sensor is active.
- **Recalibration Prompt (Non-Mandatory):**
  - Whenever **Tool Change Position** is used **or** a **different tool is selected** in the Tool Library, the UI prompts the user with a reminder to recalibrate/re-probe the Lift height.
  - Because the user may measure bit height manually (e.g., with setup blocks), recalibration is **optional / non-blocking** — dismissing the prompt continues normal operation.
- **Retention of Values:**
  - Triggering a tool change or selecting a new tool **retains all existing set values, presets, and prior calibration** until explicitly updated by the user.

---

## 4. Operating Modes, Motion Control & Backlash Compensation

### 4.1 Axis Parity & Active Axis Selection
- Fence controls **mimic Lift controls** identically (Relative jog, Absolute preselect, coarse/fine accuracy toggle, axis-specific presets).
- Only **one axis** (`LIFT` or `FENCE`) is actively controlled by the rotary encoder at any time.

### 4.2 Manual Control Modes & `ESP32_ModularStepper` Mapping

| Mode | Homing Required? | Encoder Turn Behavior | Encoder Button (Idle) | Driver Call (`LinearAxisTask`) |
| :--- | :--- | :--- | :--- | :--- |
| **Relative (Live Jog)** | No (limit-switch protected) | Immediately steps active axis up/down (`Lift`) or in/out (`Fence`) by the active step increment. | Toggles jog accuracy / step size (e.g., `1.0 mm` coarse ↔ `0.1 mm` fine). | `{ stepMm, jogVelocity, accel, decel, moveRelative = true }` |
| **Absolute (Preselect)** | Yes | Adjusts the **Target Position preview** without moving the motor. | Starts motion to the preselected Target Position *(step-size toggling in Absolute mode is an open UX detail)*. | `{ machineTargetMm, moveVelocity, accel, decel, moveRelative = false }` |

### 4.3 Active Motion Controls (Pause / Resume / Abort)
- **Encoder Button (while moving or paused):**
  - Press during active movement → **Pause** active axis via `StopController::pause(activeAxisId)` (or `stopEventPost(StopEventId::PAUSE_EVENT, { activeAxisId })`).
  - Press while paused → **Resume** active axis via `StopController::resume(activeAxisId)` (or `stopEventPost(StopEventId::RESUME_EVENT, { activeAxisId })`).
- **Menu / Back / Abort Button (while moving or paused):**
  - Immediately **Aborts** the active movement via `StopController::fastStop(activeAxisId)` (and calls `ESP32::Homing::abortHoming()` if a homing sequence is active), then returns to idle.
- **E-Stop Button (anytime):**
  - Immediately triggers `stopEventPostISR(StopEventId::EMERGENCY_STOP_EVENT, { StopEventData::ALL_TARGETS, disableDriver })`.

### 4.4 Presets (Separate per Axis)
- Lift presets and Fence presets are stored as **separate lists** (`name`, `position_mm`).
- **Context-Sensitive Display:** Only presets belonging to the **currently active axis** are shown in the Presets menu.
- Users can **Recall** a preset (requires the active axis to be homed), **Save Current Position** as a new/updated preset, or **Delete/Rename** presets (via OLED or Web UI).

### 4.5 Backlash Compensation
- Implemented in the `Coordinate & Backlash Engine` above `LinearAxis`, configurable independently per axis:
  - `enabled` (`bool`)
  - `overshoot_mm` (in `mm`, e.g., `1.0 mm` – `2.0 mm`)
  - `approach_dir` (`+1` or `-1` — e.g., Lift always approaches final height **upward** from below to load the leadscrew against gravity; Fence always approaches from a consistent side).
- **Behavior:**
  - On **Absolute, Preset, and Positioning moves** that approach from the opposite direction (or within backlash range), the controller executes a two-step `LinearAxisTask` sequence: first move to `target_mach - (approach_dir * overshoot_mm)` (clamped within soft limits), wait for `Stepper::State::Stopped`, then move to `target_mach` in `approach_dir`.
  - Configurable option (`backlash_on_jog`) for whether backlash pre-approach also triggers when reversing direction during **Relative jogging**, or applies strictly to Absolute/Preset positioning.

---

## 5. Automatic Tool-Length Probing Sequence (Two-Stage)

### 5.1 Preconditions
1. **Spindle NOT running** (verified continuously via `SPINDLE_RUN_IN`).
2. **Both Lift and Fence are homed.**
3. **User confirmation** on OLED (explicit prompt verifying the touch block is clear/ready and router is off).

### 5.2 Sequence Flow

```mermaid
flowchart TD
    A["Start Auto-Probe (User Confirmed)"] --> B{"Spindle Running?"}
    B -- Yes --> ERR["Abort & Warn: Spindle Active"]
    B -- No --> C["1. Move Lift down to safe clearance Z"]
    C --> D["2. Move Fence to fence_probe_pos_mm"]
    D --> E["3. Stage 1: Lift UP at probe_fast_speed"]
    E --> F{"Probe Contact?"}
    F -- Limit / Max Travel --> ERR2["Abort: Probe Not Found"]
    F -- Contact --> G["Stop & Record Coarse Z"]
    G --> H["4. Retract Lift DOWN by probe_backoff_mm"]
    H --> I["5. Stage 2: Lift UP at probe_slow_speed"]
    I --> J{"Probe Contact?"}
    J -- Limit / Timeout --> ERR2
    J -- Contact --> K["6. Compute & Store Real Table Zero\n(Z_contact - probe_offset_mm)"]
    K --> L["7. Retract Lift DOWN by probe_retract_mm"]
    L --> M["8. Move Fence to fence_safe_pos_mm"]
    M --> N["Done: Display New Table Zero"]
```

### 5.3 `ESP32_ModularStepper` Integration Detail
- **Probe Edge Detection:** The probe uses `Stepper::ESP32::Pin` + `Stepper::ESP32::Endstop` with a registered rising/triggered callback that immediately calls `liftAxis.fastStop()` (or `stop()`) and notifies the probing orchestrator task.
- **Bounded Approach Moves:** Both Stage 1 (fast) and Stage 2 (slow) upward probe moves specify a bounded positive relative distance in `LinearAxisTask` (`moveRelative = true`, `position = maxSearchDistMm > 0`) as a safety travel limit (while constant velocity mode is also supported upstream).
- **Zero Calculation:** After Stage 2 halts and settles (`Stepper::State::Stopped`), read `Z_contact_mach = liftAxis.getPositionMm()` and store `Z_real_zero = Z_contact_mach - probe_offset_mm`.

### 5.4 Configurable Probe Parameters
- `lift_probe_start_mm`: Safe lowered Lift starting height before moving the fence over the bit.
- `fence_probe_pos_mm`: Fence machine coordinate placing the metal touch block directly above the router bit.
- `probe_fast_speed_mm_s`: Stage 1 approach speed.
- `probe_backoff_mm`: Downward retract distance between Stage 1 and Stage 2.
- `probe_slow_speed_mm_s`: Stage 2 precision approach speed.
- `probe_offset_mm`: Vertical height of the probe trigger surface above the router table surface (`0.0 mm`).
- `probe_retract_mm`: Downward Lift retraction after Stage 2 contact.
- `fence_safe_pos_mm`: Safe clearance position where the Fence returns after probing completes.

*(Note: During any active step above, pressing `BTN_MENU_BACK` aborts via `fastStop`, `ENC_SW` pauses/resumes via `StopController`, `ESTOP_IN` triggers E-stop via `StopEventLoop`, and `SPINDLE_RUN_IN` going active immediately aborts and locks out motion.)*

---

## 6. Safety & Interlock Rules

### 6.1 Spindle-Running Input Interlock
- Because `SPINDLE_RUN_IN` monitors spindle state without switching mains AC:
  - **Always Blocked While Spindle Is Running:**
    - Axis Homing (Lift or Fence)
    - Auto Tool-Length Probing
    - Go to Tool Change Position
  - **Configurable Policy for Normal Positioning:** Config flag (`block_jog_while_spindle_running`, optional/configurable) determines whether normal manual/preset moves remain allowed for cut adjustments while spinning or are also restricted.
  - **Runtime Trigger:** If the spindle turns on *during* a blocked automated sequence (homing, probing, tool-change move), immediately abort/stop motion (`StopController::fastStopAll()`, `ESP32::Homing::abortHoming()`) and display a high-visibility warning dialog.

### 6.2 Emergency Stop (E-Stop)
- Uses `ESP32::StopEventLoop` (`stopEventLoopCreate()`, `stopEventLoopAttachController(stopController)`) bridging to `Generic::StopController` (`AXIS_ID_LIFT = 0`, `AXIS_ID_FENCE = 1`).
- E-stop ISR or highest-priority task posts `StopEventId::EMERGENCY_STOP_EVENT` with `StopEventData::ALL_TARGETS`.
- `Axis::emergencyStop()` natively stops motion and clears `isHomed_` and `isHoming_` on both axes.
- System enters latched `ESTOP` state and blocks all motion until the physical E-stop switch is released **and** the user acknowledges the alert on the OLED, which calls `StopController::clearEmergencyStopAll(enableDrivers)`. Re-homing is required before absolute moves.

### 6.3 Soft Limits
- Configurable `min_mm` and `max_mm` per axis in machine coordinates.
- `LinearAxis::run()` enforces `minLimit_` and `maxLimit_` natively whenever `isHomed() == true` (and `Homing::Strategy::MinThenMax` / `MaxThenMin` automatically calls `axis.setLimits(minPos, maxPos)` upon dual-endstop calibration).
- Additionally, the application layer validates both the final target and any backlash overshoot target against soft limits before starting multi-step moves.

### 6.4 Safe Menu Exit Guard
- Returning from the top-level OLED menu back to live axis control **must not happen accidentally** (since turning the encoder immediately jogs an axis in Relative mode).
- Exiting the top-level menu requires either:
  - **Long-press** on the Menu/Back button accompanied by an **on-screen graphical progress bar** filling over the hold duration (e.g., `600 ms`–`800 ms`), **or**
  - An explicit confirmation prompt (`"Exit Menu? [Yes / No]"`).
- Releasing the button before the bar completes leaves the user safely inside the menu.

---

## 7. User Interface & Menu Structure (OLED)

### 7.1 Main Operating Screen (Resolution-Independent Layout)
The main screen adapts to the selected OLED resolution while always surfacing these core indicators:
- **Header / Status Bar:** Active Axis badge (`[LIFT]` / `[FENCE]`), Mode (`REL` / `ABS`), Homed icon/flag, Spindle-Running warning icon (when active), Motion state (`IDLE` / `MOVING` / `PAUSED`).
- **Primary Readout:** Current position in `mm` (e.g., `+12.4 mm`) with clear reference tag:
  - For Lift: `TBL` (Real Table Zero) vs. `WRK` (Temporary Work Zero).
  - For Fence: `CTR` (Spindle Center) vs. `OD` (Outer Diameter / Cut Depth).
- **Secondary Line:**
  - In `REL` mode: Active step size (`Step: 1.00mm (COARSE)`).
  - In `ABS` mode: Preselected target (`Tgt: +15.0 mm`).
  - Active Tool diameter badge (`D12.0`) alongside the DRO when a tool is active.
- **Two-Box Soft-Key Footer Bar (`y = 50..63` on `128×64`):** Every screen and overlay displays two framed rectangular button captions at the bottom of the display matching the two physical buttons directly below the OLED: **Left box** (`ENC_SW`) and **Right box** (`BTN_MENU_BACK`). Transient toasts and the hold-to-exit progress bar temporarily occupy this same `14 px` bottom band when active.

### 7.2 Navigation Rules
- **From Main Screen:** Press `BTN_MENU_BACK` → Enter First-Level **Quick Select Menu** (`2 / 4 / 6` rectangular icon tiles rotated in cyclic clockwise order).
- **Inside Menus:**
  - Rotate Encoder → Cycle tiles (Quick Menu) / scroll items / adjust numeric values.
  - Short-press `ENC_SW` → Activate tile / enter submenu / confirm selection / toggle value.
  - Short-press `BTN_MENU_BACK` → Back one level / cancel edit.
  - Long-press `BTN_MENU_BACK` (with progress bar) at top level (`QuickMenu`) → Exit Menu to Main Screen.

### 7.3 Menu Tree

```text
Main Screen (Live Control)
 └── [BTN_MENU_BACK] Quick Select Menu (4 cyclic icon tiles)
      ├── 0 (UL): Home Active Axis
      ├── 1 (UR): Auto Tool-Length Probe
      ├── 2 (LR): Settings -> Full List Menu
      └── 3 (LL): Set Real Zero Here (Lift Table = 0)
           ├── 1. Switch Axis (Lift <-> Fence)
      ├── 2. Control Mode (Relative <-> Absolute)
      ├── 3. Presets (Active Axis Only)
      │    ├── <Preset 1..N> -> Move to Preset
      │    ├── + Save Current Position
      │    └── Manage Presets (Rename / Delete)
      ├── 4. Zero & Calibration
      │    ├── Home Lift
      │    ├── Home Fence
      │    ├── Home Both Axes
      │    ├── Auto Tool-Length Probe
      │    ├── Set Real Zero Here (Lift Table = 0)
      │    ├── Recall Real Zero (Switch back to Table Ref)
      │    └── Set / Clear Temp Work Zero
      ├── 5. Tools & Tool Change
      │    ├── Select Tool (Quick List)
      │    ├── Fence Ref: Center <-> Outer Diameter
      │    ├── Go to Tool Change Position
      │    └── Manage Tool Library (Add / Edit / Delete)
      └── 6. Settings
           ├── Jog Step Sizes (Coarse / Fine)
           ├── Backlash Compensation (Lift / Fence)
           ├── Probe Config (Speeds / Offset / Safe Pos)
           ├── Axis Limits & Tool-Change Pos
           ├── Safety & Sensor Polarity
           ├── Wi-Fi & Web UI (Enable / Info / AP Reset)
           └── Save / Reset Defaults
```

---

## 8. Configuration Storage & Wi-Fi Web UI

### 8.1 On-ESP32 Storage (`LittleFS`)
- All persistent data is stored as human-readable **JSON** files in ESP32 internal flash (`LittleFS`):
  - `/config.json` — Hardware/driver parameters, axis limits, motion/homing tuning, step sizes, backlash, probe parameters, tool-change position, Wi-Fi settings, and `schema_version`.
  - `/tools.json` — Tool Library array (`id`, `name`, `diameter_mm`).
  - `/presets.json` — Separate `lift` and `fence` preset arrays (`name`, `position_mm`).
- **Reliability Rules:**
  - Auto-create valid default files if missing or corrupted on first boot.
  - Atomic saves via write-to-temp-file + rename (`*.tmp` → `*.json`).
  - Bounds validation before persisting changes from either the OLED menu or Web UI (including enforcing `homing.backoff_mm >= 0.0f` and `min_mm < max_mm`).

### 8.2 Example Configuration Schema (`/config.json`)

```json
{
  "schema_version": 1,
  "ui": {
    "menu_exit_hold_ms": 700,
    "toast_duration_ms": 2000,
    "coarse_step_mm": 1.0,
    "fine_step_mm": 0.1,
    "ultrafine_step_mm": 0.01
  },
  "indicators": {
    "active_high": true,
    "pwm_enabled": true,
    "brightness_pct": 80,
    "blink_slow_ms": 600,
    "blink_fast_ms": 150
  },
  "pins": {
    "lift_step": 4,
    "lift_dir": 5,
    "lift_enable": 6,
    "lift_endstop_min": 15,
    "lift_endstop_max": 16,
    "fence_step": 10,
    "fence_dir": 11,
    "fence_enable": 6,
    "fence_endstop_min": 17,
    "fence_endstop_max": -1,
    "oled_sda": 8,
    "oled_scl": 9,
    "encoder_a": 1,
    "encoder_b": 2,
    "encoder_sw": 7,
    "btn_menu_back": 13,
    "btn_axis_swap": 14,
    "btn_zero": 12,
    "estop": 21,
    "probe": 39,
    "spindle_run": 40,
    "led_menu_back": 41,
    "led_axis_swap": 42,
    "led_status": 38,
    "led_status_fault": 47,
    "led_zero": 3,
    "led_onboard_rgb": 48,
    "lift_endstop_active_low": false,
    "lift_endstop_pull_up": true,
    "fence_endstop_active_low": false,
    "fence_endstop_pull_up": true
  },
  "lift": {
    "steps_per_rev": 200,
    "microsteps": 16,
    "gear_ratio": 1.0,
    "mm_per_rev": 4.0,
    "jog_velocity_mm_s": 25.0,
    "move_velocity_mm_s": 30.0,
    "accel_mm_s2": 200.0,
    "decel_mm_s2": 200.0,
    "fast_stop_decel_mm_s2": 1000.0,
    "min_mm": -125.0,
    "max_mm": 0.0,
    "tool_change_mm": -5.0,
    "backlash_enabled": true,
    "backlash_overshoot_mm": 1.5,
    "backlash_approach_dir": 1,
    "backlash_on_jog": false,
    "homing": {
      "strategy": "MinThenMax",
      "fast_velocity_mm_s": 15.0,
      "slow_velocity_mm_s": 5.0,
      "retract_mm": 5.0,
      "backoff_mm": 2.0,
      "max_travel_mm": 150.0,
      "home_pos_mm": 0.0
    }
  },
  "fence": {
    "steps_per_rev": 200,
    "microsteps": 16,
    "gear_ratio": 1.0,
    "mm_per_rev": 8.0,
    "jog_velocity_mm_s": 40.0,
    "move_velocity_mm_s": 50.0,
    "accel_mm_s2": 400.0,
    "decel_mm_s2": 400.0,
    "fast_stop_decel_mm_s2": 1500.0,
    "has_max_endstop": false,
    "min_mm": -10.0,
    "max_mm": 150.0,
    "dir_sign": 1,
    "probe_pos_mm": 0.0,
    "safe_pos_mm": 50.0,
    "tool_change_mm": 80.0,
    "backlash_enabled": true,
    "backlash_overshoot_mm": 1.5,
    "backlash_approach_dir": 1,
    "backlash_on_jog": false,
    "homing": {
      "strategy": "Min",
      "fast_velocity_mm_s": 30.0,
      "slow_velocity_mm_s": 5.0,
      "retract_mm": 5.0,
      "backoff_mm": 2.0,
      "max_travel_mm": 200.0,
      "home_pos_mm": -10.0
    }
  },
  "probe": {
    "active_low": false,
    "pull_up": true,
    "debounce_ms": 15,
    "offset_mm": 19.0,
    "lift_start_mm": -30.0,
    "fast_speed_mm_s": 8.0,
    "slow_speed_mm_s": 1.5,
    "backoff_mm": 3.0,
    "retract_mm": 5.0
  },
  "safety": {
    "estop_active_low": false,
    "estop_pull_up": true,
    "spindle_sensor_active_low": true,
    "spindle_sensor_pull_up": true,
    "spindle_debounce_ms": 50,
    "block_jog_while_spindle_running": false
  },
  "wifi": {
    "enabled_on_boot": false,
    "mode": "AP",
    "ap_ssid": "RouterLift-Setup",
    "ap_password": "routerlift",
    "sta_ssid": "",
    "sta_password": ""
  }
}
```

### 8.3 Wi-Fi Web UI
- **Networking:**
  - Toggleable from the OLED Settings menu (can remain off during normal woodworking if desired).
  - Defaults to **Wi-Fi AP mode** (`RouterLift-Setup`) for standalone workshop use, with optional **STA mode** (plus automatic AP fallback if STA connection fails).
- **Capabilities:**
  - **Config Editor:** Form-based settings editor + raw JSON view/validation.
  - **Tool Library Manager:** Add, edit, and delete `(name, diameter_mm)` entries.
  - **Preset Manager:** Separate management tabs for Lift presets and Fence presets.
  - **Backup & Restore:** Download/upload `/config.json`, `/tools.json`, and `/presets.json`.
  - **Live Status Dashboard (Read-Only):** Displays active axis, current positions, homed flags, active tool, and spindle-running state.
- **Safety Boundary:** The Web UI is strictly for **configuration, library management, and read-only status monitoring** — it exposes **no remote motor actuation or jogging endpoints**.

---

## 9. Software Architecture & FreeRTOS Design

### 9.1 Layered Architecture

```mermaid
flowchart TB
    subgraph UI["UI & Connectivity"]
        OLED["UI / Menu Engine\n(Screen Router, Widgets, Hold-to-Exit)"]
        WEB["Wi-Fi Web UI\n(HTTP Server, REST JSON API)"]
    end

    subgraph CORE["Core Control & Safety"]
        SM["System State Machine\n(IDLE / MOVING / PAUSED / HOMING / PROBING / ESTOP)"]
        COORD["Coordinate & Backlash Engine\n(Table/Work Zero, Center/OD, Overshoot)"]
        SAFE["Safety Interlock Guard\n(E-Stop, Spindle Sensor, Soft Limits)"]
        AXMGR["AxisManager Facade\n(Config Mapping & Lifecycle)"]
    end

    subgraph STORAGE["Persistence"]
        CFG["Storage Manager\n(LittleFS JSON: Config, Tools, Presets)"]
    end

    subgraph STEPPER["ESP32_ModularStepper (v0.1.0) & HAL"]
        STEP["LinearAxisAssembly x2\n(MCPWM Driver, Generator, LinearAxis, Endstops)"]
        STOP["StopController + ESP32::StopEventLoop\n+ ESP32::Homing"]
        INP["Input Manager\n(Encoder, Buttons, Probe Endstop, Spindle, E-Stop)"]
        DISP["OLED Display Adapter\n(Resolution-Independent Canvas)"]
        LED["Indicator / LED Manager\n(Button LEDs & Status LEDs)"]
    end

    OLED --> SM
    OLED --> CFG
    WEB --> CFG
    WEB -. Read-Only Status .-> SM
    SM --> COORD
    SM --> SAFE
    SM --> AXMGR
    SM -. Status Snapshot .-> LED
    OLED -. Menu / Hold State .-> LED
    AXMGR --> STEP
    AXMGR --> STOP
    INP --> SAFE
    INP --> SM
    INP --> OLED
    OLED --> DISP
```

### 9.2 FreeRTOS Task Layout
Aligned with `sketch.yaml` (`LoopCore=1`, `EventsCore=1`, `esp32:esp32:esp32s3`):

**`ESP32_ModularStepper`-Managed Tasks & Event Loops:**
- **`ESP32::StopEventLoop` (`configMAX_PRIORITIES - 1`, Core 1):** Dispatches pause/resume/fast-stop/E-stop events to `StopController`.
- **`ESP32::MCPWM::Driver` / `Generator`:** Hardware MCPWM step-pulse generation and motion profile update task.
- **`ESP32::Endstop` Tasks:** Per-endstop (and probe) ISR + FreeRTOS debounce task triggering registered callbacks.
- **`ESP32::Homing` Task (Transient):** Background FreeRTOS task spawned by `homeAsync()`.

**Application Tasks:**
1. **`Safety & Motion Supervisor Task` (High Priority):**
   - Polls debounced E-stop and Spindle-Running sensor; consumes motion/homing/probe commands from a FreeRTOS queue; drives the State Machine, multi-step Backlash moves, and Probing sequence via `AxisManager`.
   - Publishes an immutable `SystemStatusSnapshot` (mutex-protected or double-buffered) for UI, Indicator/LED, and Web UI consumers.
2. **`UI & Input Task` (Medium Priority):**
   - Reads the rotary encoder and physical buttons; runs menu navigation, hold-to-exit timer bar, non-blocking `IndicatorManager` LED patterns, and OLED rendering at a steady refresh rate (~20–30 Hz when active/animating, lower when idle).
3. **`Web / Connectivity Task` (Low Priority, Conditional):**
   - Started only when Wi-Fi is enabled; serves the Web UI and processes config/tool/preset updates through the thread-safe `Storage Manager`.

### 9.3 Numeric Representation & `ESP32_ModularStepper` Integration Notes
- **Standardize on `float` (`mm`, `mm/s`, `mm/s²`):** While `ESP32_ModularStepper` depends on `FixedPoints` (`UQ20x12`) internally inside its pulse generator, all public `LinearAxis`, `Homing`, and `Config` APIs operate in standard `float`. The application layer standardizes on `float` to match the driver API without conversion drift.
- **Resolved Upstream in `ESP32_ModularStepper`:**
  - `Homing::home()` now guards the final `backoffFromEndstop()` call with `config.backoffDistance > 0.0f`, allowing `backoffDistance == 0.0f` ("stay on switch").
  - `Axis::minLimit_` now defaults to `std::numeric_limits<float>::lowest()` instead of `min()`, preventing unintentional clamping of `<= 0.0 mm` coordinates.
  - `LinearAxis::run(LinearAxisTask)` now implements constant velocity mode (`moveRelative && position == 0.0f`)—which also fixes `Homing::Config::maxTravelDistance = 0.0f`—and `LinearAxis::run(0.0f, ...)` safely returns without moving.
- **Design Guards in RouterLift:**
  1. **Zero-distance relative jog guard:** `AxisManager::moveRelative()` returns early when `distanceMm == 0.0f` before building a `LinearAxisTask`, ensuring a zero-mm jog never triggers constant velocity mode.
  2. **Defense-in-depth limits:** Explicit `hasSoftLimits = true` (`minLimit < maxLimit`), non-negative homing backoff validation (`backoff_mm >= 0.0f`), and bounded probe search distances remain enabled.

---

## 10. Suggested Implementation Phases

| Phase | Milestone | Key Deliverables |
| :--- | :--- | :--- |
| **Phase 1** | **Config & Data Models** | `LittleFS` setup, `ConfigStore`, `ToolLibrary`, `PresetStore`, JSON serialization/validation, unit/serial sanity tests. |
| **Phase 2** | **Hardware & `ESP32_ModularStepper` Integration** | `AxisManager` wrapping `LinearAxisAssembly` ×2, `StopController`, `StopEventLoop`, and `ESP32::Homing`; `InputManager` (encoder, buttons, probe `ESP32::Endstop`, spindle sensor, E-stop); `IndicatorManager` (button/status LEDs). |
| **Phase 3** | **Core Motion, Coordinates & Safety** | `SystemStateMachine`, Lift Real/Work zeroing, Fence Center/OD math, Backlash controller, Safety interlocks. |
| **Phase 4** | **Homing & Two-Stage Auto-Probe** | Lift/Fence homing orchestrator, two-stage probing sequence, tool-change positioning, non-mandatory recalibration prompt. |
| **Phase 5** | **OLED UI, Menu System & LED Patterns** | Resolution-independent display adapter, main screen, menu tree, presets/tool screens, hold-to-exit progress bar, LED state pattern hookup. |
| **Phase 6** | **Wi-Fi Web UI & End-to-End Testing** | AP/STA Wi-Fi manager, REST endpoints, embedded Web UI (config/tools/presets/backup), hardware bench verification. |

---

## 11. Open Decisions & Deferred Items

1. **ESP32-S3 Module Variant & `sketch.yaml` (Resolved — N16R8):** `sketch.yaml` now targets `esp32:esp32:esp32s3` (`FlashSize=16M`, `PSRAM=opi`), `GPIO33`–`GPIO37` are locked out for OPI PSRAM, and `GPIO48` is assigned to the onboard RGB LED (all pins remain overridable in `/config.json`).
2. **Illuminated Pushbutton Count & LED Voltage:** Confirm how many illuminated buttons and status LEDs will be wired, and whether their integrated LEDs are 3.3 V (series resistor) or 5 V / 12 V / 24 V (transistor driver).
3. **Shared vs. Individual Stepper Enable Pin:** `LinearAxisAssembly::create()` supports either separate enable pins per axis or a single `sharedEnablePin` (configured automatically when `pins.lift_enable == pins.fence_enable`) — confirm final hardware wiring.
4. **Fence Limit Switches:** Confirm whether Fence uses Min-only or Min + Max switches (`fence.has_max_endstop`).
5. **Axis Switch Interaction:** Decide between a dedicated physical Axis button vs. an encoder gesture (long-press / double-click).
6. **OLED Hardware & Resolution (Resolved — 128×64 SSD1309):** `U8g2` (`2.36.19`) is configured in `sketch.yaml` with `U8g2Display` driving a `128×64` SSD1309 over hardware I²C via `IDisplayCanvas`.
7. **Step-Size Toggle in Absolute Mode:** Confirm whether pressing the encoder button while idle in `ABS` mode executes the preselected target immediately (current baseline) and accuracy is changed via menu/double-press, or vice versa.
8. **Final Hardware Pin Overrides:** Adjust the N16R8 defaults in `/config.json` (`"pins"`) if physical PCB/enclosure routing requires different GPIOs.
