#pragma once

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <pgmspace.h>
#define RL_PROGMEM PROGMEM
#else
#define RL_PROGMEM
#endif

namespace RouterLift {

/// Embedded single-page configuration and read-only status monitor Web UI.
/// Deliberately contains ZERO remote motor actuation or jogging controls.
inline constexpr char kWebUiIndexHtml[] RL_PROGMEM = R"RL_HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RouterLift Config &amp; Monitor</title>
<style>
:root{
  --bg:#12151a;--panel:#1b2028;--panel2:#232a35;--border:#313b4a;
  --text:#e8edf5;--muted:#98a4b7;--accent:#f59e0b;--accent2:#38bdf8;
  --ok:#22c55e;--warn:#f59e0b;--bad:#ef4444;
}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;font-size:14px;line-height:1.45}
header{background:var(--panel);border-bottom:1px solid var(--border);padding:12px 16px;display:flex;flex-wrap:wrap;gap:10px;align-items:center;justify-content:space-between}
.brand h1{margin:0;font-size:18px;letter-spacing:.3px}
.brand .sub{font-size:12px;color:var(--muted)}
.pill{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;font-size:12px;font-weight:600;background:var(--panel2);border:1px solid var(--border)}
.pill.ok{border-color:var(--ok);color:var(--ok)}
.pill.warn{border-color:var(--warn);color:var(--warn)}
.pill.bad{border-color:var(--bad);color:var(--bad)}
nav{display:flex;gap:6px;padding:10px 16px;background:var(--panel);border-bottom:1px solid var(--border);overflow-x:auto}
nav button{background:transparent;color:var(--muted);border:1px solid transparent;padding:8px 14px;border-radius:6px;cursor:pointer;font-weight:600}
nav button.active{background:var(--panel2);color:var(--accent);border-color:var(--border)}
main{max-width:1100px;margin:0 auto;padding:16px}
.tab{display:none}
.tab.active{display:block}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:12px;margin-bottom:14px}
.card{background:var(--panel);border:1px solid var(--border);border-radius:8px;padding:14px}
.card h2,.card h3{margin:0 0 10px 0;font-size:15px;color:var(--accent2);display:flex;justify-content:space-between;align-items:center}
.big{font-size:28px;font-weight:700;font-variant-numeric:tabular-nums;margin:4px 0}
.kv{display:flex;justify-content:space-between;padding:4px 0;border-bottom:1px dashed #29313d;font-size:13px}
.kv:last-child{border-bottom:none}
.kv span:first-child{color:var(--muted)}
.toolbar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-bottom:12px}
button.btn{background:var(--panel2);color:var(--text);border:1px solid var(--border);padding:7px 12px;border-radius:6px;cursor:pointer;font-weight:600;font-size:13px}
button.btn.primary{background:var(--accent);color:#111;border-color:var(--accent)}
button.btn.danger{background:#3a181b;color:#fca5a5;border-color:#7f1d1d}
button.btn:hover{filter:brightness(1.1)}
input,select,textarea{background:var(--bg);color:var(--text);border:1px solid var(--border);border-radius:5px;padding:6px 8px;font-size:13px;width:100%}
textarea.raw{font-family:ui-monospace,SFMono-Regular,Consolas,monospace;min-height:420px;font-size:12px;line-height:1.4}
.fgrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:10px}
label.fld{display:flex;flex-direction:column;gap:4px;font-size:12px;color:var(--muted)}
label.chk{display:flex;flex-direction:row;align-items:center;gap:8px;font-size:13px;color:var(--text);padding-top:16px}
label.chk input{width:auto}
table{width:100%;border-collapse:collapse;margin-top:8px}
th,td{text-align:left;padding:7px 8px;border-bottom:1px solid var(--border)}
th{color:var(--muted);font-size:12px;text-transform:uppercase}
.notice{padding:10px 12px;border-radius:6px;margin-bottom:12px;border:1px solid var(--border);background:var(--panel2);display:none}
.notice.show{display:block}
.notice.ok{border-color:var(--ok);color:#bbf7d0}
.notice.bad{border-color:var(--bad);color:#fecaca}
.note{font-size:12px;color:var(--muted);margin:6px 0}
.sec{margin-bottom:12px}
.sec summary{cursor:pointer;font-weight:700;color:var(--accent);padding:6px 0}
</style>
</head>
<body>
<header>
  <div class="brand">
    <h1>RouterLift Web Console</h1>
    <div class="sub">Configuration, Libraries &amp; Read-Only Status Monitor (No Remote Motion)</div>
  </div>
  <div>
    <span id="connPill" class="pill warn">Connecting...</span>
    <span id="safetyPill" class="pill">--</span>
  </div>
</header>
<nav>
  <button class="active" data-tab="status">Status (Read-Only)</button>
  <button data-tab="config">Config &amp; Pins</button>
  <button data-tab="tools">Tool Library</button>
  <button data-tab="presets">Presets</button>
</nav>
<main>
  <div id="globalNotice" class="notice"></div>

  <!-- STATUS TAB -->
  <section id="tab-status" class="tab active">
    <div class="toolbar">
      <button class="btn" id="btnPollToggle">Pause Auto-Refresh</button>
      <button class="btn" onclick="refreshStatus()">Refresh Now</button>
      <span class="note" id="pollNote">Polling /api/status every 1.5 s</span>
    </div>
    <div class="grid">
      <div class="card">
        <h2>Controller <span id="stState" class="pill">--</span></h2>
        <div class="kv"><span>Active Axis</span><strong id="stAxis">--</strong></div>
        <div class="kv"><span>Control Mode</span><strong id="stMode">--</strong></div>
        <div class="kv"><span>Step Preset</span><strong id="stStep">--</strong></div>
        <div class="kv"><span>ABS Target</span><strong id="stTarget">--</strong></div>
        <div class="kv"><span>Recal Prompt</span><strong id="stRecal">--</strong></div>
        <div class="kv"><span>Last Block</span><strong id="stBlock">--</strong></div>
      </div>
      <div class="card">
        <h2>Lift (Z) <span id="stLiftBadge" class="pill">--</span></h2>
        <div class="big" id="stLiftDisp">-- mm</div>
        <div class="kv"><span>Reference</span><strong id="stLiftRef">--</strong></div>
        <div class="kv"><span>Machine Pos</span><strong id="stLiftMach">--</strong></div>
        <div class="kv"><span>Real Zero Set</span><strong id="stLiftZero">--</strong></div>
        <div class="kv"><span>Moving / Paused</span><strong id="stLiftMot">--</strong></div>
        <div class="kv"><span>Endstops (Min/Max)</span><strong id="stLiftEndstops">--</strong></div>
      </div>
      <div class="card">
        <h2>Fence (X) <span id="stFenceBadge" class="pill">--</span></h2>
        <div class="big" id="stFenceDisp">-- mm</div>
        <div class="kv"><span>Reference</span><strong id="stFenceRef">--</strong></div>
        <div class="kv"><span>Machine Pos</span><strong id="stFenceMach">--</strong></div>
        <div class="kv"><span>Active Tool</span><strong id="stTool">--</strong></div>
        <div class="kv"><span>Moving / Paused</span><strong id="stFenceMot">--</strong></div>
        <div class="kv"><span>Endstops (Min/Max)</span><strong id="stFenceEndstops">--</strong></div>
      </div>
    </div>
    <div class="grid">
      <div class="card">
        <h3>Safety Interlocks</h3>
        <div class="kv"><span>E-Stop Input</span><strong id="stEstop">--</strong></div>
        <div class="kv"><span>Spindle Running</span><strong id="stSpindle">--</strong></div>
        <div class="kv"><span>Tool Probe Input</span><strong id="stProbePin">--</strong></div>
      </div>
      <div class="card">
        <h3>Homing &amp; Probing</h3>
        <div class="kv"><span>Homing State</span><strong id="stHomState">--</strong></div>
        <div class="kv"><span>Homing Info</span><strong id="stHomMsg">--</strong></div>
        <div class="kv"><span>Probe Stage</span><strong id="stPrbStage">--</strong></div>
        <div class="kv"><span>Probe Real Zero</span><strong id="stPrbZero">--</strong></div>
        <div class="kv"><span>Probe Info</span><strong id="stPrbMsg">--</strong></div>
      </div>
      <div class="card">
        <h3>Wi-Fi Status</h3>
        <div class="kv"><span>Mode</span><strong id="stWifiMode">--</strong></div>
        <div class="kv"><span>SSID</span><strong id="stWifiSsid">--</strong></div>
        <div class="kv"><span>IP Address</span><strong id="stWifiIp">--</strong></div>
      </div>
    </div>
  </section>

  <!-- CONFIG TAB -->
  <section id="tab-config" class="tab">
    <div class="toolbar">
      <button class="btn primary" onclick="saveConfig()">Save Config</button>
      <button class="btn" onclick="loadConfig()">Reload</button>
      <button class="btn" id="btnRawToggle" onclick="toggleRawConfig()">Raw JSON View</button>
      <button class="btn" onclick="downloadEndpoint('/api/config','config.json')">Download Backup</button>
      <label class="btn" style="cursor:pointer">Restore JSON<input type="file" accept=".json,application/json" style="display:none" onchange="uploadRestore(this,'/api/config',loadConfig)"></label>
      <button class="btn danger" onclick="resetConfigDefaults()">Reset Defaults</button>
    </div>
    <div class="note">Hardware pin map, polarity, and Wi-Fi boot changes take effect after reboot. All fields are validated against ESP32-S3 N16R8 rules before saving.</div>
    <div id="cfgFormWrap" class="card"></div>
    <div id="cfgRawWrap" class="card" style="display:none">
      <h3>Raw /config.json</h3>
      <textarea id="cfgRawArea" class="raw" spellcheck="false"></textarea>
    </div>
  </section>

  <!-- TOOLS TAB -->
  <section id="tab-tools" class="tab">
    <div class="toolbar">
      <button class="btn primary" onclick="saveTools()">Save Tools</button>
      <button class="btn" onclick="addToolRow()">+ Add Tool</button>
      <button class="btn" onclick="loadTools()">Reload</button>
      <button class="btn" onclick="downloadEndpoint('/api/tools','tools.json')">Download Backup</button>
      <label class="btn" style="cursor:pointer">Restore JSON<input type="file" accept=".json,application/json" style="display:none" onchange="uploadRestore(this,'/api/tools',loadTools)"></label>
    </div>
    <div class="card">
      <table>
        <thead><tr><th style="width:80px">ID</th><th>Name</th><th style="width:140px">Diameter (mm)</th><th style="width:90px">Action</th></tr></thead>
        <tbody id="toolsBody"></tbody>
      </table>
    </div>
  </section>

  <!-- PRESETS TAB -->
  <section id="tab-presets" class="tab">
    <div class="toolbar">
      <button class="btn primary" onclick="savePresets()">Save Presets</button>
      <button class="btn" onclick="loadPresets()">Reload</button>
      <button class="btn" onclick="downloadEndpoint('/api/presets','presets.json')">Download Backup</button>
      <label class="btn" style="cursor:pointer">Restore JSON<input type="file" accept=".json,application/json" style="display:none" onchange="uploadRestore(this,'/api/presets',loadPresets)"></label>
    </div>
    <div class="grid">
      <div class="card">
        <h3>Lift (Z) Presets <button class="btn" onclick="addPresetRow('lift')">+ Add Lift</button></h3>
        <table>
          <thead><tr><th>Name</th><th style="width:130px">Pos (mm)</th><th style="width:70px">Del</th></tr></thead>
          <tbody id="liftPresetsBody"></tbody>
        </table>
      </div>
      <div class="card">
        <h3>Fence (X) Presets <button class="btn" onclick="addPresetRow('fence')">+ Add Fence</button></h3>
        <table>
          <thead><tr><th>Name</th><th style="width:130px">Pos (mm)</th><th style="width:70px">Del</th></tr></thead>
          <tbody id="fencePresetsBody"></tbody>
        </table>
      </div>
    </div>
  </section>
</main>

<script>
const $ = id => document.getElementById(id);
let cfgObj = null;
let rawMode = false;
let toolsData = {schema_version:1, tools:[]};
let presetsData = {schema_version:1, lift:[], fence:[]};
let pollEnabled = true;

function showNotice(ok, text){
  const el = $('globalNotice');
  el.className = 'notice show ' + (ok ? 'ok' : 'bad');
  el.textContent = text;
  if(ok) setTimeout(()=>{ if(el.textContent===text) el.className='notice'; }, 4000);
}

document.querySelectorAll('nav button').forEach(btn=>{
  btn.addEventListener('click', ()=>{
    document.querySelectorAll('nav button').forEach(b=>b.classList.remove('active'));
    document.querySelectorAll('.tab').forEach(t=>t.classList.remove('active'));
    btn.classList.add('active');
    $('tab-' + btn.dataset.tab).classList.add('active');
  });
});

$('btnPollToggle').addEventListener('click', ()=>{
  pollEnabled = !pollEnabled;
  $('btnPollToggle').textContent = pollEnabled ? 'Pause Auto-Refresh' : 'Resume Auto-Refresh';
  $('pollNote').textContent = pollEnabled ? 'Polling /api/status every 1.5 s' : 'Auto-refresh paused';
});

function setPill(el, cls, txt){
  el.className = 'pill ' + cls;
  el.textContent = txt;
}

async function refreshStatus(){
  try{
    const r = await fetch('/api/status', {cache:'no-store'});
    if(!r.ok) throw new Error('HTTP ' + r.status);
    const s = await r.json();
    setPill($('connPill'), 'ok', 'Connected');

    if(s.safety.estop_active) setPill($('safetyPill'), 'bad', 'E-STOP ACTIVE');
    else if(s.safety.spindle_running) setPill($('safetyPill'), 'warn', 'SPINDLE RUNNING');
    else setPill($('safetyPill'), 'ok', 'Safety Clear');

    setPill($('stState'), s.state==='ESTOP'?'bad':(s.state==='IDLE'?'ok':'warn'), s.state);
    $('stAxis').textContent = s.active_axis;
    $('stMode').textContent = s.control_mode + ' (' + s.jog_accuracy + ')';
    $('stStep').textContent = Number(s.active_step_mm).toFixed(2) + ' mm';
    $('stTarget').textContent = Number(s.abs_target_display_mm).toFixed(2) + ' mm';
    $('stRecal').textContent = s.recalibrate_prompt_pending ? 'Recommended' : 'No';
    $('stBlock').textContent = s.last_block_reason || 'None';

    setPill($('stLiftBadge'), s.lift.homed?'ok':'warn', s.lift.homed?'HOMED':'UNHOMED');
    $('stLiftDisp').textContent = Number(s.lift.display_mm).toFixed(2) + ' mm';
    $('stLiftRef').textContent = s.lift.ref_mode;
    $('stLiftMach').textContent = Number(s.lift.mach_mm).toFixed(2) + ' mm';
    $('stLiftZero').textContent = s.lift.real_zero_set ? 'Yes' : 'No';
    $('stLiftMot').textContent = (s.lift.moving?'Yes':'No') + ' / ' + (s.lift.paused?'Yes':'No');
    $('stLiftEndstops').textContent = (s.lift.endstop_min?'TRIG':'open') + ' / ' + (s.lift.endstop_max?'TRIG':'open');

    setPill($('stFenceBadge'), s.fence.homed?'ok':'warn', s.fence.homed?'HOMED':'UNHOMED');
    $('stFenceDisp').textContent = Number(s.fence.display_mm).toFixed(2) + ' mm';
    $('stFenceRef').textContent = s.fence.ref_mode;
    $('stFenceMach').textContent = Number(s.fence.mach_mm).toFixed(2) + ' mm';
    $('stTool').textContent = s.active_tool ? (s.active_tool.name + ' (' + Number(s.active_tool.diameter_mm).toFixed(1) + ' mm)') : 'None';
    $('stFenceMot').textContent = (s.fence.moving?'Yes':'No') + ' / ' + (s.fence.paused?'Yes':'No');
    $('stFenceEndstops').textContent = (s.fence.endstop_min?'TRIG':'open') + ' / ' + (s.fence.endstop_max?'TRIG':'open');

    $('stEstop').textContent = s.safety.estop_active ? 'TRIGGERED' : 'Clear';
    $('stSpindle').textContent = s.safety.spindle_running ? 'RUNNING' : 'Stopped';
    $('stProbePin').textContent = s.safety.probe_triggered ? 'Triggered' : 'Open';

    $('stHomState').textContent = s.homing.state;
    $('stHomMsg').textContent = s.homing.message || '-';
    $('stPrbStage').textContent = s.probe.stage;
    $('stPrbZero').textContent = Number(s.probe.computed_real_zero_mach_mm).toFixed(2) + ' mm';
    $('stPrbMsg').textContent = s.probe.message || '-';

    $('stWifiMode').textContent = s.wifi.mode;
    $('stWifiSsid').textContent = s.wifi.ssid || '-';
    $('stWifiIp').textContent = s.wifi.ip || '-';
  }catch(e){
    setPill($('connPill'), 'bad', 'Offline');
  }
}

const CFG_SECTIONS = [
  {title:'UI & Steps', open:true, path:['ui'], fields:[
    ['menu_exit_hold_ms','Menu Exit Hold (ms)','int'],
    ['toast_duration_ms','Toast Timeout (ms)','int'],
    ['coarse_step_mm','Coarse Step (mm)','float'],
    ['fine_step_mm','Fine Step (mm)','float'],
    ['ultrafine_step_mm','Ultrafine Step (mm)','float']
  ]},
  {title:'Indicators / LEDs', path:['indicators'], fields:[
    ['active_high','Active High','bool'],
    ['pwm_enabled','PWM Enabled','bool'],
    ['brightness_pct','Brightness (%)','int'],
    ['blink_slow_ms','Slow Blink (ms)','int'],
    ['blink_fast_ms','Fast Blink (ms)','int']
  ]},
  {title:'Lift (Z) Axis', path:['lift'], fields:[
    ['steps_per_rev','Steps / Rev','int'],
    ['microsteps','Microsteps','int'],
    ['gear_ratio','Gear Ratio','float'],
    ['mm_per_rev','mm / Rev','float'],
    ['jog_velocity_mm_s','Jog Vel (mm/s)','float'],
    ['move_velocity_mm_s','Move Vel (mm/s)','float'],
    ['accel_mm_s2','Accel (mm/s2)','float'],
    ['decel_mm_s2','Decel (mm/s2)','float'],
    ['fast_stop_decel_mm_s2','Fast Stop Decel','float'],
    ['min_mm','Min Limit (mm)','float'],
    ['max_mm','Max Limit (mm)','float'],
    ['tool_change_mm','Tool Change (mm)','float'],
    ['backlash_enabled','Backlash Enabled','bool'],
    ['backlash_overshoot_mm','Overshoot (mm)','float'],
    ['backlash_approach_dir','Approach Dir (1/-1)','int'],
    ['backlash_on_jog','Backlash on Jog','bool']
  ]},
  {title:'Lift Homing', path:['lift','homing'], fields:[
    ['strategy','Strategy','homing'],
    ['fast_velocity_mm_s','Fast Vel (mm/s)','float'],
    ['slow_velocity_mm_s','Slow Vel (mm/s)','float'],
    ['retract_mm','Retract (mm)','float'],
    ['backoff_mm','Backoff (mm)','float'],
    ['max_travel_mm','Max Travel (mm)','float'],
    ['home_pos_mm','Home Pos (mm)','float']
  ]},
  {title:'Fence (X) Axis', path:['fence'], fields:[
    ['steps_per_rev','Steps / Rev','int'],
    ['microsteps','Microsteps','int'],
    ['gear_ratio','Gear Ratio','float'],
    ['mm_per_rev','mm / Rev','float'],
    ['jog_velocity_mm_s','Jog Vel (mm/s)','float'],
    ['move_velocity_mm_s','Move Vel (mm/s)','float'],
    ['accel_mm_s2','Accel (mm/s2)','float'],
    ['decel_mm_s2','Decel (mm/s2)','float'],
    ['fast_stop_decel_mm_s2','Fast Stop Decel','float'],
    ['has_max_endstop','Has Max Endstop','bool'],
    ['min_mm','Min Limit (mm)','float'],
    ['max_mm','Max Limit (mm)','float'],
    ['dir_sign','Dir Sign (1/-1)','int'],
    ['spindle_center_mach_mm','Spindle Center (mm)','float'],
    ['probe_pos_mm','Probe Pos (mm)','float'],
    ['safe_pos_mm','Safe Pos (mm)','float'],
    ['tool_change_mm','Tool Change (mm)','float'],
    ['backlash_enabled','Backlash Enabled','bool'],
    ['backlash_overshoot_mm','Overshoot (mm)','float'],
    ['backlash_approach_dir','Approach Dir (1/-1)','int'],
    ['backlash_on_jog','Backlash on Jog','bool']
  ]},
  {title:'Fence Homing', path:['fence','homing'], fields:[
    ['strategy','Strategy','homing'],
    ['fast_velocity_mm_s','Fast Vel (mm/s)','float'],
    ['slow_velocity_mm_s','Slow Vel (mm/s)','float'],
    ['retract_mm','Retract (mm)','float'],
    ['backoff_mm','Backoff (mm)','float'],
    ['max_travel_mm','Max Travel (mm)','float'],
    ['home_pos_mm','Home Pos (mm)','float']
  ]},
  {title:'Auto Tool Probe', path:['probe'], fields:[
    ['active_low','Active Low','bool'],
    ['pull_up','Internal Pull-Up','bool'],
    ['debounce_ms','Debounce (ms)','int'],
    ['offset_mm','Offset (mm)','float'],
    ['lift_start_mm','Lift Start (mm)','float'],
    ['fast_speed_mm_s','Fast Speed (mm/s)','float'],
    ['slow_speed_mm_s','Slow Speed (mm/s)','float'],
    ['backoff_mm','Backoff (mm)','float'],
    ['retract_mm','Retract (mm)','float']
  ]},
  {title:'Safety & Interlocks', path:['safety'], fields:[
    ['estop_active_low','E-Stop Active Low','bool'],
    ['estop_pull_up','E-Stop Pull-Up','bool'],
    ['spindle_sensor_active_low','Spindle Active Low','bool'],
    ['spindle_sensor_pull_up','Spindle Pull-Up','bool'],
    ['spindle_debounce_ms','Spindle Debounce (ms)','int'],
    ['block_jog_while_spindle_running','Block Jog While Spindle Runs','bool']
  ]},
  {title:'Wi-Fi Settings', path:['wifi'], fields:[
    ['enabled_on_boot','Enable Wi-Fi on Boot','bool'],
    ['mode','Wi-Fi Mode','wifi_mode'],
    ['ap_ssid','AP SSID','str'],
    ['ap_password','AP Password (8+ chars or empty)','str'],
    ['sta_ssid','STA SSID','str'],
    ['sta_password','STA Password','str']
  ]},
  {title:'Pin Map & Driver Polarity (ESP32-S3 N16R8)', path:['pins'], fields:[
    ['lift_step','Lift Step GPIO','int'],['lift_dir','Lift Dir GPIO','int'],['lift_enable','Lift Enable GPIO','int'],
    ['lift_endstop_min','Lift Min Endstop GPIO','int'],['lift_endstop_max','Lift Max Endstop GPIO','int'],
    ['fence_step','Fence Step GPIO','int'],['fence_dir','Fence Dir GPIO','int'],['fence_enable','Fence Enable GPIO','int'],
    ['fence_endstop_min','Fence Min Endstop GPIO','int'],['fence_endstop_max','Fence Max Endstop GPIO','int'],
    ['oled_sda','OLED SDA GPIO','int'],['oled_scl','OLED SCL GPIO','int'],
    ['encoder_a','Encoder A GPIO','int'],['encoder_b','Encoder B GPIO','int'],['encoder_sw','Encoder SW GPIO','int'],
    ['btn_menu_back','Btn Menu/Back GPIO','int'],['btn_axis_swap','Btn Axis Swap GPIO','int'],
    ['btn_zero','Btn Zero GPIO','int'],
    ['estop','E-Stop GPIO','int'],['probe','Probe GPIO','int'],['spindle_run','Spindle Run GPIO','int'],
    ['led_menu_back','LED Menu/Back GPIO','int'],['led_axis_swap','LED Axis Swap GPIO','int'],
    ['led_status','LED Status Green (E-Stop) GPIO','int'],['led_status_fault','LED Fault Red (E-Stop) GPIO','int'],
    ['led_zero','LED Zero GPIO','int'],['led_onboard_rgb','Onboard RGB GPIO','int'],
    ['lift_step_inverse','Lift Step Inverse','bool'],['lift_dir_inverse','Lift Dir Inverse','bool'],
    ['lift_enable_inverse','Lift Enable Inverse','bool'],['lift_endstop_active_low','Lift Endstop Active Low','bool'],
    ['lift_endstop_pull_up','Lift Endstop Pull-Up','bool'],['lift_endstop_debounce_us','Lift Endstop Debounce (us)','int'],
    ['fence_step_inverse','Fence Step Inverse','bool'],['fence_dir_inverse','Fence Dir Inverse','bool'],
    ['fence_enable_inverse','Fence Enable Inverse','bool'],['fence_endstop_active_low','Fence Endstop Active Low','bool'],
    ['fence_endstop_pull_up','Fence Endstop Pull-Up','bool'],['fence_endstop_debounce_us','Fence Endstop Debounce (us)','int']
  ]}
];

function getAtPath(obj, path){
  let cur = obj;
  for(const k of path){ if(!cur || typeof cur!=='object') return {}; cur = cur[k]; }
  return cur || {};
}

function renderConfigForm(){
  if(!cfgObj) return;
  const wrap = $('cfgFormWrap');
  wrap.innerHTML = '';
  for(const sec of CFG_SECTIONS){
    const det = document.createElement('details');
    det.className = 'sec';
    if(sec.open) det.open = true;
    const sum = document.createElement('summary');
    sum.textContent = sec.title;
    det.appendChild(sum);
    const grid = document.createElement('div');
    grid.className = 'fgrid';
    const target = getAtPath(cfgObj, sec.path);
    for(const [key, label, type] of sec.fields){
      const val = target[key];
      const id = 'cfg_' + sec.path.join('_') + '_' + key;
      if(type==='bool'){
        const l = document.createElement('label');
        l.className = 'chk';
        const inp = document.createElement('input');
        inp.type = 'checkbox'; inp.id = id; inp.checked = !!val;
        inp.dataset.path = sec.path.join('.'); inp.dataset.key = key; inp.dataset.type = type;
        l.appendChild(inp);
        l.appendChild(document.createTextNode(label));
        grid.appendChild(l);
      } else {
        const l = document.createElement('label');
        l.className = 'fld';
        l.textContent = label;
        let ctl;
        if(type==='homing' || type==='wifi_mode'){
          ctl = document.createElement('select');
          const opts = (type==='homing') ? ['MinThenMax','Min','Max','MaxThenMin'] : ['AP','STA'];
          for(const o of opts){
            const op = document.createElement('option'); op.value=o; op.textContent=o;
            ctl.appendChild(op);
          }
          ctl.value = val || opts[0];
        } else {
          ctl = document.createElement('input');
          ctl.type = (type==='str') ? 'text' : 'number';
          if(type==='float') ctl.step = 'any';
          ctl.value = (val!==undefined && val!==null) ? val : '';
        }
        ctl.id = id;
        ctl.dataset.path = sec.path.join('.'); ctl.dataset.key = key; ctl.dataset.type = type;
        l.appendChild(ctl);
        grid.appendChild(l);
      }
    }
    det.appendChild(grid);
    wrap.appendChild(det);
  }
}

function collectConfigFromForm(){
  const copy = JSON.parse(JSON.stringify(cfgObj || {}));
  document.querySelectorAll('#cfgFormWrap [data-key]').forEach(el=>{
    const path = el.dataset.path.split('.');
    let obj = copy;
    for(const p of path){ if(!obj[p]) obj[p]={}; obj = obj[p]; }
    const k = el.dataset.key, t = el.dataset.type;
    if(t==='bool') obj[k] = !!el.checked;
    else if(t==='int') obj[k] = parseInt(el.value, 10) || 0;
    else if(t==='float') obj[k] = parseFloat(el.value) || 0;
    else obj[k] = el.value;
  });
  return copy;
}

function toggleRawConfig(){
  if(!rawMode && cfgObj){
    cfgObj = collectConfigFromForm();
    $('cfgRawArea').value = JSON.stringify(cfgObj, null, 2);
  } else if(rawMode){
    try{
      cfgObj = JSON.parse($('cfgRawArea').value);
      renderConfigForm();
    }catch(e){
      showNotice(false, 'Invalid JSON syntax: ' + e.message);
      return;
    }
  }
  rawMode = !rawMode;
  $('cfgFormWrap').style.display = rawMode ? 'none' : 'block';
  $('cfgRawWrap').style.display = rawMode ? 'block' : 'none';
  $('btnRawToggle').textContent = rawMode ? 'Structured Form View' : 'Raw JSON View';
}

async function loadConfig(){
  const r = await fetch('/api/config', {cache:'no-store'});
  cfgObj = await r.json();
  renderConfigForm();
  $('cfgRawArea').value = JSON.stringify(cfgObj, null, 2);
}

async function putJson(url, text){
  const r = await fetch(url, {method:'PUT', headers:{'Content-Type':'application/json'}, body:text});
  let j = {};
  try{ j = await r.json(); }catch(_){}
  if(r.ok && j.ok){
    showNotice(true, 'Saved to ' + url + ' successfully.');
    return true;
  }
  const errs = j.errors ? j.errors.join('; ') : (j.error || ('HTTP ' + r.status));
  showNotice(false, 'Validation failed: ' + errs);
  return false;
}

async function saveConfig(){
  let payloadText;
  if(rawMode){
    payloadText = $('cfgRawArea').value;
    try{ cfgObj = JSON.parse(payloadText); }
    catch(e){ showNotice(false, 'Invalid JSON: ' + e.message); return; }
  } else {
    cfgObj = collectConfigFromForm();
    payloadText = JSON.stringify(cfgObj);
  }
  if(await putJson('/api/config', payloadText)){
    await loadConfig();
  }
}

async function resetConfigDefaults(){
  if(!confirm('Reset /config.json to factory defaults?')) return;
  const r = await fetch('/api/config/reset', {method:'POST'});
  if(r.ok){
    showNotice(true, 'Configuration reset to defaults.');
    await loadConfig();
  } else {
    showNotice(false, 'Failed to reset configuration.');
  }
}

function renderTools(){
  const tb = $('toolsBody');
  tb.innerHTML = '';
  (toolsData.tools || []).forEach((t, idx)=>{
    const tr = document.createElement('tr');
    tr.innerHTML = '<td><input type="number" min="1" value="'+(t.id||idx+1)+'" onchange="toolsData.tools['+idx+'].id=parseInt(this.value,10)||1"></td>' +
      '<td><input type="text" maxlength="32" value="'+escAttr(t.name||'')+'" onchange="toolsData.tools['+idx+'].name=this.value"></td>' +
      '<td><input type="number" step="0.01" min="0.1" value="'+(t.diameter_mm||6)+'" onchange="toolsData.tools['+idx+'].diameter_mm=parseFloat(this.value)||0"></td>' +
      '<td><button class="btn danger" onclick="toolsData.tools.splice('+idx+',1);renderTools()">Del</button></td>';
    tb.appendChild(tr);
  });
}

function addToolRow(){
  const maxId = (toolsData.tools||[]).reduce((m,t)=>Math.max(m, t.id||0), 0);
  toolsData.tools.push({id:maxId+1, name:'New Bit', diameter_mm:6.0});
  renderTools();
}

async function loadTools(){
  const r = await fetch('/api/tools', {cache:'no-store'});
  toolsData = await r.json();
  if(!Array.isArray(toolsData.tools)) toolsData.tools = [];
  renderTools();
}

async function saveTools(){
  if(await putJson('/api/tools', JSON.stringify(toolsData))){
    await loadTools();
  }
}

function renderPresetList(axis, tbodyId){
  const tb = $(tbodyId);
  tb.innerHTML = '';
  (presetsData[axis] || []).forEach((p, idx)=>{
    const tr = document.createElement('tr');
    tr.innerHTML = '<td><input type="text" maxlength="32" value="'+escAttr(p.name||'')+'" onchange="presetsData[\''+axis+'\']['+idx+'].name=this.value"></td>' +
      '<td><input type="number" step="0.1" value="'+(p.position_mm||0)+'" onchange="presetsData[\''+axis+'\']['+idx+'].position_mm=parseFloat(this.value)||0"></td>' +
      '<td><button class="btn danger" onclick="presetsData[\''+axis+'\'].splice('+idx+',1);renderPresets()">Del</button></td>';
    tb.appendChild(tr);
  });
}

function renderPresets(){
  renderPresetList('lift', 'liftPresetsBody');
  renderPresetList('fence', 'fencePresetsBody');
}

function addPresetRow(axis){
  presetsData[axis].push({name:'Preset '+(presetsData[axis].length+1), position_mm:0.0});
  renderPresets();
}

async function loadPresets(){
  const r = await fetch('/api/presets', {cache:'no-store'});
  presetsData = await r.json();
  if(!Array.isArray(presetsData.lift)) presetsData.lift = [];
  if(!Array.isArray(presetsData.fence)) presetsData.fence = [];
  renderPresets();
}

async function savePresets(){
  if(await putJson('/api/presets', JSON.stringify(presetsData))){
    await loadPresets();
  }
}

function escAttr(s){
  return String(s).replace(/&/g,'&amp;').replace(/"/g,'&quot;').replace(/</g,'&lt;');
}

async function downloadEndpoint(url, filename){
  const r = await fetch(url, {cache:'no-store'});
  const text = await r.text();
  const blob = new Blob([text], {type:'application/json'});
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = filename;
  a.click();
  URL.revokeObjectURL(a.href);
}

async function uploadRestore(input, url, reloadFn){
  const file = input.files && input.files[0];
  if(!file) return;
  const text = await file.text();
  input.value = '';
  if(await putJson(url, text)){
    await reloadFn();
  }
}

refreshStatus();
loadConfig();
loadTools();
loadPresets();
setInterval(()=>{ if(pollEnabled) refreshStatus(); }, 1500);
</script>
</body>
</html>
)RL_HTML";

} // namespace RouterLift
