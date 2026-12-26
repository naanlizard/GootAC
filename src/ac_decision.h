#pragma once
#include <math.h>
#include <stdint.h>

// Pure decision core: HomeKit-targeted state plus room temperature in, what to
// tell the AC out. No Arduino/HeatPump/HomeKit deps, so host_tests/ compiles it.

// FAN_MAP indices: 0=AUTO, 1=QUIET, 2..5 = "1".."4" (25/50/75/100%).
constexpr uint8_t  FAN_IDX_MIN      = 1;
constexpr uint8_t  FAN_IDX_MAX      = 5;
constexpr uint32_t FAN_STEP_DOWN_MS = 60000;  // sustained lower demand before easing down
constexpr float    SENSOR_STEP_C    = 0.5f;   // CN105 reports room temp in 0.5C steps

// How far past the calling threshold a call drives: static, one sensor step.
// Total hysteresis is 2 steps; the comp gate paces anything faster.
constexpr float    CALL_PULL_C      = 0.5f;
// TEMP_MAP endpoints: targets outside this band cannot be commanded, and an
// uncommandable target is a release point the room never reaches.
constexpr float    TEMP_CMD_MIN_C   = 16.0f;
constexpr float    TEMP_CMD_MAX_C   = 31.0f;

// The target is both the commanded setpoint and the release point: the call ends
// exactly when the room reaches it, and the idle staircase picks up at the same
// depth, so the fan hands over continuously across the release.
float pull_c(float heat_threshold, float cool_threshold);
float cool_call_target(float heat_threshold, float cool_threshold);  // cool - pull
float heat_call_target(float heat_threshold, float cool_threshold);  // heat + pull

// ac_decide has no defence of its own: an inverted pair trips both entry tests
// and flips HEAT/COOL every tick, so every caller must normalize first.
constexpr float THRESHOLD_MIN_GAP_C = 3.0f;

enum ThresholdAuthority : uint8_t {
  THRESHOLD_FROM_HEAT_WRITE = 0,
  THRESHOLD_FROM_COOL_WRITE = 1,
  THRESHOLD_UNTRUSTED       = 2,  // restored/migrated state; neither value trusted
};

// MODE_MAP indices (HeatPump.h vocabulary) and HomeKit TargetHeaterCoolerState.
enum : uint8_t {
  MODE_IDX_HEAT = 0, MODE_IDX_DRY = 1, MODE_IDX_COOL = 2,
  MODE_IDX_FAN = 3, MODE_IDX_AUTO = 4,
};
enum : uint8_t { HK_TARGET_AUTO = 0, HK_TARGET_HEAT = 1, HK_TARGET_COOL = 2 };

// Assumes hi - lo >= THRESHOLD_MIN_GAP_C. Only UNTRUSTED reorders an inversion:
// on a write path a swap moves the client's value onto the other characteristic.
bool normalize_thresholds(float &heat, float &cool, float lo, float hi,
                          ThresholdAuthority who);

// Latch release margin: arm above the threshold, release only this far under,
// so readings dithering at the slider value cannot flap the mode register.
constexpr float HUMIDITY_LATCH_HYST_PCT = 5.0f;

struct DecisionInput {
  bool     active;          // currentState.active == 1
  uint8_t  target_mode;     // HomeKit TargetHeaterCoolerState: 0 AUTO, 1 HEAT, 2 COOL
  float    heat_threshold;
  float    cool_threshold;
  bool     dehumidify;      // currentState.dehumidifier == 1
  float    room_temp;       // <= 1.0 means unknown
  uint32_t now_ms;          // caller passes millis(); uint32_t matches ESP8266 wrap
  float    humidity_pct = 0.0f;        // <= 0 (or NaN) means unknown/stale
  float    humidity_threshold = 55.0f; // currentState.humidity_threshold
};

// Call-cycle state, every target mode. Values frozen: gootac_sa_mode /
// gootac_call_state emit them raw.
enum : int8_t { CALL_UNINIT = -1, CALL_HEAT = 0, CALL_COOL = 2, CALL_IDLE = 3 };

// Cross-tick memory. Reset only at boot.
struct DecisionState {
  int8_t   call_state   = CALL_UNINIT;
  uint8_t  last_fan_idx = 0;  // FAN_MAP index of the last commanded fan level
  uint32_t lower_since  = 0;  // 0 = no step-down pending
  bool     dry_latched  = false;  // humidity over threshold; drying wanted
};

// When power == false, mode/temp are don't-cares; the caller's `if (hpPower)`
// gate is what stops them being commanded to an off unit.
struct DecisionOutput {
  bool    power;
  uint8_t mode;             // MODE_MAP index: 0 HEAT, 1 DRY, 2 COOL, 3 FAN, 4 AUTO
  float   temp;             // caller skips setTemperature when mode is 3 or 1
  uint8_t fan_idx;          // FAN_MAP index; 0 = delegate to unit AUTO
  float   control_delta_c;  // demand delta; negative is preserved, not clamped
};

uint8_t fan_index_for_delta(float delta);

// Deterministic, zero side effects: same (input, pre-state) always yields the
// same (output, post-state).
DecisionOutput ac_decide(const DecisionInput& in, DecisionState& state);

// Compressor gate: classifies what a commanded (power, mode) pair asks of the
// compressor. DRY and COOL share a direction; AUTO's direction is the unit's
// own choice, so crossing its boundary is treated as a potential reversal.
enum : uint8_t {
  COMP_SIG_IDLE = 0,   // off, or FAN
  COMP_SIG_COOL = 1,   // COOL or DRY
  COMP_SIG_HEAT = 2,
  COMP_SIG_AUTO = 3,   // native AUTO (blind fallback, or observed from hardware)
  COMP_SIG_NONE = 0xFF,
};
// >= the typical 3-min compressor restart delay with margin; also >= the 5-min
// humidity push cadence so the dehumidify latch cannot flap faster than the gate.
constexpr uint32_t COMP_MIN_DWELL_MS = 300000;

uint8_t comp_sig(bool power, uint8_t mode_idx);

struct CompGateState {
  uint8_t  sig   = COMP_SIG_NONE;  // last applied/observed signature
  uint32_t since = 0;              // when it changed (millis domain)
};

// True = apply and record; false = defer (caller sends nothing this tick).
// `since` moves only on an applied change, so consecutive applied transitions
// are >= COMP_MIN_DWELL_MS apart and a flapping decision cannot postpone its
// own application.
bool comp_gate_admit(CompGateState& st, uint8_t sig, bool user_write, uint32_t now_ms);

// An IR/panel transition is a compressor transition: record it and restart the dwell.
void comp_gate_observe_external(CompGateState& st, uint8_t sig, uint32_t now_ms);

// --- Command tracking: a command counts only once the AC reports it ---

// The registers a SET commands and the settings packet reports. Never the fan
// or vane: some heads echo another fan token than the one commanded.
struct AcSetting {
  bool    power = false;
  uint8_t mode  = MODE_IDX_HEAT;
  float   temp  = 0.0f;  // NAN matches any setpoint
};

// Compares only what `cmd` commands: OFF carries no mode, FAN and DRY no setpoint.
bool same_setting(const AcSetting& cmd, const AcSetting& report);

enum CommandState : uint8_t {
  CMD_NONE,     // nothing sent since boot
  CMD_SETTLED,  // confirmed, or given up for a press on the remote
  CMD_PENDING,  // not confirmed yet
  CMD_DUE,      // still not confirmed, and a fresh report asks for a repeat
};

struct CommandTrack {
  AcSetting last;               // newest report
  AcSetting sent;               // newest command, or the press that replaced it
  AcSetting prev;               // what the AC may still report while `sent` is pending
  uint32_t  since = 0;          // when `sent` last went out
  uint8_t   repeats = 0;
  CommandState state = CMD_NONE;
  bool      seen = false;       // a report arrived since boot
  bool      cold = false;       // the AC may be restarting too: adopt nothing yet

  bool pending() const { return state >= CMD_PENDING; }
};

// A head that restarts itself after a power cut may change state in this time.
constexpr uint32_t COLD_BOOT_MS = 60000;

enum AcReport : uint8_t { REPORT_STEADY, REPORT_CONFIRMED, REPORT_EXTERNAL };

// Call for every SET, repeats included.
void track_command(CommandTrack& t, const AcSetting& cmd, uint32_t now_ms);
// Call for every settings packet, changed or not.
AcReport track_report(CommandTrack& t, const AcSetting& report, uint32_t now_ms);
// Send even if the decision did not change.
bool track_wants_send(const CommandTrack& t);
// A repeat waits for a fresh report: ask the AC for one now.
bool track_wants_report(const CommandTrack& t, uint32_t now_ms);
// The AC ignored the command and every quick repeat.
bool track_fault(const CommandTrack& t, uint32_t now_ms);

// An implausible room reading keeps the last good one this long.
constexpr uint32_t ROOM_HOLD_MS = 600000;
struct RoomHold {
  float    good = NAN;
  uint32_t at = 0;
};
// NAN = nothing plausible since boot yet, 0 = unknown.
float hold_room(RoomHold& h, float raw, float lo, float hi, uint32_t now_ms);

// Whether a pushed reading still counts. Once stale it stays stale until the next
// push sets `fresh` again: after 49.7 days millis() wraps and its age looks new.
bool reading_fresh(bool& fresh, uint32_t age_ms, uint32_t max_age_ms);

struct ControlState {
  DecisionState decision;
  CompGateState gate;
  CommandTrack  track;
  RoomHold      room;
};

// Lives in RTC memory, which survives every reset except a power cut.
struct BootRecord { uint32_t data; uint32_t check; };
BootRecord boot_record(const CommandTrack& t);
void control_boot(ControlState& s, bool power_on, const BootRecord& rec);

enum StepResult : uint8_t { STEP_WAIT, STEP_DEFERRED, STEP_APPLY };
// One control tick: decision plus compressor gate. Only STEP_APPLY may command.
StepResult control_step(ControlState& s, const DecisionInput& in, bool user_write,
                        DecisionOutput& out);
// One settings packet. On REPORT_EXTERNAL the saved target follows the remote.
AcReport control_report(ControlState& s, const AcSetting& report, uint32_t now_ms,
                        uint8_t& active, uint8_t& target_mode, uint8_t& dehumidifier);
