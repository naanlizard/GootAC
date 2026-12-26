#include "ac_decision.h"
#include <math.h>

float pull_c(float heat_threshold, float cool_threshold) {
  const float range = cool_threshold - heat_threshold;
  if (range <= 0.0f) return 0.0f;
  // Past half the range the targets cross, so releasing one call lands inside
  // the other and the unit reverses instead of idling. Floored onto the grid.
  const float half = SENSOR_STEP_C * floorf((range * 0.5f) / SENSOR_STEP_C);
  return CALL_PULL_C > half ? half : CALL_PULL_C;
}

bool normalize_thresholds(float &heat, float &cool, float lo, float hi,
                          ThresholdAuthority who) {
  const float in_h = heat, in_c = cool;

  // Independently: one corrupt value is no reason to discard the other.
  if (!isfinite(heat)) heat = lo;
  if (!isfinite(cool)) cool = hi;

  if (who == THRESHOLD_UNTRUSTED && heat > cool) {
    const float t = heat; heat = cool; cool = t;
  }
  if (heat < lo) heat = lo; else if (heat > hi) heat = hi;
  if (cool < lo) cool = lo; else if (cool > hi) cool = hi;

  if (cool - heat < THRESHOLD_MIN_GAP_C) {
    if (who == THRESHOLD_FROM_COOL_WRITE) {
      heat = cool - THRESHOLD_MIN_GAP_C;
      if (heat < lo) { heat = lo; cool = lo + THRESHOLD_MIN_GAP_C; }
    } else {
      cool = heat + THRESHOLD_MIN_GAP_C;
      if (cool > hi) { cool = hi; heat = hi - THRESHOLD_MIN_GAP_C; }
    }
  }
  return heat != in_h || cool != in_c;
}

static float clamp_cmd(float t) {
  if (t < TEMP_CMD_MIN_C) return TEMP_CMD_MIN_C;
  if (t > TEMP_CMD_MAX_C) return TEMP_CMD_MAX_C;
  return t;
}

float cool_call_target(float heat_threshold, float cool_threshold) {
  return clamp_cmd(cool_threshold - pull_c(heat_threshold, cool_threshold));
}

float heat_call_target(float heat_threshold, float cool_threshold) {
  return clamp_cmd(heat_threshold + pull_c(heat_threshold, cool_threshold));
}

// 100% until the room reaches the commanded target; past it, one rung down per
// SENSOR_STEP_C of depth, so circulation continues while the room coasts.
uint8_t fan_index_for_delta(float delta) {
  if (delta > 0.0f) return FAN_IDX_MAX;
  const int steps_past = (int)floorf(-delta / SENSOR_STEP_C);  // 0 at the target
  const int idx = (int)FAN_IDX_MAX - 1 - steps_past;
  return idx < (int)FAN_IDX_MIN ? FAN_IDX_MIN : (uint8_t)idx;
}

DecisionOutput ac_decide(const DecisionInput& in, DecisionState& state) {
  DecisionOutput out;
  out.power = false;
  out.mode = MODE_IDX_HEAT;
  out.temp = 21.0;
  out.fan_idx = 0;
  out.control_delta_c = 0.0f;

  // Humidity latch, same-tick. `!(x > 0)` is deliberate: it also catches NaN,
  // which would otherwise fall through to "hold" and freeze a stale latch.
  if (!(in.humidity_pct > 0.0f))
    state.dry_latched = false;
  else if (in.humidity_pct > in.humidity_threshold)
    state.dry_latched = true;
  else if (in.humidity_pct < in.humidity_threshold - HUMIDITY_LATCH_HYST_PCT)
    state.dry_latched = false;

  // One call-cycle state machine for every target mode: Smart Auto runs both
  // sides, explicit HEAT/COOL run the same machine with the other side disabled.
  if (in.active) {
    if (in.target_mode <= HK_TARGET_COOL) {
      const bool heat_en = (in.target_mode != HK_TARGET_COOL);
      const bool cool_en = (in.target_mode != HK_TARGET_HEAT);
      if (in.room_temp > 1.0) {
        const float cool_target = cool_call_target(in.heat_threshold, in.cool_threshold);
        const float heat_target = heat_call_target(in.heat_threshold, in.cool_threshold);
        // Release is inclusive: target and sensor share the 0.5C grid, so the
        // room lands ON the target and a strict test would overshoot one step.
        if (state.call_state == CALL_COOL && cool_en) {
          if (heat_en && in.room_temp < in.heat_threshold) state.call_state = CALL_HEAT;
          else if (in.room_temp <= cool_target) state.call_state = CALL_IDLE;
        } else if (state.call_state == CALL_HEAT && heat_en) {
          if (cool_en && in.room_temp > in.cool_threshold) state.call_state = CALL_COOL;
          else if (in.room_temp >= heat_target) state.call_state = CALL_IDLE;
        } else {
          state.call_state = (heat_en && in.room_temp < in.heat_threshold) ? CALL_HEAT
                           : (cool_en && in.room_temp > in.cool_threshold) ? CALL_COOL
                           : CALL_IDLE;
        }
        // Idle-band DRY needs the latch AND last tick's rung already at QUIET,
        // so DRY only ever replaces a quiet fan. DRY may still cool the room
        // into a HEAT call; that hands back once satisfied and is intended.
        const bool dry_ok = in.dehumidify && state.dry_latched &&
                            state.last_fan_idx == FAN_IDX_MIN;
        out.power = true;
        out.mode  = (state.call_state == CALL_HEAT) ? MODE_IDX_HEAT
                  : (state.call_state == CALL_COOL) ? MODE_IDX_COOL
                  : (dry_ok ? MODE_IDX_DRY : MODE_IDX_FAN);
        out.temp  = (state.call_state == CALL_HEAT || !cool_en)
                        ? heat_target
                        : cool_target; // ignored when mode is FAN or DRY
      } else if (!cool_en) {
        // Room unknown: no cycle to run, hand the unit its own thermostat.
        out.power = true; out.mode = MODE_IDX_HEAT; out.temp = in.heat_threshold;
      } else if (!heat_en) {
        out.power = true; out.mode = MODE_IDX_COOL; out.temp = in.cool_threshold;
      } else {
        out.power = true; out.mode = MODE_IDX_AUTO; // native AUTO
      }
    }
  } else if (in.dehumidify && state.dry_latched) {
    out.power = true; out.mode = MODE_IDX_DRY; // standalone DRY while the accessory is off
  }

  // --- Fan target: GootAC drives the fan directly. 0 = delegate to unit AUTO. ---
  {
    bool room_known = (in.room_temp > 1.0f);
    bool call = out.power && room_known &&
                (out.mode == MODE_IDX_COOL || out.mode == MODE_IDX_HEAT);
    // Idle-band DRY keeps the staircase bookkeeping running (its rung is the
    // DRY exit condition); standalone DRY (in.active false) stays delegated.
    bool idle_fan = out.power && room_known &&
                    (out.mode == MODE_IDX_FAN ||
                     (out.mode == MODE_IDX_DRY && in.active));
    if (call || idle_fan) {
      float delta;
      if (call) {
        delta = (out.mode == MODE_IDX_COOL) ? (in.room_temp - out.temp)
                                            : (out.temp - in.room_temp);
      } else {
        // Idle band: depth past the target, so the wind-down continues across
        // a release. Auto anchors on the nearer side; explicit on its own.
        const float dc = in.room_temp - cool_call_target(in.heat_threshold, in.cool_threshold);
        const float dh = heat_call_target(in.heat_threshold, in.cool_threshold) - in.room_temp;
        delta = (in.target_mode == HK_TARGET_COOL) ? dc
              : (in.target_mode == HK_TARGET_HEAT) ? dh
              : (dc > dh ? dc : dh);
      }
      uint8_t desired = fan_index_for_delta(delta);
      // Up at once; down only after sustained lower demand, which rate-bounds
      // the packet chatter from a reading dithering across a level boundary.
      if (state.last_fan_idx < FAN_IDX_MIN || desired > state.last_fan_idx) {
        state.last_fan_idx = desired; state.lower_since = 0;
      } else if (desired < state.last_fan_idx) {
        if (state.lower_since == 0) state.lower_since = in.now_ms;
        if (in.now_ms - state.lower_since >= FAN_STEP_DOWN_MS) { state.last_fan_idx = desired; state.lower_since = 0; }
      } else {
        state.lower_since = 0;
      }
      // DRY always delegates the fan to the unit; the rung tracks underneath.
      out.fan_idx = (out.mode == MODE_IDX_DRY) ? 0 : state.last_fan_idx;
      out.control_delta_c = delta;
    } else {
      out.fan_idx = 0; state.last_fan_idx = 0; state.lower_since = 0; out.control_delta_c = 0.0f;
    }
  }

  return out;
}

uint8_t comp_sig(bool power, uint8_t mode_idx) {
  if (!power || mode_idx == MODE_IDX_FAN) return COMP_SIG_IDLE;
  if (mode_idx == MODE_IDX_HEAT) return COMP_SIG_HEAT;
  if (mode_idx == MODE_IDX_AUTO) return COMP_SIG_AUTO;
  return COMP_SIG_COOL;  // DRY, COOL
}

bool comp_gate_admit(CompGateState& st, uint8_t sig, bool user_write, uint32_t now_ms) {
  if (sig != st.sig && st.sig != COMP_SIG_NONE && !user_write &&
      now_ms - st.since < COMP_MIN_DWELL_MS)
    return false;
  if (sig != st.sig) { st.sig = sig; st.since = now_ms; }
  return true;
}

void comp_gate_observe_external(CompGateState& st, uint8_t sig, uint32_t now_ms) {
  if (sig != st.sig) { st.sig = sig; st.since = now_ms; }
}

bool same_setting(const AcSetting& cmd, const AcSetting& report) {
  if (cmd.power != report.power) return false;
  if (!cmd.power) return true;
  if (cmd.mode != report.mode) return false;
  if (cmd.mode == MODE_IDX_FAN || cmd.mode == MODE_IDX_DRY || isnan(cmd.temp)) return true;
  return fabsf(cmd.temp - report.temp) < SENSOR_STEP_C * 0.5f;
}

static constexpr uint32_t QUICK_REPEAT_MS = 15000;
static constexpr uint32_t SLOW_REPEAT_MS  = 600000;
static constexpr uint8_t  QUICK_REPEATS   = 3;

// Repeats 15, 30 and 60 s after the command, then every 10 minutes.
static bool repeat_time(const CommandTrack& t, uint32_t now_ms) {
  const uint32_t wait = t.repeats >= QUICK_REPEATS ? SLOW_REPEAT_MS
                      : t.repeats == 2             ? 2 * QUICK_REPEAT_MS
                                                   : QUICK_REPEAT_MS;
  return now_ms - t.since >= wait;
}

void track_command(CommandTrack& t, const AcSetting& cmd, uint32_t now_ms) {
  if (t.pending() && same_setting(t.sent, cmd)) {
    if (t.state != CMD_DUE) return;  // a fan-only packet in between is not a repeat
    if (t.repeats <= QUICK_REPEATS) t.repeats++;
    t.state = CMD_PENDING;
  } else {
    // An unconfirmed `sent` may still land, so even a return to `last` needs a report.
    const bool unread = t.pending();
    t.prev = unread ? t.sent : t.last;
    t.state = unread || !same_setting(cmd, t.last) ? CMD_PENDING : CMD_SETTLED;
    t.repeats = 0;
  }
  t.sent = cmd;
  t.since = now_ms;
}

// A head may show the new power before the new mode. Such a mix of old and new,
// soon after a command, is not a press on the remote.
static bool half_landed(const CommandTrack& t, const AcSetting& report, uint32_t now_ms) {
  const bool setpoint_only = t.sent.power && report.mode == t.sent.mode;
  return report.power && !setpoint_only && now_ms - t.since < QUICK_REPEAT_MS &&
         (report.mode == t.last.mode || report.mode == t.prev.mode ||
          report.mode == t.sent.mode);
}

AcReport track_report(CommandTrack& t, const AcSetting& report, uint32_t now_ms) {
  const bool moved = !same_setting(t.last, report);
  const bool not_landed = t.pending() && (!moved || same_setting(t.prev, report) ||
                                          half_landed(t, report, now_ms));
  t.last = report;
  t.seen = true;
  if (t.state == CMD_NONE) return REPORT_STEADY;
  if (same_setting(t.sent, report)) {
    const bool landed = t.pending();
    t.state = CMD_SETTLED;
    if (now_ms >= COLD_BOOT_MS) t.cold = false;
    return landed ? REPORT_CONFIRMED : REPORT_STEADY;
  }
  if (t.cold || not_landed) {
    t.state = repeat_time(t, now_ms) ? CMD_DUE : CMD_PENDING;
    if (track_fault(t, now_ms)) t.cold = false;
    return REPORT_STEADY;
  }
  if (!moved) return REPORT_STEADY;
  t.sent = report;  // or a press back to the old command would look like ours
  t.state = CMD_SETTLED;
  return REPORT_EXTERNAL;
}

bool track_wants_send(const CommandTrack& t) {
  return t.state == CMD_DUE || t.state == CMD_NONE;
}

bool track_wants_report(const CommandTrack& t, uint32_t now_ms) {
  return t.state == CMD_PENDING && repeat_time(t, now_ms);
}

bool track_fault(const CommandTrack& t, uint32_t now_ms) {
  return t.pending() && (t.repeats > QUICK_REPEATS ||
                         (t.repeats == QUICK_REPEATS && now_ms - t.since >= QUICK_REPEAT_MS));
}

float hold_room(RoomHold& h, float raw, float lo, float hi, uint32_t now_ms) {
  if (raw >= lo && raw <= hi) {
    h.good = raw;
    h.at = now_ms;
  } else if (now_ms - h.at >= ROOM_HOLD_MS) {
    h.good = 0.0f;
  }
  return h.good;
}

bool reading_fresh(bool& fresh, uint32_t age_ms, uint32_t max_age_ms) {
  if (age_ms > max_age_ms) fresh = false;
  return fresh;
}

static constexpr uint32_t BOOT_RECORD_MAGIC = 0x474F4F54;

static uint32_t pack_setting(const AcSetting& s) { return (s.power ? 0x80u : 0u) | s.mode; }

static AcSetting unpack_setting(uint32_t bits) {
  AcSetting s;
  s.power = (bits & 0x80u) != 0;
  s.mode = bits & 0x7Fu;
  s.temp = NAN;
  return s;
}

BootRecord boot_record(const CommandTrack& t) {
  if (t.state == CMD_NONE) return {0, 0};  // invalid on purpose: nothing to compare with yet
  const uint32_t data = pack_setting(t.last) << 8 | pack_setting(t.sent);
  return {data, data ^ BOOT_RECORD_MAGIC};
}

void control_boot(ControlState& s, bool power_on, const BootRecord& rec) {
  s = ControlState();
  if (!power_on && rec.check == (rec.data ^ BOOT_RECORD_MAGIC)) {
    s.track.last = unpack_setting(rec.data >> 8);
    s.track.sent = unpack_setting(rec.data);
    s.track.state = CMD_SETTLED;
    return;
  }
  s.track.cold = true;
  if (power_on) {
    // The compressor stood still during the cut: no dwell to wait out.
    s.gate.sig = COMP_SIG_IDLE;
    s.gate.since = 0u - COMP_MIN_DWELL_MS;
  }
}

StepResult control_step(ControlState& s, const DecisionInput& in, bool user_write,
                        DecisionOutput& out) {
  if (!s.track.seen) return STEP_WAIT;
  if (isnan(in.room_temp) && in.active && !user_write) return STEP_WAIT;
  out = ac_decide(in, s.decision);

  const uint8_t reported = comp_sig(s.track.last.power, s.track.last.mode);
  // A reset counts as a transition, so a crash loop cannot bypass the dwell.
  if (s.gate.sig == COMP_SIG_NONE) {
    s.gate.sig = reported;
    s.gate.since = in.now_ms;
  }
  const uint8_t sig = comp_sig(out.power, out.mode);
  // The last command never landed and the AC is already where we want it.
  const bool no_transition = s.track.state == CMD_DUE && sig == reported;
  return comp_gate_admit(s.gate, sig, user_write || no_transition, in.now_ms)
             ? STEP_APPLY : STEP_DEFERRED;
}

AcReport control_report(ControlState& s, const AcSetting& report, uint32_t now_ms,
                        uint8_t& active, uint8_t& target_mode, uint8_t& dehumidifier) {
  const AcReport kind = track_report(s.track, report, now_ms);
  if (kind != REPORT_EXTERNAL) return kind;
  comp_gate_observe_external(s.gate, comp_sig(report.power, report.mode), now_ms);
  active = report.power ? 1 : 0;
  if (!report.power) dehumidifier = 0;  // OFF means off, also in humid air
  // An off unit still reports its old mode, Smart Auto keeps its own, and FAN
  // and DRY look like the firmware's own idle band: none of these is intent.
  if (report.power && target_mode != HK_TARGET_AUTO) {
    if (report.mode == MODE_IDX_HEAT) target_mode = HK_TARGET_HEAT;
    else if (report.mode == MODE_IDX_COOL) target_mode = HK_TARGET_COOL;
    else if (report.mode == MODE_IDX_AUTO) target_mode = HK_TARGET_AUTO;
  }
  return kind;
}
