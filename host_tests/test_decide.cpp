// Host tests for the pure decision core (src/ac_decision.*).
// Groups:
//   A - fan_index_for_delta staircase table
//   B - single-tick edge cases (decide()-domain only)
//   C - Smart-Auto hysteresis sequences
//   D - fan step-down timing (boundary, wrap, sentinel quirk)
//   E - oracle equivalence sweep vs the parallel reference implementation
//   F - determinism
//   G - dehumidify as an idle-band toggle
//   H - pull/target table across range widths
//   I - fan levels inside Smart Auto: max to target, wind-down past it
//   J - a call always releases into the idle band, never into the opposite call
//   K - normalize_thresholds: the only guard on restored/migrated flash state
//   L - fan boundary dither must not chatter the fan
//   M - compressor gate: signature map, dwell, user bypass, external observe
#include "ac_decision.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_checks = 0, g_fails = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    g_checks++;                                                            \
    if (!(cond)) {                                                         \
      g_fails++;                                                           \
      printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);               \
    }                                                                      \
  } while (0)

#define CHECK_EQF(got, want)                                               \
  do {                                                                     \
    g_checks++;                                                            \
    float _g = (got), _w = (want);                                         \
    if (_g != _w) {                                                        \
      g_fails++;                                                           \
      printf("FAIL %s:%d  %s == %.6f, want %.6f\n", __FILE__, __LINE__,    \
             #got, (double)_g, (double)_w);                                \
    }                                                                      \
  } while (0)

#define CHECK_EQI(got, want)                                               \
  do {                                                                     \
    g_checks++;                                                            \
    long _g = (long)(got), _w = (long)(want);                              \
    if (_g != _w) {                                                        \
      g_fails++;                                                           \
      printf("FAIL %s:%d  %s == %ld, want %ld\n", __FILE__, __LINE__,      \
             #got, _g, _w);                                                \
    }                                                                      \
  } while (0)

static DecisionInput mkin(bool active, uint8_t mode, float heat, float cool,
                          bool dehum, float room, uint32_t now) {
  DecisionInput in;
  in.active = active;
  in.target_mode = mode;
  in.heat_threshold = heat;
  in.cool_threshold = cool;
  in.dehumidify = dehum;
  in.room_temp = room;
  in.now_ms = now;
  return in;
}

// mkin plus the humidity latch inputs (threshold defaults to 55 via NSDMI).
static DecisionInput mkin_h(bool active, uint8_t mode, float heat, float cool,
                            bool dehum, float room, uint32_t now, float hum,
                            float hthr = 55.0f) {
  DecisionInput in = mkin(active, mode, heat, cool, dehum, room, now);
  in.humidity_pct = hum;
  in.humidity_threshold = hthr;
  return in;
}

// ---------------------------------------------------------------------------
// Reference for the oracle sweep. The explicit HEAT/COOL thermal decision is a
// parallel implementation of the one-sided call cycle, written from the spec;
// the a805f40 extract lineage (ref_extract_a805f40.txt, check-ref) now covers
// only the step-down machinery.
//
// The fan block is a parallel implementation of the live staircase (including
// the idle-band branch), not a frozen a805f40 extract. It catches damage to
// the step-down state machine (dwell, millis wrap, sentinel); the curve itself
// is pinned by group_a and group_l, not here. Smart Auto's decision is absent
// entirely; `live` supplies it, so only the fan outputs mean anything for tm 0.
// ---------------------------------------------------------------------------
static void decide_reference(bool target_active, uint8_t hk_target_mode,
                             float heatThr, float coolThr, bool dehumidify,
                             float roomTemp, uint32_t now_ms_in,
                             float humidity, float humidity_thr,
                             int8_t &call_state, uint8_t &last_fan_idx,
                             uint32_t &lower_since, bool &dry_latched,
                             bool &out_power,
                             uint8_t &out_mode, float &out_temp,
                             uint8_t &out_fan, float &out_delta,
                             const DecisionOutput *live) {
  bool hpPower = false;
  uint8_t hpMode = 0; // Library Index: 0:HEAT, 1:DRY, 2:COOL, 3:FAN, 4:AUTO
  float hpTemp = 21.0;

  // Humidity latch, mirrored from the spec: same-tick, NaN-safe unknown test.
  if (!(humidity > 0.0f)) dry_latched = false;
  else if (humidity > humidity_thr) dry_latched = true;
  else if (humidity < humidity_thr - 5.0f) dry_latched = false;

  // Decision Logic
  if (dehumidify && dry_latched && !target_active) {
    hpPower = true; hpMode = 1; // standalone DRY
  } else if (target_active) {
    if (hk_target_mode == 1) { // HEAT: one-sided call cycle
      if (roomTemp > 1.0f) {
        const float ht = heat_call_target(heatThr, coolThr);
        if (call_state == 0) { if (roomTemp >= ht) call_state = 3; }
        else call_state = (roomTemp < heatThr) ? 0 : 3;
        hpPower = true;
        hpMode = (call_state == 0) ? 0
               : ((dehumidify && dry_latched && last_fan_idx == 1) ? 1 : 3);
        hpTemp = ht;
      } else { hpPower = true; hpMode = 0; hpTemp = heatThr; }
    } else if (hk_target_mode == 2) { // COOL: one-sided call cycle
      if (roomTemp > 1.0f) {
        const float ct = cool_call_target(heatThr, coolThr);
        if (call_state == 2) { if (roomTemp <= ct) call_state = 3; }
        else call_state = (roomTemp > coolThr) ? 2 : 3;
        hpPower = true;
        hpMode = (call_state == 2) ? 2
               : ((dehumidify && dry_latched && last_fan_idx == 1) ? 1 : 3);
        hpTemp = ct;
      } else { hpPower = true; hpMode = 2; hpTemp = coolThr; }
    } else if (hk_target_mode == 0 && live) {
      // Smart Auto: adopt the live decision verbatim, then let the fan block
      // below run on it. call_state is the live core's to own for tm 0.
      hpPower = live->power; hpMode = live->mode; hpTemp = live->temp;
    }
  }

  uint8_t fan_idx = 0;
  float g_control_delta_c = 0.0f;
  {
    bool room_known = (roomTemp > 1.0f);
    uint32_t now_ms = now_ms_in;
    if (hpPower && room_known &&
        (hpMode == 2 || hpMode == 0 || hpMode == 3 ||
         (hpMode == 1 && target_active))) {
      float delta;
      if (hpMode == 3 || hpMode == 1) {
        const float dc = roomTemp - cool_call_target(heatThr, coolThr);
        const float dh = heat_call_target(heatThr, coolThr) - roomTemp;
        delta = (hk_target_mode == 2) ? dc
              : (hk_target_mode == 1) ? dh
              : (dc > dh ? dc : dh);
      } else {
        delta = (hpMode == 2) ? (roomTemp - hpTemp) : (hpTemp - roomTemp);
      }
      uint8_t desired = fan_index_for_delta(delta);
      if (last_fan_idx < FAN_IDX_MIN || desired > last_fan_idx) {
        last_fan_idx = desired; lower_since = 0;
      } else if (desired < last_fan_idx) {
        if (lower_since == 0) lower_since = now_ms;
        if (now_ms - lower_since >= FAN_STEP_DOWN_MS) { last_fan_idx = desired; lower_since = 0; }
      } else {
        lower_since = 0;
      }
      fan_idx = (hpMode == 1) ? 0 : last_fan_idx;
      g_control_delta_c = delta;
    } else {
      fan_idx = 0; last_fan_idx = 0; lower_since = 0; g_control_delta_c = 0.0f;
    }
  }

  out_power = hpPower;
  out_mode = hpMode;
  out_temp = hpTemp;
  out_fan = fan_idx;
  out_delta = g_control_delta_c;
}

// ---------------------------------------------------------------------------
static void group_a_fan_curve() {
  // Staircase: 100% anywhere short of the commanded target, then one level per
  // 0.5C of depth past it, clamped at QUIET.
  CHECK_EQI(fan_index_for_delta(99.0f), 5);
  CHECK_EQI(fan_index_for_delta(0.5f), 5);
  CHECK_EQI(fan_index_for_delta(0.25f), 5);    // any amount short of target
  CHECK_EQI(fan_index_for_delta(0.0f), 4);     // at target: begin easing
  CHECK_EQI(fan_index_for_delta(-0.5f), 3);
  CHECK_EQI(fan_index_for_delta(-0.75f), 3);   // a partial step keeps the level
  CHECK_EQI(fan_index_for_delta(-1.0f), 2);
  CHECK_EQI(fan_index_for_delta(-1.25f), 2);
  CHECK_EQI(fan_index_for_delta(-1.5f), 1);
  CHECK_EQI(fan_index_for_delta(-99.0f), 1);

  // Every level is reachable on the 0.5C grid the sensor uses.
  bool seen[6] = {false, false, false, false, false, false};
  for (float d = -3.0f; d <= 1.0f; d += 0.5f) seen[fan_index_for_delta(d)] = true;
  for (int i = 1; i <= 5; i++) CHECK(seen[i]);
}

static void group_b_edge_cases() {
  // Room unknown -> native AUTO, 21.0 setpoint carried, fan delegate.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 30, false, 0.0f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 4); CHECK_EQF(o.temp, 21.0f);
    CHECK_EQI(o.fan_idx, 0); CHECK_EQF(o.control_delta_c, 0.0f);
    CHECK_EQI(st.call_state, -1); CHECK_EQI(st.last_fan_idx, 0); CHECK_EQI(st.lower_since, 0);
  }
  // Boundary: room exactly 1.0 still counts as unknown (`> 1.0`).
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 30, false, 1.0f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 4); CHECK_EQI(st.call_state, -1);
  }
  // Just above the boundary counts as known -> Smart-Auto runs (room << heat -> HEAT).
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 30, false, 1.0625f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 0);
    CHECK_EQF(o.temp, 18.5f);   // heat 18 + static pull 0.5
    CHECK_EQI(st.call_state, 0); CHECK_EQI(o.fan_idx, 5); // delta 17.4 -> max
  }
  // Out-of-range-low sensor value still counts as "known".
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 30, false, 5.0f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 0); CHECK_EQI(o.fan_idx, 5);
  }
  // Standalone DRY needs the latch: humid arms it same-tick, unknown keeps
  // the unit off. Setpoint default 21.0; fan delegates.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin_h(false, 0, 18, 30, true, 26.0f, 1000, 65.0f), st);
    CHECK(o.power); CHECK_EQI(o.mode, 1); CHECK_EQF(o.temp, 21.0f);
    CHECK_EQI(o.fan_idx, 0); CHECK_EQF(o.control_delta_c, 0.0f);
    CHECK_EQI(st.last_fan_idx, 0); CHECK(st.dry_latched);
  }
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(false, 0, 18, 30, true, 26.0f, 1000), st);
    CHECK(!o.power); CHECK(!st.dry_latched);
  }
  // Target off: power false, mode 0, temp default; fan memory resets
  // but Smart-Auto direction memory is retained.
  {
    DecisionState st; st.call_state = 2; st.last_fan_idx = 4; st.lower_since = 5000;
    DecisionOutput o = ac_decide(mkin(false, 0, 18, 30, false, 26.0f, 1000), st);
    CHECK(!o.power); CHECK_EQI(o.mode, 0); CHECK_EQF(o.temp, 21.0f);
    CHECK_EQI(o.fan_idx, 0);
    CHECK_EQI(st.call_state, 2); CHECK_EQI(st.last_fan_idx, 0); CHECK_EQI(st.lower_since, 0);
  }
  // Explicit COOL above the threshold: a call, driven to threshold - pull.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 2, 18, 25, false, 26.5f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 2); CHECK_EQF(o.temp, 24.5f);
    CHECK_EQF(o.control_delta_c, 26.5f - 24.5f); CHECK_EQI(o.fan_idx, 5);
    CHECK_EQI(st.call_state, 2); // explicit modes run the same call cycle
  }
  // Explicit HEAT below the threshold: a call to threshold + pull.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 1, 27, 30, false, 26.5f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 0); CHECK_EQF(o.temp, 27.5f);
    CHECK_EQF(o.control_delta_c, 27.5f - 26.5f); CHECK_EQI(o.fan_idx, 5);
    CHECK_EQI(st.call_state, 0);
  }
  // Release boundaries, pinned as literals independent of the oracle's
  // parallel cycle: room exactly on the target releases (inclusive).
  {
    DecisionState st; st.call_state = 2;
    DecisionOutput o = ac_decide(mkin(true, 2, 18, 25, false, 24.5f, 1000), st);
    CHECK_EQI(o.mode, 3); CHECK_EQI(st.call_state, 3);
  }
  {
    DecisionState st; st.call_state = 0;
    DecisionOutput o = ac_decide(mkin(true, 1, 27, 30, false, 27.5f, 1000), st);
    CHECK_EQI(o.mode, 3); CHECK_EQI(st.call_state, 3);
  }
  // Explicit COOL with the room already under the threshold idles in FAN;
  // the one-sided wind-down runs on depth past the pull target.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 2, 18, 30, false, 26.5f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 3); CHECK_EQF(o.temp, 29.5f);
    CHECK_EQF(o.control_delta_c, 26.5f - 29.5f); // depth -3.0, preserved raw
    CHECK_EQI(o.fan_idx, 1); CHECK_EQI(st.call_state, 3);
  }
  // Smart-Auto idle band (uninit): FAN mode, temp carries the cooling target
  // (ignored by the caller when mode==3, pinned here so nobody "cleans it up").
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 30, false, 26.5f, 1000), st);
    CHECK(o.power); CHECK_EQI(o.mode, 3);
    CHECK_EQF(o.temp, 29.5f);   // cool 30 - static pull 0.5
    // Idle delta: 3.0 shy of the cool target (nearer than the heat side).
    CHECK_EQI(o.fan_idx, FAN_IDX_MIN); CHECK_EQF(o.control_delta_c, -3.0f);
    CHECK_EQI(st.call_state, 3); CHECK_EQI(st.last_fan_idx, FAN_IDX_MIN);
  }
  // Threshold-move-under-sticky-call_state (the attended HEAT-step shape):
  // idle band first, then heat raised above room -> HEAT direction.
  {
    DecisionState st;
    (void)ac_decide(mkin(true, 0, 18, 30, false, 26.0f, 1000), st);
    CHECK_EQI(st.call_state, 3);
    DecisionOutput o = ac_decide(mkin(true, 0, 27.5f, 30, false, 26.0f, 2000), st);
    CHECK_EQI(st.call_state, 0); CHECK(o.power); CHECK_EQI(o.mode, 0);
    CHECK_EQF(o.temp, 28.0f);   // heat 27.5 + static pull 0.5
    // and back down releases to the idle band (26.0 >= heat target 20.0)
    DecisionOutput o2 = ac_decide(mkin(true, 0, 18, 30, false, 26.0f, 3000), st);
    CHECK_EQI(st.call_state, 3); CHECK_EQI(o2.mode, 3);
  }
}

static void group_c_hysteresis() {
  DecisionState st;
  const float H = 22.0f, C = 25.0f;
  uint32_t t = 0;
  auto tick = [&](float room) {
    return ac_decide(mkin(true, 0, H, C, false, room, t += 5000), st);
  };
  // Static pull 0.5: cool target 24.5, heat target 22.5.
  CHECK_EQF(cool_call_target(H, C), 24.5f);
  CHECK_EQF(heat_call_target(H, C), 22.5f);
  tick(26.0f); CHECK_EQI(st.call_state, 2);   // uninit, room > cool -> COOL
  tick(25.0f); CHECK_EQI(st.call_state, 2);   // holds: still above the cool target
  tick(24.5f); CHECK_EQI(st.call_state, 3);   // reached the target -> released
  tick(23.0f); CHECK_EQI(st.call_state, 3);   // idle band holds
  tick(21.9f); CHECK_EQI(st.call_state, 0);   // below heat -> HEAT
  tick(22.0f); CHECK_EQI(st.call_state, 0);   // holds: still below the heat target
  tick(22.5f); CHECK_EQI(st.call_state, 3);   // reached the target -> released
  tick(25.1f); CHECK_EQI(st.call_state, 2);   // above cool -> COOL

  // A running call carries across an explicit-mode flip: the cycle is shared.
  (void)ac_decide(mkin(true, 2, H, C, false, 24.6f, t += 5000), st);
  CHECK_EQI(st.call_state, 2); // still above the target: the call holds
  DecisionOutput o = ac_decide(mkin(true, 0, H, C, false, 24.6f, t += 5000), st);
  CHECK_EQI(o.mode, 2);     // and continues after returning to Smart Auto

  // Fresh state mid-idle-band derives FAN from thresholds alone.
  DecisionState fresh;
  DecisionOutput o2 = ac_decide(mkin(true, 0, H, C, false, 23.5f, 1000), fresh);
  CHECK_EQI(fresh.call_state, 3); CHECK_EQI(o2.mode, 3);
}

static void group_d_ramp_timing() {
  const float H = 16.0f;
  // Explicit COOL at cool=25; room chooses the desired index.
  {
    DecisionState st;
    // t0: high demand -> instant max.
    DecisionOutput o = ac_decide(mkin(true, 2, H, 25, false, 28.0f, 1000), st);
    CHECK_EQI(o.fan_idx, 5);
    // release at the target: idle asks 75% (desired 4), step-down arms, fan holds.
    o = ac_decide(mkin(true, 2, H, 25, false, 24.5f, 10000), st);
    CHECK_EQI(o.fan_idx, 5); CHECK_EQI(st.lower_since, 10000);
    // 59,999 ms elapsed: still holding.
    o = ac_decide(mkin(true, 2, H, 25, false, 24.5f, 69999), st);
    CHECK_EQI(o.fan_idx, 5);
    // 60,000 ms elapsed: drops to the CURRENT desired.
    o = ac_decide(mkin(true, 2, H, 25, false, 24.5f, 70000), st);
    CHECK_EQI(o.fan_idx, 4); CHECK_EQI(st.lower_since, 0);
    // any demand increase is instant (28 re-triggers the call).
    o = ac_decide(mkin(true, 2, H, 25, false, 28.0f, 71000), st);
    CHECK_EQI(o.fan_idx, 5);
  }
  // Step-down lands on the desired value AT EXPIRY, not the one that armed it.
  {
    DecisionState st;
    (void)ac_decide(mkin(true, 2, H, 25, false, 28.0f, 1000), st);   // fan 5
    (void)ac_decide(mkin(true, 2, H, 25, false, 23.5f, 2000), st);   // arm @2000 (desired 2)
    DecisionOutput o = ac_decide(mkin(true, 2, H, 25, false, 24.0f, 62000), st); // desired 3 now
    CHECK_EQI(o.fan_idx, 3);
  }
  // The idle band eases down like any other lower-demand move, same 60s dwell.
  {
    DecisionState st; st.last_fan_idx = 5;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 30, false, 26.0f, 1000), st); // idle, 3.5 deep
    CHECK_EQI(o.fan_idx, 5); CHECK_EQI(st.lower_since, 1000);
    o = ac_decide(mkin(true, 0, 18, 30, false, 26.0f, 61000), st);
    CHECK_EQI(o.fan_idx, FAN_IDX_MIN); CHECK_EQI(st.lower_since, 0);
  }
  // millis() wrap across zero: armed near UINT32_MAX, expires after wrap.
  {
    DecisionState st;
    (void)ac_decide(mkin(true, 2, H, 25, false, 28.0f, 0xFFFFFE00u), st); // fan 5
    (void)ac_decide(mkin(true, 2, H, 25, false, 24.5f, 0xFFFFFF00u), st); // arm
    CHECK_EQI(st.lower_since, 0xFFFFFF00u);
    DecisionOutput o = ac_decide(mkin(true, 2, H, 25, false, 24.5f, 59744), st);
    // 59744 - 0xFFFFFF00 (mod 2^32) == 60000 -> steps down.
    CHECK_EQI(o.fan_idx, 4);
  }
  // Preserved quirk: arming exactly at now_ms==0 leaves the sentinel unset,
  // so the countdown silently restarts on the next tick. Same as a805f40.
  {
    DecisionState st;
    (void)ac_decide(mkin(true, 2, H, 25, false, 28.0f, 0xFFFF0000u), st); // fan 5
    (void)ac_decide(mkin(true, 2, H, 25, false, 24.5f, 0), st); // arm at 0 -> no-op
    CHECK_EQI(st.lower_since, 0);
    (void)ac_decide(mkin(true, 2, H, 25, false, 24.5f, 59999), st); // re-arms here
    CHECK_EQI(st.lower_since, 59999);
    DecisionOutput o = ac_decide(mkin(true, 2, H, 25, false, 24.5f, 119999), st);
    CHECK_EQI(o.fan_idx, 4); // drops only 60s after the RE-arm
  }
  // Easing all the way down to the QUIET floor: high demand, then hold the room
  // deep past the target (depth -1.5 -> desired QUIET(1)) past the step-down
  // window. Exercises the floor through the real path, not just the bare curve.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(true, 2, H, 25, false, 28.0f, 1000), st); // fan 5
    CHECK_EQI(o.fan_idx, 5);
    o = ac_decide(mkin(true, 2, H, 25, false, 23.0f, 2000), st);   // arm @2000
    CHECK_EQI(o.fan_idx, 5); CHECK_EQI(st.lower_since, 2000);
    o = ac_decide(mkin(true, 2, H, 25, false, 23.0f, 61999), st);  // still holding
    CHECK_EQI(o.fan_idx, 5);
    o = ac_decide(mkin(true, 2, H, 25, false, 23.0f, 62000), st);  // 60s up -> QUIET
    CHECK_EQI(o.fan_idx, 1); CHECK_EQI(st.last_fan_idx, 1); CHECK_EQI(st.lower_since, 0);
    o = ac_decide(mkin(true, 2, H, 25, false, 23.0f, 63000), st);  // holds at QUIET
    CHECK_EQI(o.fan_idx, 1);
  }
}

static void group_e_oracle_sweep() {
  const float rooms_fixed[] = {0.0f, 0.5f, 1.0f, 1.0625f, 5.0f};
  const float thr[][2] = {{18, 30}, {22, 28}, {20, 21}, {16, 31}, {25, 25}};
  const int8_t sas[] = {-1, 0, 2, 3};
  const uint8_t fans[] = {0, 2, 4, 5};
  const uint32_t times[][2] = {{0, 1000}, {5000, 64999}, {5000, 65000}, {5000, 70000}};
  long cases = 0, mismatches = 0;

  // The reference mirrors dehumidify semantics, so deh is swept too, along
  // with humidity (0 unknown / 52 hold-band / 65 arming, thr 55) and the
  // latch pre-state. tm 0 is swept only through the fan block; see the
  // decide_reference note.
  const float hums[] = {0.0f, 52.0f, 65.0f};
  for (int act = 0; act <= 1; act++)
   for (int deh = 0; deh <= 1; deh++)
    for (unsigned hi = 0; hi < 3; hi++)
    for (int dl = 0; dl <= 1; dl++)
    for (uint8_t tm = 0; tm <= 2; tm++)
     for (int ri = 0; ri < 5 + 81; ri++) {
       float room = ri < 5 ? rooms_fixed[ri] : 15.0f + 0.25f * (ri - 5);
       for (unsigned th = 0; th < 5; th++)
        for (unsigned si = 0; si < 4; si++)
         for (unsigned fi = 0; fi < 4; fi++)
          for (unsigned ti = 0; ti < 4; ti++) {
            DecisionInput in = mkin_h(act, tm, thr[th][0], thr[th][1], deh,
                                      room, times[ti][1], hums[hi]);
            DecisionState st_new;
            st_new.call_state = sas[si];
            st_new.last_fan_idx = fans[fi];
            st_new.lower_since = times[ti][0];
            st_new.dry_latched = dl;

            DecisionOutput o = ac_decide(in, st_new);

            int8_t r_sa = sas[si];
            uint8_t r_fan = fans[fi];
            uint32_t r_low = times[ti][0];
            bool r_latch = dl;
            bool r_pow; uint8_t r_mode; float r_temp; uint8_t r_fidx; float r_delta;
            decide_reference(act, tm, thr[th][0], thr[th][1], deh, room,
                             times[ti][1], hums[hi], 55.0f,
                             r_sa, r_fan, r_low, r_latch, r_pow, r_mode,
                             r_temp, r_fidx, r_delta, &o);

            // Under Smart Auto the reference adopts the live power/mode/temp, so
            // those three and call_state carry no information; the ramp outputs
            // and the latch do.
            const bool auto_case = (act && tm == 0);
            cases++;
            bool ok = o.fan_idx == r_fidx && o.control_delta_c == r_delta &&
                      st_new.last_fan_idx == r_fan && st_new.lower_since == r_low &&
                      st_new.dry_latched == r_latch &&
                      (auto_case || (o.power == r_pow && o.mode == r_mode &&
                                     o.temp == r_temp && st_new.call_state == r_sa));
            if (!ok && mismatches++ < 5)
              printf("FAIL oracle: act=%d deh=%d hum=%.0f dl=%d tm=%u room=%.4f "
                     "thr=(%.1f,%.1f) sa=%d fan=%u low=%u now=%u\n",
                     act, deh, (double)hums[hi], dl, tm, (double)room,
                     (double)thr[th][0], (double)thr[th][1], sas[si], fans[fi],
                     times[ti][0], times[ti][1]);
          }
     }
  g_checks++;
  if (mismatches) { g_fails++; }
  printf("oracle sweep: %ld cases, %ld mismatches\n", cases, mismatches);
}

static void group_f_determinism() {
  DecisionState a; a.call_state = 2; a.last_fan_idx = 4; a.lower_since = 500;
  DecisionState b = a; // copy BEFORE the call — decide() mutates its state
  DecisionInput in = mkin(true, 0, 22, 25, false, 24.7f, 30000);
  DecisionOutput oa = ac_decide(in, a);
  DecisionOutput ob = ac_decide(in, b);
  CHECK(oa.power == ob.power && oa.mode == ob.mode && oa.temp == ob.temp &&
        oa.fan_idx == ob.fan_idx && oa.control_delta_c == ob.control_delta_c);
  CHECK(a.call_state == b.call_state && a.last_fan_idx == b.last_fan_idx &&
        a.lower_since == b.lower_since);
  // Smart Auto measures demand against its target, which is also where the call
  // releases, so demand stays positive for as long as the call runs.
  CHECK_EQI(oa.mode, 2);
  CHECK_EQF(oa.control_delta_c, 24.7f - 24.5f);

  // Explicit COOL runs the same cycle: sa 2 with the room above the pull target
  // is still a call, demand positive, fan climbs to max at once.
  DecisionState c; c.call_state = 2; c.last_fan_idx = 4; c.lower_since = 500;
  DecisionOutput oc = ac_decide(mkin(true, 2, 22, 25, false, 24.7f, 30000), c);
  CHECK_EQI(oc.mode, 2);
  CHECK_EQF(oc.temp, 24.5f);
  CHECK_EQF(oc.control_delta_c, 24.7f - 24.5f);
  CHECK_EQI(oc.fan_idx, 5);
}

// Group G - dehumidify as an idle-band toggle. DRY replaces the idle band in
// every target mode with no floor, so it covers the whole band and may cool
// the room into a HEAT call, and still runs standalone when the accessory is off.
static void group_g_dehumidify_toggle() {
  // Standalone (accessory off): DRY only while latched; off when the reading
  // is under the release point or missing entirely.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin_h(false, 0, 18, 24, true, 22.0f, 10000, 65.0f), st);
    CHECK(o.power); CHECK_EQI(o.mode, 1); CHECK_EQI(o.fan_idx, 0);
    o = ac_decide(mkin_h(false, 0, 18, 24, true, 22.0f, 10000, 45.0f), st);
    CHECK(!o.power);
  }
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin(false, 0, 18, 24, true, 22.0f, 10000), st);
    CHECK(!o.power);
    o = ac_decide(mkin(false, 0, 18, 24, false, 22.0f, 10000), st);
    CHECK(!o.power);
  }

  // Idle band: DRY needs latch AND last tick's rung at QUIET. Rung above
  // QUIET stays FAN however humid it is.
  {
    DecisionState st; st.call_state = 3; st.last_fan_idx = 1;
    DecisionOutput o = ac_decide(mkin_h(true, 0, 18, 24, true, 22.0f, 10000, 65.0f), st);
    CHECK(o.power); CHECK_EQI(o.mode, 1); CHECK_EQI(o.fan_idx, 0);
  }
  {
    DecisionState st; st.call_state = 3; st.last_fan_idx = 3;
    DecisionOutput o = ac_decide(mkin_h(true, 0, 18, 24, true, 22.0f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 3);
  }
  {
    DecisionState st; st.call_state = 3; st.last_fan_idx = 1;
    DecisionOutput o = ac_decide(mkin_h(true, 0, 18, 24, true, 22.0f, 10000, 45.0f), st);
    CHECK_EQI(o.mode, 3);
  }

  // First tick from a reset rung (0) is FAN even latched-deep: the mode reads
  // the prior rung, the fan block then adopts QUIET, and DRY lands next tick.
  {
    DecisionState st; st.call_state = 3;
    DecisionInput in = mkin_h(true, 0, 18, 24, true, 21.5f, 10000, 65.0f);
    DecisionOutput o = ac_decide(in, st);
    CHECK_EQI(o.mode, 3); CHECK_EQI(st.last_fan_idx, 1);
    o = ac_decide(in, st);
    CHECK_EQI(o.mode, 1); CHECK_EQI(o.fan_idx, 0);
  }

  // Exit on demand: in DRY the staircase keeps tracking, so a room jumping
  // back to the target raises the rung immediately and FAN returns next tick
  // at that rung (no re-walk from QUIET).
  {
    DecisionState st; st.call_state = 3; st.last_fan_idx = 1;
    DecisionOutput o = ac_decide(mkin_h(true, 0, 18, 24, true, 23.5f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 1); CHECK_EQI(o.fan_idx, 0);   // still DRY this tick
    CHECK_EQI(st.last_fan_idx, 4);                   // rung already up (depth 0)
    o = ac_decide(mkin_h(true, 0, 18, 24, true, 23.5f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 3); CHECK_EQI(o.fan_idx, 4);
  }

  // A running call is never displaced by the toggle, however humid.
  {
    DecisionState st; st.call_state = 2; st.last_fan_idx = 1;
    DecisionOutput o = ac_decide(mkin_h(true, 0, 18, 24, true, 25.0f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 2);
  }
  {
    DecisionState st; st.call_state = 0; st.last_fan_idx = 1;
    DecisionOutput o = ac_decide(mkin_h(true, 0, 18, 24, true, 17.0f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 0);
  }

  // Explicit-mode idle bands gate exactly like Smart Auto's.
  {
    DecisionState st; st.call_state = 3; st.last_fan_idx = 1;
    DecisionOutput o = ac_decide(mkin_h(true, 2, 18, 24, true, 22.0f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 1);
  }
  {
    DecisionState st; st.call_state = 3; st.last_fan_idx = 1;
    DecisionOutput o = ac_decide(mkin_h(true, 1, 18, 24, true, 22.0f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 1);
  }

  // Room unknown has no idle band to gate on, so native AUTO stands.
  {
    DecisionState st;
    DecisionOutput o = ac_decide(mkin_h(true, 0, 18, 24, true, 0.5f, 10000, 65.0f), st);
    CHECK_EQI(o.mode, 4);
  }

  // Descending sweep, armed + humid, time advancing past the step-down dwell:
  // COOL to the release, FAN while the staircase walks down, DRY once it
  // reaches QUIET, FAN again as the heat side raises demand, then a HEAT
  // call. Pins that DRY sits strictly inside the quiet middle of the band.
  {
    DecisionState st; st.call_state = 2;
    int seen[5] = {0, 0, 0, 0, 0};
    int last = -1, order[8], n = 0;
    uint32_t now = 10000;
    for (float room = 25.0f; room >= 17.0f; room -= 0.5f) {
      now += 70000;   // > FAN_STEP_DOWN_MS: each tick may step down one rung
      DecisionOutput s = ac_decide(mkin_h(true, 0, 18, 24, true, room, now, 65.0f), st);
      seen[s.mode]++;
      if (s.mode != last && n < 8) { order[n++] = s.mode; last = s.mode; }
    }
    CHECK_EQI(n, 5);
    CHECK_EQI(order[0], 2);  // COOL call
    CHECK_EQI(order[1], 3);  // FAN: staircase walking down
    CHECK_EQI(order[2], 1);  // DRY at QUIET
    CHECK_EQI(order[3], 3);  // FAN: heat side re-raises demand
    CHECK_EQI(order[4], 0);  // HEAT call
    CHECK(seen[1] > 0); CHECK(seen[3] > 0);
  }

  // Unarmed regression: the same sweep without the toggle never produces DRY.
  {
    DecisionState st; st.call_state = 2;
    uint32_t now = 10000;
    for (float room = 25.0f; room >= 17.0f; room -= 0.5f) {
      now += 70000;
      DecisionOutput s = ac_decide(mkin_h(true, 0, 18, 24, false, room, now, 65.0f), st);
      CHECK(s.mode != 1);
    }
  }
}

// Latch mechanics in isolation, observed through the standalone path where the
// latch alone decides power.
static void group_n_humidity_latch() {
  DecisionState st;
  DecisionInput in = mkin_h(false, 0, 18, 24, true, 22.0f, 10000, 0.0f);

  auto tick = [&](float hum) {
    in.humidity_pct = hum;
    return ac_decide(in, st);
  };

  CHECK(!tick(0.0f).power);          // unknown: off
  CHECK(!tick(54.9f).power);         // under threshold, never armed: off
  CHECK(tick(55.5f).power);          // over threshold: arms same tick
  CHECK(tick(51.0f).power);          // hold band (50..55): stays armed
  CHECK(tick(50.1f).power);          // still inside the band
  CHECK(!tick(49.9f).power);         // under threshold-5: releases
  CHECK(!tick(52.0f).power);         // hold band while unarmed stays unarmed
  CHECK(tick(56.0f).power);          // re-arms
  CHECK(!tick(0.0f).power);          // reading lost: forced off
  CHECK(!tick(-2.0f).power);         // negative sentinel: off
  CHECK(tick(56.0f).power);
  CHECK(!tick(nanf("")).power);      // NaN must force off, not hold
  CHECK(!st.dry_latched);

  // Non-default threshold plumbs through.
  in.humidity_threshold = 70.0f;
  CHECK(!tick(65.0f).power);
  CHECK(tick(71.0f).power);
  CHECK(tick(66.0f).power);          // 65..70 is the new hold band
  CHECK(!tick(64.9f).power);

  // Once stale, a reading stays stale: its age starts again when millis() wraps.
  bool fresh = true;
  CHECK(reading_fresh(fresh, 900000, 900000));
  CHECK(!reading_fresh(fresh, 900001, 900000));
  CHECK(!reading_fresh(fresh, 60000, 900000));
}

// Group H - where calls drive the room, by range width. Every expected value
// is a literal; computing them here would restate the code, not pin it.
static void group_h_pull_table() {
  struct Row { float heat, cool, pull, heat_target, cool_target; };
  // Static pull everywhere the half-range cap does not bind (width > 1.0).
  static const Row rows[] = {
    {20.0f, 23.0f, 0.5f, 20.5f, 22.5f},
    {20.0f, 24.0f, 0.5f, 20.5f, 23.5f},
    {19.0f, 24.0f, 0.5f, 19.5f, 23.5f},
    {18.0f, 25.0f, 0.5f, 18.5f, 24.5f},
    {16.0f, 24.0f, 0.5f, 16.5f, 23.5f},
    {18.0f, 30.0f, 0.5f, 18.5f, 29.5f},
    {16.0f, 31.0f, 0.5f, 16.5f, 30.5f},
    {19.5f, 24.0f, 0.5f, 20.0f, 23.5f},   // off-grid width, pull unaffected
    // Below the setters' minimum gap. Unreachable from HomeKit, kept because the
    // core must stay stable if a stored state or a future caller supplies one.
    // 1.0 is the width where both targets collapse onto the midpoint.
    {20.0f, 22.0f, 0.5f, 20.5f, 21.5f},
    {20.0f, 21.0f, 0.5f, 20.5f, 20.5f},
    {20.0f, 20.5f, 0.0f, 20.0f, 20.5f},
    {25.0f, 25.0f, 0.0f, 25.0f, 25.0f},
  };
  for (const Row &r : rows) {
    CHECK_EQF(pull_c(r.heat, r.cool), r.pull);
    CHECK_EQF(heat_call_target(r.heat, r.cool), r.heat_target);
    CHECK_EQF(cool_call_target(r.heat, r.cool), r.cool_target);
  }

  // No permitted range parks on its own midpoint: that needs pull == range/2,
  // impossible at or above the gap, where pull is 0.5 and half is at least 1.5.
  for (float heat = 16.0f; heat <= 31.0f - THRESHOLD_MIN_GAP_C; heat += 0.5f)
    for (float cool = heat + THRESHOLD_MIN_GAP_C; cool <= 31.0f; cool += 0.5f) {
      const float mid = 0.5f * (heat + cool);
      CHECK(cool_call_target(heat, cool) > mid);
      CHECK(heat_call_target(heat, cool) < mid);
    }

  // Targets are commandable by construction: clamped into TEMP_CMD_MIN/MAX,
  // because an uncommandable target is a release point the room never reaches.
  const float grid_lo = 16.0f, grid_hi = 31.0f;   // characteristic min/max
  CHECK_EQF(cool_call_target(2.0f, 50.0f), 31.0f);
  CHECK_EQF(heat_call_target(0.0f, 2.0f), 16.0f);
  for (float heat = grid_lo; heat <= grid_hi; heat += 0.5f)
    for (float cool = heat; cool <= grid_hi; cool += 0.5f) {
      const float ct = cool_call_target(heat, cool);
      const float ht = heat_call_target(heat, cool);
      CHECK(ht <= ct);                      // targets never cross
      CHECK(ct >= heat && ct <= cool);      // releasing COOL cannot trip HEAT
      CHECK(ht >= heat && ht <= cool);      // releasing HEAT cannot trip COOL
    }
}

// Group K - normalize_thresholds() is all that stands between a restored flash
// pair and a core with no defences. Checked as a live failure, then as a repair.
static void group_k_normalize() {
  const float LO = 16.0f, HI = 31.0f;   // characteristic min/max
  CHECK(HI - LO >= THRESHOLD_MIN_GAP_C);   // precondition the function assumes

  // The failure being defended against: inverted thresholds, room held still.
  {
    DecisionState st;
    int flips = 0, last = -1;
    for (int i = 0; i < 12; i++) {
      DecisionOutput o = ac_decide(mkin(true, 0, 25.0f, 20.0f, false, 22.0f, 10000), st);
      if (last >= 0 && o.mode != last) flips++;
      last = o.mode;
    }
    CHECK_EQI(flips, 11);   // every single tick is a mode change
  }

  struct Row { float in_h, in_c; ThresholdAuthority who; float out_h, out_c; bool moved; };
  static const Row rows[] = {
    // Already conforming: untouched under every authority.
    {18.0f, 24.0f, THRESHOLD_FROM_HEAT_WRITE, 18.0f, 24.0f, false},
    {18.0f, 24.0f, THRESHOLD_FROM_COOL_WRITE, 18.0f, 24.0f, false},
    {18.0f, 24.0f, THRESHOLD_UNTRUSTED,       18.0f, 24.0f, false},
    {16.0f, 19.0f, THRESHOLD_FROM_HEAT_WRITE, 16.0f, 19.0f, false},  // exactly the gap
    // Too narrow: the value the caller did NOT write is the one that moves.
    {20.0f, 21.0f, THRESHOLD_FROM_HEAT_WRITE, 20.0f, 23.0f, true},
    {20.0f, 21.0f, THRESHOLD_FROM_COOL_WRITE, 18.0f, 21.0f, true},
    {22.0f, 22.0f, THRESHOLD_FROM_HEAT_WRITE, 22.0f, 25.0f, true},
    // Too narrow AND against a bound: only then does the written value give way.
    {16.0f, 17.0f, THRESHOLD_FROM_COOL_WRITE, 16.0f, 19.0f, true},
    {29.0f, 31.0f, THRESHOLD_FROM_HEAT_WRITE, 28.0f, 31.0f, true},
    // The written value must survive: a swap would land it on the other
    // characteristic, turning cool=17 over 25/27 into heat=17.
    {25.0f, 24.0f, THRESHOLD_FROM_HEAT_WRITE, 25.0f, 28.0f, true},
    {30.0f, 24.0f, THRESHOLD_FROM_HEAT_WRITE, 28.0f, 31.0f, true},
    {22.0f, 19.0f, THRESHOLD_FROM_COOL_WRITE, 16.0f, 19.0f, true},
    // Inverted in restored state: neither value is trusted, so reorder.
    {25.0f, 20.0f, THRESHOLD_UNTRUSTED, 20.0f, 25.0f, true},
    {24.0f, 23.0f, THRESHOLD_UNTRUSTED, 23.0f, 26.0f, true},
    {28.0f, 24.0f, THRESHOLD_UNTRUSTED, 24.0f, 28.0f, true},
    // Reorder even a one-step inversion, so the range stays where it was.
    {24.0f, 23.5f, THRESHOLD_UNTRUSTED, 23.5f, 26.5f, true},
    // Outside the band; the legacy v1.12 migration admits 10-40C.
    {0.0f,  50.0f, THRESHOLD_UNTRUSTED, 16.0f, 31.0f, true},
    {12.0f, 12.5f, THRESHOLD_UNTRUSTED, 16.0f, 19.0f, true},
    {45.0f, 48.0f, THRESHOLD_UNTRUSTED, 28.0f, 31.0f, true},
  };
  for (const Row &r : rows) {
    float h = r.in_h, c = r.in_c;
    CHECK_EQI(normalize_thresholds(h, c, LO, HI, r.who), r.moved);
    CHECK_EQF(h, r.out_h);
    CHECK_EQF(c, r.out_c);
  }

  // The value a client wrote survives unless a bound forces otherwise. Sweep
  // every single-characteristic write over every conforming starting pair.
  for (float h0 = LO; h0 <= HI - THRESHOLD_MIN_GAP_C; h0 += 0.5f)
    for (float c0 = h0 + THRESHOLD_MIN_GAP_C; c0 <= HI; c0 += 0.5f)
      for (float v = LO; v <= HI; v += 0.5f) {
        float h = h0, c = v;   // client wrote the cooling threshold
        normalize_thresholds(h, c, LO, HI, THRESHOLD_FROM_COOL_WRITE);
        CHECK(c == v || v < LO + THRESHOLD_MIN_GAP_C);
        h = v; c = c0;         // client wrote the heating threshold
        normalize_thresholds(h, c, LO, HI, THRESHOLD_FROM_HEAT_WRITE);
        CHECK(h == v || v > HI - THRESHOLD_MIN_GAP_C);
      }

  // NaN makes every comparison false, pinning call_state and commanding a NaN
  // setpoint. Only the corrupt half is replaced.
  {
    float h = NAN, c = 24.0f;
    CHECK(normalize_thresholds(h, c, LO, HI, THRESHOLD_UNTRUSTED));
    CHECK_EQF(h, LO); CHECK_EQF(c, 24.0f);
    h = 18.0f; c = INFINITY;
    CHECK(normalize_thresholds(h, c, LO, HI, THRESHOLD_UNTRUSTED));
    CHECK_EQF(h, 18.0f); CHECK_EQF(c, HI);
  }

  // Exhaustive: every pair on the grid, ordered and inverted, in and out of
  // band, both authorities. Output must satisfy the invariant, be idempotent,
  // and never produce a pair ac_decide can flap on.
  static const ThresholdAuthority whos[] = {THRESHOLD_FROM_HEAT_WRITE,
                                            THRESHOLD_FROM_COOL_WRITE,
                                            THRESHOLD_UNTRUSTED};
  for (float h = 0.0f; h <= 50.0f; h += 0.5f)
    for (float c = 0.0f; c <= 50.0f; c += 0.5f)
      for (ThresholdAuthority w : whos) {
        float nh = h, nc = c;
        normalize_thresholds(nh, nc, LO, HI, w);
        CHECK(nh >= LO && nc <= HI);
        CHECK(nc - nh >= THRESHOLD_MIN_GAP_C);
        float ih = nh, ic = nc;
        CHECK(!normalize_thresholds(ih, ic, LO, HI, w));  // idempotent
        // And the repaired pair gives the core a usable idle band.
        CHECK(pull_c(nh, nc) >= CALL_PULL_C);
      }
}

// Group I - fan levels inside Smart Auto. Max until the call reaches the pull
// target - including at and below the user's threshold - then the idle band
// winds down with depth and back up approaching the opposite threshold.
static void group_i_auto_fan_levels() {
  // heat 18 / cool 24 -> targets 18.5 / 23.5. Fresh state per row so the 60s
  // step-down dwell does not mask which level the staircase asks for.
  struct { float room; uint8_t mode, fan; } expect[] = {
    {25.5f, 2, 5},
    {24.0f, 2, 5},             // last half-degree of the call: still max
    {23.5f, 3, 4},             // released at the target: hands over at 75%
    {23.0f, 3, 3},             // idle, 0.5 deep
    {22.5f, 3, 2},             // idle, 1.0 deep
    {22.0f, 3, 1},             // idle, 1.5 deep: QUIET
    {21.0f, 3, 1},             // mid-band: QUIET
    {19.5f, 3, 2},             // winding up toward the heat target
    {19.0f, 3, 3},
    {18.5f, 3, 4},             // at the heat target
    {18.0f, 3, 5},             // past it; the heat call triggers below 18
  };
  for (auto &e : expect) {
    DecisionState st; st.call_state = 2;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 24, false, e.room, 10000), st);
    CHECK_EQI(o.mode, e.mode);
    CHECK_EQI(o.fan_idx, e.fan);
  }

  // Same on the heating side, mirrored.
  struct { float room; uint8_t mode, fan; } heat_expect[] = {
    {16.5f, 0, 5}, {18.0f, 0, 5},
    {18.5f, 3, 4},             // released at the heat target
    {19.0f, 3, 3},
    {21.0f, 3, 1},
    {23.0f, 3, 3},             // winding up toward the cool target
    {23.5f, 3, 4},
    {24.0f, 3, 5},             // past it; the cool call triggers above 24
  };
  for (auto &e : heat_expect) {
    DecisionState st; st.call_state = 0;
    DecisionOutput o = ac_decide(mkin(true, 0, 18, 24, false, e.room, 10000), st);
    CHECK_EQI(o.mode, e.mode);
    CHECK_EQI(o.fan_idx, e.fan);
  }
}

// Group J - a call must end in the idle band, never in the opposite call, or
// the unit reverses forever. Walks a room across every range the core can see.
static void group_j_no_reversal() {
  for (float heat = 16.0f; heat <= 30.0f; heat += 0.5f)
    for (float cool = heat; cool <= 31.0f; cool += 0.5f) {
      // Enter COOL from above, then run until the mode changes.
      DecisionState st; st.call_state = 2;
      float room = cool + 2.0f;
      int guard = 0;
      while (st.call_state == 2 && guard++ < 200) {
        (void)ac_decide(mkin(true, 0, heat, cool, false, room, 10000), st);
        if (st.call_state == 2) room -= SENSOR_STEP_C;
      }
      CHECK_EQI(st.call_state, 3);   // idle band, not a HEAT call
      // Holding the room there must keep it idle rather than re-arming.
      (void)ac_decide(mkin(true, 0, heat, cool, false, room, 20000), st);
      CHECK_EQI(st.call_state, 3);

      // Mirror: enter HEAT from below.
      DecisionState st2; st2.call_state = 0;
      room = heat - 2.0f;
      guard = 0;
      while (st2.call_state == 0 && guard++ < 200) {
        (void)ac_decide(mkin(true, 0, heat, cool, false, room, 10000), st2);
        if (st2.call_state == 0) room += SENSOR_STEP_C;
      }
      CHECK_EQI(st2.call_state, 3);
      (void)ac_decide(mkin(true, 0, heat, cool, false, room, 20000), st2);
      CHECK_EQI(st2.call_state, 3);
    }

  // A running call must yield DIRECTLY to the opposite one when a threshold is
  // dragged past the room. The walk above always meets its target first.
  for (float heat = 16.0f; heat <= 31.0f - THRESHOLD_MIN_GAP_C; heat += 0.5f)
    for (float cool = heat + THRESHOLD_MIN_GAP_C; cool <= 31.0f; cool += 0.5f) {
      // Cooling, then the heating threshold is raised above the room.
      DecisionState st; st.call_state = 2;
      DecisionOutput o = ac_decide(mkin(true, 0, heat, cool, false, heat - 0.5f, 10000), st);
      CHECK_EQI(st.call_state, 0);
      CHECK_EQI(o.mode, 0);
      CHECK_EQF(o.temp, heat_call_target(heat, cool));
      // Heating, then the cooling threshold is dropped below the room.
      DecisionState st2; st2.call_state = 0;
      DecisionOutput o2 = ac_decide(mkin(true, 0, heat, cool, false, cool + 0.5f, 10000), st2);
      CHECK_EQI(st2.call_state, 2);
      CHECK_EQI(o2.mode, 2);
      CHECK_EQF(o2.temp, cool_call_target(heat, cool));
    }
}

// Group L - a reading dithering across a level boundary must not chatter the
// fan per tick. Fast dither pins at the higher level (each up-tick cancels the
// pending step-down); dither slower than the dwell is rate-bounded, not pinned.
static void group_l_fan_dither() {
  const float H = 16.0f, C = 23.5f;
  auto run = [&](float a, float b, int ticks) {
    DecisionState st; uint32_t t = 10000; int changes = 0; uint8_t prev = 255;
    for (int i = 0; i < ticks; i++) {
      DecisionOutput o = ac_decide(mkin(true, 2, H, C, false, (i % 2) ? b : a, t), st);
      if (prev != 255 && o.fan_idx != prev) changes++;
      prev = o.fan_idx; t += 10000;
    }
    return changes;
  };
  // Every adjacent pair of grid points, from deep past the setpoint out beyond
  // the max-fan boundary, so every staircase boundary is straddled. One
  // transition to settle is allowed; chatter would give one per tick.
  for (float a = C - 3.0f; a <= C + 8.0f; a += 0.5f)
    CHECK(run(a, a + 0.5f, 40) <= 1);

  // Rising demand steps through the boundaries with no up-side hold.
  {
    DecisionState st; uint32_t t = 10000;
    uint8_t seq[8]; int n = 0;
    for (float r = C - 1.5f; r <= C + 2.0f && n < 8; r += 0.5f)
      seq[n++] = ac_decide(mkin(true, 2, H, C, false, r, t += 10000), st).fan_idx;
    CHECK_EQI(seq[0], 2);     // idle, 1.0 past the pull target
    CHECK_EQI(seq[1], 3);
    CHECK_EQI(seq[2], 4);     // at the pull target
    CHECK_EQI(seq[3], 5);     // any amount short of it: max, immediately
    CHECK_EQI(seq[7], 5);     // and stays there through the call trigger
  }

  // A fresh state has no level to hold, so a large excursion is still instant.
  {
    DecisionState st;
    CHECK_EQI(ac_decide(mkin(true, 2, H, C, false, C + 6.5f, 10000), st).fan_idx, 5);
  }

  // The step-down dwell is unaffected: down-moves still wait out the 60s.
  {
    DecisionState st;
    (void)ac_decide(mkin(true, 2, H, C, false, C + 3.0f, 1000), st);
    uint8_t hi = st.last_fan_idx;
    CHECK_EQI(hi, 5);
    DecisionOutput o = ac_decide(mkin(true, 2, H, C, false, C - 0.5f, 2000), st);
    CHECK_EQI(o.fan_idx, hi);                  // holds during the dwell
    o = ac_decide(mkin(true, 2, H, C, false, C - 0.5f, 62000), st);
    CHECK_EQI(o.fan_idx, 4);                   // eases to the at-target level
  }
}

// Group M - compressor gate. Policy is pure (comp_sig/admit/observe); the
// controller only seeds from hardware and routes pending_update as user_write.
static void group_m_comp_gate() {
  // Signature map: all 5 modes x power.
  CHECK_EQI(comp_sig(false, 0), COMP_SIG_IDLE);
  CHECK_EQI(comp_sig(false, 2), COMP_SIG_IDLE);
  CHECK_EQI(comp_sig(true, 3), COMP_SIG_IDLE);   // FAN
  CHECK_EQI(comp_sig(true, 0), COMP_SIG_HEAT);
  CHECK_EQI(comp_sig(true, 1), COMP_SIG_COOL);   // DRY: same direction as COOL
  CHECK_EQI(comp_sig(true, 2), COMP_SIG_COOL);
  CHECK_EQI(comp_sig(true, 4), COMP_SIG_AUTO);

  // Seeded boot: first autonomous change deferred until dwell from seed;
  // deferral mutates nothing; >= boundary admits.
  {
    CompGateState g; g.sig = COMP_SIG_COOL; g.since = 1000;
    CHECK(!comp_gate_admit(g, COMP_SIG_IDLE, false, 1000 + COMP_MIN_DWELL_MS - 1));
    CHECK(g.sig == COMP_SIG_COOL && g.since == 1000);
    CHECK(comp_gate_admit(g, COMP_SIG_IDLE, false, 1000 + COMP_MIN_DWELL_MS));
    CHECK(g.sig == COMP_SIG_IDLE && g.since == 1000 + COMP_MIN_DWELL_MS);
  }

  // Same-sig steady state never refreshes since: dwell measures the last
  // transition, so a flapping decision cannot postpone its own application.
  {
    CompGateState g; g.sig = COMP_SIG_HEAT; g.since = 5;
    CHECK(comp_gate_admit(g, COMP_SIG_HEAT, false, 400000));
    CHECK(g.since == 5);
  }

  // Flap during deferral: A applied, B deferred, back to A (no-op), B admits
  // exactly at dwell from A's application. Unseeded first apply records.
  {
    CompGateState g;
    CHECK(comp_gate_admit(g, COMP_SIG_HEAT, false, 100));
    CHECK(!comp_gate_admit(g, COMP_SIG_IDLE, false, 60100));
    CHECK(comp_gate_admit(g, COMP_SIG_HEAT, false, 65100));
    CHECK(g.since == 100);
    CHECK(!comp_gate_admit(g, COMP_SIG_IDLE, false, 100 + COMP_MIN_DWELL_MS - 1));
    CHECK(comp_gate_admit(g, COMP_SIG_IDLE, false, 100 + COMP_MIN_DWELL_MS));
  }

  // User write bypasses and records: the dwell restarts from the user action,
  // re-arming against the next autonomous flip.
  {
    CompGateState g; g.sig = COMP_SIG_IDLE; g.since = 0;
    CHECK(comp_gate_admit(g, COMP_SIG_COOL, true, 1000));
    CHECK(g.sig == COMP_SIG_COOL && g.since == 1000);
    CHECK(!comp_gate_admit(g, COMP_SIG_HEAT, false, 2000));
  }

  // External IR transition restarts the dwell; the decision divergence that
  // follows (Smart Auto still wanting the old mode) defers instead of reverting.
  {
    CompGateState g; g.sig = COMP_SIG_COOL; g.since = 0;
    comp_gate_observe_external(g, COMP_SIG_HEAT, 400000);
    CHECK(g.sig == COMP_SIG_HEAT && g.since == 400000);
    CHECK(!comp_gate_admit(g, COMP_SIG_COOL, false, 400000 + 5000));
    CHECK(comp_gate_admit(g, COMP_SIG_COOL, false, 400000 + COMP_MIN_DWELL_MS));
  }

  // Re-observing the same external state is a no-op.
  {
    CompGateState g; g.sig = COMP_SIG_HEAT; g.since = 7;
    comp_gate_observe_external(g, COMP_SIG_HEAT, 900000);
    CHECK(g.since == 7);
  }

  // millis wrap: since near UINT32_MAX, now past zero.
  {
    CompGateState g; g.sig = COMP_SIG_COOL; g.since = 0xFFFFFF00u;
    CHECK(!comp_gate_admit(g, COMP_SIG_IDLE, false, 0x00000100u));
    CHECK(comp_gate_admit(g, COMP_SIG_IDLE, false, 0xFFFFFF00u + COMP_MIN_DWELL_MS));
  }

  // AUTO boundary is gated both directions: native AUTO compresses in a
  // direction the firmware cannot see, so crossing it may be a reversal.
  {
    CompGateState g; g.sig = COMP_SIG_HEAT; g.since = 0;
    CHECK(!comp_gate_admit(g, COMP_SIG_AUTO, false, 1000));
    CHECK(comp_gate_admit(g, COMP_SIG_AUTO, false, COMP_MIN_DWELL_MS));
    CHECK(!comp_gate_admit(g, COMP_SIG_COOL, false, COMP_MIN_DWELL_MS + 1000));
  }
}

int main() {
  group_a_fan_curve();
  group_b_edge_cases();
  group_c_hysteresis();
  group_d_ramp_timing();
  group_e_oracle_sweep();
  group_f_determinism();
  group_g_dehumidify_toggle();
  group_h_pull_table();
  group_i_auto_fan_levels();
  group_j_no_reversal();
  group_k_normalize();
  group_l_fan_dither();
  group_m_comp_gate();
  group_n_humidity_latch();
  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
