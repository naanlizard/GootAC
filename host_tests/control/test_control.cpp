// The driver and the control core against a simulated AC on the CN105 line.
// Head::control() stands in for update_physical_ac() in src/ac_controller.cpp.
#include "HardwareSerial.h"
#include "HeatPump.h"
#include "ac_decision.h"
#include "glog.h"
#include <memory>
#include <vector>

uint32_t g_now = 0;
void glog_log(uint8_t, const char *, PGM_P, ...) {}
bool glog_trace_on() { return false; }

static int g_checks = 0, g_fails = 0;
#define CHECK(cond)                                                        \
  do {                                                                     \
    g_checks++;                                                            \
    if (!(cond)) {                                                         \
      g_fails++;                                                           \
      printf("FAIL %s:%d  %s\n", __func__, __LINE__, #cond);               \
    }                                                                      \
  } while (0)

static const uint8_t MODE_BYTE[5] = {0x01, 0x02, 0x03, 0x07, 0x08};
static const uint32_t SECOND = 1000, MINUTE = 60000;

struct SimAc {
  HardwareSerial line;
  bool power = false;
  uint8_t mode = MODE_IDX_COOL;
  float temp = 25.0f;
  uint8_t fan = 0, vane = 0;
  float room = 22.0f;
  bool room_empty = false;    // both room bytes zero
  uint8_t flags = 0;
  int lose = 0;               // SETs to acknowledge and then ignore
  bool half_degrees = true;
  uint32_t lag = 0;           // time until a SET shows in the settings packet
  uint32_t mode_lag = 0;      // the same, but power shows at once
  int mute = 0;               // settings requests to leave unanswered
  int sets = 0;               // SETs received
  bool seen_mode[5] = {};     // modes ever commanded while on

  SimAc() { line.on_write = [this](uint8_t b) { on_byte(b); }; }

  void press(bool p, uint8_t m) { power = p; mode = m; }

  void step() {
    if (late_at && g_now >= late_at) { late_at = 0; apply(late); }
    if (!reply_.empty() && g_now >= reply_at) {
      line.rx.insert(line.rx.end(), reply_.begin(), reply_.end());
      reply_.clear();
    }
  }

private:
  std::vector<uint8_t> in, reply_, late;
  uint32_t reply_at = 0, late_at = 0;

  void on_byte(uint8_t b) {
    in.push_back(b);
    if (in.size() < 5 || in.size() < 6u + in[4]) return;
    const std::vector<uint8_t> p = in;
    in.clear();
    if (p[1] == 0x5a) return reply(0x7a, {0x00});
    std::vector<uint8_t> d(16, 0);
    if (p[1] == 0x41) {
      sets++;
      if (lose > 0) lose--;
      else if (lag || mode_lag) {
        late = p;
        late_at = g_now + lag + mode_lag;
        if (mode_lag && (p[6] & 0x01)) power = p[8];
      }
      else apply(p);
      return reply(0x61, d);
    }
    d[0] = p[5];
    if (p[5] == 0x02) {
      if (mute > 0) { mute--; return; }
      d[3] = power;
      d[4] = MODE_BYTE[mode];
      d[5] = (uint8_t)(31 - (int)temp);
      d[6] = fan;
      d[7] = vane;
      d[10] = 0x03;
      if (half_degrees) d[11] = (uint8_t)(temp * 2 + 128);
    } else if (p[5] == 0x03) {
      if (!room_empty) d[6] = (uint8_t)(room * 2 + 128);
    } else if (p[5] == 0x09) {
      d[3] = flags;
    }
    reply(0x62, d);
  }

  void apply(const std::vector<uint8_t> &p) {
    const uint8_t bits = p[6];
    if (bits & 0x01) power = p[8];
    if (bits & 0x02)
      for (uint8_t i = 0; i < 5; i++)
        if (MODE_BYTE[i] == p[9]) mode = i;
    if (bits & 0x04) temp = half_degrees ? (p[19] - 128) / 2.0f : 31 - p[10];
    if (bits & 0x08) fan = p[11];
    if (bits & 0x10) vane = p[12];
    if (power) seen_mode[mode] = true;
  }

  void reply(uint8_t type, const std::vector<uint8_t> &data) {
    std::vector<uint8_t> r = {0xfc, type, 0x01, 0x30, (uint8_t)data.size()};
    r.insert(r.end(), data.begin(), data.end());
    uint8_t sum = 0;
    for (uint8_t b : r) sum += b;
    r.push_back((uint8_t)(0xfc - sum));
    reply_ = r;
    reply_at = g_now + 150;
  }
};

struct Head {
  SimAc ac;
  std::unique_ptr<HeatPump> hp;
  ControlState ctl;
  BootRecord rtc = {0xDEADBEEF, 0x12345678};
  uint8_t active = 1, target_mode = HK_TARGET_AUTO;  // the saved setting
  float heat = 20.0f, cool = 26.0f;
  uint8_t dehumidify = 0;
  float humidity = 0.0f;
  int external = 0;

  AcSetting setting(const heatpumpSettings &s) {
    AcSetting out;
    out.power = strcmp(s.power, "ON") == 0;
    for (uint8_t i = 0; i < 5; i++)
      if (strcmp(s.mode, hp->MODE_MAP[i]) == 0) out.mode = i;
    out.temp = s.temperature;
    return out;
  }

  void boot(bool power_on) {
    g_now = 0;
    next_control = 5000;
    ac.line.rx.clear();
    hp.reset(new HeatPump());
    control_boot(ctl, power_on, rtc);
    rtc = boot_record(ctl.track);
    hp->setSettingsChangedCallback([this]() {
      const AcReport kind =
          control_report(ctl, setting(hp->getSettings()), g_now, active, target_mode, dehumidify);
      if (kind == REPORT_EXTERNAL) external++;
      rtc = boot_record(ctl.track);
    });
    hp->connect(&ac.line);
  }

  void control(bool user) {
    DecisionInput in;
    in.active = active;
    in.target_mode = target_mode;
    in.heat_threshold = heat;
    in.cool_threshold = cool;
    in.dehumidify = dehumidify;
    in.humidity_pct = humidity;
    in.now_ms = g_now;
    in.room_temp = hold_room(ctl.room, hp->getRoomTemperature(), 10, 45, g_now);
    DecisionOutput out;
    if (control_step(ctl, in, user, out) != STEP_APPLY) return;
    const heatpumpSettings before = hp->getWantedSettings();
    hp->setFanSpeedIndex(out.fan_idx);
    hp->setPowerSetting(out.power);
    if (out.power) {
      hp->setModeIndex(out.mode);
      if (out.mode != MODE_IDX_FAN && out.mode != MODE_IDX_DRY) hp->setTemperature(out.temp);
    }
    if (hp->getWantedSettings() != before || user || track_wants_send(ctl.track)) {
      hp->update();
      track_command(ctl.track, setting(hp->getWantedSettings()), g_now);
      rtc = boot_record(ctl.track);
    }
  }

  void run(uint32_t ms) {
    for (const uint32_t end = g_now + ms; g_now < end; g_now += 20) {
      ac.step();
      hp->loop();
      if (g_now >= next_control) {
        next_control = g_now + 5000;
        if (hp->isConnected()) control(false);
        if (track_wants_report(ctl.track, g_now)) hp->requestSettings();
      }
    }
  }

  // Runs until a new command has reached the AC, which has not reported since.
  bool command_goes_out() {
    for (int i = 0; i < 40 && !ctl.track.pending(); i++) run(SECOND);
    run(1500);
    return ctl.track.pending();
  }

  bool fault() { return track_fault(ctl.track, g_now); }

private:
  uint32_t next_control = 0;
};

// Accessory on, Smart Auto, room inside the range, compressor dwell over.
static void settle(Head &h) {
  h.boot(true);
  h.run(6 * MINUTE);
}

static void lost_commands_are_repeated() {
  Head h;
  settle(h);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_FAN);
  h.ac.lose = 2;
  h.ac.room = 18.0f;
  h.run(25 * SECOND);
  CHECK(h.ac.mode == MODE_IDX_FAN && !h.fault());
  h.run(45 * SECOND);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_HEAT && h.ac.temp == 20.5f);
  CHECK(!h.ctl.track.pending() && h.external == 0 && h.active == 1);
}

static void refusal_raises_a_fault() {
  Head h;
  settle(h);
  h.ac.lose = 1000;
  h.ac.room = 18.0f;
  const int before = h.ac.sets;
  h.run(60 * SECOND);
  CHECK(!h.fault());
  h.run(60 * SECOND);
  CHECK(h.fault() && h.ac.sets - before == 4);
  h.run(60 * MINUTE);
  CHECK(h.fault() && h.ac.sets - before <= 10);
  CHECK(h.active == 1 && h.external == 0);
  h.ac.lose = 0;
  h.run(12 * MINUTE);
  CHECK(h.ac.mode == MODE_IDX_HEAT && !h.fault());
}

static void remote_press_is_adopted() {
  Head h;
  h.target_mode = HK_TARGET_HEAT;
  h.dehumidify = 1;
  h.ac.room = 18.0f;
  settle(h);
  CHECK(h.ac.mode == MODE_IDX_HEAT);
  h.ac.press(true, MODE_IDX_COOL);
  h.run(20 * SECOND);
  CHECK(h.external == 1 && h.active == 1 && h.target_mode == HK_TARGET_COOL);
  CHECK(h.dehumidify == 1);

  // Back to what the firmware last commanded: still a press.
  h.ac.press(true, MODE_IDX_HEAT);
  h.run(20 * SECOND);
  CHECK(h.external == 2 && h.target_mode == HK_TARGET_HEAT);

  h.ac.press(false, MODE_IDX_HEAT);
  h.run(20 * MINUTE);
  CHECK(h.external == 3 && h.active == 0 && !h.ac.power);
  CHECK(h.target_mode == HK_TARGET_HEAT && h.dehumidify == 0);
}

static void remote_press_beats_a_lost_command() {
  Head h;
  settle(h);
  h.ac.lose = 1;
  h.ac.room = 18.0f;
  CHECK(h.command_goes_out());
  h.ac.press(false, MODE_IDX_FAN);
  h.run(10 * MINUTE);
  CHECK(h.external == 1 && h.active == 0 && !h.ac.power);
}

static void blocked_head_is_left_alone() {
  Head h;
  settle(h);
  h.ac.flags = HP_STATUS_BLOCKED_BY_OTHER;
  h.ac.room = 18.0f;
  h.run(30 * SECOND);
  const int before = h.ac.sets;
  h.run(30 * MINUTE);
  CHECK(h.ac.sets == before && !h.fault() && h.ac.mode == MODE_IDX_HEAT);
}

static void reversal_before_the_readback_is_sent() {
  Head h;
  h.active = 0;
  settle(h);
  CHECK(!h.ac.power);
  h.active = 1;
  h.control(true);
  h.run(1200);
  CHECK(h.ac.power && h.ctl.track.pending());
  h.active = 0;
  h.control(true);
  h.run(4 * SECOND);
  CHECK(!h.ac.power);  // at once, not with the first repeat
  h.run(30 * SECOND);
  CHECK(!h.ac.power && h.active == 0 && h.external == 0);
}

static void lost_reversal_is_not_a_remote_press() {
  for (uint8_t want = 0; want < 2; want++) {
    Head h;
    h.active = want;
    settle(h);
    h.active = !want;
    h.control(true);
    h.run(1200);
    h.ac.lose = 1;
    h.active = want;
    h.control(true);
    h.run(40 * SECOND);
    CHECK(h.ac.power == (want == 1) && h.active == want && h.external == 0);
  }
}

static void half_applied_command_is_not_a_remote_press() {
  Head h;
  h.active = 0;
  h.target_mode = HK_TARGET_HEAT;
  h.ac.room = 18.0f;
  settle(h);
  CHECK(!h.ac.power && h.ac.mode == MODE_IDX_COOL);
  h.ac.mode_lag = 5000;
  h.active = 1;
  h.control(true);
  h.run(4 * SECOND);
  CHECK(h.ctl.track.last.power && h.ctl.track.last.mode == MODE_IDX_COOL);
  h.run(25 * SECOND);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_HEAT && !h.ctl.track.pending());
  CHECK(h.external == 0 && h.active == 1 && h.target_mode == HK_TARGET_HEAT);
}

static void first_settings_packet_is_kept() {
  SimAc ac;
  ac.press(true, MODE_IDX_HEAT);
  g_now = 0;
  HeatPump hp;
  hp.connect(&ac.line);
  while (g_now < 10 * SECOND) { ac.step(); hp.loop(); g_now += 20; }
  CHECK(strcmp(hp.getSettings().power, "ON") == 0);
  CHECK(strcmp(hp.getWantedSettings().mode, "HEAT") == 0);
}

static void power_cut_restores_the_saved_setting() {
  Head h;
  h.target_mode = HK_TARGET_HEAT;
  h.ac.room = 18.0f;
  h.ac.press(false, MODE_IDX_COOL);
  h.boot(true);
  h.run(20 * SECOND);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_HEAT);

  h.ac.press(false, MODE_IDX_COOL);
  h.ac.lose = 2;
  h.boot(true);
  h.run(90 * SECOND);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_HEAT);
  CHECK(h.active == 1 && h.target_mode == HK_TARGET_HEAT && h.external == 0);

  // The cut is over: the remote counts again.
  h.ac.press(false, MODE_IDX_HEAT);
  h.run(20 * SECOND);
  CHECK(h.active == 0 && h.external == 1);
}

static void head_that_restarts_itself_stays_off() {
  Head h;
  h.active = 0;
  h.boot(true);
  h.run(20 * SECOND);
  CHECK(!h.ac.power);
  h.ac.press(true, MODE_IDX_COOL);
  h.run(60 * SECOND);
  CHECK(!h.ac.power && h.active == 0 && h.external == 0);
}

static void deaf_head_after_a_power_cut_still_obeys_the_remote() {
  Head h;
  h.target_mode = HK_TARGET_HEAT;
  h.ac.room = 18.0f;
  h.ac.lose = 1000;
  h.boot(true);
  h.run(3 * MINUTE);
  CHECK(h.fault() && h.external == 0);
  h.ac.press(true, MODE_IDX_COOL);
  h.run(20 * SECOND);
  CHECK(h.external == 1 && h.target_mode == HK_TARGET_COOL && !h.fault());
}

static void reboot_keeps_the_saved_setting() {
  Head h;
  h.target_mode = HK_TARGET_HEAT;
  h.ac.room = 18.0f;
  settle(h);
  const int before = h.ac.sets;
  h.boot(false);
  h.run(10 * MINUTE);
  CHECK(h.external == 0 && h.active == 1 && h.ac.power && h.ac.mode == MODE_IDX_HEAT);
  CHECK(h.ac.sets <= before + 1);

  // An OFF from HomeKit that was lost right before the reboot.
  h.ac.lose = 1;
  h.active = 0;
  h.control(true);
  h.run(3 * SECOND);
  CHECK(h.ac.power);
  h.boot(false);
  h.run(6 * MINUTE);
  CHECK(h.active == 0 && !h.ac.power && h.external == 0);
}

static void remote_press_during_a_reboot_is_adopted() {
  Head h;
  h.target_mode = HK_TARGET_HEAT;
  h.ac.room = 18.0f;
  settle(h);
  h.ac.press(false, MODE_IDX_HEAT);
  h.boot(false);
  h.run(10 * MINUTE);
  CHECK(h.external == 1 && h.active == 0 && !h.ac.power);
}

static void first_update_keeps_the_dwell() {
  Head h;
  h.active = 0;
  h.ac.press(true, MODE_IDX_COOL);
  h.boot(false);  // soft reset without a record
  h.run(2 * MINUTE);
  CHECK(h.ac.power && h.active == 0 && h.external == 0);
  h.run(5 * MINUTE);
  CHECK(!h.ac.power && h.active == 0 && h.external == 0);
}

static void drying_does_not_switch_the_accessory_on() {
  Head h;
  h.active = 0;
  h.dehumidify = 1;
  h.humidity = 70.0f;
  settle(h);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_DRY);
  h.ac.temp = 18.0f;
  h.run(MINUTE);
  h.boot(false);
  h.run(6 * MINUTE);
  CHECK(h.active == 0 && h.external == 0 && h.ac.mode == MODE_IDX_DRY);
}

static void remote_off_stops_the_dehumidifier() {
  const struct { uint8_t active; float room; uint8_t mode; } cases[] = {
      {0, 22.0f, MODE_IDX_DRY},   // dehumidifier alone
      {1, 22.0f, MODE_IDX_DRY},   // idle band, quiet fan
      {1, 25.0f, MODE_IDX_FAN},   // idle band, the fan still runs
      {1, 28.0f, MODE_IDX_COOL},
  };
  for (const auto &c : cases) {
    Head h;
    h.active = c.active;
    h.dehumidify = 1;
    h.humidity = 70.0f;
    h.ac.room = c.room;
    settle(h);
    CHECK(h.ac.power && h.ac.mode == c.mode);
    h.ac.press(false, c.mode);
    h.run(20 * MINUTE);
    CHECK(!h.ac.power && h.external == 1);
    CHECK(h.active == 0 && h.dehumidify == 0);
  }
}

static void remote_on_then_off_stays_off() {
  Head h;
  h.active = 0;
  h.dehumidify = 1;
  h.humidity = 40.0f;
  settle(h);
  CHECK(!h.ac.power);
  h.ac.press(true, MODE_IDX_COOL);
  h.run(MINUTE);
  CHECK(h.active == 1);
  h.ac.press(false, MODE_IDX_COOL);
  h.run(MINUTE);
  CHECK(h.external == 2 && h.active == 0 && h.dehumidify == 0);
  h.humidity = 70.0f;
  h.run(20 * MINUTE);
  CHECK(!h.ac.power && h.active == 0);
}

static void own_off_keeps_the_dehumidifier_switch() {
  Head h;
  h.active = 0;
  h.dehumidify = 1;
  h.humidity = 70.0f;
  settle(h);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_DRY);

  // Dry air: once the OFF itself is lost, once the reports about it.
  for (const bool lost : {true, false}) {
    h.humidity = 40.0f;
    if (lost) h.ac.lose = 1;
    else h.ac.mute = 3;
    h.run(6 * MINUTE);
    CHECK(!h.ac.power && h.dehumidify == 1 && h.external == 0);
    h.humidity = 70.0f;
    h.run(6 * MINUTE);
    CHECK(h.ac.power && h.ac.mode == MODE_IDX_DRY);
  }

  // A reboot forgets the humidity until the next push.
  h.boot(false);
  h.humidity = 0.0f;
  h.run(6 * MINUTE);
  CHECK(!h.ac.power && h.active == 0 && h.dehumidify == 1 && h.external == 0);
  h.humidity = 70.0f;
  h.run(6 * MINUTE);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_DRY);

  // Power cut: the head comes back off.
  h.ac.press(false, MODE_IDX_DRY);
  h.boot(true);
  h.humidity = 0.0f;
  h.run(2 * MINUTE);
  CHECK(!h.ac.power && h.dehumidify == 1 && h.external == 0);
  h.humidity = 70.0f;
  h.run(6 * MINUTE);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_DRY && h.active == 0);
}

static void heat_chosen_while_off_survives() {
  Head h;
  h.active = 0;
  settle(h);
  h.target_mode = HK_TARGET_HEAT;
  h.control(true);
  h.run(MINUTE);
  h.ac.mode = MODE_IDX_AUTO;
  h.run(MINUTE);
  h.boot(false);
  h.run(MINUTE);
  CHECK(h.target_mode == HK_TARGET_HEAT && h.active == 0 && h.external == 0);

  h.active = 1;
  h.control(true);
  h.run(20 * SECOND);
  h.ac.press(false, MODE_IDX_COOL);
  h.run(20 * SECOND);
  CHECK(h.active == 0 && h.target_mode == HK_TARGET_HEAT);
}

static void bad_reading_changes_nothing() {
  Head h;
  settle(h);
  const int before = h.ac.sets;
  h.ac.room = -20.0f;
  h.run(9 * MINUTE);
  CHECK(h.ac.sets == before && h.ac.mode == MODE_IDX_FAN);
  h.ac.room = 22.0f;
  h.run(MINUTE);
  h.ac.room_empty = true;
  h.run(9 * MINUTE);
  CHECK(h.ac.sets == before && !h.ac.seen_mode[MODE_IDX_AUTO]);
  h.run(3 * MINUTE);
  CHECK(h.ac.mode == MODE_IDX_AUTO);
}

static void bad_reading_at_boot() {
  Head h;
  h.ac.room_empty = true;
  h.boot(true);
  h.run(MINUTE);
  CHECK(!h.ac.power);
  h.ac.room_empty = false;
  h.run(25 * SECOND);
  CHECK(h.ac.power && h.ac.mode == MODE_IDX_FAN && !h.ac.seen_mode[MODE_IDX_AUTO]);

  // OFF needs no room reading.
  h.ac.room_empty = true;
  h.active = 0;
  h.boot(true);
  h.run(20 * SECOND);
  CHECK(!h.ac.power);
}

static void slow_report_is_not_a_refusal() {
  Head h;
  settle(h);
  h.ac.lag = 4000;
  const int before = h.ac.sets;
  h.ac.room = 18.0f;
  h.run(2 * MINUTE);
  CHECK(h.ac.mode == MODE_IDX_HEAT && h.ac.sets - before == 1 && h.external == 0);
}

static void whole_degree_head_is_not_a_refusal() {
  Head h;
  h.ac.half_degrees = false;
  settle(h);
  h.ac.room = 18.0f;
  h.run(30 * SECOND);
  const int before = h.ac.sets;
  CHECK(h.ac.mode == MODE_IDX_HEAT && h.ac.temp == 20.0f && !h.ctl.track.pending());
  h.run(10 * MINUTE);
  CHECK(h.ac.sets == before && !h.fault() && h.external == 0);
}

static void lost_command_nobody_wants_any_more() {
  Head h;
  settle(h);
  h.ac.lose = 1;
  h.ac.room = 18.0f;
  CHECK(h.command_goes_out());
  h.ac.room = 22.0f;
  h.run(2 * MINUTE);
  CHECK(!h.ac.seen_mode[MODE_IDX_HEAT] && h.ac.mode == MODE_IDX_FAN);
  CHECK(!h.ctl.track.pending() && !h.fault() && h.external == 0);
}

int main() {
  lost_commands_are_repeated();
  refusal_raises_a_fault();
  remote_press_is_adopted();
  remote_press_beats_a_lost_command();
  blocked_head_is_left_alone();
  reversal_before_the_readback_is_sent();
  lost_reversal_is_not_a_remote_press();
  half_applied_command_is_not_a_remote_press();
  first_settings_packet_is_kept();
  power_cut_restores_the_saved_setting();
  head_that_restarts_itself_stays_off();
  deaf_head_after_a_power_cut_still_obeys_the_remote();
  reboot_keeps_the_saved_setting();
  remote_press_during_a_reboot_is_adopted();
  first_update_keeps_the_dwell();
  drying_does_not_switch_the_accessory_on();
  remote_off_stops_the_dehumidifier();
  remote_on_then_off_stays_off();
  own_off_keeps_the_dehumidifier_switch();
  heat_chosen_while_off_survives();
  bad_reading_changes_nothing();
  bad_reading_at_boot();
  slow_report_is_not_a_refusal();
  whole_degree_head_is_not_a_refusal();
  lost_command_nobody_wants_any_more();
  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
