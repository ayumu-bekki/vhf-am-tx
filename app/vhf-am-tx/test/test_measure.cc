// Host test: D:MEASURE (spec 12) - constants, the dot source, the 800Hz tone,
// the fixed 1.5W stage, the item buttons, the timeout and the battery inhibit.
//
// The keyer is driven one 25kHz tick at a time, like the ISR does, and the TX
// controller and the mode once per millisecond, like the main loop and the UI
// task do.
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "cw_keyer.h"
#include "hardware_config.h"
#include "measure_mode.h"
#include "modulation_map.h"
#include "modulator.h"
#include "si5351a.h"
#include "tone_generator.h"
#include "tx_controller.h"

using namespace transmitter_system;
namespace hc = transmitter_system::hardware_config;

int64_t g_fake_time_us = 0;
extern std::vector<std::string> g_trace;

static int g_fail = 0;
static void Check(bool ok, const char* what) {
  printf("  %-66s %s\n", what, ok ? "OK" : "MISMATCH");
  if (!ok) ++g_fail;
}

struct Req { uint32_t tick; bool on; };
static uint32_t g_tick = 0;
static std::vector<Req> g_reqs;
static void OnClk(void*, bool on) { g_reqs.push_back({g_tick, on}); }

struct Run {
  std::vector<float> x;
  std::vector<uint32_t> down_start;   // key went down
  std::vector<uint32_t> sound_start;  // envelope left zero
  std::vector<uint32_t> silent_from;  // envelope reached zero
  std::vector<bool> quiet;            // IsI2cQuiet()
};

static Run DriveDots(ToneGenerator::KeyingMode mode, uint32_t ticks) {
  // Leaked on purpose: the keyer is not copyable and lives as long as the run.
  ToneGenerator& tone = *new ToneGenerator();
  tone.Initialize();
  tone.SetKeyingMode(mode);
  tone.SetCustomTone(hc::kMeasA2aPhaseInc, hc::kMeasA2aAmp);
  CwKeyer& keyer = *new CwKeyer();
  keyer.SetToneGenerator(&tone);
  keyer.SetWpm(5);  // must not matter
  keyer.SetClkRequestCallback(&OnClk, nullptr);
  g_reqs.clear();
  keyer.SendDots(hc::kMeasDotUnitSamples);

  Run r;
  bool prev_down = false, prev_silent = true;
  for (g_tick = 0; g_tick < ticks; ++g_tick) {
    r.x.push_back(keyer.Tick());
    const bool down = tone.IsKeyDown();
    const bool silent = tone.IsSilent();
    if (down && !prev_down) r.down_start.push_back(g_tick);
    if (!silent && prev_silent) r.sound_start.push_back(g_tick);
    if (silent && !prev_silent) r.silent_from.push_back(g_tick);
    r.quiet.push_back(keyer.IsI2cQuiet());
    prev_down = down;
    prev_silent = silent;
  }
  return r;
}

// Mode + controller + keyer, stepped together.
struct Rig {
  Modulator mod;
  Si5351A syn;
  ToneGenerator tone;
  CwKeyer keyer;
  TxController tx;
  MeasureMode meas{tx, keyer, mod};

  Rig() {
    tone.Initialize();
    keyer.SetToneGenerator(&tone);
    tx.SetModulator(&mod);
    tx.SetSi5351A(&syn);
    tx.SetToneGenerator(&tone);
    tx.SetCwKeyer(&keyer);
    meas.SetToneGenerator(&tone);
    meas.SetFrequencyHz(144920000);
    g_trace.clear();
    g_fake_time_us = 0;
    meas.Enter();
  }
  void Ms(int ms) {
    for (int i = 0; i < ms; ++i) {
      for (int t = 0; t < 25; ++t) keyer.Tick();
      g_fake_time_us += 1000;
      tx.Tick();
      meas.Tick();
    }
  }
  // Milliseconds from now until the ramp-down shows up in the trace.
  int MsToRampDown(int limit) {
    for (int i = 1; i <= limit; ++i) {
      Ms(1);
      for (auto& e : g_trace) if (e == "duty:ramp_down") return i;
    }
    return -1;
  }
  bool Traced(const char* what) const {
    for (auto& e : g_trace) if (e == what) return true;
    return false;
  }
  int TraceIndex(const char* what) const {
    for (size_t i = 0; i < g_trace.size(); ++i) if (g_trace[i] == what) return (int)i;
    return -1;
  }
};

int main() {
  char buf[128];

  printf("--- constants ---\n");
  {
    snprintf(buf, sizeof(buf), "m2_gain(800) = %.4f (0.847 +-0.001)",
             (double)hc::m2_gain(800));
    Check(std::fabs(hc::m2_gain(800) - 0.847f) <= 0.001f, buf);
    snprintf(buf, sizeof(buf), "m2_gain(698) = %.4f (0.877 +-0.001)",
             (double)hc::m2_gain(698));
    Check(std::fabs(hc::m2_gain(698) - 0.877f) <= 0.001f, buf);
    snprintf(buf, sizeof(buf), "kMeasA2aAmp = %.4f (0.945 at m = 0.80)",
             (double)hc::kMeasA2aAmp);
    Check(std::fabs(hc::kMeasA2aAmp - 0.945f) <= 0.001f, buf);
    Check(hc::kMeasA2aPhaseInc == 0x083126E9u, "phase step 0x083126E9");
    Check(hc::kMeasDotUnitSamples == 1000, "dot unit 1000 ticks (40ms)");
    Check(hc::kXGainA2a == 0.912f, "ARDF kXGainA2a untouched (0.912)");
  }

  printf("\n--- duty ---\n");
  {
    const float s = hc::PowerFactor(0);
    const uint32_t carrier = modulation_map::XToDuty(0.0f, nullptr, s);
    snprintf(buf, sizeof(buf), "CARRIER duty %u = kDutyCarrier %u (kModKCal %.4f)",
             carrier, hc::kDutyCarrier, (double)hc::kModKCal);
    Check(carrier == hc::kDutyCarrier && carrier == hc::CarrierDuty(0), buf);
    const uint32_t peak = modulation_map::XToDuty(hc::kMeasA2aAmp, nullptr, s);
    const uint32_t trough = modulation_map::XToDuty(-hc::kMeasA2aAmp, nullptr, s);
    snprintf(buf, sizeof(buf), "tone peak %u <= kDutyLimit %u", peak, hc::kDutyLimit);
    Check(peak <= hc::kDutyLimit, buf);
    snprintf(buf, sizeof(buf), "tone trough %u > 0 (no clamp at the bottom)", trough);
    Check(trough > 0, buf);
  }

  printf("\n--- dots (A2A, tone keying) ---\n");
  {
    Run r = DriveDots(ToneGenerator::KeyingMode::kToneKeying, 25000);
    Check(r.sound_start.size() >= 10, "dots keep coming");
    bool span_ok = true, gap_ok = true, period_ok = true;
    for (size_t i = 0; i + 1 < r.sound_start.size() && i < r.silent_from.size(); ++i) {
      if (r.silent_from[i] - r.sound_start[i] != 1000) span_ok = false;
      if (r.sound_start[i + 1] - r.silent_from[i] != 1000) gap_ok = false;
      if (r.sound_start[i + 1] - r.sound_start[i] != 2000) period_ok = false;
    }
    Check(span_ok, "dit sounds for 1000 ticks, edges included");
    Check(gap_ok, "silence between dits 1000 ticks");
    Check(period_ok, "period 2000 ticks (80ms)");
    float lo = 0, hi = 0;
    for (float v : r.x) { if (v < lo) lo = v; if (v > hi) hi = v; }
    snprintf(buf, sizeof(buf), "x within -1..+1 (%.3f..%.3f)", (double)lo, (double)hi);
    Check(lo >= -1.0f && hi <= 1.0f && hi > 0.9f, buf);
    // Flat top: full amplitude reached 125 ticks in, released 875 ticks in.
    const uint32_t s0 = r.sound_start[0];
    float top = 0;
    for (uint32_t i = s0 + 125; i < s0 + 875; ++i) top = std::fmax(top, std::fabs(r.x[i]));
    float edge = 0;
    for (uint32_t i = s0; i < s0 + 20; ++i) edge = std::fmax(edge, std::fabs(r.x[i]));
    Check(top > 0.94f && edge < 0.1f, "125 tick rising edge, then the 30ms flat top");
  }

  printf("\n--- dots (A1A) ---\n");
  {
    Run r = DriveDots(ToneGenerator::KeyingMode::kA1a, 25000);
    bool lead_ok = true, tail_ok = true, in_gap = true;
    size_t on = 0, off = 0;
    for (const Req& q : g_reqs) {
      if (q.on) {
        uint32_t next = 0;
        for (uint32_t d : r.down_start) if (d >= q.tick) { next = d; break; }
        if (next - q.tick != hc::kA1aClkLeadSamples) lead_ok = false;
        // Inside the silence before that dit (except the very first lead).
        bool inside = q.tick < r.down_start[0];
        for (size_t i = 0; i < r.silent_from.size(); ++i)
          if (q.tick >= r.silent_from[i] && q.tick < next) inside = true;
        if (!inside) in_gap = false;
        ++on;
      } else {
        uint32_t last = 0;
        for (uint32_t s : r.silent_from) if (s <= q.tick) last = s;
        // +-1 tick, as in test_a1a: the tail counts from the tick after.
        const int tail = (int)q.tick - (int)last;
        if (tail < (int)hc::kA1aClkTailSamples - 1 ||
            tail > (int)hc::kA1aClkTailSamples + 1) tail_ok = false;
        bool inside = false;
        for (uint32_t d : r.sound_start) if (d > q.tick) { inside = true; break; }
        if (!inside && q.tick < 24000) in_gap = false;
        ++off;
      }
    }
    snprintf(buf, sizeof(buf), "%zu ON / %zu OFF requests", on, off);
    Check(on >= 10 && (on == off || on == off + 1), buf);
    Check(lead_ok, "ON 25 ticks before the key goes down");
    Check(tail_ok, "OFF 250 ticks after the envelope reached zero");
    Check(in_gap, "both inside the silence between dits");
    bool quiet_ok = true, quiet_seen = false;
    for (uint32_t i = 0; i < r.quiet.size(); ++i) {
      if (!r.quiet[i]) continue;
      quiet_seen = true;
      for (const Req& q : g_reqs)
        if (q.tick + hc::kA1aLcdGuardSamples > i &&
            q.tick < i + hc::kA1aLcdGuardSamples) quiet_ok = false;
      for (uint32_t s : r.sound_start)
        if (s >= i && s < i + hc::kA1aLcdGuardSamples) quiet_ok = false;
    }
    Check(quiet_seen && quiet_ok, "LCD window clear of every CLK0 switch by 8ms");
    float lo = 0, hi = -1;
    for (float v : r.x) { if (v < lo) lo = v; if (v > hi) hi = v; }
    Check(lo >= -1.0f && hi <= 1e-6f, "x within -1..0");
  }

  printf("\n--- FinishDots: the dit in progress goes out in full ---\n");
  {
    ToneGenerator tone; tone.Initialize();
    tone.SetKeyingMode(ToneGenerator::KeyingMode::kToneKeying);
    CwKeyer keyer; keyer.SetToneGenerator(&tone);
    keyer.SendDots(hc::kMeasDotUnitSamples);
    uint32_t t = 0, sounded = 0;
    for (; t < 100; ++t) keyer.Tick();      // 100 ticks into the first dit
    keyer.FinishDots();
    for (; t < 5000 && keyer.IsBusy(); ++t) {
      keyer.Tick();
      if (!tone.IsSilent()) ++sounded;
    }
    snprintf(buf, sizeof(buf), "busy drops %u ticks after the dit began (< 41ms)", t);
    Check(!keyer.IsBusy() && t < 1025, buf);
    Check(sounded >= 899, "no dit cut short");
  }

  printf("\n--- items: SW1 cycles, ignored on the air ---\n");
  {
    Rig rig;
    bool ok = rig.meas.GetItem() == MeasureMode::Item::kCarrier;
    const MeasureMode::Item want[] = {
        MeasureMode::Item::kA1aDot, MeasureMode::Item::kA2aDot,
        MeasureMode::Item::kA2aTone, MeasureMode::Item::kA3eMic,
        MeasureMode::Item::kCarrier};
    for (auto w : want) { rig.meas.OnSelect(); if (rig.meas.GetItem() != w) ok = false; }
    Check(ok, "1 -> 2 -> 3 -> 4 -> 5 -> 1, starts at CARRIER");
    rig.meas.OnExecute();
    rig.Ms(30);
    Check(rig.meas.IsActive() && rig.tx.IsTransmitting(), "SW2 starts");
    rig.meas.OnSelect();
    Check(rig.meas.GetItem() == MeasureMode::Item::kCarrier, "SW1 ignored on the air");
    rig.meas.OnExecute();
    rig.Ms(50);
    Check(!rig.meas.IsActive() && rig.tx.GetState() == TxState::kIdle, "SW2 stops");
    Check(rig.TraceIndex("duty:ramp_down") < rig.TraceIndex("carrier:OFF"),
          "ramp down before CLK0 off (spec 8.3)");
  }

  printf("\n--- output fixed at 1.5W ---\n");
  {
    for (uint8_t stage : {1, 2}) {
      Rig rig;
      rig.tx.SetPowerIndex(stage);  // what the UI sets for 500mW / 100mW
      rig.meas.ApplyTxSettings();
      rig.meas.OnExecute();
      rig.Ms(30);
      snprintf(buf, sizeof(buf), "PWR index %u: s = %.4f (1.5W)", stage,
               (double)rig.mod.GetPowerScale());
      Check(rig.mod.GetPowerScale() == hc::PowerFactor(0), buf);
    }
  }

  printf("\n--- per item start / stop ---\n");
  for (uint8_t n = 0; n < static_cast<uint8_t>(MeasureMode::Item::kCount); ++n) {
    Rig rig;
    for (uint8_t i = 0; i < n; ++i) rig.meas.OnSelect();
    const MeasureMode::Item item = rig.meas.GetItem();
    const char* name = MeasureMode::ItemName(item);
    rig.meas.OnExecute();
    rig.Ms(100);
    const bool a1a = item == MeasureMode::Item::kA1aDot;
    const bool tone = item == MeasureMode::Item::kA2aDot ||
                      item == MeasureMode::Item::kA2aTone;
    snprintf(buf, sizeof(buf), "%s: on the air", name);
    Check(rig.tx.IsTransmitting(), buf);
    snprintf(buf, sizeof(buf), "%s: %s", name,
             a1a ? "CLK0 output off after lock, no ramp" : "duty ramps up");
    Check(a1a ? (rig.Traced("carrier_out:OFF") && rig.Traced("duty:snap_full"))
              : rig.Traced("duty:ramp_up"), buf);
    snprintf(buf, sizeof(buf), "%s: tone amplitude %s", name,
             tone ? "kMeasA2aAmp" : "untouched");
    Check(rig.tone.GetAmplitude() == (tone ? hc::kMeasA2aAmp : hc::kXGainA2a), buf);
    if (item == MeasureMode::Item::kA1aDot || item == MeasureMode::Item::kA2aDot) {
      snprintf(buf, sizeof(buf), "%s: keyer sending dots", name);
      Check(rig.keyer.IsBusy(), buf);
    }
    // Press stop at the worst moment for the dots: just after a dit began.
    if (a1a || item == MeasureMode::Item::kA2aDot) {
      for (int i = 0; i < 200 && rig.tone.IsSilent(); ++i) rig.Ms(1);
    }
    g_trace.clear();
    rig.meas.OnExecute();
    const int ms = rig.MsToRampDown(200);
    const int limit = (a1a || item == MeasureMode::Item::kA2aDot) ? 40 + 12 : 12;
    snprintf(buf, sizeof(buf), "%s: stop sequence %d ms after SW2 (<= %d)", name, ms, limit);
    Check(ms > 0 && ms <= limit, buf);
    if (item == MeasureMode::Item::kA3eMic) {
      Check(rig.TraceIndex("x:fade_out") >= 0 &&
                rig.TraceIndex("x:fade_out") < rig.TraceIndex("duty:ramp_down"),
            "A3E MIC: x faded to 0 before the ramp down");
    }
    rig.Ms(50);
    snprintf(buf, sizeof(buf), "%s: back to idle, keyer idle, ARDF tone restored", name);
    Check(rig.tx.GetState() == TxState::kIdle && !rig.meas.IsActive() &&
              !rig.keyer.IsBusy() && rig.tone.GetAmplitude() == hc::kXGainA2a,
          buf);
  }

  printf("\n--- timeout ---\n");
  {
    Rig rig;
    rig.meas.OnSelect();  // A1A DOT
    rig.meas.OnExecute();
    rig.Ms(1000);
    snprintf(buf, sizeof(buf), "%u s left after 1s", rig.meas.SecondsRemaining());
    Check(rig.meas.SecondsRemaining() == hc::kMeasTxTimeoutS - 1, buf);
    rig.Ms(118000);
    Check(rig.meas.IsActive() && rig.tx.IsTransmitting(), "still on the air at 119s");
    rig.Ms(1100);
    Check(!rig.meas.IsActive() && rig.tx.GetState() == TxState::kIdle,
          "stopped by 120s (+ the last dit)");
    Check(rig.meas.IsTimedOut(), "TIMEOUT flagged");
    Check(rig.TraceIndex("duty:ramp_down") < rig.TraceIndex("carrier:OFF"),
          "through the normal stop sequence");
    rig.meas.ClearTimedOut();
    Check(!rig.meas.IsTimedOut(), "cleared by the next button");
  }

  printf("\n--- battery ---\n");
  {
    Rig rig;
    rig.tx.SetInhibited(true);
    rig.meas.OnExecute();
    rig.Ms(50);
    Check(!rig.meas.IsActive() && rig.tx.GetState() == TxState::kIdle &&
              !rig.Traced("carrier:ON"),
          "below kBatInhibitV: SW2 does not start");
  }
  {
    Rig rig;
    rig.meas.OnExecute();
    rig.Ms(50);
    rig.tx.SetInhibited(true);
    rig.Ms(50);
    Check(!rig.meas.IsActive() && rig.tx.GetState() == TxState::kIdle,
          "battery drops on the air: stops");
  }

  printf("\n--- fault ---\n");
  {
    Rig rig;
    rig.meas.OnExecute();
    rig.Ms(50);
    rig.tx.EnterFault("test");
    rig.Ms(5);
    Check(!rig.meas.IsActive() && rig.tx.GetState() == TxState::kFault,
          "FAULT ends the run and stays latched");
    rig.meas.OnExecute();
    rig.Ms(5);
    Check(!rig.meas.IsActive(), "no start out of FAULT");
  }

  printf("\n===== %s (%d failures) =====\n", g_fail ? "FAILED" : "ALL PASS", g_fail);
  return g_fail ? 1 : 0;
}
