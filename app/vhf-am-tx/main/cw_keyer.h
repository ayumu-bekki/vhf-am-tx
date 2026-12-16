#ifndef AM_TRANSMITTER_MAIN_CW_KEYER_H_
#define AM_TRANSMITTER_MAIN_CW_KEYER_H_
// ESP32 144MHz AM Transmitter
// (C)2025 bekki.jp
// CW keyer (spec 10.3)

#include <esp_attr.h>

#include <atomic>
#include <cstdint>

#include "hardware_config.h"
#include "morse.h"
#include "tone_generator.h"

namespace transmitter_system {

/// Keys a Morse string, driven one step per 25kHz tick.
///
/// The keyer only decides key up / key down; the tone generator turns that
/// into x, including the 5ms raised-cosine edges that keep the occupied
/// bandwidth in check (spec 10.3).
///
/// The carrier is never keyed here. A2A keys the tone and leaves the carrier
/// running, which is the whole point of the mode.
class CwKeyer {
 public:
  /// Longest string the keyer will accept. A callsign is 6 characters and the
  /// ARDF identifiers are 3, so this is generous.
  static constexpr size_t kMaxTextLength = 32;

  CwKeyer();

  void SetToneGenerator(ToneGenerator* tone) { tone_ = tone; }

  /// A1A only (spec 10.3): called from the tick whenever the keyer wants CLK0
  /// switched. The callback must not touch I2C; it only wakes a task, which
  /// then reads WantsClkOutput() and writes the synthesiser.
  using ClkRequestCallback = void (*)(void* context, bool on);
  void SetClkRequestCallback(ClkRequestCallback cb, void* context) {
    clk_cb_ = cb;
    clk_cb_context_ = context;
  }

  /// CW mode (SW1 held): key down for as long as this is set, no Morse string.
  /// With the 5ms edges of the tone generator on both sides. Only meaningful
  /// while the keyer is the modulation source. CLK0 is not switched from
  /// here: the TX controller does that for the manual key.
  void SetManualKey(bool down) {
    manual_key_.store(down, std::memory_order_release);
  }

  /// Whether CLK0 should currently be on (A1A). Always false for A2A.
  bool WantsClkOutput() const {
    return clk_wanted_.load(std::memory_order_acquire);
  }

  /// Words per minute. Takes effect on the next element.
  void SetWpm(uint8_t wpm);
  uint8_t GetWpm() const { return wpm_; }

  /// Loads a string and starts sending it. Any string in progress is dropped.
  /// Safe to call from a task while the ISR is running: the text is staged and
  /// picked up on the next tick.
  void Send(const char* text);

  /// D:MEASURE: one dit and one unit of silence, over and over, until Stop()
  /// or FinishDots(). `unit_samples` is the unit in ticks. The 5ms edges sit
  /// inside the dit (key held for unit - kEnvelopeSamples, so the flat top is
  /// unit - 10ms) and the silence after the falling edge is a full unit. No
  /// Morse table, no character or word gaps, and SetWpm() does not apply.
  /// Staged like Send(); a later Send() or SendDots() replaces it.
  void SendDots(uint32_t unit_samples);

  /// Ends a SendDots() run once the dit in progress (if any) has been sent in
  /// full. IsBusy() drops when its envelope has decayed: at most one unit.
  void FinishDots() { finish_dots_.store(true, std::memory_order_release); }

  /// A1A: true while an I2C write cannot get in the way of a CLK0 switch -
  /// inside a gap, at least kA1aLcdGuardSamples after the OFF request and as
  /// long before the next ON request. Always true for A2A.
  bool IsI2cQuiet() const { return i2c_quiet_.load(std::memory_order_acquire); }

  /// Stops at the next tick and releases the key (the envelope still decays
  /// over 5ms). Cancels a Send() that has not started yet.
  void Stop();

  /// True while there is still something to send (including trailing gaps).
  bool IsBusy() const { return busy_.load(std::memory_order_acquire); }

  /// Advances one 25kHz tick. Returns the modulation input x for this sample.
  float IRAM_ATTR Tick();

 private:
  enum class Phase : uint8_t {
    kIdle,
    kElement,      // key down for a dit or dah
    kIntraGap,     // gap between elements of one character
    kInterGap,     // gap between characters
    kWordGap,      // gap for an explicit space
    kTailGap,      // let the envelope decay after the last element
    kLead,         // A1A: CLK0 lead time before the first element
  };

  void IRAM_ATTR ResetSequence();
  void IRAM_ATTR StartNextElement();
  void IRAM_ATTR AdvanceCharacter();
  uint32_t IRAM_ATTR SamplesForUnits(uint32_t units) const;
  bool IRAM_ATTR IsA1a() const {
    return tone_->GetKeyingMode() == ToneGenerator::KeyingMode::kA1a;
  }
  void IRAM_ATTR RequestClk(bool on);
  void IRAM_ATTR UpdateClkRequests();
  bool IRAM_ATTR NextIsElement() const;
  bool IRAM_ATTR HasElementToStart() const;
  void IRAM_ATTR UpdateI2cQuiet();

 private:
  ToneGenerator* tone_;

  // Text being sent, plus the staging buffer written by the task side.
  char text_[kMaxTextLength + 1];
  char pending_text_[kMaxTextLength + 1];
  std::atomic<bool> pending_load_;
  std::atomic<bool> busy_;
  std::atomic<bool> stop_request_;
  std::atomic<bool> manual_key_;
  bool manual_active_;

  // SendDots(): staged with the text, latched on load.
  std::atomic<bool> pending_dots_{false};
  uint32_t pending_dot_unit_ = 0;
  bool dot_mode_ = false;
  uint32_t dot_key_samples_ = 0;  // key held: unit - envelope
  uint32_t dot_gap_samples_ = 0;  // key up: envelope + unit
  std::atomic<bool> finish_dots_{false};
  std::atomic<bool> i2c_quiet_{true};
  uint32_t clk_off_ticks_ = 0;  // ticks since CLK0 was last wanted, capped

  size_t char_index_;
  morse::Pattern pattern_;
  uint8_t element_index_;

  Phase phase_;
  uint32_t phase_samples_remaining_;

  uint8_t wpm_;
  uint32_t samples_per_unit_;

  // A1A CLK0 switching. clk_hold_ keeps CLK0 on from the lead request until
  // the element it was requested for has started (or the string ended).
  std::atomic<bool> clk_wanted_;
  bool clk_hold_;
  uint32_t quiet_ticks_;  // ticks since the envelope reached zero
  ClkRequestCallback clk_cb_;
  void* clk_cb_context_;
};

}  // namespace transmitter_system

#endif  // AM_TRANSMITTER_MAIN_CW_KEYER_H_
