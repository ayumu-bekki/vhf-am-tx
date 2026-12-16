#ifndef AM_TRANSMITTER_MAIN_MEASURE_MODE_H_
#define AM_TRANSMITTER_MAIN_MEASURE_MODE_H_
// ESP32 144MHz AM Transmitter
// (C)2025 bekki.jp
// D:MEASURE - the transmit states of the JARD spurious measurement (spec 12)

#include <cstdint>

#include "cw_keyer.h"
#include "hardware_config.h"
#include "modulator.h"
#include "tone_generator.h"
#include "tx_controller.h"

namespace transmitter_system {

/// One test mode for every transmit state the spurious measurement needs.
/// SW1 picks the item, SW2 starts and stops it. Always 1.5W, whatever the PWR
/// mode says (the setting and NVS are left alone). Every start and stop goes
/// through the TX controller's sequences; nothing here touches the hardware.
///
/// Kept free of the LCD and the button task so the host tests can drive it.
class MeasureMode {
 public:
  enum class Item : uint8_t {
    kCarrier = 0,  // unmodulated carrier, x = 0
    kA1aDot,       // A1A, 25 baud dots, CLK0 switched as in the CW mode
    kA2aDot,       // A2A, 25 baud dots of an 800Hz tone on a steady carrier
    kA2aTone,      // A2A, continuous 800Hz tone
    kA3eMic,       // A3E from the microphone, no PTT
    kCount,
  };

  enum class StopReason : uint8_t {
    kNone = 0,
    kButton,
    kTimeout,
    kBattery,
    kFault,
  };

  MeasureMode(TxController& tx, CwKeyer& keyer, Modulator& modulator);

  void SetToneGenerator(ToneGenerator* tone) { tone_ = tone; }

  /// Operating frequency, for the log only.
  void SetFrequencyHz(uint32_t hz) { frequency_hz_ = hz; }

  /// Mode entry: idle, the item from last time (CARRIER after power-on).
  void Enter();

  /// Mode exit. SW_MODE is refused while active, so this normally finds
  /// nothing on the air; it stops anyway and puts the ARDF tone back.
  void Leave();

  /// SW1: next item (wraps). Ignored while active.
  void OnSelect();

  /// SW2: start when idle, stop when transmitting.
  void OnExecute();

  /// Call from the UI loop: timeout, battery, fault, feeding the keyer.
  void Tick();

  /// Emission, keying, keyed source and the 1.5W stage for the current item,
  /// handed to the TX controller. Called before every start.
  void ApplyTxSettings();

  Item GetItem() const { return item_; }

  /// From the start request until the carrier is down again.
  bool IsActive() const { return active_; }

  /// The last run ended on the timeout. Cleared by the next button press.
  bool IsTimedOut() const { return timed_out_; }
  void ClearTimedOut() { timed_out_ = false; }

  /// Seconds to the timeout, rounded up; kMeasTxTimeoutS before a start.
  uint32_t SecondsRemaining() const;

  /// A1A item on the air: LCD writes have to wait for CwKeyer::IsI2cQuiet().
  bool NeedsI2cGate() const;

  static const char* ItemName(Item item);

 private:
  void Stop(StopReason reason);
  void Finish(StopReason reason);
  bool IsDotItem() const {
    return item_ == Item::kA1aDot || item_ == Item::kA2aDot;
  }
  bool UsesMeasTone() const {
    return item_ == Item::kA2aDot || item_ == Item::kA2aTone;
  }

 private:
  TxController& tx_;
  CwKeyer& keyer_;
  Modulator& modulator_;
  ToneGenerator* tone_ = nullptr;
  uint32_t frequency_hz_ = 0;

  Item item_ = Item::kCarrier;
  bool active_ = false;
  bool stopping_ = false;
  bool seen_up_ = false;    // the controller has left kIdle for this run
  bool dots_sent_ = false;
  bool timed_out_ = false;
  StopReason stop_reason_ = StopReason::kNone;
  int64_t start_ms_ = 0;
};

}  // namespace transmitter_system

#endif  // AM_TRANSMITTER_MAIN_MEASURE_MODE_H_
