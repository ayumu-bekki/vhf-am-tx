// ESP32 144MHz AM Transmitter
// (C)2025 bekki.jp
// D:MEASURE - the transmit states of the JARD spurious measurement (spec 12)

#include "measure_mode.h"

#include "logger.h"
#include "util.h"

namespace transmitter_system {

using util::NowMs;

namespace {

constexpr int64_t kTimeoutMs =
    static_cast<int64_t>(hardware_config::kMeasTxTimeoutS) * 1000;

[[maybe_unused]] const char* ReasonName(MeasureMode::StopReason reason) {
  switch (reason) {
    case MeasureMode::StopReason::kButton: return "button";
    case MeasureMode::StopReason::kTimeout: return "timeout";
    case MeasureMode::StopReason::kBattery: return "battery";
    case MeasureMode::StopReason::kFault: return "FAULT";
    case MeasureMode::StopReason::kNone: break;
  }
  return "-";
}

}  // namespace

MeasureMode::MeasureMode(TxController& tx, CwKeyer& keyer,
                         Modulator& modulator)
    : tx_(tx), keyer_(keyer), modulator_(modulator) {}

const char* MeasureMode::ItemName(Item item) {
  switch (item) {
    case Item::kCarrier: return "CARRIER";
    case Item::kA1aDot: return "A1A DOT";
    case Item::kA2aDot: return "A2A DOT";
    case Item::kA2aTone: return "A2A TONE";
    case Item::kA3eMic: return "A3E MIC";
    case Item::kCount: break;
  }
  return "?";
}

void MeasureMode::Enter() {
  active_ = false;
  stopping_ = false;
  timed_out_ = false;
  ApplyTxSettings();
}

void MeasureMode::Leave() {
  if (active_) {
    keyer_.Stop();
    tx_.RequestStop();
    active_ = false;
  }
  timed_out_ = false;
  if (tone_) {
    tone_->UseConfiguredTone();
  }
}

void MeasureMode::ApplyTxSettings() {
  tx_.SetPowerIndex(0);  // 1.5W; the PWR setting is not touched
  tx_.SetEmission(item_ == Item::kA1aDot ? Emission::kA1a : Emission::kA2a);
  // The continuous tone is a held key on the keyer, so it starts and ends on
  // the 5ms envelope like the dots do.
  tx_.SetManualKeying(item_ == Item::kA2aTone);
  ModulationSource source = ModulationSource::kCwKeyer;
  if (item_ == Item::kCarrier) {
    source = ModulationSource::kSilent;
  } else if (item_ == Item::kA3eMic) {
    source = ModulationSource::kVoice;
  }
  tx_.SetKeyedSource(source);
}

void MeasureMode::OnSelect() {
  if (active_) {
    return;  // the item does not change on the air
  }
  item_ = static_cast<Item>((static_cast<uint8_t>(item_) + 1) %
                            static_cast<uint8_t>(Item::kCount));
  ApplyTxSettings();
}

void MeasureMode::OnExecute() {
  if (active_) {
    if (!stopping_) {
      Stop(StopReason::kButton);
    }
    return;
  }

  if (tx_.IsInhibited()) {
    ESP_LOGW(kTag, "D:MEASURE: battery below %.1fV, not starting",
             static_cast<double>(hardware_config::kBatInhibitV));
    return;
  }
  if (tx_.GetState() != TxState::kIdle) {
    return;  // a previous stop is still running, or FAULT
  }

  if (tone_) {
    if (UsesMeasTone()) {
      tone_->SetCustomTone(hardware_config::kMeasA2aPhaseInc,
                           hardware_config::kMeasA2aAmp);
    } else {
      tone_->UseConfiguredTone();
    }
  }
  ApplyTxSettings();
  if (!tx_.RequestStart()) {
    return;
  }
  // CARRIER stays in TX_READY (x = 0); every other item writes its x once
  // keyed.
  if (item_ != Item::kCarrier) {
    tx_.SetKeyed(true);
  }

  active_ = true;
  stopping_ = false;
  seen_up_ = false;
  dots_sent_ = false;
  stop_reason_ = StopReason::kNone;
  start_ms_ = NowMs();

  [[maybe_unused]] const float s = hardware_config::PowerFactor(0);
  ESP_LOGI(kTag,
           "D:MEASURE start: %s, %u Hz, s=%.4f, carrier duty %u, A=%.4f",
           ItemName(item_), static_cast<unsigned>(frequency_hz_),
           static_cast<double>(s),
           static_cast<unsigned>(hardware_config::CarrierDuty(0)),
           static_cast<double>(UsesMeasTone() ? hardware_config::kMeasA2aAmp
                                              : 0.0f));
}

void MeasureMode::Stop(StopReason reason) {
  stopping_ = true;
  stop_reason_ = reason;
  if (reason == StopReason::kTimeout) {
    timed_out_ = true;
  }
  // The dit in progress, the tone's envelope or the voice fade finishes
  // first; then the normal stop sequence (spec 8.3).
  tx_.RequestStopAfterDrain();
}

void MeasureMode::Finish(StopReason reason) {
  keyer_.Stop();
  active_ = false;
  stopping_ = false;
  if (tone_) {
    tone_->UseConfiguredTone();
  }
  [[maybe_unused]] const IsrStats isr = modulator_.GetStats();
  ESP_LOGI(kTag,
           "D:MEASURE stop: %s, %u Hz, s=%.4f, carrier duty %u, A=%.4f, "
           "reason %s, %lld ms, ISR max %uus avg %uus",
           ItemName(item_), static_cast<unsigned>(frequency_hz_),
           static_cast<double>(modulator_.GetPowerScale()),
           static_cast<unsigned>(hardware_config::CarrierDuty(0)),
           static_cast<double>(UsesMeasTone() ? hardware_config::kMeasA2aAmp
                                              : 0.0f),
           ReasonName(reason), static_cast<long long>(NowMs() - start_ms_),
           static_cast<unsigned>(isr.max_us),
           static_cast<unsigned>(isr.avg_us));
}

void MeasureMode::Tick() {
  if (!active_) {
    return;
  }

  const TxState state = tx_.GetState();
  if (state == TxState::kFault) {
    Finish(StopReason::kFault);
    return;
  }
  if (state != TxState::kIdle) {
    seen_up_ = true;
  }

  if (IsDotItem() && !dots_sent_ && state == TxState::kTxKeyed) {
    keyer_.SendDots(hardware_config::kMeasDotUnitSamples);
    dots_sent_ = true;
  }

  if (!stopping_) {
    if (tx_.IsInhibited()) {
      // The controller has already begun its own stop.
      stopping_ = true;
      stop_reason_ = StopReason::kBattery;
    } else if ((NowMs() - start_ms_) >= kTimeoutMs) {
      Stop(StopReason::kTimeout);
    }
  }

  if (state == TxState::kIdle && (seen_up_ || stopping_)) {
    Finish(stop_reason_);
  }
}

uint32_t MeasureMode::SecondsRemaining() const {
  if (!active_) {
    return hardware_config::kMeasTxTimeoutS;
  }
  const int64_t left = kTimeoutMs - (NowMs() - start_ms_);
  return left > 0 ? static_cast<uint32_t>((left + 999) / 1000) : 0;
}

bool MeasureMode::NeedsI2cGate() const {
  return active_ && item_ == Item::kA1aDot && tx_.IsTransmitting();
}

}  // namespace transmitter_system

// EOF
