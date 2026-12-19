#ifndef AM_TRANSMITTER_MAIN_HARDWARE_CONFIG_H_
#define AM_TRANSMITTER_MAIN_HARDWARE_CONFIG_H_
// ESP32 144MHz AM Transmitter
// (C)2025 bekki.jp
// Hardware Configuration Constants
//
// This is the single place where the constant table of spec chapter 11 lives.
// Constants marked CALIBRATE are expected to be replaced with measured values
// once the board is brought up; see the calibration procedure in spec 11.

#include <driver/gpio.h>
#include <sdkconfig.h>

#include <cstdint>

namespace transmitter_system {
namespace hardware_config {

// ============================================================================
// GPIO Pin Assignments (v0.3 board, Seeed XIAO ESP32-C6)
//
// The schematic (design document chapter 04) is the authority for these.
// Firmware refers to buttons by role, never by the silkscreen number, so
// renumbering the switches does not reach into the code.
// "Dn" in the comments is the XIAO pin name.
// ============================================================================

// PWM (modulation) output. GPIO2 is not a strapping pin on the ESP32-C6 and
// carries no boot-time function, so the external pull-down holds it at 0V
// during reset (spec 8.4 / 8.6). Never move it to GPIO16/17 (UART0, driven at
// reset) or to a strapping pin (GPIO4/5/8/9/15).
constexpr gpio_num_t kPwmPin = static_cast<gpio_num_t>(2);  // D2

// I2C bus (Si5351A + ST7032 LCD). The v0.3 board swaps the XIAO default
// (D4=SDA / D5=SCL): SDA is on D5 and SCL on D4, as on v0.2. The GPIO matrix
// routes I2C to any pin, so the swap is done here. Keep SDA off GPIO16
// (U0TXD): the ROM drives it high after every reset, which would fight a
// device still holding SDA low after a reset mid-transfer.
constexpr gpio_num_t kI2cSdaPin = static_cast<gpio_num_t>(23);  // D5
constexpr gpio_num_t kI2cSclPin = static_cast<gpio_num_t>(22);  // D4

// ADC inputs (ADC1; the ESP32-C6 has no ADC2). The channel numbers in
// adc_sampler.cc must follow these: ADC1_CHn is GPIOn.
constexpr gpio_num_t kBatteryVoltagePin = static_cast<gpio_num_t>(0);  // D0
constexpr gpio_num_t kMicrophonePin = static_cast<gpio_num_t>(1);      // D1

// Board LED (XIAO ESP32C6 user LED, lit by driving the pin low).
//   - solid while the carrier is up (TxController::IsTransmitting());
//   - otherwise blinks fast when the LCD is down, since then there is nowhere
//     else to show the problem;
//   - off otherwise.
constexpr bool kHasStatusLed = true;
constexpr gpio_num_t kStatusLedPin = static_cast<gpio_num_t>(15);  // GPIO15
constexpr bool kStatusLedActiveLow = true;
constexpr uint32_t kStatusLedBlinkMs = 50;  // toggle period -> 10 Hz

// Push buttons. Roles change per mode (spec 9.2); internal pull-ups required.
constexpr gpio_num_t kSwModePin = static_cast<gpio_num_t>(18);     // D10 (SW0)
constexpr gpio_num_t kSwFnPlusPin = static_cast<gpio_num_t>(20);   // D9 (SW1)
constexpr gpio_num_t kSwFnMinusPin = static_cast<gpio_num_t>(19);  // D8 (SW2)

// ============================================================================
// Master Timing (spec 7.1)
// ============================================================================

// Master tick. Everything on the modulation path updates at exactly this rate.
constexpr uint32_t kTickHz = 25000;
constexpr uint32_t kTickPeriodUs = 1000000 / kTickHz;  // 40us

// gptimer resolution: 1us steps
constexpr uint32_t kTickTimerResolutionHz = 1000000;

// ISR budget (spec 7.1). Measured at runtime and surfaced in the test modes.
constexpr uint32_t kIsrBudgetUs = 20;

// ============================================================================
// PWM / LEDC (spec 6.1)
// ============================================================================

// 80MHz / 250kHz = 320 -> 8 bit resolution (fractional divider 1.25).
// 9 bit does not fit: 80MHz / (250kHz * 512) = 0.625 < 1.
constexpr uint32_t kPwmHz = 250000;
constexpr uint32_t kPwmBits = 8;
constexpr uint32_t kPwmFullScale = 1u << kPwmBits;  // 256

// ---- Modulator circuit (design chapters 03/04). Everything below is derived
// from these; change R2/R6 here and nothing else. ---------------------------
constexpr float kVddPwm = 3.3f;           // PWM high level [V]
constexpr float kModR2 = 10.0e3f;         // feedback, FB -> GND (schematic R2)
constexpr float kModR6 = 22.0e3f;         // feedback, FB -> source (schematic R6, ADR-024)
constexpr float kVDrainCarrier = 3.6f;    // carrier point (1.5W)
constexpr float kVDrainHardLimit = 7.75f; // margin under the 8V rail's 7.85V

// Drain voltage = M2 output * kModGain. Change only R2/R6 above if the resistors change.
constexpr float kModGain = 1.0f + kModR6 / kModR2;  // 3.2

// Duty mapping (spec 2.2): D = kModK * (1 + x), nominal kModK = 0.34091.
constexpr float kModKNom = kVDrainCarrier / (kModGain * kVddPwm);

// CALIBRATE - measure the modulator at a fixed duty in D:DUTY and set
//   kModKCal = (duty / 256) * 3.6 / V_measured
// then rebuild. It is deliberately not stored in NVS. Anything outside +-5% of
// nominal means a wrong part or rail, not something to calibrate away.
constexpr float kModKCal = 0.3349f;  // v0.2 board, dummy load: 87 -> 3.653V (D:CARR H), (87/256)*3.6/3.653
constexpr float kModKCalMin = kModKNom * 0.95f;
constexpr float kModKCalMax = kModKNom * 1.05f;

// Duty at x = 0 (3.6V at the drain): 86 with the calibration above.
constexpr uint32_t kDutyCarrier =
    static_cast<uint32_t>(kModKCal * static_cast<float>(kPwmFullScale) + 0.5f);

// Absolute ceiling, applied in every mode including the test modes.
// floor(7.75 * 256 / (3.3 * kModGain)) = 187 -> 7.7V at the drain.
// Written out rather than derived from the calibration, so a wrong
// calibration cannot raise it. static_assert below ties it to the circuit.
// This is the last line of defence against a firmware bug. Do not change.
constexpr uint32_t kDutyHardMax = 187;

// Ceiling actually used by every path. The calibration can only lower it:
// a modulator with more gain than nominal reaches 7.75V at a smaller duty.
//   floor(7.75 / 3.6 * 256 * kModKCal) = 184 with kModKCal = 0.3349
constexpr uint32_t kDutyCalMax = static_cast<uint32_t>(
    kVDrainHardLimit / kVDrainCarrier * static_cast<float>(kPwmFullScale) *
    kModKCal);
constexpr uint32_t kDutyLimit =
    kDutyCalMax < kDutyHardMax ? kDutyCalMax : kDutyHardMax;
static_assert(kDutyLimit <= kDutyHardMax, "kDutyLimit above the absolute ceiling");

// Compile-time self-test. A mismatch here stops the build instead of putting
// too much on the drain.
static_assert(kModGain > 3.19f && kModGain < 3.21f, "MOD_GAIN must be 3.2");
static_assert(kDutyCarrier == 86, "carrier duty must be 86 for kModKCal 0.3349");
static_assert(kDutyCarrier < kDutyLimit, "carrier must sit below the ceiling");
static_assert(kDutyHardMax ==
                  static_cast<uint32_t>(kVDrainHardLimit *
                                        static_cast<float>(kPwmFullScale) /
                                        (kVddPwm * kModGain)),
              "kDutyHardMax does not match the circuit constants");
static_assert(static_cast<float>(kDutyHardMax) /
                      static_cast<float>(kPwmFullScale) * kVddPwm * kModGain <=
                  7.85f,
              "kDutyHardMax would exceed the 8V rail limit");
static_assert(kModKCal >= kModKCalMin && kModKCal <= kModKCalMax,
              "kModKCal is outside +-5% of nominal");

// ---- Output stage (spec 6.5) ------------------------------------------------
// The stage scales the whole mapping: reg = kModKCal * s * (1 + x) * 256, with
// s = kPowerScale[i] * kPowerTrim[i]. The modulation depth does not change with
// the stage. Index 0 is 1.5W (the stage kModKCal is calibrated at).
constexpr uint8_t kPowerCount = 3;
constexpr float kPowerScale[kPowerCount] = {1.000f, 0.5774f, 0.2582f};  // 1.5W / 500mW / 100mW
// CALIBRATE per stage against T:CARR S (+-0.5dB). Leave kModKCal alone.
constexpr float kPowerTrim[kPowerCount] = {1.0f, 1.0f, 1.0f};
constexpr uint8_t kPowerDefault = 0;

/// Combined factor s of a stage. Out-of-range indexes fall back to 1.5W.
constexpr float PowerFactor(uint8_t index) {
  return index < kPowerCount ? kPowerScale[index] * kPowerTrim[index]
                             : kPowerScale[0] * kPowerTrim[0];
}

/// Carrier duty register value of a stage: round(kModKCal * s * 256).
constexpr uint32_t CarrierDuty(uint8_t index) {
  return static_cast<uint32_t>(kModKCal * PowerFactor(index) *
                                   static_cast<float>(kPwmFullScale) +
                               0.5f);
}
static_assert(CarrierDuty(0) == 86 && CarrierDuty(1) == 50 &&
                  CarrierDuty(2) == 22,
              "carrier duty per stage must be 86 / 50 / 22");

// ============================================================================
// Debug test modes (spec 12)
// ============================================================================

// Set by menuconfig: AM Transmitter -> Enable the debug test modes.
#ifdef CONFIG_AM_TX_DEBUG_MODES
constexpr bool kDebugModesEnabled = true;
#else
constexpr bool kDebugModesEnabled = false;
#endif

// D:BRST: a tone burst of kBurstOnMs at the start of every kBurstPeriodMs.
constexpr int64_t kBurstPeriodMs = 60000;
constexpr int64_t kBurstOnMs = 5000;

// D:CARR "P" level: carrier duty x 1.8 (87 -> 157), clamped by kDutyLimit.
// It heats the final stage, so it switches itself off after 3 seconds.
constexpr float kCarrierPeakFactor = 1.8f;
constexpr int64_t kCarrierPeakMaxMs = 3000;

// D:MEASURE (the JARD spurious measurement mode). Always 1.5W.
// Dots: one unit on, one unit off, 25 baud (30 WPM). The 5ms edges sit inside
// the unit, so the flat top is 30ms.
constexpr uint32_t kMeasDotUnitMs = 40;
constexpr uint32_t kMeasDotUnitSamples = kMeasDotUnitMs * kTickHz / 1000;  // 1000
// A2A DOT / A2A TONE: tone and modulation depth m, corrected for the M2 loss
// at that tone (x is defined after M2, spec 2.1).
constexpr uint16_t kMeasA2aToneHz = 800;
constexpr float kMeasA2aDepth = 0.80f;
// CALIBRATE against the detector probe: m = (peak - trough) / (peak + trough).
constexpr float kMeasA2aTrim = 1.0f;
// kMeasA2aAmp / kMeasA2aPhaseInc are derived below, next to m2_gain().
// Continuous transmission cap: enough for a few TinySA max-hold sweeps.
constexpr uint32_t kMeasTxTimeoutS = 120;

// ============================================================================
// Modulation Input x (spec 2.1, 4.2, 5.1)
// ============================================================================

// A2A tone amplitude: 80% modulation / 0.877 (M2 loss at 700Hz). The same
// amplitude is used at every tone frequency.
// CALIBRATE together with the M2 component values.
constexpr float kXGainA2a = 0.912f;

// A3E asymmetric limiter (spec 4.2 / ADR-017).
// Negative side stops short of the knee voltage (0.6V); positive side uses
// the headroom left over on the 8V rail.
// CALIBRATE
constexpr float kXMinA3e = -0.85f;  // drain 0.54V
constexpr float kXMaxA3e = 1.10f;   // drain 7.56V

// Absolute clamp shared by every path
constexpr float kXAbsMin = -1.0f;
constexpr float kXAbsMax = 1.143f;  // maps to kDutyHardMax (187)

// ============================================================================
// Tone Generation (spec 5)
// ============================================================================

// The tone pitch is set in 1Hz steps between 440Hz and 2093Hz. The default
// is 698Hz (F5), where the old fixed 700Hz tone sat.
constexpr uint16_t kToneHzMin = 440;
constexpr uint16_t kToneHzMax = 2093;
constexpr uint16_t kToneHzDefault = 698;
constexpr uint32_t kSineTableBits = 8;
constexpr uint32_t kSineTableSize = 1u << kSineTableBits;  // 256

// The phase increment of the 32-bit accumulator is (f / 25000) * 2^32,
// worked out by ToneGenerator::SetNote().

// Raised-cosine envelope, spec 5.2. 5ms at 25kHz = 125 samples.
constexpr float kEnvelopeMs = 5.0f;
constexpr uint32_t kEnvelopeSamples =
    static_cast<uint32_t>(kEnvelopeMs * kTickHz / 1000.0f);  // 125

// Voice chain design values (spec 1.2 / 4.1 / 4.4): M2 and the anti-alias
// filter share 1kohm x 47nF (RC = 47us), the EQ poles sit at 10kHz, and the
// band is limited to 300Hz-3kHz. The filter coefficients derived from these
// are hard-coded in voice_dsp.cc; change them there together.
constexpr float kM2R = 1.0e3f;   // M2, per stage [ohm]
constexpr float kM2C = 47.0e-9f; // M2, per stage [F]

namespace detail {
constexpr float kPiF = 3.14159265358979323846f;
// Newton's method, so m2_gain() can run at compile time (std::sqrt cannot).
constexpr float ConstSqrt(float v) {
  float r = v > 1.0f ? v : 1.0f;
  for (int i = 0; i < 32; ++i) r = 0.5f * (r + v / r);
  return r;
}
}  // namespace detail

/// |H(f)| of M2, the two-stage RC (kM2R / kM2C) between the PWM pin and the
/// modulator: 1 / |1 - (wRC)^2 + j 3 wRC|. 0.877 at 698Hz, 0.847 at 800Hz.
constexpr float m2_gain(float hz) {
  const float wrc = 2.0f * detail::kPiF * hz * kM2R * kM2C;
  const float re = 1.0f - wrc * wrc;
  const float im = 3.0f * wrc;
  return 1.0f / detail::ConstSqrt(re * re + im * im);
}

// D:MEASURE tone amplitude A = m / |H(f)| * trim (x units). Must stay at or
// below 1.0, or the trough of the tone drives the duty below 0.
constexpr float kMeasA2aAmp =
    kMeasA2aDepth / m2_gain(kMeasA2aToneHz) * kMeasA2aTrim;  // 0.945
static_assert(kMeasA2aAmp <= 1.0f, "D:MEASURE tone amplitude above 1.0");
// Phase step of the 32-bit accumulator: (f / 25000) * 2^32.
constexpr uint32_t kMeasA2aPhaseInc = static_cast<uint32_t>(
    static_cast<uint64_t>(kMeasA2aToneHz) * 4294967296ull / kTickHz);
static_assert(kMeasA2aPhaseInc == 0x083126E9u, "800Hz phase step");

// ============================================================================
// ADC (spec 3)
// ============================================================================

// Both channels run off ADC1 in continuous (DMA) mode. 50kS/s total means
// 25kS/s each, so the microphone lines up with the master tick.
constexpr uint32_t kAdcSampleFreqHz = 50000;
constexpr uint32_t kAdcPerChannelHz = kAdcSampleFreqHz / 2;  // 25kHz

// Clip detection thresholds on the raw 12-bit code (spec 3.3)
constexpr int kAdcClipLow = 50;
constexpr int kAdcClipHigh = 4045;
constexpr int kAdcClipRunLength = 3;

// DC bias tracking (spec 3.4). Startup average then a very slow 1-pole
// follower, fc = 1Hz: a = 2*pi*1/25000.
constexpr uint32_t kAdcBiasInitSamples = 5000;  // 200ms at 25kHz
constexpr float kAdcBiasAlpha = 2.51e-4f;

// Microphone input gain, ahead of the compressor (spec 4.3), in dB. Set from
// the MIC GAIN mode and stored in NVS. 30dB (about 32x) is what brought
// ordinary speech at about 30 counts up to the compressor threshold on the
// first board.
constexpr uint8_t kMicGainDbMin = 0;
constexpr uint8_t kMicGainDbMax = 40;
constexpr uint8_t kMicGainDbDefault = 30;

// Microphone ring buffer between the DMA callback and the 25kHz ISR.
// One DMA frame (64 conversions, two channels) delivers 32 microphone samples
// in a burst, so the ring must hold several frames or most of each burst is
// dropped. 128 = 4 frames, about 5ms of latency at worst.
constexpr uint32_t kMicRingSize = 128;

// ============================================================================
// Battery Monitoring (spec 3.6)
// ============================================================================

// Divider: (100k + 18k) / 18k.
// CALIBRATE - the schematic does not carry these parts yet (spec 13-5).
// Measure the fitted resistors and match this value. Take the divider from
// downstream of the reverse-polarity protection.
constexpr float kBatDivRatio = 6.556f;

// 25kS/s raw -> 2500 sample average -> 10Hz
constexpr uint32_t kBatAvgSamples = 2500;

// Thresholds (spec 3.6)
constexpr float kBatWarnV = 11.5f;     // LCD warning, transmit still allowed
constexpr float kBatInhibitV = 10.5f;  // refuse to start, stop if running

// Set by menuconfig: AM Transmitter -> Inhibit transmission on low battery.
// Turn it off for bench work on USB power; the LCD "LOW BATT" pin goes with it.
#ifdef CONFIG_AM_TX_BATTERY_INHIBIT
constexpr bool kBatInhibitEnabled = true;
#else
constexpr bool kBatInhibitEnabled = false;
#endif

// The inhibit decision runs on a 1 second moving average of the 10Hz value.
// Judging on the instantaneous reading would cut transmission on every key
// down, because peaks draw 1.05A and the pack sags 0.3-0.5V.
constexpr uint32_t kBatInhibitAvgCount = 10;  // 10 x 100ms = 1s

// ============================================================================
// Frequency Control (spec 9.4.3)
// ============================================================================

constexpr uint32_t kFreqStepHz = 20000;

// CALIBRATE - set these to the band segment actually in use. Narrowing the
// range cuts the number of button presses; the operator is responsible for
// checking the band plan.
constexpr uint32_t kFreqMinHz = 144000000;
constexpr uint32_t kFreqMaxHz = 146000000;
constexpr uint32_t kFreqDefaultHz = 145700000;

// Write to the Si5351A this long after the button is released. Writing on
// every press would choke the I2C bus.
constexpr uint32_t kFreqWriteDelayMs = 300;

// ============================================================================
// CW / ARDF (spec 10)
// ============================================================================

// Unit length = 1200 / WPM milliseconds. ARDF typically runs 8-15 WPM.
// CALIBRATE (operator preference)
constexpr uint8_t kCwWpmDefault = 8;
constexpr uint8_t kCwWpmMin = 5;
constexpr uint8_t kCwWpmMax = 40;

constexpr uint32_t kArdfCycleS = 300;  // 5 minute cycle
constexpr uint32_t kArdfSlotS = 60;    // 1 minute slot
constexpr uint8_t kArdfIdDefault = 0;  // MOE

// MO continuous mode inserts the callsign every 10 minutes
constexpr uint32_t kMoCallIntervalS = 600;

// Callsign length (spec 9.4.4). There is no built-in default: until one is
// entered in CALL mode and saved to NVS the callsign is unset, the title
// screen leaves it blank and ARDF refuses to start (spec 10.5 requires it).
constexpr uint8_t kCallLength = 6;

// A1A (spec 10.3, CW mode only; ARDF is always A2A): CLK0 is switched on this long before the key-down edge
// starts and off this long after the key-up edge has finished. The shortest gap
// (40 WPM, one unit) is 30ms, so 1 + 5 + 10 ms always fits inside it.
constexpr uint32_t kA1aClkLeadMs = 1;
constexpr uint32_t kA1aClkTailMs = 10;
constexpr uint32_t kA1aClkLeadSamples = kA1aClkLeadMs * kTickHz / 1000;  // 25
constexpr uint32_t kA1aClkTailSamples = kA1aClkTailMs * kTickHz / 1000;  // 250
// A1A: the LCD may only be written in a gap at least this long after the CLK0
// OFF request and this long before the next ON request, so a row write (about
// 2ms per row at 100kHz) never delays a CLK0 switch on the shared I2C bus.
// With D:MEASURE's 40ms dots that leaves a 13ms window every 80ms.
constexpr uint32_t kA1aLcdGuardMs = 8;
constexpr uint32_t kA1aLcdGuardSamples = kA1aLcdGuardMs * kTickHz / 1000;  // 200

// Set by menuconfig: AM Transmitter -> Enable the VOICE / ARDF / CW mode.
// Without VOICE the MIC GAIN mode goes with it. Without ARDF the ARDF, ID and
// WPM modes are left out of the SW_MODE cycle; the callsign editor always
// stays.
#ifdef CONFIG_AM_TX_VOICE_MODE
constexpr bool kVoiceModeEnabled = true;
#else
constexpr bool kVoiceModeEnabled = false;
#endif
#ifdef CONFIG_AM_TX_ARDF_MODE
constexpr bool kArdfModeEnabled = true;
#else
constexpr bool kArdfModeEnabled = false;
#endif
#ifdef CONFIG_AM_TX_CW_MODE
constexpr bool kCwModeEnabled = true;
#else
constexpr bool kCwModeEnabled = false;
#endif

// ============================================================================
// Buttons (spec 9.7)
// ============================================================================

constexpr uint32_t kButtonPollIntervalMs = 5;
constexpr uint32_t kBtnDebounceMs = 20;

// ARDF run: starting is a short press, stopping needs FN+ held this long, so a
// stray touch cannot take the station off the air mid competition.
constexpr uint32_t kArdfStopHoldMs = 1000;

// Auto-repeat applies to FN+/FN- only. SW_MODE is always single shot, and so
// are the voice PTT and the ARDF run toggle.
constexpr uint32_t kBtnRepeatDelayMs = 600;
constexpr uint32_t kBtnRepeatSlowHz = 8;
constexpr uint32_t kBtnRepeatFastAfterMs = 2000;
constexpr uint32_t kBtnRepeatFastHz = 25;

constexpr uint32_t kButtonEventQueueSize = 16;

// ============================================================================
// Transmit Sequencing (spec 8.2 / 8.3)
// ============================================================================

// Duty ramps 0 <-> carrier over 5ms with a raised cosine.
constexpr uint32_t kTxRampMs = 5;
constexpr uint32_t kTxRampSamples = kTxRampMs * kTickHz / 1000;  // 125

// After ramping down, wait for the drain to fall before killing CLK0.
constexpr uint32_t kTxStopSettleMs = 10;

// RequestStopAfterDrain(): the longest the modulation may take to wind down
// (a dot run finishing its dit is 40ms) before the stop goes ahead anyway.
constexpr uint32_t kTxDrainMaxMs = 100;

// PLL lock wait after enabling CLK0
constexpr uint32_t kPllLockWaitMs = 10;

// ============================================================================
// Watchdog (spec 8.6)
// ============================================================================

// The Si5351A module has no OEB pin, so I2C is the only way to stop the
// carrier: a hung MCU would otherwise transmit forever. The main loop checks
// that the master tick is still advancing at this interval. The task
// watchdog timeout itself (3s) is CONFIG_ESP_TASK_WDT_TIMEOUT_S in
// sdkconfig.defaults.
constexpr uint32_t kTickWatchIntervalMs = 100;

// ============================================================================
// NVS (spec 9.6)
// ============================================================================

// Settings are written this long after the last change, and on mode switch.
// Writing on every button press would burn flash endurance for nothing.
constexpr uint32_t kNvsWriteDelayMs = 3000;

// ============================================================================
// I2C
// ============================================================================

// 100kHz: the bus may rely on weak internal pull-ups (no external ones on the
// AQM1602Y/Si5351A modules), and 400kHz edges are too slow to read reliably.
constexpr uint32_t kI2cFrequencyHz = 100000;
constexpr uint32_t kI2cBusStabilizeDelayMs = 100;

// ============================================================================
// Display (spec 9.5) - ST7032, 16 characters x 2 lines
// ============================================================================

constexpr uint8_t kLcdColumns = 16;
constexpr uint8_t kLcdLines = 2;
constexpr uint8_t kLcdContrast = 60;  // TEMP: was 40 (v0.3 bring-up test)
constexpr uint32_t kDisplayUpdateIntervalMs = 100;

// Title screen after power-on: kBootTitle on the top line, the callsign on the
// second. Start-up problems, if any, follow it one by one.
constexpr const char* kBootTitle = "AM Transmitter";
constexpr uint32_t kBootTitleMs = 2000;

// ============================================================================
// Main loop (TX sequencing, ARDF schedule, battery and tick supervision)
// ============================================================================

constexpr uint32_t kMainLoopIntervalMs = 10;

}  // namespace hardware_config
}  // namespace transmitter_system

#endif  // AM_TRANSMITTER_MAIN_HARDWARE_CONFIG_H_

// EOF
