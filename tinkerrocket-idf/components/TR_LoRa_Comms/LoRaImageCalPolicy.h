#pragma once

// When a hop retune needs the radio's image calibration, and when it does not.
//
// The SX126x family (the LLCC68 included) calibrates image rejection per band,
// not per frequency: CalibrateImage takes the two ends of a band and the result
// holds for every frequency between them. RadioLib's setFrequency() does not
// keep track of that. It recalibrates whenever the new frequency is 20 MHz or
// more from the last one, and for anything in 902-928 MHz it sends the chip the
// same two bytes each time. Every hop band of every region is inside 902-928
// MHz (pinned by the host test), so on the hop path that recalibration only
// cost time, on about one hop in twenty across the 26 MHz US band.
//
// The 20 MHz rule also misses a case. A spectrum scan that leaves the band
// recalibrates for where it went, and if it ends within 20 MHz of the session
// channel the restore does not calibrate back: the radio then sits in
// 902-928 MHz calibrated for somewhere else.
//
// So the driver keeps the band it knows the chip to be calibrated for:
//   * a hop into that band only sets the frequency;
//   * a hop into another band of the table calibrates first, once, and that
//     band becomes the known one;
//   * a retune through RadioLib's own setFrequency() (begin, reconfigure, a
//     scan step) keeps the known band while it stays inside it and forgets it
//     otherwise, so the next hop calibrates;
//   * a hop to a frequency outside the table is left to RadioLib's rule, as
//     before.
//
// bandOf() is RadioLib's own table (SX126x::calibrateImage(float) in the
// vendored 7.5.0, integer part of the frequency and all): the two must agree,
// or "known" would name a band RadioLib calibrated differently. Check it on a
// RadioLib update. Host-tested in tests_cpp/test_lora_image_cal_policy.cpp.
namespace lora_image_cal {

enum class Band : unsigned char { None = 0, Mhz430, Mhz470, Mhz779, Mhz863, Mhz902 };

inline Band bandOf(float freq_mhz)
{
    if (!(freq_mhz >= 1.0f && freq_mhz < 10000.0f)) return Band::None;   // NaN, negative, absurd
    const int f = (int)freq_mhz;
    if (f >= 902 && f <= 928) return Band::Mhz902;
    if (f >= 863 && f <= 870) return Band::Mhz863;
    if (f >= 779 && f <= 787) return Band::Mhz779;
    if (f >= 470 && f <= 510) return Band::Mhz470;
    if (f >= 430 && f <= 440) return Band::Mhz430;
    return Band::None;
}

// What a hop to freq_mhz does about the calibration.
enum class HopAction : unsigned char
{
    SetOnly = 0,     // the known band covers it
    CalibrateFirst,  // a band of the table, not the known one
    RadioLibRule,    // outside the table
};

inline HopAction hopAction(Band known, float freq_mhz)
{
    const Band b = bandOf(freq_mhz);
    if (b == Band::None) return HopAction::RadioLibRule;
    return (b == known) ? HopAction::SetOnly : HopAction::CalibrateFirst;
}

// The known band after a retune to freq_mhz through RadioLib's setFrequency().
// Inside the known band RadioLib either leaves the calibration alone or redoes
// it with the same bytes. Anywhere else it may or may not have recalibrated,
// for that frequency, so nothing is known.
inline Band afterRadioLibRetune(Band known, float freq_mhz)
{
    return (known != Band::None && bandOf(freq_mhz) == known) ? known : Band::None;
}

}  // namespace lora_image_cal
