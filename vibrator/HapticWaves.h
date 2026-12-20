/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace haptics {

constexpr int32_t kSampleRateHz = 6000;
constexpr int32_t kSamplesPerMs = kSampleRateHz / 1000;
// Sharpness of the motor's resonance.
constexpr double kMotorQ = 8.0;
// Strongest sample that is sent to the motor, out of 127. The rest is headroom.
constexpr double kMaxDrive = 112.0;

enum class Wave : size_t {
    CLICK,
    HEAVY_CLICK,
    TICK,
    LOW_TICK,
    THUD,
    SPIN,
    QUICK_RISE,
    SLOW_RISE,
    QUICK_FALL,
    COUNT,
};

constexpr size_t kWaveCount = static_cast<size_t>(Wave::COUNT);

// Describes how a vibration should feel. The motor drive is computed from it.
struct WaveDesign {
    // Full length, including the quiet end.
    int32_t durationMs;
    // Quiet end, so that stopping the playback never cuts the motion.
    int32_t quietMs;
    // Where the peak is, from 0 (start) to 1 (end).
    double peakAt;
    // Pitch at the edges and at the peak, relative to the resonance. Lower feels deeper.
    double edgePitch;
    double peakPitch;
    // Peak motion. 1 is the deflection from a constant full drive.
    double motion;
};

const WaveDesign& waveDesign(Wave wave);

// Goes from 0 to 1 without a jump in speed or acceleration.
double smootherStep(double x);

// Signed 8-bit samples that move the motor as designed and brake it at the end.
std::vector<int8_t> renderWave(Wave wave, double resonanceHz);
std::array<std::vector<int8_t>, kWaveCount> renderWaves(double resonanceHz);

// Share of the full motion for a requested strength, both from 0 to 1. Low strengths are raised a
// little, because the weakest motion cannot be felt.
float strengthCurve(float strength);

}  // namespace haptics
