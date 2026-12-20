/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "HapticWaves.h"

#include <algorithm>
#include <cmath>

namespace haptics {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kStrengthExponent = 0.8f;

// The vibrations should feel soft and strong, not harsh. So the strength comes from motion that
// builds up near the resonance over a few cycles, and every start and end is smooth.
constexpr std::array<WaveDesign, kWaveCount> kDesigns = {{
        // length, quiet, peak at, edge pitch, peak pitch, motion
        {20, 4, 0.45, 1.00, 1.00, 1.7},    // CLICK: round tap
        {28, 4, 0.45, 0.90, 1.00, 2.3},    // HEAVY_CLICK: fuller tap for long presses
        {12, 3, 0.45, 1.10, 1.10, 0.8},    // TICK: light touch
        {12, 3, 0.45, 0.90, 0.90, 0.6},    // LOW_TICK: softer and deeper tick
        {60, 5, 0.30, 0.65, 0.85, 2.2},    // THUD: deep and muffled
        {140, 6, 0.50, 0.75, 1.00, 2.8},   // SPIN: swells and fades
        {150, 6, 0.85, 0.70, 1.00, 2.8},   // QUICK_RISE
        {500, 6, 0.94, 0.70, 1.00, 2.8},   // SLOW_RISE
        {100, 6, 0.15, 0.70, 1.00, 2.2},   // QUICK_FALL
}};

}  // namespace

double smootherStep(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
}

const WaveDesign& waveDesign(Wave wave) {
    return kDesigns[static_cast<size_t>(wave)];
}

std::vector<int8_t> renderWave(Wave wave, double resonanceHz) {
    const WaveDesign& design = waveDesign(wave);
    const size_t total = static_cast<size_t>(design.durationMs) * kSamplesPerMs;
    const size_t active = static_cast<size_t>(design.durationMs - design.quietMs) * kSamplesPerMs;
    const double dt = 1.0 / kSampleRateHz;

    // The motion that should be felt.
    std::vector<double> motion(active, 0.0);
    double phase = 0.0;
    double peak = 0.0;
    for (size_t i = 0; i < active; ++i) {
        const double progress = static_cast<double>(i) / static_cast<double>(active - 1);
        const double level = progress < design.peakAt
                                     ? smootherStep(progress / design.peakAt)
                                     : smootherStep((1.0 - progress) / (1.0 - design.peakAt));
        const double pitch = design.edgePitch + (design.peakPitch - design.edgePitch) * level;
        motion[i] = level * std::sin(phase);
        peak = std::max(peak, std::fabs(motion[i]));
        phase += 2.0 * kPi * resonanceHz * pitch * dt;
    }

    // The drive that causes this motion: u = x + x' / (w * Q) + x'' / w^2
    const double w = 2.0 * kPi * resonanceHz;
    std::vector<double> drive(active, 0.0);
    double maxDrive = 0.0;
    for (size_t i = 0; i < active; ++i) {
        const double before = i > 0 ? motion[i - 1] : 0.0;
        const double after = i + 1 < active ? motion[i + 1] : 0.0;
        const double speed = (after - before) / (2.0 * dt);
        const double acceleration = (after - 2.0 * motion[i] + before) / (dt * dt);
        drive[i] = motion[i] + speed / (w * kMotorQ) + acceleration / (w * w);
        maxDrive = std::max(maxDrive, std::fabs(drive[i]));
    }

    // Scaled as a whole when it needs too much drive, so that the shape stays round.
    const double scale = std::min(127.0 * design.motion / peak, kMaxDrive / maxDrive);
    std::vector<int8_t> samples(total, 0);
    for (size_t i = 0; i < active; ++i) {
        samples[i] = static_cast<int8_t>(std::lround(drive[i] * scale));
    }
    return samples;
}

std::array<std::vector<int8_t>, kWaveCount> renderWaves(double resonanceHz) {
    std::array<std::vector<int8_t>, kWaveCount> waves;
    for (size_t i = 0; i < kWaveCount; ++i) {
        waves[i] = renderWave(static_cast<Wave>(i), resonanceHz);
    }
    return waves;
}

float strengthCurve(float strength) {
    return std::pow(std::clamp(strength, 0.0f, 1.0f), kStrengthExponent);
}

}  // namespace haptics
