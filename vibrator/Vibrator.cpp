/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "Vibrator.h"

#include <android-base/properties.h>
#include <fcntl.h>
#include <log/log.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "aac_vibra_function.h"
#include "ics_haptic_function.h"

namespace aidl {
namespace android {
namespace hardware {
namespace vibrator {

namespace {

constexpr uint32_t kRichtapJndEffectClick = 12296;
constexpr uint32_t kRichtapJndEffectTick = 12297;
constexpr int32_t kRichtapStrengthMax = 100;

constexpr int32_t kDoubleClickGapMs = 70;
constexpr int32_t kDoubleClickDurationMs = 88;

constexpr float kSfdcF0Min = 50.0f;
constexpr float kSfdcF0Max = 500.0f;
constexpr float kDefaultResonantFreqHz = 170.0f;

constexpr int32_t kHeV1Version = 1;
constexpr int32_t kHeV1TypeTransient = 0x1001;
constexpr int32_t kHeV1Intensity = 100;
constexpr int32_t kHeV1Frequency = 65;

constexpr int32_t kComposeDelayMaxMs = 1000;
constexpr int32_t kComposeSizeMax = 512;
constexpr size_t kLowTickCoalesceMin = 8;

// Perceptual gain curve and minimum gain floor to overcome LRA stiction.
constexpr uint8_t kGainMin = 0x38;
constexpr uint8_t kGainMax = 0xFF;
constexpr float kGainGamma = 1.15f;

// Continuous on() windows shorter than this play as a crisp click.
constexpr int32_t kOnTransientMaxMs = 100;
// Faintest click, as a share of the requested amplitude, so the shortest can still be felt.
constexpr float kOnTransientMinScale = 0.25f;
constexpr int32_t kEnvelopeMinMs = 55;
constexpr int32_t kEnvelopeRampMs = 15;
constexpr int32_t kOnAmplitudeWaitMs = 5;
constexpr int32_t kRtpContinuousChunkMs = 30;
constexpr int32_t kRtpContinuousLeadMs = 600;
constexpr int32_t kRtpContinuousTailQuietMs = 4;
constexpr double kRtpContinuousPeak = 76.0;  // Safe fallback ceiling if AAC looper is unavailable

// RichTap mmap ring-buffer protocol (drivers/misc/haptic/richtap_drv.h)
constexpr const char* kDefaultRichtapDev = "/dev/aac_richtap";
constexpr uint8_t kRichtapIoctlGroup = 0x52;
constexpr unsigned int kRichtapSettingGain = _IO(kRichtapIoctlGroup, 0x05);
constexpr unsigned int kRichtapStreamMode = _IO(kRichtapIoctlGroup, 0x0A);
constexpr unsigned int kRichtapGetF0 = _IO(kRichtapIoctlGroup, 0x11);
constexpr unsigned int kRichtapStopMode = _IO(kRichtapIoctlGroup, 0x12);
constexpr uint8_t kMmapBufDataValid = 0x55;
constexpr uint8_t kMmapBufDataFinished = 0xAA;
constexpr uint8_t kMmapBufDataInvalid = 0xFF;
constexpr size_t kRichtapMmapBufSize = 1000;
constexpr size_t kRichtapMmapBufSum = 16;
constexpr size_t kRichtapMmapPageOrder = 2;
constexpr int32_t kRtpSlotTimeoutMs = 500;

// ICSense RT6010 hardware stream rate is 6 kHz (~35.3 samples/cycle at 170 Hz).
constexpr int32_t kRtpSampleRateHz = 6000;
constexpr int32_t kRtpSamplesPerMs = kRtpSampleRateHz / 1000;
constexpr int32_t kRtpMaxInlineGapMs = 200;
constexpr int32_t kRtpDrainMarginMs = 2;
constexpr float kRtpScaleExponent = 0.72f;
constexpr float kRtpSilentScaleThreshold = 0.015f;
constexpr float kRtpQuietAccentRatio = 0.5f;
constexpr float kRtpQuietAccentRiseBoost = 1.7f;
constexpr float kRtpQuietAccentFallBoost = 2.8f;
constexpr double kLraNominalQ = 8.0;

// RT6010 kernel RICHTAP_SETTING_GAIN clamps at 0x80 (1.0x full hardware gain).
constexpr uint8_t kRtpHardwareGain = 0x80;

// Primitive durations in ms
constexpr int32_t kPrimClickDurationMs = 12;
constexpr int32_t kPrimLightTickDurationMs = 9;
constexpr int32_t kPrimLowTickDurationMs = 12;
constexpr int32_t kPrimThudDurationMs = 35;
constexpr int32_t kPrimQuickRiseDurationMs = 60;
constexpr int32_t kPrimSlowRiseDurationMs = 120;
constexpr int32_t kPrimQuickFallDurationMs = 40;
constexpr int32_t kPrimSpinDurationMs = 130;

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kPi = 3.14159265358979323846;

int32_t levelToStrength(float level) {
    level = std::clamp(level, 0.0f, 1.0f);
    if (level <= 0.0f) return 0;
    if (level <= 0.38f) return 45;
    if (level <= 0.72f) return 78;
    return kRichtapStrengthMax;
}

int32_t effectStrengthToStrength(EffectStrength es) {
    switch (es) {
        case EffectStrength::LIGHT:
            return 50;
        case EffectStrength::MEDIUM:
            return 80;
        case EffectStrength::STRONG:
        default:
            return kRichtapStrengthMax;
    }
}

float effectStrengthToScale(EffectStrength es __unused) {
    // Keep hardware gain at unity so AAC prebaked tables scale via strength.
    return 1.0f;
}

float strengthToRtpScale(EffectStrength es) {
    switch (es) {
        case EffectStrength::LIGHT:
            return 0.50f;
        case EffectStrength::MEDIUM:
            return 0.80f;
        case EffectStrength::STRONG:
        default:
            return 1.00f;
    }
}

// Apps such as Gboard set their strength through the length, which a click does not have.
float onDurationToScale(int32_t durationMs) {
    const float length =
            std::clamp(static_cast<float>(durationMs) / kOnTransientMaxMs, 0.0f, 1.0f);
    return kOnTransientMinScale + (1.0f - kOnTransientMinScale) * std::sqrt(length);
}

uint8_t levelToGain(float level) {
    level = std::clamp(level, 0.0f, 1.0f);
    if (level <= 0.0f) {
        return 0;
    }
    const float scaled = kGainMin + (kGainMax - kGainMin) * std::pow(level, kGainGamma);
    return static_cast<uint8_t>(std::clamp<long>(std::lround(scaled), 1, kGainMax));
}

bool fallbackPrimitiveToEffect(CompositePrimitive p, uint32_t* id, int32_t* durationMs) {
    switch (p) {
        case CompositePrimitive::CLICK:
        case CompositePrimitive::THUD:
            *id = kRichtapJndEffectClick;
            *durationMs = 18;
            return true;
        case CompositePrimitive::LIGHT_TICK:
        case CompositePrimitive::LOW_TICK:
            *id = kRichtapJndEffectTick;
            *durationMs = 12;
            return true;
        default:
            return false;
    }
}

bool getPrimitiveDurationInternal(CompositePrimitive p, int32_t* durationMs) {
    switch (p) {
        case CompositePrimitive::NOOP:
            *durationMs = 0;
            return true;
        case CompositePrimitive::CLICK:
            *durationMs = kPrimClickDurationMs;
            return true;
        case CompositePrimitive::THUD:
            *durationMs = kPrimThudDurationMs;
            return true;
        case CompositePrimitive::SPIN:
            *durationMs = kPrimSpinDurationMs;
            return true;
        case CompositePrimitive::QUICK_RISE:
            *durationMs = kPrimQuickRiseDurationMs;
            return true;
        case CompositePrimitive::SLOW_RISE:
            *durationMs = kPrimSlowRiseDurationMs;
            return true;
        case CompositePrimitive::QUICK_FALL:
            *durationMs = kPrimQuickFallDurationMs;
            return true;
        case CompositePrimitive::LIGHT_TICK:
            *durationMs = kPrimLightTickDurationMs;
            return true;
        case CompositePrimitive::LOW_TICK:
            *durationMs = kPrimLowTickDurationMs;
            return true;
        default:
            return false;
    }
}

int8_t clampPcmSample(double v) {
    const int rounded = static_cast<int>(std::lround(v));
    return static_cast<int8_t>(std::clamp(rounded, -127, 127));
}

// Active-braked drive via inverse 2nd-order LRA model:
//   u(t) = x(t) + x'(t) / (w0 * Q) + x''(t) / w0^2
std::vector<int8_t> inverseLraDrive(const std::vector<double>& targetX, int32_t totalMs,
                                    double f0Hz, double peakAmp) {
    const size_t totalSamples = static_cast<size_t>(totalMs) * kRtpSamplesPerMs;
    const size_t activeSamples = std::min(totalSamples, targetX.size());
    std::vector<int8_t> out(totalSamples, 0);
    if (activeSamples == 0) {
        return out;
    }

    const double dt = 1.0 / static_cast<double>(kRtpSampleRateHz);
    const double w0 = kTwoPi * f0Hz;
    const double invW0Q = 1.0 / (w0 * kLraNominalQ);
    const double invW0Sq = 1.0 / (w0 * w0);

    std::vector<double> drive(activeSamples, 0.0);
    double maxAbs = 0.0;
    for (size_t i = 0; i < activeSamples; ++i) {
        const double xm = (i > 0) ? targetX[i - 1] : 0.0;
        const double x0 = targetX[i];
        const double xp = (i + 1 < activeSamples) ? targetX[i + 1] : 0.0;
        const double dx = (xp - xm) / (2.0 * dt);
        const double ddx = (xp - 2.0 * x0 + xm) / (dt * dt);
        drive[i] = x0 + dx * invW0Q + ddx * invW0Sq;
        maxAbs = std::max(maxAbs, std::fabs(drive[i]));
    }

    if (maxAbs < 1e-12) {
        return out;
    }
    const double scale = peakAmp / maxAbs;
    for (size_t i = 0; i < activeSamples; ++i) {
        out[i] = clampPcmSample(drive[i] * scale);
    }
    return out;
}

std::vector<int8_t> synthCrispPulse(int32_t totalMs, double activeMs, double freqStartHz,
                                    double freqEndHz, double f0Hz, double peakAmp, bool useCos,
                                    double asym) {
    const size_t totalSamples = static_cast<size_t>(totalMs) * kRtpSamplesPerMs;
    const size_t activeSamples = std::min(
            totalSamples, static_cast<size_t>(std::lround(activeMs * kRtpSamplesPerMs)));
    if (activeSamples < 2) {
        return std::vector<int8_t>(totalSamples, 0);
    }

    std::vector<double> targetX(activeSamples, 0.0);
    double phase = 0.0;
    const double dt = 1.0 / static_cast<double>(kRtpSampleRateHz);
    const double denom = static_cast<double>(activeSamples - 1);

    for (size_t i = 0; i < activeSamples; ++i) {
        const double u = static_cast<double>(i) / denom;
        const double freq = freqStartHz + (freqEndHz - freqStartHz) * u;
        phase += kTwoPi * freq * dt;
        const double uEnv = (asym > 0.0) ? std::pow(u, 1.0 - asym) : u;
        const double s = std::sin(kPi * uEnv);
        const double env = s * s;
        targetX[i] = env * (useCos ? std::cos(phase) : std::sin(phase));
    }
    return inverseLraDrive(targetX, totalMs, f0Hz, peakAmp);
}

std::vector<int8_t> synthChirp(int32_t totalMs, double activeMs, double freqStartHz,
                               double freqEndHz, double ampStart, double ampEnd, double fadeInMs,
                               double fadeOutMs, double f0Hz, double peakAmp) {
    const size_t totalSamples = static_cast<size_t>(totalMs) * kRtpSamplesPerMs;
    const size_t activeSamples = std::min(
            totalSamples, static_cast<size_t>(std::lround(activeMs * kRtpSamplesPerMs)));
    if (activeSamples < 2) {
        return std::vector<int8_t>(totalSamples, 0);
    }

    std::vector<double> targetX(activeSamples, 0.0);
    double phase = 0.0;
    const double dt = 1.0 / static_cast<double>(kRtpSampleRateHz);
    const double activeSec = activeMs / 1000.0;
    const double fadeInSec = fadeInMs / 1000.0;
    const double fadeOutSec = fadeOutMs / 1000.0;
    const double denom = static_cast<double>(activeSamples - 1);

    for (size_t i = 0; i < activeSamples; ++i) {
        const double t = static_cast<double>(i) * dt;
        const double u = static_cast<double>(i) / denom;
        const double freq = freqStartHz + (freqEndHz - freqStartHz) * u;
        phase += kTwoPi * freq * dt;

        const double amp = ampStart + (ampEnd - ampStart) * (u * (0.4 + 0.6 * u));
        double edge = 1.0;
        if (fadeInSec > 0.0 && t < fadeInSec) {
            const double s = std::sin(0.5 * kPi * (t / fadeInSec));
            edge *= s * s;
        }
        if (fadeOutSec > 0.0 && t > activeSec - fadeOutSec) {
            const double s = std::sin(0.5 * kPi * ((activeSec - t) / fadeOutSec));
            edge *= s * s;
        }
        targetX[i] = amp * edge * std::sin(phase);
    }
    return inverseLraDrive(targetX, totalMs, f0Hz, peakAmp);
}

std::vector<int8_t> synthSpin(int32_t totalMs, double f0Hz) {
    const size_t totalSamples = static_cast<size_t>(totalMs) * kRtpSamplesPerMs;
    const size_t activeSamples =
            (totalMs > 5) ? static_cast<size_t>(totalMs - 5) * kRtpSamplesPerMs : totalSamples;
    if (activeSamples < 2) {
        return std::vector<int8_t>(totalSamples, 0);
    }

    std::vector<double> targetX(activeSamples, 0.0);
    double phase = 0.0;
    const double dt = 1.0 / static_cast<double>(kRtpSampleRateHz);
    const double denom = static_cast<double>(activeSamples - 1);

    for (size_t i = 0; i < activeSamples; ++i) {
        const double u = static_cast<double>(i) / denom;
        const double arch = std::max(0.0, std::sin(kPi * u));
        const double freq = f0Hz * (0.65 + 0.37 * arch);
        phase += kTwoPi * freq * dt;

        const double centerDist = (u - 0.5) / 0.14;
        const double accent = 0.75 + 0.25 * std::exp(-(centerDist * centerDist));
        const double env = std::pow(arch, 1.8) * accent;
        targetX[i] = env * std::sin(phase);
    }
    return inverseLraDrive(targetX, totalMs, f0Hz, 65.0);
}

}  // namespace

static void sfdcF0Callback(float f0) {
    ALOGD("sfdc f0 update: %.1f", f0);
}

Vibrator::Vibrator() {
    uint32_t deviceType = 0;

    std::string devicePath = ::android::base::GetProperty("vendor.vibrator.device", "");
    if (!devicePath.empty()) {
        setenv("RICHTAP_DEVICE_PATH", devicePath.c_str(), 1);
        mRichtapDevPath = devicePath;
    } else {
        ALOGW("No vibrator device set, falling back to %s", kDefaultRichtapDev);
        mRichtapDevPath = kDefaultRichtapDev;
    }

    int32_t ret = aac_vibra_init(&deviceType);
    if (ret) {
        ALOGE("AAC init failed: %d", ret);
    } else {
        mAacReady = true;
        aac_vibra_looper_start();
    }

    bool f0Seeded = false;
    if (sfdc_initialize(sfdcF0Callback) < 0) {
        ALOGW("sfdc init failed, running without f0 tracking");
    } else {
        mSfdcReady = true;
        float f0 = sfdc_get_continuous_f0();
        if (f0 < kSfdcF0Min || f0 > kSfdcF0Max) {
            f0 = sfdc_get_manufactory_f0();
        }
        if (f0 >= kSfdcF0Min && f0 <= kSfdcF0Max) {
            mResonantFreqHz = f0;
            f0Seeded = true;
            if (mAacReady) {
                aac_vibra_setting_f0(0, f0);
            }
            ALOGI("seeded manufactory f0: %.1f", f0);
        }
    }

    bool rtpReady = false;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        rtpReady = ensureRtpReadyLocked();
        if (!f0Seeded && rtpReady && mRtpFd >= 0) {
            int32_t rawF0 = 0;
            if (ioctl(mRtpFd, kRichtapGetF0, &rawF0) == 0) {
                const float parsed = static_cast<float>(rawF0) / 10.0f;
                if (parsed >= kSfdcF0Min && parsed <= kSfdcF0Max) {
                    mResonantFreqHz = parsed;
                    f0Seeded = true;
                    if (mAacReady) {
                        aac_vibra_setting_f0(0, parsed);
                    }
                    ALOGI("seeded ioctl f0: %.1f", parsed);
                }
            }
        }
    }

    if (!f0Seeded) {
        for (const char* path : {"/sys/class/leds/vibrator_nt/f0",
                                 "/sys/class/leds/vibrator_nt/lk_f0"}) {
            const int fd = open(path, O_RDONLY | O_CLOEXEC);
            if (fd < 0) {
                continue;
            }
            char buf[32] = {};
            const ssize_t n = read(fd, buf, sizeof(buf) - 1);
            close(fd);
            if (n > 0) {
                const float parsed = std::strtof(buf, nullptr) / 10.0f;
                if (parsed >= kSfdcF0Min && parsed <= kSfdcF0Max) {
                    mResonantFreqHz = parsed;
                    if (mAacReady) {
                        aac_vibra_setting_f0(0, parsed);
                    }
                    ALOGI("seeded sysfs f0 %.1f from %s", parsed, path);
                    break;
                }
            }
        }
    }

    initPrimitiveWaves();

    ALOGI("AAC init done: type=%u f0=%.1f rtp=%d", deviceType, mResonantFreqHz, rtpReady);
    mWorker = std::thread(&Vibrator::workerLoop, this);
}

Vibrator::~Vibrator() {
    {
        std::lock_guard<std::mutex> lock(mMutex);
        mStopping = true;
        ++mGeneration;
        mHasJob = false;
        mJobActive = false;
        stopRtpLocked();
        stopAacLocked();
    }
    mCv.notify_all();
    if (mWorker.joinable()) {
        mWorker.join();
    }

    std::lock_guard<std::mutex> lock(mMutex);
    if (mRtpMap != nullptr) {
        munmap(mRtpMap, mRtpMapSize);
        mRtpMap = nullptr;
        mRtpMapSize = 0;
    }
    if (mRtpFd >= 0) {
        close(mRtpFd);
        mRtpFd = -1;
    }
}

void Vibrator::initPrimitiveWaves() {
    const double f0 = static_cast<double>(mResonantFreqHz);
    auto setWave = [this](CompositePrimitive p, std::vector<int8_t>&& wave) {
        mPrimitiveWaves[static_cast<size_t>(p)] = std::move(wave);
    };

    setWave(CompositePrimitive::CLICK,
            synthCrispPulse(kPrimClickDurationMs, 8.5, f0 * 1.20, f0 * 1.02, f0, 127.0, true, 0.0));
    setWave(CompositePrimitive::LIGHT_TICK,
            synthCrispPulse(kPrimLightTickDurationMs, 7.5, f0 * 1.32, f0 * 1.15, f0, 84.0, false,
                            0.0));
    setWave(CompositePrimitive::LOW_TICK,
            synthCrispPulse(kPrimLowTickDurationMs, 6.5, f0 * 1.00, f0 * 0.88, f0, 64.0, false,
                            0.0));
    setWave(CompositePrimitive::THUD,
            synthCrispPulse(kPrimThudDurationMs, 31.0, f0 * 0.85, f0 * 0.52, f0, 127.0, false,
                            0.35));
    setWave(CompositePrimitive::QUICK_RISE,
            synthChirp(kPrimQuickRiseDurationMs, 56.0, f0 * 0.60, f0 * 1.05, 0.12, 1.00, 4.0, 6.0,
                       f0, 122.0));
    setWave(CompositePrimitive::SLOW_RISE,
            synthChirp(kPrimSlowRiseDurationMs, 115.0, f0 * 0.50, f0 * 1.05, 0.08, 1.00, 6.0, 8.0,
                       f0, 122.0));
    setWave(CompositePrimitive::QUICK_FALL,
            synthChirp(kPrimQuickFallDurationMs, 36.0, f0 * 1.05, f0 * 0.55, 1.00, 0.12, 3.0, 4.0,
                       f0, 122.0));
    setWave(CompositePrimitive::SPIN, synthSpin(kPrimSpinDurationMs, f0));
}

const std::vector<int8_t>* Vibrator::getPrimitiveWave(CompositePrimitive primitive) const {
    const int32_t idx = static_cast<int32_t>(primitive);
    if (idx < 0 || static_cast<size_t>(idx) >= mPrimitiveWaves.size()) {
        return nullptr;
    }
    const auto& wave = mPrimitiveWaves[static_cast<size_t>(idx)];
    return wave.empty() ? nullptr : &wave;
}

bool Vibrator::ensureRtpReadyLocked() {
    if (mRtpFd >= 0 && mRtpMap != nullptr) {
        return true;
    }
    if (mRtpInitAttempted) {
        return false;
    }

    int fd = open(mRichtapDevPath.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        if (errno != ENOENT) {
            mRtpInitAttempted = true;
            ALOGW("open %s failed (%s), falling back to prebaked mode",
                  mRichtapDevPath.c_str(), strerror(errno));
        }
        return false;
    }

    const size_t mapSize = static_cast<size_t>(getpagesize()) << kRichtapMmapPageOrder;
    if (mapSize < sizeof(RichtapMmapBuf) * kRichtapMmapBufSum) {
        ALOGE("unexpected RTP mmap size %zu", mapSize);
        close(fd);
        mRtpInitAttempted = true;
        return false;
    }

    void* ptr = mmap(nullptr, mapSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (ptr == MAP_FAILED) {
        ALOGW("mmap %s failed (%s), falling back to prebaked mode",
              mRichtapDevPath.c_str(), strerror(errno));
        close(fd);
        mRtpInitAttempted = true;
        return false;
    }

    mRtpFd = fd;
    mRtpMap = reinterpret_cast<RichtapMmapBuf*>(ptr);
    mRtpMapSize = mapSize;
    mRtpInitAttempted = true;
    return true;
}

void Vibrator::stopRtpLocked() {
    if (mRtpActive && mRtpFd >= 0) {
        if (ioctl(mRtpFd, kRichtapStopMode, 0) < 0) {
            ALOGE("RICHTAP_STOP_MODE failed: %s", strerror(errno));
        }
    }
    mRtpActive = false;
}

void Vibrator::stopAacLocked() {
    if (mAacReady && mAacActive) {
        aac_vibra_looper_stopPerformHe();
    }
    mAacActive = false;
}

void Vibrator::updateF0(bool continuous) const {
    if (!mSfdcReady || !mAacReady) {
        return;
    }

    float f0 = 0.0f;
    if (continuous) {
        f0 = sfdc_get_continuous_f0();
        if (f0 < kSfdcF0Min || f0 > kSfdcF0Max) {
            f0 = sfdc_get_manufactory_f0();
        }
    } else {
        static const int32_t he[5] = {kHeV1Version, kHeV1TypeTransient, 0, kHeV1Intensity,
                                      kHeV1Frequency};
        if (sfdc_calibrate(he, 5) >= 0) {
            f0 = sfdc_get_transient_fc();
        } else {
            f0 = sfdc_get_continuous_f0();
        }
    }

    if (f0 >= kSfdcF0Min && f0 <= kSfdcF0Max) {
        aac_vibra_setting_f0(0, f0);
    }
}

void Vibrator::setGainLocked(uint8_t gain) {
    if (mAacReady) {
        aac_vibra_dynamic_scale(gain);
        aac_vibra_setAmplitude(gain);
    } else if (mRtpFd >= 0) {
        const unsigned long capped = std::min<uint8_t>(gain, 0x80);
        ioctl(mRtpFd, kRichtapSettingGain, capped);
    }
}

void Vibrator::playPrebakedLocked(uint32_t id, int32_t strength, float gainLevel) {
    if (!mAacReady) {
        return;
    }
    stopRtpLocked();
    setGainLocked(levelToGain(gainLevel));
    aac_vibra_looper_prebaked_effect(id, strength);
    mAacActive = true;
}

bool Vibrator::playOnWindowLocked(int32_t timeoutMs, float amplitude) {
    if (!mAacReady) {
        return false;
    }
    stopRtpLocked();
    if (timeoutMs <= kEnvelopeMinMs) {
        updateF0(false);
        playPrebakedLocked(kRichtapJndEffectClick, levelToStrength(amplitude), amplitude);
        return true;
    }

    updateF0(true);
    setGainLocked(levelToGain(amplitude));
    const int32_t envelope[4][3] = {
            {0, 0, 0},
            {kEnvelopeRampMs, 100, 0},
            {timeoutMs - kEnvelopeRampMs, 100, 0},
            {timeoutMs, 0, 0},
    };
    const int32_t ret = aac_vibra_looper_envelope(&envelope[0][0], 12, true);
    if (ret < 0) {
        ALOGE("AAC on envelope failed: %d", ret);
        return false;
    }
    mAacActive = true;
    return true;
}

bool Vibrator::waitUntilCancelledLocked(std::unique_lock<std::mutex>& lock, uint64_t gen,
                                        std::chrono::steady_clock::time_point deadline) {
    ::android::base::ScopedLockAssertion lockAssertion(mMutex);
    return mCv.wait_until(lock, deadline, [this, gen]() {
        ::android::base::ScopedLockAssertion predLock(mMutex);
        return mStopping || mGeneration != gen;
    });
}

bool Vibrator::isTransientTapBurst(const std::vector<RtpEvent>& events) {
    float maxTransientScale = 0.0f;
    for (const auto& ev : events) {
        if (ev.primitive == CompositePrimitive::CLICK ||
            ev.primitive == CompositePrimitive::LIGHT_TICK ||
            ev.primitive == CompositePrimitive::LOW_TICK) {
            maxTransientScale = std::max(maxTransientScale, ev.scale);
        }
    }
    if (maxTransientScale <= 0.0f) {
        return false;
    }

    bool seenTransient = false;
    for (size_t i = 0; i < events.size(); ++i) {
        const auto p = events[i].primitive;
        if (p == CompositePrimitive::QUICK_RISE || p == CompositePrimitive::QUICK_FALL) {
            if (seenTransient && i + 1 == events.size() && events[i].delayMs == 0 &&
                events[i].scale <= maxTransientScale * kRtpQuietAccentRatio) {
                continue;
            }
            return false;
        }
        if (p != CompositePrimitive::CLICK && p != CompositePrimitive::LIGHT_TICK &&
            p != CompositePrimitive::LOW_TICK) {
            return false;
        }
        seenTransient = true;
        if (p == CompositePrimitive::LOW_TICK && i + 1 < events.size() &&
            events[i + 1].primitive == CompositePrimitive::LOW_TICK &&
            events[i + 1].delayMs == 0) {
            return false;
        }
    }
    return seenTransient;
}

bool Vibrator::streamRtpBurstLocked(std::unique_lock<std::mutex>& lock, uint64_t gen,
                                    const std::vector<RtpEvent>& events, int32_t totalDurationMs,
                                    std::chrono::steady_clock::time_point burstStart) {
    ::android::base::ScopedLockAssertion lockAssertion(mMutex);

    auto waitUntilBurstEnd = [&](int32_t marginMs) -> bool {
        ::android::base::ScopedLockAssertion waitLock(mMutex);
        return waitUntilCancelledLocked(
                lock, gen, burstStart + std::chrono::milliseconds(totalDurationMs + marginMs));
    };

    if (events.empty() || totalDurationMs <= 0) {
        return false;
    }
    if (mRtpFd < 0 || mRtpMap == nullptr) {
        return waitUntilBurstEnd(0);
    }

    stopAacLocked();
    const bool transientTap = isTransientTapBurst(events);
    if (ioctl(mRtpFd, kRichtapSettingGain, static_cast<unsigned long>(kRtpHardwareGain)) < 0) {
        ALOGW("RICHTAP_SETTING_GAIN failed: %s", strerror(errno));
    }

    if (ioctl(mRtpFd, kRichtapStreamMode, 0) < 0) {
        ALOGE("RICHTAP_STREAM_MODE failed: %s", strerror(errno));
        stopRtpLocked();
        return waitUntilBurstEnd(0);
    }
    mRtpActive = true;

    enum class SlotWaitResult {
        READY,
        CANCELLED,
        TIMEOUT,
    };

    size_t slotIdx = 0;
    size_t slotPos = 0;
    uint8_t staging[kRichtapMmapBufSize];

    auto waitSlotFree = [&]() -> SlotWaitResult {
        ::android::base::ScopedLockAssertion waitLock(mMutex);
        RichtapMmapBuf* slot = &mRtpMap[slotIdx];
        const auto slotDeadline =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(kRtpSlotTimeoutMs);
        while (__atomic_load_n(&slot->status, __ATOMIC_ACQUIRE) != kMmapBufDataInvalid) {
            if (mCv.wait_for(lock, std::chrono::milliseconds(4), [this, gen]() {
                    ::android::base::ScopedLockAssertion predLock(mMutex);
                    return mStopping || mGeneration != gen;
                })) {
                return SlotWaitResult::CANCELLED;
            }
            if (mStopping || mGeneration != gen) {
                return SlotWaitResult::CANCELLED;
            }
            if (std::chrono::steady_clock::now() >= slotDeadline) {
                ALOGE("timed out waiting for RTP ring slot %zu", slotIdx);
                return SlotWaitResult::TIMEOUT;
            }
        }
        return SlotWaitResult::READY;
    };

    auto flushStaging = [&]() -> SlotWaitResult {
        ::android::base::ScopedLockAssertion flushLock(mMutex);
        if (slotPos == 0) {
            return SlotWaitResult::READY;
        }
        const SlotWaitResult res = waitSlotFree();
        if (res != SlotWaitResult::READY) {
            return res;
        }
        RichtapMmapBuf* slot = &mRtpMap[slotIdx];
        std::memcpy(slot->data, staging, slotPos);
        slot->length = static_cast<int16_t>(slotPos);
        __atomic_store_n(&slot->status, kMmapBufDataValid, __ATOMIC_RELEASE);
        slotIdx = (slotIdx + 1) % kRichtapMmapBufSum;
        slotPos = 0;
        return SlotWaitResult::READY;
    };

    auto pushZeros = [&](size_t count) -> SlotWaitResult {
        while (count > 0) {
            const size_t chunk = std::min(count, kRichtapMmapBufSize - slotPos);
            std::memset(staging + slotPos, 0, chunk);
            slotPos += chunk;
            count -= chunk;
            if (slotPos == kRichtapMmapBufSize) {
                const SlotWaitResult res = flushStaging();
                if (res != SlotWaitResult::READY) {
                    return res;
                }
            }
        }
        return SlotWaitResult::READY;
    };

    auto pushScaledWave = [&](const std::vector<int8_t>& wave, float scale) -> SlotWaitResult {
        const float clamped = std::clamp(scale, 0.0f, 1.0f);
        const float effScale =
                transientTap ? clamped : std::pow(clamped, kRtpScaleExponent);
        size_t offset = 0;
        while (offset < wave.size()) {
            const size_t chunk = std::min(wave.size() - offset, kRichtapMmapBufSize - slotPos);
            for (size_t k = 0; k < chunk; ++k) {
                const int val = static_cast<int>(std::lround(wave[offset + k] * effScale));
                staging[slotPos + k] = static_cast<uint8_t>(
                        static_cast<int8_t>(std::clamp(val, -127, 127)));
            }
            slotPos += chunk;
            offset += chunk;
            if (slotPos == kRichtapMmapBufSize) {
                const SlotWaitResult res = flushStaging();
                if (res != SlotWaitResult::READY) {
                    return res;
                }
            }
        }
        return SlotWaitResult::READY;
    };

    auto pushContinuousLowTickRun = [&](size_t startIdx, size_t runLen) -> SlotWaitResult {
        const size_t segSamples = static_cast<size_t>(kPrimLowTickDurationMs) * kRtpSamplesPerMs;
        const size_t totalSamples = runLen * segSamples;
        const size_t fadeSamples =
                std::min<size_t>(6 * static_cast<size_t>(kRtpSamplesPerMs), totalSamples / 3);
        const double f0 = static_cast<double>(mResonantFreqHz);
        const double freqRatio = 0.76;
        const double freq = f0 * freqRatio;
        const double dt = 1.0 / static_cast<double>(kRtpSampleRateHz);
        const double w0 = kTwoPi * f0;
        const double invW0Q = 1.0 / (w0 * kLraNominalQ);
        const double invW0Sq = 1.0 / (w0 * w0);
        const double invGain = std::max(
                0.2, std::hypot(1.0 - freqRatio * freqRatio, freqRatio / kLraNominalQ));
        const double scaleFactor = 95.0 / invGain;

        auto xAt = [&](size_t idx) -> double {
            const size_t seg = idx / segSamples;
            const double rem =
                    static_cast<double>(idx % segSamples) / static_cast<double>(segSamples);
            const double s0 = static_cast<double>(events[startIdx + seg].scale);
            const double s1 = (seg + 1 < runLen)
                                      ? static_cast<double>(events[startIdx + seg + 1].scale)
                                      : s0;
            const double t = static_cast<double>(idx) * dt;
            const double amp = std::clamp(s0 + (s1 - s0) * rem, 0.0, 1.0);
            double edge = 1.0;
            if (fadeSamples > 0) {
                if (idx < fadeSamples) {
                    const double s = std::sin(0.5 * kPi * static_cast<double>(idx) /
                                              static_cast<double>(fadeSamples));
                    edge *= s * s;
                }
                if (idx >= totalSamples - fadeSamples) {
                    const double s =
                            std::sin(0.5 * kPi * static_cast<double>(totalSamples - 1 - idx) /
                                     static_cast<double>(fadeSamples));
                    edge *= s * s;
                }
            }
            return amp * edge * std::sin(kTwoPi * freq * t);
        };

        double xm = 0.0;
        double x0 = xAt(0);
        for (size_t idx = 0; idx < totalSamples; ++idx) {
            const double xp = (idx + 1 < totalSamples) ? xAt(idx + 1) : 0.0;
            const double dx = (xp - xm) / (2.0 * dt);
            const double ddx = (xp - 2.0 * x0 + xm) / (dt * dt);
            const double drv = (x0 + dx * invW0Q + ddx * invW0Sq) * scaleFactor;
            staging[slotPos++] = static_cast<uint8_t>(clampPcmSample(drv));
            xm = x0;
            x0 = xp;
            if (slotPos == kRichtapMmapBufSize) {
                const SlotWaitResult res = flushStaging();
                if (res != SlotWaitResult::READY) {
                    return res;
                }
            }
        }
        return SlotWaitResult::READY;
    };

    SlotWaitResult status = SlotWaitResult::READY;
    for (size_t i = 0; i < events.size();) {
        const auto& ev = events[i];
        if (ev.delayMs > 0) {
            status = pushZeros(static_cast<size_t>(ev.delayMs) * kRtpSamplesPerMs);
            if (status != SlotWaitResult::READY) {
                break;
            }
        }
        if (ev.primitive == CompositePrimitive::LOW_TICK && ev.scale > 0.0f) {
            size_t j = i + 1;
            bool sameScale = true;
            while (j < events.size() && events[j].primitive == CompositePrimitive::LOW_TICK &&
                   events[j].delayMs == 0 && events[j].scale > 0.0f) {
                if (std::fabs(events[j].scale - ev.scale) > 1e-4f) {
                    sameScale = false;
                }
                ++j;
            }
            const size_t runLen = j - i;
            if (runLen >= 2 && !sameScale) {
                status = pushContinuousLowTickRun(i, runLen);
                if (status != SlotWaitResult::READY) {
                    break;
                }
                i = j;
                continue;
            }
            if (runLen >= 2 && sameScale) {
                const auto* tickWave = getPrimitiveWave(CompositePrimitive::LIGHT_TICK);
                if (tickWave != nullptr) {
                    const size_t tickSamples = tickWave->size();
                    const size_t totalRunSamples =
                            runLen * static_cast<size_t>(kPrimLowTickDurationMs) * kRtpSamplesPerMs;
                    const size_t strideSamples =
                            (runLen < kLowTickCoalesceMin)
                                    ? totalRunSamples
                                    : static_cast<size_t>(4 * kPrimLowTickDurationMs) *
                                              kRtpSamplesPerMs;

                    size_t emitted = 0;
                    if (i > 0 && ev.delayMs == 0 && totalRunSamples > strideSamples) {
                        const size_t leadGap = std::min(
                                totalRunSamples,
                                static_cast<size_t>(3 * kPrimLowTickDurationMs) * kRtpSamplesPerMs);
                        status = pushZeros(leadGap);
                        if (status != SlotWaitResult::READY) {
                            break;
                        }
                        emitted += leadGap;
                    }

                    const float microTickScale = std::min(1.0f, ev.scale * 1.35f);
                    while (emitted + tickSamples <= totalRunSamples) {
                        status = pushScaledWave(*tickWave, microTickScale);
                        if (status != SlotWaitResult::READY) {
                            break;
                        }
                        emitted += tickSamples;

                        const size_t remaining = totalRunSamples - emitted;
                        const size_t stepPad =
                                (strideSamples > tickSamples) ? (strideSamples - tickSamples) : 0;
                        const bool isLastTick = (remaining < stepPad + tickSamples);
                        if (isLastTick) {
                            const size_t tailPad =
                                    (j < events.size())
                                            ? remaining
                                            : std::min(remaining,
                                                       static_cast<size_t>(2 * kRtpSamplesPerMs));
                            if (tailPad > 0) {
                                status = pushZeros(tailPad);
                            }
                            emitted = totalRunSamples;
                            break;
                        }
                        status = pushZeros(stepPad);
                        if (status != SlotWaitResult::READY) {
                            break;
                        }
                        emitted += stepPad;
                    }
                    if (status != SlotWaitResult::READY) {
                        break;
                    }
                }
                i = j;
                continue;
            }
        }
        const auto* wave = getPrimitiveWave(ev.primitive);
        if (wave == nullptr || ev.scale <= 0.0f) {
            int32_t durMs = 0;
            if (getPrimitiveDurationInternal(ev.primitive, &durMs) && durMs > 0) {
                status = pushZeros(static_cast<size_t>(durMs) * kRtpSamplesPerMs);
                if (status != SlotWaitResult::READY) {
                    break;
                }
            }
            ++i;
            continue;
        }
        float eventScale = ev.scale;
        if (transientTap &&
            (ev.primitive == CompositePrimitive::QUICK_RISE ||
             ev.primitive == CompositePrimitive::QUICK_FALL)) {
            const float accentBoost = (ev.primitive == CompositePrimitive::QUICK_RISE)
                                              ? kRtpQuietAccentRiseBoost
                                              : kRtpQuietAccentFallBoost;
            eventScale = std::min(1.0f, eventScale * accentBoost);
        }
        status = pushScaledWave(*wave, eventScale);
        if (status != SlotWaitResult::READY) {
            break;
        }
        ++i;
    }

    if (status == SlotWaitResult::READY) {
        status = flushStaging();
    }
    if (status == SlotWaitResult::READY) {
        status = waitSlotFree();
        if (status == SlotWaitResult::READY) {
            RichtapMmapBuf* endSlot = &mRtpMap[slotIdx];
            endSlot->length = 0;
            __atomic_store_n(&endSlot->status, kMmapBufDataFinished, __ATOMIC_RELEASE);
        }
    }

    if (status == SlotWaitResult::CANCELLED) {
        return true;
    }
    if (status == SlotWaitResult::TIMEOUT) {
        stopRtpLocked();
        return waitUntilBurstEnd(0);
    }

    const bool cancelled = waitUntilBurstEnd(kRtpDrainMarginMs);
    if (!cancelled && !mStopping && mGeneration == gen) {
        stopRtpLocked();
    }
    return cancelled;
}

bool Vibrator::streamRtpContinuousLocked(std::unique_lock<std::mutex>& lock, uint64_t gen,
                                         int32_t durationMs,
                                         std::chrono::steady_clock::time_point startTime) {
    ::android::base::ScopedLockAssertion lockAssertion(mMutex);

    if (durationMs <= 0 || mRtpFd < 0 || mRtpMap == nullptr) {
        return false;
    }

    stopAacLocked();
    if (ioctl(mRtpFd, kRichtapSettingGain, static_cast<unsigned long>(kRtpHardwareGain)) < 0) {
        ALOGW("RICHTAP_SETTING_GAIN failed: %s", strerror(errno));
    }
    if (ioctl(mRtpFd, kRichtapStreamMode, 0) < 0) {
        ALOGE("RICHTAP_STREAM_MODE failed: %s", strerror(errno));
        stopRtpLocked();
        return false;
    }
    mRtpActive = true;

    enum class SlotWaitResult {
        READY,
        CANCELLED,
        TIMEOUT,
    };

    size_t slotIdx = 0;
    size_t slotPos = 0;
    uint8_t staging[kRichtapMmapBufSize];

    auto waitSlotFree = [&]() -> SlotWaitResult {
        ::android::base::ScopedLockAssertion waitLock(mMutex);
        RichtapMmapBuf* slot = &mRtpMap[slotIdx];
        const auto slotDeadline =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(kRtpSlotTimeoutMs);
        while (__atomic_load_n(&slot->status, __ATOMIC_ACQUIRE) != kMmapBufDataInvalid) {
            if (mCv.wait_for(lock, std::chrono::milliseconds(4), [this, gen]() {
                    ::android::base::ScopedLockAssertion predLock(mMutex);
                    return mStopping || mGeneration != gen;
                })) {
                return SlotWaitResult::CANCELLED;
            }
            if (mStopping || mGeneration != gen) {
                return SlotWaitResult::CANCELLED;
            }
            if (std::chrono::steady_clock::now() >= slotDeadline) {
                ALOGE("timed out waiting for continuous RTP ring slot %zu", slotIdx);
                return SlotWaitResult::TIMEOUT;
            }
        }
        return SlotWaitResult::READY;
    };

    auto flushStaging = [&]() -> SlotWaitResult {
        ::android::base::ScopedLockAssertion flushLock(mMutex);
        if (slotPos == 0) {
            return SlotWaitResult::READY;
        }
        const SlotWaitResult res = waitSlotFree();
        if (res != SlotWaitResult::READY) {
            return res;
        }
        RichtapMmapBuf* slot = &mRtpMap[slotIdx];
        std::memcpy(slot->data, staging, slotPos);
        slot->length = static_cast<int16_t>(slotPos);
        __atomic_store_n(&slot->status, kMmapBufDataValid, __ATOMIC_RELEASE);
        slotIdx = (slotIdx + 1) % kRichtapMmapBufSum;
        slotPos = 0;
        return SlotWaitResult::READY;
    };

    const size_t totalSamples = static_cast<size_t>(durationMs) * kRtpSamplesPerMs;
    const size_t quietSamples =
            std::min<size_t>(kRtpContinuousTailQuietMs * kRtpSamplesPerMs, totalSamples / 6);
    const size_t activeSamples = totalSamples - quietSamples;
    const size_t chunkSamples = static_cast<size_t>(kRtpContinuousChunkMs) * kRtpSamplesPerMs;
    const size_t fadeInSamples = std::min<size_t>(24 * kRtpSamplesPerMs, activeSamples / 4);
    const size_t brakeSamples = std::min<size_t>(22 * kRtpSamplesPerMs, activeSamples / 3);
    const double f0 = static_cast<double>(mResonantFreqHz);
    const double dt = 1.0 / static_cast<double>(kRtpSampleRateHz);
    const double w0 = kTwoPi * f0;

    auto quintic = [](double u) -> double {
        u = std::clamp(u, 0.0, 1.0);
        return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
    };

    double prevScale = std::pow(std::clamp(mCurrentAmplitude, 0.0f, 1.0f), kRtpScaleExponent);
    SlotWaitResult status = SlotWaitResult::READY;

    for (size_t base = 0; base < totalSamples;) {
        // Prefill at least ~600 ms (> 3 mmap slots) so kernel FIFO startup never starves slot 1.
        const size_t leadSamples =
                std::max<size_t>(static_cast<size_t>(kRtpContinuousLeadMs) * kRtpSamplesPerMs,
                                 2 * kRichtapMmapBufSize + kRtpSamplesPerMs);
        while (base >= leadSamples) {
            const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - startTime);
            const size_t playedSamples =
                    (elapsedMs.count() > 0)
                            ? static_cast<size_t>(elapsedMs.count()) * kRtpSamplesPerMs
                            : 0;
            if (base < playedSamples + leadSamples) {
                break;
            }
            if (mCv.wait_for(lock, std::chrono::milliseconds(25), [this, gen]() {
                    ::android::base::ScopedLockAssertion predLock(mMutex);
                    return mStopping || mGeneration != gen;
                })) {
                status = SlotWaitResult::CANCELLED;
                break;
            }
            if (mStopping || mGeneration != gen) {
                status = SlotWaitResult::CANCELLED;
                break;
            }
        }
        if (status != SlotWaitResult::READY) {
            break;
        }

        const size_t len = std::min(chunkSamples, totalSamples - base);
        const double targetScale =
                std::pow(std::clamp(mCurrentAmplitude, 0.0f, 1.0f), kRtpScaleExponent);

        for (size_t k = 0; k < len; ++k) {
            const size_t idx = base + k;
            double drv = 0.0;
            if (idx < activeSamples) {
                const double t = static_cast<double>(idx) * dt;
                const double s = std::sin(w0 * t);
                const double frac = static_cast<double>(k) / static_cast<double>(len);
                const double amp = prevScale + (targetScale - prevScale) * frac;

                if (fadeInSamples > 0 && idx < fadeInSamples) {
                    const double env = quintic(static_cast<double>(idx) /
                                               static_cast<double>(fadeInSamples));
                    drv = kRtpContinuousPeak * amp * env * s;
                } else if (brakeSamples > 0 && idx >= activeSamples - brakeSamples) {
                    const double u = static_cast<double>(activeSamples - 1 - idx) /
                                     static_cast<double>(brakeSamples);
                    if (u > 0.45) {
                        const double env = quintic((u - 0.45) / 0.55);
                        drv = kRtpContinuousPeak * amp * env * s;
                    } else {
                        const double bs = std::sin(kPi * (u / 0.45));
                        drv = -0.35 * kRtpContinuousPeak * amp * (bs * bs) * s;
                    }
                } else {
                    drv = kRtpContinuousPeak * amp * s;
                }
            }

            staging[slotPos++] = static_cast<uint8_t>(clampPcmSample(drv));
            if (slotPos == kRichtapMmapBufSize) {
                status = flushStaging();
                if (status != SlotWaitResult::READY) {
                    break;
                }
            }
        }
        if (status != SlotWaitResult::READY) {
            break;
        }
        prevScale = targetScale;
        base += len;
    }

    if (status == SlotWaitResult::READY) {
        status = flushStaging();
    }
    if (status == SlotWaitResult::READY) {
        status = waitSlotFree();
        if (status == SlotWaitResult::READY) {
            RichtapMmapBuf* endSlot = &mRtpMap[slotIdx];
            endSlot->length = 0;
            __atomic_store_n(&endSlot->status, kMmapBufDataFinished, __ATOMIC_RELEASE);
        }
    }

    if (status == SlotWaitResult::CANCELLED) {
        return true;
    }
    const auto endDeadline = startTime + std::chrono::milliseconds(durationMs + kRtpDrainMarginMs);
    const bool cancelled = waitUntilCancelledLocked(lock, gen, endDeadline);
    if (!cancelled && !mStopping && mGeneration == gen) {
        stopRtpLocked();
    }
    return cancelled;
}

void Vibrator::notifyCallback(const std::shared_ptr<IVibratorCallback>& callback) {
    if (!callback) {
        return;
    }
    if (!callback->onComplete().isOk()) {
        ALOGE("failed to call onComplete");
    }
}

void Vibrator::workerLoop() {
    while (true) {
        std::shared_ptr<IVibratorCallback> callback;
        {
            std::unique_lock<std::mutex> lock(mMutex);
            ::android::base::ScopedLockAssertion lockAssertion(mMutex);
            mCv.wait(lock, [this]() {
                ::android::base::ScopedLockAssertion predLock(mMutex);
                return mStopping || mHasJob;
            });
            if (mStopping) {
                return;
            }

            Job job = std::move(mPendingJob);
            mHasJob = false;

            auto deadline = job.startTime;
            bool cancelled = false;

            for (size_t stepIdx = 0; stepIdx < job.steps.size(); ++stepIdx) {
                const auto& step = job.steps[stepIdx];
                if (step.delayMs > 0) {
                    deadline += std::chrono::milliseconds(step.delayMs);
                    if (waitUntilCancelledLocked(lock, job.generation, deadline)) {
                        cancelled = true;
                        break;
                    }
                }

                if (mStopping || mGeneration != job.generation) {
                    cancelled = true;
                    break;
                }

                switch (step.type) {
                    case StepType::WAIT: {
                        if (step.durationMs > 0) {
                            deadline += std::chrono::milliseconds(step.durationMs);
                            cancelled = waitUntilCancelledLocked(lock, job.generation, deadline);
                        }
                        break;
                    }
                    case StepType::PREBAKED: {
                        updateF0(false);
                        playPrebakedLocked(step.prebakedId, step.prebakedStrength, step.gainScale);
                        if (step.durationMs > 0) {
                            deadline += std::chrono::milliseconds(step.durationMs);
                            cancelled = waitUntilCancelledLocked(lock, job.generation, deadline);
                        }
                        break;
                    }
                    case StepType::ON_WINDOW: {
                        // Wait briefly for setAmplitude(), waking early if it arrives.
                        const auto ampDeadline =
                                std::chrono::steady_clock::now() +
                                std::chrono::milliseconds(kOnAmplitudeWaitMs);
                        const bool interrupted = mCv.wait_until(lock, ampDeadline, [this, &job]() {
                            ::android::base::ScopedLockAssertion predLock(mMutex);
                            return mStopping || mGeneration != job.generation || mPendingOnMs == 0;
                        });
                        (void)interrupted;
                        if (mStopping || mGeneration != job.generation) {
                            cancelled = true;
                            break;
                        }
                        mPendingOnMs = 0;
                        if (step.durationMs <= kOnTransientMaxMs && ensureRtpReadyLocked()) {
                            const float scale = std::clamp(mCurrentAmplitude, 0.0f, 1.0f) *
                                                onDurationToScale(step.durationMs);
                            cancelled = streamRtpBurstLocked(
                                    lock, job.generation,
                                    {{0, CompositePrimitive::CLICK, scale}},
                                    kPrimClickDurationMs, std::chrono::steady_clock::now());
                        } else if (playOnWindowLocked(step.durationMs, mCurrentAmplitude)) {
                            deadline = std::chrono::steady_clock::now() +
                                       std::chrono::milliseconds(step.durationMs);
                            cancelled = waitUntilCancelledLocked(lock, job.generation, deadline);
                        } else if (ensureRtpReadyLocked()) {
                            cancelled = streamRtpContinuousLocked(
                                    lock, job.generation, step.durationMs, job.startTime);
                        } else {
                            deadline = std::chrono::steady_clock::now() +
                                       std::chrono::milliseconds(step.durationMs);
                            cancelled = waitUntilCancelledLocked(lock, job.generation, deadline);
                        }
                        break;
                    }
                    case StepType::RTP_BURST: {
                        const auto burstStart = deadline;
                        cancelled = streamRtpBurstLocked(lock, job.generation, step.rtpEvents,
                                                         step.durationMs, burstStart);
                        deadline = burstStart + std::chrono::milliseconds(step.durationMs);
                        break;
                    }
                }

                if (cancelled) {
                    break;
                }
            }

            if (!cancelled && !mStopping && mGeneration == job.generation) {
                mJobActive = false;
                mAacActive = false;
                mIsOnMode = false;
                callback = std::move(mActiveCallback);
            }
        }
        notifyCallback(callback);
    }
}

ndk::ScopedAStatus Vibrator::getCapabilities(int32_t* _aidl_return) {
    *_aidl_return = IVibrator::CAP_ON_CALLBACK | IVibrator::CAP_PERFORM_CALLBACK |
                    IVibrator::CAP_AMPLITUDE_CONTROL | IVibrator::CAP_COMPOSE_EFFECTS |
                    IVibrator::CAP_GET_RESONANT_FREQUENCY;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::off() {
    std::shared_ptr<IVibratorCallback> callback;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        ++mGeneration;
        mHasJob = false;
        mJobActive = false;
        mIsOnMode = false;
        mPendingOnMs = 0;
        mCurrentAmplitude = 1.0f;
        callback = std::move(mActiveCallback);
        stopRtpLocked();
        stopAacLocked();
    }
    mCv.notify_all();
    notifyCallback(callback);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::on(int32_t timeoutMs,
                                const std::shared_ptr<IVibratorCallback>& callback) {
    if (timeoutMs <= 0) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    std::shared_ptr<IVibratorCallback> prevCallback;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        ++mGeneration;
        prevCallback = std::move(mActiveCallback);
        mActiveCallback = callback;
        mIsOnMode = true;
        mPendingOnMs = timeoutMs;

        JobStep step;
        step.type = StepType::ON_WINDOW;
        step.durationMs = timeoutMs;

        Job job;
        job.generation = mGeneration;
        job.startTime = std::chrono::steady_clock::now();
        job.steps = {step};
        mPendingJob = std::move(job);
        mHasJob = true;
        mJobActive = true;
    }
    mCv.notify_all();
    notifyCallback(prevCallback);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::perform(Effect effect, EffectStrength es,
                                     const std::shared_ptr<IVibratorCallback>& callback,
                                     int32_t* _aidl_return) {
    *_aidl_return = 0;
    if (es != EffectStrength::LIGHT && es != EffectStrength::MEDIUM &&
        es != EffectStrength::STRONG) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    uint32_t fallbackId = 0;
    float fallbackWeight = 1.0f;
    switch (effect) {
        case Effect::TICK:
            fallbackId = kRichtapJndEffectTick;
            fallbackWeight = 0.68f;
            break;
        case Effect::TEXTURE_TICK:
            fallbackId = kRichtapJndEffectTick;
            fallbackWeight = 0.52f;
            break;
        case Effect::CLICK:
        case Effect::DOUBLE_CLICK:
            fallbackId = kRichtapJndEffectClick;
            fallbackWeight = 1.0f;
            break;
        case Effect::POP:
            fallbackId = kRichtapJndEffectClick;
            fallbackWeight = 0.76f;
            break;
        case Effect::THUD:
            fallbackId = kRichtapJndEffectClick;
            fallbackWeight = 0.95f;
            break;
        case Effect::HEAVY_CLICK:
            fallbackId = kRichtapJndEffectClick;
            fallbackWeight = 1.0f;
            break;
        default:
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

    int32_t resultDurationMs = 18;
    std::shared_ptr<IVibratorCallback> prevCallback;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        ++mGeneration;
        prevCallback = std::move(mActiveCallback);
        mActiveCallback = callback;
        mIsOnMode = false;
        mPendingOnMs = 0;

        const bool useRtp = ensureRtpReadyLocked();
        bool rtpHandled = false;
        std::vector<JobStep> steps;

        if (useRtp) {
            const float rtpScale = strengthToRtpScale(es);
            JobStep burst;
            burst.type = StepType::RTP_BURST;
            switch (effect) {
                case Effect::CLICK:
                    burst.durationMs = kPrimClickDurationMs;
                    burst.rtpEvents.push_back({0, CompositePrimitive::CLICK, rtpScale});
                    rtpHandled = true;
                    break;
                case Effect::DOUBLE_CLICK:
                    burst.durationMs = kPrimClickDurationMs * 2 + kDoubleClickGapMs;
                    burst.rtpEvents.push_back({0, CompositePrimitive::CLICK, rtpScale});
                    burst.rtpEvents.push_back(
                            {kDoubleClickGapMs, CompositePrimitive::CLICK, rtpScale});
                    rtpHandled = true;
                    break;
                case Effect::TICK:
                    burst.durationMs = kPrimLightTickDurationMs;
                    burst.rtpEvents.push_back({0, CompositePrimitive::LIGHT_TICK, rtpScale});
                    rtpHandled = true;
                    break;
                case Effect::TEXTURE_TICK:
                    burst.durationMs = kPrimLightTickDurationMs;
                    burst.rtpEvents.push_back(
                            {0, CompositePrimitive::LIGHT_TICK, rtpScale * 0.85f});
                    rtpHandled = true;
                    break;
                case Effect::THUD:
                    burst.durationMs = kPrimThudDurationMs;
                    burst.rtpEvents.push_back({0, CompositePrimitive::THUD, rtpScale});
                    rtpHandled = true;
                    break;
                default:
                    break;
            }

            if (rtpHandled) {
                resultDurationMs = burst.durationMs;
                stopAacLocked();
                steps.push_back(std::move(burst));
            }
        }

        if (!rtpHandled) {
            const int32_t tierStrength = effectStrengthToStrength(es);
            const float strengthScale = effectStrengthToScale(es);
            const float gainLevel = fallbackWeight * strengthScale;

            updateF0(false);
            playPrebakedLocked(fallbackId, tierStrength, gainLevel);

            if (effect == Effect::DOUBLE_CLICK) {
                resultDurationMs = kDoubleClickDurationMs;
                JobStep secondClick;
                secondClick.type = StepType::PREBAKED;
                secondClick.delayMs = kDoubleClickGapMs;
                secondClick.durationMs = kDoubleClickDurationMs - kDoubleClickGapMs;
                secondClick.prebakedId = fallbackId;
                secondClick.prebakedStrength = tierStrength;
                secondClick.gainScale = strengthScale;
                steps.push_back(std::move(secondClick));
            } else {
                resultDurationMs = 18;
                JobStep waitStep;
                waitStep.type = StepType::WAIT;
                waitStep.durationMs = resultDurationMs;
                steps.push_back(std::move(waitStep));
            }
        }

        Job job;
        job.generation = mGeneration;
        job.startTime = std::chrono::steady_clock::now();
        job.steps = std::move(steps);
        mPendingJob = std::move(job);
        mHasJob = true;
        mJobActive = true;
    }

    *_aidl_return = resultDurationMs;
    mCv.notify_all();
    notifyCallback(prevCallback);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedEffects(std::vector<Effect>* _aidl_return) {
    *_aidl_return = {Effect::CLICK, Effect::DOUBLE_CLICK, Effect::TICK,        Effect::THUD,
                     Effect::POP,   Effect::HEAVY_CLICK,  Effect::TEXTURE_TICK};
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setAmplitude(float amplitude) {
    if (!(amplitude > 0.0f && amplitude <= 1.0f)) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    bool wakeWorker = false;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        mCurrentAmplitude = amplitude;
        if (mIsOnMode) {
            if (mPendingOnMs > 0) {
                mPendingOnMs = 0;
                wakeWorker = true;
            } else if (!mRtpActive) {
                setGainLocked(levelToGain(amplitude));
            }
        }
    }
    if (wakeWorker) {
        mCv.notify_all();
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setExternalControl(bool enabled __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getCompositionDelayMax(int32_t* maxDelayMs) {
    *maxDelayMs = kComposeDelayMaxMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getCompositionSizeMax(int32_t* maxSize) {
    *maxSize = kComposeSizeMax;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedPrimitives(std::vector<CompositePrimitive>* supported) {
    *supported = {
            CompositePrimitive::NOOP,       CompositePrimitive::CLICK,
            CompositePrimitive::THUD,       CompositePrimitive::SPIN,
            CompositePrimitive::QUICK_RISE, CompositePrimitive::SLOW_RISE,
            CompositePrimitive::QUICK_FALL, CompositePrimitive::LIGHT_TICK,
            CompositePrimitive::LOW_TICK,
    };
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getPrimitiveDuration(CompositePrimitive primitive,
                                                  int32_t* durationMs) {
    if (!getPrimitiveDurationInternal(primitive, durationMs)) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }
    return ndk::ScopedAStatus::ok();
}

std::vector<Vibrator::JobStep> Vibrator::buildRtpComposeSteps(
        const std::vector<CompositeEffect>& composite) {
    std::vector<JobStep> steps;
    int32_t pendingSilentMs = 0;
    JobStep curBurst;
    curBurst.type = StepType::RTP_BURST;
    bool inBurst = false;

    auto flushBurst = [&]() {
        if (inBurst) {
            steps.push_back(std::move(curBurst));
            curBurst = JobStep{};
            curBurst.type = StepType::RTP_BURST;
            inBurst = false;
        }
    };

    for (const auto& e : composite) {
        int32_t durMs = 0;
        getPrimitiveDurationInternal(e.primitive, &durMs);

        const bool isSilent = (e.primitive == CompositePrimitive::NOOP ||
                               e.scale <= kRtpSilentScaleThreshold);
        if (isSilent) {
            pendingSilentMs += e.delayMs + durMs;
            continue;
        }

        const int32_t gapMs = pendingSilentMs + e.delayMs;
        pendingSilentMs = 0;

        if (inBurst && gapMs <= kRtpMaxInlineGapMs) {
            curBurst.rtpEvents.push_back({gapMs, e.primitive, e.scale});
            curBurst.durationMs += gapMs + durMs;
        } else {
            flushBurst();
            curBurst.delayMs = gapMs;
            curBurst.durationMs = durMs;
            curBurst.rtpEvents.push_back({0, e.primitive, e.scale});
            inBurst = true;
        }
    }
    flushBurst();

    if (pendingSilentMs > 0) {
        JobStep tailWait;
        tailWait.type = StepType::WAIT;
        tailWait.durationMs = pendingSilentMs;
        steps.push_back(std::move(tailWait));
    }
    return steps;
}

std::vector<Vibrator::JobStep> Vibrator::buildFallbackComposeSteps(
        const std::vector<CompositeEffect>& composite) {
    std::vector<JobStep> steps;
    steps.reserve(composite.size());
    for (const auto& e : composite) {
        uint32_t id = 0;
        int32_t ms = 0;
        JobStep step;
        step.delayMs = e.delayMs;
        if (fallbackPrimitiveToEffect(e.primitive, &id, &ms) && e.scale > 0.0f) {
            step.type = StepType::PREBAKED;
            step.durationMs = ms;
            step.prebakedId = id;
            step.prebakedStrength = levelToStrength(e.scale);
            step.gainScale = e.scale;
        } else {
            int32_t durMs = 0;
            getPrimitiveDurationInternal(e.primitive, &durMs);
            step.type = StepType::WAIT;
            step.durationMs = durMs;
        }
        steps.push_back(std::move(step));
    }
    return steps;
}

ndk::ScopedAStatus Vibrator::compose(const std::vector<CompositeEffect>& composite,
                                     const std::shared_ptr<IVibratorCallback>& callback) {
    if (composite.empty() || composite.size() > static_cast<size_t>(kComposeSizeMax)) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    for (const auto& e : composite) {
        int32_t durMs = 0;
        if (e.delayMs < 0 || e.delayMs > kComposeDelayMaxMs || !(e.scale >= 0.0f && e.scale <= 1.0f)) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
        }
        if (!getPrimitiveDurationInternal(e.primitive, &durMs)) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
        }
    }

    std::shared_ptr<IVibratorCallback> prevCallback;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        const bool useRtp = ensureRtpReadyLocked();
        std::vector<JobStep> steps =
                useRtp ? buildRtpComposeSteps(composite) : buildFallbackComposeSteps(composite);

        ++mGeneration;
        prevCallback = std::move(mActiveCallback);
        mActiveCallback = callback;
        mIsOnMode = false;
        mPendingOnMs = 0;

        const bool immediateRtp =
                !steps.empty() && steps[0].delayMs == 0 && steps[0].type == StepType::RTP_BURST;
        if (mRtpActive) {
            if (!immediateRtp) {
                stopRtpLocked();
            }
        } else {
            stopAacLocked();
        }

        Job job;
        job.generation = mGeneration;
        job.startTime = std::chrono::steady_clock::now();
        job.steps = std::move(steps);
        mPendingJob = std::move(job);
        mHasJob = true;
        mJobActive = true;
    }
    mCv.notify_all();
    notifyCallback(prevCallback);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedAlwaysOnEffects(
        std::vector<Effect>* _aidl_return __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::alwaysOnEnable(int32_t id __unused, Effect effect __unused,
                                            EffectStrength strength __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::alwaysOnDisable(int32_t id __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getResonantFrequency(float* resonantFreqHz) {
    float f0 = mResonantFreqHz;
    if (mSfdcReady) {
        const float live = sfdc_get_continuous_f0();
        if (live >= kSfdcF0Min && live <= kSfdcF0Max) {
            f0 = live;
        } else {
            const float mfg = sfdc_get_manufactory_f0();
            if (mfg >= kSfdcF0Min && mfg <= kSfdcF0Max) {
                f0 = mfg;
            }
        }
    }
    if (f0 < kSfdcF0Min || f0 > kSfdcF0Max) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_STATE));
    }

    *resonantFreqHz = f0;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getQFactor(float* qFactor __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getFrequencyResolution(float* freqResolutionHz __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getFrequencyMinimum(float* freqMinimumHz __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getBandwidthAmplitudeMap(std::vector<float>* _aidl_return __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwlePrimitiveDurationMax(int32_t* durationMs __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwleCompositionSizeMax(int32_t* maxSize __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getSupportedBraking(std::vector<Braking>* supported __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::composePwle(const std::vector<PrimitivePwle>& composite __unused,
                                         const std::shared_ptr<IVibratorCallback>& callback
                                                 __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

}  // namespace vibrator
}  // namespace hardware
}  // namespace android
}  // namespace aidl
