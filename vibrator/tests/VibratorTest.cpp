/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "HapticWaves.h"
#include "Vibrator.h"
#include "aac_vibra_function.h"
#include "ics_haptic_function.h"

#include <aidl/android/hardware/vibrator/BnVibratorCallback.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstring>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

using aidl::android::hardware::vibrator::RichtapMmapBuf;
using haptics::Wave;
using namespace std::chrono_literals;

namespace {
constexpr unsigned int kStreamMode = 0x520A;
constexpr unsigned int kGetF0 = 0x5211;
constexpr unsigned int kStopMode = 0x5212;
constexpr size_t kSlots = 16;

std::mutex gMutex;
std::condition_variable gPlayed;
std::vector<std::pair<uint32_t, int32_t>> gEffects;
std::vector<std::vector<int32_t>> gEnvelopes;

// Stands in for the kernel driver: collects the samples that would reach the motor.
class FakeDriver {
  public:
    void start(bool present) {
        mPresent = present;
        mSamples.clear();
        mStops = 0;
    }

    int open() {
        if (!mPresent) {
            errno = ENOENT;
            return -1;
        }
        const size_t size = static_cast<size_t>(getpagesize()) << 2;
        const int fd = static_cast<int>(syscall(SYS_memfd_create, "richtap", 0));
        EXPECT_EQ(ftruncate(fd, size), 0);
        mSlots = static_cast<RichtapMmapBuf*>(
                mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
        mSize = size;
        mFd = fd;
        return fd;
    }

    void close() {
        stopReading();
        if (mSlots != nullptr) munmap(mSlots, mSize);
        mSlots = nullptr;
        mFd = -1;
    }

    bool owns(int fd) const { return fd >= 0 && fd == mFd; }

    int control(unsigned int command, void* arg) {
        switch (command) {
            case kGetF0:
                *static_cast<int32_t*>(arg) = 1729;
                break;
            case kStreamMode:
                stopReading();
                setAll(0xFF);
                mReading = true;
                mReader = std::thread([this] { read(); });
                break;
            case kStopMode:
                stopReading();
                setAll(0xAA);
                ++mStops;
                break;
        }
        return 0;
    }

    std::vector<int8_t> samples() {
        std::lock_guard lock(mSamplesMutex);
        return mSamples;
    }

    int stops() const { return mStops; }

  private:
    void setAll(uint8_t status) {
        for (size_t i = 0; i < kSlots; i++) {
            __atomic_store_n(&mSlots[i].status, status, __ATOMIC_RELEASE);
        }
    }

    void stopReading() {
        mReading = false;
        if (mReader.joinable()) mReader.join();
    }

    void read() {
        size_t slot = 0;
        while (mReading) {
            const uint8_t status = __atomic_load_n(&mSlots[slot].status, __ATOMIC_ACQUIRE);
            if (status == 0xAA) return;
            if (status != 0x55) {
                std::this_thread::sleep_for(200us);
                continue;
            }
            {
                std::lock_guard lock(mSamplesMutex);
                const auto* data = reinterpret_cast<const int8_t*>(mSlots[slot].data);
                mSamples.insert(mSamples.end(), data, data + mSlots[slot].length);
            }
            __atomic_store_n(&mSlots[slot].status, uint8_t{0xFF}, __ATOMIC_RELEASE);
            slot = (slot + 1) % kSlots;
        }
    }

    bool mPresent = false;
    int mFd = -1;
    size_t mSize = 0;
    RichtapMmapBuf* mSlots = nullptr;
    std::atomic<bool> mReading{false};
    std::atomic<int> mStops{0};
    std::thread mReader;
    std::mutex mSamplesMutex;
    std::vector<int8_t> mSamples;
};

FakeDriver gDriver;
}  // namespace

extern "C" {
int open(const char* path, int flags, ...) {
    if (strcmp(path, "/dev/aac_richtap") == 0) return gDriver.open();
    mode_t mode = 0;
    if (flags & O_CREAT) {
        va_list args;
        va_start(args, flags);
        mode = static_cast<mode_t>(va_arg(args, int));
        va_end(args);
    }
    return openat(AT_FDCWD, path, flags, mode);
}

#ifdef __BIONIC__
int ioctl(int fd, int command, ...) {
#else
int ioctl(int fd, unsigned long command, ...) noexcept {
#endif
    va_list args;
    va_start(args, command);
    void* arg = va_arg(args, void*);
    va_end(args);
    if (gDriver.owns(fd)) return gDriver.control(static_cast<unsigned int>(command), arg);
    return static_cast<int>(syscall(SYS_ioctl, fd, command, arg));
}

int aac_vibra_init(uint32_t* deviceType) { *deviceType = 0; return 0; }
int aac_vibra_setAmplitude(uint8_t) { return 0; }
int aac_vibra_dynamic_scale(uint8_t) { return 0; }
int aac_vibra_setting_f0(int, float) { return 0; }
int sfdc_initialize(void (*)(float)) { return -1; }
int sfdc_calibrate(const int32_t*, int) { return -1; }
float sfdc_get_manufactory_f0() { return 0; }
float sfdc_get_continuous_f0() { return 0; }
float sfdc_get_transient_fc() { return 0; }
}

void aac_vibra_looper_start() {}
bool aac_vibra_looper_stopPerformHe() { return true; }
int32_t aac_vibra_looper_envelope(const int32_t* data, uint32_t length, bool) {
    std::lock_guard lock(gMutex);
    gEnvelopes.emplace_back(data, data + length);
    gPlayed.notify_all();
    return 0;
}
int32_t aac_vibra_looper_prebaked_effect(uint32_t effect, int32_t strength) {
    std::lock_guard lock(gMutex);
    gEffects.emplace_back(effect, strength);
    gPlayed.notify_all();
    return 18;
}

namespace {
int peakOf(const std::vector<int8_t>& samples) {
    int peak = 0;
    for (int8_t sample : samples) peak = std::max(peak, std::abs(static_cast<int>(sample)));
    return peak;
}

// How far a motor with this resonance moves.
std::vector<double> motionOf(const std::vector<int8_t>& samples, double resonanceHz) {
    const double w = 2 * M_PI * resonanceHz;
    const double dt = 1.0 / haptics::kSampleRateHz / 20;
    double position = 0, speed = 0;
    std::vector<double> motion;
    for (size_t i = 0; i < samples.size() + 300; i++) {
        const double drive = i < samples.size() ? samples[i] / 127.0 : 0;
        for (int step = 0; step < 20; step++) {
            speed += (w * w * (drive - position) - w / haptics::kMotorQ * speed) * dt;
            position += speed * dt;
        }
        motion.push_back(std::fabs(position));
    }
    return motion;
}

double motionPeak(Wave wave) {
    const auto motion = motionOf(haptics::renderWave(wave, 172.9), 172.9);
    return *std::max_element(motion.begin(), motion.end());
}

TEST(HapticWavesTest, EveryWaveIsRoundAndKeepsHeadroom) {
    for (double resonance : {150.0, 172.9, 195.0}) {
        for (size_t i = 0; i < haptics::kWaveCount; i++) {
            SCOPED_TRACE(i);
            const auto& design = haptics::waveDesign(static_cast<Wave>(i));
            const auto samples = haptics::renderWave(static_cast<Wave>(i), resonance);
            ASSERT_EQ(samples.size(),
                      static_cast<size_t>(design.durationMs * haptics::kSamplesPerMs));
            EXPECT_LE(peakOf(samples), haptics::kMaxDrive);
            // Starts gently and ends silent.
            EXPECT_LE(std::abs(samples.front()), peakOf(samples) / 4);
            EXPECT_EQ(peakOf({samples.end() - design.quietMs * haptics::kSamplesPerMs,
                              samples.end()}), 0);
        }
    }
}

TEST(HapticWavesTest, MotorMovesAsDesignedAndDoesNotRing) {
    for (size_t i = 0; i < haptics::kWaveCount; i++) {
        SCOPED_TRACE(i);
        const auto wave = static_cast<Wave>(i);
        const auto samples = haptics::renderWave(wave, 172.9);
        const auto motion = motionOf(samples, 172.9);
        const double peak = *std::max_element(motion.begin(), motion.end());
        EXPECT_NEAR(peak, haptics::waveDesign(wave).motion, 0.1);
        EXPECT_LT(*std::max_element(motion.begin() + samples.size(), motion.end()), peak * 0.03);

        // Also calm when the motor is a little off its calibration.
        for (double actual : {166.0, 180.0}) {
            const auto detuned = motionOf(samples, actual);
            EXPECT_LT(*std::max_element(detuned.begin() + samples.size(), detuned.end()),
                      peak * 0.3);
        }
    }
}

TEST(HapticWavesTest, TapsAreOrderedByStrength) {
    EXPECT_LT(motionPeak(Wave::LOW_TICK), motionPeak(Wave::TICK));
    EXPECT_LT(motionPeak(Wave::TICK), motionPeak(Wave::CLICK));
    EXPECT_LT(motionPeak(Wave::CLICK), motionPeak(Wave::HEAVY_CLICK));
}

TEST(HapticWavesTest, StrengthCurveIsMonotonic) {
    EXPECT_EQ(haptics::strengthCurve(0), 0);
    EXPECT_EQ(haptics::strengthCurve(1), 1);
    for (int i = 1; i <= 20; i++) {
        EXPECT_GT(haptics::strengthCurve(i / 20.0f), haptics::strengthCurve((i - 1) / 20.0f));
    }
}
}  // namespace

namespace aidl::android::hardware::vibrator {
namespace {
class RecordingCallback : public BnVibratorCallback {
  public:
    ndk::ScopedAStatus onComplete() override {
        std::lock_guard lock(mMutex);
        ++mCalls;
        mCompleted.notify_all();
        return ndk::ScopedAStatus::ok();
    }

    bool wait() {
        std::unique_lock lock(mMutex);
        return mCompleted.wait_for(lock, 2s, [this] { return mCalls == 1; });
    }

  private:
    std::mutex mMutex;
    std::condition_variable mCompleted;
    int mCalls = 0;
};

class VibratorTest : public testing::Test {
  protected:
    void start(bool driverPresent) {
        {
            std::lock_guard lock(gMutex);
            gEffects.clear();
            gEnvelopes.clear();
        }
        gDriver.start(driverPresent);
        mVibrator = ndk::SharedRefBase::make<Vibrator>();
    }

    void TearDown() override {
        mVibrator.reset();
        gDriver.close();
    }

    std::vector<int8_t> play(const std::vector<CompositeEffect>& effects) {
        const size_t before = gDriver.samples().size();
        auto callback = ndk::SharedRefBase::make<RecordingCallback>();
        EXPECT_TRUE(mVibrator->compose(effects, callback).isOk());
        EXPECT_TRUE(callback->wait());
        auto samples = gDriver.samples();
        return {samples.begin() + before, samples.end()};
    }

    std::vector<int8_t> play(Effect effect, EffectStrength strength, int32_t* duration) {
        const size_t before = gDriver.samples().size();
        auto callback = ndk::SharedRefBase::make<RecordingCallback>();
        EXPECT_TRUE(mVibrator->perform(effect, strength, callback, duration).isOk());
        EXPECT_TRUE(callback->wait());
        auto samples = gDriver.samples();
        return {samples.begin() + before, samples.end()};
    }

    static CompositeEffect effect(CompositePrimitive primitive, float scale, int32_t delay = 0) {
        CompositeEffect result;
        result.delayMs = delay;
        result.primitive = primitive;
        result.scale = scale;
        return result;
    }

    std::shared_ptr<Vibrator> mVibrator;
};

TEST_F(VibratorTest, PrimitivesStreamTheirDesign) {
    start(true);
    for (auto [primitive, wave] : {
            std::pair{CompositePrimitive::CLICK, Wave::CLICK},
            std::pair{CompositePrimitive::LIGHT_TICK, Wave::TICK},
            std::pair{CompositePrimitive::LOW_TICK, Wave::LOW_TICK},
            std::pair{CompositePrimitive::THUD, Wave::THUD},
            std::pair{CompositePrimitive::SPIN, Wave::SPIN},
            std::pair{CompositePrimitive::QUICK_RISE, Wave::QUICK_RISE},
            std::pair{CompositePrimitive::SLOW_RISE, Wave::SLOW_RISE},
            std::pair{CompositePrimitive::QUICK_FALL, Wave::QUICK_FALL}}) {
        SCOPED_TRACE(static_cast<int>(primitive));
        EXPECT_EQ(play({effect(primitive, 1)}), haptics::renderWave(wave, 172.9f));
        int32_t duration = 0;
        ASSERT_TRUE(mVibrator->getPrimitiveDuration(primitive, &duration).isOk());
        EXPECT_EQ(duration, haptics::waveDesign(wave).durationMs);
    }
}

TEST_F(VibratorTest, CompositionKeepsDelaysAndScales) {
    start(true);
    const auto samples = play({effect(CompositePrimitive::CLICK, 1),
                               effect(CompositePrimitive::CLICK, 0.5f, 52)});
    const size_t click = haptics::renderWave(Wave::CLICK, 172.9f).size();
    const size_t gap = 52 * haptics::kSamplesPerMs;
    ASSERT_EQ(samples.size(), 2 * click + gap);
    EXPECT_EQ(peakOf({samples.begin() + click, samples.begin() + click + gap}), 0);
    const int first = peakOf({samples.begin(), samples.begin() + click});
    const int second = peakOf({samples.begin() + click + gap, samples.end()});
    EXPECT_NEAR(second, first * haptics::strengthCurve(0.5f), 1);
}

TEST_F(VibratorTest, ChangingLowTicksPlayAsOneSmoothTexture) {
    start(true);
    std::vector<CompositeEffect> ticks;
    for (int i = 1; i <= 10; i++) ticks.push_back(effect(CompositePrimitive::LOW_TICK, i / 10.0f));
    const auto samples = play(ticks);
    ASSERT_EQ(samples.size(), static_cast<size_t>(10 * 12 * haptics::kSamplesPerMs));
    EXPECT_LE(peakOf(samples), 70);
    EXPECT_LE(std::abs(samples.front()), 5);
    EXPECT_LE(std::abs(samples.back()), 5);
}

TEST_F(VibratorTest, EffectsStreamAndFollowTheStrength) {
    start(true);
    for (auto [effect, wave] : {
            std::pair{Effect::CLICK, Wave::CLICK},
            std::pair{Effect::TICK, Wave::TICK},
            std::pair{Effect::TEXTURE_TICK, Wave::LOW_TICK},
            std::pair{Effect::THUD, Wave::THUD},
            std::pair{Effect::HEAVY_CLICK, Wave::HEAVY_CLICK}}) {
        SCOPED_TRACE(static_cast<int>(effect));
        int32_t duration = 0;
        const auto light = play(effect, EffectStrength::LIGHT, &duration);
        const auto medium = play(effect, EffectStrength::MEDIUM, &duration);
        const auto strong = play(effect, EffectStrength::STRONG, &duration);
        EXPECT_EQ(duration, haptics::waveDesign(wave).durationMs);
        EXPECT_EQ(strong, haptics::renderWave(wave, 172.9f));
        EXPECT_LT(peakOf(light), peakOf(medium));
        EXPECT_LT(peakOf(medium), peakOf(strong));
    }
    int32_t duration = 0;
    const auto twice = play(Effect::DOUBLE_CLICK, EffectStrength::STRONG, &duration);
    EXPECT_EQ(duration, 110);
    EXPECT_EQ(twice.size(), static_cast<size_t>(110 * haptics::kSamplesPerMs));
    std::lock_guard lock(gMutex);
    EXPECT_TRUE(gEffects.empty());
}

TEST_F(VibratorTest, ShortVibrationsFollowTheirLength) {
    start(true);
    int last = 0;
    for (int32_t length : {10, 40, 100}) {
        const size_t before = gDriver.samples().size();
        auto callback = ndk::SharedRefBase::make<RecordingCallback>();
        ASSERT_TRUE(mVibrator->on(length, callback).isOk());
        ASSERT_TRUE(mVibrator->setAmplitude(1).isOk());
        ASSERT_TRUE(callback->wait());
        auto samples = gDriver.samples();
        const int peak = peakOf({samples.begin() + before, samples.end()});
        EXPECT_GT(peak, last);
        last = peak;
    }
}

TEST_F(VibratorTest, LongVibrationsFadeInAndOut) {
    start(true);
    auto callback = ndk::SharedRefBase::make<RecordingCallback>();
    ASSERT_TRUE(mVibrator->on(400, callback).isOk());
    ASSERT_TRUE(callback->wait());
    std::lock_guard lock(gMutex);
    ASSERT_EQ(gEnvelopes.size(), 1u);
    EXPECT_EQ(gEnvelopes[0],
              (std::vector<int32_t>{0, 0, 0, 40, 100, 0, 360, 100, 0, 400, 0, 0}));
}

TEST_F(VibratorTest, OffStopsALongEffect) {
    start(true);
    auto callback = ndk::SharedRefBase::make<RecordingCallback>();
    ASSERT_TRUE(mVibrator->compose({effect(CompositePrimitive::SLOW_RISE, 1)}, callback).isOk());
    while (gDriver.samples().empty()) std::this_thread::sleep_for(1ms);
    const auto start = std::chrono::steady_clock::now();
    ASSERT_TRUE(mVibrator->off().isOk());
    EXPECT_TRUE(callback->wait());
    EXPECT_LT(std::chrono::steady_clock::now() - start, 200ms);
    EXPECT_GE(gDriver.stops(), 1);
}

TEST_F(VibratorTest, NewVibrationReplacesTheOldOne) {
    start(true);
    auto callback = ndk::SharedRefBase::make<RecordingCallback>();
    ASSERT_TRUE(mVibrator->compose({effect(CompositePrimitive::SLOW_RISE, 1)}, callback).isOk());
    int32_t duration = 0;
    const auto samples = play(Effect::CLICK, EffectStrength::STRONG, &duration);
    EXPECT_TRUE(callback->wait());
    const auto click = haptics::renderWave(Wave::CLICK, 172.9f);
    ASSERT_GE(samples.size(), click.size());
    EXPECT_TRUE(std::equal(click.rbegin(), click.rend(), samples.rbegin()));
}

TEST_F(VibratorTest, InvalidRequestsAreRejected) {
    start(true);
    int32_t duration = 0;
    for (int32_t strength : {-1, 3}) {
        EXPECT_EQ(mVibrator->perform(Effect::CLICK, static_cast<EffectStrength>(strength), nullptr,
                                     &duration).getExceptionCode(), EX_ILLEGAL_ARGUMENT);
    }
    EXPECT_EQ(mVibrator->perform(static_cast<Effect>(-1), EffectStrength::MEDIUM, nullptr,
                                 &duration).getExceptionCode(), EX_UNSUPPORTED_OPERATION);
    EXPECT_EQ(mVibrator->compose({}, nullptr).getExceptionCode(), EX_ILLEGAL_ARGUMENT);
    EXPECT_EQ(mVibrator->compose({effect(CompositePrimitive::CLICK, 1.5f)}, nullptr)
                      .getExceptionCode(), EX_ILLEGAL_ARGUMENT);
    EXPECT_EQ(mVibrator->compose({effect(static_cast<CompositePrimitive>(99), 1)}, nullptr)
                      .getExceptionCode(), EX_UNSUPPORTED_OPERATION);
    EXPECT_TRUE(gDriver.samples().empty());
}

TEST_F(VibratorTest, FallsBackToTheLibraryWithoutTheDriver) {
    start(false);
    int32_t duration = 0;
    auto callback = ndk::SharedRefBase::make<RecordingCallback>();
    ASSERT_TRUE(mVibrator->perform(Effect::DOUBLE_CLICK, EffectStrength::MEDIUM, callback,
                                   &duration).isOk());
    ASSERT_TRUE(callback->wait());
    auto composed = ndk::SharedRefBase::make<RecordingCallback>();
    ASSERT_TRUE(mVibrator->compose({effect(CompositePrimitive::LIGHT_TICK, 1)}, composed).isOk());
    ASSERT_TRUE(composed->wait());
    std::lock_guard lock(gMutex);
    EXPECT_EQ(gEffects, (std::vector<std::pair<uint32_t, int32_t>>{
                                {12296, 80}, {12296, 80}, {12297, 100}}));
}
}  // namespace
}  // namespace aidl::android::hardware::vibrator
