#include "data_analysis.h"
#include "motion_app.h"

#include <cmath>
#include <cstring>
#include <limits>

// IMU axes are in g; timestamps are acquisition/window-end milliseconds.
// FFT magnitudes must be unscaled, from 512 samples at 208 Hz.
// windowSumSquares is the sum of squared values of the applied window.

namespace motion {
namespace {

constexpr uint32_t kHalfClockRange = 0x80000000UL;

bool isPositiveNumber(float value) {
    return std::isfinite(value) && value > 0;
}

bool timeAdvanced(uint32_t elapsedMs) {
    // Unsigned subtraction also handles the millisecond clock wrapping.
    return elapsedMs > 0 && elapsedMs < kHalfClockRange;
}

bool fallSettingsAreValid(const Config& config) {
    if (!isPositiveNumber(config.lowG)) {
        return false;
    }
    if (!std::isfinite(config.impactG) || config.impactG <= config.lowG) {
        return false;
    }
    if (config.lowGDurationMs == 0 || config.impactTimeoutMs == 0) {
        return false;
    }
    if (config.maxSampleGapMs == 0) {
        return false;
    }
    return true;
}

bool rhythmSettingsAreValid(const Config& config) {
    if (!std::isfinite(config.targetHz) || !std::isfinite(config.toleranceHz)) {
        return false;
    }
    if (config.toleranceHz < kBinWidthHz / 2) {
        return false;
    }
    if (!isPositiveNumber(config.minAnalysisHz)) {
        return false;
    }
    if (!std::isfinite(config.maxAnalysisHz)) {
        return false;
    }
    if (config.maxAnalysisHz >= kSampleRateHz / 2) {
        return false;
    }
    if (config.minAnalysisHz >= config.maxAnalysisHz) {
        return false;
    }

    const float bandStartHz = config.targetHz - config.toleranceHz;
    const float bandEndHz = config.targetHz + config.toleranceHz;
    if (bandStartHz < config.minAnalysisHz || bandEndHz > config.maxAnalysisHz) {
        return false;
    }
    if (!isPositiveNumber(config.minBandPower)) {
        return false;
    }
    if (!isPositiveNumber(config.minBandFraction) || config.minBandFraction > 1) {
        return false;
    }
    if (config.rhythmPersistenceMs == 0) {
        return false;
    }
    return true;
}

RhythmResult measureRhythm(const Config& config, const float* power, size_t count) {
    RhythmResult result;
    result.configured = rhythmSettingsAreValid(config);

    if (power == nullptr || count != kPowerBins) {
        return result;
    }

    const float bandStartHz = config.targetHz - config.toleranceHz;
    const float bandEndHz = config.targetHz + config.toleranceHz;
    float strongestPower = 0;

    for (size_t bin = 0; bin < count; ++bin) {
        const float binPower = power[bin];
        if (!std::isfinite(binPower) || binPower < 0) {
            return result;
        }

        const float frequencyHz = bin * kSampleRateHz / kWindowSamples;
        if (frequencyHz < config.minAnalysisHz) {
            continue;
        }
        if (frequencyHz > config.maxAnalysisHz) {
            continue;
        }

        result.totalPower += binPower;
        if (binPower > strongestPower) {
            strongestPower = binPower;
            result.dominantHz = frequencyHz;
        }

        const bool insideTargetBand =
            frequencyHz >= bandStartHz && frequencyHz <= bandEndHz;
        if (result.configured && insideTargetBand) {
            result.bandPower += binPower;
        }
    }

    if (!std::isfinite(result.totalPower)) {
        return result;
    }

    result.valid = true;
    if (result.totalPower > 0) {
        result.bandFraction = result.bandPower / result.totalPower;
    }

    const bool movementPresent = result.totalPower > 0;
    const bool movementStrongEnough = result.bandPower >= config.minBandPower;
    const bool powerConcentrated = result.bandFraction >= config.minBandFraction;
    const bool peakInsideBand =
        result.dominantHz >= bandStartHz && result.dominantHz <= bandEndHz;

    result.candidate = result.configured && movementPresent &&
        movementStrongEnough && powerConcentrated && peakInsideBand;
    return result;
}

bool fftSettingsMatch(size_t count, size_t fftSamples,
                     float sampleRateHz, float windowSumSquares) {
    if (fftSamples != kWindowSamples) {
        return false;
    }
    if (count != kWindowSamples && count != kPowerBins) {
        return false;
    }
    if (!std::isfinite(sampleRateHz)) {
        return false;
    }
    if (std::fabs(sampleRateHz - kSampleRateHz) > 0.01f) {
        return false;
    }
    if (!isPositiveNumber(windowSumSquares)) {
        return false;
    }
    if (windowSumSquares > static_cast<float>(fftSamples)) {
        return false;
    }
    return true;
}

bool convertMagnitudesToPower(const float* magnitudes, size_t count,
                              size_t fftSamples, float windowSumSquares,
                              float* power) {
    for (size_t bin = 0; bin < count; ++bin) {
        if (!std::isfinite(magnitudes[bin]) || magnitudes[bin] < 0) {
            return false;
        }
    }

    const double normalization = static_cast<double>(fftSamples) * windowSumSquares;
    for (size_t bin = 0; bin < kPowerBins; ++bin) {
        const double magnitude = magnitudes[bin];
        double binPower = magnitude * magnitude;
        const bool isDc = bin == 0;
        const bool isNyquist = bin == fftSamples / 2;

        // Interior bins include the matching negative-frequency power.
        if (!isDc && !isNyquist) {
            binPower *= 2;
        }
        binPower /= normalization;

        if (!std::isfinite(binPower)) {
            return false;
        }
        if (binPower > std::numeric_limits<float>::max()) {
            return false;
        }
        power[bin] = static_cast<float>(binPower);
    }
    return true;
}

}

Detector::Detector(const Config& config) : config_(config) {}

void Detector::setDebugOutput(DebugOutput output) {
    debugOutput_ = output;
    debug("[SETUP] Analysis ready: 208 Hz, 512 samples, update every 256 samples.");
    debug("[SETUP] A detected fall is required before an event can trigger.");
    if (!fallSettingsAreValid(config_)) {
        debug("[SETUP] Fall settings are invalid; fall detection is disabled.");
    }
    if (!rhythmSettingsAreValid(config_)) {
        debug("[SETUP] Rhythm settings are unset or invalid; events cannot trigger yet.");
    }
}

void Detector::debug(const char* message) const {
    if (debugOutput_ != nullptr) {
        debugOutput_(message);
    }
}

void Detector::reportSampleProblem(const char* message) {
    if (message == nullptr) {
        if (lastSampleProblem_ != nullptr) {
            debug("[IMU] Valid sample timing resumed.");
        }
    } else if (lastSampleProblem_ == nullptr || std::strcmp(message, lastSampleProblem_) != 0) {
        debug(message);
    }
    lastSampleProblem_ = message;
}

FallResult Detector::addAcceleration(float ax, float ay, float az, uint32_t nowMs) {
    FallResult result;
    const bool axesAreValid =
        std::isfinite(ax) && std::isfinite(ay) && std::isfinite(az);

    if (!fallSettingsAreValid(config_) || !axesAreValid) {
        reportSampleProblem("[IMU] Invalid acceleration or fall settings; fall tracking reset.");
        low_ = false;
        armed_ = false;
        return result;
    }

    const double xSquared = static_cast<double>(ax) * ax;
    const double ySquared = static_cast<double>(ay) * ay;
    const double zSquared = static_cast<double>(az) * az;
    result.accelerationG = static_cast<float>(std::sqrt(xSquared + ySquared + zSquared));

    if (!std::isfinite(result.accelerationG)) {
        reportSampleProblem("[IMU] Acceleration magnitude overflow; fall tracking reset.");
        low_ = false;
        armed_ = false;
        return result;
    }

    if (haveSample_) {
        const uint32_t sampleGapMs = nowMs - lastSample_;
        if (!timeAdvanced(sampleGapMs)) {
            reportSampleProblem("[IMU] Repeated/backward timestamp; use each sample's acquisition time.");
            low_ = false;
            armed_ = false;
            return result;
        }
        if (sampleGapMs > config_.maxSampleGapMs) {
            reportSampleProblem("[IMU] Sample gap too large; fall tracking reset.");
            low_ = false;
            armed_ = false;
        } else {
            reportSampleProblem(nullptr);
        }
    } else {
        reportSampleProblem(nullptr);
    }

    bool lowDurationAlreadyReached = false;
    if (low_ && haveSample_) {
        const uint32_t previousLowDurationMs = lastSample_ - lowStart_;
        lowDurationAlreadyReached = previousLowDurationMs >= config_.lowGDurationMs;
    }

    haveSample_ = true;
    lastSample_ = nowMs;
    result.valid = true;

    if (armed_) {
        const uint32_t timeWaitingForImpactMs = nowMs - armedAt_;
        if (timeWaitingForImpactMs > config_.impactTimeoutMs) {
            armed_ = false;
            debug("[FALL] No impact in time; fall not confirmed.");
        }
    }

    const bool accelerationIsLow = result.accelerationG < config_.lowG;
    if (accelerationIsLow) {
        if (!low_) {
            low_ = true;
            lowStart_ = nowMs;
        }

        const uint32_t lowDurationMs = nowMs - lowStart_;
        const bool lowDurationReached = lowDurationMs >= config_.lowGDurationMs;

        // A single low-g episode can start the impact timer only once.
        if (!armed_ && !lowDurationAlreadyReached && lowDurationReached) {
            armed_ = true;
            armedAt_ = nowMs;
            debug("[FALL] Low acceleration lasted long enough; waiting for impact.");
        }
    } else {
        low_ = false;
        const bool impactDetected = result.accelerationG >= config_.impactG;

        if (armed_ && impactDetected) {
            result.possibleFall = true;
            armed_ = false;
            haveFall_ = true;
            eventReported_ = false;
            fallAt_ = nowMs;
            trackingRhythm_ = false;
            trackingAfterFall_ = false;
            debug("[FALL] Impact detected after low acceleration; looking for rhythm.");
        }
    }

    result.possibleFalling = armed_;
    return result;
}

RhythmResult Detector::analyzePower(const float* power, size_t count, uint32_t nowMs) {
    RhythmResult result;
    const bool rhythmWasSustained = trackingRhythm_ &&
        uint32_t(lastFft_ - rhythmStart_) >= config_.rhythmPersistenceMs;

    if (haveFft_) {
        const uint32_t fftGapMs = nowMs - lastFft_;
        const bool timestampIsNewer = timeAdvanced(fftGapMs);
        const bool tooMuchTimePassed = fftGapMs > kMaxFftGapMs;

        if (!timestampIsNewer || tooMuchTimePassed) {
            debug("[FFT] Invalid window timing or missed batch; rhythm tracking reset.");
            trackingRhythm_ = false;
            trackingAfterFall_ = false;
            if (timestampIsNewer) {
                lastFft_ = nowMs;
            }
            return result;
        }
    }

    haveFft_ = true;
    lastFft_ = nowMs;
    result = measureRhythm(config_, power, count);

    if (!result.valid) {
        debug("[FFT] Invalid power data; expected 257 finite, nonnegative power bins.");
        trackingRhythm_ = false;
        trackingAfterFall_ = false;
        return result;
    }

    if (!result.candidate) {
        if (!result.configured) {
            debug("[RHYTHM] Settings unset or invalid; set target frequency and minimum power.");
        } else if (result.bandPower < config_.minBandPower) {
            debug("[RHYTHM] Movement in the target frequency band is too weak.");
        } else if (result.bandFraction < config_.minBandFraction) {
            debug("[RHYTHM] Movement is not concentrated enough in the target band.");
        } else {
            debug("[RHYTHM] Strongest frequency is outside the target band.");
        }
        trackingRhythm_ = false;
    } else if (!trackingRhythm_) {
        trackingRhythm_ = true;
        rhythmStart_ = nowMs;
        debug("[RHYTHM] Candidate rhythm found; checking duration.");
    }

    if (trackingRhythm_) {
        const uint32_t rhythmDurationMs = nowMs - rhythmStart_;
        result.sustained = rhythmDurationMs >= config_.rhythmPersistenceMs;
        if (result.sustained && !rhythmWasSustained) {
            debug("[RHYTHM] Rhythmic movement persisted long enough.");
        }
    }

    const uint32_t timeSinceFallMs = nowMs - fallAt_;
    bool windowEndsBeforeFall = false;
    if (haveFall_) {
        windowEndsBeforeFall = timeSinceFallMs >= kHalfClockRange;
        if (!windowEndsBeforeFall && timeSinceFallMs > config_.afterFallMs) {
            haveFall_ = false;
            debug("[EVENT] Time after fall expired; waiting for another fall.");
        }
    }

    const bool windowIsFullyAfterFall =
        haveFall_ && !windowEndsBeforeFall && timeSinceFallMs >= kWindowDurationMs;

    if (!windowIsFullyAfterFall || !result.candidate) {
        trackingAfterFall_ = false;
        if (result.candidate && !haveFall_) {
            debug("[EVENT] Rhythm present, but no recent detected fall; no alert.");
        } else if (result.candidate && !windowIsFullyAfterFall) {
            debug("[EVENT] Waiting for an FFT window containing only post-fall data.");
        }
    } else if (!trackingAfterFall_) {
        trackingAfterFall_ = true;
        afterFallRhythmStart_ = nowMs;
    }

    if (trackingAfterFall_ && !eventReported_) {
        const uint32_t postFallRhythmDurationMs = nowMs - afterFallRhythmStart_;
        if (postFallRhythmDurationMs >= config_.rhythmPersistenceMs) {
            result.possibleEvent = true;
            eventReported_ = true;
            debug("[EVENT] Fall followed by sustained rhythm; possible event detected.");
        }
    }
    return result;
}

RhythmResult analyzeFftMagnitudes(Detector& detector, const float* magnitudes,
    size_t count, size_t fftSamples, float sampleRateHz,
    float windowSumSquares, uint32_t windowEndMs) {
    if (magnitudes == nullptr) {
        return detector.analyzePower(nullptr, 0, windowEndMs);
    }
    if (!motion::fftSettingsMatch(count, fftSamples, sampleRateHz, windowSumSquares)) {
        return detector.analyzePower(nullptr, 0, windowEndMs);
    }

    float power[kPowerBins];
    const bool converted = convertMagnitudesToPower(
        magnitudes, count, fftSamples, windowSumSquares, power);

    if (!converted) {
        return detector.analyzePower(nullptr, 0, windowEndMs);
    }
    return detector.analyzePower(power, kPowerBins, windowEndMs);
}

}

namespace motion_app {
namespace {

motion::Detector detector;
motion::DebugOutput debugOutput = nullptr;
AlertOutput alertOutput = nullptr;
bool started = false;
bool alertLatched = false;

void handleEvent(const motion::RhythmResult& result) {
    if (!result.possibleEvent || alertLatched) {
        return;
    }

    alertLatched = true;
    if (alertOutput != nullptr) {
        alertOutput(true);
    }
    if (debugOutput != nullptr) {
        debugOutput("[ALERT] Alert latched; clear it to return to monitoring indication.");
    }
}

}

void begin(const motion::Config& config, motion::DebugOutput printDebug,
           AlertOutput updateAlert) {
    detector = motion::Detector(config);
    debugOutput = printDebug;
    alertOutput = updateAlert;
    started = true;
    detector.setDebugOutput(debugOutput);
    clearAlert();
    if (alertOutput == nullptr && debugOutput != nullptr) {
        debugOutput("[SETUP] No alert callback connected; LED/BLE output is not wired.");
    }
}

motion::FallResult onAcceleration(float ax, float ay, float az, uint32_t timestampMs) {
    if (!started) {
        return motion::FallResult();
    }
    return detector.addAcceleration(ax, ay, az, timestampMs);
}

motion::RhythmResult onFftPower(const float* power, size_t count, uint32_t windowEndMs) {
    if (!started) {
        return motion::RhythmResult();
    }
    const auto result = detector.analyzePower(power, count, windowEndMs);
    handleEvent(result);
    return result;
}

motion::RhythmResult onFftMagnitudes(const float* magnitudes, size_t count,
    size_t fftSamples, float sampleRateHz, float windowSumSquares, uint32_t windowEndMs) {
    if (!started) {
        return motion::RhythmResult();
    }
    if (!motion::fftSettingsMatch(count, fftSamples, sampleRateHz, windowSumSquares)) {
        if (debugOutput != nullptr) {
            debugOutput("[FFT] Settings mismatch: need 208 Hz, 512 samples, 512 or 257 magnitudes, valid window energy.");
        }
    }
    const auto result = motion::analyzeFftMagnitudes(detector, magnitudes, count,
        fftSamples, sampleRateHz, windowSumSquares, windowEndMs);
    handleEvent(result);
    return result;
}

void clearAlert() {
    const bool wasActive = alertLatched;
    alertLatched = false;
    if (alertOutput != nullptr) {
        alertOutput(false);
    }
    if (wasActive && debugOutput != nullptr) {
        debugOutput("[ALERT] Alert cleared.");
    }
}

bool alertActive() {
    return alertLatched;
}

}
