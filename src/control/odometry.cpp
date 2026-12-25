// odometry.cpp — see odometry.hpp.

#include "control/odometry.hpp"

#include <algorithm>
#include <cmath>

namespace tb::control {

namespace {

// Encoders and the base clock are 16-bit counters that wrap. The signed
// difference is right as long as less than half a wrap happened in between.
int wrapped_delta(std::uint16_t now, std::uint16_t before) noexcept {
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(now - before));
}

}  // namespace

void WheelOdometry::update(const kobuki::BasicSensorData& s) noexcept {
    if (!have_last_) {
        have_last_ = true;
        last_stamp_ms_ = s.timestamp_ms;
        last_left_ = s.left_encoder;
        last_right_ = s.right_encoder;
        dt_s_ = 0.0;
        return;
    }

    const int dt_ms = static_cast<std::uint16_t>(s.timestamp_ms - last_stamp_ms_);
    const int d_left = wrapped_delta(s.left_encoder, last_left_);
    const int d_right = wrapped_delta(s.right_encoder, last_right_);
    last_stamp_ms_ = s.timestamp_ms;
    last_left_ = s.left_encoder;
    last_right_ = s.right_encoder;

    if (dt_ms <= 0 || dt_ms > kMaxGapMs) {
        // Same packet twice, or a hole in the stream. Do not guess a speed
        // across it; become invalid until the next good pair.
        valid_ = false;
        left_ = right_ = 0.0;
        dt_s_ = 0.0;
        return;
    }

    dt_s_ = dt_ms / 1000.0;
    const double raw_left = d_left * kobuki::kMetersPerTick / dt_s_;
    const double raw_right = d_right * kobuki::kMetersPerTick / dt_s_;
    left_distance_ += d_left * kobuki::kMetersPerTick;
    right_distance_ += d_right * kobuki::kMetersPerTick;
    stationary_ = (d_left == 0 && d_right == 0);

    if (!valid_) {
        left_ = raw_left;  // first good pair: no history to blend with
        right_ = raw_right;
        valid_ = true;
    } else {
        left_ += kFilterAlpha * (raw_left - left_);
        right_ += kFilterAlpha * (raw_right - right_);
    }
}

void GyroHeading::update(const kobuki::Feedback& fb, double dt_s, bool at_rest) noexcept {
    gyro_present_ = fb.has_raw_gyro && fb.raw_gyro.sample_count > 0;
    if (!gyro_present_ || dt_s <= 0.0) {
        rate_ = 0.0;
        if (!at_rest) window_count_ = 0;
        return;
    }

    // The base batches the samples taken since its last packet, so each one
    // covers an equal share of the packet's time.
    const std::size_t n = fb.raw_gyro.sample_count;
    const double sample_dt = dt_s / static_cast<double>(n);
    double sum = 0.0;

    for (std::size_t i = 0; i < n; ++i) {
        const double z = fb.raw_gyro.samples[i].z * kobuki::kGyroDegPerSecPerDigit;
        sum += z;

        if (at_rest) {
            window_[window_count_++] = z;
            if (window_count_ == kWindow) {
                double mean = 0.0;
                for (double v : window_) mean += v;
                mean /= static_cast<double>(kWindow);
                double spread = 0.0;
                for (double v : window_) spread = std::max(spread, std::abs(v - mean));
                if (spread <= kMaxSpreadDegS) {
                    // A plain average of the first few windows, then a slow
                    // blend: the first windows after power-up count fully,
                    // later ones follow the offset as it wanders.
                    ++windows_used_;
                    const double weight = std::max(kBlend, 1.0 / static_cast<double>(windows_used_));
                    bias_ += weight * (mean - bias_);
                    calibrated_ = true;
                }
                window_count_ = 0;
            }
        }
        if (calibrated_) {
            heading_ += (z - bias_) * sample_dt;
        }
    }
    if (!at_rest) {
        window_count_ = 0;  // never mix moving samples into a rest window
    }
    rate_ = calibrated_ ? sum / static_cast<double>(n) - bias_ : 0.0;
}

}  // namespace tb::control
