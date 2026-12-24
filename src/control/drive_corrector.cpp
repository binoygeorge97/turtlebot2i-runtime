// drive_corrector.cpp — see drive_corrector.hpp.

#include "control/drive_corrector.hpp"

namespace tb::control {

void DriveCorrector::observe(const kobuki::Feedback& fb, bool commanding_zero) noexcept {
    if (!fb.has_basic) return;
    wheels_.update(fb.basic);
    gyro_.update(fb, wheels_.dt_s(), commanding_zero && wheels_.stationary());
    fresh_ = true;
}

DriveCommand DriveCorrector::correct(double v, double w, double wheel_limit) noexcept {
    const double half_base = kobuki::kWheelBaseM / 2.0;
    const bool usable = fresh_ && wheels_.valid();
    const double dt = usable ? wheels_.dt_s() : 0.0;
    fresh_ = false;

    const double left = left_.update(v - w * half_base, wheels_.left_m_s(), usable, dt, wheel_limit);
    const double right =
        right_.update(v + w * half_base, wheels_.right_m_s(), usable, dt, wheel_limit);

    if (stalled() || overspeed()) {
        return {};  // one wheel in trouble stops both
    }
    return {.v_m_s = 0.5 * (left + right),
            .w_rad_s = (right - left) / kobuki::kWheelBaseM,
            .closed_loop = usable};
}

void DriveCorrector::reset() noexcept {
    left_.reset();
    right_.reset();
}

}  // namespace tb::control
