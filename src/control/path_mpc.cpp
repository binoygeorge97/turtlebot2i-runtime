#include "control/path_mpc.hpp"

#include <algorithm>
#include <cmath>

namespace tb::control {

namespace {

constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;

// How close to a limit one step of the solver may go: 99% of the way.
constexpr double kStepBack = 0.99;

}  // namespace

PathMpc::PathMpc(MpcConfig config) noexcept : config_(config) {
    config_.horizon = std::clamp(config_.horizon, 2, kMaxHorizon);
    n_ = config_.horizon;
}

bool PathMpc::set_max_swing_deg(double degrees) noexcept {
    if (!std::isfinite(degrees) || !(degrees >= 1.0) || degrees > 80.0) return false;
    config_.max_swing_deg = degrees;
    built_ = false;
    return true;
}

void PathMpc::reset() noexcept { p_.fill(0.0); }

// Everything that does not depend on where the robot is: the model over the
// horizon, and the cost in terms of the turn rates.
void PathMpc::build(double v, double w_limit, const LqrWeights& weights,
                    const double* curvature) noexcept {
    const int n = n_;
    const double h = config_.step_s;
    cap_ = config_.max_swing_deg * kRadPerDeg;
    const double inv_cap = 1.0 / cap_;

    // The model, step by step. x(k+1) = A x(k) + b p(k) + c, sampled the same
    // way as in solve_path_lqr.
    double f[2][2] = {{1.0, 0.0}, {0.0, 1.0}};   // what x0 has become
    double d[2] = {0.0, 0.0};                    // what the path's own turning has added
    for (int k = 0; k < n; ++k) {
        const double kappa = curvature[k];
        const double c = v * kappa * kappa;
        const double aa = -v * c;
        const double f1 = 1.0 + aa * h * h / 2.0;
        const double f2 = h + aa * h * h * h / 6.0;
        const double a11 = f1, a12 = v * f2, a21 = -c * f2, a22 = f1;
        const double b1 = v * h * h / 2.0, b2 = f2;

        if (k > 0) {
            for (int j = 0; j < k; ++j) {
                const double gy = gy_[k - 1][j];
                const double gth = gth_[k - 1][j] * cap_;
                gy_[k][j] = a11 * gy + a12 * gth;
                gth_[k][j] = (a21 * gy + a22 * gth) * inv_cap;
            }
        }
        gy_[k][k] = b1 * w_limit;
        gth_[k][k] = b2 * w_limit * inv_cap;

        const double n00 = a11 * f[0][0] + a12 * f[1][0], n01 = a11 * f[0][1] + a12 * f[1][1];
        const double n10 = a21 * f[0][0] + a22 * f[1][0], n11 = a21 * f[0][1] + a22 * f[1][1];
        f[0][0] = n00, f[0][1] = n01, f[1][0] = n10, f[1][1] = n11;
        const double u_path = -v * kappa;   // u when w = 0
        const double d0 = a11 * d[0] + a12 * d[1] + b1 * u_path;
        const double d1 = a21 * d[0] + a22 * d[1] + b2 * u_path;
        d[0] = d0, d[1] = d1;
        fy_[k] = {f[0][0], f[0][1]};
        fth_[k] = {f[1][0], f[1][1]};
        dy_[k] = d[0];
        dth_[k] = d[1];
    }

    // The cost in terms of p. Each planned state is weighted with the cost of
    // one step; the last with LQR's cost of everything after it.
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) cost_[i][j] = 0.0;
        qx_[i] = {0.0, 0.0};
        q0_[i] = 0.0;
    }
    const double input = h * weights.r;
    for (int k = 0; k < n; ++k) {
        const bool last = k == n - 1;
        const double w11 = last ? terminal_.p11 : h * weights.q_y;
        const double w12 = last ? terminal_.p12 : 0.0;
        const double w22 = last ? terminal_.p22 : h * weights.q_th;
        for (int i = 0; i <= k; ++i) {
            const double gy = gy_[k][i];
            const double gth = gth_[k][i] * cap_;
            const double sy = w11 * gy + w12 * gth;     // d(cost)/d(e_y) per unit of p_i
            const double sth = w12 * gy + w22 * gth;
            for (int j = 0; j <= i; ++j) {
                cost_[i][j] += 2.0 * (sy * gy_[k][j] + sth * gth_[k][j] * cap_);
            }
            qx_[i][0] += 2.0 * (sy * fy_[k][0] + sth * fth_[k][0]);
            qx_[i][1] += 2.0 * (sy * fy_[k][1] + sth * fth_[k][1]);
            q0_[i] += 2.0 * (sy * dy_[k] + sth * dth_[k]);
        }
    }
    for (int i = 0; i < n; ++i) {
        cost_[i][i] += 2.0 * input * w_limit * w_limit;
        q0_[i] += 2.0 * input * w_limit * (-v * curvature[i]);
        for (int j = 0; j < i; ++j) cost_[j][i] = cost_[i][j];
    }

    // Scale the cost so that the turn rate's own part is 1/2 p'p. A gradient
    // of 1e-4 then means a turn rate 1e-4 of the limit from the best one,
    // whatever the weights are.
    const double scale = 1.0 / (2.0 * input * w_limit * w_limit);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) cost_[i][j] *= scale;
        qx_[i][0] *= scale;
        qx_[i][1] *= scale;
        q0_[i] *= scale;
    }

    v_ = v;
    w_limit_ = w_limit;
    weights_ = weights;
    for (int k = 0; k < n; ++k) curvature_[k] = curvature[k];
    built_ = true;
}

// x <- (L L')^-1 x
void PathMpc::solve_system(Vector& x) const noexcept {
    const int n = n_;
    for (int i = 0; i < n; ++i) {
        double value = x[i];
        for (int k = 0; k < i; ++k) value -= factor_[i][k] * x[k];
        x[i] = value / factor_[i][i];
    }
    for (int i = n - 1; i >= 0; --i) {
        double value = x[i];
        for (int k = i + 1; k < n; ++k) value -= factor_[k][i] * x[k];
        x[i] = value / factor_[i][i];
    }
}

MpcResult PathMpc::solve(double e_y, double e_th, double v, double w_limit,
                         const LqrWeights& weights, const double* curvature) noexcept {
    MpcResult result;
    const int n = n_;
    if (!(v > 0.0) || !(w_limit > 0.0) || !(config_.step_s > 0.0) || !std::isfinite(e_y) ||
        !std::isfinite(e_th)) {
        return result;
    }

    // Build again only if something other than the robot's position changed.
    bool same = built_ && v == v_ && w_limit == w_limit_ && weights.q_y == weights_.q_y &&
                weights.q_th == weights_.q_th && weights.r == weights_.r;
    for (int k = 0; same && k < n; ++k) same = curvature[k] == curvature_[k];
    if (!same) {
        const double last = curvature[n - 1];
        const bool terminal_same = have_terminal_ && built_ && last == terminal_curvature_ &&
                                   v == v_ && weights.q_y == weights_.q_y &&
                                   weights.q_th == weights_.q_th && weights.r == weights_.r;
        if (!terminal_same) {
            const LqrGain g = solve_path_lqr(v, last, config_.step_s, weights, &terminal_);
            have_terminal_ = g.converged;
            terminal_curvature_ = last;
            if (!g.converged) {
                built_ = false;
                return result;
            }
        }
        build(v, w_limit, weights, curvature);
    }
    x0_[0] = e_y;
    x0_[1] = e_th;

    // The parts that do depend on where the robot is.
    Vector q;        // linear part of the cost
    Vector lo, hi;   // swing limits, less what the heading does with p = 0
    // If the robot already points further off than the swing limit, no plan
    // can keep it. The limit then starts from what turning back at the full
    // rate reaches, and is the swing limit from there on. `back` is that
    // heading, step by step.
    const double turn_back = e_th > 0.0 ? -1.0 : 1.0;
    for (int i = 0; i < n; ++i) {
        q[i] = qx_[i][0] * e_y + qx_[i][1] * e_th + q0_[i];
        const double free = (fth_[i][0] * e_y + fth_[i][1] * e_th + dth_[i]) / cap_;
        double back = free;
        for (int j = 0; j <= i; ++j) back += gth_[i][j] * turn_back;
        lo[i] = std::min(-1.0, back) - free;
        hi[i] = std::max(1.0, back) - free;
    }

    // ---- The solver: a primal-dual interior point method (Mehrotra's) ----
    //
    // The limits, all written as "row . p <= bound":
    //   rows 0..n-1     p_i <= 1          rows 2n..3n-1   (T p)_k <= hi_k
    //   rows n..2n-1   -p_i <= 1          rows 3n..4n-1  -(T p)_k <= -lo_k
    // Each has a slack s > 0 (the room left) and a price y > 0 (what the cost
    // would gain if the limit gave way a little). At the answer, for every
    // limit, slack * price = 0: a limit either has room or has a price. The
    // method keeps all slacks and prices positive and walks slack * price
    // down to zero for all of them together, by Newton steps.
    const int m = 4 * n;
    std::array<double, 4 * kMaxHorizon> slack, price, d_slack, d_price, rp, rc;
    Vector p = p_;     // start from the last plan, pulled inside the limits
    Vector tp, rd, rhs, step, t_step;
    for (int i = 0; i < n; ++i) p[i] = std::clamp(p[i], -0.9, 0.9);
    const auto times_t = [&](const Vector& x, Vector& out) {
        for (int k = 0; k < n; ++k) {
            double sum = 0.0;
            for (int j = 0; j <= k; ++j) sum += gth_[k][j] * x[j];
            out[k] = sum;
        }
    };
    times_t(p, tp);
    for (int i = 0; i < n; ++i) {
        slack[i] = 1.0 - p[i];
        slack[n + i] = 1.0 + p[i];
        slack[2 * n + i] = std::max(hi[i] - tp[i], 0.1);
        slack[3 * n + i] = std::max(tp[i] - lo[i], 0.1);
    }
    for (int i = 0; i < m; ++i) price[i] = 1.0 / slack[i];

    for (int iteration = 1; iteration <= config_.max_iterations; ++iteration) {
        result.iterations = iteration;
        // How far from the answer: the cost's gradient with the prices (rd),
        // the limits (rp) and slack * price (gap).
        double worst_rd = 0.0, worst_rp = 0.0, gap = 0.0;
        for (int i = 0; i < n; ++i) {
            double sum = q[i] + price[i] - price[n + i];
            for (int j = 0; j < n; ++j) sum += cost_[i][j] * p[j];
            for (int k = i; k < n; ++k) sum += gth_[k][i] * (price[2 * n + k] - price[3 * n + k]);
            rd[i] = sum;
            rp[i] = p[i] + slack[i] - 1.0;
            rp[n + i] = -p[i] + slack[n + i] - 1.0;
            rp[2 * n + i] = tp[i] + slack[2 * n + i] - hi[i];
            rp[3 * n + i] = -tp[i] + slack[3 * n + i] + lo[i];
            worst_rd = std::max(worst_rd, std::abs(sum));
        }
        for (int i = 0; i < m; ++i) {
            worst_rp = std::max(worst_rp, std::abs(rp[i]));
            gap += slack[i] * price[i];
        }
        gap /= m;
        if (worst_rd <= config_.tolerance && worst_rp <= config_.tolerance &&
            gap <= config_.tolerance * config_.tolerance) {
            result.converged = true;
            break;
        }
        if (iteration == config_.max_iterations) break;

        // The Newton matrix: cost + (limits' rows)' * (price / slack) * rows,
        // factored once and used for both steps below.
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j <= i; ++j) factor_[i][j] = cost_[i][j];
            factor_[i][i] += price[i] / slack[i] + price[n + i] / slack[n + i];
        }
        for (int k = 0; k < n; ++k) {
            const double weight =
                price[2 * n + k] / slack[2 * n + k] + price[3 * n + k] / slack[3 * n + k];
            for (int i = 0; i <= k; ++i) {
                const double t = weight * gth_[k][i];
                for (int j = 0; j <= i; ++j) factor_[i][j] += t * gth_[k][j];
            }
        }
        for (int j = 0; j < n; ++j) {
            double diagonal = factor_[j][j];
            for (int k = 0; k < j; ++k) diagonal -= factor_[j][k] * factor_[j][k];
            diagonal = std::sqrt(std::max(diagonal, 1e-300));
            factor_[j][j] = diagonal;
            for (int i = j + 1; i < n; ++i) {
                double value = factor_[i][j];
                for (int k = 0; k < j; ++k) value -= factor_[i][k] * factor_[j][k];
                factor_[i][j] = value / diagonal;
            }
        }

        // One Newton step towards "slack * price = rc for every limit".
        // Returns how much of it can be taken before a slack or price hits 0.
        const auto newton = [&]() {
            // e_i = rc_i / slack_i - (price_i / slack_i) * rp_i, per limit
            for (int i = 0; i < n; ++i) {
                const auto e = [&](int r) { return (rc[r] - price[r] * rp[r]) / slack[r]; };
                rhs[i] = -rd[i] + e(i) - e(n + i);
                t_step[i] = e(2 * n + i) - e(3 * n + i);
            }
            for (int i = 0; i < n; ++i) {
                double sum = rhs[i];
                for (int k = i; k < n; ++k) sum += gth_[k][i] * t_step[k];
                step[i] = sum;
            }
            solve_system(step);
            times_t(step, t_step);
            double most = 1.0;
            for (int r = 0; r < m; ++r) {
                const int i = r % n;
                const double row_step = r < n ? step[i] : r < 2 * n ? -step[i]
                                      : r < 3 * n ? t_step[i] : -t_step[i];
                d_slack[r] = -rp[r] - row_step;
                d_price[r] = (-rc[r] - price[r] * d_slack[r]) / slack[r];
                if (d_slack[r] < 0.0) most = std::min(most, -slack[r] / d_slack[r]);
                if (d_price[r] < 0.0) most = std::min(most, -price[r] / d_price[r]);
            }
            return most;
        };

        // First aim straight at slack * price = 0 and see how far that gets ...
        for (int i = 0; i < m; ++i) rc[i] = slack[i] * price[i];
        const double reach = newton();
        double gap_after = 0.0;
        for (int i = 0; i < m; ++i) {
            gap_after += (slack[i] + reach * d_slack[i]) * (price[i] + reach * d_price[i]);
        }
        gap_after /= m;
        // ... then aim at a smaller, equal slack * price for all, corrected
        // for the curvature the first step showed.
        const double ratio = gap > 0.0 ? gap_after / gap : 0.0;
        const double target = ratio * ratio * ratio * gap;
        for (int i = 0; i < m; ++i) rc[i] = slack[i] * price[i] + d_slack[i] * d_price[i] - target;
        const double length = std::min(1.0, kStepBack * newton());
        for (int i = 0; i < n; ++i) p[i] += length * step[i];
        for (int i = 0; i < n; ++i) tp[i] += length * t_step[i];
        for (int i = 0; i < m; ++i) {
            slack[i] += length * d_slack[i];
            price[i] += length * d_price[i];
        }
    }
    if (result.converged) p_ = p;

    const double first = std::clamp(p_[0], -1.0, 1.0);
    result.w_rad_s = first * w_limit;
    result.at_limit = std::abs(first) >= 1.0 - 1e-6;
    return result;
}

double PathMpc::planned_w(int k) const noexcept {
    if (k < 0 || k >= n_) return 0.0;
    return std::clamp(p_[k], -1.0, 1.0) * w_limit_;
}

double PathMpc::planned_e_y(int k) const noexcept {
    if (k <= 0 || k > n_ || !built_) return x0_[0];
    double sum = fy_[k - 1][0] * x0_[0] + fy_[k - 1][1] * x0_[1] + dy_[k - 1];
    for (int j = 0; j < k; ++j) sum += gy_[k - 1][j] * std::clamp(p_[j], -1.0, 1.0);
    return sum;
}

double PathMpc::planned_e_th(int k) const noexcept {
    if (k <= 0 || k > n_ || !built_) return x0_[1];
    double sum = fth_[k - 1][0] * x0_[0] + fth_[k - 1][1] * x0_[1] + dth_[k - 1];
    for (int j = 0; j < k; ++j) sum += gth_[k - 1][j] * cap_ * std::clamp(p_[j], -1.0, 1.0);
    return sum;
}

}  // namespace tb::control
