// path_lqr.hpp
//
// The LQR gain for following a path. The model, and what the gain is used
// for, are described in control/path_follower.hpp.

#pragma once

namespace tb::control {

struct LqrWeights {
    double q_y = 0.0;    // per m^2
    double q_th = 0.0;   // per rad^2
    double r = 1.0;      // per (rad/s)^2
};

struct LqrGain {
    double k_y = 0.0;    // (rad/s) per m
    double k_th = 0.0;   // (rad/s) per rad
    int iterations = 0;
    bool converged = false;
};

// What the rest of the drive costs from an error of [e_y, e_th] on, when the
// LQR law is followed for ever: [e_y e_th] P [e_y e_th]'. P is the matrix the
// Riccati iteration settles on. MPC uses it to price what lies beyond its
// horizon (control/path_mpc.hpp).
struct LqrCostToGo {
    double p11 = 0.0;
    double p12 = 0.0;
    double p22 = 0.0;
};

// Discrete-time LQR for one control step of dt_s: the model is sampled, and
// the Riccati equation iterated until it stops changing.
LqrGain solve_path_lqr(double v_m_s, double curvature_per_m, double dt_s,
                       const LqrWeights& weights, LqrCostToGo* cost_to_go = nullptr) noexcept;

// The continuous-time answer, in closed form. Used to check the iteration.
LqrGain path_lqr_closed_form(double v_m_s, double curvature_per_m,
                             const LqrWeights& weights) noexcept;

}  // namespace tb::control
