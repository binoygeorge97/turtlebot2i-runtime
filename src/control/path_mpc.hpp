// path_mpc.hpp
//
// Model predictive control (MPC) for following a path: the same model and the
// same cost as the LQR in control/path_follower.hpp, but planned over the
// next few seconds with the robot's limits written into the plan.
//
// Why. LQR answers "which turn rate makes the cost smallest" as if any turn
// rate could be had. This base has 6.2 deg/s. The follower clips what LQR
// asks for, and LQR never learns that it was clipped. MPC asks the same
// question with the limits as part of it:
//
//   choose the turn rates w_0 .. w_N-1 for the next N steps of h seconds
//   so that   sum of ( q_y e_y^2 + q_th e_th^2 + r u^2 ) h  +  the rest
//   is as small as possible, where
//     the errors follow the model     x_k+1 = A_k x_k + B_k u_k,  x = [e_y, e_th]
//     u_k = w_k - v * curvature_k     (turn rate on top of what the path needs)
//     |w_k| <= the turn rate there is                          (never broken)
//     |e_th| <= max_swing            (the nose stays this close to the path's
//                                     direction)
//
// Only w_0 is sent to the wheels. One packet later the whole plan is made
// again from where the robot then is. That is all "receding horizon" means.
//
// "The rest" is what the drive costs after the horizon. It is priced with
// LQR's own cost-to-go, x_N' P x_N, P from the same Riccati equation. So when
// no limit is in the way, MPC and LQR give the same turn rate, to the last
// digit the solver reaches: MPC is LQR that knows the limits. The tests
// check that.
//
// What the plan can see that LQR cannot:
//   * the turn rate limit: it starts turning back in time instead of
//     running into the limit;
//   * the swing limit: "never point more than 15 degrees off the path" is
//     a line in the plan, not a side effect of the weights;
//   * the path ahead: curvature_k is the path's curvature where the robot
//     will be at step k, so an arc that begins in 3 s is already in the
//     plan, with less turn rate to spare on its inner side.
//
// The problem is a quadratic program (QP): a quadratic cost, linear limits.
// It is written in the turn rates alone (the errors are replaced by what the
// model says they will be, "condensing"), which leaves N unknowns and 4 N
// limits, and it is solved here, with no library, by a primal-dual interior
// point method (Mehrotra's predictor-corrector, the method inside most QP
// solvers used for MPC). Each iteration factors one N by N matrix; it takes
// about ten of them whatever the weights and however many limits are in the
// way, which is why this method was chosen for a control loop. No memory is
// allocated, every loop has a fixed bound, and the solver stops after
// max_iterations whatever happens. If it has not converged by then the
// caller is told, and uses the LQR law for that packet.
//
// The turn rate limit can always be kept. The swing limit cannot, if the
// robot already points further off than that, and a problem with no answer
// is the one thing a solver in a control loop must never be given. So the
// swing limit starts from what turning back at the full rate can reach, and
// is max_swing from there on.
//
// Pure: no I/O, no clock.

#pragma once

#include <array>
#include <cstddef>

#include "control/path_lqr.hpp"

namespace tb::control {

struct MpcConfig {
    int horizon = 30;              // steps planned ahead (N), at most kMaxHorizon
    double step_s = 0.2;           // length of one planned step (h): 30 * 0.2 = 6 s
    double max_swing_deg = 40.0;   // heading may differ from the path's direction by this
    int max_iterations = 30;       // the solver stops here, converged or not
    double tolerance = 1.0e-4;     // of a turn rate, as a share of the limit
};

struct MpcResult {
    double w_rad_s = 0.0;     // the first turn rate of the plan: the one to send
    int iterations = 0;
    bool converged = false;
    bool at_limit = false;    // the plan's first turn rate is the most there is
};

class PathMpc {
public:
    static constexpr int kMaxHorizon = 64;

    explicit PathMpc(MpcConfig config = {}) noexcept;

    const MpcConfig& config() const noexcept { return config_; }
    // False (and nothing changes) for a value this class does not plan with.
    bool set_max_swing_deg(double degrees) noexcept;

    // Forget the last plan. Called when a new path begins.
    void reset() noexcept;

    // Plan from the errors now. `curvature` has one entry per planned step:
    // the path's curvature where the robot will be during that step.
    MpcResult solve(double e_y_m, double e_th_rad, double v_m_s, double w_limit_rad_s,
                    const LqrWeights& weights, const double* curvature) noexcept;

    // The last plan, for logs, plots and tests. k = 0 .. horizon-1 for the
    // turn rate; k = 0 .. horizon for the errors (k = 0 is now).
    int horizon() const noexcept { return n_; }
    double planned_w(int k) const noexcept;
    double planned_e_y(int k) const noexcept;
    double planned_e_th(int k) const noexcept;

private:
    using Vector = std::array<double, kMaxHorizon>;
    using Matrix = std::array<Vector, kMaxHorizon>;

    void build(double v, double w_limit, const LqrWeights& weights, const double* curvature) noexcept;
    void solve_system(Vector& x) const noexcept;

    MpcConfig config_;
    int n_ = 0;

    // What the matrices below were built for. They are built again only when
    // one of these changes.
    bool built_ = false;
    double v_ = 0.0;
    double w_limit_ = 0.0;
    LqrWeights weights_{};
    double cap_ = 0.0;
    Vector curvature_{};
    double terminal_curvature_ = 0.0;
    bool have_terminal_ = false;
    LqrCostToGo terminal_{};

    // The model over the horizon, with p_j = w_j / w_limit as the unknowns:
    //   e_y(k+1)  = fy_[k]  . x0 + dy_[k]  + sum_j gy_[k][j]  p_j
    //   e_th(k+1) = fth_[k] . x0 + dth_[k] + sum_j gth_[k][j] p_j * swing limit
    // (gth_ is kept as a share of the swing limit: it is the matrix T of the
    // swing limits, |free part + T p| <= 1.)
    Matrix gy_{};
    Matrix gth_{};
    std::array<std::array<double, 2>, kMaxHorizon> fy_{};
    std::array<std::array<double, 2>, kMaxHorizon> fth_{};
    Vector dy_{};
    Vector dth_{};

    // The cost: 1/2 p' P p + (qx_ x0 + q0_)' p, scaled so that the turn rate's
    // own part of P is the identity.
    Matrix cost_{};
    std::array<std::array<double, 2>, kMaxHorizon> qx_{};
    Vector q0_{};
    Matrix factor_{};     // the solver's work space: the Newton matrix, factored

    Vector p_{};          // the last plan: turn rates / limit
    // Where the last plan started.
    double x0_[2] = {0.0, 0.0};
};

}  // namespace tb::control
