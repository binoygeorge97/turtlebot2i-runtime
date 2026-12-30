// path_policy.hpp
//
// A small neural network that steers along a path in place of LQR or MPC,
// trained to give the turn rate they would give ("imitation learning", or
// "behaviour cloning": the controller that is copied is the teacher, the
// network the student).
//
// Why. MPC works out a plan of 30 turn rates on every packet to send one of
// them. But the turn rate it sends is a fixed function of what it was given:
// the two errors, the path's bends ahead and the swing limit. A function can
// be learned. The network is that function written as a few hundred
// multiplications, so it costs microseconds where the plan costs a
// millisecond, and the same code runs a copy of LQR, of MPC, or later of
// something trained another way.
//
// The network is a plain feed-forward one (a "multi-layer perceptron"):
//
//   h1 = relu(W1 x  + b1)        relu(z) = max(z, 0)
//   h2 = relu(W2 h1 + b2)
//   y  = W3 h2 + b3              one number: turn rate / the turn rate there is
//
// relu is not an arbitrary choice. The answer of an MPC with a quadratic cost
// and linear limits is known to be piecewise linear in where the robot is
// (flat where a limit holds, sloped between), and a relu network is exactly
// a piecewise linear function.
//
// What it is given (PolicyInput, kInputs numbers, each scaled to be of order 1):
//
//   0     sideways error                      / 0.05 m
//   1     heading error                       / 0.25 rad
//   2     the path's curvature here           * 0.5 m   (what LQR goes by)
//   3     its curvature in MPC's first step   * 0.5 m   (what MPC's first turn rate
//                                                        rides on: it differs from
//                                                        "here" just before a joint)
//   4-9   the path's mean curvature in each sixth of what MPC plans over
//         (each second of its 6 s)            * 0.5 m
//   10    the swing limit                     / 40 degrees   (1 for a copy of LQR)
//
// These are the things the teacher's answer depends on. With the weights,
// the speed and the turn rate limit they were trained with, which the file
// records and PathFollower checks before it lets a network steer.
//
// A controller trained another way: "teacher dpc". The same network, but no
// controller was copied. It was trained by driving a model of the robot that
// was fitted to the robot's own logs, with the cost and the limits of MPC
// charged on every drive and traced back to the weights (differentiable
// predictive control; python/dpc, docs/dpc.md). It is given the swing limit
// like a copy of MPC, and it may have a twelfth input:
//
//   11    how fast the heading error is changing  / 0.1 rad/s
//         (the turn rate the follower measures from the gyro heading, less
//         what the path's own curve needs; clipped to twice the turn rate
//         there is)
//
// The model it was trained through turns late, and the heading error's rate
// says how much turning is still on its way. In simulation the network does
// as well without it (docs/dpc.md): models/path_policy_dpc.txt has the eleven
// inputs, models/dpc_turn_rate/ the twelve. A file whose first layer takes
// 12 numbers is such a network; only "teacher dpc" may be one.
//
// What it cannot do, and what is done about it:
//   * It is only a copy. Where the teacher's answer is never broken (MPC's
//     turn rate limit) the follower clips the network's, as it clips LQR's.
//     Where the teacher's answer is a promise about the future (MPC's swing
//     limit) the network keeps it only as well as it copies. The tests and
//     the README say how well.
//   * It knows nothing outside what it was trained on. The file records that
//     range, in_range() says whether an input is inside it, and outside it
//     the follower steers that packet by the LQR law and counts it.
//   * Every stop of the drive program is decided elsewhere and is unchanged.
//
// The file is text, written by python/train_path_policy.py:
//
//   tb_path_policy 1
//   teacher mpc                    (or lqr, or dpc)
//   speed_m_s 0.0375               what it was trained for ...
//   turn_limit_rad_s 0.108696
//   y_tolerance_m 0.02
//   heading_tolerance_deg 20
//   horizon 30
//   step_s 0.2
//   max_e_y_m 0.3                  ... and the range it was trained on
//   max_e_th_deg 60
//   max_curvature_per_m 1.75
//   swing_deg 5 40
//   layers 3
//   layer 11 32 relu               inputs, outputs, relu or linear
//                                  (the first layer of a dpc network may take 12)
//   <32 rows of 11 weights>
//   <1 row of 32 biases>
//   layer 32 32 relu
//   ...
//   layer 32 1 linear
//   ...
//   end
//
// evaluate() allocates nothing and has fixed loop bounds. parse() and
// load_file() are for start-up, not for the control loop.

#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <string_view>

namespace tb::control {

// Lqr, Mpc: the controller the network was trained to copy. Dpc: none was
// copied; it was trained by driving a model of the robot.
enum class PolicyTeacher : unsigned char { Lqr, Mpc, Dpc };

// What the network was trained for and on. Everything here is written in the
// policy file.
struct PolicyTraining {
    PolicyTeacher teacher = PolicyTeacher::Lqr;
    double speed_m_s = 0.0;
    double turn_limit_rad_s = 0.0;
    double y_tolerance_m = 0.0;
    double heading_tolerance_deg = 0.0;
    int horizon = 0;            // steps of step_s the curvature ahead is taken over
    double step_s = 0.0;
    double max_e_y_m = 0.0;     // the range of inputs it has seen
    double max_e_th_deg = 0.0;
    double max_curvature_per_m = 0.0;
    double min_swing_deg = 0.0;
    double max_swing_deg = 0.0;
};

class PathPolicy {
public:
    static constexpr int kInputs = 11;
    static constexpr int kPreview = 6;     // of the kInputs: the curvature ahead
    static constexpr int kMaxWidth = 64;
    static constexpr int kMaxLayers = 4;

    using Input = std::array<float, kInputs>;

    // The scales of the inputs (see the top of this file).
    static constexpr double kYScaleM = 0.05;
    static constexpr double kHeadingScaleRad = 0.25;
    static constexpr double kCurvatureScaleM = 0.5;
    static constexpr double kSwingScaleDeg = 40.0;
    static constexpr double kTurnRateScaleRadS = 0.1;   // of the twelfth input

    // The network's input from what the follower knows. `curvature` has
    // `steps` entries: the path's curvature where the robot will be during
    // each planned step, as PathMpc::solve takes it. steps >= kPreview.
    static Input make_input(double e_y_m, double e_th_rad, double curvature_here,
                            const double* curvature, int steps, double swing_deg) noexcept;

    // Reads a policy from text. On failure nothing changes, and `why` (if
    // given) says what was wrong.
    bool parse(std::string_view text, std::string* why = nullptr);
    bool load_file(const char* file, std::string* why = nullptr);

    bool loaded() const noexcept { return layers_ > 0; }
    const PolicyTraining& training() const noexcept { return training_; }
    int layers() const noexcept { return layers_; }
    // Whether it takes the twelfth input (see the top of this file), and
    // that input from how fast the heading error is changing.
    bool uses_turn_rate() const noexcept { return layers_ > 0 && layer_[0].inputs > kInputs; }
    float turn_rate_input(double e_th_rate_rad_s) const noexcept;
    int width(int layer) const noexcept;   // outputs of that layer
    int parameters() const noexcept;       // weights and biases in all

    // Whether the network has seen inputs like this one. (The swing limit and
    // the settings are checked once per path by the follower, not here.)
    bool in_range(double e_y_m, double e_th_rad, double curvature_here, const double* curvature,
                  int steps) const noexcept;

    // The turn rate as a share of the turn rate limit. Not clipped: the
    // caller clips, and checks that it is a number. `turn_rate` is the
    // twelfth input, from turn_rate_input(); a network without one ignores it.
    double evaluate(const Input& input, float turn_rate = 0.0F) const noexcept;

private:
    struct Layer {
        int inputs = 0;
        int outputs = 0;
        bool relu = false;
        // weight[o][i]: from input i to output o.
        std::array<std::array<float, kMaxWidth>, kMaxWidth> weight{};
        std::array<float, kMaxWidth> bias{};
    };

    PolicyTraining training_{};
    int layers_ = 0;
    std::array<Layer, kMaxLayers> layer_{};
};

}  // namespace tb::control
