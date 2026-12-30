#include "control/path_policy.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <memory>

namespace tb::control {

namespace {

constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;

// Reads the policy file word by word. Numbers are read with from_chars, so
// the answer does not depend on the computer's language settings.
class Words {
public:
    explicit Words(std::string_view text) : text_(text) {}

    std::string_view next() {
        while (at_ < text_.size() && is_space(text_[at_])) {
            if (text_[at_] == '\n') ++line_;
            ++at_;
        }
        const std::size_t begin = at_;
        while (at_ < text_.size() && !is_space(text_[at_])) ++at_;
        return text_.substr(begin, at_ - begin);
    }
    bool word(std::string_view expected) { return next() == expected; }
    bool number(double& value) {
        const std::string_view w = next();
        if (w.empty()) return false;
        const auto result = std::from_chars(w.data(), w.data() + w.size(), value);
        return result.ec == std::errc{} && result.ptr == w.data() + w.size() &&
               std::isfinite(value);
    }
    bool whole(int& value) {
        const std::string_view w = next();
        if (w.empty()) return false;
        const auto result = std::from_chars(w.data(), w.data() + w.size(), value);
        return result.ec == std::errc{} && result.ptr == w.data() + w.size();
    }
    int line() const { return line_; }

private:
    static bool is_space(char c) { return c == ' ' || c == '\n' || c == '\t' || c == '\r'; }
    std::string_view text_;
    std::size_t at_ = 0;
    int line_ = 1;
};

}  // namespace

PathPolicy::Input PathPolicy::make_input(double e_y_m, double e_th_rad, double curvature_here,
                                         const double* curvature, int steps,
                                         double swing_deg) noexcept {
    Input x{};
    x[0] = static_cast<float>(e_y_m / kYScaleM);
    x[1] = static_cast<float>(e_th_rad / kHeadingScaleRad);
    x[2] = static_cast<float>(curvature_here * kCurvatureScaleM);
    x[3] = static_cast<float>(curvature[0] * kCurvatureScaleM);
    for (int b = 0; b < kPreview; ++b) {
        const int from = b * steps / kPreview;
        const int to = (b + 1) * steps / kPreview;
        double sum = 0.0;
        for (int k = from; k < to; ++k) sum += curvature[k];
        x[4 + b] = static_cast<float>(to > from ? sum / (to - from) * kCurvatureScaleM : 0.0);
    }
    x[10] = static_cast<float>(swing_deg / kSwingScaleDeg);
    return x;
}

bool PathPolicy::in_range(double e_y_m, double e_th_rad, double curvature_here,
                          const double* curvature, int steps) const noexcept {
    if (!loaded()) return false;
    // "Not less than or equal" also catches a value that is not a number.
    if (!(std::abs(e_y_m) <= training_.max_e_y_m)) return false;
    if (!(std::abs(e_th_rad) <= training_.max_e_th_deg * kRadPerDeg)) return false;
    if (!(std::abs(curvature_here) <= training_.max_curvature_per_m)) return false;
    for (int k = 0; k < steps; ++k) {
        if (!(std::abs(curvature[k]) <= training_.max_curvature_per_m)) return false;
    }
    return true;
}

float PathPolicy::turn_rate_input(double e_th_rate_rad_s) const noexcept {
    const double most = 2.0 * training_.turn_limit_rad_s;
    return static_cast<float>(std::clamp(e_th_rate_rad_s, -most, most) / kTurnRateScaleRadS);
}

double PathPolicy::evaluate(const Input& input, float turn_rate) const noexcept {
    std::array<float, kMaxWidth> a{};
    std::array<float, kMaxWidth> b{};
    for (int i = 0; i < kInputs; ++i) a[i] = input[i];
    a[kInputs] = turn_rate;   // read only by a first layer that takes 12
    for (int l = 0; l < layers_; ++l) {
        const Layer& layer = layer_[l];
        for (int o = 0; o < layer.outputs; ++o) {
            float sum = layer.bias[o];
            const auto& row = layer.weight[o];
            for (int i = 0; i < layer.inputs; ++i) sum += row[i] * a[i];
            b[o] = layer.relu ? std::max(sum, 0.0F) : sum;
        }
        a = b;
    }
    return static_cast<double>(a[0]);
}

int PathPolicy::width(int layer) const noexcept {
    return layer >= 0 && layer < layers_ ? layer_[layer].outputs : 0;
}

int PathPolicy::parameters() const noexcept {
    int count = 0;
    for (int l = 0; l < layers_; ++l) count += (layer_[l].inputs + 1) * layer_[l].outputs;
    return count;
}

bool PathPolicy::parse(std::string_view text, std::string* why) {
    Words in(text);
    const auto fail = [&](const char* what) {
        if (why != nullptr) *why = std::string(what) + " (line " + std::to_string(in.line()) + ")";
        return false;
    };

    // Read into a copy, so that a file that is wrong halfway leaves this
    // policy as it was. On the heap: it is larger than is polite on a stack.
    auto next = std::make_unique<PathPolicy>();
    PolicyTraining& t = next->training_;

    int version = 0;
    if (!in.word("tb_path_policy") || !in.whole(version)) return fail("not a path policy file");
    if (version != 1) return fail("a version of the file this program does not read");

    if (!in.word("teacher")) return fail("expected 'teacher'");
    const std::string_view teacher = in.next();
    if (teacher == "lqr") t.teacher = PolicyTeacher::Lqr;
    else if (teacher == "mpc") t.teacher = PolicyTeacher::Mpc;
    else if (teacher == "dpc") t.teacher = PolicyTeacher::Dpc;
    else return fail("the teacher is lqr, mpc or dpc");

    const auto value = [&](std::string_view name, double& into) {
        return in.word(name) && in.number(into);
    };
    if (!value("speed_m_s", t.speed_m_s) || !(t.speed_m_s > 0.0)) return fail("speed_m_s");
    if (!value("turn_limit_rad_s", t.turn_limit_rad_s) || !(t.turn_limit_rad_s > 0.0)) {
        return fail("turn_limit_rad_s");
    }
    if (!value("y_tolerance_m", t.y_tolerance_m) || !(t.y_tolerance_m > 0.0)) {
        return fail("y_tolerance_m");
    }
    if (!value("heading_tolerance_deg", t.heading_tolerance_deg) ||
        !(t.heading_tolerance_deg > 0.0)) {
        return fail("heading_tolerance_deg");
    }
    if (!in.word("horizon") || !in.whole(t.horizon) || t.horizon < kPreview) return fail("horizon");
    if (!value("step_s", t.step_s) || !(t.step_s > 0.0)) return fail("step_s");
    if (!value("max_e_y_m", t.max_e_y_m) || !(t.max_e_y_m > 0.0)) return fail("max_e_y_m");
    if (!value("max_e_th_deg", t.max_e_th_deg) || !(t.max_e_th_deg > 0.0)) {
        return fail("max_e_th_deg");
    }
    if (!value("max_curvature_per_m", t.max_curvature_per_m) || t.max_curvature_per_m < 0.0) {
        return fail("max_curvature_per_m");
    }
    if (!in.word("swing_deg") || !in.number(t.min_swing_deg) || !in.number(t.max_swing_deg) ||
        !(t.min_swing_deg > 0.0) || t.max_swing_deg < t.min_swing_deg) {
        return fail("swing_deg");
    }

    int layers = 0;
    if (!in.word("layers") || !in.whole(layers)) return fail("expected 'layers'");
    if (layers < 1 || layers > kMaxLayers) return fail("more layers than this program holds, or none");
    int inputs = kInputs;
    for (int l = 0; l < layers; ++l) {
        Layer& layer = next->layer_[l];
        if (!in.word("layer") || !in.whole(layer.inputs) || !in.whole(layer.outputs)) {
            return fail("expected 'layer INPUTS OUTPUTS relu|linear'");
        }
        const std::string_view kind = in.next();
        if (kind == "relu") layer.relu = true;
        else if (kind == "linear") layer.relu = false;
        else return fail("a layer is relu or linear");
        // Only a network trained through a model of the robot may take the
        // twelfth input: the copies were never shown it.
        const bool twelve = l == 0 && t.teacher == PolicyTeacher::Dpc && layer.inputs == kInputs + 1;
        if (layer.inputs != inputs && !twelve) {
            return fail("a layer's inputs are not the layer before's outputs");
        }
        if (layer.outputs < 1 || layer.outputs > kMaxWidth) {
            return fail("a layer wider than this program holds, or empty");
        }
        for (int o = 0; o < layer.outputs; ++o) {
            for (int i = 0; i < layer.inputs; ++i) {
                double w = 0.0;
                if (!in.number(w)) return fail("a weight is missing or is not a number");
                layer.weight[o][i] = static_cast<float>(w);
            }
        }
        for (int o = 0; o < layer.outputs; ++o) {
            double b = 0.0;
            if (!in.number(b)) return fail("a bias is missing or is not a number");
            layer.bias[o] = static_cast<float>(b);
        }
        inputs = layer.outputs;
    }
    if (inputs != 1) return fail("the last layer must give one number");
    if (next->layer_[layers - 1].relu) return fail("the last layer must be linear");
    if (!in.word("end")) return fail("expected 'end': the file is cut short or has too many numbers");
    next->layers_ = layers;
    *this = *next;
    return true;
}

bool PathPolicy::load_file(const char* file, std::string* why) {
    std::FILE* f = std::fopen(file, "rb");
    if (f == nullptr) {
        if (why != nullptr) *why = "cannot open the file";
        return false;
    }
    std::string text;
    char buffer[4096];
    constexpr std::size_t kMost = 4U << 20;   // far more than the largest network held here
    for (;;) {
        const std::size_t got = std::fread(buffer, 1, sizeof buffer, f);
        text.append(buffer, got);
        if (got < sizeof buffer || text.size() > kMost) break;
    }
    std::fclose(f);
    if (text.size() > kMost) {
        if (why != nullptr) *why = "the file is too large to be a path policy";
        return false;
    }
    return parse(text, why);
}

}  // namespace tb::control
