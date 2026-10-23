#include "core_cpp/kinematics.h"
#include <algorithm>
#include <cmath>

namespace scara {
constexpr double pi = 3.1415926535897932384626433832795;
bool valid(const Geometry &g) {
    const double v[] = {g.link0_mm,g.link1_mm,g.tool_x_mm,g.tool_y_mm,
        g.frame_x_mm,g.frame_y_mm,g.frame_yaw_rad,g.joint0_min_rad,g.joint0_max_rad,
        g.joint1_min_rad,g.joint1_max_rad,g.min_singularity_sine};
    for (double x : v) if (!std::isfinite(x)) return false;
    const double second = std::hypot(g.link1_mm + g.tool_x_mm, g.tool_y_mm);
    return g.link0_mm > 0 && g.link1_mm > 0 &&
        std::isfinite(second) && second > 0 &&
        g.joint0_min_rad < g.joint0_max_rad && g.joint1_min_rad < g.joint1_max_rad &&
        g.min_singularity_sine > 0 && g.min_singularity_sine < 1;
}
const char *error_name(Error error) {
    switch (error) {
    case Error::none: return "ok";
    case Error::not_configured: return "not_configured";
    case Error::invalid: return "invalid";
    case Error::unreachable: return "unreachable";
    case Error::singular: return "singular";
    case Error::joint_limit: return "joint_limit";
    }
    return "invalid";
}
static bool within(double q, double lo, double hi) { return q >= lo && q <= hi; }
static bool equivalent_within(double q, double lo, double hi, double &result) {
    // Roundoff allowance only; clamp accepted numerical boundary noise to the
    // configured limit rather than transmitting an out-of-range angle.
    constexpr double roundoff = 1e-12;
    const double first = std::ceil((lo - q - roundoff) / (2*pi));
    const double last = std::floor((hi - q + roundoff) / (2*pi));
    if (first > last) return false;
    // Choose the equivalent with smallest absolute angle, deterministically.
    const double preferred = std::round(-q / (2*pi));
    result = q + 2*pi*std::max(first, std::min(last, preferred));
    if (!std::isfinite(result) || result < lo-roundoff || result > hi+roundoff) return false;
    result = std::max(lo,std::min(hi,result));
    return true;
}
Error forward(const Geometry &g, Angles q, Point &point) {
    point = {};
    if (!valid(g)) return Error::not_configured;
    if (!std::isfinite(q.joint0_rad) || !std::isfinite(q.joint1_rad)) return Error::invalid;
    if (!within(q.joint0_rad,g.joint0_min_rad,g.joint0_max_rad) ||
        !within(q.joint1_rad,g.joint1_min_rad,g.joint1_max_rad)) return Error::joint_limit;
    double a = q.joint0_rad, b = a + q.joint1_rad;
    double x = g.link0_mm*std::cos(a) + (g.link1_mm+g.tool_x_mm)*std::cos(b) - g.tool_y_mm*std::sin(b);
    double y = g.link0_mm*std::sin(a) + (g.link1_mm+g.tool_x_mm)*std::sin(b) + g.tool_y_mm*std::cos(b);
    x -= g.frame_x_mm; y -= g.frame_y_mm;
    point = {std::cos(g.frame_yaw_rad)*x + std::sin(g.frame_yaw_rad)*y,
             -std::sin(g.frame_yaw_rad)*x + std::cos(g.frame_yaw_rad)*y};
    if (!std::isfinite(point.x_mm) || !std::isfinite(point.y_mm)) { point = {}; return Error::invalid; }
    return Error::none;
}
Error inverse(const Geometry &g, Point point, int elbow_sign, Angles &q) {
    q = {};
    if (!valid(g)) return Error::not_configured;
    if (!std::isfinite(point.x_mm) || !std::isfinite(point.y_mm) ||
        (elbow_sign != 1 && elbow_sign != -1)) return Error::invalid;
    const double x = g.frame_x_mm + std::cos(g.frame_yaw_rad)*point.x_mm - std::sin(g.frame_yaw_rad)*point.y_mm;
    const double y = g.frame_y_mm + std::sin(g.frame_yaw_rad)*point.x_mm + std::cos(g.frame_yaw_rad)*point.y_mm;
    const double second = std::hypot(g.link1_mm + g.tool_x_mm, g.tool_y_mm);
    const double phase = std::atan2(g.tool_y_mm, g.link1_mm + g.tool_x_mm);
    const double r = std::hypot(x,y), scale = std::max({r,g.link0_mm,second});
    const double l0 = g.link0_mm/scale, l1 = second/scale, rn = r/scale;
    double c = (rn*rn - l0*l0 - l1*l1)/(2*l0*l1);
    if (!std::isfinite(c)) return Error::invalid;
    if (c < -1.0-1e-12 || c > 1.0+1e-12) return Error::unreachable;
    c = std::max(-1.0,std::min(1.0,c));
    const double s = elbow_sign*std::sqrt(std::max(0.0,1-c*c));
    if (std::abs(s) < g.min_singularity_sine) return Error::singular;
    const double effective_elbow = std::atan2(s,c);
    const double base = std::atan2(y,x) - std::atan2(second*s,g.link0_mm+second*c);
    Angles candidate;
    if (!equivalent_within(base,g.joint0_min_rad,g.joint0_max_rad,candidate.joint0_rad) ||
        !equivalent_within(effective_elbow-phase,g.joint1_min_rad,g.joint1_max_rad,candidate.joint1_rad))
        return Error::joint_limit;
    // Large equivalent turns may lose the intended phase in floating point.
    // Check the resulting endpoint in scaled robot coordinates before claiming
    // success; no arbitrary physical limit is imposed on configured geometry.
    const double a = candidate.joint0_rad;
    const double b = a + candidate.joint1_rad;
    // Match forward's explicit tool vector: adding phase to a huge angle can
    // lose it and make an algebraically equivalent residual falsely pass.
    const double tx = (g.link1_mm + g.tool_x_mm)/scale, ty = g.tool_y_mm/scale;
    const double dx = l0*std::cos(a) + tx*std::cos(b) - ty*std::sin(b) - x/scale;
    const double dy = l0*std::sin(a) + tx*std::sin(b) + ty*std::cos(b) - y/scale;
    const double residual = std::hypot(dx,dy);
    if (!std::isfinite(residual) || residual > 1e-10) return Error::invalid;
    q = candidate;
    return Error::none;
}
}
