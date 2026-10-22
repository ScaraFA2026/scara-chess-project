#ifndef CORE_CPP_KINEMATICS_H
#define CORE_CPP_KINEMATICS_H
#include <limits>

namespace scara {
constexpr double unset = std::numeric_limits<double>::quiet_NaN();
struct Geometry {
    double link0_mm = unset, link1_mm = unset;
    // Tool vector relative to the elbow-to-wrist link, rotated by q0 + q1.
    double tool_x_mm = unset, tool_y_mm = unset;
    // Input frame points are rotated by frame_yaw then translated into robot XY.
    double frame_x_mm = unset, frame_y_mm = unset, frame_yaw_rad = unset;
    double joint0_min_rad = unset, joint0_max_rad = unset;
    double joint1_min_rad = unset, joint1_max_rad = unset;
    // Explicit software exclusion around kinematic singularities, in (0,1).
    double min_singularity_sine = unset;
};
struct Angles { double joint0_rad = unset, joint1_rad = unset; };
struct Point { double x_mm = unset, y_mm = unset; };
enum class Error { none, not_configured, invalid, unreachable, singular, joint_limit };
bool valid(const Geometry &g);
const char *error_name(Error error);
Error forward(const Geometry &g, Angles q, Point &point);
// elbow_sign is +1 or -1; no silent branch changes. Endpoint checks are not
// collision detection or a proof that a swept trajectory is safe.
Error inverse(const Geometry &g, Point point, int elbow_sign, Angles &q);
}
#endif
