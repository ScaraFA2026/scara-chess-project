#include "core_cpp/kinematics.h"
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

static bool number(const char *text, double &value) {
    char *end = nullptr; errno = 0; value = std::strtod(text,&end);
    return end != text && *end == '\0' && errno != ERANGE && std::isfinite(value);
}
int main(int argc, char **argv) {
    if (argc != 17 && argc != 16) {
        std::cerr << "usage: scara_ik inverse|forward L0 L1 tool_x tool_y frame_x frame_y frame_yaw q0_min q0_max q1_min q1_max min_sin x|q0 y|q1 [elbow_sign]\n";
        return 2;
    }
    double v[15] = {};
    for (int i=2;i<argc;++i) if (!number(argv[i],v[i-2])) {
        std::cerr << "invalid numeric argument\n"; return 2;
    }
    scara::Geometry g{v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11]};
    scara::Error error = scara::Error::invalid;
    std::cout << std::setprecision(17);
    if (std::string(argv[1]) == "inverse" && argc == 17 && (v[14] == 1 || v[14] == -1)) {
        scara::Angles q;
        error = scara::inverse(g,{v[12],v[13]},static_cast<int>(v[14]),q);
        if (error == scara::Error::none)
            std::cout << "{\"joint0_rad\":" << q.joint0_rad << ",\"joint1_rad\":" << q.joint1_rad << "}\n";
    } else if (std::string(argv[1]) == "forward" && argc == 16) {
        scara::Point point;
        error = scara::forward(g,{v[12],v[13]},point);
        if (error == scara::Error::none)
            std::cout << "{\"x_mm\":" << point.x_mm << ",\"y_mm\":" << point.y_mm << "}\n";
    }
    if (error != scara::Error::none) { std::cerr << scara::error_name(error) << '\n'; return 2; }
    return 0;
}
