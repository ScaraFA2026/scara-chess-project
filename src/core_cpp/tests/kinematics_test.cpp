#include "core_cpp/kinematics.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <cstdint>

#define CHECK(x) do { if (!(x)) { std::cerr << "failure at line " << __LINE__ << ": " #x "\n"; std::exit(1); } } while(0)
int main() {
    using namespace scara;
    constexpr double pi=3.14159265358979323846;
    Geometry missing; Angles q; Point p;
    CHECK(inverse(missing,{0,0},1,q)==Error::not_configured);
    CHECK(std::isnan(q.joint0_rad));
    // Synthetic geometry is a test fixture, never a hardware default.
    Geometry g{200,150,0,0,0,0,0,-pi,pi,-pi,pi,0.001};
    CHECK(valid(g));
    CHECK(forward(g,{0,pi/2},p)==Error::none);
    CHECK(std::abs(p.x_mm-200)<1e-10 && std::abs(p.y_mm-150)<1e-10);
    CHECK(inverse(g,p,1,q)==Error::none);
    CHECK(std::abs(q.joint0_rad)<1e-10 && std::abs(q.joint1_rad-pi/2)<1e-10);
    CHECK(inverse(g,{400,0},1,q)==Error::unreachable);
    CHECK(inverse(g,{0,0},1,q)==Error::unreachable);
    CHECK(inverse(g,{350,0},1,q)==Error::singular);
    CHECK(inverse(g,{50,0},1,q)==Error::singular);
    CHECK(inverse(g,{std::numeric_limits<double>::infinity(),0},1,q)==Error::invalid);
    CHECK(inverse(g,{250,100},0,q)==Error::invalid);
    CHECK(forward(g,{0,std::numeric_limits<double>::quiet_NaN()},p)==Error::invalid);
    CHECK(std::isnan(p.x_mm));
    Geometry limited=g; limited.joint1_max_rad=0.1;
    CHECK(inverse(limited,{200,150},1,q)==Error::joint_limit);
    CHECK(forward(limited,{0,pi/2},p)==Error::joint_limit);
    Geometry transformed=g;
    transformed.tool_x_mm=12; transformed.tool_y_mm=-7;
    transformed.frame_x_mm=30; transformed.frame_y_mm=-40; transformed.frame_yaw_rad=0.4;
    unsigned roundtrips=0;
    for(double a=-2.5;a<2.6;a+=0.31) for(double b=-2.5;b<2.6;b+=0.29) {
        CHECK(forward(transformed,{a,b},p)==Error::none);
        const double phase=std::atan2(transformed.tool_y_mm,transformed.link1_mm+transformed.tool_x_mm);
        int elbow=std::sin(b+phase)>0?1:-1;
        CHECK(inverse(transformed,p,elbow,q)==Error::none);
        Point actual; CHECK(forward(transformed,q,actual)==Error::none);
        CHECK(std::hypot(actual.x_mm-p.x_mm,actual.y_mm-p.y_mm)<1e-8);
        ++roundtrips;
    }
    Geometry wrap=g; wrap.joint0_min_rad=0; wrap.joint0_max_rad=2*pi;
    CHECK(inverse(wrap,{200,150},1,q)==Error::none);
    CHECK(q.joint0_rad>=0 && q.joint0_rad<1e-10);
    CHECK(forward(wrap,{5.5,1},p)==Error::none);
    CHECK(inverse(wrap,p,1,q)==Error::none);
    CHECK(std::abs(q.joint0_rad-5.5)<1e-10);
    Geometry enormous=g;enormous.link1_mm=std::numeric_limits<double>::max();
    enormous.tool_x_mm=enormous.link1_mm;
    CHECK(!valid(enormous));
    Geometry lost_phase=g;lost_phase.joint0_min_rad=1e16;lost_phase.joint0_max_rad=1e16+100;
    CHECK(inverse(lost_phase,{200,150},1,q)==Error::invalid);
    CHECK(std::isnan(q.joint0_rad));
    // At extreme equivalent turns, adding the tool phase may round away.
    // The residual must agree with forward's explicit tool-vector endpoint.
    Geometry lost_tool_phase{2,std::cos(.4),0,std::sin(.4),0,0,0,
        1e16,1e16+100,-4,4,.001};
    CHECK(inverse(lost_tool_phase,{-1.7007267796012353,.665538184448227},1,q)==Error::invalid);
    CHECK(std::isnan(q.joint0_rad)&&std::isnan(q.joint1_rad));
    // Deterministic property sampling changes dimensions, frame, tool, angles,
    // branch and overall length scale without introducing hardware defaults.
    uint32_t seed=0x21c4d02a;
    auto unit=[&](){seed=1664525U*seed+1013904223U;return static_cast<double>(seed)/4294967296.0;};
    for(unsigned n=0;n<2000;++n) {
        const double scale=std::pow(10.0,6*unit()-3);
        Geometry test{(100+200*unit())*scale,(100+200*unit())*scale,
                      (80*unit()-40)*scale,(80*unit()-40)*scale,
                      (200*unit()-100)*scale,(200*unit()-100)*scale,
                      6*unit()-3,-4*pi,4*pi,-4*pi,4*pi,0.001};
        const Angles original{6*unit()-3,6*unit()-3};
        const double phase=std::atan2(test.tool_y_mm,test.link1_mm+test.tool_x_mm);
        const double elbow=std::sin(original.joint1_rad+phase);
        if(std::abs(elbow)<test.min_singularity_sine)continue;
        CHECK(forward(test,original,p)==Error::none);
        CHECK(inverse(test,p,elbow>0?1:-1,q)==Error::none);
        Point actual;CHECK(forward(test,q,actual)==Error::none);
        CHECK(std::hypot(actual.x_mm-p.x_mm,actual.y_mm-p.y_mm)<1e-7*scale);
        ++roundtrips;
    }
    g.link0_mm=0; CHECK(!valid(g));
    std::cout << "kinematics: limits, singularities, frames, tool offset, " << roundtrips << " round trips passed\n";
}
