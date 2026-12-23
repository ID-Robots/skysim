#pragma once
// ArduPlane quadplane (TASK-3860): four lift motors, one forward motor, control surfaces and a
// wing -> body wrench (FRD), beside the X quad of quad.h.
//
// The airframe is the one ArduPilot's own `--model quadplane` flies, so quadplane.parm's gains and
// speeds fit it: servo outputs, mass, motors and aerodynamic coefficients are the reference
// numbers of libraries/SITL (GPL-3.0, as this repo), cited file:line at Copter-4.7.0, the tag
// docs/PROTOCOL.md pins. Where this model departs from the reference it says so.
#include <array>
#include <cstddef>
#include <cstdint>

#include "vehicle/quad.h"

namespace skysim::vehicle {

// 0-based servo outputs of an ArduPlane quadplane, as its defaults (quadplane.parm sets none)
// assign them: surfaces and throttle on 1-4 (ArduPlane/Parameters.cpp:1347-1350), motors 1-4 on
// 5-8 (ArduPlane/quadplane.cpp:670; SIM_QuadPlane.cpp:30,101). 9 and up are free: a gimbal keeps
// outputs 10 and 11 (gimbal.h).
inline constexpr size_t kAileronOutput = 0;
inline constexpr size_t kElevatorOutput = 1;
inline constexpr size_t kThrottleOutput = 2;
inline constexpr size_t kRudderOutput = 3;
inline constexpr size_t kLiftOutput = 4; // the first of four, in quad.cpp's X order

struct QuadPlaneParams {
    // 3.0 kg frame (SIM_Frame.h:85) x 1.5 for the plane's parts (SIM_QuadPlane.cpp:107).
    double mass_kg = 4.5;
    // Of the frame: 50 % of its 3.0 kg on a ring half of 0.35 m in radius (SIM_Frame.cpp:636-640).
    std::array<double, 3> inertia_diag{0.02296875, 0.02296875, 0.0459375};
    // Collision box: the wing span (SIM_Plane.h:52) wide, 0.1 m from the ground to the centre
    // (frame_height, SIM_Plane.cpp:48). The reference has no length; 1 m is ours.
    std::array<double, 3> half_extents{0.5, 0.94, 0.1};

    // Lift motors (SIM_Motor.cpp:204-218). Thrust = 0.5 rho A (v_out^2 - v_in^2), with A and the
    // full-throttle v_out worked out by SIM_Frame.cpp:605-617 from the reference test of
    // SIM_Frame.h:85-108 (3.0 kg hovering on 29.3 A at 12.09 V, throttle 0.39, 593 m AMSL).
    double arm_m = 0.35;            // SIM_Motor.cpp:188 takes the "diagonal size" as the centre-to-motor arm
    double prop_area_m2 = 0.021928; // one motor's
    double outflow_max_mps = 38.561;
    double thrust_expo = 0.65;                  // SIM_Frame.h:111, Q_M_THST_EXPO
    double pwm_idle_us = 1150.0;                // PWM 1000 + spin_min 0.15 (SIM_Frame.h:118,122)
    double pwm_full_us = 1950.0;                // PWM 1000 + spin_max 0.95 (SIM_Frame.h:124)
    double command_slew_per_s = 150.0;          // SIM_Frame.h:127
    double yaw_torque_per_thrust = 0.05 * 0.35; // m, times the command (SIM_Motor.cpp:71)

    // Forward motor, along +x: 2.0 kg x g / 0.7 at full throttle, at any airspeed
    // (SIM_Plane.cpp:41-47, SIM_Plane.h:44).
    double forward_thrust_max_n = 28.019;
    double forward_current_max_a = 20.0; // SIM_QuadPlane.cpp:150-151

    // Surfaces and forward throttle follow their servo through a first-order lag
    // (SIM_SERVO_SPEED 0.14, ServoModel.cpp:32,59).
    double servo_tau_s = 0.14;

    // Wing and tail: SIM_Plane.h:49-91 (last_letter's skywalker_2013). Per radian; surfaces per
    // unit of travel (-1..1). The coefficients that are zero there are left out.
    double wing_area_m2 = 0.45, span_m = 1.88, chord_m = 0.24;
    double cl_0 = 0.56, cl_alpha = 6.9;
    double alpha_stall_rad = 0.4712, stall_sharpness = 50.0;
    double cd_parasitic = 0.1, oswald = 0.9;
    double cy_beta = -0.98, cy_rudder = -0.2;
    double roll_beta = -0.12, roll_p = -1.0, roll_r = 0.14, roll_aileron = 0.25, roll_rudder = -0.037;
    double pitch_0 = 0.045, pitch_alpha = -0.7, pitch_q = -20.0, pitch_elevator = 1.0;
    double yaw_beta = 0.25, yaw_p = 0.022, yaw_r = -1.0, yaw_rudder = 0.1;
    std::array<double, 3> lift_offset_m{-0.15, 0.0, -0.05}; // centre of lift from the centre of mass
};

// What the actuators are doing: servo positions, not commands.
struct QuadPlaneState {
    double aileron = 0.0, elevator = 0.0, rudder = 0.0; // -1..1
    double throttle = 0.0;                              // forward motor, 0..1
    std::array<double, 4> lift{};                       // lift motor commands, 0..1
};

// The air the airframe moves through, in body axes.
struct AirData {
    double vel_air_frd[3]; // velocity relative to the air, m/s
    double gyro_frd[3];    // body rates, rad/s
    double density;        // kg/m^3
};

// One quadplane: its numbers, its actuators and the ground's height the air density is taken at.
struct QuadPlane {
    QuadPlaneParams params;
    QuadPlaneState state;
    double ground_amsl_m = 0.0;
};

// Lift and drag coefficients of the wing at an angle of attack (any, -pi..pi): the linear polar
// up to the stall, a flat plate beyond it.
double lift_coefficient(const QuadPlaneParams &p, double alpha_rad);
double drag_coefficient(const QuadPlaneParams &p, double alpha_rad);

// Advance the actuators by dt towards `pwm` and return the wrench on the body.
BodyWrench compute_wrench(const QuadPlaneParams &p, QuadPlaneState &s, const std::array<uint16_t, 16> &pwm,
                          const AirData &air, double dt_s);

// Density of the standard atmosphere's troposphere, kg/m^3: what SITL's barometer and airspeed
// sensor assume (AP_Baro_atmosphere.cpp).
inline constexpr double kSeaLevelDensity = 1.225;
double air_density(double altitude_amsl_m);

// What a pitot tube along the nose reads, as equivalent airspeed: the "airspeed" key of the state
// JSON (SIM_JSON.cpp:437-441; the law is SIM_Aircraft.cpp:1377-1400). Full up to 20 degrees off
// the nose, down to 0 at 90 and behind.
double pitot_airspeed(const double vel_air_frd[3], double density);

} // namespace skysim::vehicle
