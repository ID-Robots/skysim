// See quadplane.h. file:line citations are ArduPilot's libraries/SITL at Copter-4.7.0.
#include "vehicle/quadplane.h"

#include <algorithm>
#include <cmath>

namespace skysim::vehicle {

namespace {

constexpr double kDeg = M_PI / 180.0;
// Below this there is no flow to speak of, and no angle of attack.
constexpr double kMinAirspeed = 1e-3;

// quad.cpp's X order, which is also SIM_Frame.cpp:40-46's: front-right, rear-left (both
// counter-clockwise, +yaw), front-left, rear-right.
struct LiftMotor {
    double angle_rad;
    double yaw_dir;
};
constexpr LiftMotor kLiftMotors[4] = {
    {45.0 * kDeg, +1.0}, {-135.0 * kDeg, +1.0}, {-45.0 * kDeg, -1.0}, {135.0 * kDeg, -1.0}};

// A servo with a pulse moves towards it; one without (an output ArduPilot has not driven yet
// carries 0) stays where it is.
void step_servo(double &position, double target, uint16_t pwm_us, double alpha) {
    if (pwm_us != 0) {
        position += alpha * (target - position);
    }
}

// How far past the stall the wing is, 0..1: the blend of SIM_Plane.cpp:235-254, symmetric for
// negative angles of attack. Finite over -pi..pi at this sharpness, so not clamped as there.
double stalled_fraction(const QuadPlaneParams &p, double alpha) {
    const double below = std::exp(-p.stall_sharpness * (alpha - p.alpha_stall_rad));
    const double above = std::exp(p.stall_sharpness * (alpha + p.alpha_stall_rad));
    return (1.0 + below + above) / ((1.0 + below) * (1.0 + above));
}

} // namespace

double lift_coefficient(const QuadPlaneParams &p, double alpha) {
    const double stalled = stalled_fraction(p, alpha);
    const double attached = p.cl_0 + p.cl_alpha * alpha;
    const double plate =
        2.0 * std::copysign(1.0, alpha) * std::sin(alpha) * std::sin(alpha) * std::cos(alpha);
    return (1.0 - stalled) * attached + stalled * plate;
}

// Departs from SIM_Plane.cpp:257-269 past the stall. The reference keeps the attached wing's
// induced drag at every angle, which comes to a coefficient over 20 when the air comes from
// behind: a quadplane hovering in a 5 m/s tailwind would be dragged with 150 N. A flat plate's drag
// coefficient is at most 2, broadside on.
double drag_coefficient(const QuadPlaneParams &p, double alpha) {
    const double stalled = stalled_fraction(p, alpha);
    const double attached = p.cl_0 + p.cl_alpha * alpha;
    const double aspect_ratio = p.span_m * p.span_m / p.wing_area_m2;
    const double induced = attached * attached / (M_PI * p.oswald * aspect_ratio);
    const double plate = 2.0 * std::pow(std::fabs(std::sin(alpha)), 3.0);
    return p.cd_parasitic + (1.0 - stalled) * induced + stalled * plate;
}

BodyWrench compute_wrench(const QuadPlaneParams &p, QuadPlaneState &s, const std::array<uint16_t, 16> &pwm,
                          const AirData &air, double dt_s) {
    BodyWrench w{};
    const double *v = air.vel_air_frd;
    const double *rate = air.gyro_frd;

    // --- lift motors, thrust along -z ---
    for (size_t i = 0; i < 4; ++i) {
        const double command = std::clamp((static_cast<double>(pwm[kLiftOutput + i]) - p.pwm_idle_us) /
                                              (p.pwm_full_us - p.pwm_idle_us),
                                          0.0, 1.0);
        const double slew = p.command_slew_per_s * dt_s;
        s.lift[i] = std::clamp(command, s.lift[i] - slew, s.lift[i] + slew);
        const double c = s.lift[i];

        const double x = p.arm_m * std::cos(kLiftMotors[i].angle_rad);
        const double y = p.arm_m * std::sin(kLiftMotors[i].angle_rad);
        // Air into the prop from above, the body's rotation included; from below it counts as none.
        const double inflow = std::max(0.0, -(v[2] + rate[0] * y - rate[1] * x));
        const double outflow_sq =
            p.outflow_max_mps * p.outflow_max_mps * ((1.0 - p.thrust_expo) * c + p.thrust_expo * c * c);
        const double thrust = 0.5 * air.density * p.prop_area_m2 * (outflow_sq - inflow * inflow);

        w.force_frd[2] -= thrust;
        w.torque_frd[0] -= y * thrust;
        w.torque_frd[1] += x * thrust;
        w.torque_frd[2] += kLiftMotors[i].yaw_dir * p.yaw_torque_per_thrust * c * thrust;
    }

    // --- surfaces and the forward motor, thrust along +x ---
    const double alpha_servo = dt_s / (p.servo_tau_s + dt_s);
    const auto angle = [&pwm](size_t output) {
        return std::clamp((static_cast<double>(pwm[output]) - 1500.0) / 500.0, -1.0, 1.0);
    };
    step_servo(s.aileron, angle(kAileronOutput), pwm[kAileronOutput], alpha_servo);
    step_servo(s.elevator, angle(kElevatorOutput), pwm[kElevatorOutput], alpha_servo);
    step_servo(s.rudder, angle(kRudderOutput), pwm[kRudderOutput], alpha_servo);
    step_servo(s.throttle,
               std::clamp((static_cast<double>(pwm[kThrottleOutput]) - 1000.0) / 1000.0, 0.0, 1.0),
               pwm[kThrottleOutput], alpha_servo);
    w.force_frd[0] += p.forward_thrust_max_n * s.throttle;

    // --- wing and tail ---
    const double airspeed = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (airspeed < kMinAirspeed) {
        return w;
    }
    const double alpha = std::atan2(v[2], v[0]);
    // The reference has atan2(v, u) (SIM_Plane.cpp:464), the same for a small angle; with the air
    // from behind that is +-180 degrees of sideslip, flipping sign with every gust.
    const double beta = std::asin(std::clamp(v[1] / airspeed, -1.0, 1.0));
    // True airspeed with the density. The reference puts its equivalent airspeed here
    // (SIM_Plane.cpp:379, SIM_Aircraft.cpp:1379), which counts the density twice: 1.6 % less at 164 m.
    const double qs = 0.5 * air.density * airspeed * airspeed * p.wing_area_m2;

    // The wing and the elevator work on the air along the chord only. The reference takes all of it,
    // so in a hover with the wind on the beam, where alpha is the angle of two speeds near zero, its
    // wing pushes up or down with every centimetre per second: 14 N in 5 m/s, 58 N in 10.
    const double q_chord = 0.5 * air.density * (v[0] * v[0] + v[2] * v[2]) * p.wing_area_m2;

    const double lift = q_chord * lift_coefficient(p, alpha);
    const double drag = q_chord * drag_coefficient(p, alpha);
    const double fx = lift * std::sin(alpha) - drag * std::cos(alpha);
    const double fy = qs * (p.cy_beta * beta + p.cy_rudder * s.rudder);
    const double fz = -lift * std::cos(alpha) - drag * std::sin(alpha);
    w.force_frd[0] += fx;
    w.force_frd[1] += fy;
    w.force_frd[2] += fz;

    // Rates made dimensionless with half the span or chord. pitch_alpha takes sin(alpha), not the
    // reference's alpha: the same in flight, and no jump where alpha wraps at the tail.
    const double span_rate = p.span_m / (2.0 * airspeed);
    const double chord_rate = p.chord_m / (2.0 * airspeed);
    double roll = qs * p.span_m *
                  (p.roll_beta * beta + span_rate * (p.roll_p * rate[0] + p.roll_r * rate[2]) +
                   p.roll_aileron * s.aileron + p.roll_rudder * s.rudder);
    double pitch =
        p.chord_m * (q_chord * (p.pitch_0 + p.pitch_alpha * std::sin(alpha) + p.pitch_elevator * s.elevator) +
                     qs * chord_rate * p.pitch_q * rate[1]);
    double yaw =
        qs * p.span_m *
        (p.yaw_beta * beta + span_rate * (p.yaw_p * rate[0] + p.yaw_r * rate[2]) + p.yaw_rudder * s.rudder);
    // Lift and drag act off the centre of mass: r x F.
    const auto &r = p.lift_offset_m;
    roll += r[1] * fz - r[2] * fy;
    pitch += r[2] * fx - r[0] * fz;
    yaw += r[0] * fy - r[1] * fx;

    // The reference uses these as angular accelerations (SIM_Plane.cpp:476), the lift motors'
    // torques over the frame's inertia (SIM_Frame.cpp:695-697). quadplane.parm is tuned to both,
    // and a rigid body has one inertia, so they are applied here as the torque that gives it that
    // acceleration.
    w.torque_frd[0] += p.inertia_diag[0] * roll;
    w.torque_frd[1] += p.inertia_diag[1] * pitch;
    w.torque_frd[2] += p.inertia_diag[2] * yaw;
    return w;
}

double air_density(double altitude_amsl_m) {
    return kSeaLevelDensity * std::pow(std::max(0.1, 1.0 - 2.25577e-5 * altitude_amsl_m), 4.25588);
}

double pitot_airspeed(const double vel_air_frd[3], double density) {
    const double across = std::hypot(vel_air_frd[1], vel_air_frd[2]);
    const double speed = std::hypot(vel_air_frd[0], across);
    const double off_nose = std::atan2(across, vel_air_frd[0]);
    constexpr double kFull = 20.0 * kDeg;
    constexpr double kNone = 90.0 * kDeg;
    double gain = 1.0;
    if (off_nose >= kNone) {
        gain = 0.0;
    } else if (off_nose > kFull) {
        gain = std::cos((off_nose - kFull) * kNone / (kNone - kFull));
    }
    return gain * speed * std::sqrt(density / kSeaLevelDensity);
}

} // namespace skysim::vehicle
