// The ArduPlane quadplane airframe (TASK-3860): mixer signs, hover trim, lift and drag, the stall,
// the pitot airspeed, and a whole transition on the rigid body that carries it in the server.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "core/world.h"
#include "vehicle/quadplane.h"

namespace {

using namespace skysim::vehicle;

int g_failures = 0;

#define CHECK(cond)                                                                                          \
    do {                                                                                                     \
        if (!(cond)) {                                                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                      \
            ++g_failures;                                                                                    \
        }                                                                                                    \
    } while (0)

constexpr double kDt = 1.0 / 800.0;
constexpr double kG = 9.81; // World's
constexpr double kDeg = M_PI / 180.0;

using Pwm = std::array<uint16_t, 16>;

// Surfaces centred, throttle and lift motors off.
Pwm idle() {
    Pwm pwm{};
    pwm.fill(1000);
    pwm[kAileronOutput] = pwm[kElevatorOutput] = pwm[kRudderOutput] = 1500;
    return pwm;
}

Pwm lift(uint16_t us) {
    Pwm pwm = idle();
    std::fill_n(pwm.begin() + kLiftOutput, 4, us);
    return pwm;
}

// The wrench once the actuators have settled, in air coming at `speed` and `alpha`.
BodyWrench settled(const QuadPlaneParams &p, const Pwm &pwm, double speed = 0.0, double alpha = 0.0) {
    const AirData air{{speed * std::cos(alpha), 0.0, speed * std::sin(alpha)}, {}, kSeaLevelDensity};
    QuadPlaneState s;
    BodyWrench w{};
    for (int i = 0; i < 2400; ++i) { // 3 s, 20 servo lags
        w = compute_wrench(p, s, pwm, air, kDt);
    }
    return w;
}

// The lift motors' PWM that carries the weight, by the reference's thrust curve.
uint16_t hover_pwm(const QuadPlaneParams &p) {
    uint16_t us = 1000;
    while (us < 2000 && -settled(p, lift(us)).force_frd[2] < p.mass_kg * kG) {
        ++us;
    }
    return us;
}

void test_reference_motor_numbers(const QuadPlaneParams &p) {
    // SIM_Frame.cpp:605-617 at Copter-4.7.0, from SIM_Frame.h:85-108.
    const double weight = 3.0 * 9.80665;
    const double power = 29.3 * 12.09;
    const double hover_out = 2.0 * power / weight;
    const double area = weight / (0.5 * air_density(593.0) * hover_out * hover_out) / 4.0;
    CHECK(std::fabs(p.prop_area_m2 - area) < 1e-5);
    CHECK(std::fabs(p.outflow_max_mps - hover_out / std::sqrt(0.39)) < 1e-2);
    CHECK(std::fabs(air_density(0.0) - 1.225) < 1e-9);
    CHECK(std::fabs(air_density(593.0) - 1.1567) < 5e-4);
}

void test_hover_trim(const QuadPlaneParams &p) {
    const uint16_t us = hover_pwm(p);
    std::printf("  hover at %u us, full lift %.2f x the weight\n", us,
                -settled(p, lift(2000)).force_frd[2] / (p.mass_kg * kG));
    CHECK(us > 1650 && us < 1750);
    const auto w = settled(p, lift(us));
    CHECK(std::fabs(-w.force_frd[2] - p.mass_kg * kG) < 0.01 * p.mass_kg * kG);
    for (double torque : w.torque_frd) {
        CHECK(std::fabs(torque) < 1e-9); // the four balance
    }
    CHECK(std::fabs(settled(p, idle()).force_frd[2]) < 1e-9);
    CHECK(-settled(p, lift(2000)).force_frd[2] > 1.5 * p.mass_kg * kG); // climbs with margin
}

// ArduPilot's X order on outputs 5-8, as in test_quad.cpp for the quad's 1-4.
void test_lift_mixer(const QuadPlaneParams &p) {
    auto pwm = lift(1650);
    pwm[kLiftOutput + 1] += 100;                // rear left
    pwm[kLiftOutput + 2] += 100;                // front left
    CHECK(settled(p, pwm).torque_frd[0] > 0.1); // rolls right
    pwm = lift(1650);
    pwm[kLiftOutput + 1] += 100;                 // rear left
    pwm[kLiftOutput + 3] += 100;                 // rear right
    CHECK(settled(p, pwm).torque_frd[1] < -0.1); // nose down
    pwm = lift(1650);
    pwm[kLiftOutput + 0] += 100; // the counter-clockwise pair
    pwm[kLiftOutput + 1] += 100;
    CHECK(settled(p, pwm).torque_frd[2] > 0.01); // nose right
    // Outputs 9 and up, a gimbal's, move nothing.
    pwm = lift(1650);
    const auto before = settled(p, pwm);
    pwm[9] = 1318;
    pwm[10] = 1900;
    CHECK(settled(p, pwm).force_frd[2] == before.force_frd[2]);
    CHECK(settled(p, pwm).torque_frd[2] == before.torque_frd[2]);
}

void test_surfaces_and_forward_motor(const QuadPlaneParams &p) {
    const auto with = [&p](size_t output, uint16_t us, double speed) {
        auto pwm = idle();
        pwm[output] = us;
        return settled(p, pwm, speed);
    };
    const auto neutral = settled(p, idle(), 25.0);
    CHECK(with(kAileronOutput, 1700, 25.0).torque_frd[0] > neutral.torque_frd[0] + 0.1);  // rolls right
    CHECK(with(kElevatorOutput, 1700, 25.0).torque_frd[1] > neutral.torque_frd[1] + 0.1); // nose up
    CHECK(with(kRudderOutput, 1700, 25.0).torque_frd[2] > neutral.torque_frd[2] + 0.1);   // nose right
    CHECK(std::fabs(with(kAileronOutput, 1700, 0.0).torque_frd[0]) < 1e-9); // no air, no authority
    CHECK(std::fabs(with(kThrottleOutput, 2000, 0.0).force_frd[0] - p.forward_thrust_max_n) < 0.01);

    // A servo takes its time (63 % after servo_tau_s), and an output with no pulse holds.
    auto pwm = idle();
    pwm[kThrottleOutput] = 2000;
    const AirData still{{}, {}, kSeaLevelDensity};
    QuadPlaneState s;
    for (int i = 0; i < static_cast<int>(p.servo_tau_s / kDt); ++i) {
        compute_wrench(p, s, pwm, still, kDt);
    }
    CHECK(s.throttle > 0.6 && s.throttle < 0.66);
    const double held = s.throttle;
    pwm.fill(0);
    compute_wrench(p, s, pwm, still, kDt);
    CHECK(s.throttle == held && s.aileron == 0.0);
}

void test_lift_and_drag(const QuadPlaneParams &p) {
    // On the attached polar, the reference's own expressions (SIM_Plane.cpp:235-269).
    CHECK(std::fabs(lift_coefficient(p, 0.0) - 0.56) < 1e-6);
    CHECK(std::fabs(lift_coefficient(p, 0.1) - (0.56 + 0.69)) < 1e-6);
    const double aspect_ratio = 1.88 * 1.88 / 0.45;
    CHECK(std::fabs(drag_coefficient(p, 0.1) - (0.1 + 1.25 * 1.25 / (M_PI * 0.9 * aspect_ratio))) < 1e-6);

    // Level at cruise speed (AIRSPEED_CRUISE 25): the wing carries the weight at a small angle, and
    // the forward motor has thrust to spare for the drag. Some angle does it at 13 (AIRSPEED_MIN) too.
    const auto wing = [&p](double speed, double alpha) {
        return -settled(p, idle(), speed, alpha).force_frd[2];
    };
    const double weight = p.mass_kg * kG;
    CHECK(wing(25.0, -5.0 * kDeg) < weight && wing(25.0, 0.0) > weight);
    CHECK(wing(13.0, 10.0 * kDeg) > weight);
    const double drag = -settled(p, idle(), 25.0, -2.5 * kDeg).force_frd[0];
    CHECK(drag > 0.0 && drag < 0.8 * p.forward_thrust_max_n);
    // Force goes with the speed squared.
    CHECK(std::fabs(wing(20.0, 0.05) / wing(10.0, 0.05) - 4.0) < 1e-6);
}

// Hovering with the wind on the beam: it pushes the aircraft sideways and turns the nose into it, and
// the wing, with no air along its chord, neither lifts nor drops it however alpha turns.
void test_beam_wind(const QuadPlaneParams &p) {
    for (double side : {10.0, -10.0}) {
        for (double down : {-0.05, 0.0, 0.05}) {
            QuadPlaneState s;
            const auto w = compute_wrench(p, s, idle(), {{0.0, side, down}, {}, kSeaLevelDensity}, kDt);
            CHECK(std::copysign(1.0, side) * w.force_frd[1] < -10.0);
            CHECK(std::copysign(1.0, side) * w.torque_frd[2] > 0.0);
            CHECK(std::fabs(w.force_frd[2]) < 0.01);
            CHECK(std::fabs(w.torque_frd[1]) < 0.01);
        }
    }
}

void test_stall(const QuadPlaneParams &p) {
    // Lift grows up to the stall (27 degrees) and most of it is gone 6 degrees later.
    const double at_20 = lift_coefficient(p, 20.0 * kDeg);
    const double at_25 = lift_coefficient(p, 25.0 * kDeg);
    const double past = lift_coefficient(p, 33.0 * kDeg);
    CHECK(at_25 > at_20 && at_20 > 2.5);
    CHECK(past < 0.4 * at_25 && past > 0.0);
    CHECK(lift_coefficient(p, -33.0 * kDeg) < 0.0 && lift_coefficient(p, -33.0 * kDeg) > -0.7);
    // Broadside the plate's drag, and from behind (hovering in a tailwind) little: never the
    // reference's 20. Finite and without a jump all the way round.
    CHECK(std::fabs(drag_coefficient(p, 90.0 * kDeg) - 2.1) < 0.01);
    CHECK(drag_coefficient(p, 180.0 * kDeg) < 0.15);
    double previous = lift_coefficient(p, -M_PI);
    for (int d = -1799; d <= 1800; ++d) {
        const double alpha = std::min(d * 0.1 * kDeg, M_PI);
        const double cl = lift_coefficient(p, alpha);
        const double cd = drag_coefficient(p, alpha);
        CHECK(std::isfinite(cl) && std::isfinite(cd) && cd > 0.0 && cd < 2.5);
        CHECK(std::fabs(cl - previous) < 0.3);
        previous = cl;
    }
}

void test_pitot() {
    const double ahead[3] = {25.0, 0.0, 0.0};
    const double sideways[3] = {0.0, 10.0, 0.0};
    const double behind[3] = {-10.0, 0.0, 0.0};
    const double climbing[3] = {0.0, 0.0, -3.0};
    const double skewed[3] = {20.0, 20.0, 0.0}; // 45 degrees off
    CHECK(std::fabs(pitot_airspeed(ahead, 1.225) - 25.0) < 1e-9);
    CHECK(pitot_airspeed(sideways, 1.225) < 1e-9);
    CHECK(pitot_airspeed(behind, 1.225) == 0.0);
    CHECK(pitot_airspeed(climbing, 1.225) < 1e-9);
    const double expected = std::hypot(20.0, 20.0) * std::cos(25.0 * kDeg * 90.0 / 70.0);
    CHECK(std::fabs(pitot_airspeed(skewed, 1.225) - expected) < 1e-9);
    // Equivalent airspeed: thinner air reads less.
    CHECK(std::fabs(pitot_airspeed(ahead, 1.225 / 4.0) - 12.5) < 1e-9);
}

// A plain attitude and altitude hold standing in for ArduPlane, through a take-off, a transition,
// cruise on the wing alone and back: the airframe on the server's rigid body, not the autopilot.
void test_transition(const QuadPlaneParams &p) {
    skysim::core::WorldConfig cfg;
    cfg.dt_s = kDt;
    skysim::core::World world(cfg);
    world.add_ground_plane();
    skysim::core::VehicleBodyParams bp;
    bp.mass_kg = p.mass_kg;
    bp.inertia_diag_frd = {p.inertia_diag[0], p.inertia_diag[1], p.inertia_diag[2]};
    bp.half_extents_frd = {p.half_extents[0], p.half_extents[1], p.half_extents[2]};
    bp.start_pos_ned = {0.0, 0.0, -(p.half_extents[2] + 0.005)};
    const uint32_t id = world.add_vehicle(bp);
    QuadPlaneState s;

    const auto us = [](double value) { return static_cast<uint16_t>(std::clamp(value, 1000.0, 2000.0)); };
    const double hover = hover_pwm(p);
    double altitude_i = 0.0;
    double max_loss = 0.0;
    double cruise_speed = 0.0;
    double cruise_lift = 1.0;
    for (int i = 0; i < static_cast<int>(70.0 / kDt); ++i) {
        const double t = i * kDt;
        const auto state = world.get_state(id);
        const auto &q = state.quat_ned_frd;
        const double roll =
            std::atan2(2.0 * (q[0] * q[1] + q[2] * q[3]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
        const double pitch = std::asin(std::clamp(2.0 * (q[0] * q[2] - q[1] * q[3]), -1.0, 1.0));
        const auto &gyro = state.gyro_frd;
        const auto vel = skysim::core::quat_rotate_inverse(q, state.vel_ned);
        const double altitude = -state.pos_ned[2];

        const bool forward = t >= 15.0 && t < 45.0;      // wing-borne leg
        const bool wing_only = forward && vel[0] > 18.0; // Q_ASSIST_SPEED
        const double climb_error = std::clamp(0.8 * (30.0 - altitude), -2.0, 2.0) + state.vel_ned[2];
        const double pitch_wanted = wing_only ? std::clamp(0.08 * climb_error, -0.2, 0.2) : 0.0;

        // Rate loop through angle: rad/s^2 wanted, handed to the lift motors or the surfaces.
        const double roll_rate = 6.0 * (0.0 - roll) - gyro[0];
        const double pitch_rate = 6.0 * (pitch_wanted - pitch) - gyro[1];
        auto pwm = idle();
        pwm[kThrottleOutput] =
            us(forward ? 1000.0 + 1000.0 * std::clamp(0.65 + 0.1 * (25.0 - vel[0]), 0.0, 1.0) : 1000.0);
        pwm[kAileronOutput] = us(1500.0 + 100.0 * roll_rate);
        pwm[kElevatorOutput] = us(1500.0 + 150.0 * pitch_rate + 60.0);
        pwm[kRudderOutput] = us(1500.0 - 100.0 * gyro[2]);
        if (!wing_only) {
            altitude_i = std::clamp(altitude_i + 20.0 * climb_error * kDt, -300.0, 300.0);
            const double collective = hover + 80.0 * climb_error + altitude_i;
            const double r = 15.0 * roll_rate;
            const double n = 15.0 * pitch_rate; // nose up: more at the front
            const double y = -60.0 * gyro[2];
            pwm[kLiftOutput + 0] = us(collective - r + n + y);
            pwm[kLiftOutput + 1] = us(collective + r - n + y);
            pwm[kLiftOutput + 2] = us(collective + r + n - y);
            pwm[kLiftOutput + 3] = us(collective - r - n - y);
        }
        const AirData air{{vel[0], vel[1], vel[2]}, {gyro[0], gyro[1], gyro[2]}, air_density(altitude)};
        const auto w = compute_wrench(p, s, pwm, air, kDt);
        world.apply_body_wrench(id, {w.force_frd[0], w.force_frd[1], w.force_frd[2]},
                                {w.torque_frd[0], w.torque_frd[1], w.torque_frd[2]});
        world.step();
        if (t > 14.0) {
            max_loss = std::max(max_loss, 30.0 - altitude);
        }
        if (t > 40.0 && t < 44.0) {
            cruise_speed = vel[0];
            cruise_lift = *std::max_element(s.lift.begin(), s.lift.end());
        }
        CHECK(std::isfinite(altitude) && std::fabs(roll) < 0.5 && std::fabs(pitch) < 0.6);
        if (g_failures > 0) {
            std::printf("  at t=%.2f alt=%.2f u=%.1f roll=%.2f pitch=%.2f\n", t, altitude, vel[0], roll,
                        pitch);
            return;
        }
    }
    const auto end = world.get_state(id);
    const double end_speed = std::hypot(end.vel_ned[0], end.vel_ned[1]);
    std::printf("  transition: cruise %.1f m/s, height loss %.2f m, back in hover at %.2f m and %.2f m/s\n",
                cruise_speed, max_loss, -end.pos_ned[2], end_speed);
    CHECK(cruise_speed > 20.0 && cruise_speed < 30.0);
    CHECK(cruise_lift < 1e-6); // on the wing: the lift motors are stopped
    CHECK(max_loss < 10.0);
    CHECK(std::fabs(-end.pos_ned[2] - 30.0) < 1.0);
    CHECK(end_speed < 6.0); // drag alone slows it: this stand-in holds no position
}

} // namespace

int main() {
    const QuadPlaneParams p;
    test_reference_motor_numbers(p);
    test_hover_trim(p);
    test_lift_mixer(p);
    test_surfaces_and_forward_motor(p);
    test_lift_and_drag(p);
    test_beam_wind(p);
    test_stall(p);
    test_pitot();
    test_transition(p);
    if (g_failures == 0) {
        std::printf("test_quadplane: all checks OK\n");
        return 0;
    }
    std::printf("test_quadplane: %d failure(s)\n", g_failures);
    return 1;
}
