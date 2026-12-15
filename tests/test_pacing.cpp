// TASK-2763: interactive pacing at a SITL speed-up (core/clock.h). 1x is the wall clock exactly as
// before, S x advances S seconds of sim time per wall second, and a world shared by vehicles at
// different speeds runs at the slowest one's.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>

#include "core/clock.h"

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                                          \
    do {                                                                                                     \
        if (!(cond)) {                                                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                      \
            ++g_failures;                                                                                    \
        }                                                                                                    \
    } while (0)

using skysim::core::WallPacer;
using Clock = WallPacer::Clock;

// Ticks a pacer allows in `wall` of wall time when every deadline is slept to on time: the
// run_interactive loop with the sleeping taken out (sleep_until(next()), then advance(now)).
long ticks_in(double dt_s, double speedup, Clock::duration wall) {
    const Clock::time_point start{};
    WallPacer pacer(dt_s, start);
    pacer.set_speedup(speedup);
    long ticks = 0;
    // The first deadline was set before any speed-up was known: one tick at the wall clock.
    for (Clock::time_point now = pacer.next(); now <= start + wall; now = pacer.next()) {
        pacer.advance(now);
        ++ticks;
    }
    return ticks;
}

// The pacing run_interactive had before TASK-2763, verbatim, for comparison.
struct OldPacing {
    Clock::duration dt;
    Clock::time_point next_tick;
    OldPacing(double dt_s, Clock::time_point now)
        : dt(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt_s))),
          next_tick(now + dt) {}
    void advance(Clock::time_point now) {
        next_tick += dt;
        if (now > next_tick + 100 * dt) {
            next_tick = now + dt;
        }
    }
};

} // namespace

int main() {
    using namespace std::chrono_literals;
    using skysim::core::slowest_speedup;

    // --- 1x: the wall clock, deadline for deadline what it was --------------------------------
    for (const double dt_s : {1.0 / 400.0, 1.0 / 800.0, 1.0 / 1200.0, 0.001, 1.0 / 3.0}) {
        const Clock::time_point start = Clock::time_point{} + 12345us;
        WallPacer pacer(dt_s, start);
        pacer.set_speedup(slowest_speedup(std::vector<double>{})); // no vehicle: 1
        OldPacing old(dt_s, start);
        CHECK(pacer.period() == old.dt);
        CHECK(pacer.next() == old.next_tick);
        // On time, late, very late (resync), and on time again.
        Clock::time_point now = start;
        for (int i = 0; i < 5000; ++i) {
            now = pacer.next() + (i == 1000 ? 10ms : 0ms) + (i == 3000 ? 2s : 0s) + (i % 7 == 0 ? 30us : 0us);
            pacer.advance(now);
            old.advance(now);
            CHECK(pacer.next() == old.next_tick);
        }
    }
    {
        const long ticks = ticks_in(1.0 / 800.0, 1.0, 1s);
        std::printf("1x  @800 Hz: %ld ticks = %.4f s sim per wall s\n", ticks, ticks / 800.0);
        CHECK(ticks == 800);
    }

    // --- S x: S seconds of sim time per wall second ------------------------------------------
    for (const double speedup : {2.0, 5.0, 10.0}) {
        for (const double hz : {400.0, 800.0, 1200.0}) {
            const long ticks = ticks_in(1.0 / hz, speedup, 10s);
            const double sim_per_wall = ticks / hz / 10.0;
            std::printf("%gx @%g Hz: %.4f s sim per wall s\n", speedup, hz, sim_per_wall);
            // Within S + 1 ticks over the run: the first deadline was set at 1x, so it costs S - 1
            // of them, and the last partial period one more. The periods themselves are exact here.
            CHECK(std::fabs(sim_per_wall - speedup) < (speedup + 1.0) / hz / 10.0);
        }
    }
    {
        WallPacer pacer(1.0 / 400.0, Clock::time_point{});
        pacer.set_speedup(5.0);
        CHECK(pacer.period() == 500us);
        // Very late at 5x resyncs on 100 of its own periods, not of the 1x tick.
        Clock::time_point now = pacer.next();
        pacer.advance(now);
        const Clock::time_point due = pacer.next();
        pacer.advance(due + 50ms); // 100 periods = 50 ms: not past it, catch up
        CHECK(pacer.next() == due + 500us);
        pacer.advance(due + 500us + 51ms); // past it: start again from now
        CHECK(pacer.next() == due + 500us + 51ms + 500us);
        // Back down to 1x when a slower vehicle joins: the next deadline is one 1x tick away.
        pacer.set_speedup(1.0);
        now = pacer.next();
        pacer.advance(now);
        CHECK(pacer.next() == now + 2500us);
    }

    // --- mixed speeds: the slowest connected vehicle sets the pace ---------------------------
    CHECK(slowest_speedup(std::vector<double>{}) == 1.0);
    CHECK(slowest_speedup(std::vector<double>{1.0}) == 1.0);
    CHECK(slowest_speedup(std::vector<double>{5.0}) == 5.0);
    CHECK(slowest_speedup(std::vector<double>{5.0, 1.0, 10.0}) == 1.0);
    CHECK(slowest_speedup(std::vector<double>{10.0, 5.0, 10.0}) == 5.0);
    CHECK(slowest_speedup(std::vector<double>{2.0, 10.0}) == 2.0);
    {
        // A 5x and a 10x vehicle in one world: 5 s of sim time per wall second for both.
        const long ticks = ticks_in(1.0 / 800.0, slowest_speedup(std::vector<double>{10.0, 5.0}), 2s);
        CHECK(std::fabs(ticks / 800.0 / 2.0 - 5.0) < 0.01);
    }

    // --- liveness timeouts: wall seconds at any pace, and across a change of pace ------------
    // run_interactive freezes a vehicle once silent_ticks > freeze_after, and despawns a frozen
    // one once now - frozen_at_tick > grace; these helpers are what it computes both from.
    using skysim::core::liveness_ticks;
    using skysim::core::rescaled_frozen_at_tick;
    using skysim::core::rescaled_silent_ticks;
    // 1x: the thresholds run_interactive used before TASK-2763, to the tick; a scale of 1 is no change.
    for (const double dt_s : {1.0 / 400.0, 1.0 / 800.0, 1.0 / 1200.0, 0.001, 0.0025, 1.0 / 3.0}) {
        for (const double timeout_s : {2.0, 0.5, 3.7, 0.0001}) {
            for (const double grace_s : {30.0, 0.5, 7.3}) {
                const auto l = liveness_ticks(grace_s, timeout_s, dt_s, 1.0);
                CHECK(l.grace == static_cast<uint64_t>(grace_s / dt_s));
                CHECK(l.freeze_after == std::max(1, static_cast<int>(timeout_s / dt_s)));
            }
        }
    }
    CHECK(rescaled_silent_ticks(1234, 1.0) == 1234);
    CHECK(rescaled_frozen_at_tick(4321, 100000, 1.0) == 4321);
    {
        // 30 s grace and a 2 s straggler timeout at 400 Hz, in ticks of 1x and of 5x.
        const double dt_s = 1.0 / 400.0;
        const auto at1 = liveness_ticks(30.0, 2.0, dt_s, 1.0);
        const auto at5 = liveness_ticks(30.0, 2.0, dt_s, 5.0);
        CHECK(at1.grace == 12000 && at1.freeze_after == 800);
        CHECK(at5.grace == 60000 && at5.freeze_after == 4000);
        const uint64_t now_tick = 100000;

        // 5x -> 1x (a 1x vehicle connects). One vehicle 1 s into its 2 s of silence (2000 ticks at
        // 5x), one 15 s into its 30 s frozen (30000 ticks). Unrescaled, the first would be frozen at
        // once and the second despawned at once; rescaled, each has its other half to go, in wall time.
        CHECK(2000 > at1.freeze_after && now_tick - 70000 > at1.grace);
        int silent = rescaled_silent_ticks(2000, 1.0 / 5.0);
        uint64_t frozen_at = rescaled_frozen_at_tick(70000, now_tick, 1.0 / 5.0);
        CHECK(silent == 400);      // 1 s at 1x
        CHECK(frozen_at == 94000); // 6000 ticks = 15 s at 1x
        CHECK(!(silent + 400 > at1.freeze_after) &&
              silent + 401 > at1.freeze_after); // frozen at 2 s + 1 tick
        CHECK(!(now_tick + 6000 - frozen_at > at1.grace) && now_tick + 6001 - frozen_at > at1.grace);

        // 1x -> 5x (the 1x vehicle leaves). 1 s of silence (400 ticks) and 15 s frozen (6000 ticks)
        // at 1x become 2000 and 30000 ticks: still half-way, where unrescaled they would be a tenth
        // of the way each and the vehicle would be frozen 0.8 s late and despawned 12 s late.
        silent = rescaled_silent_ticks(400, 5.0);
        frozen_at = rescaled_frozen_at_tick(94000, now_tick, 5.0);
        CHECK(silent == 2000);
        CHECK(frozen_at == 70000);
        CHECK(!(silent + 2000 > at5.freeze_after) && silent + 2001 > at5.freeze_after);
        CHECK(!(now_tick + 30000 - frozen_at > at5.grace) && now_tick + 30001 - frozen_at > at5.grace);

        // Frozen since longer ago, scaled, than the run has lasted (900 ticks at 1x since tick 100
        // is 4500 at 5x, at tick 1000): counted from tick 0 rather than wrapping below it. It is
        // credited less frozen time than it had, so its despawn can only come later, never sooner.
        frozen_at = rescaled_frozen_at_tick(100, 1000, 5.0);
        CHECK(frozen_at == 0);
        CHECK(1000 - frozen_at <= 4500);
        CHECK(rescaled_frozen_at_tick(1000, 1000, 5.0) == 1000); // frozen this tick: nothing to scale
        CHECK(rescaled_silent_ticks(0, 0.2) == 0);
    }

    // --- the real clock: a sleep_until loop at 5x, as run_interactive runs it ----------------
    // Absolute deadlines, so oversleeping one tick is made up on the next, but a loaded CI box
    // can still fall well behind: this only asserts the loop runs clearly faster than 1x and no
    // faster than 5x. The deterministic ticks_in checks above are the measure of the pace.
    {
        const double dt_s = 1.0 / 400.0;
        const auto start = Clock::now();
        WallPacer pacer(dt_s, start);
        long ticks = 0;
        while (Clock::now() - start < 500ms) {
            std::this_thread::sleep_until(pacer.next());
            pacer.set_speedup(5.0);
            pacer.advance(Clock::now());
            ++ticks;
        }
        const double wall_s = std::chrono::duration<double>(Clock::now() - start).count();
        const double sim_per_wall = ticks * dt_s / wall_s;
        std::printf("5x real clock: %ld ticks in %.3f s wall = %.2f s sim per wall s\n", ticks, wall_s,
                    sim_per_wall);
        CHECK(sim_per_wall > 1.5 && sim_per_wall < 5.2);
    }

    if (g_failures == 0) {
        std::printf("test_pacing: all checks passed\n");
        return 0;
    }
    std::printf("test_pacing: %d failure(s)\n", g_failures);
    return 1;
}
