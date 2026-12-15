#pragma once
// Fixed-dt physics clock + time policy. See docs/DESIGN.md "Time policy".
// Invariant: no wall-clock reads in strict mode; pacing (interactive) lives here only.
#include <algorithm>
#include <chrono>
#include <cstdint>

namespace skysim::core {

enum class TimeMode : uint8_t { kStrict, kInteractive };

class PhysicsClock {
public:
    explicit PhysicsClock(double dt_s) : dt_s_(dt_s) {}
    double dt() const { return dt_s_; }
    double now() const { return tick_ * dt_s_; }      // physics time, exact multiples of dt
    uint64_t tick_index() const { return tick_; }
    void advance() { ++tick_; }
private:
    double dt_s_;
    uint64_t tick_ = 0;
};

// Interactive pacing at a speed-up (TASK-2763). A vehicle's SITL started with `--speedup S`
// runs in lockstep with us, so it can go no faster than the world answers it: the world has to
// be paced at S itself. One world, one clock, so one factor for all of it — the slowest of the
// vehicles the barrier waits on, because a world run faster than a vehicle asked for flies it
// faster than its survey was started at. No such vehicle: the wall clock (1).
template <class Range> double slowest_speedup(const Range &factors) {
    double slowest = 0.0;
    for (const double f : factors) {
        if (slowest == 0.0 || f < slowest) {
            slowest = f;
        }
    }
    return slowest > 0.0 ? slowest : 1.0;
}

// The wall-clock deadline of the next interactive tick: one tick of `dt` per `dt / speedup` of
// wall time. Deadlines are absolute, so a late wake-up is made up rather than carried; far
// behind (a debugger, a suspend) it starts again from now rather than racing to catch up. At
// a speed-up of 1 this is exactly the wall-clock pacing interactive has always had.
class WallPacer {
  public:
    using Clock = std::chrono::steady_clock;
    WallPacer(double dt_s, Clock::time_point now)
        : dt_s_(dt_s), period_(period_at(1.0)), next_(now + period_) {}
    void set_speedup(double speedup) { period_ = period_at(speedup); }
    Clock::duration period() const { return period_; }
    Clock::time_point next() const { return next_; }
    // Called once the deadline next() has been slept to.
    void advance(Clock::time_point now) {
        next_ += period_;
        if (now > next_ + 100 * period_) {
            next_ = now + period_;
        }
    }

  private:
    Clock::duration period_at(double speedup) const {
        return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt_s_ / speedup));
    }
    double dt_s_;
    Clock::duration period_;
    Clock::time_point next_;
};

// Interactive's liveness timeouts in ticks of the pace `speedup`: they stay in wall seconds at
// any speed-up — a vehicle is as gone after 2 s of silence at 5x as at 1x. At 1x computed exactly
// as they always were (x * 1.0 is x).
struct LivenessTicks {
    uint64_t grace;   // frozen for more ticks than this: despawned
    int freeze_after; // silent for more ticks than this: frozen
};
inline LivenessTicks liveness_ticks(double grace_s, double straggler_timeout_s, double dt_s, double speedup) {
    return {static_cast<uint64_t>(grace_s * speedup / dt_s),
            std::max(1, static_cast<int>(straggler_timeout_s * speedup / dt_s))};
}

// When the pace changes, a tick becomes another length of wall time, so silence and frozen time
// counted in ticks so far are rescaled by `scale` (new speed-up over old) to keep their wall-clock
// meaning. Frozen time counted can be no more than `now_tick`, the whole run: a despawn may come
// late, never early.
inline int rescaled_silent_ticks(int silent_ticks, double scale) {
    return static_cast<int>(silent_ticks * scale);
}
inline uint64_t rescaled_frozen_at_tick(uint64_t frozen_at_tick, uint64_t now_tick, double scale) {
    const auto elapsed = static_cast<uint64_t>((now_tick - frozen_at_tick) * scale);
    return now_tick - std::min(elapsed, now_tick);
}

// TODO(M1/M4): TickGate — one barrier on the next frame of every *connected* vehicle, with
// the straggler policy injected: strict aborts on timeout, interactive adds deadline pacing
// and evicts (freeze, grace despawn). The barrier population is not the whole fleet: a slot
// that has never connected has nothing to wait for, and interactive freezing takes a vehicle
// out of the barrier rather than stepping it. A late vehicle that is still in the barrier
// must never be stepped without its frame in either mode — see run_interactive for why.

}  // namespace skysim::core
