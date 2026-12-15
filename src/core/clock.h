#pragma once
// Fixed-dt physics clock + time policy. See docs/DESIGN.md "Time policy".
// Invariant: no wall-clock reads in strict mode; pacing (interactive) lives here only.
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

// TODO(M1/M4): TickGate — one barrier on the next frame of every *connected* vehicle, with
// the straggler policy injected: strict aborts on timeout, interactive adds deadline pacing
// and evicts (freeze, grace despawn). The barrier population is not the whole fleet: a slot
// that has never connected has nothing to wait for, and interactive freezing takes a vehicle
// out of the barrier rather than stepping it. A late vehicle that is still in the barrier
// must never be stepped without its frame in either mode — see run_interactive for why.

}  // namespace skysim::core
