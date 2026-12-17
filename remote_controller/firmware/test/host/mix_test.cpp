#include "Drive.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace {
using namespace rc;

void checkMix(const Target &t) {
    assert(t.motors[0] == t.forward - t.yaw);
    assert(t.motors[2] == t.forward + t.yaw);
}

void testSteering() {
    assert((mix({0, 128, 0}, 80).motors == Axes{26, 0, 26}));
    assert((mix({128, 255, 0}, 80).motors == Axes{79, 0, 41}));
    assert((mix({128, -255, 0}, 80).motors == Axes{-41, 0, -79}));
    assert((mix({255, 255, 0}, 80).motors == Axes{80, 0, 0}));
    assert((mix({255, 0, 0}, 80).motors == Axes{80, 0, -80}));
    for (int y : {-255, -128, 0, 128, 255}) {
        auto prior = mix({-255, y, 255}, 255);
        for (int x = -255; x <= 255; ++x) {
            const auto t = mix({x, y, 255}, 255);
            const auto opposite = mix({-x, y, 255}, 255);
            assert(t.motors[1] == 255);
            assert(t.motors[0] == opposite.motors[2]);
            assert(t.yaw <= prior.yaw);
            // No threshold jump between driving, turning and pivoting.
            for (int i : {0, 2}) assert(std::abs(t.motors[i] - prior.motors[i]) <= 4);
            prior = t;
        }
    }
}

void testCorrections() {
    for (unsigned mask = 0; mask < 8; ++mask) {
        for (Axes sticks : {Axes{0, 255, 0}, Axes{255, 0, 0}, Axes{30, 100, 0},
                            Axes{-255, -255, 0}, Axes{0, 0, -255}, Axes{30, 100, -80}}) {
            const Target base = mix(sticks, 255);
            const Target corrected = applyDirections(base, mask);
            checkMix(corrected);
            for (unsigned i = 0; i < 3; ++i) {
                const int direction = mask & (1U << i) ? -1 : 1;
                assert(corrected.motors[i] == base.motors[i] * direction);
            }
            Drive d;
            Command c;
            for (int attempts = 0; d.plan(corrected, c); ++attempts) assert(attempts < 6);
            assert(d.outputs() == corrected.motors);
        }
    }
    // Inverting a single propeller can change the entire command family.
    Drive d;
    Command c;
    assert(d.plan(applyDirections(mix({0, 255, 0}, 80), 1), c));
    assert(std::string(c.text) == "MOVE,LEFT,80,80");
    const auto turn = applyDirections(mix({30, 100, 0}, 255), 4);
    assert(d.plan(turn, c) && std::string(c.text) == "MIXCFG,100");
    assert(d.plan(turn, c) && std::string(c.text) == "MOVE,MIX,16,-61");
}

void testSlew() {
    Slew slew;
    const auto forward = mix({0, 255, 0}, 255);
    const auto reverse = mix({0, -255, 0}, 255);
    assert(slew.update(forward, UINT32_MAX - 2).forward == 5);
    assert(slew.update(forward, 4).forward == 12);
    assert(slew.update(forward, 4).forward == 12);
    assert(slew.update(forward, 2004).forward == 37);
    assert(slew.update(reverse, 2029).forward == 12);
    assert(slew.update(reverse, 2054).stopped());
    assert(slew.update(reverse, 2059).forward == -5);
    assert(slew.update(mix({0, 0, 255}, 255), 2064).motors == (Axes{0, 255, 0}));

    const auto arc = applyDirections(mix({30, 100, -80}, 255), 4);
    for (uint32_t ms = 0; ms <= 100; ms += 5) {
        const auto t = slew.update(arc, 2069 + ms);
        checkMix(t);
        assert(t.motors[1] == -80);
        assert(std::abs(t.motors[0] * arc.motors[2] - t.motors[2] * arc.motors[0])
               <= 2 * std::abs(arc.motors[0]));
        if (ms >= 80) assert(t.motors == arc.motors);
    }
    assert(slew.update({}, 2174).stopped());
    assert(slew.update(forward, 8000).forward == 5);
}

void testWireSteps() {
    const auto full = mix({0, 255, 0}, 255);
    assert(wireStep(full, {}).forward == 5);
    assert(wireStep(full, {5, 0, 5}).forward == 53);
    assert(wireStep(full, {-255, 0, -255}).stopped());
    assert(wireStep({}, full.motors).stopped());
    assert(wireStep(mix({0, 0, -255}, 255), {0, 255, 0}).stopped());
    const auto turn = wireStep(mix({255, 0, 0}, 255), {79, 0, 79});
    assert((turn.motors == Axes{126, 0, 58}));
    const auto cross = wireStep(mix({255, 0, 0}, 255), {255, 0, 31});
    assert((cross.motors == Axes{254, 0, 0}));

    // Hold each goal until the actual command planner converges. With M2
    // running, updates to only one horizontal channel can leave the two
    // confirmed speeds with opposite parity between successive commands.
    Drive d;
    Command c;
    for (int x : {-255, -80, 0, 80, 255}) {
        for (int y : {255, 60, 0, -60, -255}) {
            for (int z : {0, 155, -255}) {
                for (unsigned mask = 0; mask < 8; ++mask) {
                    const auto goal = applyDirections(mix({x, y, z}, 255), mask);
                    for (int n = 0; d.outputs() != goal.motors; ++n) {
                        assert(n < 48);
                        const Axes before = d.outputs();
                        const auto step = wireStep(goal, before);
                        checkMix(step);
                        if (step.stopped()) d = Drive{};
                        else assert(d.plan(step, c));
                        const Axes after = d.outputs();
                        for (int i : {0, 1, 2}) assert(before[i] * after[i] >= 0);
                        const int limit = before[0] || before[2] ? 48 : 5;
                        for (int i : {0, 2}) {
                            if (after[i]) assert(std::abs(after[i] - before[i]) <= limit);
                        }
                    }
                }
            }
        }
    }
}
}  // namespace

int main() {
    testSteering();
    testCorrections();
    testSlew();
    testWireSteps();
    std::puts("PASS: steering, direction masks, timed and confirmed-output ramps, reversal and convergence");
}
