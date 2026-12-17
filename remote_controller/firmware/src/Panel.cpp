#include "Panel.h"
#include "RemoteBoard.h"

#include <algorithm>
#include <cstdlib>

namespace rc {
namespace {
constexpr int kTravel = 550;  // Minimum ADC excursion on each side of center.
constexpr uint32_t kPowerMs = 300;  // U11 delays JOY_3V3 after EN.
constexpr uint32_t kCenterMs = 400;
constexpr uint32_t kDebounceMs = 25;
constexpr uint32_t kLongMs = 2000;

bool plausible(int center) { return center >= 1350 && center <= 2750; }
}  // namespace

bool validCalibration(const Calibration &cal) {
    for (const auto &r : cal) {
        const int low = std::min(r.negative, r.positive);
        const int high = std::max(r.negative, r.positive);
        if (!plausible(r.center) || low < 0 || low > r.center - kTravel
            || high > 4095 || high < r.center + kTravel) return false;
    }
    return true;
}

int normalize(int sample, AxisRange r) {
    const int delta = sample - r.center;
    const bool positive = (delta > 0) == (r.positive > r.center);
    const int span = std::abs((positive ? r.positive : r.negative) - r.center);
    const int dead = std::max(90, span * 8 / 100);
    if (span <= dead || std::abs(delta) <= dead) return 0;
    const int value = (std::min(span, std::abs(delta)) - dead) * 255 / (span - dead);
    return positive ? value : -value;
}

bool Panel::Switch::update(uint32_t now, bool pressed) {
    if (candidate != pressed) {
        candidate = pressed;
        since = now;
    }
    if (state == candidate || now - since < kDebounceMs) return false;
    state = candidate;
    return true;
}

bool Panel::begin(uint32_t now, const Sample &initial, const Calibration &saved) {
    *this = Panel{};
    boot_ = stillSince_ = now;
    saved_ = !initial.func && validCalibration(saved);
    if (!saved_) return false;
    cal_ = saved;
    auto &x = cal_[0];
    if ((x.positive - x.negative) * board::kLeftXPolarity > 0) return false;
    std::swap(x.negative, x.positive);
    return true;
}

unsigned Panel::nextEndpoint() const {
    for (unsigned i = 0; i < cal_.size(); ++i) {
        const auto &r = cal_[i];
        // Keep the current prompt until the stick comes back. Crossing the
        // minimum accepted travel on the way out is not the physical end.
        const int travel = polarity_[i] * (filtered_[i] - r.center);
        if (std::abs(r.positive - r.center) < kTravel
            || (travel >= kTravel && r.negative == r.center)) return 2 * i;
        if (std::abs(r.negative - r.center) < kTravel || travel <= -kTravel) return 2 * i + 1;
    }
    return 6;
}

void Panel::readSticks(uint32_t now, const Axes &adc, Input &out) {
    // A missing common supply must never look like three full deflections.
    if (*std::max_element(adc.begin(), adc.end()) < 32) {
        stage_ = Stage::Center;
        polarity_ = {};
        sticks_ = {};
        boot_ = now;
    }
    if (stage_ == Stage::Center && now - boot_ < kPowerMs) {
        stillSince_ = now;
        filtered_ = anchor_ = adc;
        return;
    }
    bool still = true;
    for (unsigned i = 0; i < 3; ++i) {
        filtered_[i] += (adc[i] - filtered_[i]) / 2;
        const int v = filtered_[i];
        auto &r = cal_[i];
        if (stage_ == Stage::Center) {
            still &= plausible(v) && std::abs(v - anchor_[i]) <= 48;
            if (saved_) still &= normalize(v, r) == 0;
        } else if (stage_ != Stage::Ready) {
            // X follows the fitted joystick even when the left stop is visited
            // first. The two Y axes still learn their positive (up) direction.
            if (!polarity_[i] && std::abs(v - r.center) >= kTravel)
                polarity_[i] = i == 0 ? board::kLeftXPolarity : (v > r.center ? 1 : -1);
            if ((v - r.positive) * polarity_[i] > 0) r.positive = int16_t(v);
            if ((v - r.negative) * polarity_[i] < 0) r.negative = int16_t(v);
            still &= std::abs(v - r.center) <= 80;
        } else {
            // Do not let the smoothing tail send another thrust command
            // after a physical return to neutral.
            const int raw = normalize(adc[i], r);
            const bool atRest = raw == 0;
            // The integer filter otherwise sticks one count short at a
            // calibrated endpoint, and the jitter gate can hide full travel.
            if (atRest || std::abs(raw) == 255) filtered_[i] = adc[i];
            // Suppress jitter before mixing. Applying a tolerance separately
            // to M1/M4 would leave different duties on a straight course.
            const int value = normalize(filtered_[i], r);
            if (value == 0 || std::abs(value) == 255 || value * sticks_[i] < 0
                || std::abs(value - sticks_[i]) >= 3) sticks_[i] = value;
            out.sticks[i] = sticks_[i];
            still &= atRest;
        }
    }
    if (!still) {
        stillSince_ = now;
        anchor_ = filtered_;
    }
    out.centered = still && now - stillSince_ >= kCenterMs;
    if (stage_ == Stage::Center && out.centered) {
        if (!saved_) {
            for (unsigned i = 0; i < 3; ++i) {
                const auto c = int16_t(filtered_[i]);
                cal_[i] = {c, c, c};
            }
        }
        stage_ = saved_ ? Stage::Ready : Stage::Travel;
    } else if (stage_ == Stage::Travel && out.centered && validCalibration(cal_)) {
        stage_ = Stage::Confirm;
    }
    out.valid = stage_ == Stage::Ready;
}

Action Panel::buttons(uint32_t now, const Sample &raw, Input &out) {
    const bool aEdge = a_.update(now, raw.a);
    const bool bEdge = b_.update(now, raw.b);
    const bool fEdge = func_.update(now, raw.func);
    const bool stopEdge = stop_.update(now, raw.stop);
    out.taps = {stopEdge && stop_.state, bEdge && b_.state,
                fEdge && func_.state, aEdge && a_.state};

    // The controller decides whether STOP is an emergency or a local key.
    // Never debounce the leading edge of an emergency.
    if (raw.stop) lastStop_ = now;
    if (raw.stop || (stopHeld_ && now - lastStop_ < kDebounceMs)) {
        const bool first = !stopHeld_;
        stopHeld_ = true;
        released_ = false;
        hold_ = Hold::None;
        if (raw.stop && !stopChord_ && (raw.a || raw.b || raw.func)) {
            stopChord_ = true;
            return Action::Emergency;
        }
        return first ? Action::KeyStop : Action::None;
    }
    stopHeld_ = stopChord_ = false;
    if (raw.b || b_.state) {
        const bool single = released_ && !raw.func && !func_.state && !raw.a && !a_.state;
        hold_ = Hold::None;
        if (b_.state) released_ = false;
        return single && out.taps[1] ? Action::KeyB : Action::None;
    }
    if (!raw.a && !a_.state && !raw.func && !func_.state) {
        // An interrupted attempt at turning the page must not change the gear.
        const bool tap = released_ && hold_ == Hold::Func && out.centered && now - heldSince_ < 550;
        released_ = true;
        hold_ = Hold::None;
        return tap ? Action::Speed : Action::None;
    }
    if (!out.valid && stage_ != Stage::Confirm) released_ = false;
    if (!released_) return Action::None;
    if (fEdge && func_.state && out.valid) {
        hold_ = Hold::Func;
        heldSince_ = func_.since;
    }
    if (a_.state && func_.state && hold_ == Hold::Func) {
        hold_ = Hold::Reset;
        heldSince_ = now;
    }
    if (hold_ == Hold::Reset) {
        if (!raw.a || !raw.func || !out.centered) {
            hold_ = Hold::Done;
        } else if (now - heldSince_ >= kLongMs) {
            hold_ = Hold::Done;
            return Action::Reset;
        }
    }
    if (out.taps[3] && !raw.func && !func_.state && hold_ == Hold::None) {
        released_ = false;
        return Action::KeyA;
    }
    if (hold_ == Hold::Func && func_.state && raw.func && !raw.a && !a_.state) {
        const auto elapsed = now - heldSince_;
        if (elapsed >= kLongMs) {
            hold_ = Hold::Done;  // One page per continuous press.
            return Action::NextPage;
        }
        out.pageProgress = elapsed * 100 / kLongMs;
    }
    return Action::None;
}

Input Panel::sample(uint32_t now, const Sample &raw) {
    Input out;
    out.aDown = raw.a;
    out.stopDown = raw.stop;
    readSticks(now, raw.adc, out);
    out.action = buttons(now, raw, out);
    if (out.action == Action::KeyA && stage_ == Stage::Confirm && out.centered) {
        out.action = Action::Save;
        saved_ = true;
        stage_ = Stage::Ready;
    }
    return out;
}
}  // namespace rc
