#include "Panel.h"
#include "RemoteBoard.h"

#include <algorithm>
#include <cstdlib>

namespace rc {
namespace {
constexpr int kTravel = 550;  // Minimum ADC excursion on each side of center.
constexpr uint32_t kPowerMs = 300;  // U11 delays JOY_3V3 after EN.
constexpr int kDeadZone = 10;  // Inclusive on the calibrated -255..255 scale.
constexpr int kNominalFullPercent = 75;  // Sticks may never reach the ADC rails.
constexpr int kMeasuredFullPercent = 95; // Keep the travel of a measured endpoint.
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
    const int endpoint = positive ? r.positive : r.negative;
    const int span = std::abs(endpoint - r.center);
    const int dead = std::max(90, span * 8 / 100);
    // Keep the original ADC threshold for +/-11 so the outer margin
    // cannot turn neutral noise into a command.
    constexpr int first = kDeadZone + 1;
    const int start = dead + ((span - dead) * first + 254) / 255;
    const int distance = std::abs(delta);
    if (span <= dead || distance < start) return 0;
    const bool nominal = endpoint == 0 || endpoint == 4095;
    const int full = span * (nominal ? kNominalFullPercent : kMeasuredFullPercent) / 100;
    const int value = distance >= full ? 255
        : first + (distance - start) * (255 - first) / (full - start);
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
    boot_ = now;
    filtered_ = latest_ = previous_ = initial.adc;
    const auto factory = [](int sign) -> AxisRange {
        return sign < 0 ? AxisRange{4095, 2048, 0} : AxisRange{0, 2048, 4095};
    };
    cal_ = validCalibration(saved) ? saved : Calibration{
        factory(board::kLeftXPolarity), factory(board::kLeftYPolarity),
        factory(board::kRightYPolarity)};
    auto &x = cal_[0];
    if ((x.positive - x.negative) * board::kLeftXPolarity > 0) return false;
    std::swap(x.negative, x.positive);
    return true;
}

void Panel::restoreCalibration(const Calibration &previous) {
    cal_ = previous;
    sticks_ = {};
    filtered_ = previous_ = latest_;
}

void Panel::readSticks(uint32_t now, const Axes &adc, Input &out) {
    // Start without waiting for a stable midpoint. A faulty common supply
    // must still disarm immediately and recover for 300 ms before reuse.
    if (stage_ == Stage::Starting && now - boot_ < kPowerMs) return;
    if (*std::max_element(adc.begin(), adc.end()) < 32) {
        stage_ = Stage::Fault;
        boot_ = now;
    }
    if (stage_ == Stage::Fault && now - boot_ < kPowerMs) {
        filtered_ = latest_ = previous_ = adc;
        sticks_ = {};
        return;
    }
    if (stage_ != Stage::Ready) filtered_ = latest_ = previous_ = adc;
    stage_ = Stage::Ready;
    out.valid = true;
    for (unsigned i = 0; i < 3; ++i) {
        const auto &r = cal_[i];
        const int low = std::min(previous_[i], latest_[i]);
        const int high = std::max(previous_[i], latest_[i]);
        const int median = std::max(low, std::min(adc[i], high));
        previous_[i] = latest_[i];
        latest_[i] = adc[i];
        // Reject one-sample excursions. Return to neutral on the first
        // physical center sample, without waiting out the filter tail.
        const int raw = normalize(adc[i], r);
        out.rawCentered &= raw == 0;
        if (!raw) {
            filtered_[i] = previous_[i] = adc[i];
        } else if (std::abs(normalize(median, r)) == 255) {
            filtered_[i] = median;
        } else {
            filtered_[i] += (median - filtered_[i]) / 2;
        }
        const int value = normalize(filtered_[i], r);
        if (!value || std::abs(value) == 255 || value * sticks_[i] < 0
            || std::abs(value - sticks_[i]) >= 3) sticks_[i] = value;
    }
    out.sticks = sticks_;
    out.centered = sticks_ == Axes{};
}

Action Panel::calibrate(uint32_t now, const Axes &adc, Input &out) {
    const uint32_t elapsed = now - heldSince_;
    out.calibrationProgress = elapsed * 100 / kLongMs;
    // Use the end of the hold so the operator can release both sticks first.
    if (elapsed >= sampleAt_) {
        samples_[count_++ % samples_.size()] = adc;
        // Schedule against the hold clock so 7-8 ms scans don't drift
        // into a 14-16 ms sampling period and lose half the window.
        sampleAt_ = (elapsed / 10 + 1) * 10;
    }
    if (elapsed < kLongMs) return Action::None;
    hold_ = Hold::Done;
    out.calibrationProgress = 0;
    if (count_ < 21) return Action::Unstable;
    const auto length = std::min<size_t>(count_, samples_.size());
    Calibration candidate = cal_;
    for (unsigned axis = 0; axis < 3; ++axis) {
        std::array<int, 41> values;
        for (unsigned i = 0; i < length; ++i) values[i] = samples_[i][axis];
        std::sort(values.begin(), values.begin() + length);
        const int middle = values[length / 2];
        // Reject moving sticks, while ignoring a few isolated ADC glitches.
        if (values[length - 1 - length / 10] - values[length / 10] > 240 ||
            std::abs(adc[axis] - middle) > 320)
            return Action::Unstable;
        candidate[axis].center = int16_t(middle);
    }
    if (!validCalibration(candidate)) return Action::Unstable;
    restoreCalibration(candidate);
    out.sticks = {};
    out.centered = true;
    return Action::Save;
}

Action Panel::buttons(uint32_t now, const Sample &raw, Input &out, Page page) {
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
    if (!out.valid) {
        released_ = false;
        hold_ = Hold::None;
    }
    if (!released_) return Action::None;
    if (page == Page::Test && out.taps[3] && !raw.func && !func_.state && hold_ == Hold::None) {
        hold_ = Hold::Calibrate;
        heldSince_ = a_.since;
        count_ = 0;
        sampleAt_ = 1500;
    }
    if (hold_ == Hold::Calibrate) {
        if (page == Page::Test && raw.a && !raw.func && !func_.state)
            return calibrate(now, raw.adc, out);
        hold_ = Hold::Done;
    }
    if (fEdge && func_.state && hold_ == Hold::None) {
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

Input Panel::sample(uint32_t now, const Sample &raw, Page page) {
    Input out;
    out.aDown = raw.a;
    out.stopDown = raw.stop;
    readSticks(now, raw.adc, out);
    out.action = buttons(now, raw, out, page);
    return out;
}
}  // namespace rc
