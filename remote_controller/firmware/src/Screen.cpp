#include "Screen.h"
#include "Labels.h"
#include "RemoteBoard.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace rc {

ScreenState snapshot(const Remote &remote, const Panel &panel, const Sample &raw,
                     const Input &in, uint32_t now) {
    ScreenState s;
    s.link = remote.port();
    s.health = remote.health();
    s.stage = panel.stage();
    s.zero = remote.zeroNotice(now);
    s.cap = remote.speedLimit();
    s.armed = remote.armed();
    s.centered = in.centered;
    s.stopping = remote.stopping();
    s.emergency = remote.emergency();
    s.selfTest = remote.selfTest();
    s.testProgress = remote.selfTestProgress(now);
    s.sticks = in.sticks;
    s.keys = raw.keys();
    if (s.stage == Stage::Travel || s.stage == Stage::Confirm) s.endpoint = panel.nextEndpoint();
    s.adc = raw.adc;
    s.outputs = remote.confirmedOutputs();
    s.sensors = remote.telemetry();
    return s;
}

namespace {
using art::Mask;
using Color = uint16_t;
constexpr Color navy = 0x0863, panel = 0x1106, band = 0x0968, track = 0x29e9;
constexpr Color white = 0xffff, muted = 0xa63b, aqua = 0x36fd, mint = 0x46f5;
constexpr Color amber = 0xfde8, red = 0xfa69;

Color blend(Color bg, Color fg, unsigned alpha) {
    if (alpha == 3) return fg;
    const auto mix = [=](unsigned mask) {
        return ((bg & mask) * (3 - alpha) + (fg & mask) * alpha) / 3 & mask;
    };
    return Color(mix(0xf800) | mix(0x07e0) | mix(0x001f));
}

struct Painter {
    uint16_t *pixels;

    void bar(int x, int y, int w, int h, Color color) {
        assert(x >= 0 && y >= 0 && x + w <= 128 && y + h <= 128);
        for (int row = y; row < y + h; ++row)
            std::fill_n(pixels + row * 128 + x, w, color);
    }

    // Labels are placed by left edge and vertical midpoint.
    void label(int x, int cy, Mask mask, Color color) {
        const int y = cy - mask.h / 2;
        assert(x >= 0 && y >= 0 && x + mask.w <= 128 && y + mask.h <= 128);
        unsigned i = 0;
        for (int row = y; row < y + mask.h; ++row) {
            for (int col = x; col < x + mask.w; ++col, ++i) {
                const unsigned a = mask.pixels[i / 4] >> (2 * (i % 4)) & 3;
                auto &pixel = pixels[row * 128 + col];
                if (a) pixel = blend(pixel, color, a);
            }
        }
    }

    void middle(int cy, Mask mask, Color color) {
        label((128 - mask.w) / 2, cy, mask, color);
    }

    void number(int right, int cy, const char *text, Color color, const Mask *digits = art::small) {
        const int advance = digits == art::tiny ? 7 : digits == art::large ? 17 :
                            digits == art::compact ? 11 : 8;
        const char *p = text;
        while (*p) ++p;
        while (p > text) {
            const char c = *--p;
            const int index = c == '.' ? 10 : c == '-' ? 11 : c == '+' ? 12 : c - '0';
            const Mask digit = digits[index];
            const int width = c == '.' ? digit.w + 2 : advance;
            right -= width;
            const int baseline = c == '.' ? (digits[0].h - digit.h) / 2 : 0;
            label(right + (width - digit.w) / 2, cy + baseline, digit, color);
        }
    }

    void header(const ScreenState &s) {
        bar(0, 0, 128, 21, panel);
        if (s.selfTest) {
            const bool radio = s.link == Link::Radio;
            label(5, 10, art::selfTest, aqua);
            const auto link = radio ? art::radio : art::wired;
            label(123 - link.w, 10, link, white);
            return;
        }
        const Color link = s.stopping || s.health == Health::Connecting ? amber : mint;
        bar(5, 8, 5, 5, link);
        label(15, 10, s.link == Link::Radio ? art::radio : art::wired, white);
        const int gear = s.cap == 80 ? 1 : s.cap == 160 ? 2 : 3;
        label(65, 10, gear == 1 ? art::low : gear == 2 ? art::medium : art::high, muted);
        char cap[8];
        std::snprintf(cap, sizeof(cap), "%d", s.cap);
        number(122, 10, cap, white);
    }

    enum class Icon { Alert, Waiting, Check };
    void notice(Color color, Mask title, Mask hint, Icon icon = Icon::Alert) {
        for (int y = -15; y <= 15; ++y) {
            for (int x = -15; x <= 15; ++x) {
                const int d = x*x + y*y;
                if (d <= 225 && d >= 158) pixels[128 * (47 + y) + 64 + x] = color;
            }
        }
        if (icon == Icon::Waiting) {
            for (int x : {56, 63, 70}) bar(x, 46, 3, 3, color);
        } else if (icon == Icon::Check) {
            for (int i = 0; i < 6; ++i) bar(55 + i, 45 + i, 3, 4, color);
            for (int i = 0; i < 12; ++i) bar(60 + i, 50 - i, 3, 4, color);
        } else {
            bar(62, 38, 4, 11, color);
            bar(62, 52, 4, 4, color);
        }
        middle(81, title, color);
        middle(108, hint, white);
    }

    void calibration(const ScreenState &s) {
        const Mask steps[] = {art::right, art::left, art::forward, art::back, art::up, art::down, art::release};
        const Mask names[] = {art::lx, art::ly, art::ry};
        const bool center = s.stage == Stage::Center;
        const bool done = s.stage == Stage::Confirm && s.centered;
        const unsigned step = center ? 0 : s.endpoint;
        if (s.health == Health::Locked) middle(33, art::lockedCal, red);
        else {
            label(5, 33, art::setup, white);
            label(99, 33, art::adc, muted);
        }
        for (unsigned i = 0; i < 3; ++i) {
            const int y = 54 + 17 * i;
            const bool active = !center && i == step / 2;
            const Color color = active ? aqua : i * 2 < step ? mint : muted;
            label(5, y, names[i], color);
            bar(35, y - 2, 49, 4, track);
            // Match physical X movement while keeping the numeric ADC value raw.
            const int level = i == 0 && board::kLeftXPolarity < 0 ? 4095 - s.adc[i] : s.adc[i];
            bar(35, y - 2, level * 49 / 4095, 4, color);
            bar(59, y - 4, 1, 8, white);
            char value[8];
            std::snprintf(value, sizeof(value), "%d", s.adc[i]);
            number(123, y, value, color);
        }
        for (unsigned i = 0; i < 6; ++i)
            bar(5 + i * 20, 100, 18, 2, i < step ? mint : track);
        middle(115, done ? art::save : center ? art::release : steps[step], done ? mint : aqua);
    }

    void selfTest(const ScreenState &s) {
        const Mask axes[] = {art::lx, art::ly, art::ry};
        for (unsigned i = 0; i < 3; ++i) {
            const int y = 34 + 18 * i;
            const int v = s.sticks[i];
            const Color ink = v < 0 ? amber : v > 0 ? mint : muted;
            label(5, y, axes[i], white);
            bar(32, y - 2, 53, 5, track);
            const int width = (std::abs(v) * 26 + 254) / 255;
            bar(v < 0 ? 58 - width : 59, y - 2, width, 5, ink);
            bar(58, y - 5, 1, 11, white);
            char value[8];
            std::snprintf(value, sizeof(value), v > 0 ? "+%d" : "%d", v);
            number(123, y, value, ink);
        }
        const Mask keys[] = {art::keyStop, art::keyB, art::keyFunc, art::keyA};
        constexpr int widths[] = {36, 21, 38, 21};
        int x = 3;
        for (unsigned i = 0; i < 4; ++i) {
            const Color highlight = i == 0 ? red : aqua;
            bar(x, 84, widths[i], 20, s.keys[i] ? highlight : track);
            label(x + (widths[i] - keys[i].w) / 2, 94, keys[i], s.keys[i] ? navy : white);
            x += widths[i] + 2;
        }
        middle(116, art::localOnly, amber);
    }

    void instruments(const ScreenState &s, uint32_t now) {
        label(5, 33, s.armed ? art::active : art::standby, s.armed ? mint : white);
        const auto key = s.armed ? art::stopKey : s.centered ? art::armKey : art::center;
        label(123 - key.w, 33, key, muted);

        const auto &t = s.sensors;
        const bool depthOk = t.depth.fresh(now) && std::abs(t.depth.value) < 99.99f;
        bar(0, 45, 128, 36, band);
        label(5, 55, art::depth, white);
        if (depthOk) label(5, 71, t.zeroed ? art::relative : art::uncal, t.zeroed ? aqua : amber);
        char value[16];
        if (depthOk) std::snprintf(value, sizeof(value), "%.2f", double(t.depth.value));
        const auto digits = depthOk && std::strlen(value) > 4 ? art::compact : art::large;
        number(108, 63, depthOk ? value : "--", white, digits);
        label(111, 69, art::meter, aqua);

        const bool tempOk = t.temperature.fresh(now) && std::abs(t.temperature.value) < 99.9f;
        if (tempOk) std::snprintf(value, sizeof(value), "%.1f", double(t.temperature.value));
        const auto tempDigits = tempOk && std::strlen(value) > 4 ? art::tiny : art::small;
        number(36, 91, tempOk ? value : "--", white, tempDigits);
        label(39, 91, art::celsius, muted);
        bar(55, 85, 1, 12, track);
        label(59, 91, art::distance, muted);
        const bool rangeOk = t.range.fresh(now);
        if (rangeOk) std::snprintf(value, sizeof(value), "%.2f", double(t.range.value));
        number(113, 91, rangeOk ? value : "--", white);
        label(115, 92, art::meter, muted);
        bar(0, 102, 128, 26, panel);
        const Mask ids[] = {art::m1, art::m2, art::m4};
        for (unsigned i = 0; i < 3; ++i) {
            const int x = 22 + 42 * i;
            const int pwm = s.outputs[i];
            const Color ink = pwm < 0 ? amber : pwm ? mint : muted;
            label(x - 19, 111, ids[i], ink);
            std::snprintf(value, sizeof(value), "%d", std::abs(pwm));
            number(x + 19, 111, value, white, art::tiny);
            bar(x - 18, 120, 37, 4, track);
            const int w = (std::abs(pwm) * 18 + 254) / 255;
            bar(pwm < 0 ? x - w : x + 1, 120, w, 4, ink);
            bar(x, 119, 1, 6, muted);
        }
    }
};
}  // namespace

void Screen::render(const ScreenState &s, uint32_t now) {
    Painter p{pixels};
    p.bar(0, 0, size, size, navy);
    p.header(s);
    if (s.stopping) p.notice(s.emergency ? red : amber, s.emergency ? art::emergency : art::stopping, art::pending);
    else if (s.stage != Stage::Ready) p.calibration(s);
    else if (s.health == Health::Locked) p.notice(red, art::locked, art::unlock);
    else if (s.health == Health::Fault) p.notice(red, art::fault, art::pwm);
    else if (s.health == Health::Busy) p.notice(amber, art::busy, art::handover);
    else if (s.zero == ZeroResult::Pending) p.notice(aqua, art::zero, art::surface, Painter::Icon::Waiting);
    else if (s.zero == ZeroResult::Failed) p.notice(red, art::zeroFail, art::retry);
    else if (s.zero == ZeroResult::Success) p.notice(mint, art::zeroOk, art::updated, Painter::Icon::Check);
    else if (s.saveFailed) p.notice(amber, art::ram, art::hold);
    else if (s.selfTest) p.selfTest(s);
    else if (s.health == Health::Connecting) {
        p.notice(amber, art::wait, art::check, Painter::Icon::Waiting);
        if (s.testProgress) {
            p.bar(14, 120, 100, 3, track);
            p.bar(14, 120, std::min(s.testProgress, 100U), 3, aqua);
        }
    } else p.instruments(s, now);
}
}  // namespace rc
