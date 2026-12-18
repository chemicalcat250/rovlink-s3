#include "Screen.h"
#include "Labels.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

namespace rc {

ScreenState snapshot(const Remote &remote, const Panel &panel, const Sample &raw,
                     const Input &in, uint32_t now) {
    ScreenState s;
    s.link = remote.port();
    s.health = remote.health();
    s.benchReplies = remote.benchReplies();
    s.stage = panel.stage();
    s.page = remote.page();
    s.notice = remote.notice(now);
    s.zeroMask = remote.zeroMask();
    s.cap = remote.speedLimit();
    s.armed = remote.armed();
    s.centered = in.centered;
    s.stopping = remote.stopping();
    s.emergency = remote.emergency();
    s.selfTest = remote.selfTest();
    s.pageProgress = remote.pageProgress();
    s.calibrationProgress = in.calibrationProgress;
    s.keyCounts = remote.keyCounts();
    s.selectedMotor = remote.selectedMotor();
    s.directionMask = remote.directionMask();
    s.wiredSwapped = remote.wiredSwapped();
    s.sticks = in.sticks;
    s.keys = raw.keys();
    s.outputs = remote.confirmedOutputs();
    s.sensors = remote.telemetry();
    return s;
}

namespace {
using art::Mask;
// 台架测试, 状态包. Same Noto Sans SC 12 px, weight 650 and 2-bit masks as Labels.h.
constexpr uint8_t benchLabelData[] = {
    0,1,0,0,0,0,0,0,0,0,0,0,224,0,0,3,85,129,246,15,76,2,176,2,
    29,29,252,239,255,64,13,119,195,2,156,209,1,30,56,59,52,0,215,221,64,254,191,253,
    255,31,202,94,14,203,117,119,30,192,66,86,0,231,125,170,66,115,221,93,135,122,0,0,
    0,4,48,0,0,92,119,195,245,47,224,255,47,255,255,127,16,215,221,112,48,10,40,0,
    11,208,111,0,220,118,55,28,140,2,10,192,2,222,125,64,211,69,12,127,235,137,255,191,
    248,49,248,161,168,66,211,251,246,225,0,44,5,12,16,88,130,184,36,4,56,0,0,0,
    0,0,0,0,0,0,0,0,0,
};
constexpr Mask benchLabel{47,13,benchLabelData};
constexpr uint8_t replyLabelData[] = {
    0,0,0,0,0,0,0,0,0,208,192,9,0,52,0,64,2,0,212,192,41,0,120,0,
    128,7,4,237,192,17,252,255,255,224,255,63,248,254,127,0,237,1,184,0,40,208,229,23,
    0,139,7,232,255,40,224,208,3,228,122,110,208,192,44,248,224,3,104,176,164,208,234,44,
    221,176,10,96,118,36,208,85,30,208,56,29,116,163,116,208,0,80,208,29,120,104,87,174,
    208,1,180,208,10,96,24,255,87,128,255,127,
};
constexpr Mask replyLabel{36,12,replyLabelData};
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

    void middle(int cy, Mask mask, Color color, int cx = 64) {
        label(cx - (mask.w + 1) / 2, cy, mask, color);
    }

    static int digitWidth(char c, const Mask *digits) {
        if (c == '.') return digits[10].w + 2;
        return digits == art::tiny ? 7 : digits == art::compact ? 11 : 8;
    }

    void number(int right, int cy, const char *text, Color color, const Mask *digits = art::small) {
        const char *p = text;
        while (*p) ++p;
        while (p > text) {
            const char c = *--p;
            const int index = c == '.' ? 10 : c == '-' ? 11 : c == '+' ? 12 : c - '0';
            const Mask digit = digits[index];
            const int width = digitWidth(c, digits);
            right -= width;
            const int baseline = c == '.' ? (digits[0].h - digit.h) / 2 : 0;
            label(right + (width - digit.w) / 2, cy + baseline, digit, color);
        }
    }

    void centeredNumber(int cx, int cy, const char *text, Color color, const Mask *digits,
                        bool degrees = false) {
        int width = 0;
        for (const char *p = text; *p; ++p) width += digitWidth(*p, digits);
        const int right = cx + (width - (degrees ? 6 : 0)) / 2;
        number(right, cy, text, color, digits);
        if (degrees) label(right + 1, cy - 3, art::degree, color);
    }

    void header(const ScreenState &s) {
        const auto link = s.link == Link::Radio ? art::radio : art::wired;
        bar(0, 0, 128, 18, panel);
        if (s.stage == Stage::Ready && s.page != Page::Info && !s.stopping) {
            const bool test = s.page == Page::Test;
            label(4, 8, test ? art::selfTest : art::direction, white);
            const auto tag = test ? link : art::local;
            label(124 - tag.w, 8, tag, aqua);
        } else if (s.health == Health::Bench && !s.stopping) {
            bar(4, 6, 5, 5, mint);
            label(12, 8, link, white);
            label(124 - benchLabel.w, 8, benchLabel, mint);
        } else {
            const bool ready = s.health == Health::Ready && !s.stopping;
            bar(4, 6, 5, 5, ready ? mint : amber);
            label(12, 8, link, white);
            label(54, 8, s.cap == 80 ? art::low : s.cap == 160 ? art::medium : art::high, muted);
            if (!ready || s.stage != Stage::Ready) {
                char cap[8];
                std::snprintf(cap, sizeof(cap), "%d", s.cap);
                number(123, 8, cap, white);
            } else {
                const auto status = s.armed ? art::active : s.centered ? art::standby : art::center;
                label(124 - status.w, 8, status, s.armed ? mint : s.centered ? white : amber);
            }
        }
        if (s.stage == Stage::Ready) {
            for (unsigned i = 0; i < 3; ++i)
                bar(i * 43, 17, 42, 2, unsigned(s.page) == i ? aqua : track);
        }
    }

    void holdBar(Mask hint, unsigned percent, Color color) {
        bar(0, 112, 128, 16, panel);
        label(4, 120, hint, white);
        bar(53, 118, 71, 5, track);
        bar(53, 118, 71 * std::min(percent, 100U) / 100, 5, color);
    }

    enum class Icon { Alert, Waiting };
    void notice(Color color, Mask title, Mask hint, Icon icon = Icon::Alert) {
        for (int y = -15; y <= 15; ++y) {
            for (int x = -15; x <= 15; ++x) {
                const int d = x*x + y*y;
                if (d <= 225 && d >= 158) pixels[128 * (47 + y) + 64 + x] = color;
            }
        }
        if (icon == Icon::Waiting) {
            for (int x : {56, 63, 70}) bar(x, 46, 3, 3, color);
        } else {
            bar(62, 38, 4, 11, color);
            bar(62, 52, 4, 4, color);
        }
        middle(81, title, color);
        middle(104, hint, white);  // Leave rows 112–127 clear for the page hold bar.
    }

    void selfTest(const ScreenState &s) {
        const Mask axes[] = {art::lx, art::ly, art::ry};
        for (unsigned i = 0; i < 3; ++i) {
            const int y = 30 + 17 * i;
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
        constexpr int widths[] = {35, 24, 35, 24};
        int x = 2;
        for (unsigned i = 0; i < 4; ++i) {
            const int cx = x + (widths[i] + 1) / 2;
            bar(x, 76, widths[i], 18, s.keys[i] ? aqua : track);
            middle(85, keys[i], s.keys[i] ? navy : white, cx);
            char count[4];
            std::snprintf(count, sizeof(count), "%u", std::min(s.keyCounts[i], 999U));
            centeredNumber(cx, 103, count, s.keyCounts[i] ? mint : muted, art::tiny);
            x += widths[i] + 2;
        }
        bar(0, 112, 128, 16, panel);
        if (s.calibrationProgress) {
            holdBar(art::release, s.calibrationProgress, amber);
        } else if (s.notice == Notice::Calibrated) {
            middle(120, art::calibrated, mint);
        } else if (s.notice == Notice::Unstable) {
            middle(120, art::unstable, amber);
        } else if (s.notice == Notice::CalibrationFailed) {
            middle(120, art::failed, red);
        } else {
            label(3, 120, art::changePage, aqua);
            label(125 - art::calKey.w, 120, art::calKey, white);
        }
    }

    void direction(const ScreenState &s) {
        const Mask names[] = {art::port, art::vertical, art::starboard};
        const Mask ids[] = {art::m1, art::m2, art::m4};
        for (unsigned i = 0; i < 4; ++i) {
            const int y = 29 + i * 20;
            const bool selected = s.selectedMotor == i;
            if (selected) {
                bar(0, y - 9, 128, 18, band);
                bar(0, y - 9, 3, 18, aqua);
            }
            if (i == 3) {
                label(8, y, art::wired, selected ? aqua : muted);
                middle(y, s.wiredSwapped ? art::wireSwapped : art::wireNormal,
                       s.wiredSwapped ? amber : mint, 88);
            } else {
                const bool reversed = s.directionMask & (1U << i);
                label(8, y, ids[i], selected ? aqua : muted);
                label(36, y, names[i], white);
                middle(y, reversed ? art::inverted : art::normal, reversed ? amber : mint, 95);
            }
        }
        bar(0, 98, 128, 30, panel);
        middle(105, art::selectKey, white, 32);
        middle(105, s.selectedMotor == 3 ? art::switchKey : art::flipKey, white, 96);
        middle(120, art::changePage, aqua);
    }

    void feedback(const ScreenState &s) {
        Mask message;
        Color color = mint;
        switch (s.notice) {
        case Notice::Zeroed: {
            // List this press only. A missing sensor can still have an older reference.
            const Mask sensors[] = {art::depthName, art::rangeName, art::imuName};
            int width = art::zeroed.w;
            for (unsigned i = 0; i < 3; ++i)
                if (s.zeroMask & (1U << i)) width += sensors[i].w + 4;
            bar(0, 98, 128, 15, panel);
            int x = (128 - width) / 2;
            label(x, 105, art::zeroed, white);
            x += art::zeroed.w;
            for (unsigned i = 0; i < 3; ++i) {
                if (!(s.zeroMask & (1U << i))) continue;
                label(x + 4, 105, sensors[i], mint);
                x += sensors[i].w + 4;
            }
            return;
        }
        case Notice::NoSample: message = art::noSample; color = amber; break;
        case Notice::Center: message = art::neutral; color = amber; break;
        case Notice::Saved: message = art::saved; break;
        case Notice::SaveFailed: message = art::failed; color = red; break;
        default: return;
        }
        bar(0, 98, 128, 15, panel);
        middle(105, message, color);
    }

    void instruments(const ScreenState &s, uint32_t now) {
        const auto &t = s.sensors;
        char value[16];
        bar(0, 19, 128, 34, band);
        bar(63, 23, 1, 26, track);
        const Reading distances[] = {t.depth, t.range};
        const bool relative[] = {t.depthRelative, t.rangeRelative};
        const Mask units[] = {t.depthRelative ? art::depthDiff : art::depth,
                              t.rangeRelative ? art::distanceDiff : art::distance};
        for (int i = 0; i < 2; ++i) {
            const auto &d = distances[i];
            const int x = 32 + 64 * i;
            const bool ok = d.fresh(now) && std::abs(d.value) < 99.995f;
            middle(27, units[i], relative[i] ? mint : aqua, x);
            if (ok) std::snprintf(value, sizeof(value), "%.2f",
                                  std::abs(d.value) < 0.005f ? 0.0 : double(d.value));
            centeredNumber(x, 44, ok ? value : "--", ok ? white : muted, art::compact);
        }

        const Reading angles[] = {t.yaw, t.pitch, t.roll};
        const Mask labels[] = {t.imuRelative ? art::yawDiff : art::yaw,
                               t.imuRelative ? art::pitchDiff : art::pitch,
                               t.imuRelative ? art::rollDiff : art::roll};
        for (int i = 0; i < 3; ++i) {
            const auto &a = angles[i];
            const int x = 21 + 43 * i;
            const bool ok = a.fresh(now) && std::abs(a.value) <= 180.01f;
            middle(61, labels[i], t.imuRelative ? mint : aqua, x);
            if (ok) std::snprintf(value, sizeof(value), "%d", int(std::lround(a.value)));
            centeredNumber(x, 76, ok ? value : "--", ok ? white : muted, art::small, ok);
        }

        const bool tempOk = t.temperature.fresh(now) && std::abs(t.temperature.value) < 99.95f;
        if (tempOk) std::snprintf(value, sizeof(value), "%.1f", double(t.temperature.value));
        label(3, 91, art::temp, muted);
        number(59, 91, tempOk ? value : "--", white, art::tiny);
        label(61, 91, art::celsius, muted);
        // Compact bipolar bars show confirmed output in M1 / M2 / M4 order.
        for (unsigned i = 0; i < 3; ++i) {
            const int x = 83 + 17 * i;
            const int pwm = s.outputs[i];
            const int width = (std::abs(pwm) * 7 + 254) / 255;
            bar(x - 7, 89, 15, 4, track);
            bar(pwm < 0 ? x - width : x + 1, 89, width, 4, pwm < 0 ? amber : mint);
            bar(x, 87, 1, 8, muted);
        }

        bar(0, 98, 128, 30, panel);
        if (s.health == Health::Bench) {
            label(5, 105, replyLabel, white);
            std::snprintf(value, sizeof(value), "%lu", static_cast<unsigned long>(s.benchReplies));
            number(123, 105, value, mint, art::tiny);
            middle(120, s.wiredSwapped ? art::wireSwapped : art::wireNormal, aqua);
        } else if (s.armed) {
            label(4, 105, art::killKey, red);
            label(76, 105, art::stopKeys, white);
            middle(120, art::speedPage, aqua);
        } else {
            label(5, 105, art::zeroKey, white);
            label(123 - art::linkKey.w, 105, art::linkKey, white);
            label(5, 120, art::changePage, aqua);
            label(89, 120, art::armKey, s.centered ? mint : muted);
        }
    }
};
}  // namespace

void Screen::render(const ScreenState &s, uint32_t now) {
    Painter p{pixels};
    p.bar(0, 0, size, size, navy);
    p.header(s);
    if (s.stopping) p.notice(s.emergency ? red : amber, s.emergency ? art::emergency : art::stopping, art::pending);
    else if (s.page == Page::Info && s.health == Health::Locked) p.notice(red, art::locked, art::unlock);
    else if (s.stage == Stage::Fault) p.notice(red, art::stickFault, art::checkPower);
    else if (s.stage == Stage::Starting) return;
    else if (s.page == Page::Test) p.selfTest(s);
    else if (s.page == Page::Direction) {
        p.direction(s);
        p.feedback(s);
    } else if (s.health == Health::Fault) p.notice(red, art::fault, art::pwm);
    else if (s.health == Health::Busy) p.notice(amber, art::busy, art::handover);
    else if (s.health == Health::Connecting) {
        p.notice(amber, art::wait, s.link == Link::Radio ? art::toWired : art::toRadio,
                 Painter::Icon::Waiting);
        p.middle(121, art::changePage, aqua);
    } else {
        p.instruments(s, now);
        if (!s.armed) p.feedback(s);
    }
    if (s.pageProgress && !s.stopping && s.stage == Stage::Ready) {
        const Mask next = s.page == Page::Info ? art::testNext :
                          s.page == Page::Test ? art::dirNext : art::infoNext;
        p.holdBar(next, s.pageProgress, aqua);
    }
}
}  // namespace rc
