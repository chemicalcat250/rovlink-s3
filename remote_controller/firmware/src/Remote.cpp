#include "Remote.h"

#include <cstring>

namespace rc {
namespace {
constexpr int kLimits[] = {80, 160, 255};
constexpr uint32_t kZeroTimeoutMs = 8000;
constexpr uint32_t kSelfTestMs = 2000;

bool equal(const char *a, const char *b) { return std::strcmp(a, b) == 0; }

bool take(const char *&p, const char *literal) {
    const auto n = std::strlen(literal);
    if (std::strncmp(p, literal, n)) return false;
    p += n;
    return true;
}

bool parseLink(const char *p, Health &result) {
    if (!take(p, "LINK,")) return false;
    const bool free = take(p, "NONE,");
    if (!free && !take(p, "LORA,") && !take(p, "RS485,")) return false;
    if (equal(p, "PWM_FAULT")) result = Health::Fault;
    else if (equal(p, "READY")) result = free ? Health::Ready : Health::Busy;
    else return false;
    return true;
}

bool parseStatus(const char *p, Axes &outputs, bool &locked) {
    if (!take(p, "STATUS,")) return false;
    const char *names[] = {"M1,", "M2,", "M4,"};
    for (unsigned i = 0; i < 3; ++i) {
        if (!take(p, names[i])) return false;
        const bool on = take(p, "ON,");
        if (!on && !take(p, "OFF,")) return false;
        int duty = 0;
        if (*p < '0' || *p > '9') return false;
        while (*p >= '0' && *p <= '9') {
            duty = duty * 10 + (*p++ - '0');
            if (duty > 255) return false;
        }
        const bool forward = take(p, ",F;");
        if ((!forward && !take(p, ",R;")) || (on && duty == 0)) return false;
        // An OFF motor still reports its previous duty and direction.
        outputs[i] = on ? (forward ? duty : -duty) : 0;
    }
    locked = equal(p, "ESTOP,1");
    return locked || equal(p, "ESTOP,0");
}

ZeroResult parseDepth(const char *p) {
    if (!take(p, "SENS,DEPTH,")) return ZeroResult::None;
    // Skip status, age, pressure, temperature, depth and reference. Empty
    // readings are legal. A failed zero can retain an earlier zeroed=1.
    for (int i = 0; i < 6; ++i) {
        p = std::strchr(p, ',');
        if (!p) return ZeroResult::None;
        ++p;
    }
    if (equal(p, "1,OK")) return ZeroResult::Success;
    if (equal(p, "0,FAILED") || equal(p, "1,FAILED")) return ZeroResult::Failed;
    if (equal(p, "0,BUSY") || equal(p, "1,BUSY")) return ZeroResult::Pending;
    return ZeroResult::None;
}
}  // namespace

int Remote::speedLimit() const { return kLimits[gear_]; }
bool Remote::stopping() const { return op_ == Op::Stop || op_ == Op::Emergency; }

void Remote::reconnect(uint32_t now) {
    op_ = Op::Hello;
    requested_ = Op::Idle;
    waiting_ = armed_ = claimed_ = false;
    drive_ = Drive{};
    telemetry_ = {};
    unsupported_ = false;
    nextRange_ = false;
    lastPoll_ = now;
    gear_ = 0;
    showGear_ = false;
    health_ = Health::Connecting;
    lastReply_ = now;
    gapMs_ = 0;
    used_ = 0;
    discard_ = false;
    if (zero_ == ZeroResult::Pending) finishZero(now, false);
}

void Remote::priority(Op stop) {
    if (op_ == Op::Emergency || op_ == stop) return;
    if (stop == Op::Emergency) gear_ = 0;
    op_ = stop;
    requested_ = Op::Idle;
    waiting_ = false;
    gapMs_ = 0;
    health_ = Health::Connecting;
    showGear_ = false;
    zero_ = ZeroResult::None;
}

void Remote::fail(uint32_t now) {
    armed_ = false;
    gear_ = 0;
    if (claimed_) {
        // The peer can execute a command even if its reply was lost.
        priority(Op::Stop);
    } else {
        reconnect(now);
        gapMs_ = 300;
    }
}

void Remote::finishZero(uint32_t now, bool ok) {
    zero_ = ok ? ZeroResult::Success : ZeroResult::Failed;
    zeroAt_ = now;
}

void Remote::onLine(const char *p, uint32_t now) {
    if (!waiting_) return;
    // A delayed OK/ERR for a preempted request cannot end a stop.
    if (!stopping() && std::strncmp(p, "ERR,", 4) == 0) {
        if (polling() && std::strncmp(p, "ERR,UNKNOWN_", 12) == 0) {
            unsupported_ = true;  // Keep manual control. Retry sensors on reconnect.
            telemetry_ = {};
            waiting_ = false;
            op_ = Op::Idle;
            lastReply_ = now;
            gapMs_ = 30;
            return;
        }
        if (equal(p, "ERR,BUSY") || equal(p, "ERR,ESTOP_ACTIVE") || equal(p, "ERR,PWM_FAULT")) {
            reconnect(now);  // Never implicitly take over from another owner.
            gapMs_ = 100;
        } else {
            fail(now);
        }
        return;
    }

    Op next = Op::Idle;
    switch (op_) {
    case Op::Hello:
        if (!equal(p, command_.expected)) return;
        next = Op::LinkInfo;
        break;
    case Op::LinkInfo:
        if (!parseLink(p, linkHealth_)) return;
        if (linkHealth_ != Health::Ready) {
            health_ = linkHealth_;
            armed_ = false;
        }
        next = Op::Status;
        break;
    case Op::Status: {
        Axes outputs{};
        bool locked;
        if (!parseStatus(p, outputs, locked)) return;
        lastStatus_ = now;
        if (claimed_) {
            if (locked || outputs != drive_.outputs()) {
                // Includes STOP/ESTOP from the other console or a peer reboot.
                // Do not automatically reapply a held stick.
                if (locked || outputs == Axes{}) {
                    reconnect(now);
                    gapMs_ = port_ == Link::Radio ? 30 : 12;
                } else {
                    fail(now);
                }
                return;
            }
        } else {
            health_ = locked ? Health::Locked : linkHealth_;
            if (outputs != Axes{} && !locked) health_ = Health::Busy;
            if (health_ != Health::Ready) armed_ = false;
        }
        break;
    }
    case Op::Drive:
        if (!equal(p, command_.expected)) return;
        drive_ = proposed_;
        lastDrive_ = now;
        break;
    case Op::Stop:
    case Op::Emergency:
    case Op::Reset:
        if (!equal(p, command_.expected)) return;
        drive_ = Drive{};
        claimed_ = false;
        health_ = Health::Connecting;
        next = Op::LinkInfo;
        break;
    case Op::Zero:
        if (!equal(p, command_.expected)) return;
        telemetry_.depth = {};
        next = Op::Depth;
        break;
    case Op::PollDepth:
        if (std::strncmp(p, "SENS,DEPTH,", 11)) return;
        telemetry_.readDepth(p, sentAt_);
        break;
    case Op::PollRange:
        if (std::strncmp(p, "SENS,RANGE,", 11)) return;
        telemetry_.readRange(p, sentAt_);
        break;
    case Op::Depth: {
        const auto result = parseDepth(p);
        if (result == ZeroResult::None) return;
        telemetry_.readDepth(p, sentAt_);
        if (result == ZeroResult::Pending) next = Op::Depth;
        else {
            finishZero(now, result == ZeroResult::Success);
            next = Op::LinkInfo;
        }
        break;
    }
    case Op::Idle: return;
    }
    peerSeen_ = true;  // Sticky across timeouts and changes of port.
    op_ = next;
    waiting_ = false;
    lastReply_ = now;
    gapMs_ = next == Op::Depth ? 250 : (port_ == Link::Radio ? 30 : 12);
}

const char *Remote::receive(Link port, uint8_t byte, uint32_t now) {
    if (selfTest_ || port != port_) return nullptr;
    if (byte != '\n') {
        if (used_ == sizeof(line_) - 1 || (byte != '\r' && (byte < 32 || byte > 126))
            || (used_ && line_[used_ - 1] == '\r')) discard_ = true;
        if (!discard_) line_[used_++] = char(byte);
        return nullptr;
    }
    if (used_ && line_[used_ - 1] == '\r') --used_;
    line_[used_] = 0;
    const bool accepted = used_ && !discard_;
    used_ = 0;
    discard_ = false;
    if (!accepted) return nullptr;
    onLine(line_, now);
    return line_;
}

unsigned Remote::selfTestProgress(uint32_t now) const {
    return aPress_ == APress::Testing ? (now - testStarted_) * 100 / kSelfTestMs : 0;
}

void Remote::checkSelfTest(uint32_t now, const Input &in) {
    if (!in.aDown) {
        aPress_ = APress::Up;
        return;
    }
    // Count across HELLO retries and port changes, but only for a press
    // that started on the waiting screen. Stop requests always win.
    const bool eligible = in.valid && !in.otherKey && health_ == Health::Connecting
        && !armed_ && !claimed_ && !stopping() && zeroNotice(now) == ZeroResult::None
        && in.action != Action::Stop && in.action != Action::Emergency;
    if (aPress_ == APress::Up) {
        aPress_ = eligible ? APress::Testing : APress::Normal;
        testStarted_ = now;
    }
    if (aPress_ != APress::Testing) return;
    if (!eligible) {
        aPress_ = APress::Cancelled;
    } else if (now - testStarted_ >= kSelfTestMs) {
        selfTest_ = true;
        aPress_ = APress::Up;
        waiting_ = false;
    }
}

void Remote::action(uint32_t now, const Input &in) {
    if (in.action == Action::Emergency || in.action == Action::Stop) {
        armed_ = false;
        priority(in.action == Action::Emergency ? Op::Emergency : Op::Stop);
        return;
    }
    if (!in.valid) {
        armed_ = false;
        if (claimed_) priority(Op::Stop);
    }
    if (!in.valid || !in.centered || stopping()) {
        requested_ = Op::Idle;
        return;
    }
    if (health_ == Health::Locked && in.action == Action::Reset && !armed_) {
        requested_ = Op::Reset;
    }
    if (health_ != Health::Ready || claimed_ || zero_ == ZeroResult::Pending) return;
    switch (in.action) {
    case Action::Arm:
        // A peer may have come online while the A key was still debouncing.
        if (aPress_ == APress::Cancelled || aPress_ == APress::Testing) break;
        if (now - lastStatus_ < 1500) {
            armed_ = true;
            showGear_ = false;
            zero_ = ZeroResult::None;
        }
        break;
    case Action::Speed:
        gear_ = (gear_ + 1) % 3;
        gearAt_ = now;
        showGear_ = true;
        break;
    case Action::Zero:
        if (!armed_) requested_ = Op::Zero;
        break;
    default: break;
    }
}

void Remote::schedule(uint32_t now, const Target &target) {
    if (op_ != Op::Idle) return;
    if (requested_ != Op::Idle) {
        if ((requested_ == Op::Reset && health_ == Health::Locked)
            || (requested_ == Op::Zero && health_ == Health::Ready && !armed_)) {
            op_ = requested_;
            if (op_ == Op::Zero) {
                zero_ = ZeroResult::Pending;
                zeroAt_ = now;
            }
            health_ = Health::Connecting;
        }
        requested_ = Op::Idle;
    } else if (claimed_ && now - lastStatus_ >= 800) {
        op_ = Op::Status;
    } else if (armed_ && health_ == Health::Ready && !target.stopped()) {
        proposed_ = drive_;
        if (proposed_.plan(target, command_)) {
            showGear_ = false;
            op_ = Op::Drive;
            claimed_ = true;
        }
    } else if (!claimed_ && now - lastStatus_ >= (armed_ ? 500U : 1000U)) {
        op_ = Op::LinkInfo;
    }
    // Only use spare request slots. Never queue reads behind a changing
    // stick, a status check or a pending zero/reset. STOP still preempts.
    if (op_ == Op::Idle && pollSensors_ && !unsupported_ && health_ == Health::Ready
        && now - lastDrive_ >= 180 && now - lastPoll_ >= (port_ == Link::Radio ? 450U : 200U)) {
        op_ = nextRange_ ? Op::PollRange : Op::PollDepth;
        nextRange_ = !nextRange_;
        lastPoll_ = now;
    }
}

const char *Remote::tick(uint32_t now, const Input &in) {
    // Only a fresh calibration without a peer enters self-test automatically.
    if (in.action == Action::Save && !peerSeen_ && op_ == Op::Hello) selfTest_ = true;
    if (!selfTest_) checkSelfTest(now, in);
    if (selfTest_) {
        port_ = in.link;
        return nullptr;  // Reboot to resume communication, even if a peer appears.
    }
    const bool radio = port_ == Link::Radio;
    const uint32_t activeTimeout = radio ? 850 : 250;
    if (in.link != port_) {
        armed_ = false;
        // Send STOP on the previous link first. If its ACK is lost, repeat
        // the stop on the newly selected link before starting the handshake.
        if (claimed_) priority(Op::Stop);
        if (!stopping() || (waiting_ && now - sentAt_ >= activeTimeout)) {
            const Op retry = stopping() ? op_ : Op::Idle;
            port_ = in.link;
            reconnect(now);
            if (retry != Op::Idle) priority(retry);
        }
    }
    action(now, in);
    const Target target = mix(in.sticks, speedLimit());
    if (claimed_ && target.stopped()) priority(Op::Stop);

    if (zero_ == ZeroResult::Pending && now - zeroAt_ >= kZeroTimeoutMs) fail(now);
    if (waiting_) {
        const uint32_t timeout = (armed_ || claimed_ || stopping() || polling()) ? activeTimeout
                                                                  : (radio ? 3500 : 1200);
        if (now - sentAt_ < timeout) return nullptr;
        if (stopping()) {
            armed_ = false;
            gear_ = 0;
            waiting_ = false;  // Only idempotent stops get retried.
        } else {
            fail(now);
        }
    }

    if (now - lastReply_ < gapMs_) return nullptr;
    schedule(now, target);
    switch (op_) {
    case Op::Idle: return nullptr;
    case Op::Hello: command_ = {"HELLO", "ACK,HELLO"}; break;
    case Op::LinkInfo: command_ = {"LINK", ""}; break;
    case Op::Status: command_ = {"STATUS", ""}; break;
    case Op::Stop: command_ = {"MOVE,STOP", "OK,MOTION,STOP"}; break;
    case Op::Emergency: command_ = {"ESTOP", "OK,ESTOP"}; break;
    case Op::Reset: command_ = {"RESET", "OK,RESET"}; break;
    case Op::Zero: command_ = {"ZERO,DEPTH", "OK,ZERO,DEPTH,STARTED"}; break;
    case Op::PollDepth:
    case Op::Depth: command_ = {"SENS,DEPTH", ""}; break;
    case Op::PollRange: command_ = {"SENS,RANGE", ""}; break;
    case Op::Drive: break;  // Formatted by Drive::plan.
    }
    waiting_ = true;
    sentAt_ = now;
    return command_.text;
}

bool Remote::led(uint32_t now, Stage stage) const {
    if (stopping()) return now % 160 < 80;
    if (stage == Stage::Center) return false;
    if (stage == Stage::Travel) return now % 1000 < 500;
    if (stage == Stage::Confirm) return now % 800 < 100 || (now % 800 >= 200 && now % 800 < 300);
    if (health_ == Health::Locked || health_ == Health::Fault) return now % 160 < 80;
    if (zero_ == ZeroResult::Pending) return now % 400 < 200;
    if (zero_ != ZeroResult::None && now - zeroAt_ < 1800)
        return zero_ == ZeroResult::Success ? (now - zeroAt_) % 600 < 300 : now % 160 < 80;
    if (showGear_ && now - gearAt_ < 1200) {
        const uint32_t elapsed = now - gearAt_;
        return elapsed / 300 <= gear_ && elapsed % 300 < 150;
    }
    if (armed_) return true;
    if (health_ == Health::Ready) return now % 1000 < 100;
    if (health_ == Health::Busy) return now % 1000 < 700;
    return false;
}
}  // namespace rc
