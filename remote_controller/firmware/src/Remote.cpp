#include "Remote.h"

#include <cstring>

namespace rc {
namespace {
uint32_t replyGapMs(Link port) {
    // The ROV now spends 2 ms of the previous 12 ms wired gap before its reply.
    return port == Link::Radio ? 30 : 10;
}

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

}  // namespace

bool Remote::stopping() const { return op_ == Op::Stop || op_ == Op::Emergency; }

void Remote::reconnect(uint32_t now, bool clearSensors) {
    op_ = Op::Hello;
    resetRequested_ = false;
    waiting_ = armed_ = claimed_ = false;
    drive_ = Drive{};
    slew_ = Slew{};
    if (clearSensors) {
        telemetry_ = {};
        zeroMask_ = 0;
        notice_ = Notice::None;
    }
    unsupported_ = nextPoll_ = 0;
    lastPoll_ = now;
    showGear_ = false;
    health_ = Health::Connecting;
    lastReply_ = now;
    gapMs_ = 0;
    used_ = 0;
    discard_ = false;
}

void Remote::priority(Op stop) {
    if (op_ == Op::Emergency || op_ == stop) return;
    slew_ = Slew{};
    if (stop == Op::Emergency) pendingTest_ = false;
    op_ = stop;
    resetRequested_ = false;
    waiting_ = false;
    gapMs_ = 0;
    health_ = Health::Connecting;
    showGear_ = false;
}

void Remote::fail(uint32_t now) {
    armed_ = false;
    if (claimed_) {
        // The peer can execute a command even if its reply was lost.
        priority(Op::Stop);
    } else {
        reconnect(now);
        gapMs_ = 300;
    }
}

void Remote::onLine(const char *p, uint32_t now) {
    if (!waiting_) return;
    // A delayed OK/ERR for a preempted request cannot end a stop.
    if (!stopping() && std::strncmp(p, "ERR,", 4) == 0) {
        if (polling() && std::strncmp(p, "ERR,UNKNOWN_", 12) == 0) {
            // Skip only the rejected query until the next handshake.
            if (op_ == Op::PollDepth) {
                unsupported_ |= 1;
                telemetry_.depth = telemetry_.temperature = {};
            } else if (op_ == Op::PollRange) {
                unsupported_ |= 2;
                telemetry_.range = {};
            } else {
                unsupported_ |= 4;
                telemetry_.roll = telemetry_.pitch = telemetry_.yaw = {};
            }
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
        if (port_ == Link::Wired && equal(p, "LINK,NONE,BENCH")) linkHealth_ = Health::Bench;
        else if (!parseLink(p, linkHealth_)) return;
        if (linkHealth_ != Health::Ready) {
            // Bench requires a complete STATUS confirming all outputs are off.
            if (linkHealth_ != Health::Bench) health_ = linkHealth_;
            else if (health_ != Health::Bench) health_ = Health::Connecting;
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
                    gapMs_ = replyGapMs(port_);
                } else {
                    fail(now);
                }
                return;
            }
        } else {
            health_ = locked ? Health::Locked : linkHealth_;
            if (outputs != Axes{} && !locked) health_ = Health::Busy;
            if (health_ == Health::Bench) ++benchReplies_;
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
    case Op::PollDepth:
        if (std::strncmp(p, "SENS,DEPTH,", 11)) return;
        telemetry_.readDepth(p, sentAt_);
        break;
    case Op::PollRange:
        if (std::strncmp(p, "SENS,RANGE,", 11)) return;
        telemetry_.readRange(p, sentAt_);
        break;
    case Op::PollImu:
        if (std::strncmp(p, "SENS,IMU,", 9)) return;
        telemetry_.readImu(p, sentAt_);
        break;
    case Op::Idle: return;
    }
    op_ = next;
    waiting_ = false;
    lastReply_ = now;
    gapMs_ = replyGapMs(port_);
}

const char *Remote::receive(Link port, uint8_t byte, uint32_t now) {
    if (page_ != Page::Info || port != port_) return nullptr;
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

void Remote::enter(Page next, uint32_t now) {
    page_ = next;
    pageProgress_ = 0;
    pendingTest_ = false;
    notice_ = Notice::None;
    keyCounts_ = {};
    // Discard the in-flight read and any partial line. Fresh LINK and STATUS
    // are mandatory on return, but keep local reference points on this link.
    reconnect(now, false);
}

void Remote::directionSaved(bool ok, uint32_t now) {
    if (!ok) {
        if (selected_ == 3) swapped_ = !swapped_;
        else directions_ ^= 1U << selected_;
    }
    show(ok ? Notice::Saved : Notice::SaveFailed, now);
}

bool Remote::handlePage(uint32_t now, const Input &in) {
    pageProgress_ = in.pageProgress;
    if (page_ != Page::Info) {
        if (in.valid && in.action == Action::NextPage) {
            enter(selfTest() ? Page::Direction : Page::Info, now);
        } else if (selfTest()) {
            if (in.action == Action::Unstable) show(Notice::Unstable, now);
            for (unsigned i = 0; i < in.taps.size(); ++i)
                if (in.taps[i]) keyCounts_[i] = (keyCounts_[i] + 1) % 1000;
        } else if (in.valid && in.action == Action::KeyB) {
            selected_ = (selected_ + 1) % 4;
            notice_ = Notice::None;
        } else if (in.valid && in.action == Action::KeyA) {
            if (selected_ == 3) swapped_ = !swapped_;
            else if (in.centered && in.rawCentered) directions_ ^= 1U << selected_;
            else show(Notice::Center, now);
        }
        return true;  // No control, polling or reset traffic on either bench page.
    }

    if (in.action == Action::KeyStop || in.action == Action::Emergency) {
        pendingTest_ = false;
        return false;
    }
    if (in.valid && in.action == Action::NextPage && !stopping() && !pendingTest_) {
        armed_ = false;
        if (claimed_) {
            pendingTest_ = true;
            priority(Op::Stop);
        } else {
            enter(Page::Test, now);
            return true;
        }
    }
    // A sent STOP alone is insufficient. Wait for a fresh free LINK and
    // all three OFF outputs before leaving the communications loop.
    if (pendingTest_ && !stopping() && health_ == Health::Ready && !claimed_) {
        enter(Page::Test, now);
        return true;
    }
    if (health_ == Health::Locked || health_ == Health::Fault || health_ == Health::Busy)
        pendingTest_ = false;
    return false;
}

void Remote::action(uint32_t now, const Input &in) {
    if (!in.aDown) blockArm_ = false;
    else if (health_ != Health::Ready || !in.valid || !in.centered || stopping())
        blockArm_ = true;

    const bool idle = (health_ == Health::Ready || health_ == Health::Bench) &&
                      !armed_ && !claimed_ && !stopping() && !pendingTest_;
    const bool freshStatus = now - lastStatus_ < 1500;
    if (in.action == Action::Emergency || (in.action == Action::KeyStop && !idle) ||
        (in.stopDown && health_ == Health::Busy)) {
        armed_ = false;
        priority(Op::Emergency);
        return;
    }
    if (in.action == Action::Stop || (in.action == Action::KeyA && armed_) ||
        (in.action == Action::KeyB && !stopping() && (armed_ || claimed_))) {
        armed_ = false;
        priority(Op::Stop);
        return;
    }
    if (in.action == Action::KeyB && (in.valid || stopping())) {
        // A first B press while driving stops on the old port. A separate
        // press changes links, carrying an unacknowledged stop across.
        const Op retry = stopping() ? op_ : Op::Idle;
        port_ = port_ == Link::Radio ? Link::Wired : Link::Radio;
        reconnect(now);
        if (retry != Op::Idle) priority(retry);
        return;
    }
    if (!in.valid) {
        armed_ = false;
        if (claimed_) priority(Op::Stop);
    }
    // Each sensor has its own age and zero. A missed echo must not prevent
    // the operator from setting the current heading or surface reference.
    if (in.taps[0] && idle && in.valid) {
        zeroMask_ = telemetry_.zeroAll(now);
        show(zeroMask_ ? Notice::Zeroed : Notice::NoSample, now);
    }
    if (!in.valid || !in.centered || !in.rawCentered || stopping() || pendingTest_) {
        resetRequested_ = false;
        if (idle && in.valid && in.action == Action::KeyA) show(Notice::Center, now);
        return;
    }
    if (health_ == Health::Locked && linkHealth_ != Health::Bench && in.action == Action::Reset && !armed_) {
        resetRequested_ = true;
    }
    if (health_ != Health::Ready || claimed_) return;
    switch (in.action) {
    case Action::KeyA:
    case Action::Arm:
        if (idle && freshStatus && !blockArm_) {
            armed_ = true;
            showGear_ = false;
            notice_ = Notice::None;
        }
        break;
    case Action::Speed:
        gear_ = (gear_ + 1) % kLimits.size();
        gearAt_ = now;
        showGear_ = true;
        break;
    default: break;
    }
}

void Remote::schedule(uint32_t now, const Target &target) {
    if (op_ != Op::Idle) return;
    if (resetRequested_) {
        resetRequested_ = false;
        if (health_ == Health::Locked) {
            op_ = Op::Reset;
            health_ = Health::Connecting;
        }
    } else if (claimed_ && now - lastStatus_ >= 800) {
        op_ = Op::Status;
    } else if (armed_ && health_ == Health::Ready && !target.stopped()) {
        // A slow sensor reply can hide several steps of the input ramp.
        // Bound the actual wire command against the last confirmed output.
        const auto step = wireStep(target, drive_.outputs());
        proposed_ = drive_;
        if (step.stopped() && claimed_) {
            priority(Op::Stop);
        } else if (proposed_.plan(step, command_)) {
            showGear_ = false;
            op_ = Op::Drive;
            claimed_ = true;
        }
    } else if (!claimed_ && now - lastStatus_ >= (armed_ ? 500U : 1000U)) {
        op_ = Op::LinkInfo;
    }
    // Only use spare request slots. Never queue reads behind a changing
    // stick, a status check or a pending reset. STOP still preempts.
    if (op_ == Op::Idle && pollSensors_ && unsupported_ != 7 &&
        (health_ == Health::Ready || health_ == Health::Bench)
        && now - lastDrive_ >= 180 && now - lastPoll_ >= (port_ == Link::Radio ? 300U : 90U)) {
        constexpr Op polls[] = {Op::PollDepth, Op::PollRange, Op::PollImu};
        while (unsupported_ & (1U << nextPoll_)) nextPoll_ = (nextPoll_ + 1) % 3;
        op_ = polls[nextPoll_];
        nextPoll_ = (nextPoll_ + 1) % 3;
        lastPoll_ = now;
    }
}

const char *Remote::tick(uint32_t now, const Input &in) {
    if (handlePage(now, in)) return nullptr;
    action(now, in);
    const bool radio = port_ == Link::Radio;
    const uint32_t activeTimeout = radio ? 850 : 250;
    if (!armed_ || stopping()) slew_ = Slew{};
    const Target goal = applyDirections(mix(in.sticks, speedLimit()), directions_);
    const Target target = armed_ && !stopping() ? slew_.update(goal, now) : Target{};
    if (claimed_ && target.stopped()) priority(Op::Stop);

    if (waiting_) {
        const uint32_t timeout = (armed_ || claimed_ || stopping() || polling()) ? activeTimeout
                                                                  : (radio ? 3500 : 1200);
        if (now - sentAt_ < timeout) return nullptr;
        if (stopping()) {
            armed_ = false;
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
    case Op::PollDepth: command_ = {"SENS,DEPTH", ""}; break;
    case Op::PollImu: command_ = {"SENS,IMU", ""}; break;
    case Op::PollRange: command_ = {"SENS,RANGE", ""}; break;
    case Op::Drive: break;  // Formatted by Drive::plan.
    }
    waiting_ = true;
    sentAt_ = now;
    return command_.text;
}

bool Remote::led(uint32_t now, Stage stage) const {
    if (stopping()) return now % 160 < 80;
    if (stage == Stage::Starting) return false;
    if (stage == Stage::Fault) return now % 160 < 80;
    if (page_ != Page::Info) return false;
    if (health_ == Health::Locked || health_ == Health::Fault) return now % 160 < 80;
    if (notice(now) == Notice::Zeroed) return (now - noticeAt_) % 500 < 200;
    if (notice(now) == Notice::NoSample) return now % 160 < 80;
    if (showGear_ && now - gearAt_ < 1200) {
        const uint32_t elapsed = now - gearAt_;
        return elapsed / 300 <= gear_ && elapsed % 300 < 150;
    }
    if (armed_) return true;
    if (health_ == Health::Ready || health_ == Health::Bench) return now % 1000 < 100;
    if (health_ == Health::Busy) return now % 1000 < 700;
    return false;
}
}  // namespace rc
