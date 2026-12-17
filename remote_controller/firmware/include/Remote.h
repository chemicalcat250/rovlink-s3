#pragma once

#include "Drive.h"
#include "Telemetry.h"

namespace rc {

enum class Health { Connecting, Ready, Busy, Locked, Fault };
enum class ZeroResult { None, Pending, Success, Failed };

class Remote {
public:
    Remote() = default;
    explicit Remote(const Sample &boot, bool reviewCalibration = false)
        : selfTest_((boot.a || reviewCalibration) && !boot.func && !boot.stop && !boot.b) {}
    bool selfTest() const { return selfTest_; }
    unsigned selfTestProgress(uint32_t now) const;
    // Call receive for each byte, then tick frequently even with no input.
    // Returned strings belong to the controller. UART adapter adds one LF.
    const char *receive(Link port, uint8_t byte, uint32_t now);
    const char *tick(uint32_t now, const Input &input);
    Link port() const { return port_; }
    bool armed() const { return armed_; }
    bool stopping() const;
    bool emergency() const { return op_ == Op::Emergency; }
    Axes confirmedOutputs() const { return drive_.outputs(); }
    void enableTelemetry() { pollSensors_ = true; }
    const Telemetry &telemetry() const { return telemetry_; }
    ZeroResult zeroNotice(uint32_t now) const {
        return zero_ == ZeroResult::Pending || now - zeroAt_ < 2200 ? zero_ : ZeroResult::None;
    }
    Health health() const { return health_; }
    ZeroResult zero() const { return zero_; }
    int speedLimit() const;
    bool led(uint32_t now, Stage stage) const;

private:
    enum class Op { Idle, Hello, LinkInfo, Status, Drive, Stop, Emergency, Reset, Zero, Depth,
                    PollDepth, PollRange };
    bool polling() const { return op_ == Op::PollDepth || op_ == Op::PollRange; }
    void onLine(const char *line, uint32_t now);
    void reconnect(uint32_t now);
    void priority(Op stop);
    void fail(uint32_t now);
    void finishZero(uint32_t now, bool ok);
    void checkSelfTest(uint32_t now, const Input &in);
    void action(uint32_t now, const Input &in);
    void schedule(uint32_t now, const Target &target);

    Link port_ = Link::Wired;
    Op op_ = Op::Hello, requested_ = Op::Idle;
    Health health_ = Health::Connecting, linkHealth_ = Health::Connecting;
    bool selfTest_ = false, peerSeen_ = false;
    enum class APress { Up, Normal, Testing, Cancelled };
    APress aPress_ = APress::Up;
    uint32_t testStarted_ = 0;
    bool waiting_ = false, armed_ = false, claimed_ = false;
    uint32_t sentAt_ = 0, lastReply_ = 0, lastStatus_ = 0;
    uint32_t gapMs_ = 0;
    unsigned gear_ = 0;
    uint32_t gearAt_ = 0, zeroAt_ = 0;
    bool showGear_ = false;
    ZeroResult zero_ = ZeroResult::None;

    Command command_{};
    Drive drive_, proposed_;
    Telemetry telemetry_;
    bool pollSensors_ = false, unsupported_ = false, nextRange_ = false;
    uint32_t lastPoll_ = 0, lastDrive_ = 0;
    char line_[128]{};
    unsigned used_ = 0;
    bool discard_ = false;
};
}  // namespace rc
