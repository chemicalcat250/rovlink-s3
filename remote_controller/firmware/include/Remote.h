#pragma once

#include "Drive.h"
#include "Telemetry.h"

namespace rc {

enum class Health { Connecting, Ready, Busy, Locked, Fault, Bench };
enum class Notice { None, Zeroed, NoSample, Center, Saved, SaveFailed,
                    Calibrated, Unstable, CalibrationFailed };

class Remote {
public:
    Remote() = default;
    explicit Remote(Link port) : port_(port) {}
    Page page() const { return page_; }
    bool selfTest() const { return page_ == Page::Test; }
    unsigned pageProgress() const { return pageProgress_; }
    unsigned zeroMask() const { return zeroMask_; }
    const std::array<unsigned, 4> &keyCounts() const { return keyCounts_; }
    unsigned directionMask() const { return directions_; }
    unsigned selectedMotor() const { return selected_; }
    bool wiredSwapped() const { return swapped_; }
    void loadWiredSwap(bool value) { swapped_ = value; }
    void calibrationSaved(bool ok, uint32_t now) {
        show(ok ? Notice::Calibrated : Notice::CalibrationFailed, now);
    }
    void loadDirections(unsigned mask) { directions_ = mask <= 7 ? mask : 0; }
    void directionSaved(bool ok, uint32_t now);
    Notice notice(uint32_t now) const { return now - noticeAt_ < 1500 ? notice_ : Notice::None; }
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
    Health health() const { return health_; }
    uint32_t benchReplies() const { return benchReplies_; }
    static constexpr std::array<int, 3> kLimits{80, 160, 255};
    int speedLimit() const { return kLimits[gear_]; }
    bool led(uint32_t now, Stage stage) const;

private:
    enum class Op { Idle, Hello, LinkInfo, Status, Drive, Stop, Emergency, Reset,
                    PollDepth, PollRange, PollImu };
    bool polling() const { return op_ == Op::PollDepth || op_ == Op::PollRange || op_ == Op::PollImu; }
    void onLine(const char *line, uint32_t now);
    void reconnect(uint32_t now, bool clearSensors = true);
    void priority(Op stop);
    void fail(uint32_t now);
    void show(Notice value, uint32_t now) { notice_ = value; noticeAt_ = now; }
    void enter(Page next, uint32_t now);
    bool handlePage(uint32_t now, const Input &in);
    void action(uint32_t now, const Input &in);
    void schedule(uint32_t now, const Target &target);

    Link port_ = Link::Wired;
    Op op_ = Op::Hello;
    bool resetRequested_ = false;
    Health health_ = Health::Connecting, linkHealth_ = Health::Connecting;
    Page page_ = Page::Info;
    unsigned pageProgress_ = 0, directions_ = 0, selected_ = 0, zeroMask_ = 0;
    std::array<unsigned, 4> keyCounts_{};
    Notice notice_ = Notice::None;
    uint32_t noticeAt_ = 0;
    bool swapped_ = true, pendingTest_ = false, blockArm_ = false;
    bool waiting_ = false, armed_ = false, claimed_ = false;
    uint32_t sentAt_ = 0, lastReply_ = 0, lastStatus_ = 0;
    uint32_t benchReplies_ = 0;
    uint32_t gapMs_ = 0;
    // Start at full range. Only a deliberate FUNC tap changes the limit
    // during this power cycle, including across page changes and reconnects.
    unsigned gear_ = kLimits.size() - 1;
    uint32_t gearAt_ = 0;
    bool showGear_ = false;

    Command command_{};
    Drive drive_, proposed_;
    Telemetry telemetry_;
    Slew slew_;
    bool pollSensors_ = false;
    unsigned nextPoll_ = 0, unsupported_ = 0;
    uint32_t lastPoll_ = 0, lastDrive_ = 0;
    char line_[257]{};  // Full SENS,IMU text reply plus CR and terminator.
    unsigned used_ = 0;
    bool discard_ = false;
};
}  // namespace rc
