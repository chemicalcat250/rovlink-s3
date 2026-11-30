#pragma once

#include "MotionController.h"
#include "SensorReadings.h"

enum class ControlLink { None, LoRa, Rs485 };
using CommandReply = char[256];

class ControlProtocol {
public:
    ControlProtocol(Motor &m1, Motor &m2, Motor &m4, MotionController &motion,
                    SensorReadings &sensors);
    void setPwmReady(bool ready);
    // Text replies return zero, framed binary replies return their exact wire length.
    size_t execute(ControlLink source, char *command, CommandReply &reply);

private:
    const char *acquire(ControlLink source);
    void stopAll();
    void releaseIfDisabled();
    void motorCommand(ControlLink source, unsigned id, const char *action, const char *value,
                      unsigned count, CommandReply &reply);
    void motionCommand(ControlLink source, const char *action, const char *first, const char *second,
                       unsigned count, CommandReply &reply);
    void status(CommandReply &reply) const;
    void sensorReply(const char *sensor, CommandReply &reply) const;
    void imuBatchReply(uint32_t after, CommandReply &reply) const;

    Motor *motors_[4];  // Indexed by physical connector number minus one.
    MotionController &motion_;
    SensorReadings &sensors_;
    ControlLink owner_ = ControlLink::None;
    bool estop_ = false;
    bool pwmReady_ = false;
};
