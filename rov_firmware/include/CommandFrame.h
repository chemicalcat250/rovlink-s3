#pragma once

#include <stddef.h>
#include <stdint.h>

class CommandFrame {
public:
    enum class Result { Pending, Empty, Line, TooLong, BadByte };

    Result feed(uint8_t byte, uint32_t now);
    Result finishIfIdle(uint32_t now, uint32_t idleMs);
    char *line() { return line_ + start_; }
    bool pending() const { return size_ != 0 || error_ != Result::Pending; }

private:
    Result finish();

    char line_[128]{};
    size_t size_ = 0;
    size_t start_ = 0;
    uint32_t lastByteMs_ = 0;
    Result error_ = Result::Pending;
};
