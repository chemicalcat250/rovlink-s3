#include "CommandFrame.h"

#include <cstring>

namespace {

bool padding(char byte) {
    return byte == ' ' || byte == '\t';
}

}  // namespace

CommandFrame::Result CommandFrame::feed(uint8_t byte, uint32_t now) {
    lastByteMs_ = now;
    if (byte == '\n') {
        return finish();
    }
    if (error_ == Result::Pending) {
        if ((byte < ' ' || byte > '~') && byte != '\r' && byte != '\t') {
            error_ = Result::BadByte;
        } else if (size_ == sizeof(line_) - 1) {
            error_ = Result::TooLong;
        } else {
            line_[size_++] = static_cast<char>(byte);
        }
    }
    return Result::Pending;
}

CommandFrame::Result CommandFrame::finishIfIdle(uint32_t now, uint32_t idleMs) {
    return idleMs != 0 && pending() && now - lastByteMs_ >= idleMs ? finish() : Result::Pending;
}

CommandFrame::Result CommandFrame::finish() {
    const Result result = error_;
    error_ = Result::Pending;
    size_t end = size_;
    size_ = 0;
    if (result != Result::Pending) {
        return result;
    }
    start_ = 0;
    while (start_ < end && padding(line_[start_])) {
        ++start_;
    }
    while (end > start_ && (padding(line_[end - 1]) || line_[end - 1] == '\r')) {
        --end;
    }
    line_[end] = '\0';
    if (start_ == end) {
        return Result::Empty;
    }
    return std::strchr(line(), '\r') ? Result::BadByte : Result::Line;
}
