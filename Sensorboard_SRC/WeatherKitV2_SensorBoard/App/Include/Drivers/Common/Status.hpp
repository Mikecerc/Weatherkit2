#pragma once

#include <cstdint>

namespace wk {

enum class Status : std::uint8_t {
    Ok, InvalidArgument, NotReady, NotFound, Busy, Timeout, IoError,
    ProtocolError, CrcError, BufferTooSmall, NoData, NoMemory
};

template<class T>
struct [[nodiscard]] Result {
    Status status;
    T value{};

    [[nodiscard]] constexpr explicit operator bool() const noexcept {
        return status == Status::Ok;
    }
};

} // namespace wk
