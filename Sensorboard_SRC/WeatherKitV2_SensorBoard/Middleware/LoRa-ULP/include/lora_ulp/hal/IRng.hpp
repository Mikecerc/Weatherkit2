#pragma once
#include "lora_ulp/Types.hpp"
namespace lora_ulp {
class IRng {
  public:
    virtual ~IRng() = default;
    [[nodiscard]] virtual std::uint8_t nextByte() noexcept = 0;
};
} // namespace lora_ulp
