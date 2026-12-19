#pragma once
#include "lora_ulp/Types.hpp"
namespace lora_ulp {
class IRxHandler {
  public:
    virtual ~IRxHandler() = default;
    virtual void onPeerTimingSample(std::uint16_t, std::uint64_t) noexcept {}
    // Called for locally originated application frames on the mesh task.
    virtual void onPrepareAppTx(std::uint16_t, std::uint8_t, std::int8_t, const HbhReport &,
                                std::uint8_t *, std::size_t) noexcept {}
    virtual HbhReport reportedAppHbh(std::uint8_t, const std::uint8_t *, std::size_t) noexcept { return {}; }
    virtual void onPacketTrace(const PacketTrace &) noexcept {}
    virtual void onStationLeaseExpired(std::uint16_t) noexcept {}
    virtual void onAppPacket(const RxPacketMeta &, const std::uint8_t *, std::size_t) noexcept = 0;
};
} // namespace lora_ulp
