#pragma once

#include "lora_ulp/hal/IRadioPhy.hpp"
#include "lora_ulp/hal/ISystemClock.hpp"
#include "lora_ulp/hal/IOsPort.hpp"
#include "lora_ulp/hal/IRng.hpp"
#include "lora_ulp/hal/IRxHandler.hpp"
#include "lora_ulp/protocol/Frame.hpp"
#include "lora_ulp/routing/Routing.hpp"
#include "lora_ulp/mac/Mac.hpp"
#include "lora_ulp/core/TxScheduler.hpp"
#include <array>
#include <memory>

namespace lora_ulp {

class NetworkManager final {
  public:
    NetworkManager(NetworkConfig, std::unique_ptr<IRadioPhy>, std::unique_ptr<ISystemClock>,
                   std::unique_ptr<IOsPort>, std::unique_ptr<IRng>, std::unique_ptr<IRxHandler>) noexcept;
    [[nodiscard]] Status start() noexcept;
    void stop() noexcept;
    void runLoop() noexcept;
    void processPendingEvents() noexcept;
    [[nodiscard]] Status enqueueTxData(std::uint16_t dest, std::uint8_t type, std::uint8_t flags,
                                       const std::uint8_t *data, std::size_t len,
                                       std::uint8_t *out_msg_id = nullptr) noexcept;
    [[nodiscard]] Status sendApplicationData(std::uint16_t dest, std::uint8_t type, std::uint8_t flags,
                                            const std::uint8_t *data, std::size_t len,
                                            TxPriority priority = TxPriority::Normal,
                                            std::uint8_t *out_msg_id = nullptr) noexcept;
    [[nodiscard]] Status setEmptyMeshDiscoveryInterval(std::uint16_t interval_s) noexcept;
    [[nodiscard]] Status setDiscoveryDioInterval(std::uint16_t interval_s) noexcept;
    [[nodiscard]] Status setEmptyMeshDoublePulse(bool enabled) noexcept;
    [[nodiscard]] Status setPeer1PpsHoldover(std::uint16_t holdover_s) noexcept;
    [[nodiscard]] Status triggerNetworkDiscoveryPulse() noexcept;
    void onRadioIrqFromIsr() noexcept;
    void onSlotTimerFromIsr() noexcept;
    // The clock adapter supplies a GNSS-locked pulse in the same timebase as nowUs().
    void onPpsFromIsr(std::uint64_t timestamp_us) noexcept;
    [[nodiscard]] NetworkStats getStats() const noexcept;
    [[nodiscard]] NetworkDebugStats getDebugStats() const noexcept;

  private:
    struct Work {
        protocol::MeshHeader header{};
        protocol::SourceRoute route{};
        std::array<std::uint8_t, MAX_APP_PAYLOAD_LEN> payload{};
        std::uint8_t len{};
    };
    using Scheduler = core::TxScheduler<Work>;
    struct PeerTiming {
        std::uint64_t stamp{}, rate{};
        std::uint32_t offset{}, candidate_frame{};
        std::int64_t phase{};
        std::uint16_t candidate_id = NO_NODE;
        std::int64_t candidate_phase{};
        bool pending{}, phase_report{};
    };
    struct Gateway {
        explicit Gateway(std::uint16_t id) noexcept : topology(id) {}
        routing::TopologyTable topology;
        mac::SlotAllocator allocator;
        struct Registration {
            std::uint16_t node = NO_NODE;
            std::uint32_t expires{};
            StationUid uid{};
        };
        std::array<Registration, MAX_NODES> registrations{};
        PeerTiming peer_timing{};
        std::uint64_t local_rate = mac::SECOND_US;
        bool have_local_rate{};
    };

  public:
    static constexpr std::size_t gatewayStorageBytes() noexcept { return sizeof(Gateway); }

  private:
    struct Peer {
        std::uint16_t id = NO_NODE;
        std::uint8_t slot = SLOT_CAP_UNSYNCED, cap_modulo = 5;
    };
    struct Child {
        std::uint16_t id = NO_NODE;
        std::uint32_t expires{};
        std::uint8_t slot = SLOT_CAP_UNSYNCED;
    };
    struct Downlink {
        Work work{};
        std::uint64_t expires_ms{};
        bool occupied{};
    };
    enum class Action : std::uint8_t { CapCad, CapTx, CfpCad, CfpTx, CfpRx };
    enum class Operation : std::uint8_t {
        Idle, Acquire, CadListen, CadTx, Receive, Tx, WaitAck, ReplyPending, Reply, FollowPending, FollowReceive
    };
    enum class SentKind : std::uint8_t { Queue, Discovery, EmptyDiscovery, Dio, CapControl, LeafDownlink };
    struct Window {
        std::uint64_t target{}, cutoff{}, wake{};
        std::uint32_t rx_margin_us{};
        Action action{};
        std::uint8_t slot = SLOT_CAP_UNSYNCED;
    };

    NetworkConfig cfg_;
    const bool automatic_id_;
    std::unique_ptr<IOsPort> os_;
    std::unique_ptr<IRadioPhy> radio_;
    std::unique_ptr<ISystemClock> clock_;
    std::unique_ptr<IRng> rng_;
    std::unique_ptr<IRxHandler> handler_;
    std::unique_ptr<Gateway> gateway_;
    RadioTimingProfile timing_{};
    routing::NeighborTable neighbors_;
    routing::TrickleTimer trickle_;
    protocol::DedupCache seen_{}, seen_control_{};
    Scheduler scheduler_{};
    std::array<Peer, MAX_NEIGHBORS> peers_{};
    std::array<Child, MAX_NODES> children_{};
    std::array<Downlink, 4> downlinks_{};
    mac::Schedule schedule_{};
    NetworkStats stats_{}, published_{};
    NetworkDebugStats debug_{}, published_debug_{};

    std::array<std::uint8_t, MTU> tx_{}, rx_{};
    Work sent_{}, reply_{};
    std::size_t tx_len_{}, selected_ = Scheduler::None, follow_ = 4;
    std::int8_t sent_power_{};
    SentKind sent_kind_{};
    bool replying_to_app_{};
    Operation operation_{};
    Window window_{};
    std::uint64_t deadline_{}, action_after_{}, irq_stamp_{}, pps_{}, last_pps_{};
    std::uint64_t epoch_start_{}, reference_start_{}, reference_stamp_{}, ticks_per_sec_ = mac::SECOND_US;
    std::uint32_t frame_{}, reference_epoch_{}, generation_{}, previous_generation_{}, pps_count_{}, ingress_drops_{};
    std::uint32_t join_due_{}, lease_expires_{}, discovery_due_{}, congestion_until_{}, reference_offset_{};
    std::uint32_t empty_discovery_due_{}, empty_discovery_followup_{};
    std::uint32_t probe_due_{}, acquire_due_{}, keepalive_due_{}, cap_retry_epoch_{};
    std::uint32_t passive_error_ppm_ = 60;
    std::uint16_t congested_ = NO_NODE, probe_peer_ = NO_NODE, discovery_request_interval_{};
    std::uint8_t sequence_{}, app_sequence_{}, cursor_{}, own_slot_ = SLOT_CAP_UNSYNCED;
    std::uint32_t leaf_first_cap_epoch_{};
    std::uint8_t missed_leaf_acks_{}, discovery_request_{}, cap_jitter_{}, cap_failures_{};
    bool started_{}, accepting_{}, locked_{}, have_reference_{}, have_rate_{}, joined_{};
    bool window_valid_{}, awake_{}, standby_held_{}, discovery_pending_{}, discovery_manual_{}, discovery_seen_{};
    bool empty_discovery_pair_pending_{};
    bool discovery_request_pending_{}, lease_pending_{}, solicited_dio_{}, heard_pps_{};
    bool gateway_phase_handoff_{}, parent_pps_aligned_{};
    struct Reception {
        std::uint16_t peer = NO_NODE;
        std::int8_t power{}, snr{};
        std::int16_t rssi{};
    } dio_rx_;

    [[nodiscard]] bool isGateway() const noexcept;
    void events(std::uint32_t bits) noexcept;
    void publish() noexcept;
    void updateEmptyDiscovery() noexcept;
    void classifyNodePps() noexcept;
    void onGatewayPps(std::uint64_t stamp) noexcept;
    void observePeerTiming(const protocol::FrameView &, std::uint64_t stamp, std::uint32_t offset) noexcept;
    void alignGatewayBoundary(std::uint64_t now) noexcept;
    void updateTiming(std::uint64_t now) noexcept;
    void observeTiming(std::uint32_t epoch, std::uint64_t stamp, std::uint32_t offset) noexcept;
    void acquire() noexcept;
    [[nodiscard]] bool resetNetwork(std::uint32_t generation, std::uint32_t epoch) noexcept;
    [[nodiscard]] std::uint64_t scaled(std::uint64_t us) const noexcept;
    [[nodiscard]] bool ppsFresh(std::uint64_t now) const noexcept;
    [[nodiscard]] bool mayTransmit(std::uint64_t now) const noexcept;
    void nextEpoch() noexcept;
    void maintenance() noexcept;
    void advance(std::uint64_t now) noexcept;
    [[nodiscard]] bool findWindow(std::uint64_t now) noexcept;
    void beginWindow() noexcept;
    void arm(std::uint64_t now) noexcept;
    void idle(bool keep_adjacent = false) noexcept;
    [[nodiscard]] bool leafTimingProbeDue(std::uint8_t modulo) const noexcept;
    [[nodiscard]] bool leafDataEpoch(std::uint8_t modulo) const noexcept;
    void receive(Operation operation, std::uint64_t cutoff, std::uint32_t acquisition_us = UINT32_MAX) noexcept;
    void irq(std::uint64_t stamp) noexcept;
    void packet(const RadioPacket &, std::uint64_t stamp) noexcept;
    [[nodiscard]] protocol::AckStatus accept(const protocol::FrameView &, const RadioPacket &) noexcept;
    [[nodiscard]] protocol::AckStatus join(const protocol::FrameView &) noexcept;
    void acceptDio(const protocol::FrameView &, const RadioPacket &, std::uint64_t stamp) noexcept;
    void refreshParent() noexcept;
    [[nodiscard]] Peer peer(std::uint16_t id) const noexcept;
    void setPeer(Peer) noexcept;
    [[nodiscard]] Child *child(std::uint16_t id, bool insert = false) noexcept;
    void installChild(std::uint16_t id, std::uint8_t slot, std::uint32_t expires) noexcept;
    [[nodiscard]] bool route(Work &) noexcept;
    [[nodiscard]] bool eligible(Work &, bool cap) noexcept;
    [[nodiscard]] bool select(bool cap) noexcept;
    [[nodiscard]] Work makeDio(bool manual) noexcept;
    [[nodiscard]] bool queue(Work &, core::TxCategory) noexcept;
    [[nodiscard]] bool cacheDownlink(const Work &) noexcept;
    void stageReply(const protocol::FrameView &, const RadioPacket &, protocol::AckStatus, std::uint64_t,
                    std::uint16_t assigned = UNASSIGNED_NODE) noexcept;
    [[nodiscard]] std::uint16_t reserveStation(const std::uint8_t *uid) noexcept;
    void acceptAck(const protocol::FrameView &, const RadioPacket &, std::uint64_t stamp) noexcept;
    [[nodiscard]] bool prepare(Work &, bool cap_preamble, bool scheduled, bool max_power = false) noexcept;
    void transmit() noexcept;
    void traceTx(std::uint64_t now) noexcept;
    void finish(protocol::AckStatus status, bool timed_out = false) noexcept;
    [[nodiscard]] Status requestDiscovery(std::uint8_t command, std::uint16_t interval_s) noexcept;
    [[nodiscard]] std::uint64_t exchangeUs(std::size_t bytes, bool cap, bool ack) const noexcept;
};

} // namespace lora_ulp
