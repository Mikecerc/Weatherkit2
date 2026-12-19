#include "lora_ulp/core/NetworkManager.hpp"
#include <algorithm>
#include <cstring>
#include <new>
#include <utility>

namespace lora_ulp {
using namespace protocol;
using core::TxCategory;
namespace {
#ifdef LORA_ULP_EDGE_ONLY
constexpr bool GatewayEnabled = false;
#else
constexpr bool GatewayEnabled = true;
#endif
constexpr std::uint8_t type(PacketType packet) noexcept { return static_cast<std::uint8_t>(packet); }
constexpr auto LeaseSeconds = mac::SLOT_LEASE_EPOCHS, RefreshSeconds = mac::SLOT_REFRESH_EPOCHS;
constexpr std::uint8_t DioSize = 16, JoinRequestSize = 3, JoinAckSize = 10;
constexpr auto StationJoinSize = JoinRequestSize + StationUid{}.size();
constexpr auto AssignmentAckSize = ACK_PAYLOAD_SIZE + 2 + StationUid{}.size();
constexpr std::uint64_t LeafCacheMs = 65'000;
constexpr std::uint8_t SetInterval = 1, ManualPulse = 2, SetEmptyInterval = 3, SetDoublePulse = 4, SetHoldover = 5;
constexpr std::size_t NoDownlink = 4;
constexpr std::uint32_t ParentCheckSeconds = 15, ReacquireSeconds = 20;
constexpr std::uint32_t LeafPeriod = 30, LeafRefresh = 60;
constexpr std::int64_t PeerPhaseJumpUs = 25'000, PeerPhaseStepUs = 1'000;
constexpr std::uint32_t PeerRxLeadUs = 30'000;
constexpr std::int32_t phaseError(std::uint64_t observed, std::uint64_t expected, std::uint64_t period) noexcept {
    // Both timestamps describe recent edges in the same local timebase.
    const auto ticks = static_cast<std::int32_t>(period);
    auto error = static_cast<std::int32_t>(observed - expected) % ticks;
    if (error > ticks / 2) { error -= ticks; }
    if (error < -ticks / 2) { error += ticks; }
    return error;
}
constexpr std::uint32_t PhaseNoiseUs = 3'000, MaxLeafPhaseErrorUs = 13'000;
constexpr bool reached(std::uint32_t value, std::uint32_t target) noexcept {
    return static_cast<std::int32_t>(value - target) >= 0;
}

class Lock {
  public:
    explicit Lock(IOsPort &os) noexcept : os_(os), held_(os.lock(2)) {}
    ~Lock() { if (held_) { os_.unlock(); } }
    explicit operator bool() const noexcept { return held_; }

  private:
    IOsPort &os_;
    bool held_;
};
}

NetworkManager::NetworkManager(NetworkConfig cfg, std::unique_ptr<IRadioPhy> radio,
                               std::unique_ptr<ISystemClock> clock, std::unique_ptr<IOsPort> os,
                               std::unique_ptr<IRng> rng, std::unique_ptr<IRxHandler> handler) noexcept
    : cfg_(cfg), automatic_id_(cfg.node_id == UNASSIGNED_NODE), os_(std::move(os)), radio_(std::move(radio)), clock_(std::move(clock)), rng_(std::move(rng)),
      handler_(std::move(handler)),
      gateway_(GatewayEnabled && cfg.role == NodeRole::Gateway ? new (std::nothrow) Gateway(cfg.node_id) : nullptr),
      neighbors_(cfg) {}

bool NetworkManager::isGateway() const noexcept {
    return GatewayEnabled && gateway_ != nullptr;
}

Status NetworkManager::start() noexcept {
    if (!os_ || !radio_ || !clock_ || !rng_ || !handler_) {
        return Status::InvalidArgument;
    }
    if (started_) {
        return Status::Busy;
    }
    if (!GatewayEnabled && cfg_.role == NodeRole::Gateway) { return Status::InvalidConfig; }
    if (cfg_.role == NodeRole::Gateway && !isGateway()) {
        return Status::NoMemory;
    }
    if (automatic_id_ && (isGateway() || cfg_.station_uid == StationUid{})) {
        return Status::InvalidConfig;
    }
    timing_ = radio_->getTimingProfile();
    auto result = mac::validate(cfg_, timing_);
    if (result == Status::Ok) { result = radio_->init(); }
    if (result == Status::Ok) { result = radio_->configureLoRa(cfg_.lora); }
    if (result == Status::Ok) { result = radio_->sleep(); }
    if (result != Status::Ok) {
        return result;
    }
    sequence_ = rng_->nextByte();
    app_sequence_ = rng_->nextByte();
    stats_ = {};
    stats_.discovery_interval_s = cfg_.discovery_dio_interval_s;
    stats_.empty_mesh_discovery_interval_s = cfg_.empty_mesh_discovery_interval_s;
    stats_.role_mode = cfg_.clock_source == ClockSource::LSE_CRYSTAL || cfg_.has_gps_1pps
                           ? NodeRoleMode::RELAY_CFP : NodeRoleMode::LEAF_CAP_ONLY;
    if (isGateway()) {
        stats_.rank = 0;
        stats_.role_mode = NodeRoleMode::GATEWAY;
        for (int i = 0; i < 4; ++i) {
            generation_ = (generation_ << 8U) | rng_->nextByte();
        }
        if (!generation_) { generation_ = 1; }
        const auto assigned = gateway_->allocator.assignGateway(cfg_.node_id, cfg_.slots);
        if (assigned != Status::Ok) { return assigned; }
        own_slot_ = cfg_.slots - 1U;
        discovery_pending_ = !cfg_.empty_mesh_discovery_interval_s && cfg_.discovery_dio_interval_s;
        joined_ = locked_ = true;
        epoch_start_ = clock_->nowUs();
        stats_.sync_state = SyncState::FREE_RUNNING_MASTER;
        nextEpoch();
    }
    os_->enterCritical();
    accepting_ = true;
    discovery_request_pending_ = false;
    os_->exitCritical();
    started_ = true;
    publish();
    os_->notifyEvents(EVT_TX_QUEUED);
    return Status::Ok;
}

void NetworkManager::stop() noexcept {
    if (os_) { os_->notifyEvents(EVT_STOP); }
}
void NetworkManager::runLoop() noexcept {
    while (started_) { events(os_->waitEvents(100)); }
}
void NetworkManager::processPendingEvents() noexcept {
    if (started_) { events(os_->waitEvents(0)); }
}
void NetworkManager::onRadioIrqFromIsr() noexcept {
    const auto stamp = clock_->nowUs();
    const auto key = os_->enterCriticalFromIsr();
    irq_stamp_ = stamp;
    os_->exitCriticalFromIsr(key);
    os_->notifyEventsFromIsr(EVT_RADIO_IRQ);
}
void NetworkManager::onSlotTimerFromIsr() noexcept {
    os_->notifyEventsFromIsr(EVT_SLOT_TIMER);
}
void NetworkManager::onPpsFromIsr(std::uint64_t stamp) noexcept {
    if (!cfg_.has_gps_1pps) { return; }
    const auto key = os_->enterCriticalFromIsr();
    pps_ = stamp;
    ++pps_count_;
    os_->exitCriticalFromIsr(key);
    os_->notifyEventsFromIsr(EVT_1PPS);
}

NetworkStats NetworkManager::getStats() const noexcept {
    if (!os_) { return {}; }
    os_->enterCritical();
    auto snapshot = published_;
    snapshot.queue_drops += ingress_drops_;
    os_->exitCritical();
    return snapshot;
}
NetworkDebugStats NetworkManager::getDebugStats() const noexcept {
    if (!os_) { return {}; }
    os_->enterCritical();
    auto snapshot = published_debug_;
    snapshot.queue_drops += ingress_drops_;
    os_->exitCritical();
    return snapshot;
}
void NetworkManager::publish() noexcept {
    stats_.synced = locked_;
    stats_.joined = joined_;
    debug_.synced = locked_;
    debug_.frame = frame_;
    debug_.schedule = schedule_;
    debug_.slot_count = cfg_.slots;
    debug_.guard_us = cfg_.guard_us;
    debug_.tx_power_dbm = stats_.tx_power_dbm;
    debug_.queue_drops = stats_.queue_drops;
    stats_.assigned_slot = own_slot_;
    stats_.superframe_epoch = frame_;
    stats_.peer_1pps_holdover_s = cfg_.peer_1pps_holdover_s;
    stats_.empty_mesh_double_pulse = cfg_.empty_mesh_double_pulse;
    stats_.cap_listen_modulo = cfg_.cap_listen_modulo;
    stats_.parent_cad_modulo = cfg_.parent_cad_modulo;
    stats_.pending_leaf_downlinks = static_cast<std::uint8_t>(std::count_if(
        downlinks_.begin(), downlinks_.end(), [](const Downlink &entry) { return entry.occupied; }));
    stats_.tx_queue_capacity = Scheduler::Capacity;
    {
        const Lock lock(*os_);
        if (lock) {
            stats_.tx_queue_depth = 0;
            for (std::size_t i = 0; i < Scheduler::Capacity; ++i)
                stats_.tx_queue_depth += scheduler_[i].occupied;
        }
    }
    if (isGateway()) {
        for (std::size_t i = 0; i < gateway_->registrations.size(); ++i) {
            const auto id = gateway_->registrations[i].node;
            const auto parent = gateway_->topology.parentOf(id);
            debug_.routes[i] = parent == NO_NODE ? NodeRoute{} :
                NodeRoute{id, parent, gateway_->allocator.findSlot(id)};
        }
        if (stats_.timing_metrics_available) {
            stats_.clock_offset_ppm = static_cast<std::int32_t>(ticks_per_sec_) - 1'000'000;
            const auto reference = std::max(last_pps_ / 1000U, stats_.last_peer_1pps_sync_ms);
            const auto now = clock_->nowMs();
            stats_.last_sync_age_ms = now > reference ? static_cast<std::uint32_t>(std::min<std::uint64_t>(
                UINT32_MAX, now - reference)) : 0;
        }
    }
    os_->enterCritical();
    debug_.pps_count = pps_count_;
    debug_.last_pps_us = pps_;
    if (isGateway()) {
        discovery_request_pending_ = (locked_ && discovery_pending_) || discovery_request_ != 0;
    }
    published_ = stats_;
    published_debug_ = debug_;
    os_->exitCritical();
}

Status NetworkManager::enqueueTxData(std::uint16_t dest, std::uint8_t packet_type, std::uint8_t flags,
                                     const std::uint8_t *data, std::size_t len, std::uint8_t *id) noexcept {
    return sendApplicationData(dest, packet_type, flags, data, len, TxPriority::Normal, id);
}
Status NetworkManager::sendApplicationData(std::uint16_t dest, std::uint8_t packet_type, std::uint8_t flags,
                                            const std::uint8_t *data, std::size_t len,
                                            TxPriority priority, std::uint8_t *id) noexcept {
    if (!os_ || dest == NO_NODE || dest == (automatic_id_ ? UNASSIGNED_NODE : cfg_.node_id) || !isApplication(packet_type) ||
        (flags & ~(FLAG_REQ_HBH_ACK | FLAG_REQ_E2E_ACK | FLAG_IS_ACK | FLAG_IS_NACK)) ||
        (!data && len) || len > MAX_APP_PAYLOAD_LEN) {
        return Status::InvalidArgument;
    }
    const Lock lock(*os_);
    if (!lock) { return Status::Busy; }
    os_->enterCritical();
    const bool accepting = accepting_;
    const auto epoch = published_debug_.frame;
    os_->exitCritical();
    if (!accepting) { return Status::NotReady; }
    Work work{};
    const auto source = automatic_id_ ? UNASSIGNED_NODE : cfg_.node_id;
    work.header = {source, dest, NO_NODE, app_sequence_, flags, packet_type, 0};
    work.len = static_cast<std::uint8_t>(len);
    if (len) { std::memcpy(work.payload.data(), data, len); }
    if (!scheduler_.push(work, priority == TxPriority::Urgent ? TxCategory::UrgentApp : TxCategory::LocalApp,
                         epoch)) {
        os_->enterCritical();
        ++ingress_drops_;
        os_->exitCritical();
        return Status::Full;
    }
    if (id) { *id = app_sequence_; }
    ++app_sequence_;
    os_->notifyEvents(EVT_TX_QUEUED);
    return Status::Ok;
}

Status NetworkManager::requestDiscovery(std::uint8_t command, std::uint16_t interval) noexcept {
    if (!isGateway() || !os_) { return Status::InvalidArgument; }
    os_->enterCritical();
    Status result = Status::NotReady;
    if (accepting_) {
        if (discovery_request_ || (command == ManualPulse && discovery_request_pending_)) {
            result = Status::Busy;
        } else {
            discovery_request_ = command;
            discovery_request_interval_ = interval;
            discovery_request_pending_ = true;
            result = Status::Ok;
        }
    }
    os_->exitCritical();
    if (result == Status::Ok) { os_->notifyEvents(EVT_TX_QUEUED); }
    return result;
}
Status NetworkManager::setEmptyMeshDiscoveryInterval(std::uint16_t interval_s) noexcept {
    return requestDiscovery(SetEmptyInterval, interval_s);
}
Status NetworkManager::setDiscoveryDioInterval(std::uint16_t interval_s) noexcept {
    return requestDiscovery(SetInterval, interval_s);
}
Status NetworkManager::setEmptyMeshDoublePulse(bool enabled) noexcept {
    return requestDiscovery(SetDoublePulse, enabled);
}
Status NetworkManager::setPeer1PpsHoldover(std::uint16_t holdover_s) noexcept {
    return requestDiscovery(SetHoldover, holdover_s);
}
Status NetworkManager::triggerNetworkDiscoveryPulse() noexcept {
    return requestDiscovery(ManualPulse, 0);
}

std::uint64_t NetworkManager::scaled(std::uint64_t us) const noexcept {
    return (us * ticks_per_sec_ + mac::SECOND_US / 2U) / mac::SECOND_US;
}
bool NetworkManager::ppsFresh(std::uint64_t now) const noexcept {
    return heard_pps_ && now >= last_pps_ && now - last_pps_ < scaled(2'000'000U);
}

void NetworkManager::events(std::uint32_t bits) noexcept {
    if (bits & EVT_STOP) {
        idle();
        clock_->cancelAlarm();
        os_->enterCritical();
        accepting_ = false;
        os_->exitCritical();
        started_ = locked_ = false;
        publish();
        return;
    }
    os_->enterCritical();
    const auto pps = pps_;
    const auto irq_time = irq_stamp_;
    const auto request = discovery_request_;
    const auto interval = discovery_request_interval_;
    discovery_request_ = 0;
    os_->exitCritical();
    if (request == SetEmptyInterval) {
        if (stats_.empty_mesh_discovery_interval_s != interval) {
            stats_.empty_mesh_discovery_interval_s = interval;
            empty_discovery_due_ = frame_;
            updateEmptyDiscovery();
        }
    } else if (request == SetDoublePulse) {
        cfg_.empty_mesh_double_pulse = interval != 0;
        if (!interval) { empty_discovery_pair_pending_ = false; }
    } else if (request == SetHoldover) {
        cfg_.peer_1pps_holdover_s = interval;
    } else if (request == SetInterval || request == ManualPulse) {
        if (request == SetInterval) { stats_.discovery_interval_s = interval; }
        ++stats_.discovery_seq_num;
        discovery_pending_ = true;
        discovery_manual_ = discovery_manual_ || request == ManualPulse;
    }
    const auto now = clock_->nowUs();
    if (isGateway() && (bits & EVT_1PPS) && (!heard_pps_ || pps > last_pps_)) { onGatewayPps(pps); }
    if (bits & EVT_RADIO_IRQ) { irq(irq_time); }
    else if ((bits & EVT_SLOT_TIMER) && cfg_.radio_poll_us && operation_ != Operation::Idle) { irq(now); }
    if (!isGateway() && (bits & EVT_1PPS) && (!heard_pps_ || pps > last_pps_)) {
        if (heard_pps_ && pps - last_pps_ >= 900'000U && pps - last_pps_ <= 1'100'000U) {
            const auto sample = pps - last_pps_;
            ticks_per_sec_ = have_rate_ ? (3 * ticks_per_sec_ + sample + 2) / 4 : sample;
            have_rate_ = true;
        }
        heard_pps_ = true;
        last_pps_ = pps;
        if (locked_) {
            if (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY) {
                stats_.role_mode = NodeRoleMode::RELAY_CFP;
                joined_ = lease_pending_ = false;
                join_due_ = cap_retry_epoch_ = frame_;
                // A CAP leaf may have gone 30 seconds without an exchange. Start the relay watchdog at promotion.
                acquire_due_ = frame_ + ReacquireSeconds;
                cap_failures_ = 0;
            }
        }
    }
    updateTiming(now);
    advance(clock_->nowUs());
    arm(clock_->nowUs());
    publish();
}

void NetworkManager::acquire() noexcept {
    idle();
    locked_ = have_reference_ = window_valid_ = parent_pps_aligned_ = false;
    missed_leaf_acks_ = 0;
    passive_error_ppm_ = 60;
    if (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY) {
        // A new phase lock must be followed by a fresh lease, even on the same generation.
        joined_ = lease_pending_ = false;
    }
    if (!ppsFresh(clock_->nowUs()) && cfg_.clock_source != ClockSource::LSE_CRYSTAL) { have_rate_ = false; }
    stats_.sync_state = SyncState::UNSYNCED_LISTEN;
}

bool NetworkManager::resetNetwork(std::uint32_t generation, std::uint32_t epoch) noexcept {
    {
        const Lock lock(*os_);
        if (!lock) { return false; }
        scheduler_.resetForNetwork(epoch);
        selected_ = Scheduler::None;
    }
    acquire();
    follow_ = NoDownlink;
    previous_generation_ = generation_;
    generation_ = generation;
    gateway_phase_handoff_ = false;
    if (automatic_id_) { cfg_.node_id = UNASSIGNED_NODE; }
    neighbors_ = routing::NeighborTable(cfg_);
    peers_ = {};
    children_ = {};
    downlinks_ = {};
    schedule_ = {};
    stats_.preferred_parent = stats_.rank = NO_NODE;
    own_slot_ = SLOT_CAP_UNSYNCED;
    joined_ = discovery_seen_ = discovery_pending_ = lease_pending_ = false;
    cap_retry_epoch_ = epoch;
    cap_failures_ = 0;
    seen_.clear();
    seen_control_.clear();
    return true;
}

void NetworkManager::observeTiming(std::uint32_t epoch, std::uint64_t stamp, std::uint32_t offset) noexcept {
    if (isGateway() || (have_reference_ && !reached(epoch, reference_epoch_))) { return; }
    const auto estimate = scaled(offset);
    if (stamp < estimate) { return; }
    auto anchor = stamp - estimate;
    const auto had_reference = have_reference_;
    const auto pps = ppsFresh(clock_->nowUs());
    if (have_reference_ && epoch != reference_epoch_) {
        const std::uint32_t epochs = epoch - reference_epoch_;
        if (stamp > reference_stamp_ && epochs <= 3600U) {
            const auto ticks = stamp - reference_stamp_;
            const auto elapsed = std::uint64_t{epochs} * mac::SECOND_US + offset - reference_offset_;
            const auto sample = (ticks * mac::SECOND_US + elapsed / 2U) / elapsed;
            if (sample >= 900'000U && sample <= 1'100'000U && !pps) {
                const auto difference = sample > ticks_per_sec_ ? sample - ticks_per_sec_ : ticks_per_sec_ - sample;
                const auto noise_ppm = (std::uint64_t{PhaseNoiseUs} * mac::SECOND_US) / elapsed;
                if (!have_rate_ || difference > noise_ppm || elapsed >= LeafPeriod * mac::SECOND_US) {
                    ticks_per_sec_ = have_rate_ ? (3 * ticks_per_sec_ + sample + 2) / 4 : sample;
                }
                const auto excess = have_rate_ && difference > noise_ppm ? difference - noise_ppm : 0;
                passive_error_ppm_ = static_cast<std::uint32_t>(
                    std::max<std::uint64_t>(60, (3 * passive_error_ppm_ + excess + 2) / 4));
                have_rate_ = true;
                const auto corrected = scaled(offset);
                if (stamp >= corrected) { anchor = stamp - corrected; }
            }
        }
    }
    if (!have_reference_ || epoch != reference_epoch_) {
        reference_epoch_ = epoch;
        reference_start_ = anchor;
        reference_stamp_ = stamp;
        reference_offset_ = offset;
    } else if (!locked_) {
        return;
    }
    have_reference_ = true;
    if (!locked_ && !pps && cfg_.clock_source != ClockSource::LSE_CRYSTAL && (!had_reference || !have_rate_)) {
        return;
    }
    if (!locked_) {
        locked_ = true;
        frame_ = epoch;
        epoch_start_ = anchor;
        stats_.sync_state = SyncState::SYNCED_PASSIVE;
        if (pps) { classifyNodePps(); }
        if (!pps && cfg_.clock_source != ClockSource::LSE_CRYSTAL) {
            stats_.role_mode = NodeRoleMode::LEAF_CAP_ONLY;
        } else {
            stats_.role_mode = NodeRoleMode::RELAY_CFP;
        }
        if (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY && !joined_) {
            join_due_ = frame_;
            if (!automatic_id_) {
                cap_retry_epoch_ = frame_;
                cap_failures_ = 0;
            }
        }
        acquire_due_ = epoch + ReacquireSeconds;
        nextEpoch();
    } else if (epoch == frame_) {
        const auto error = static_cast<std::int32_t>(anchor - epoch_start_);
        // Local PPS can move the gateway's frame by up to half a second.
        // Follow the parent's new phase even when the mesh generation is unchanged.
        if (error >= -510'000 && error <= 510'000) {
            epoch_start_ = anchor;
            if (pps) { classifyNodePps(); }
        }
    }
}

bool NetworkManager::mayTransmit(std::uint64_t now) const noexcept {
    if (stats_.sync_state != SyncState::HOLDOVER) { return true; }
    return now - last_pps_ < scaled(2'000'000U + cfg_.guard_us * 100U);
}

void NetworkManager::classifyNodePps() noexcept {
    // A PPS-aligned parent supplies the frame number; local PPS supplies its phase.
    if (parent_pps_aligned_) {
        epoch_start_ += phaseError(last_pps_, epoch_start_, ticks_per_sec_);
        stats_.sync_state = SyncState::SYNCED_1PPS;
    } else {
        stats_.sync_state = SyncState::SYNCED_PASSIVE;
    }
}

void NetworkManager::onGatewayPps(std::uint64_t stamp) noexcept {
    const auto elapsed = stamp - last_pps_;
    if (heard_pps_ && elapsed >= 900'000U && elapsed <= 1'100'000U) {
        auto &rate = gateway_->local_rate;
        rate = gateway_->have_local_rate ? (3 * rate + elapsed + 2) / 4 : elapsed;
        gateway_->have_local_rate = true;
    }
    heard_pps_ = true;
    last_pps_ = stamp;
    if (stamp == epoch_start_) { stats_.sync_state = SyncState::SYNCED_1PPS; }
    if (stats_.sync_state == SyncState::SYNCED_PEER_1PPS) { stats_.sync_state = SyncState::FREE_RUNNING_MASTER; }
    stats_.peer_1pps_source_id = NO_NODE;
    gateway_->peer_timing = {};
}

void NetworkManager::observePeerTiming(const FrameView &v, std::uint64_t stamp, std::uint32_t offset) noexcept {
    const auto &h = v.header;
    const bool phase_report = isApplication(h.pkt_type) && (h.flags & FLAG_PPS_PHASE);
    if (!isGateway() || !cfg_.peer_1pps_holdover_s || ppsFresh(clock_->nowUs()) ||
        (!(h.flags & FLAG_SYNCED_1PPS) && !phase_report) || h.tx_slot >= cfg_.slots || h.source_id != v.previous_hop ||
        offset >= cfg_.frame_seconds * mac::SECOND_US || stamp < scaled(offset)) {
        return;
    }

    // Express the receive timestamp relative to the PPS nearest the sender's
    // frame boundary. Keep the offset unsigned for the existing rate filter.
    constexpr std::uint32_t HalfSecond = mac::SECOND_US / 2U;
    std::int32_t phase_us = 0;
    if (phase_report) {
        phase_us = static_cast<std::int16_t>(readLe16(v.payload + v.len)) * PPS_PHASE_UNIT_US;
        if (phase_us < -static_cast<std::int32_t>(HalfSecond) || phase_us > static_cast<std::int32_t>(HalfSecond) ||
            h.superframe_epoch != frame_ || schedule_.owner[h.tx_slot] != h.source_id ||
            schedule_.parent[h.tx_slot] != cfg_.node_id || h.dest_id != cfg_.node_id || h.next_hop_id != cfg_.node_id) {
            return;
        }
    }
    offset += HalfSecond - phase_us;
    const auto pps_anchor = [stamp, offset](std::uint64_t rate) {
        return static_cast<std::int64_t>(stamp) +
               (static_cast<std::int64_t>(HalfSecond) - offset) * static_cast<std::int64_t>(rate) /
                   mac::SECOND_US;
    };
    const auto anchor = pps_anchor(ticks_per_sec_);
    if (anchor < 0) { return; }
    auto &peer = gateway_->peer_timing;
    const auto source = stats_.peer_1pps_source_id;
    if (source == h.source_id && peer.phase_report && !phase_report) { return; }
    const auto raw_error = phaseError(anchor, epoch_start_, ticks_per_sec_);
    const bool jump = raw_error > PeerPhaseJumpUs || raw_error < -PeerPhaseJumpUs;
    if (jump) {
        const auto difference = phaseError(ticks_per_sec_ + raw_error,
                                           ticks_per_sec_ + peer.candidate_phase, ticks_per_sec_);
        const auto age = frame_ - peer.candidate_frame;
        // The free-running gateway can drift between spaced telemetry samples.
        const auto tolerance = static_cast<std::int32_t>(PhaseNoiseUs + std::min<std::uint32_t>(age, 90U) * 1000U);
        if (peer.candidate_id != h.source_id || age > cfg_.peer_1pps_holdover_s ||
            difference > tolerance || difference < -tolerance) {
            peer.candidate_id = h.source_id;
            peer.candidate_frame = frame_;
            peer.candidate_phase = raw_error;
            return;
        }
        if (peer.candidate_frame == frame_) { return; }
    }
    peer.candidate_id = NO_NODE;

    // A phase step is not oscillator drift. Sample the rate only across
    // phase-consistent frames from the same physical sender.
    auto rate = peer.pending ? peer.rate : ticks_per_sec_;
    if (!jump && source == h.source_id && peer.phase_report == phase_report && stamp > peer.stamp) {
        const auto elapsed = stamp - peer.stamp;
        const auto elapsed_at_slot = static_cast<std::int64_t>(elapsed) +
                                     static_cast<std::int64_t>(scaled(peer.offset)) -
                                     static_cast<std::int64_t>(scaled(offset));
        const auto max_elapsed = scaled(std::uint64_t{cfg_.peer_1pps_holdover_s} * mac::SECOND_US);
        if (elapsed_at_slot > 0 && static_cast<std::uint64_t>(elapsed_at_slot) <= max_elapsed) {
            // Count elapsed seconds in our own timebase. The peer's epoch
            // numbering is never used to update the gateway's schedule.
            const auto seconds = (elapsed_at_slot + ticks_per_sec_ / 2U) / ticks_per_sec_;
            if (seconds) {
                const auto duration = seconds * mac::SECOND_US + offset - peer.offset;
                const auto sample = (elapsed * mac::SECOND_US + duration / 2U) / duration;
                if (sample >= 900'000U && sample <= 1'100'000U) {
                    rate = (3 * rate + sample + 2U) / 4U;
                }
            }
        }
    }
    const auto adjusted_anchor = pps_anchor(rate);
    if (adjusted_anchor < 0) { return; }
    const auto error = phaseError(adjusted_anchor, epoch_start_, ticks_per_sec_);
    const bool first_lock = stats_.sync_state != SyncState::SYNCED_PEER_1PPS && !peer.pending;
    peer.phase = first_lock || jump ? error : std::clamp<std::int64_t>(error / 4, -PeerPhaseStepUs, PeerPhaseStepUs);
    peer.rate = rate;
    peer.offset = offset;
    peer.stamp = stamp;
    peer.pending = true;
    peer.phase_report = phase_report;
    stats_.peer_1pps_source_id = h.source_id;
    stats_.last_peer_1pps_sync_ms = stamp / 1000U;
    handler_->onPeerTimingSample(h.source_id, stamp);
}

void NetworkManager::alignGatewayBoundary(std::uint64_t now) noexcept {
    auto &peer = gateway_->peer_timing;
    std::int64_t correction = 0;
    if (ppsFresh(now)) {
        stats_.sync_state = SyncState::SYNCED_1PPS;
        ticks_per_sec_ = gateway_->have_local_rate ? gateway_->local_rate : ticks_per_sec_;
        correction = phaseError(last_pps_, epoch_start_, ticks_per_sec_);
        if (correction < -static_cast<std::int64_t>(PhaseNoiseUs) || correction > PhaseNoiseUs) {
            solicited_dio_ = true;
            trickle_.reset(clock_->nowMs());
        }
    } else if (peer.pending) {
        if (peer.phase < -static_cast<std::int64_t>(PhaseNoiseUs) || peer.phase > PhaseNoiseUs) {
            solicited_dio_ = true;
            trickle_.reset(clock_->nowMs());
        }
        correction = peer.phase + cfg_.frame_seconds *
                     (static_cast<std::int64_t>(peer.rate) - static_cast<std::int64_t>(ticks_per_sec_));
        ticks_per_sec_ = peer.rate;
        peer.pending = false;
        stats_.sync_state = SyncState::SYNCED_PEER_1PPS;
    }
    if (stats_.sync_state == SyncState::SYNCED_1PPS || stats_.sync_state == SyncState::SYNCED_PEER_1PPS) {
        stats_.timing_metrics_available = true;
        stats_.last_phase_error_us = static_cast<std::int16_t>(std::clamp<std::int64_t>(
            correction, INT16_MIN, INT16_MAX));
    }
    epoch_start_ = static_cast<std::uint64_t>(static_cast<std::int64_t>(epoch_start_) + correction);
}

void NetworkManager::updateTiming(std::uint64_t now) noexcept {
    if (!locked_) { return; }
    const bool pps_relay = !isGateway() && cfg_.clock_source != ClockSource::LSE_CRYSTAL &&
                           stats_.role_mode == NodeRoleMode::RELAY_CFP && heard_pps_;
    if ((stats_.sync_state == SyncState::SYNCED_1PPS ||
         (stats_.sync_state == SyncState::SYNCED_PASSIVE && pps_relay)) && !ppsFresh(now)) {
        stats_.sync_state = isGateway() ? SyncState::FREE_RUNNING_MASTER : SyncState::HOLDOVER;
    }
    if (isGateway() && stats_.peer_1pps_source_id != NO_NODE &&
        now >= gateway_->peer_timing.stamp + scaled(std::uint64_t{cfg_.peer_1pps_holdover_s} * 1'000'000U)) {
        stats_.sync_state = SyncState::FREE_RUNNING_MASTER;
        stats_.peer_1pps_source_id = NO_NODE;
        gateway_->peer_timing = {};
    }
    if (stats_.sync_state == SyncState::HOLDOVER && now - last_pps_ >= scaled(10'000'000)) {
        if (cfg_.clock_source != ClockSource::LSE_CRYSTAL) {
            stats_.role_mode = NodeRoleMode::LEAF_CAP_ONLY;
            own_slot_ = SLOT_CAP_UNSYNCED;
            joined_ = false;
            children_ = {};
            acquire();
            return;
        }
        stats_.sync_state = SyncState::SYNCED_PASSIVE;
    }
    if (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY && have_reference_ && now >= reference_start_) {
        const auto age_ms = (now - reference_start_) / 1000U;
        if (age_ms * passive_error_ppm_ > (MaxLeafPhaseErrorUs - PhaseNoiseUs) * 1000U) {
            acquire();
            return;
        }
    }
    const auto frame_ticks = ticks_per_sec_ * cfg_.frame_seconds;
    if (now >= epoch_start_ + frame_ticks) {
        if (operation_ == Operation::WaitAck || operation_ == Operation::Tx) {
            finish(AckStatus::STATUS_DROPPED, true);
        }
        idle();
        const auto count = (now - epoch_start_) / frame_ticks;
        epoch_start_ += count * frame_ticks;
        frame_ += static_cast<std::uint32_t>(count) * cfg_.frame_seconds;
        if (isGateway()) {
            alignGatewayBoundary(now);
        } else if (ppsFresh(now)) {
            classifyNodePps();
        }
        nextEpoch();
    }
}

void NetworkManager::nextEpoch() noexcept {
    cursor_ = 0;
    window_valid_ = false;
    cap_jitter_ = rng_->nextByte();
    maintenance();
}

void NetworkManager::updateEmptyDiscovery() noexcept {
    const auto &registrations = gateway_->registrations;
    const bool empty = stats_.empty_mesh_discovery_interval_s &&
                       std::none_of(registrations.begin(), registrations.end(),
                                    [](const Gateway::Registration &r) { return r.node != NO_NODE; });
    if (stats_.empty_mesh_discovery_active != empty) {
        stats_.empty_mesh_discovery_active = empty;
        empty_discovery_pair_pending_ = false;
        empty_discovery_due_ = frame_;
    }
}

void NetworkManager::maintenance() noexcept {
    if (!isGateway() && stats_.role_mode != NodeRoleMode::LEAF_CAP_ONLY && reached(frame_, acquire_due_)) {
        acquire();
        return;
    }
    if (!isGateway() && stats_.role_mode == NodeRoleMode::RELAY_CFP && joined_ && reached(frame_, probe_due_) &&
        probe_peer_ == NO_NODE) {
        probe_peer_ = neighbors_.dueProbe(clock_->nowMs());
        if (probe_peer_ == NO_NODE) {
            for (const auto &candidate : peers_) {
                const auto *entry = neighbors_.find(candidate.id);
                if (entry && candidate.id != stats_.preferred_parent && !entry->has_feedback &&
                    entry->advertised_parent != cfg_.node_id && !child(candidate.id)) {
                    probe_peer_ = candidate.id;
                    break;
                }
            }
        }
    }
    for (auto &entry : children_) {
        if (entry.id != NO_NODE && reached(frame_, entry.expires)) { entry = {}; }
    }
    for (auto &entry : downlinks_) {
        if (entry.occupied && clock_->nowMs() >= entry.expires_ms) { entry.occupied = false; }
    }
    if (isGateway()) {
        for (auto &entry : gateway_->registrations) {
            if (entry.node != NO_NODE && reached(frame_, entry.expires)) {
                {
                    const Lock lock(*os_);
                    if (!lock) { continue; }
                    for (std::size_t i = 0; i < Scheduler::Capacity; ++i) {
                        const auto &work = scheduler_[i].work.header;
                        if (scheduler_[i].occupied && (work.dest_id == entry.node ||
                            work.next_hop_id == entry.node || work.source_id == entry.node)) { scheduler_.erase(i); }
                    }
                }
                gateway_->topology.remove(entry.node);
                gateway_->allocator.release(entry.node);
                if (auto *old_child = child(entry.node)) { *old_child = {}; }
                for (auto &downlink : downlinks_) {
                    if (downlink.occupied && downlink.work.header.dest_id == entry.node) { downlink.occupied = false; }
                }
                seen_.forget(entry.node);
                seen_control_.forget(entry.node);
                neighbors_.forget(entry.node);
                handler_->onStationLeaseExpired(entry.node);
                entry = {};
            }
        }
        gateway_->allocator.expire(frame_);
        updateEmptyDiscovery();
        schedule_ = gateway_->allocator.schedule();
    } else {
        schedule_ = {};
        if ((joined_ || (automatic_id_ && cfg_.node_id != UNASSIGNED_NODE)) && reached(frame_, lease_expires_)) {
            joined_ = lease_pending_ = false;
            if (automatic_id_) {
                cfg_.node_id = UNASSIGNED_NODE;
                neighbors_.setLocalId(cfg_.node_id);
                seen_.clear();
                seen_control_.clear();
                refreshParent();
            }
            own_slot_ = SLOT_CAP_UNSYNCED;
            join_due_ = frame_;
            children_ = {};
        }
        if (own_slot_ < cfg_.slots && joined_) {
            schedule_.owner[own_slot_] = cfg_.node_id;
            schedule_.parent[own_slot_] = stats_.preferred_parent;
        }
        const auto parent = peer(stats_.preferred_parent);
        if (parent.slot < cfg_.slots) { schedule_.owner[parent.slot] = parent.id; }
        for (const auto &entry : children_) {
            if (entry.id != NO_NODE && entry.slot < cfg_.slots) {
                schedule_.owner[entry.slot] = entry.id;
                schedule_.parent[entry.slot] = cfg_.node_id;
            }
        }
    }

    // Move leaf-bound traffic out of the shared pool before its next CAP poll.
    const Lock lock(*os_);
    if (!lock) { return; }
    for (std::size_t i = 0; i < Scheduler::Capacity; ++i) {
        auto &queued = scheduler_[i];
        if (!queued.occupied || !route(queued.work)) { continue; }
        const auto *receiver = child(queued.work.header.next_hop_id);
        if (receiver && receiver->slot == SLOT_CAP_UNSYNCED && cacheDownlink(queued.work)) {
            scheduler_.erase(i);
        }
    }
}

bool NetworkManager::leafDataEpoch(std::uint8_t modulo) const noexcept {
    const auto phase = ((static_cast<unsigned>(cfg_.node_id) * 7U) % LeafPeriod) / modulo * modulo;
    return frame_ % LeafPeriod == phase;
}

bool NetworkManager::leafTimingProbeDue(std::uint8_t modulo) const noexcept {
    // Refresh at the current parent CAP if our phase estimate could expire
    // before the next one. The accuracy budget includes RX timestamp noise.
    const auto next_age = std::uint64_t{frame_ - reference_epoch_} + std::max(modulo, cfg_.frame_seconds);
    return have_reference_ && next_age * passive_error_ppm_ >= MaxLeafPhaseErrorUs - PhaseNoiseUs;
}

bool NetworkManager::findWindow(std::uint64_t now) noexcept {
    while (cursor_ < cfg_.slots + 4U) {
        const auto index = cursor_++;
        Window next{};
        std::uint32_t offset = 0, end = cfg_.cap_us;
        if (index == 0) {
            const auto parent = peer(stats_.preferred_parent);
            const auto modulo = parent.id == NO_NODE ? cfg_.cap_listen_modulo : parent.cap_modulo;
            const bool leaf = stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY;
            const bool refresh_due = reached(frame_, join_due_);
            if (isGateway() || frame_ % modulo != 0 || !reached(frame_, cap_retry_epoch_) ||
                (leaf && joined_ && !leafDataEpoch(modulo) && !refresh_due &&
                 !missed_leaf_acks_ && frame_ != leaf_first_cap_epoch_ && !leafTimingProbeDue(modulo)) ||
                (!leaf && joined_ && !reached(frame_, join_due_) && probe_peer_ == NO_NODE)) {
                continue;
            }
            offset = static_cast<std::uint32_t>(std::max(mac::prepareUs(timing_),
                std::uint64_t{8'000U + (cfg_.cap_cad_spacing_us - 9'000U) * cap_jitter_ / 255U}));
            next.action = Action::CapTx;
        } else if (index < 4) {
            if (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY || !joined_ || frame_ % cfg_.cap_listen_modulo) {
                continue;
            }
            offset = mac::capCadOffsetUs(cfg_, index - 1U);
            next.action = Action::CapCad;
        } else {
            const auto slot = static_cast<std::uint8_t>(index - 4U);
            next.slot = slot;
            const auto start = mac::slotOffsetUs(cfg_, slot);
            end = start + cfg_.slot_duration_us;
            const auto parent = peer(stats_.preferred_parent);
            // A leaf never owns a CFP slot, but checks its parent's slot on
            // discovery epochs so it can receive timed DIO and refresh phase.
            const bool leaf = stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY;
            if (leaf && (slot != parent.slot || frame_ % cfg_.parent_cad_modulo)) { continue; }
            if (leaf) {
                offset = start + mac::CFP_CAD_OFFSET_US;
                next.action = Action::CfpCad;
            } else if (schedule_.parent[slot] == cfg_.node_id ||
                       (slot == parent.slot && (!joined_ || lease_pending_))) {
                // An expected CFP packet can arrive either side of a single
                // CAD check. Open RX before TX in the known peer's slot.
                // Leave room to receive a GPS-locked child while the gateway
                // is still learning its phase. Keep the normal slot cutoff.
                const bool seek_peer = isGateway() && cfg_.peer_1pps_holdover_s &&
                                       stats_.sync_state == SyncState::FREE_RUNNING_MASTER;
                next.rx_margin_us = seek_peer ? PeerRxLeadUs : 0U;
                offset = start - std::min(start, next.rx_margin_us);
                next.action = Action::CfpRx;
            } else {
                const bool known_neighbor_slot = std::any_of(peers_.begin(), peers_.end(), [slot](const Peer &entry) {
                    return entry.id != NO_NODE && entry.slot == slot;
                });
                if (joined_ && slot == own_slot_ && mayTransmit(now)) {
                    offset = start + mac::CFP_TX_OFFSET_US;
                    next.action = Action::CfpTx;
                } else if ((slot == parent.slot && frame_ % cfg_.parent_cad_modulo == 0) ||
                           (!isGateway() && frame_ % cfg_.parent_cad_modulo == 0 &&
                            (!joined_ || known_neighbor_slot || frame_ % (3U * cfg_.parent_cad_modulo) == 0))) {
                    const auto widen = stats_.sync_state == SyncState::HOLDOVER ? cfg_.guard_us : 0U;
                    offset = start + mac::CFP_CAD_OFFSET_US - std::min(widen, start);
                    next.action = Action::CfpCad;
                } else {
                    continue;
                }
            }
        }
        next.target = epoch_start_ + scaled(offset);
        next.cutoff = epoch_start_ + scaled(end - cfg_.guard_us);
        // A check can run across task jitter, but never re-open a completed window.
        const auto tolerance = next.action == Action::CfpTx ? 1'000U : 2'000U;
        if (now > next.target + scaled(tolerance)) { continue; }
        const auto lead = scaled(mac::prepareUs(timing_));
        next.wake = next.target > lead ? next.target - lead : 0;
        window_ = next;
        return true;
    }
    return false;
}

void NetworkManager::idle(bool keep_adjacent) noexcept {
    if (awake_ || standby_held_) {
        const auto now = clock_->nowUs();
        const bool candidate = keep_adjacent && cfg_.standby_between_adjacent_windows &&
                               (window_valid_ || (window_valid_ = findWindow(now)));
        standby_held_ = candidate && window_.wake <= now + scaled(mac::prepareUs(timing_)) &&
                        radio_->standby() == Status::Ok;
        if (!standby_held_) { (void)radio_->sleep(); }
    }
    awake_ = false;
    deadline_ = 0;
    operation_ = Operation::Idle;
}

void NetworkManager::advance(std::uint64_t now) noexcept {
    if (operation_ == Operation::ReplyPending && now >= action_after_) {
        operation_ = Operation::Reply;
        if (now >= deadline_ ||
            radio_->launchTransmit(static_cast<std::uint32_t>(deadline_ - now)) != Status::Ok) {
            idle();
        } else {
            ++debug_.tx_control[type(PacketType::HBH_ACK) - 1];
            stats_.tx_power_dbm = sent_power_;
            const auto &h = reply_.header;
            handler_->onPacketTrace({now, true, false, false, h.pkt_type, h.source_id, h.dest_id,
                                     cfg_.node_id, h.msg_id, static_cast<std::uint8_t>(tx_len_), 0, 0, sent_power_,
                                     h.next_hop_id, h.flags, h.tx_slot, reply_.payload[6]});
        }
    } else if (operation_ == Operation::FollowPending && now >= action_after_) {
        transmit();
    }
    if (deadline_ && now >= deadline_) {
        if (operation_ == Operation::Tx || operation_ == Operation::WaitAck) {
            finish(AckStatus::STATUS_DROPPED, true);
        }
        idle();
    }
    if (operation_ != Operation::Idle && operation_ != Operation::Acquire) { return; }
    if (!locked_) {
        if (!isGateway() && operation_ != Operation::Acquire) {
            receive(Operation::Acquire, 0);
        }
        return;
    }
    if (operation_ == Operation::Acquire) { idle(); }
    while (operation_ == Operation::Idle) {
        if (!window_valid_) {
            window_valid_ = findWindow(now);
            if (!window_valid_) { idle(); return; }
        }
        if (now < window_.wake) { return; }
        if (!awake_) {
            const bool cap = window_.action == Action::CapCad || window_.action == Action::CapTx;
            const bool tx = window_.action == Action::CapTx || window_.action == Action::CfpTx;
            bool ready = false;
            if (tx) {
                ready = mayTransmit(now) && select(cap);
            } else if (radio_->standby() == Status::Ok) {
                awake_ = true;
                ready = radio_->setPreambleSymbols(cap ? cfg_.cap_preamble_symbols : cfg_.lora.preamble_symbols) ==
                        Status::Ok;
            } else {
                ++debug_.radio_errors;
            }
            if (!ready) {
                window_valid_ = false;
                idle();
                continue;
            }
        }
        standby_held_ = false;
        now = clock_->nowUs();
        if (now < window_.target) { return; }
        window_valid_ = false;
        if (now >= window_.cutoff) {
            idle();
            continue;
        }
        beginWindow();
    }
}
void NetworkManager::arm(std::uint64_t now) noexcept {
    std::uint64_t when = locked_ ? epoch_start_ + ticks_per_sec_ * cfg_.frame_seconds : 0;
    const auto consider = [&when](std::uint64_t time) {
        if (time && (!when || time < when)) { when = time; }
    };
    if (window_valid_) { consider(awake_ ? window_.target : window_.wake); }
    consider(deadline_);
    if (isGateway() && stats_.peer_1pps_source_id != NO_NODE) {
        consider(gateway_->peer_timing.stamp + scaled(std::uint64_t{cfg_.peer_1pps_holdover_s} * 1'000'000U));
    }
    if (operation_ == Operation::ReplyPending || operation_ == Operation::FollowPending) { consider(action_after_); }
    if (cfg_.radio_poll_us && operation_ != Operation::Idle) {
        // Acquired beacons also provide timestamps for the RC clock rate.
        // Use the normal polling interval when a DIO interrupt is missed.
        consider(now + scaled(cfg_.radio_poll_us));
    }
    if (when) {
        (void)clock_->armAlarmAtUs(std::max(when, now + 1));
    } else {
        clock_->cancelAlarm();
    }
}

void NetworkManager::receive(Operation operation, std::uint64_t cutoff, std::uint32_t acquisition_us) noexcept {
    const auto now = clock_->nowUs();
    const auto remaining = cutoff ? (cutoff > now ? cutoff - now : 0) : UINT32_MAX;
    const auto timeout = std::min<std::uint64_t>(remaining, acquisition_us);
    if (!timeout || radio_->startReceiveAsync(static_cast<std::uint32_t>(timeout)) != Status::Ok) {
        ++debug_.radio_errors;
        idle();
        return;
    }
    awake_ = true;
    deadline_ = cutoff;
    operation_ = operation;
}

void NetworkManager::beginWindow() noexcept {
    deadline_ = window_.cutoff;
    const bool cap = window_.action == Action::CapCad || window_.action == Action::CapTx;
    if (window_.action == Action::CapTx || window_.action == Action::CfpTx) {
        if (!mayTransmit(clock_->nowUs())) {
            idle();
            return;
        }
        if (!cap || !cfg_.cap_tx_cad) {
            if (cap) { operation_ = Operation::CadTx; }
            transmit();
        } else if (radio_->startCad() == Status::Ok) {
            operation_ = Operation::CadTx;
        } else {
            ++debug_.radio_errors;
            idle();
        }
        return;
    }
    if (window_.action == Action::CfpRx) {
        const auto preamble_budget = mac::airtimeUs(cfg_.lora, 0);
        const auto acquisition = scaled(preamble_budget + 2U * (cfg_.guard_us + window_.rx_margin_us));
        receive(Operation::Receive, deadline_, static_cast<std::uint32_t>(acquisition));
        return;
    }
    if (stats_.sync_state == SyncState::HOLDOVER && !cap) {
        receive(Operation::Receive, deadline_);
        return;
    }
    const auto now = clock_->nowUs();
    if (deadline_ <= now ||
        radio_->startCadRx(static_cast<std::uint32_t>(deadline_ - now)) != Status::Ok) {
        ++debug_.radio_errors;
        idle();
    } else {
        operation_ = Operation::CadListen;
    }
}

NetworkManager::Peer NetworkManager::peer(std::uint16_t id) const noexcept {
    for (const auto &entry : peers_) { if (entry.id == id) { return entry; } }
    return {};
}
void NetworkManager::setPeer(Peer update) noexcept {
    for (auto &entry : peers_) {
        if (entry.id == update.id || entry.id == NO_NODE) {
            entry = update;
            return;
        }
    }
}
NetworkManager::Child *NetworkManager::child(std::uint16_t id, bool insert) noexcept {
    if (id == NO_NODE) { return nullptr; }
    Child *free = nullptr;
    for (auto &entry : children_) {
        if (entry.id == id) { return &entry; }
        if (entry.id == NO_NODE && !free) { free = &entry; }
    }
    return insert ? free : nullptr;
}
void NetworkManager::installChild(std::uint16_t id, std::uint8_t slot, std::uint32_t expires) noexcept {
    if (auto *entry = child(id, true)) {
        *entry = {id, expires, slot};
        if (slot < cfg_.slots) {
            schedule_.owner[slot] = id;
            schedule_.parent[slot] = cfg_.node_id;
        }
    }
}
void NetworkManager::refreshParent() noexcept {
    if (isGateway()) { return; }
    if (congested_ != NO_NODE && reached(frame_, congestion_until_)) { congested_ = NO_NODE; }
    const bool enrolling = cfg_.node_id == UNASSIGNED_NODE;
    auto best = neighbors_.selectParent(congested_, enrolling);
    if (best.id == NO_NODE && congested_ != NO_NODE) { best = neighbors_.selectParent(NO_NODE, enrolling); }
    if (stats_.preferred_parent != best.id) {
        if (stats_.preferred_parent != NO_NODE) { ++stats_.reroutes; }
        stats_.preferred_parent = best.id;
        own_slot_ = SLOT_CAP_UNSYNCED;
        joined_ = lease_pending_ = false;
        join_due_ = frame_;
        keepalive_due_ = frame_ + ParentCheckSeconds;
        trickle_.reset(clock_->nowMs());
    }
    stats_.rank = best.rank;
}

bool NetworkManager::route(Work &work) noexcept {
    auto &h = work.header;
    if (h.flags & FLAG_SOURCE_ROUTED) {
        if (work.route.current_hop_index >= work.route.hop_count) { return false; }
        h.next_hop_id = work.route.hops[work.route.current_hop_index];
        return true;
    }
    if (isGateway() && h.source_id == cfg_.node_id && h.dest_id != BROADCAST) {
        const auto route_result = gateway_->topology.buildRoute(h.dest_id, work.route.hops.data(), MAX_HOPS);
        if (!route_result) { return false; }
        h.flags |= FLAG_SOURCE_ROUTED;
        work.route.hop_count = route_result.value;
        work.route.current_hop_index = 0;
        h.next_hop_id = work.route.hops[0];
    } else if (!isGateway() && h.dest_id != BROADCAST && h.pkt_type != type(PacketType::LINK_PROBE)) {
        h.next_hop_id = stats_.preferred_parent;
    }
    return h.next_hop_id != NO_NODE || h.dest_id == BROADCAST;
}

bool NetworkManager::eligible(Work &work, bool cap) noexcept {
    if (!route(work)) { return false; }
    if (const auto *receiver = child(work.header.next_hop_id);
        receiver && receiver->slot == SLOT_CAP_UNSYNCED) {
        return false;
    }
    if (cap) {
        return work.header.next_hop_id == stats_.preferred_parent && joined_ &&
               stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY && isApplication(work.header.pkt_type);
    }
    if (work.header.flags & FLAG_SOURCE_ROUTED) { return frame_ % cfg_.parent_cad_modulo == 0; }
    return true;
}

bool NetworkManager::queue(Work &work, TxCategory category) noexcept {
    const Lock lock(*os_);
    if (lock && work.header.pkt_type == type(PacketType::JOIN_ACK)) {
        for (std::size_t i = 0; i < Scheduler::Capacity; ++i) {
            auto &entry = scheduler_[i];
            if (entry.occupied && entry.work.header.pkt_type == work.header.pkt_type &&
                entry.work.header.dest_id == work.header.dest_id) {
                entry.work = work;
                entry.deferred = false;
                entry.failures = entry.busy_count = 0;
                return true;
            }
        }
    }
    if (!lock || !scheduler_.push(work, category, frame_)) {
        ++stats_.queue_drops;
        return false;
    }
    return true;
}

bool NetworkManager::cacheDownlink(const Work &work) noexcept {
    if (work.header.pkt_type == type(PacketType::JOIN_ACK)) {
        for (auto &entry : downlinks_) {
            if (entry.occupied && entry.work.header.pkt_type == work.header.pkt_type &&
                entry.work.header.dest_id == work.header.dest_id) {
                entry = {work, clock_->nowMs() + LeafCacheMs, true};
                return true;
            }
        }
    }
    for (auto &entry : downlinks_) {
        if (!entry.occupied || clock_->nowMs() >= entry.expires_ms) {
            entry = {work, clock_->nowMs() + LeafCacheMs, true};
            return true;
        }
    }
    return false;
}

NetworkManager::Work NetworkManager::makeDio(bool manual) noexcept {
    Work work{};
    work.header = {cfg_.node_id, BROADCAST, BROADCAST, sequence_++,
                   static_cast<std::uint8_t>(manual ? FLAG_DISCOVERY_PULSE : 0), type(PacketType::DIO), 0};
    if (isGateway()) { work.header.flags |= FLAG_PHASE_HANDOFF; }
    auto *p = work.payload.data();
    writeLe16(p, stats_.rank);
    writeLe16(p + 2, stats_.preferred_parent);
    writeLe16(p + 5, dio_rx_.peer);
    p[7] = static_cast<std::uint8_t>(dio_rx_.power);
    writeLe16(p + 8, static_cast<std::uint16_t>(dio_rx_.rssi));
    p[10] = static_cast<std::uint8_t>(dio_rx_.snr);
    p[11] = stats_.discovery_seq_num;
    writeLe16(p + 12, stats_.discovery_interval_s);
    p[14] = own_slot_;
    p[15] = cfg_.cap_listen_modulo;
    work.len = DioSize;
    return work;
}

bool NetworkManager::select(bool cap) noexcept {
    selected_ = Scheduler::None;
    if (!cap && isGateway() && solicited_dio_ && stats_.sync_state == SyncState::SYNCED_PEER_1PPS) {
        auto dio = makeDio(false);
        sent_kind_ = SentKind::Dio;
        return prepare(dio, false, true, true);
    }
    const bool empty_discovery = stats_.empty_mesh_discovery_active;
    if (!cap && empty_discovery &&
        (reached(frame_, empty_discovery_due_) ||
         (empty_discovery_pair_pending_ && frame_ == empty_discovery_followup_))) {
        auto dio = makeDio(discovery_pending_ && discovery_manual_);
        sent_kind_ = SentKind::EmptyDiscovery;
        return prepare(dio, false, true, true);
    }
    if (!cap && frame_ % cfg_.parent_cad_modulo == 0 &&
        (discovery_pending_ || (!empty_discovery && stats_.discovery_interval_s && reached(frame_, discovery_due_)))) {
        auto dio = makeDio(discovery_pending_ && discovery_manual_);
        sent_kind_ = SentKind::Discovery;
        return prepare(dio, false, true, true);
    }
    const bool refresh = reached(frame_, join_due_) &&
                         (stats_.role_mode != NodeRoleMode::LEAF_CAP_ONLY ||
                          !leafDataEpoch(peer(stats_.preferred_parent).cap_modulo));
    if (cap && (stats_.preferred_parent == NO_NODE || !joined_ || refresh)) {
        Work request{};
        sent_kind_ = SentKind::CapControl;
        if (stats_.preferred_parent == NO_NODE) {
            request.header = {cfg_.node_id, BROADCAST, BROADCAST, sequence_++, 0, type(PacketType::DIS), 0};
        } else if (lease_pending_ && !reached(frame_, join_due_)) {
            if (stats_.role_mode != NodeRoleMode::LEAF_CAP_ONLY) { return false; }
            request.header = {cfg_.node_id, stats_.preferred_parent, stats_.preferred_parent, sequence_++,
                              FLAG_REQ_HBH_ACK, type(PacketType::LINK_PROBE), 0};
        } else {
            request.header = {cfg_.node_id, cfg_.gateway_id, stats_.preferred_parent, sequence_++,
                              FLAG_REQ_HBH_ACK, type(PacketType::JOIN_REQ), 0};
            writeLe16(request.payload.data(), stats_.preferred_parent);
            request.payload[2] = stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY;
            request.len = JoinRequestSize;
            if (automatic_id_) {
                std::memcpy(request.payload.data() + JoinRequestSize, cfg_.station_uid.data(), cfg_.station_uid.size());
                request.len = StationJoinSize;
            }
        }
        return prepare(request, true, false, request.header.pkt_type != type(PacketType::LINK_PROBE));
    }
    if (cap && probe_peer_ != NO_NODE) {
        const auto candidate = peer(probe_peer_);
        if (candidate.id != NO_NODE && frame_ % candidate.cap_modulo == 0) {
            Work request{};
            request.header = {cfg_.node_id, probe_peer_, probe_peer_, sequence_++,
                              FLAG_REQ_HBH_ACK, type(PacketType::LINK_PROBE), 0};
            sent_kind_ = SentKind::CapControl;
            return prepare(request, true, false);
        }
    }

    Work work{};
    if (!cap || leafDataEpoch(peer(stats_.preferred_parent).cap_modulo) ||
        missed_leaf_acks_ || frame_ == leaf_first_cap_epoch_) {
        const Lock lock(*os_);
        if (!lock) { return false; }
        selected_ = scheduler_.select(frame_, cfg_, [this, cap](Work &entry) { return eligible(entry, cap); });
        if (selected_ != Scheduler::None) { work = scheduler_[selected_].work; }
    }
    if (selected_ != Scheduler::None) {
        if (work.header.source_id == UNASSIGNED_NODE) { work.header.source_id = cfg_.node_id; }
        sent_kind_ = SentKind::Queue;
        if (isApplication(work.header.pkt_type)) { work.header.flags |= FLAG_REQ_HBH_ACK; }
        return prepare(work, cap, !cap, cap && missed_leaf_acks_ != 0);
    }
    if (!cap && !isGateway() && reached(frame_, keepalive_due_) && stats_.preferred_parent != NO_NODE) {
        work.header = {cfg_.node_id, stats_.preferred_parent, stats_.preferred_parent, sequence_++,
                       FLAG_REQ_HBH_ACK, type(PacketType::LINK_PROBE), 0};
        sent_kind_ = SentKind::CapControl;
        return prepare(work, false, true);
    }
    if (!cap && frame_ % cfg_.parent_cad_modulo == 0 && (solicited_dio_ || trickle_.due(clock_->nowMs()))) {
        work = makeDio(false);
        sent_kind_ = SentKind::Dio;
        return prepare(work, false, true, solicited_dio_);
    }
    if (cap && stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY && stats_.preferred_parent != NO_NODE) {
        work.header = {cfg_.node_id, stats_.preferred_parent, stats_.preferred_parent, sequence_++,
                       FLAG_REQ_HBH_ACK, type(PacketType::LINK_PROBE), 0};
        sent_kind_ = SentKind::CapControl;
        return prepare(work, true, false, missed_leaf_acks_ != 0);
    }
    return false;
}

bool NetworkManager::prepare(Work &work, bool cap_preamble, bool scheduled, bool max_power) noexcept {
    auto &h = work.header;
    auto power = max_power ? cfg_.max_dbm : neighbors_.txPower(h.next_hop_id);
    if (!max_power && h.dest_id == BROADCAST) { power = neighbors_.dioPower(); }
    if (!max_power && h.pkt_type == type(PacketType::LINK_PROBE)) { power = neighbors_.probePower(h.next_hop_id); }
    if (h.pkt_type == type(PacketType::DIO)) { work.payload[4] = static_cast<std::uint8_t>(power); }
    h.tx_slot = scheduled ? window_.slot : SLOT_CAP_UNSYNCED;
    h.flags &= static_cast<std::uint8_t>(~FLAG_SYNCED_1PPS);
    h.superframe_epoch = frame_;
    h.generation = generation_;
    if (h.source_id == cfg_.node_id && isApplication(h.pkt_type)) {
        handler_->onPrepareAppTx(cfg_.node_id, h.pkt_type, power, stats_.last_app_hbh, work.payload.data(), work.len);
    }
    if (scheduled && ppsFresh(clock_->nowUs())) {
        if (stats_.sync_state == SyncState::SYNCED_1PPS) { h.flags |= FLAG_SYNCED_1PPS; }
        if (gateway_phase_handoff_ && isApplication(h.pkt_type) && h.source_id == cfg_.node_id &&
            h.next_hop_id == cfg_.gateway_id && h.dest_id == cfg_.gateway_id &&
            work.len <= MAX_APP_PAYLOAD_LEN - PPS_PHASE_BYTES) {
            const auto phase = std::int64_t{phaseError(last_pps_, epoch_start_, ticks_per_sec_)} *
                               (mac::SECOND_US / PPS_PHASE_UNIT_US) / static_cast<std::int64_t>(ticks_per_sec_);
            writeLe16(work.payload.data() + work.len, static_cast<std::uint16_t>(phase));
            work.len += PPS_PHASE_BYTES;
            h.flags |= FLAG_PPS_PHASE;
        }
    }
    const auto encoded = encode(h, cfg_.node_id, work.route, work.payload.data(), work.len, tx_.data(), tx_.size());
    if (!encoded) { return false; }
    if (!awake_) {
        if (radio_->standby() != Status::Ok) { ++debug_.radio_errors; return false; }
        awake_ = true;
    }
    if (radio_->setPreambleSymbols(cap_preamble ? cfg_.cap_preamble_symbols : cfg_.lora.preamble_symbols) !=
            Status::Ok ||
        radio_->setTxPower(power) != Status::Ok ||
        radio_->prepareTransmit(tx_.data(), encoded.value) != Status::Ok) {
        ++debug_.radio_errors;
        return false;
    }
    tx_len_ = encoded.value;
    sent_power_ = power;
    stats_.tx_power_dbm = power;
    sent_ = work;
    return true;
}

std::uint64_t NetworkManager::exchangeUs(std::size_t bytes, bool cap, bool ack) const noexcept {
    auto phy = cfg_.lora;
    if (cap) { phy.preamble_symbols = cfg_.cap_preamble_symbols; }
    auto duration = static_cast<std::uint64_t>(mac::airtimeUs(phy, bytes));
    if (ack) {
        duration += mac::airtimeUs(cfg_.lora, mac::ACK_FRAME_BYTES) +
                    timing_.tx_rx_turnaround_us + timing_.tx_prep_us + 2U * timing_.max_spi_op_us;
    }
    return scaled(duration);
}

void NetworkManager::transmit() noexcept {
    const auto now = clock_->nowUs();
    const auto &h = sent_.header;
    const bool cap = operation_ == Operation::CadTx;
    if (((h.flags & FLAG_SYNCED_1PPS) || (isApplication(h.pkt_type) && (h.flags & FLAG_PPS_PHASE))) &&
        !ppsFresh(now)) {
        idle();
        return;
    }
    if ((cap && now > epoch_start_ + scaled(mac::capLatestTxUs(cfg_))) ||
        now >= deadline_ ||
        deadline_ - now < exchangeUs(tx_len_, cap, h.flags & FLAG_REQ_HBH_ACK)) {
        ++debug_.late_tx_drops;
        idle();
        return;
    }
    if (radio_->launchTransmit(static_cast<std::uint32_t>(deadline_ - now)) != Status::Ok) {
        ++debug_.tx_failures;
        idle();
        return;
    }
    if (h.pkt_type == type(PacketType::LINK_PROBE)) { ++stats_.probes; }
    operation_ = Operation::Tx;
    traceTx(now);
}

void NetworkManager::traceTx(std::uint64_t now) noexcept {
    const auto &h = sent_.header;
    ++(isApplication(h.pkt_type) ? debug_.tx_app : debug_.tx_control[h.pkt_type - 1]);
    handler_->onPacketTrace({now, true, false, bool(h.flags & FLAG_REQ_HBH_ACK), h.pkt_type, h.source_id,
                             h.dest_id, cfg_.node_id, h.msg_id, static_cast<std::uint8_t>(tx_len_),
                             0, 0, sent_power_, h.next_hop_id, h.flags, h.tx_slot, 0,
                             sent_kind_ == SentKind::Discovery || sent_kind_ == SentKind::EmptyDiscovery,
                             sent_kind_ == SentKind::LeafDownlink});
}

void NetworkManager::finish(AckStatus result, bool timed_out) noexcept {
    const auto &h = sent_.header;
    const bool success = result == AckStatus::STATUS_OK;
    if (sent_kind_ == SentKind::CapControl && h.tx_slot == SLOT_CAP_UNSYNCED &&
        (h.pkt_type == type(PacketType::JOIN_REQ) || h.pkt_type == type(PacketType::DIS))) {
        if (success && h.pkt_type == type(PacketType::JOIN_REQ)) {
            cap_failures_ = 0;
        } else {
            cap_failures_ = std::min<std::uint8_t>(2, static_cast<std::uint8_t>(cap_failures_ + 1));
            const auto delay = 1U + rng_->nextByte() % (1U << cap_failures_);
            cap_retry_epoch_ = frame_ + delay * peer(stats_.preferred_parent).cap_modulo;
        }
    }
    if (timed_out) {
        ++debug_.tx_failures;
        if (h.source_id == cfg_.node_id && isApplication(h.pkt_type) && (h.flags & FLAG_REQ_HBH_ACK)) {
            stats_.last_app_hbh = {HbhResult::Timeout, h.msg_id, h.next_hop_id};
        }
    }
    bool replace_parent = false;
    bool link_down = false;
    if (sent_kind_ == SentKind::Queue && selected_ != Scheduler::None) {
        const Lock lock(*os_);
        if (lock) {
            auto &queued = scheduler_[selected_];
            if (!timed_out && result != AckStatus::STATUS_BUSY) {
                scheduler_.erase(selected_);
                if (!success) { ++stats_.queue_drops; }
            } else {
                queued.deferred = true;
                const auto period = h.flags & FLAG_SOURCE_ROUTED ? cfg_.parent_cad_modulo :
                    (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY ? 30U : 1U);
                queued.retry_epoch = frame_ + (result == AckStatus::STATUS_BUSY ? period + 1U : 1U);
                if (result == AckStatus::STATUS_BUSY) {
                    queued.failures = 0;
                    if (++queued.busy_count >= 3U) {
                        queued.busy_count = 0;
                        replace_parent = true;
                    }
                } else if (++queued.failures > cfg_.max_retries) {
                    queued.failures = 0;
                    link_down = true;
                    if (h.flags & FLAG_SOURCE_ROUTED) {
                        scheduler_.erase(selected_);
                        ++stats_.queue_drops;
                    }
                }
            }
        }
        selected_ = Scheduler::None;
    } else if ((sent_kind_ == SentKind::Discovery || sent_kind_ == SentKind::EmptyDiscovery) && success) {
        if (sent_kind_ == SentKind::EmptyDiscovery && stats_.empty_mesh_discovery_active) {
            empty_discovery_pair_pending_ = reached(frame_, empty_discovery_due_) && cfg_.empty_mesh_double_pulse;
            if (reached(frame_, empty_discovery_due_)) {
                empty_discovery_due_ = frame_ + stats_.empty_mesh_discovery_interval_s;
                empty_discovery_followup_ = frame_ + cfg_.frame_seconds;
            }
        }
        stats_.last_discovery_pulse_ms = clock_->nowMs();
        discovery_pending_ = discovery_manual_ = false;
        discovery_due_ = frame_ + stats_.discovery_interval_s;
        solicited_dio_ = false;
        trickle_.sent(clock_->nowMs(), rng_->nextByte());
    } else if (sent_kind_ == SentKind::Dio && success) {
        solicited_dio_ = false;
        trickle_.sent(clock_->nowMs(), rng_->nextByte());
    } else if (sent_kind_ == SentKind::LeafDownlink) {
        if (success && follow_ < downlinks_.size()) { downlinks_[follow_].occupied = false; }
        follow_ = NoDownlink;
    } else if (sent_kind_ == SentKind::CapControl && h.pkt_type == type(PacketType::JOIN_REQ) && success) {
        lease_pending_ = true;
        join_due_ = frame_ + 2U * cfg_.parent_cad_modulo;
    } else if (sent_kind_ == SentKind::CapControl && h.pkt_type == type(PacketType::LINK_PROBE)) {
        if (h.next_hop_id == probe_peer_) {
            if (timed_out) { neighbors_.probeSent(probe_peer_, clock_->nowMs()); }
            probe_peer_ = NO_NODE;
            probe_due_ = frame_ + cfg_.cap_listen_modulo;
        }
        if (timed_out && h.next_hop_id == stats_.preferred_parent) {
            link_down = stats_.role_mode != NodeRoleMode::LEAF_CAP_ONLY;
        }
    }

    if (h.next_hop_id != NO_NODE && h.next_hop_id == stats_.preferred_parent) {
        if (success) {
            keepalive_due_ = frame_ + ParentCheckSeconds;
            acquire_due_ = frame_ + ReacquireSeconds;
        }
        if (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY && timed_out) {
            if (++missed_leaf_acks_ >= 2U) {
                acquire();
                return;
            }
        } else if (!timed_out) {
            missed_leaf_acks_ = 0;
        }
        if (replace_parent) {
            congested_ = h.next_hop_id;
            congestion_until_ = frame_ + 30U;
            refreshParent();
        } else if (link_down) {
            neighbors_.markDown(h.next_hop_id, clock_->nowMs());
            refreshParent();
        }
    }
}

void NetworkManager::irq(std::uint64_t stamp) noexcept {
    const auto event = radio_->readEvent();
    if (!event) {
        ++debug_.radio_errors;
        return;
    }
    switch (event.value) {
    case RadioEvent::None:
        break;
    case RadioEvent::CadClear:
        if (operation_ == Operation::CadTx) { transmit(); }
        else if (operation_ == Operation::CadListen) { idle(true); }
        break;
    case RadioEvent::CadDetected:
        if (operation_ == Operation::CadListen) { operation_ = Operation::Receive; }
        else if (operation_ == Operation::CadTx) { idle(); }
        break;
    case RadioEvent::TxDone:
        if (operation_ == Operation::Reply) {
            if (replying_to_app_) {
                neighbors_.rememberAppAck(reply_.header.next_hop_id, reply_.payload[2],
                                          reply_.header.msg_id, sent_power_, clock_->nowMs());
            }
            if (follow_ < downlinks_.size() && downlinks_[follow_].occupied) {
                auto work = downlinks_[follow_].work;
                sent_kind_ = SentKind::LeafDownlink;
                if (prepare(work, false, false)) {
                    action_after_ = stamp + scaled(mac::LEAF_DOWNLINK_TURNAROUND_US);
                    operation_ = Operation::FollowPending;
                    break;
                }
            }
            follow_ = NoDownlink;
            idle();
        } else if (operation_ == Operation::Tx) {
            if (sent_.header.flags & FLAG_REQ_HBH_ACK) {
                // Keep listening until the current exchange window ends.
                // A valid ACK can arrive late after gateway receive processing.
                receive(Operation::WaitAck, deadline_);
                if (operation_ != Operation::WaitAck) { finish(AckStatus::STATUS_DROPPED, true); }
            } else {
                finish(AckStatus::STATUS_OK);
                idle();
            }
        }
        break;
    case RadioEvent::RxDone: {
        const auto prior = operation_;
        if (prior != Operation::Acquire && prior != Operation::Receive && prior != Operation::CadListen &&
            prior != Operation::WaitAck && prior != Operation::FollowReceive) {
            break;
        }
        const auto result = radio_->readPacket(rx_.data(), rx_.size());
        if (result && result.value.len <= rx_.size()) { packet(result.value, stamp); }
        else { ++debug_.radio_errors; }
        if (operation_ == Operation::ReplyPending || operation_ == Operation::Reply || operation_ != prior) { break; }
        if (prior == Operation::WaitAck || prior == Operation::FollowReceive) { receive(prior, deadline_); }
        else if (prior == Operation::Acquire && !locked_) { receive(prior, 0); }
        else { idle(); }
        break;
    }
    case RadioEvent::Timeout:
    case RadioEvent::Error:
        if (event.value == RadioEvent::Timeout) { ++debug_.radio_timeouts; }
        else { ++debug_.radio_errors; }
        if (operation_ == Operation::Tx || operation_ == Operation::WaitAck) {
            finish(AckStatus::STATUS_DROPPED, true);
        }
        idle();
        break;
    }
}

void NetworkManager::packet(const RadioPacket &rx, std::uint64_t stamp) noexcept {
    const auto result = decode(rx_.data(), rx.len);
    if (!result) { ++debug_.malformed_rx; return; }
    const auto &v = result.value;
    const auto &h = v.header;
    if (v.previous_hop == cfg_.node_id || h.source_id == cfg_.node_id || !h.generation) { return; }
    if (h.source_id == UNASSIGNED_NODE) {
        if (isGateway() && locked_ && h.generation == generation_ && h.superframe_epoch == frame_ &&
            h.tx_slot == SLOT_CAP_UNSYNCED && v.previous_hop == UNASSIGNED_NODE &&
            h.dest_id == cfg_.node_id && h.next_hop_id == cfg_.node_id &&
            h.pkt_type == type(PacketType::JOIN_REQ) && v.len == StationJoinSize &&
            readLe16(v.payload) == cfg_.node_id && v.payload[2] <= 1U &&
            h.flags == FLAG_REQ_HBH_ACK && mayTransmit(clock_->nowUs())) {
            const auto assigned = reserveStation(v.payload + JoinRequestSize);
            stageReply(v, rx, assigned ? AckStatus::STATUS_OK : AckStatus::STATUS_BUSY, stamp, assigned);
        }
        return;
    }
    const bool app = isApplication(h.pkt_type);
    const bool ack = h.pkt_type == type(PacketType::HBH_ACK);
    const bool dio = h.pkt_type == type(PacketType::DIO);
    const auto scheduled_offset = h.tx_slot < cfg_.slots
        ? mac::slotOffsetUs(cfg_, h.tx_slot) + mac::CFP_TX_OFFSET_US + mac::airtimeUs(cfg_.lora, rx.len)
        : 0U;
    if (cfg_.node_id == UNASSIGNED_NODE && v.previous_hop != cfg_.gateway_id) { return; }
    if (generation_ != h.generation) {
        if (isGateway() || h.tx_slot >= cfg_.slots || h.generation == previous_generation_ ||
            (generation_ && (!dio || (v.previous_hop != stats_.preferred_parent &&
                                      (locked_ || (v.previous_hop != cfg_.gateway_id &&
                                                   !neighbors_.find(v.previous_hop))))))) { return; }
        if (!resetNetwork(h.generation, h.superframe_epoch)) { return; }
    }
    if (h.tx_slot < cfg_.slots && operation_ != Operation::WaitAck &&
        (!locked_ || v.previous_hop == stats_.preferred_parent)) {
        parent_pps_aligned_ = h.flags & FLAG_SYNCED_1PPS;
        observeTiming(h.superframe_epoch, stamp, scheduled_offset);
    }
    if (!app && !ack && h.tx_slot >= cfg_.slots && !locked_ && !dio) { return; }
    const bool addressed = h.next_hop_id == cfg_.node_id || h.next_hop_id == BROADCAST;
    auto &dedup = app ? seen_ : seen_control_;
    const bool join_request = h.pkt_type == type(PacketType::JOIN_REQ);
    const bool duplicate = addressed && !ack && !dio && !join_request && dedup.contains(h.source_id, h.msg_id);
    ++(app ? debug_.rx_app : debug_.rx_control[h.pkt_type - 1]);
    const bool rx_phase_valid = isGateway() && locked_ && scheduled_offset && !ack &&
                                h.superframe_epoch == frame_;
    const auto rx_phase = rx_phase_valid ? static_cast<std::int32_t>(
        (static_cast<std::int64_t>(stamp) - static_cast<std::int64_t>(epoch_start_ + scaled(scheduled_offset))) *
        mac::SECOND_US / static_cast<std::int64_t>(ticks_per_sec_)) : 0;
    handler_->onPacketTrace({stamp, false, duplicate, bool(h.flags & FLAG_REQ_HBH_ACK), h.pkt_type,
                             h.source_id, h.dest_id, v.previous_hop, h.msg_id,
                             static_cast<std::uint8_t>(rx.len), rx.rssi, rx.snr, 0,
                             h.next_hop_id, h.flags, h.tx_slot,
                             static_cast<std::uint8_t>(ack && v.len == ACK_PAYLOAD_SIZE ? v.payload[6] : 0),
                             dio && (h.flags & FLAG_DISCOVERY_PULSE),
                             app && operation_ == Operation::FollowReceive, rx_phase_valid, rx_phase});
    if (app && scheduled_offset) { observePeerTiming(v, stamp, scheduled_offset); }
    if (!addressed) { return; }
    neighbors_.observe(v.previous_hop, rx.rssi, rx.snr, clock_->nowMs());
    if (ack) {
        acceptAck(v, rx, stamp);
        return;
    }
    if (operation_ == Operation::WaitAck) { return; }
    if (dio) {
        acceptDio(v, rx, stamp);
        return;
    }
    if (!locked_) { return; }
    if (app && h.dest_id == cfg_.node_id && h.source_id == v.previous_hop) {
        const auto report = handler_->reportedAppHbh(h.pkt_type, v.payload, v.len);
        if (report.peer_id == cfg_.node_id && report.result >= HbhResult::Ok && report.result <= HbhResult::Busy) {
            neighbors_.feedbackOnAppAck(v.previous_hop, report, clock_->nowMs());
        }
    }
    const auto status = duplicate ? AckStatus::STATUS_OK : accept(v, rx);
    if (status == AckStatus::STATUS_BUSY && stats_.status_busy_count < UINT16_MAX)
        ++stats_.status_busy_count;
    if (status == AckStatus::STATUS_OK && !duplicate) {
        dedup.remember(h.source_id, h.msg_id);
        if (!app && scheduled_offset) { observePeerTiming(v, stamp, scheduled_offset); }
    }
    if (duplicate) { ++debug_.dedup_drops; }
    if ((h.flags & FLAG_REQ_HBH_ACK) && h.next_hop_id == cfg_.node_id && mayTransmit(clock_->nowUs())) {
        stageReply(v, rx, status, stamp);
    }
    if (!duplicate && status == AckStatus::STATUS_OK && app && h.dest_id == cfg_.node_id) {
        const RxPacketMeta meta{h.source_id, h.dest_id, h.msg_id, h.pkt_type, h.flags,
                                rx.rssi, rx.snr, stamp, v.previous_hop};
        handler_->onAppPacket(meta, v.payload, v.len);
    }
}

void NetworkManager::acceptDio(const FrameView &v, const RadioPacket &rx, std::uint64_t stamp) noexcept {
    const auto &h = v.header;
    const auto *p = v.payload;
    if (v.len != DioSize || h.source_id != v.previous_hop || h.dest_id != BROADCAST ||
        p[14] >= cfg_.slots || !p[15] || 30U % p[15] || p[14] != h.tx_slot) { return; }
    observePeerTiming(v, stamp, mac::slotOffsetUs(cfg_, h.tx_slot) + mac::CFP_TX_OFFSET_US +
                                mac::airtimeUs(cfg_.lora, LINK_HEADER_SIZE + v.len));
    if (locked_ && h.superframe_epoch - frame_ > cfg_.frame_seconds &&
        frame_ - h.superframe_epoch > cfg_.frame_seconds) { return; }
    setPeer({h.source_id, p[14], p[15]});
    dio_rx_ = {h.source_id, static_cast<std::int8_t>(p[4]), rx.snr, rx.rssi};
    const auto now = clock_->nowMs();
    const auto *known = neighbors_.find(h.source_id);
    const auto had_feedback = known && known->has_feedback;
    if (known && known->state != routing::LinkState::LINK_UP && h.source_id != stats_.preferred_parent) {
        probe_peer_ = h.source_id;
        probe_due_ = frame_;
    }
    neighbors_.onDio(h.source_id, readLe16(p), now, readLe16(p + 2));
    if (!had_feedback && readLe16(p + 5) == cfg_.node_id) {
        neighbors_.feedback(h.source_id, static_cast<std::int8_t>(p[7]),
                            static_cast<std::int16_t>(readLe16(p + 8)), static_cast<std::int8_t>(p[10]), now);
    }
    refreshParent();
    if (h.source_id != stats_.preferred_parent) { return; }
    if (h.source_id == cfg_.gateway_id) { gateway_phase_handoff_ = h.flags & FLAG_PHASE_HANDOFF; }
    acquire_due_ = frame_ + ReacquireSeconds;
    const auto distance = static_cast<std::uint8_t>(p[11] - stats_.discovery_seq_num);
    if (!discovery_seen_ || (distance && distance < 128U)) {
        const bool first = !discovery_seen_;
        discovery_seen_ = true;
        stats_.discovery_seq_num = p[11];
        stats_.discovery_interval_s = readLe16(p + 12);
        discovery_due_ = frame_ + stats_.discovery_interval_s;
        if (stats_.role_mode == NodeRoleMode::RELAY_CFP && (!first || (h.flags & FLAG_DISCOVERY_PULSE))) {
            discovery_pending_ = true;
            discovery_manual_ = (h.flags & FLAG_DISCOVERY_PULSE) != 0;
        }
    }
}

std::uint16_t NetworkManager::reserveStation(const std::uint8_t *uid) noexcept {
    StationUid station{};
    std::memcpy(station.data(), uid, station.size());
    if (station == StationUid{}) { return UNASSIGNED_NODE; }
    Gateway::Registration *free = nullptr;
    for (auto &entry : gateway_->registrations) {
        if (entry.node == NO_NODE) {
            if (!free) { free = &entry; }
        } else if (entry.uid == station) {
            // Re-enrollment may follow a station reboot with fresh message sequences.
            // Keep its address but discard the previous session's duplicate history.
            seen_.forget(entry.node);
            seen_control_.forget(entry.node);
            entry.expires = frame_ + LeaseSeconds;
            return entry.node;
        }
    }
    if (!free) { return UNASSIGNED_NODE; }

    std::uint16_t id = 1;
    for (;; ++id) {
        if (id != cfg_.node_id &&
            std::none_of(gateway_->registrations.begin(), gateway_->registrations.end(),
                         [id](const auto &entry) { return entry.node == id; })) { break; }
    }
    *free = {id, frame_ + LeaseSeconds, station};
    return id;
}

AckStatus NetworkManager::join(const FrameView &v) noexcept {
    const auto &h = v.header;
    const auto *p = v.payload;
    const bool identified = v.len == StationJoinSize;
    if ((v.len != JoinRequestSize && !identified) || p[2] > 1U || h.dest_id != cfg_.gateway_id ||
        stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY) { return AckStatus::STATUS_DROPPED; }
    const auto parent = readLe16(p);
    const bool leaf = p[2] != 0;
    if (v.previous_hop == h.source_id && parent != cfg_.node_id) { return AckStatus::STATUS_DROPPED; }
    if (!isGateway()) {
        if (stats_.preferred_parent == NO_NODE || v.previous_hop == stats_.preferred_parent) {
            return AckStatus::STATUS_DROPPED;
        }
        Work request{};
        request.header = h;
        request.len = v.len;
        std::memcpy(request.payload.data(), p, request.len);
        if (!queue(request, TxCategory::RequiredControl)) { return AckStatus::STATUS_BUSY; }
        if (parent == cfg_.node_id && leaf) {
            installChild(h.source_id, SLOT_CAP_UNSYNCED, frame_ + LeaseSeconds);
        }
        return AckStatus::STATUS_OK;
    }

    Gateway::Registration *registration = nullptr;
    for (auto &entry : gateway_->registrations) {
        if (entry.node == h.source_id) { registration = &entry; break; }
        if (!registration && entry.node == NO_NODE) { registration = &entry; }
    }
    if (identified ? (!registration || registration->node != h.source_id ||
                      std::memcmp(registration->uid.data(), p + JoinRequestSize, registration->uid.size()) != 0)
                   : (registration && registration->uid != StationUid{})) {
        return AckStatus::STATUS_DROPPED;
    }
    if (!registration || gateway_->topology.onDao(h.source_id, parent) != Status::Ok ||
        (!leaf && gateway_->allocator.assign(h.source_id, parent, frame_, cfg_.slots) != Status::Ok)) {
        return AckStatus::STATUS_BUSY;
    }
    registration->node = h.source_id;
    registration->expires = frame_ + LeaseSeconds;
    updateEmptyDiscovery();
    if (leaf) { gateway_->allocator.release(h.source_id); }
    const auto slot = leaf ? SLOT_CAP_UNSYNCED : gateway_->allocator.findSlot(h.source_id);
    Work response{};
    response.header = {cfg_.node_id, h.source_id, NO_NODE, sequence_++, FLAG_REQ_HBH_ACK,
                       type(PacketType::JOIN_ACK), 0};
    response.len = JoinAckSize;
    auto *out = response.payload.data();
    writeLe16(out, parent);
    out[2] = slot;
    writeLe32(out + 3, frame_ + LeaseSeconds);
    out[7] = stats_.discovery_seq_num;
    writeLe16(out + 8, stats_.discovery_interval_s);
    if (!route(response)) { return AckStatus::STATUS_BUSY; }
    if (parent == cfg_.node_id) { installChild(h.source_id, slot, frame_ + LeaseSeconds); }
    schedule_ = gateway_->allocator.schedule();
    if (parent == cfg_.node_id && leaf) {
        return cacheDownlink(response) ? AckStatus::STATUS_OK : AckStatus::STATUS_BUSY;
    }
    return queue(response, TxCategory::RequiredControl) ? AckStatus::STATUS_OK : AckStatus::STATUS_BUSY;
}

AckStatus NetworkManager::accept(const FrameView &v, const RadioPacket &) noexcept {
    const auto &h = v.header;
    const auto *p = v.payload;
    switch (static_cast<PacketType>(h.pkt_type)) {
    case PacketType::DIS:
        if (v.len || stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY) { return AckStatus::STATUS_DROPPED; }
        trickle_.onDis(clock_->nowMs());
        solicited_dio_ = true;
        return AckStatus::STATUS_OK;
    case PacketType::LINK_PROBE:
        return !v.len && h.dest_id == cfg_.node_id ? AckStatus::STATUS_OK : AckStatus::STATUS_DROPPED;
    case PacketType::JOIN_REQ:
        return join(v);
    case PacketType::JOIN_ACK:
        if (v.len != JoinAckSize || h.source_id != cfg_.gateway_id || !(h.flags & FLAG_SOURCE_ROUTED) ||
            (p[2] >= cfg_.slots && p[2] != SLOT_CAP_UNSYNCED) || reached(frame_, readLe32(p + 3))) {
            return AckStatus::STATUS_DROPPED;
        }
        if (h.dest_id == cfg_.node_id) {
            if (readLe16(p) != stats_.preferred_parent || v.previous_hop != stats_.preferred_parent ||
                (p[2] == SLOT_CAP_UNSYNCED) != (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY)) {
                return AckStatus::STATUS_DROPPED;
            }
            const bool new_lease = !joined_;
            own_slot_ = p[2];
            lease_expires_ = readLe32(p + 3);
            joined_ = true;
            lease_pending_ = false;
            if (new_lease && own_slot_ == SLOT_CAP_UNSYNCED) {
                const auto modulo = peer(stats_.preferred_parent).cap_modulo;
                leaf_first_cap_epoch_ = frame_;
                do { leaf_first_cap_epoch_ += cfg_.frame_seconds; } while (leaf_first_cap_epoch_ % modulo);
            }
            join_due_ = frame_ + (own_slot_ == SLOT_CAP_UNSYNCED ? LeafRefresh : RefreshSeconds);
            discovery_seen_ = true;
            stats_.discovery_seq_num = p[7];
            stats_.discovery_interval_s = readLe16(p + 8);
            if (new_lease) {
                discovery_due_ = frame_;
                trickle_.reset(clock_->nowMs());
            }
            return AckStatus::STATUS_OK;
        }
        break;
    case PacketType::ROUTE_ERROR:
        if (isGateway() && h.dest_id == cfg_.node_id && v.len == 2) {
            gateway_->topology.remove(readLe16(p));
            return AckStatus::STATUS_OK;
        }
        if (v.len != 2) { return AckStatus::STATUS_DROPPED; }
        break;
    default:
        if (!isApplication(h.pkt_type)) { return AckStatus::STATUS_DROPPED; }
        if (h.dest_id == cfg_.node_id) { return AckStatus::STATUS_OK; }
        break;
    }

    if (stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY || h.dest_id == BROADCAST ||
        (!(h.flags & FLAG_SOURCE_ROUTED) && (isGateway() || v.previous_hop == stats_.preferred_parent))) {
        return AckStatus::STATUS_DROPPED;
    }
    Work work{};
    work.header = h;
    work.route = v.route;
    if (isApplication(h.pkt_type)) { work.header.flags &= static_cast<std::uint8_t>(~FLAG_PPS_PHASE); }
    work.len = static_cast<std::uint8_t>(v.len);
    if (v.len) { std::memcpy(work.payload.data(), p, v.len); }
    if ((h.flags & FLAG_SOURCE_ROUTED) && ++work.route.current_hop_index >= work.route.hop_count) {
        return AckStatus::STATUS_DROPPED;
    }
    if (!route(work)) { return AckStatus::STATUS_BUSY; }
    if (h.pkt_type == type(PacketType::JOIN_ACK) && cfg_.node_id == readLe16(p)) {
        installChild(h.dest_id, p[2], readLe32(p + 3));
    }
    const auto *receiver = child(work.header.next_hop_id);
    if (receiver && receiver->slot == SLOT_CAP_UNSYNCED) {
        return cacheDownlink(work) ? AckStatus::STATUS_OK : AckStatus::STATUS_BUSY;
    }
    const auto category = h.pkt_type == type(PacketType::JOIN_ACK) ? TxCategory::RequiredControl : TxCategory::RelayData;
    return queue(work, category) ? AckStatus::STATUS_OK : AckStatus::STATUS_BUSY;
}

void NetworkManager::stageReply(const FrameView &v, const RadioPacket &rx, AckStatus status,
                                std::uint64_t stamp, std::uint16_t assigned) noexcept {
    const auto now = clock_->nowUs();
    if (!deadline_ || now >= deadline_ || now < epoch_start_) { return; }
    const auto grid_ms = ((now - epoch_start_) * 1000U + ticks_per_sec_ - 1U) / ticks_per_sec_;
    const auto offset_ms = static_cast<std::uint16_t>(grid_ms + 4U);
    const auto send_at = epoch_start_ + scaled(static_cast<std::uint64_t>(offset_ms) * 1000U);
    const bool assigning = assigned != UNASSIGNED_NODE;
    const auto payload_size = assigning ? AssignmentAckSize : ACK_PAYLOAD_SIZE;
    const auto ack_airtime = exchangeUs(LINK_HEADER_SIZE + payload_size, false, false);
    if (send_at >= deadline_ || deadline_ - send_at < ack_airtime) {
        ++debug_.late_tx_drops;
        return;
    }

    follow_ = NoDownlink;
    const auto *receiver = child(v.previous_hop);
    if (status == AckStatus::STATUS_OK && receiver && receiver->slot == SLOT_CAP_UNSYNCED &&
        v.header.tx_slot == SLOT_CAP_UNSYNCED && stamp < epoch_start_ + scaled(cfg_.cap_us)) {
        for (std::size_t i = 0; i < downlinks_.size(); ++i) {
            const auto &entry = downlinks_[i];
            if (!entry.occupied || entry.work.header.next_hop_id != v.previous_hop ||
                clock_->nowMs() >= entry.expires_ms) { continue; }
            const auto &work = entry.work;
            const auto bytes = LINK_HEADER_SIZE + (work.header.flags & FLAG_SOURCE_ROUTED
                ? 2U + 2U * work.route.hop_count : 0U) + work.len;
            if (deadline_ - send_at >= ack_airtime + scaled(mac::LEAF_DOWNLINK_TURNAROUND_US) +
                                      exchangeUs(bytes, false, true)) {
                follow_ = i;
                break;
            }
        }
    }

    auto flags = static_cast<std::uint8_t>(FLAG_IS_ACK |
        (follow_ < downlinks_.size() ? static_cast<unsigned>(FLAG_MORE_DATA) : 0U));
    if (isGateway() && isApplication(v.header.pkt_type) && (v.header.flags & FLAG_PPS_PHASE) &&
        stats_.peer_1pps_source_id == v.previous_hop && gateway_->peer_timing.pending &&
        (gateway_->peer_timing.phase < -static_cast<std::int64_t>(PhaseNoiseUs) ||
         gateway_->peer_timing.phase > PhaseNoiseUs)) {
        flags |= FLAG_PHASE_HANDOFF;
    }
    if (stats_.sync_state == SyncState::SYNCED_1PPS) { flags |= FLAG_SYNCED_1PPS; }
    reply_ = {};
    replying_to_app_ = isApplication(v.header.pkt_type) && v.header.source_id == v.previous_hop;
    reply_.header = {cfg_.node_id, v.previous_hop, v.previous_hop, sequence_++, flags, type(PacketType::HBH_ACK), 0};
    reply_.header.superframe_epoch = frame_;
    reply_.header.generation = generation_;
    reply_.len = static_cast<std::uint8_t>(payload_size);
    auto *p = reply_.payload.data();
    writeLe16(p, v.header.source_id);
    p[2] = v.header.msg_id;
    writeLe16(p + 3, static_cast<std::uint16_t>(rx.rssi));
    p[5] = static_cast<std::uint8_t>(rx.snr);
    p[6] = static_cast<std::uint8_t>(status);
    writeLe32(p + 7, frame_);
    writeLe16(p + 11, offset_ms);
    if (assigning) {
        writeLe16(p + ACK_PAYLOAD_SIZE, assigned);
        std::memcpy(p + ACK_PAYLOAD_SIZE + 2, v.payload + JoinRequestSize, StationUid{}.size());
    }
    const auto encoded = encode(reply_.header, cfg_.node_id, reply_.route, p, reply_.len, tx_.data(), tx_.size());
    const auto power = neighbors_.txPower(v.previous_hop);
    if (!encoded || radio_->setPreambleSymbols(cfg_.lora.preamble_symbols) != Status::Ok ||
        radio_->setTxPower(power) != Status::Ok ||
        radio_->prepareTransmit(tx_.data(), encoded.value) != Status::Ok) {
        follow_ = NoDownlink;
        ++debug_.radio_errors;
        return;
    }
    sent_power_ = power;
    tx_len_ = encoded.value;
    action_after_ = send_at;
    operation_ = Operation::ReplyPending;
}

void NetworkManager::acceptAck(const FrameView &v, const RadioPacket &rx, std::uint64_t stamp) noexcept {
    const auto &h = v.header;
    const auto &original = sent_.header;
    const auto *p = v.payload;
    const bool enrolling = cfg_.node_id == UNASSIGNED_NODE;
    if (operation_ != Operation::WaitAck || h.dest_id != cfg_.node_id || h.source_id != original.next_hop_id ||
        v.previous_hop != h.source_id || !(h.flags & FLAG_IS_ACK) ||
        v.len != (enrolling ? AssignmentAckSize : ACK_PAYLOAD_SIZE) ||
        readLe16(p) != original.source_id || p[2] != original.msg_id ||
        p[6] > static_cast<std::uint8_t>(AckStatus::STATUS_BUSY)) {
        return;
    }
    const auto epoch = readLe32(p + 7);
    const auto offset_ms = readLe16(p + 11);
    if (epoch != frame_ || epoch != h.superframe_epoch || offset_ms >= cfg_.frame_seconds * 1000U) { return; }
    if (enrolling) {
        const auto assigned = readLe16(p + ACK_PAYLOAD_SIZE);
        if (p[6] != static_cast<std::uint8_t>(AckStatus::STATUS_OK) ||
            !assigned || assigned == NO_NODE || assigned == cfg_.gateway_id ||
            std::memcmp(p + ACK_PAYLOAD_SIZE + 2, cfg_.station_uid.data(), cfg_.station_uid.size()) != 0) { return; }
        cfg_.node_id = assigned;
        neighbors_.setLocalId(assigned);
        lease_expires_ = frame_ + LeaseSeconds;
        join_due_ = cap_retry_epoch_ = frame_;
        cap_failures_ = 0;
        idle();
        return;
    }
    if (h.source_id == stats_.preferred_parent &&
        stats_.sync_state != SyncState::HOLDOVER) {
        parent_pps_aligned_ = h.flags & FLAG_SYNCED_1PPS;
        observeTiming(epoch, stamp, offset_ms * 1000U + mac::airtimeUs(cfg_.lora, mac::ACK_FRAME_BYTES));
    }
    const auto peer_rssi = static_cast<std::int16_t>(readLe16(p + 3));
    neighbors_.feedback(v.previous_hop, sent_power_, peer_rssi,
                        static_cast<std::int8_t>(p[5]), clock_->nowMs());
    const auto result = static_cast<AckStatus>(p[6]);
    if (original.source_id == cfg_.node_id && isApplication(original.pkt_type)) {
        const auto outcome = result == AckStatus::STATUS_OK ? HbhResult::Ok :
                             result == AckStatus::STATUS_BUSY ? HbhResult::Busy : HbhResult::Dropped;
        stats_.last_app_hbh = {outcome, original.msg_id, v.previous_hop, peer_rssi, rx.rssi, h.msg_id, rx.snr};
    }
    if (result == AckStatus::STATUS_BUSY && stats_.status_busy_count < UINT16_MAX)
        ++stats_.status_busy_count;
    const bool follow = stats_.role_mode == NodeRoleMode::LEAF_CAP_ONLY && (h.flags & FLAG_MORE_DATA) &&
                        result == AckStatus::STATUS_OK;
    finish(result);
    refreshParent();
    if ((h.flags & FLAG_PHASE_HANDOFF) && h.source_id == cfg_.gateway_id &&
        isApplication(original.pkt_type) && (original.flags & FLAG_PPS_PHASE)) {
        acquire();
        // The gateway applies the step at its next frame. Ignore its old
        // frame for acquisition and skip rate sampling across that step.
        reference_epoch_ = epoch;
        reference_stamp_ = UINT64_MAX;
        have_reference_ = true;
    } else if (follow) {
        receive(Operation::FollowReceive, window_.cutoff);
    } else {
        idle();
    }
}
} // namespace lora_ulp
