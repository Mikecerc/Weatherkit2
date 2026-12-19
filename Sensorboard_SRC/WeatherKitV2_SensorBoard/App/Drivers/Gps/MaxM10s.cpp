#include "Drivers/Gps/MaxM10s.hpp"
#include <array>

namespace wk {
namespace {

constexpr std::uint8_t kSync1 = 0xb5;
constexpr std::uint8_t kSync2 = 0x62;
constexpr std::uint8_t kCfgClass = 0x06;
constexpr std::uint8_t kValsetId = 0x8a;
constexpr std::uint32_t kUartTxTimeoutMs = 250;
constexpr std::uint32_t kUartErrors = USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE;
constexpr std::uint32_t kClearUartErrors = USART_ICR_PECF | USART_ICR_FECF |
    USART_ICR_NECF | USART_ICR_ORECF;
constexpr std::uint32_t kWeekMs = 604800000;

struct ConfigValue {
    std::uint32_t key;
    std::uint32_t value;
    std::uint8_t width;
};

// RAM layer only. Keys and wire layouts are from UBX-21035062.
constexpr ConfigValue kConfig[] = {
    {0x10730001, 1, 1},        // CFG-UART1INPROT-UBX
    {0x10730002, 0, 1},        // CFG-UART1INPROT-NMEA
    {0x10740001, 1, 1},        // CFG-UART1OUTPROT-UBX
    {0x10740002, 0, 1},        // CFG-UART1OUTPROT-NMEA
    {0x30210001, 1000, 2},     // CFG-RATE-MEAS (ms)
    {0x30210002, 1, 2},        // CFG-RATE-NAV (one solution per measurement)
    {0x20210003, 1, 1},        // CFG-RATE-TIMEREF (GPS)
    {0x301100b3, 100, 2},      // CFG-NAVSPG-OUTFIL-PACC (position accuracy mask, m)
    {0x20910007, 1, 1},        // CFG-MSGOUT-UBX_NAV_PVT_UART1
    {0x2091017e, 1, 1},        // CFG-MSGOUT-UBX_TIM_TP_UART1
    {0x20050023, 0, 1},        // CFG-TP-PULSE_DEF (period)
    {0x20050030, 1, 1},        // CFG-TP-PULSE_LENGTH_DEF (length in us)
    {0x40050002, 1000000, 4},  // CFG-TP-PERIOD_TP1
    {0x40050003, 1000000, 4},  // CFG-TP-PERIOD_LOCK_TP1
    {0x40050004, 0, 4},        // CFG-TP-LEN_TP1: no pulse before time lock
    {0x40050005, 100000, 4},   // CFG-TP-LEN_LOCK_TP1
    {0x10050007, 1, 1},        // CFG-TP-TP1_ENA
    {0x10050008, 1, 1},        // CFG-TP-SYNC_GNSS_TP1
    {0x10050009, 1, 1},        // CFG-TP-USE_LOCKED_TP1 (required for alignment on SPG 5.00)
    {0x1005000a, 1, 1},        // CFG-TP-ALIGN_TO_TOW_TP1
    {0x1005000b, 1, 1},        // CFG-TP-POL_TP1 (rising)
    {0x2005000c, 1, 1},        // CFG-TP-TIMEGRID_TP1 (GPS)
};

constexpr std::uint16_t configPayloadSize() noexcept {
    std::uint16_t size = 4;
    for (const auto& item : kConfig) { size += 4U + item.width; }
    return size;
}

constexpr void appendLe(std::uint8_t*& out, std::uint32_t value, unsigned width) noexcept {
    for (unsigned i = 0; i < width; ++i) {
        *out++ = static_cast<std::uint8_t>(value);
        value >>= 8;
    }
}

std::uint16_t u16(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(p[0] | (std::uint16_t{p[1]} << 8));
}

std::uint32_t u32(const std::uint8_t* p) noexcept {
    return p[0] | (std::uint32_t{p[1]} << 8) | (std::uint32_t{p[2]} << 16) |
        (std::uint32_t{p[3]} << 24);
}

std::int32_t i32(const std::uint8_t* p) noexcept {
    const auto value = u32(p);
    if ((value & 0x80000000U) == 0U) { return static_cast<std::int32_t>(value); }
    return -1 - static_cast<std::int32_t>(~value);
}

constexpr void checksumByte(std::uint8_t byte, std::uint8_t& a, std::uint8_t& b) noexcept {
    a = static_cast<std::uint8_t>(a + byte);
    b = static_cast<std::uint8_t>(b + a);
}

// The VALSET bytes and checksum are fixed, so generate them at compile time.
constexpr auto configPacket() noexcept {
    constexpr auto size = configPayloadSize();
    std::array<std::uint8_t, size + 8> packet{
        kSync1, kSync2, kCfgClass, kValsetId,
        static_cast<std::uint8_t>(size), static_cast<std::uint8_t>(size >> 8),
        0, 1, 0, 0 // VALSET version 0, RAM layer
    };
    auto* next = packet.data() + 10;
    for (const auto& item : kConfig) {
        appendLe(next, item.key, 4);
        appendLe(next, item.value, item.width);
    }
    for (const auto* p = packet.data() + 2; p < next; ++p) { checksumByte(*p, next[0], next[1]); }
    return packet;
}
constexpr auto kConfigPacket = configPacket();

TickType_t elapsed(TickType_t now, TickType_t then) noexcept {
    return static_cast<TickType_t>(now - then);
}

} // namespace

MaxM10s::MaxM10s(UART_HandleTypeDef& uart, GpioPin reset, ReadMicros readMicros) noexcept :
    uart_{uart}, reset_{reset}, readMicros_{readMicros} {}

Status MaxM10s::init() noexcept {
    configured_ = haveNav_ = haveTimedPps_ = haveSat_ = haveSatPoll_ = false;
    navFrames_ = 0;
    satStats_ = {};
    configAck_ = Status::NotReady;
    predictions_[0] = {};
    predictions_[1] = {};
    resync();

    // Release the board's startup reset without resetting the receiver on retries.
    reset_.write(true);
    vTaskDelay(ticksForMs(100));
    taskENTER_CRITICAL();
    rxTail_ = rxHead_;
    rxLoss_ = false;
    uart_.Instance->RQR = USART_RQR_RXFRQ;
    uart_.Instance->ICR = kClearUartErrors;
    __HAL_UART_ENABLE_IT(&uart_, UART_IT_ERR);
    __HAL_UART_ENABLE_IT(&uart_, UART_IT_RXNE);
    taskEXIT_CRITICAL();

    const auto tx = HAL_UART_Transmit(&uart_, kConfigPacket.data(), kConfigPacket.size(), kUartTxTimeoutMs);
    if (tx != HAL_OK) { return tx == HAL_TIMEOUT ? Status::Timeout : Status::IoError; }

    const auto start = xTaskGetTickCount();
    do {
        drain();
        if (configAck_ != Status::NotReady) {
            configured_ = configAck_ == Status::Ok;
            return configAck_;
        }
        vTaskDelay(ticksForMs(20));
    } while (elapsed(xTaskGetTickCount(), start) < ticksForMs(1200));
    return Status::Timeout;
}

Status MaxM10s::poll() noexcept {
    if (!configured_) { return Status::NotReady; }
    const auto now = xTaskGetTickCount();
    if (!haveSatPoll_ || elapsed(now, lastSatPoll_) >= ticksForMs(2000U)) {
        static constexpr std::uint8_t req[]{kSync1, kSync2, 0x01, 0x35, 0x00, 0x00, 0x36, 0xa3};
        (void)HAL_UART_Transmit(&uart_, req, sizeof(req), 25U);
        lastSatPoll_ = now;
        haveSatPoll_ = true;
    }
    drain();
    return Status::Ok;
}

void MaxM10s::drain() noexcept {
    for (std::size_t i = 0; i < sizeof(rxBytes_); ++i) {
        taskENTER_CRITICAL();
        if (rxLoss_) {
            rxTail_ = rxHead_;
            rxLoss_ = false;
            taskEXIT_CRITICAL();
            resync();
            haveTimedPps_ = false;
            predictions_[0] = {};
            predictions_[1] = {};
            return;
        }
        const auto tail = rxTail_;
        if (tail == rxHead_) {
            taskEXIT_CRITICAL();
            return;
        }
        const auto byte = rxBytes_[tail];
        const auto sequence = rxSequence_[tail];
        rxTail_ = static_cast<std::uint8_t>(tail + 1U);
        taskEXIT_CRITICAL();
        consume(byte, sequence);
    }
}

void MaxM10s::onUartIsr() noexcept {
    auto* const uart = uart_.Instance;
    const auto flags = uart->ISR;
    if ((flags & kUartErrors) != 0U) {
        uart->ICR = kClearUartErrors;
        uart->RQR = USART_RQR_RXFRQ;
        rxLoss_ = true;
    } else if ((flags & USART_ISR_RXNE_RXFNE) != 0U) {
        const auto byte = static_cast<std::uint8_t>(uart->RDR);
        const auto head = rxHead_;
        const auto next = static_cast<std::uint8_t>(head + 1U);
        if (next == rxTail_) {
            rxLoss_ = true;
        } else {
            rxBytes_[head] = byte;
            rxSequence_[head] = ppsSequence_;
            rxHead_ = next;
        }
    }
}

void MaxM10s::resync(std::uint8_t byte) noexcept {
    state_ = byte == kSync1 ? RxState::Sync2 : RxState::Sync1;
    frameSequence_ = 0;
    offset_ = 0;
    checkA_ = checkB_ = 0;
    satFrame_ = false;
    satCurCno_ = 0;
    satWorking_ = {};
}

void MaxM10s::consume(std::uint8_t byte, std::uint32_t cleanSequence) noexcept {
    if (frameSequence_ != cleanSequence) { frameSequence_ = 0; }
    switch (state_) {
    case RxState::Sync1:
        if (byte == kSync1) {
            resync(byte);
            frameSequence_ = cleanSequence;
        }
        break;
    case RxState::Sync2:
        if (byte == kSync2) {
            state_ = RxState::Header;
        } else {
            resync(byte);
            frameSequence_ = cleanSequence;
        }
        break;
    case RxState::Header:
        header_[offset_++] = byte;
        checksumByte(byte, checkA_, checkB_);
        if (offset_ == sizeof(header_)) {
            length_ = u16(header_ + 2);
            offset_ = 0;
            satFrame_ = header_[0] == 0x01U && header_[1] == 0x35U;
            if (satFrame_) {
                if (length_ < 8U || length_ > 8U + 255U * 12U) {
                    resync(byte);
                } else {
                    satWorking_ = {};
                    satCurCno_ = 0;
                    state_ = RxState::Payload;
                }
            } else if (length_ > sizeof(payload_)) {
                resync(byte);
            } else {
                state_ = length_ == 0U ? RxState::CheckA : RxState::Payload;
            }
        }
        break;
    case RxState::Payload:
        if (satFrame_) {
            if (offset_ < 8U) {
                payload_[offset_] = byte;
            } else {
                const auto svByte = static_cast<std::uint16_t>((offset_ - 8U) % 12U);
                if (svByte == 2U) {
                    satCurCno_ = byte;
                } else if (svByte == 8U) {
                    if (satCurCno_ > satWorking_.strongestCno) {
                        satWorking_.strongestCno = satCurCno_;
                    }
                    if ((byte & 0x07U) >= 4U) {
                        ++satWorking_.tracked;
                    }
                }
            }
        } else {
            payload_[offset_] = byte;
        }
        ++offset_;
        checksumByte(byte, checkA_, checkB_);
        if (offset_ == length_) { state_ = RxState::CheckA; }
        break;
    case RxState::CheckA:
        if (byte == checkA_) { state_ = RxState::CheckB; }
        else { resync(byte); }
        break;
    case RxState::CheckB:
        if (byte == checkB_) {
            handleFrame(frameSequence_ == cleanSequence ? cleanSequence : 0U);
            resync();
        } else if (checkA_ == kSync1 && byte == kSync2) {
            resync();
            state_ = RxState::Header;
        } else {
            resync(byte);
        }
        break;
    }
}

void MaxM10s::handleFrame(std::uint32_t cleanSequence) noexcept {
    if (header_[0] == 0x05 && length_ == 2 && payload_[0] == kCfgClass && payload_[1] == kValsetId) {
        if (header_[1] == 0x01) { configAck_ = Status::Ok; }
        if (header_[1] == 0x00) { configAck_ = Status::ProtocolError; }
    } else if (header_[0] == 0x01 && header_[1] == 0x07 && length_ == 92) {
        if (configured_) { handlePvt(cleanSequence); }
    } else if (header_[0] == 0x01 && header_[1] == 0x35 && length_ >= 8) {
        if (configured_) { handleSat(); }
    } else if (header_[0] == 0x0d && header_[1] == 0x01 && length_ == 16) {
        if (configured_) { handleTimTp(cleanSequence); }
    }
}

void MaxM10s::handlePvt(std::uint32_t cleanSequence) noexcept {
    const auto valid = payload_[11];
    nav_.utc = {u16(payload_ + 4), payload_[6], payload_[7], payload_[8], payload_[9], payload_[10],
                i32(payload_ + 16), u32(payload_ + 12), (valid & 1U) != 0U,
                (valid & 2U) != 0U, (valid & 4U) != 0U};
    nav_.iTowMs = u32(payload_);
    nav_.fixType = payload_[20];
    nav_.numSv = payload_[23];
    nav_.longitudeE7 = i32(payload_ + 24);
    nav_.latitudeE7 = i32(payload_ + 28);
    nav_.heightMslMm = i32(payload_ + 36);
    nav_.horizontalAccuracyMm = u32(payload_ + 40);
    nav_.verticalAccuracyMm = u32(payload_ + 44);
    nav_.positionDopCenti = u16(payload_ + 76);
    nav_.validityFlags = (payload_[21] & 1U) | ((payload_[78] & 1U) << 1U);
    nav_.positionValid = nav_.validityFlags == 1U &&
        nav_.fixType >= 2 && nav_.fixType <= 4;
    nav_.receivedAt = xTaskGetTickCount();
    haveNav_ = true;
    ++navFrames_;

    const auto edge = latestPps();
    if (!edge || cleanSequence != edge.value.sequence) { return; }
    const auto& prediction = predictions_[edge.value.sequence & 1U];
    const auto interval = elapsed(edge.value.tick, prediction.precedingEdge.tick);
    haveTimedPps_ = nav_.utc.valid() && prediction.valid &&
        edge.value.sequence == prediction.precedingEdge.sequence + 1U &&
        nav_.iTowMs == prediction.towMs &&
        elapsed(nav_.receivedAt, edge.value.tick) <= ticksForMs(800) &&
        interval >= ticksForMs(900) && interval <= ticksForMs(1100);
    if (haveTimedPps_) {
        timedPps_ = {edge.value, nav_.utc, nav_.iTowMs, prediction.week};
    }
}

void MaxM10s::handleTimTp(std::uint32_t cleanSequence) noexcept {
    const auto edge = latestPps();
    if (!edge || cleanSequence != edge.value.sequence ||
        elapsed(xTaskGetTickCount(), edge.value.tick) > ticksForMs(800)) { return; }

    // TIM-TP predicts the next edge (MAX-M10S integration manual, Fig. 17).
    // The IRQ must have received the whole frame in this edge's interval.
    // NAV-PVT for the target edge must subsequently confirm the same GPS TOW.
    auto& prediction = predictions_[(edge.value.sequence + 1U) & 1U];
    const auto towMs = u32(payload_);
    const auto flags = payload_[14];
    constexpr std::uint8_t kUtcAvailable = 0x02;
    constexpr std::uint8_t kTimeBaseUtcOrPulseInvalid = 0x31;
    const bool lockedGpsWithUtc = (flags & kUtcAvailable) != 0U &&
        (flags & kTimeBaseUtcOrPulseInvalid) == 0U && (payload_[15] & 0x0fU) == 0U;
    prediction = {edge.value, towMs, u16(payload_ + 12),
                  lockedGpsWithUtc && towMs < kWeekMs && (towMs % 1000U) == 0U};
}

void MaxM10s::handleSat() noexcept {
    if (payload_[4] != 1U || length_ != 8U + 12U * std::uint16_t{payload_[5]}) {
        return;
    }
    satStats_.reported = payload_[5];
    satStats_.tracked = satWorking_.tracked;
    satStats_.strongestCno = satWorking_.strongestCno;
    ++satStats_.frames;
    satStats_.receivedAt = xTaskGetTickCount();
    haveSat_ = true;
}

Result<MaxM10s::NavPvt> MaxM10s::latestNav() const noexcept {
    if (!configured_) { return {Status::NotReady}; }
    if (!haveNav_ || elapsed(xTaskGetTickCount(), nav_.receivedAt) > ticksForMs(1500)) {
        return {Status::NoData};
    }
    return {Status::Ok, nav_};
}

Result<MaxM10s::PpsCapture> MaxM10s::latestPps() const noexcept {
    taskENTER_CRITICAL();
    const PpsCapture edge{ppsSequence_, ppsTick_, ppsMicros_, readMicros_ != nullptr};
    taskEXIT_CRITICAL();
    if (edge.sequence == 0U || elapsed(xTaskGetTickCount(), edge.tick) > ticksForMs(1500)) {
        return {Status::NoData};
    }
    return {Status::Ok, edge};
}

Result<MaxM10s::SatStats> MaxM10s::latestSatStats() const noexcept {
    if (!configured_) { return {Status::NotReady}; }
    if (!haveSat_ || elapsed(xTaskGetTickCount(), satStats_.receivedAt) > ticksForMs(5000U)) {
        return {Status::NoData};
    }
    return {Status::Ok, satStats_};
}

Result<MaxM10s::TimedPps> MaxM10s::latestTimedPps() const noexcept {
    if (!configured_) { return {Status::NotReady}; }
    const auto edge = latestPps();
    if (!edge || !haveTimedPps_ || timedPps_.edge.sequence != edge.value.sequence) {
        return {Status::NoData};
    }
    return {Status::Ok, timedPps_};
}

void MaxM10s::setNotifyTask(TaskHandle_t task) noexcept {
    taskENTER_CRITICAL();
    notifyTask_ = task;
    taskEXIT_CRITICAL();
}

void MaxM10s::onPpsIsr() noexcept {
    if (readMicros_ != nullptr) { ppsMicros_ = readMicros_(); }
    ppsTick_ = xTaskGetTickCountFromISR();
    ++ppsSequence_;
    notifyFromIsr(notifyTask_);
}

} // namespace wk
