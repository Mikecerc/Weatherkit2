#include "Drivers/LoRa/WioSx1262.hpp"
#include <cstring>

namespace wk {
namespace {

constexpr std::uint8_t setStandby = 0x80;
constexpr std::uint8_t setRx = 0x82;
constexpr std::uint8_t setTx = 0x83;
constexpr std::uint8_t getStatus = 0xC0;
constexpr std::uint16_t txDone = 0x0001;
constexpr std::uint16_t rxDone = 0x0002;
constexpr std::uint16_t headerError = 0x0020;
constexpr std::uint16_t crcError = 0x0040;
constexpr std::uint16_t cadDone = 0x0080;
constexpr std::uint16_t cadDetected = 0x0100;
constexpr std::uint16_t timedOut = 0x0200;
constexpr std::uint16_t allIrqs = 0x03FF;
// Latch CAD_DETECTED, but raise DIO1 only when CAD finishes.
constexpr std::uint16_t dio1Irqs = txDone | rxDone | headerError | crcError | cadDone | timedOut;
constexpr std::uint16_t enabledIrqs = dio1Irqs | cadDetected;
constexpr std::uint32_t maxTimeoutMs = 0xFFFFFEU / 64U;
constexpr std::uint32_t readyTimeoutMs = 100;
constexpr std::size_t maxPayload = 255;

constexpr std::uint8_t lowByte(std::uint32_t value) noexcept {
    return static_cast<std::uint8_t>(value);
}

struct ImageBand {
    std::uint32_t low;
    std::uint32_t high;
    std::uint8_t calibration[2];
};

constexpr ImageBand imageBands[]{
    {430000000, 440000000, {0x6B, 0x6F}},
    {470000000, 510000000, {0x75, 0x81}},
    {779000000, 787000000, {0xC1, 0xC5}},
    {863000000, 870000000, {0xD7, 0xDB}},
    {902000000, 928000000, {0xE1, 0xE9}}
};

constexpr std::uint32_t bandwidthHz[]{7813, 15625, 31250, 62500, 125000, 250000,
                                      500000, 0, 10417, 20833, 41667};
constexpr std::uint8_t cadPeak[]{18, 19, 22, 22, 23, 24, 25, 28}; // SF5 through SF12
// Semtech AN1200.48 uses four symbols at SF11 / 500 kHz with peak 25 and min 10.
constexpr std::uint8_t cadSymbolCount[]{1, 1, 1, 1, 1, 1, 2, 1}; // SX1262 register encoding

void delayMs(std::uint32_t ms) noexcept {
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(ticksForMs(ms) + 1U);
    } else {
        HAL_Delay(ms);
    }
}

Status decodeStatus(std::uint8_t value) noexcept {
    const auto mode = (value >> 4U) & 0x07U;
    if (mode < 2U || mode > 6U) { return Status::ProtocolError; }
    switch ((value >> 1U) & 0x07U) {
    case 3U: return Status::Timeout;
    case 4U:
    case 5U: return Status::ProtocolError;
    default: return Status::Ok;
    }
}

} // namespace

WioSx1262::WioSx1262(SpiBus& spi, GpioPin cs, GpioPin reset, GpioPin busy) noexcept :
    WioSx1262{spi, cs, reset, busy, BoardConfig{}} {}

WioSx1262::WioSx1262(SpiBus& spi, GpioPin cs, GpioPin reset, GpioPin busy,
                     BoardConfig board) noexcept :
    spi_{spi}, cs_{cs}, reset_{reset}, busy_{busy}, board_{board} {}

void WioSx1262::setNotifyTask(TaskHandle_t task) noexcept {
    taskENTER_CRITICAL();
    notifyTask_ = task;
    taskEXIT_CRITICAL();
}

void WioSx1262::onDio1Isr() noexcept {
    notifyFromIsr(notifyTask_);
}

Status WioSx1262::transfer(const SpiSegment* segments, std::size_t count, SpiBus::BeforeClock ready) noexcept {
    if (timedBus_) { return spi_.transferTimed(cs_, segments, count, ready, this); }
    return spi_.transfer(cs_, segments, count, ready == nullptr ? 20U : readyTimeoutMs + 20U, ready, this);
}

Status WioSx1262::waitReady() const noexcept {
    if (!busy_.read()) { return Status::Ok; }
    if (timedBus_) {
        const auto start = TIM2->CNT;
        while (busy_.read()) {
            if (TIM2->CNT - start >= 2000U) { return Status::Timeout; }
        }
        return Status::Ok;
    }
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        const auto start = xTaskGetTickCount();
        while (busy_.read()) {
            if (static_cast<TickType_t>(xTaskGetTickCount() - start) >= ticksForMs(readyTimeoutMs)) {
                return Status::Timeout;
            }
            vTaskDelay(1);
        }
    } else {
        const auto start = HAL_GetTick();
        while (busy_.read()) {
            if (HAL_GetTick() - start >= readyTimeoutMs) { return Status::Timeout; }
        }
    }
    return Status::Ok;
}

void WioSx1262::selectReceive(bool enable) const noexcept {
    if (board_.receiveEnable) { board_.receiveEnable->write(enable); }
}

Status WioSx1262::verifyStatus() noexcept {
    auto status = waitReady();
    if (status != Status::Ok) { return status; }
    std::uint8_t value = 0;
    const SpiSegment segments[]{{&getStatus, nullptr, 1}, {nullptr, &value, 1}};
    status = transfer(segments, 2);
    return status == Status::Ok ? decodeStatus(value) : status;
}

Status WioSx1262::write(std::uint8_t opcode, const std::uint8_t* data, std::size_t count,
                       bool deferStatusCheck) noexcept {
    auto status = waitReady();
    if (status != Status::Ok) { return status; }
    const SpiSegment segments[]{{&opcode, nullptr, 1}, {data, nullptr, count}};
    status = transfer(segments, count == 0 ? 1U : 2U);
    // During initialization these hardware operations include TCXO startup
    // and analog calibration. Allow settling before the bounded BUSY check.
    if (status == Status::Ok && timedBus_ && !slotTiming_ &&
        (opcode == 0x89 || opcode == 0x98 || (opcode == setStandby && count && data[0] == 1U))) {
        delayMs(board_.tcxoStartupMs + 10U);
    }
    // GetStatus would wake a sleeping radio or interrupt oscillator startup.
    return status == Status::Ok && !deferStatusCheck ? verifyStatus() : status;
}

Status WioSx1262::read(std::uint8_t opcode, std::uint8_t* data, std::size_t count) noexcept {
    auto status = waitReady();
    if (status != Status::Ok) { return status; }
    std::uint8_t rawStatus = 0;
    const SpiSegment segments[]{{&opcode, nullptr, 1}, {nullptr, &rawStatus, 1},
                                {nullptr, data, count}};
    status = transfer(segments, 3);
    if (status != Status::Ok) { return status; }
    status = decodeStatus(rawStatus);
    // The status byte may report the RX timeout that raised this IRQ.
    if (status == Status::Timeout && opcode == 0x12 && count == 2 && (data[0] & (timedOut >> 8U))) {
        return Status::Ok;
    }
    return status;
}

Status WioSx1262::writeRegister(std::uint16_t address, const std::uint8_t* data,
                                std::size_t count) noexcept {
    auto status = waitReady();
    if (status != Status::Ok) { return status; }
    const std::uint8_t prefix[]{0x0D, lowByte(address >> 8U), lowByte(address)};
    const SpiSegment segments[]{{prefix, nullptr, sizeof(prefix)}, {data, nullptr, count}};
    status = transfer(segments, 2);
    return status == Status::Ok ? verifyStatus() : status;
}

Status WioSx1262::updateRegister(std::uint16_t address, std::uint8_t mask,
                                 std::uint8_t bits) noexcept {
    auto status = waitReady();
    if (status != Status::Ok) { return status; }
    const std::uint8_t prefix[]{0x1D, lowByte(address >> 8U), lowByte(address)};
    std::uint8_t rawStatus = 0;
    std::uint8_t value = 0;
    const SpiSegment segments[]{{prefix, nullptr, sizeof(prefix)}, {nullptr, &rawStatus, 1},
                                {nullptr, &value, 1}};
    status = transfer(segments, 3);
    if (status == Status::Ok) { status = decodeStatus(rawStatus); }
    if (status != Status::Ok) { return status; }
    value = lowByte((value & ~mask) | bits);
    return writeRegister(address, &value, 1);
}

Status WioSx1262::clearIrqs(std::uint16_t mask) noexcept {
    const std::uint8_t data[]{lowByte(mask >> 8U), lowByte(mask)};
    // ClearIrqStatus does not replace the preceding operation's command status.
    // The SPI write still checks BUSY, as will the command that follows.
    return write(0x02, data, sizeof(data), true);
}

Status WioSx1262::standby() noexcept {
    txPrepared_ = false;
    if (mode_ == Mode::Offline) { return Status::NotReady; }
    if (mode_ == Mode::Standby) { return Status::Ok; }
    const bool waking = mode_ == Mode::Sleep;
    if (waking) { packetParamsValid_ = false; }
    if (waking) {
        if (slotTiming_ && TIM2->CNT - sleepAtUs_ < 500U) { return Status::Busy; }
        // NSS falling wakes the device. Keep it low through the wake command.
        std::uint8_t value = 0;
        const SpiSegment segments[]{{&getStatus, nullptr, 1}, {nullptr, &value, 1}};
        const auto ready = [](void* context) noexcept {
            auto& radio = *static_cast<WioSx1262*>(context);
            if (radio.timedBus_) {
                const auto start = TIM2->CNT;
                while (TIM2->CNT - start < 150U) { __NOP(); }
            }
            return radio.waitReady();
        };
        const auto status = transfer(segments, 2, ready);
        if (status != Status::Ok) { return status; }
    }
    const std::uint8_t target = slotTiming_ && !waking ? 1U : 0U;
    auto status = write(setStandby, &target, 1, target == 1U);
    if (status == Status::Ok && target == 1U) {
        const auto start = TIM2->CNT;
        const auto settleUs = static_cast<std::uint32_t>(board_.tcxoStartupMs) * 1000U;
        while (TIM2->CNT - start < settleUs) { __NOP(); }
        status = verifyStatus();
    }
    if (status == Status::Ok && waking) {
        // Restore the DIO3 oscillator supply and registers after warm sleep.
        const auto tcxoSteps = std::uint32_t{board_.tcxoStartupMs} * 64U;
        const std::uint8_t tcxo[]{static_cast<std::uint8_t>(board_.tcxoVoltage),
                                  lowByte(tcxoSteps >> 16U), lowByte(tcxoSteps >> 8U), lowByte(tcxoSteps)};
        status = write(0x97, tcxo, sizeof(tcxo));
        if (status == Status::Ok) { status = updateRegister(0x08D8, 0x1E, 0x1E); }
        if (status == Status::Ok && configured_) { status = applyLoRaErrata(config_); }
    }
    if (status == Status::Ok && waking && slotTiming_) {
        // Start the oscillator once per wake. DIO3 supplies the TCXO. Budget the
        // fixed startup interval before polling BUSY with the normal 2 ms bound.
        const std::uint8_t xosc = 1;
        status = write(setStandby, &xosc, 1, true);
        if (status == Status::Ok) {
            const auto start = TIM2->CNT;
            const auto settleUs = static_cast<std::uint32_t>(board_.tcxoStartupMs) * 1000U;
            while (TIM2->CNT - start < settleUs) { __NOP(); }
            status = verifyStatus();
        }
    }
    if (status == Status::Ok) {
        mode_ = Mode::Standby;
        packetPending_ = false;
        selectReceive(false);
    }
    return status;
}

Status WioSx1262::checkDeviceErrors(bool allowXoscStartup) noexcept {
    std::uint8_t errors[2]{};
    auto status = read(0x17, errors, sizeof(errors));
    if (status == Status::Ok && allowXoscStartup && errors[0] == 0 && errors[1] == 0x20U) {
        const std::uint8_t clear[]{0, 0};
        status = write(0x07, clear, sizeof(clear));
        if (status == Status::Ok) { status = read(0x17, errors, sizeof(errors)); }
    }
    if (status != Status::Ok) { return status; }
    return errors[0] == 0 && errors[1] == 0 ? Status::Ok : Status::ProtocolError;
}

Status WioSx1262::init() noexcept {
    mode_ = Mode::Offline;
    slotTiming_ = false;
    configured_ = false;
    packetParamsValid_ = txPrepared_ = false;
    imageBand_ = 0;
    packetPending_ = false;
    const auto voltage = static_cast<std::uint8_t>(board_.tcxoVoltage);
    if (voltage > 7U || board_.tcxoStartupMs == 0U ||
        board_.tcxoStartupMs >= readyTimeoutMs) {
        return Status::InvalidArgument;
    }
    if (!spi_.valid()) { return Status::NoMemory; }
    cs_.write(true);
    selectReceive(false);
    reset_.write(false);
    delayMs(10);
    reset_.write(true);
    delayMs(10);

    const std::uint8_t rc = 0;
    auto status = write(setStandby, &rc, 1);
    if (status != Status::Ok) { return status; }
    // POR attempts a crystal startup before DIO3 has been configured.
    const std::uint8_t clearErrors[]{0, 0};
    const std::uint32_t tcxoSteps = std::uint32_t{board_.tcxoStartupMs} * 64U;
    const std::uint8_t tcxo[]{voltage, lowByte(tcxoSteps >> 16U), lowByte(tcxoSteps >> 8U),
                              lowByte(tcxoSteps)};
    const std::uint8_t enable = 1;
    const std::uint8_t calibration = 0x7F; // Re-run POR calibration using the now powered TCXO.
    const std::uint8_t pa[]{0x04, 0x07, 0x00, 0x01}; // SX1262 +22 dBm PA settings.
    const std::uint8_t bases[]{0, 0};
    const std::uint8_t irq[]{lowByte(enabledIrqs >> 8U), lowByte(enabledIrqs),
                              lowByte(dio1Irqs >> 8U), lowByte(dio1Irqs), 0, 0, 0, 0};
    const std::uint8_t xosc = 1;
    const std::uint8_t fallBackRc = 0x20;
    const struct { std::uint8_t opcode; const std::uint8_t* data; std::size_t size; } commands[]{
        {0x07, clearErrors, sizeof(clearErrors)}, {0x97, tcxo, sizeof(tcxo)},
        {0x96, &enable, 1}, {0x89, &calibration, 1}, {0x9D, &enable, 1},
        {0x95, pa, sizeof(pa)}, {0x8A, &enable, 1}, {0x8F, bases, sizeof(bases)},
        {0x93, &fallBackRc, 1}, {0x08, irq, sizeof(irq)}, {setStandby, &xosc, 1}
    };
    for (const auto& command : commands) {
        status = write(command.opcode, command.data, command.size);
        if (status != Status::Ok) { return status; }
    }
    status = checkDeviceErrors(true); // Check the running TCXO after POR.
    if (status != Status::Ok) { return status; }
    status = write(setStandby, &rc, 1);
    if (status != Status::Ok) { return status; }
    status = updateRegister(0x08D8, 0x1E, 0x1E); // PA clamp setting for antenna mismatch.
    if (status != Status::Ok) { return status; }
    status = setPower(0);
    if (status != Status::Ok) { return status; }
    std::uint8_t packetType = 0;
    status = read(0x11, &packetType, 1);
    if (status != Status::Ok) { return status; }
    if (packetType != 1U) { return Status::ProtocolError; }
    status = clearIrqs(allIrqs);
    if (status == Status::Ok) { mode_ = Mode::Standby; }
    return status;
}

Status WioSx1262::setPacketParams(const LoRaConfig& config, std::uint8_t size) noexcept {
    const std::uint8_t data[]{lowByte(config.preambleSymbols >> 8U),
                              lowByte(config.preambleSymbols), 0, size,
                              lowByte(config.crc), lowByte(config.invertIq)};
    if (packetParamsValid_ && std::memcmp(packetParams_, data, sizeof(data)) == 0) {
        return Status::Ok;
    }
    const auto status = write(0x8C, data, sizeof(data));
    packetParamsValid_ = status == Status::Ok;
    if (packetParamsValid_) { std::memcpy(packetParams_, data, sizeof(data)); }
    return status;
}

Status WioSx1262::applyLoRaErrata(const LoRaConfig& config) noexcept {
    // Modulation quality workaround for LoRa 500 kHz, then LoRa IQ polarity.
    const auto status = updateRegister(0x0889, 0x04, config.bandwidth == LoRaBandwidth::Bw500
                                                     ? 0 : 0x04);
    if (status != Status::Ok) { return status; }
    return updateRegister(0x0736, 0x04, config.invertIq ? 0 : 0x04);
}

Status WioSx1262::configureLoRa(const LoRaConfig& config) noexcept {
    const auto bw = static_cast<std::uint8_t>(config.bandwidth);
    const auto cr = static_cast<std::uint8_t>(config.codingRate);
    if (config.spreadingFactor < 5U || config.spreadingFactor > 12U ||
        config.preambleSymbols == 0 || bw >= sizeof(bandwidthHz) / sizeof(bandwidthHz[0]) ||
        bandwidthHz[bw] == 0U || cr < 1U || cr > 4U) {
        return Status::InvalidArgument;
    }
    std::uint8_t band = 0;
    for (const auto& candidate : imageBands) {
        ++band;
        if (config.frequencyHz >= candidate.low && config.frequencyHz <= candidate.high) { break; }
    }
    const auto& image = imageBands[band - 1U];
    if (config.frequencyHz < image.low || config.frequencyHz > image.high) {
        return Status::InvalidArgument;
    }

    auto status = standby();
    if (status != Status::Ok) { return status; }
    configured_ = false;
    packetParamsValid_ = txPrepared_ = false;
    packetPending_ = false;
    if (imageBand_ != band) {
        imageBand_ = 0;
        status = write(0x98, image.calibration, sizeof(image.calibration));
        if (status == Status::Ok) { status = checkDeviceErrors(); }
        if (status != Status::Ok) { return status; }
        imageBand_ = band;
    }
    const auto pll = static_cast<std::uint32_t>((std::uint64_t{config.frequencyHz} << 25U) /
                                               32000000U);
    const std::uint8_t frequency[]{lowByte(pll >> 24U), lowByte(pll >> 16U),
                                   lowByte(pll >> 8U), lowByte(pll)};
    status = write(0x86, frequency, sizeof(frequency));
    if (status != Status::Ok) { return status; }
    // Enable low data rate optimization at symbol durations of at least 16.38 ms.
    const bool optimize = (100000U << config.spreadingFactor) >= 1638U * bandwidthHz[bw];
    const std::uint8_t modulation[]{config.spreadingFactor, bw, cr, lowByte(optimize)};
    status = write(0x8B, modulation, sizeof(modulation));
    if (status != Status::Ok) { return status; }
    const std::uint8_t sync[]{lowByte(config.syncWord >> 8U), lowByte(config.syncWord)};
    status = writeRegister(0x0740, sync, sizeof(sync));
    if (status != Status::Ok) { return status; }
    status = setPacketParams(config, lowByte(maxPayload));
    if (status != Status::Ok) { return status; }
    status = applyLoRaErrata(config);
    if (status == Status::Ok) {
        config_ = config;
        configured_ = true;
    }
    return status;
}

Status WioSx1262::enableSlotTiming() noexcept {
    const std::uint8_t fallbackXosc = 0x30;
    const auto status = write(0x93, &fallbackXosc, 1);
    slotTiming_ = status == Status::Ok;
    return status;
}

Status WioSx1262::setPower(std::int8_t dbm) noexcept {
    const std::uint8_t data[]{static_cast<std::uint8_t>(dbm), 0x04}; // 200 us PA ramp.
    return write(0x8E, data, sizeof(data));
}

Status WioSx1262::setTxPower(std::int8_t dbm) noexcept {
    if (dbm < -9 || dbm > 22) { return Status::InvalidArgument; }
    if (mode_ == Mode::Tx || mode_ == Mode::Cad || mode_ == Mode::CadRx) { return Status::Busy; }
    const auto status = standby();
    return status == Status::Ok ? setPower(dbm) : status;
}

Status WioSx1262::begin(std::uint8_t opcode, std::uint32_t timeoutSteps, Mode mode) noexcept {
    const std::uint8_t timeout[]{lowByte(timeoutSteps >> 16U), lowByte(timeoutSteps >> 8U),
                                 lowByte(timeoutSteps)};
    auto status = clearIrqs(allIrqs);
    if (status != Status::Ok) { return status; }
    selectReceive(mode != Mode::Tx);
    packetPending_ = false;
    // A transfer can fail after the chip accepted the command. Preserve the
    // tentative mode so the next standby request resynchronizes the hardware.
    mode_ = mode;
    // Slot operations are asynchronous. BUSY may remain high while the radio
    // starts RX or ramps the PA, even though the SPI command was accepted.
    status = write(opcode, timeout, opcode == 0xC5 ? 0U : sizeof(timeout), slotTiming_);
    if (status != Status::Ok) { (void)standby(); }
    return status;
}

Status WioSx1262::transmit(const std::uint8_t* data, std::size_t size,
                           std::uint32_t timeoutMs) noexcept {
    if (timeoutMs > maxTimeoutMs) { return Status::InvalidArgument; }
    const auto status = prepareTransmit(data, size);
    return status == Status::Ok ? launchTransmit(timeoutMs) : status;
}

Status WioSx1262::prepareTransmit(const std::uint8_t* data, std::size_t size) noexcept {
    if (!data || size == 0 || size > maxPayload) { return Status::InvalidArgument; }
    if (!configured_) { return Status::NotReady; }
    if (mode_ == Mode::Tx || mode_ == Mode::Cad || mode_ == Mode::CadRx) { return Status::Busy; }
    auto status = standby();
    if (status != Status::Ok) { return status; }
    packetPending_ = false;
    status = setPacketParams(config_, lowByte(size));
    if (status != Status::Ok) { return status; }
    status = waitReady();
    if (status != Status::Ok) { return status; }
    const std::uint8_t prefix[]{0x0E, 0};
    const SpiSegment segments[]{{prefix, nullptr, sizeof(prefix)}, {data, nullptr, size}};
    status = transfer(segments, 2);
    if (status == Status::Ok) { status = verifyStatus(); }
    txPrepared_ = status == Status::Ok;
    return status;
}

Status WioSx1262::launchTransmit(std::uint32_t timeoutMs) noexcept {
    if (timeoutMs > maxTimeoutMs) { return Status::InvalidArgument; }
    if (!txPrepared_ || mode_ != Mode::Standby) { return Status::NotReady; }
    txPrepared_ = false;
    return begin(setTx, timeoutMs * 64U, Mode::Tx);
}

Status WioSx1262::startReceive(std::uint32_t timeoutMs) noexcept {
    if (timeoutMs > maxTimeoutMs) { return Status::InvalidArgument; }
    if (!configured_) { return Status::NotReady; }
    if (timeoutMs == 0 && mode_ == Mode::RxContinuous) { return Status::Ok; }
    if (mode_ == Mode::Tx || mode_ == Mode::Cad || mode_ == Mode::CadRx) { return Status::Busy; }
    auto status = standby();
    if (status != Status::Ok) { return status; }
    status = setPacketParams(config_, lowByte(maxPayload));
    if (status != Status::Ok) { return status; }
    return timeoutMs == 0 ? begin(setRx, 0xFFFFFFU, Mode::RxContinuous)
                          : begin(setRx, timeoutMs * 64U, Mode::RxSingle);
}

Status WioSx1262::setPreambleSymbols(std::uint16_t symbols) noexcept {
    if (symbols < 8U) { return Status::InvalidArgument; }
    if (!configured_) { return Status::NotReady; }
    config_.preambleSymbols = symbols;
    return Status::Ok;
}

Status WioSx1262::setCadParams(std::uint32_t ticks, std::uint8_t exitMode) noexcept {
    const auto sf = config_.spreadingFactor - 5U;
    const std::uint8_t data[]{cadSymbolCount[sf], cadPeak[sf], 10, exitMode,
                              lowByte(ticks >> 16U), lowByte(ticks >> 8U), lowByte(ticks)};
    return write(0x88, data, sizeof(data));
}

Status WioSx1262::startCadRx(std::uint32_t timeoutUs) noexcept {
    const auto ticks = (std::uint64_t{timeoutUs} * 64U + 999U) / 1000U;
    if (ticks == 0 || ticks >= 0xFFFFFFU) { return Status::InvalidArgument; }
    if (!configured_) { return Status::NotReady; }
    if (mode_ == Mode::Tx || mode_ == Mode::Cad || mode_ == Mode::CadRx) { return Status::Busy; }
    auto status = standby();
    if (status != Status::Ok) { return status; }
    status = setPacketParams(config_, lowByte(maxPayload));
    if (status != Status::Ok) { return status; }
    status = setCadParams(static_cast<std::uint32_t>(ticks), 1);
    return status == Status::Ok ? begin(0xC5, 0, Mode::CadRx) : status;
}

Status WioSx1262::startCad() noexcept {
    if (!configured_) { return Status::NotReady; }
    if (mode_ == Mode::Tx || mode_ == Mode::Cad || mode_ == Mode::CadRx) { return Status::Busy; }
    const bool hadPreparedTx = txPrepared_;
    auto status = standby();
    if (status != Status::Ok) { return status; }
    // CAD_ONLY returns to standby without receiving the packet.
    status = setCadParams(0, 0);
    if (status != Status::Ok) { return status; }
    status = begin(0xC5, 0, Mode::Cad);
    txPrepared_ = status == Status::Ok && hadPreparedTx;
    return status;
}

Result<RadioEvent> WioSx1262::readEvent() noexcept {
    if (mode_ == Mode::Offline) { return {Status::NotReady}; }
    if (mode_ == Mode::Sleep) { return {Status::Ok, RadioEvent::None}; }
    if (slotTiming_ && busy_.read()) { return {Status::Ok, RadioEvent::None}; }
    std::uint8_t data[2]{};
    auto status = read(0x12, data, sizeof(data));
    if (status != Status::Ok) { return {status}; }
    const auto flags = static_cast<std::uint16_t>((std::uint16_t{data[0]} << 8U) | data[1]);
    if (flags == 0) { return {Status::Ok, RadioEvent::None}; }
    status = clearIrqs(flags);
    if (status != Status::Ok) { return {status}; }

    RadioEvent event = RadioEvent::None;
    if (mode_ == Mode::CadRx && (flags & cadDetected) != 0U) {
        mode_ = Mode::RxSingle;
        if ((flags & (headerError | crcError | rxDone | timedOut)) == 0U) {
            return {Status::Ok, RadioEvent::CadDetected};
        }
    }
    switch (mode_) {
    case Mode::RxSingle:
    case Mode::RxContinuous:
        if ((flags & headerError) != 0U) { event = RadioEvent::HeaderError; }
        else if ((flags & crcError) != 0U) { event = RadioEvent::CrcError; }
        else if ((flags & rxDone) != 0U) { event = RadioEvent::RxDone; }
        else if ((flags & timedOut) != 0U) { event = RadioEvent::Timeout; }
        packetPending_ = event == RadioEvent::RxDone;
        if (mode_ == Mode::RxSingle && (flags & (rxDone | timedOut | headerError | crcError)) != 0U) {
            if ((flags & (headerError | crcError)) != 0U) {
                status = standby();
                if (status != Status::Ok) { return {status}; }
            }
            mode_ = Mode::Standby;
            selectReceive(false);
        }
        break;
    case Mode::Tx:
        if ((flags & (txDone | timedOut)) != 0U) {
            event = (flags & txDone) != 0U ? RadioEvent::TxDone : RadioEvent::Timeout;
            mode_ = Mode::Standby;
            if (event == RadioEvent::TxDone && board_.onTxDone) { board_.onTxDone(); }
        }
        break;
    case Mode::Cad:
    case Mode::CadRx:
        if ((flags & cadDone) != 0U) {
            event = (flags & cadDetected) != 0U ? RadioEvent::CadDetected : RadioEvent::CadClear;
            mode_ = Mode::Standby;
            selectReceive(false);
        }
        break;
    default:
        break;
    }
    return {Status::Ok, event};
}

Result<RadioPacket> WioSx1262::readPacket(std::uint8_t* data, std::size_t capacity) noexcept {
    if (data == nullptr && capacity != 0U) { return {Status::InvalidArgument}; }
    if (!configured_) { return {Status::NotReady}; }
    if (!packetPending_) { return {Status::NoData}; }
    std::uint8_t buffer[2]{};
    auto status = read(0x13, buffer, sizeof(buffer));
    if (status != Status::Ok) { return {status}; }
    const std::size_t size = buffer[0];
    if (size > capacity) { return {Status::BufferTooSmall}; }
    std::uint8_t metrics[3]{};
    status = read(0x14, metrics, sizeof(metrics));
    if (status != Status::Ok) { return {status}; }
    if (size != 0) {
        status = waitReady();
        if (status != Status::Ok) { return {status}; }
        const std::uint8_t prefix[]{0x1E, buffer[1]};
        std::uint8_t rawStatus = 0;
        const SpiSegment segments[]{{prefix, nullptr, sizeof(prefix)}, {nullptr, &rawStatus, 1},
                                    {nullptr, data, size}};
        status = transfer(segments, 3);
        if (status == Status::Ok) { status = decodeStatus(rawStatus); }
        if (status != Status::Ok) { return {status}; }
    }
    packetPending_ = false;
    const auto rssi = static_cast<std::int16_t>(-static_cast<std::int16_t>(metrics[0]));
    const auto snr = static_cast<std::int16_t>(metrics[1] < 128U ? metrics[1] : metrics[1] - 256);
    return {Status::Ok, {size, rssi, snr}};
}

Status WioSx1262::sleep() noexcept {
    if (mode_ == Mode::Sleep) { return Status::Ok; }
    auto status = standby();
    if (status != Status::Ok) { return status; }
    status = clearIrqs(allIrqs);
    if (status != Status::Ok) { return status; }
    const std::uint8_t warmStart = 0x04;
    packetPending_ = false;
    mode_ = Mode::Sleep; // A failed transfer may still have entered sleep.
    status = write(0x84, &warmStart, 1, true);
    if (slotTiming_) { sleepAtUs_ = TIM2->CNT; }
    else { delayMs(1); } // Warm-start configuration save takes approximately 500 us.
    return status;
}

} // namespace wk
