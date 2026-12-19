#pragma once

#include "../Common/BusInterfaces.hpp"
#include "../Common/IRadioPhy.hpp"

#include <optional>

namespace wk {

class WioSx1262 final : public IRadioPhy {
public:
    enum class TcxoVoltage : std::uint8_t {
        V1_6, V1_7, V1_8, V2_2, V2_4, V2_7, V3_0, V3_3
    };

    struct BoardConfig {
        TcxoVoltage tcxoVoltage{TcxoVoltage::V1_8};
        std::uint16_t tcxoStartupMs{5};
        // RF_SW is active-high for RX/CAD. If absent, the board supplies RF_SW routing.
        std::optional<GpioPin> receiveEnable{};
        // Called by readEvent() in the radio task after acknowledging TxDone.
        void (*onTxDone)() noexcept{nullptr};
    };

    WioSx1262(SpiBus& spi, GpioPin cs, GpioPin reset, GpioPin busy) noexcept;
    WioSx1262(SpiBus& spi, GpioPin cs, GpioPin reset, GpioPin busy,
              BoardConfig board) noexcept;
    WioSx1262(const WioSx1262&) = delete;
    WioSx1262& operator=(const WioSx1262&) = delete;

    // Call from the owning task, or before enabling DIO1 interrupts.
    void setNotifyTask(TaskHandle_t task) noexcept;
    [[nodiscard]] Status init() noexcept override;
    [[nodiscard]] Status configureLoRa(const LoRaConfig& config) noexcept override;
    [[nodiscard]] Status setTxPower(std::int8_t dbm) noexcept override;
    [[nodiscard]] Status transmit(const std::uint8_t* data, std::size_t size,
                                  std::uint32_t timeoutMs) noexcept override;
    [[nodiscard]] Status startReceive(std::uint32_t timeoutMs) noexcept override;
    [[nodiscard]] Result<RadioEvent> readEvent() noexcept override;
    [[nodiscard]] Result<RadioPacket> readPacket(std::uint8_t* data,
                                                 std::size_t capacity) noexcept override;
    [[nodiscard]] Status startCad() noexcept override;
    [[nodiscard]] Status startCadRx(std::uint32_t timeoutUs) noexcept;
    [[nodiscard]] Status prepareTransmit(const std::uint8_t* data, std::size_t size) noexcept;
    [[nodiscard]] Status launchTransmit(std::uint32_t timeoutMs) noexcept;
    [[nodiscard]] Status setPreambleSymbols(std::uint16_t symbols) noexcept;
    [[nodiscard]] Status sleep() noexcept override;
    [[nodiscard]] Status standby() noexcept;
    void useTimedBus() noexcept { timedBus_ = true; }
    // Enabled after calibration, when TIM2 is running at 1 MHz.
    [[nodiscard]] Status enableSlotTiming() noexcept;
    std::uint32_t tcxoStartupUs() const noexcept { return 1000U * board_.tcxoStartupMs; }
    void onDio1Isr() noexcept override;

private:
    enum class Mode : std::uint8_t { Offline, Standby, Sleep, Tx, RxSingle, RxContinuous, Cad, CadRx };

    [[nodiscard]] Status transfer(const SpiSegment*, std::size_t, SpiBus::BeforeClock = nullptr) noexcept;
    [[nodiscard]] Status waitReady() const noexcept;
    [[nodiscard]] Status verifyStatus() noexcept;
    [[nodiscard]] Status checkDeviceErrors(bool allowXoscStartup = false) noexcept;
    [[nodiscard]] Status write(std::uint8_t opcode, const std::uint8_t* data, std::size_t count,
                               bool deferStatusCheck = false) noexcept;
    [[nodiscard]] Status read(std::uint8_t opcode, std::uint8_t* data, std::size_t count) noexcept;
    [[nodiscard]] Status updateRegister(std::uint16_t address, std::uint8_t mask,
                                        std::uint8_t bits) noexcept;
    [[nodiscard]] Status writeRegister(std::uint16_t address, const std::uint8_t* data,
                                       std::size_t count) noexcept;
    [[nodiscard]] Status setPacketParams(const LoRaConfig& config, std::uint8_t size) noexcept;
    [[nodiscard]] Status applyLoRaErrata(const LoRaConfig& config) noexcept;
    [[nodiscard]] Status setPower(std::int8_t dbm) noexcept;
    [[nodiscard]] Status setCadParams(std::uint32_t ticks, std::uint8_t exitMode) noexcept;
    [[nodiscard]] Status clearIrqs(std::uint16_t mask) noexcept;
    [[nodiscard]] Status begin(std::uint8_t opcode, std::uint32_t timeoutSteps, Mode mode) noexcept;
    void selectReceive(bool enable) const noexcept;

    SpiBus& spi_;
    GpioPin cs_;
    GpioPin reset_;
    GpioPin busy_;
    BoardConfig board_;
    TaskHandle_t notifyTask_{nullptr};
    LoRaConfig config_{};
    Mode mode_{Mode::Offline};
    std::uint8_t imageBand_{0};
    std::uint32_t sleepAtUs_{};
    bool timedBus_{false};
    bool slotTiming_{false};
    bool configured_{false};
    bool packetParamsValid_{false}, txPrepared_{false};
    std::uint8_t packetParams_[6]{};
    bool packetPending_{false};
};

} // namespace wk
