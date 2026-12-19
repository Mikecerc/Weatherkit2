#pragma once

#include "../Common/BusInterfaces.hpp"

namespace wk {

class MaxM10s {
public:
    using ReadMicros = std::uint32_t (*)() noexcept;

    struct Utc {
        std::uint16_t year{};
        std::uint8_t month{}, day{}, hour{}, minute{}, second{};
        std::int32_t nano{}; // signed offset from the reported whole second
        std::uint32_t accuracyNs{};
        bool validDate{}, validTime{}, fullyResolved{};

        [[nodiscard]] bool valid() const noexcept {
            return validDate && validTime && fullyResolved;
        }
    };

    struct NavPvt {
        Utc utc{};
        std::uint32_t iTowMs{};
        std::int32_t longitudeE7{}, latitudeE7{}, heightMslMm{};
        std::uint32_t horizontalAccuracyMm{}, verticalAccuracyMm{};
        std::uint16_t positionDopCenti{};
        std::uint8_t fixType{}, numSv{};
        bool positionValid{};
        std::uint8_t validityFlags{}; // bit 0: gnssFixOK, bit 1: invalidLlh
        TickType_t receivedAt{};
    };

    struct SatStats {
        std::uint8_t reported{};
        std::uint8_t tracked{};
        std::uint8_t strongestCno{};
        std::uint16_t frames{};
        TickType_t receivedAt{};
    };

    struct PpsCapture {
        std::uint32_t sequence{};
        TickType_t tick{};
        std::uint32_t micros{};
        bool hasMicros{};
    };

    struct TimedPps {
        PpsCapture edge{};
        Utc utc{}; // NAV-PVT UTC for the same GPS time-of-week as the pulse
        std::uint32_t iTowMs{};
        std::uint16_t gpsWeek{};
    };

    // The optional 1 MHz counter is sampled in the EXTI ISR. Its 32-bit value
    // wraps naturally and includes the MCU interrupt latency.
    MaxM10s(UART_HandleTypeDef& uart, GpioPin reset, ReadMicros readMicros = nullptr) noexcept;
    MaxM10s(const MaxM10s&) = delete;
    MaxM10s& operator=(const MaxM10s&) = delete;

    // Serialize task methods in the owning task. Poll on the PPS notification
    // and about every 100 ms with no notification to drain the UART buffer.
    [[nodiscard]] Status init() noexcept;
    [[nodiscard]] Status poll() noexcept;
    [[nodiscard]] Result<NavPvt> latestNav() const noexcept;
    [[nodiscard]] Result<PpsCapture> latestPps() const noexcept;
    [[nodiscard]] Result<SatStats> latestSatStats() const noexcept;
    [[nodiscard]] std::uint16_t navFrameCount() const noexcept { return navFrames_; }
    // Valid for the latest edge only. Requires an unambiguous locked TIM-TP
    // prediction and matching resolved NAV-PVT. Startup, backlog, skipped
    // polling, and loss of time lock may leave only the raw edge available.
    [[nodiscard]] Result<TimedPps> latestTimedPps() const noexcept;

    void setNotifyTask(TaskHandle_t task) noexcept;
    void onPpsIsr() noexcept;
    void onUartIsr() noexcept;

private:
    enum class RxState : std::uint8_t { Sync1, Sync2, Header, Payload, CheckA, CheckB };

    struct Prediction {
        PpsCapture precedingEdge{};
        std::uint32_t towMs{};
        std::uint16_t week{};
        bool valid{};
    };

    void drain() noexcept;
    void resync(std::uint8_t byte = 0) noexcept;
    void consume(std::uint8_t byte, std::uint32_t cleanSequence) noexcept;
    void handleFrame(std::uint32_t cleanSequence) noexcept;
    void handlePvt(std::uint32_t cleanSequence) noexcept;
    void handleTimTp(std::uint32_t cleanSequence) noexcept;
    void handleSat() noexcept;

    UART_HandleTypeDef& uart_;
    const GpioPin reset_;
    const ReadMicros readMicros_;
    volatile TaskHandle_t notifyTask_{nullptr};
    volatile TickType_t ppsTick_{};
    volatile std::uint32_t ppsMicros_{}, ppsSequence_{};

    // The ISR produces bytes and the GPS task consumes them. Eight-bit indices
    // wrap at the buffer size; one slot distinguishes full from empty.
    std::uint8_t rxBytes_[256]{};
    std::uint32_t rxSequence_[256]{};
    volatile std::uint8_t rxHead_{}, rxTail_{};
    volatile bool rxLoss_{};
    RxState state_{RxState::Sync1};
    std::uint8_t header_[4]{}, payload_[92]{};
    std::uint8_t checkA_{}, checkB_{};
    std::uint16_t length_{}, offset_{};
    std::uint32_t frameSequence_{};
    Status configAck_{Status::NotReady};
    bool configured_{}, haveNav_{}, haveTimedPps_{}, haveSat_{}, haveSatPoll_{};
    bool satFrame_{};
    std::uint8_t satCurCno_{};
    std::uint16_t navFrames_{};
    TickType_t lastSatPoll_{};
    NavPvt nav_{};
    SatStats satWorking_{};
    SatStats satStats_{};
    Prediction predictions_[2]{};
    TimedPps timedPps_{};
};

} // namespace wk
