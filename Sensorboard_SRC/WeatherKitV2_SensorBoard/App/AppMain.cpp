#include "AppMain.hpp"

#include "Drivers/Display/Ssd1306Oled.hpp"
#include "Drivers/Gps/MaxM10s.hpp"
#include "Drivers/Humidity/Sht4x.hpp"
#include "Drivers/Lightning/As3935.hpp"
#include "Drivers/LoRa/LoRaTestPacket.hpp"
#include "Drivers/LoRa/WioSx1262.hpp"
#include "Drivers/Pressure/Lps22hh.hpp"
#include "main.h"
#if WEATHERKIT_LORA_TEST_MODE
#include "Drivers/LoRa/LoRaTestDriver.hpp"
#else
#include "lora_ulp/core/NetworkManager.hpp"
#include "freertos_stm32/WioRadio.hpp"
#include "freertos_stm32/Tim2Clock.hpp"
#include "freertos_common/OsPort.hpp"
#endif

#include <algorithm>

extern "C"
{
    extern I2C_HandleTypeDef hi2c1;
    extern UART_HandleTypeDef hlpuart1;
}

using std::uint32_t;

namespace
{

    constexpr uint32_t extiPriority = configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY;
    constexpr std::uint8_t sht4xAddress = 0x45;
    static_assert(extiPriority <= configLIBRARY_LOWEST_INTERRUPT_PRIORITY);
    static_assert(configLIBRARY_LOWEST_INTERRUPT_PRIORITY < (1U << __NVIC_PRIO_BITS));
    static_assert((GPS_1PPS_Pin & LORA_DIO_Pin) == 0U &&
                      (GPS_1PPS_Pin & LightningIRQ_Pin) == 0U &&
                      (LORA_DIO_Pin & LightningIRQ_Pin) == 0U,
                  "Peripheral EXTI lines must be distinct");

    [[nodiscard]] uint32_t readMicros() noexcept
    {
        return TIM2->CNT;
    }

    [[nodiscard]] bool startMicrosClock() noexcept
    {
        constexpr uint32_t counterHz = 1'000'000U;
        const auto pclkHz = HAL_RCC_GetPCLK1Freq();
        const auto timerHz = pclkHz == HAL_RCC_GetHCLKFreq() ? pclkHz : 2U * pclkHz;
        if (timerHz < counterHz || timerHz % counterHz != 0U)
        {
            return false;
        }

        // TIM2 is a free-running 32-bit timebase. No timer IRQ is needed.
        __HAL_RCC_TIM2_CLK_ENABLE();
        TIM2->CR1 = 0U;
        TIM2->PSC = timerHz / counterHz - 1U;
        TIM2->ARR = UINT32_MAX;
        TIM2->EGR = TIM_EGR_UG;
        TIM2->SR = 0U;
        TIM2->CNT = 0U;
        TIM2->CR1 = TIM_CR1_CEN;
        return true;
    }

    void enablePeripheralExti() noexcept
    {
        __HAL_GPIO_EXTI_CLEAR_RISING_IT(GPS_1PPS_Pin | LORA_DIO_Pin | LightningIRQ_Pin);
        HAL_NVIC_ClearPendingIRQ(EXTI0_1_IRQn);
        HAL_NVIC_SetPriority(EXTI0_1_IRQn, extiPriority, 0U);
        HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);
        HAL_NVIC_ClearPendingIRQ(EXTI4_15_IRQn);
        HAL_NVIC_SetPriority(EXTI4_15_IRQn, extiPriority, 0U);
        HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
    }

#if 0 // OLED is unpopulated on this board.
    void drawNumber(wk::Ssd1306Oled &display, int x, int y, std::int32_t value) noexcept
    {
        char buffer[12]{};
        auto cursor = sizeof(buffer) - 1U;
        const bool negative = value < 0;
        const auto bits = static_cast<uint32_t>(value);
        auto magnitude = negative ? 0U - bits : bits;
        do
        {
            buffer[--cursor] = static_cast<char>('0' + magnitude % 10U);
            magnitude /= 10U;
        } while (magnitude != 0U);
        if (negative)
        {
            buffer[--cursor] = '-';
        }
        display.drawString(x, y, &buffer[cursor]);
    }
#endif

    struct BoardState
    {
        bool gpsOnline{false};
        wk::Result<wk::MaxM10s::NavPvt> nav{wk::Status::NoData};
        wk::Result<wk::MaxM10s::PpsCapture> pps{wk::Status::NoData};
        wk::Result<wk::MaxM10s::SatStats> satStats{wk::Status::NoData};
        std::uint16_t navFrames{};
        bool lightningOnline{false};
        bool stormDistanceReported{false};
        std::uint8_t stormDistanceKm{0x3FU};
        wk::Result<wk::As3935::Event> lightningEvent{wk::Status::NoData};
        uint32_t lightningCount{};
    };

    bool radioTxDone = false;

    [[nodiscard]] wk::WioSx1262::BoardConfig radioBoardConfig() noexcept
    {
        wk::WioSx1262::BoardConfig config{};
        config.receiveEnable.emplace(LORA_RFSW_GPIO_Port, LORA_RFSW_Pin);
        config.onTxDone = []() noexcept {
            taskENTER_CRITICAL();
            radioTxDone = true;
            taskEXIT_CRITICAL();
        };
        return config;
    }

#if !WEATHERKIT_LORA_TEST_MODE
    class MeshRng final : public lora_ulp::IRng {
    public:
        MeshRng() : state_(HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2() ^ TIM2->CNT) {
            if (!state_) { state_ = 1; }
        }
        std::uint8_t nextByte() noexcept override {
            state_ ^= state_ << 13;
            state_ ^= state_ >> 17;
            state_ ^= state_ << 5;
            return static_cast<std::uint8_t>(state_);
        }
    private:
        std::uint32_t state_;
    };

    // Weather and configuration tasks can install their own application handler.
    constexpr std::uint8_t WeatherPayload = 0x80;
    constexpr std::size_t MeshWeatherBytes = wk::LoRaTestPacket::kEncodedSize + 18;
    static_assert(MeshWeatherBytes + lora_ulp::protocol::PPS_PHASE_BYTES <= lora_ulp::MAX_APP_PAYLOAD_LEN);

    class MeshRx final : public lora_ulp::IRxHandler {
        void onPrepareAppTx(std::uint16_t source, std::uint8_t type, std::int8_t power, const lora_ulp::HbhReport &ack,
                            const lora_ulp::AppTxTiming &stats, std::uint8_t *data, std::size_t len) noexcept override {
            if (type != WeatherPayload || len != MeshWeatherBytes) { return; }
            lora_ulp::protocol::writeLe16(data + 4, source);
            data[10] = static_cast<std::uint8_t>(power);
            auto *report = data + wk::LoRaTestPacket::kEncodedSize;
            report[0] = static_cast<std::uint8_t>(ack.result);
            report[1] = ack.msg_id;
            report[2] = ack.ack_id;
            lora_ulp::protocol::writeLe16(report + 3, ack.peer_id);
            lora_ulp::protocol::writeLe16(report + 5, static_cast<std::uint16_t>(ack.peer_rssi));
            lora_ulp::protocol::writeLe16(report + 7, static_cast<std::uint16_t>(ack.ack_rssi));
            report[9] = static_cast<std::uint8_t>(ack.ack_snr);
            // Eight-byte timing trailer follows the existing ten-byte ACK report.
            auto *timing = report + 10;
            timing[0] = static_cast<std::uint8_t>(stats.sync_state) |
                        (static_cast<std::uint8_t>(stats.clock_source) << 5);
            timing[1] = stats.queue_usage;
            lora_ulp::protocol::writeLe32(timing + 2, static_cast<std::uint32_t>(stats.drift_ppm));
            lora_ulp::protocol::writeLe16(timing + 6, static_cast<std::uint16_t>(stats.phase_error_32us));
        }
        void onAppPacket(const lora_ulp::RxPacketMeta&, const std::uint8_t*, std::size_t) noexcept override {}
    };
#endif

    class App
    {
    public:
        explicit App(wk::MaxM10s::ReadMicros clock) noexcept :
#if WEATHERKIT_LORA_TEST_MODE
                                                               loraTest_{wk::makeOwned<wk::LoRaTestDriver>(
                                                                   wk::makeOwned<wk::WioSx1262>(
                                                                       spi_, wk::GpioPin{LORA_CS_GPIO_Port, LORA_CS_Pin},
                                                                       wk::GpioPin{LORA_RST_GPIO_Port, LORA_RST_Pin},
                                                                       wk::GpioPin{LORA_BUSY_GPIO_Port, LORA_BUSY_Pin}, radioBoardConfig()))},
#else
                                                               radio_{wk::makeOwned<wk::WioSx1262>(
                                                                   spi_, wk::GpioPin{LORA_CS_GPIO_Port, LORA_CS_Pin},
                                                                   wk::GpioPin{LORA_RST_GPIO_Port, LORA_RST_Pin},
                                                                   wk::GpioPin{LORA_BUSY_GPIO_Port, LORA_BUSY_Pin}, radioBoardConfig())},
#endif
                                                               gps_{
                                                                   hlpuart1, wk::GpioPin{GPS_RST_GPIO_Port, GPS_RST_Pin}, clock},
                                                               lightning_{wk::makeOwned<wk::As3935>(i2c_)},
                                                               pressure_{wk::makeOwned<wk::Lps22hh>(i2c_)}
                                                               // , display_{wk::makeOwned<wk::Ssd1306Oled>(
                                                               //     i2c_, wk::GpioPin{OLED_RST_GPIO_Port, OLED_RST_Pin})}
        {}

        void start() noexcept
        {
#if WEATHERKIT_LORA_TEST_MODE
            const bool radioObjOk = static_cast<bool>(loraTest_);
            const char *radioTaskName = "LoRaTest";
            constexpr configSTACK_DEPTH_TYPE radioStack = 512;
#else
            const bool radioObjOk = static_cast<bool>(radio_);
            const char *radioTaskName = "LoRa";
            constexpr configSTACK_DEPTH_TYPE radioStack = 896;
#endif
            if (!i2c_.valid() || !spi_.valid() || !radioObjOk || !lightning_ ||
                !pressure_ ||
                gpsTask_.start(gpsEntry, "GNSS", 384, this, 2) != wk::Status::Ok ||
                lightningTask_.start(lightningEntry, "Lightning", 256, this, 2) != wk::Status::Ok ||
                sensorTask_.start(sensorEntry, "Sensors", 384, this, 1) != wk::Status::Ok ||
                meshTask_.start(meshEntry, radioTaskName, radioStack, this, 3) != wk::Status::Ok ||
                ledTask_.start(ledEntry, "LEDs", 256, this, 1) != wk::Status::Ok)
            {
                WK_FreeRtosAssert();
            }
            gps_.setNotifyTask(gpsTask_.handle());
            lightning_->setNotifyTask(lightningTask_.handle());

            HAL_NVIC_ClearPendingIRQ(USART3_LPUART1_IRQn);
            HAL_NVIC_SetPriority(USART3_LPUART1_IRQn, extiPriority, 0U);
            HAL_NVIC_EnableIRQ(USART3_LPUART1_IRQn);
        }

        void onExti(std::uint16_t pin) noexcept
        {
            switch (pin)
            {
            case GPS_1PPS_Pin:
                gps_.onPpsIsr();
#if !WEATHERKIT_LORA_TEST_MODE
                if (mesh_ && meshPpsReady_) { mesh_->onPpsFromIsr(meshClock_->nowUs()); }
#endif
                break;
            case LORA_DIO_Pin:
#if WEATHERKIT_LORA_TEST_MODE
                if (loraTest_) { loraTest_->onRadioIrqFromIsr(); }
#else
                if (mesh_) { mesh_->onRadioIrqFromIsr(); }
#endif
                break;
            case LightningIRQ_Pin:
                lightning_->onIrqIsr();
                break;
            default:
                break;
            }
        }

#if !WEATHERKIT_LORA_TEST_MODE
        lora_ulp::NetworkManager* network() const noexcept {
            taskENTER_CRITICAL();
            auto* manager = mesh_;
            taskEXIT_CRITICAL();
            return manager;
        }
        void timerIrq() noexcept { if (meshClock_) { meshClock_->irq(); } }
#else
        lora_ulp::NetworkManager* network() const noexcept { return nullptr; }
        void timerIrq() noexcept {}
#endif
        void gpsUartIrq() noexcept { gps_.onUartIsr(); }

    private:
        static void meshEntry(void* context) noexcept { static_cast<App*>(context)->runRadio(); }
        static wk::LoRaTestPacket makeRadioPacket(const BoardState &boardSnap,
                                                   const wk::Result<wk::Sht4x::Sample> &humiditySnap,
                                                   const wk::Result<wk::Lps22hh::Sample> &pressureSnap,
                                                   std::uint32_t sequence, std::int8_t txPower) noexcept {
            wk::LoRaTestPacket pkt{};
#if WEATHERKIT_LORA_TEST_MODE
            pkt.stationId = WEATHERKIT_NODE_ID ? WEATHERKIT_NODE_ID : 2;
#endif
            pkt.sequence = sequence;
            pkt.txPowerDbm = txPower;

            if (humiditySnap) {
                pkt.flags |= wk::LoRaTestPacket::kFlagTempValid | wk::LoRaTestPacket::kFlagHumidityValid;
                pkt.tempCentiC = static_cast<std::int16_t>(humiditySnap.value.temperatureCentiC);
                pkt.humidityCentiPct = static_cast<std::uint16_t>(humiditySnap.value.humidityCentiPercent);
            }
            if (pressureSnap) {
                pkt.flags |= wk::LoRaTestPacket::kFlagPressureValid;
                pkt.pressurePa = static_cast<std::uint32_t>(pressureSnap.value.pressurePa);
                if (!humiditySnap) {
                    pkt.flags |= wk::LoRaTestPacket::kFlagTempValid;
                    pkt.tempCentiC = static_cast<std::int16_t>(pressureSnap.value.temperatureCentiC);
                }
            }
            if (boardSnap.gpsOnline) {
                pkt.flags |= wk::LoRaTestPacket::kFlagGpsOnline;
            }
            pkt.gpsNavFrames = boardSnap.navFrames;
            if (boardSnap.nav) {
                const auto &nav = boardSnap.nav.value;
                pkt.flags |= wk::LoRaTestPacket::kFlagGpsNavFresh;
                pkt.gpsFixType = nav.fixType;
                pkt.gpsSatsUsed = nav.numSv;
                pkt.gpsHAccMm = nav.horizontalAccuracyMm;
                pkt.gpsVAccMm = nav.verticalAccuracyMm;
                pkt.gpsPDopCenti = nav.positionDopCenti;
                pkt.gpsValidityFlags = nav.validityFlags;
                if (nav.positionValid) {
                    pkt.flags |= wk::LoRaTestPacket::kFlagGpsPosValid;
                    pkt.gpsLatE7 = nav.latitudeE7;
                    pkt.gpsLonE7 = nav.longitudeE7;
                    pkt.gpsAltMslMm = nav.heightMslMm;
                }
            }
            if (boardSnap.satStats) {
                pkt.flags |= wk::LoRaTestPacket::kFlagGpsSatValid;
                pkt.gpsSatsTracked = boardSnap.satStats.value.tracked;
                pkt.gpsSatsVisible = boardSnap.satStats.value.reported;
                pkt.gpsStrongestCno = boardSnap.satStats.value.strongestCno;
            }
            if (boardSnap.pps) {
                pkt.flags |= wk::LoRaTestPacket::kFlagGpsPpsActive;
                pkt.gpsPpsCount = static_cast<std::uint16_t>(boardSnap.pps.value.sequence);
            }
            return pkt;
        }

#if WEATHERKIT_LORA_TEST_MODE
        void runRadio() noexcept {
            constexpr std::int8_t kTxPowerDbm = 14;
            wk::LoRaConfig cfg{915000000U};
            cfg.preambleSymbols = 8U;
            cfg.syncWord = 0x1424U;
            cfg.spreadingFactor = 7U;
            cfg.bandwidth = wk::LoRaBandwidth::Bw500;
            cfg.codingRate = wk::LoRaCodingRate::Cr4_5;
            cfg.crc = true;
            cfg.invertIq = false;

            while (loraTest_->init(cfg, kTxPowerDbm) != wk::Status::Ok) {
                vTaskDelay(wk::ticksForMs(1000U));
            }

            std::uint32_t sequence = 0;
            for (;;) {
                const auto cycleStart = xTaskGetTickCount();

                taskENTER_CRITICAL();
                const auto boardSnap = board_;
                const auto humiditySnap = latestHumidity_;
                const auto pressureSnap = latestPressure_;
                taskEXIT_CRITICAL();

                const auto pkt = makeRadioPacket(boardSnap, humiditySnap, pressureSnap, ++sequence, kTxPowerDbm);

                (void)loraTest_->transmitPacket(pkt, 500U);

                const auto elapsed = static_cast<TickType_t>(xTaskGetTickCount() - cycleStart);
                const auto period = wk::ticksForMs(5000U);
                vTaskDelay(elapsed < period ? period - elapsed : 1U);
            }
        }
#else
        void runRadio() noexcept {
            using namespace lora_ulp;
            auto cfg = longRangeConfig();
            cfg.node_id = WEATHERKIT_NODE_ID;
            if (cfg.node_id == UNASSIGNED_NODE) {
                protocol::writeLe32(cfg.station_uid.data(), HAL_GetUIDw0());
                protocol::writeLe32(cfg.station_uid.data() + 4, HAL_GetUIDw1());
                protocol::writeLe32(cfg.station_uid.data() + 8, HAL_GetUIDw2());
            }
            cfg.gateway_id = 1;
            cfg.has_gps_1pps = WEATHERKIT_MESH_USE_GNSS_PPS != 0;
            cfg.clock_source = ClockSource::INTERNAL_RC;
            cfg.radio_poll_us = 1000;
            static_assert(lora_ulp::mac::validate(longRangeConfig(), ports::WioRadio::timingProfile())
                          == lora_ulp::Status::Ok, "Wio board must fit the complete mesh exchanges");
            auto os = wk::makeOwned<ports::OsPort>(xTaskGetCurrentTaskHandle());
            if (!os || !os->valid() || !(TIM2->CR1 & TIM_CR1_CEN)) { WK_FreeRtosAssert(); }
            auto clock = wk::makeOwned<ports::Tim2Clock>(*os);
            if (!clock) { WK_FreeRtosAssert(); }
            meshClock_ = clock.get();
            static NetworkManager manager(cfg, wk::makeOwned<ports::WioRadio>(std::move(radio_)),
                                          std::move(clock), std::move(os), wk::makeOwned<MeshRng>(),
                                          wk::makeOwned<MeshRx>());
            while (manager.start() != Status::Ok) {
                vTaskDelay(wk::ticksForMs(1000U));
            }
            taskENTER_CRITICAL();
            mesh_ = &manager;
            meshClock_->enable(extiPriority);
            taskEXIT_CRITICAL();
            manager.runLoop();
            vTaskDelete(nullptr);
        }
#endif
        static void gpsEntry(void *context) noexcept { static_cast<App *>(context)->runGps(); }
        static void lightningEntry(void *context) noexcept { static_cast<App *>(context)->runLightning(); }
        static void sensorEntry(void *context) noexcept { static_cast<App *>(context)->runSensors(); }
        static void ledEntry(void *context) noexcept { static_cast<App *>(context)->runLeds(); }

        void runLeds() noexcept
        {
            HAL_GPIO_WritePin(Red_LED_GPIO_Port, Red_LED_Pin, GPIO_PIN_SET);
            TickType_t lastRedToggle = 0;
            TickType_t lastGreenPulse = 0;
            bool hadGpsFix = false;
            bool greenOn = false;
            for (;;)
            {
                // Same-priority tasks can preempt each other even without a blocking call.
                taskENTER_CRITICAL();
                const bool gpsFix = board_.nav && board_.nav.value.positionValid;
                const bool txDone = radioTxDone;
                radioTxDone = false;
                taskEXIT_CRITICAL();

                const auto now = xTaskGetTickCount();
                if (gpsFix != hadGpsFix)
                {
                    HAL_GPIO_WritePin(Red_LED_GPIO_Port, Red_LED_Pin,
                                      gpsFix ? GPIO_PIN_RESET : GPIO_PIN_SET);
                    lastRedToggle = now;
                    hadGpsFix = gpsFix;
                }
                else if (gpsFix && now - lastRedToggle >= wk::ticksForMs(500U))
                {
                    HAL_GPIO_TogglePin(Red_LED_GPIO_Port, Red_LED_Pin);
                    lastRedToggle = now;
                }

                if (txDone)
                {
                    HAL_GPIO_WritePin(Green_LED_GPIO_Port, Green_LED_Pin, GPIO_PIN_SET);
                    lastGreenPulse = now;
                    greenOn = true;
                }
                else if (greenOn && now - lastGreenPulse >= wk::ticksForMs(100U))
                {
                    HAL_GPIO_WritePin(Green_LED_GPIO_Port, Green_LED_Pin, GPIO_PIN_RESET);
                    greenOn = false;
                }

                vTaskDelay(wk::ticksForMs(2));
            }
        }

        void runGps() noexcept
        {
            for (;;)
            {
                if (gps_.init() == wk::Status::Ok)
                {
#if !WEATHERKIT_LORA_TEST_MODE
                    taskENTER_CRITICAL();
                    meshPpsReady_ = true;
                    taskEXIT_CRITICAL();
#endif
                    auto lastNav = xTaskGetTickCount();
                    for (;;)
                    {
                        const auto status = gps_.poll();
                        const auto nav = gps_.latestNav();
                        const auto pps = gps_.latestPps();
                        const auto satStats = gps_.latestSatStats();
                        const auto navFrames = gps_.navFrameCount();
                        const auto now = xTaskGetTickCount();
                        if (nav) { lastNav = nav.value.receivedAt; }
                        const bool online = status == wk::Status::Ok && now - lastNav < wk::ticksForMs(3000);
                        const bool freshPps = pps && now - pps.value.tick <= wk::ticksForMs(2000);
                        taskENTER_CRITICAL();
                        board_.gpsOnline = online;
                        board_.nav = online ? nav : wk::Result<wk::MaxM10s::NavPvt>{wk::Status::NoData};
                        board_.pps = freshPps ? pps : wk::Result<wk::MaxM10s::PpsCapture>{wk::Status::NoData};
                        board_.satStats = online ? satStats : wk::Result<wk::MaxM10s::SatStats>{wk::Status::NoData};
                        board_.navFrames = navFrames;
                        taskEXIT_CRITICAL();
                        if (!online) { break; }
                        ulTaskNotifyTake(pdTRUE, wk::ticksForMs(100));
                    }
#if !WEATHERKIT_LORA_TEST_MODE
                    taskENTER_CRITICAL();
                    meshPpsReady_ = false;
                    taskEXIT_CRITICAL();
#endif
                }
                vTaskDelay(wk::ticksForMs(1000));
            }
        }

        void runLightning() noexcept
        {
            while (lightning_->init() != wk::Status::Ok)
            {
                vTaskDelay(wk::ticksForMs(1000));
            }
            taskENTER_CRITICAL();
            board_.lightningOnline = true;
            taskEXIT_CRITICAL();

            for (;;)
            {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                for (std::uint8_t attempt = 0; attempt < 3U; ++attempt)
                {
                    const auto event = lightning_->readEvent();
                    if (event)
                    {
                        taskENTER_CRITICAL();
                        board_.lightningEvent = event;
                        if (event.value.kind == wk::As3935::EventKind::Lightning)
                        {
                            ++board_.lightningCount;
                        }
                        if (event.value.kind == wk::As3935::EventKind::Lightning ||
                            event.value.kind == wk::As3935::EventKind::DistanceChanged)
                        {
                            board_.stormDistanceReported = true;
                            board_.stormDistanceKm = event.value.distanceKm;
                        }
                        taskEXIT_CRITICAL();
                        break;
                    }
                    if (event.status == wk::Status::NoData)
                    {
                        break;
                    }
                    vTaskDelay(wk::ticksForMs(5));
                }
            }
        }

        void runSensors() noexcept
        {
            enablePeripheralExti();

            bool pressureReady = false;
            wk::Result<uint32_t> sht4xSerial{wk::Status::NotReady};
            // bool displayReady = display_->init() == wk::Status::Ok;
#if !WEATHERKIT_LORA_TEST_MODE
            std::uint32_t txSequence = 0;
            std::uint8_t pendingId = 0;
            bool waitingForAck = false;
            auto lastTx = xTaskGetTickCount() - wk::ticksForMs(5000U);
#endif

            for (;;)
            {
                const auto sampleStart = xTaskGetTickCount();
                const auto pressureStatus = pressureReady ? wk::Status::Ok : pressure_->init();
#if 0 // OLED is unpopulated on this board.
                if (!displayReady)
                {
                    displayReady = display_->init() == wk::Status::Ok;
                }
#endif
                const auto sample = pressureStatus == wk::Status::Ok
                                        ? pressure_->read()
                                        : wk::Result<wk::Lps22hh::Sample>{pressureStatus};
                pressureReady = pressureStatus == wk::Status::Ok && (sample || sample.status == wk::Status::Busy);

                if (!sht4xSerial)
                {
                    sht4xSerial = humidity_.readSerialNumber();
                }
                const auto humidity = sht4xSerial
                                          ? humidity_.read()
                                          : wk::Result<wk::Sht4x::Sample>{sht4xSerial.status};
                if (humidity.status == wk::Status::IoError || humidity.status == wk::Status::Timeout)
                {
                    sht4xSerial.status = humidity.status;
                }

                taskENTER_CRITICAL();
#if WEATHERKIT_LORA_TEST_MODE
                latestHumidity_ = humidity;
                latestPressure_ = sample;
#else
                const auto snapshot = board_;
#endif
                taskEXIT_CRITICAL();
#if !WEATHERKIT_LORA_TEST_MODE
                auto *net = App_Network();
                if (net) {
                    const auto stats = net->getStats();
                    using lora_ulp::HbhResult;
                    const auto &ack = stats.last_app_hbh;
                    if (waitingForAck && ack.msg_id == pendingId &&
                        (ack.result == HbhResult::Ok || ack.result == HbhResult::Dropped)) {
                        waitingForAck = false;
                    }
                    const bool leaf = stats.role_mode == lora_ulp::NodeRoleMode::LEAF_CAP_ONLY;
                    // The mesh controls the 30 s CAP cadence. Keep one sample
                    // queued so the application clock cannot miss the send window.
                    const bool due = leaf || sampleStart - lastTx >= wk::ticksForMs(5000U);
                    if (stats.synced && stats.joined && due && !waitingForAck) {
                        const auto pkt = makeRadioPacket(snapshot, humidity, sample, txSequence + 1, 0);
                        std::array<std::uint8_t, MeshWeatherBytes> frame;
                        wk::encodeLoRaTestPacket(pkt, frame);
                        std::fill(frame.begin() + wk::LoRaTestPacket::kEncodedSize, frame.end(), 0);
                        if (net->enqueueTxData(1, WeatherPayload, lora_ulp::protocol::FLAG_REQ_HBH_ACK,
                                               frame.data(), frame.size(), &pendingId) == lora_ulp::Status::Ok) {
                            waitingForAck = true;
                            ++txSequence;
                            lastTx = sampleStart;
                        }
                    }
                }
#endif
#if 0 // OLED is unpopulated on this board.
                if (displayReady)
                {
                    display_->clear();
                    const bool gpsFix = snapshot.nav && snapshot.nav.value.positionValid;
                    display_->drawString(0, 0, snapshot.gpsOnline ? (gpsFix ? "GPS:FIX" : "GPS:SRCH") : "GPS:OFF");
                    if (snapshot.nav || snapshot.satStats)
                    {
                        const auto used = snapshot.nav ? snapshot.nav.value.numSv : 0U;
                        const auto tracked = snapshot.satStats ? snapshot.satStats.value.tracked : 0U;
                        display_->drawString(60, 0, "S:");
                        drawNumber(*display_, 72, 0, used);
                        display_->drawString(90, 0, "/");
                        drawNumber(*display_, 96, 0, tracked);
                    }
#if WEATHERKIT_LORA_TEST_MODE
                    if (!loraStats.ready)
                    {
                        display_->drawString(0, 8, "LORA: INIT");
                    }
                    else if (loraStats.txAttempts == 0U)
                    {
                        display_->drawString(0, 8, "LORA: READY");
                    }
                    else
                    {
                        display_->drawString(0, 8, loraStats.lastStatus == wk::Status::Ok ? "TX OK #" : "TX ERR #");
                        drawNumber(*display_, loraStats.lastStatus == wk::Status::Ok ? 42 : 48, 8,
                                   static_cast<std::int32_t>(loraStats.lastSequence));
                    }
#else
                    display_->drawString(0, 8, radioOk ? "RADIO: OK" : "RADIO: ERROR");
#endif
                    if (humidity)
                    {
                        char thLine[22]{};
                        const auto tTenths = std::clamp<std::int32_t>(
                            humidity.value.temperatureCentiC / 10, -999, 999);
                        const auto tAbs = tTenths < 0 ? -tTenths : tTenths;
                        const auto rhPct = std::min<unsigned>(
                            100U, static_cast<unsigned>((humidity.value.humidityCentiPercent + 50U) / 100U));
                        std::size_t pos = 0;
                        thLine[pos++] = 'T';
                        thLine[pos++] = ':';
                        if (tTenths < 0)
                        {
                            thLine[pos++] = '-';
                        }
                        const unsigned wholeT = static_cast<unsigned>(tAbs / 10);
                        if (wholeT >= 10U)
                        {
                            thLine[pos++] = static_cast<char>('0' + (wholeT / 10U) % 10U);
                        }
                        thLine[pos++] = static_cast<char>('0' + wholeT % 10U);
                        thLine[pos++] = '.';
                        thLine[pos++] = static_cast<char>('0' + (tAbs % 10));
                        thLine[pos++] = 'C';
                        thLine[pos++] = ' ';
                        thLine[pos++] = 'H';
                        thLine[pos++] = ':';
                        if (rhPct >= 100U)
                        {
                            thLine[pos++] = '1';
                        }
                        if (rhPct >= 10U)
                        {
                            thLine[pos++] = static_cast<char>('0' + (rhPct / 10U) % 10U);
                        }
                        thLine[pos++] = static_cast<char>('0' + rhPct % 10U);
                        thLine[pos++] = '%';
                        thLine[pos] = '\0';
                        display_->drawString(0, 16, thLine);
                    }
                    else
                    {
                        display_->drawString(0, 16, sample ? "Pa:" : "SHT: OFFLINE");
                        if (sample)
                        {
                            drawNumber(*display_, 24, 16, sample.value.pressurePa);
                        }
                    }
                    if (sample)
                    {
                        display_->drawString(0, 24, "Pa:");
                        drawNumber(*display_, 24, 24, sample.value.pressurePa);
                    }
                    else if (!snapshot.lightningOnline)
                    {
                        display_->drawString(0, 24, "STORM: OFFLINE");
                    }
                    else if (snapshot.stormDistanceKm == 0x3FU)
                    {
                        display_->drawString(0, 24, "STORM: OUT OF RANGE");
                    }
                    else
                    {
                        display_->drawString(0, 24, "STORM KM:");
                        drawNumber(*display_, 60, 24, snapshot.stormDistanceKm);
                    }
                    displayReady = display_->flush() == wk::Status::Ok;
                }
#endif
                const auto sampleElapsed = xTaskGetTickCount() - sampleStart;
                const auto samplePeriod = wk::ticksForMs(1000U);
                vTaskDelay(sampleElapsed < samplePeriod ? samplePeriod - sampleElapsed : 1U);
            }
        }

        wk::I2cBus i2c_{hi2c1};
        wk::SpiBus spi_;
#if WEATHERKIT_LORA_TEST_MODE
        std::unique_ptr<wk::LoRaTestDriver> loraTest_;
#else
        std::unique_ptr<wk::WioSx1262> radio_;
#endif
        wk::MaxM10s gps_;
        std::unique_ptr<wk::As3935> lightning_;
        std::unique_ptr<wk::Lps22hh> pressure_;
        wk::Sht4x humidity_{i2c_, sht4xAddress};
        // std::unique_ptr<wk::Ssd1306Oled> display_;
        BoardState board_{};
#if WEATHERKIT_LORA_TEST_MODE
        wk::Result<wk::Sht4x::Sample> latestHumidity_{wk::Status::NotReady};
        wk::Result<wk::Lps22hh::Sample> latestPressure_{wk::Status::NotReady};
#endif
#if !WEATHERKIT_LORA_TEST_MODE
        lora_ulp::ports::Tim2Clock* meshClock_ = nullptr;
        lora_ulp::NetworkManager* volatile mesh_ = nullptr;
        volatile bool meshPpsReady_ = false;
#endif
        wk::Task meshTask_;
        wk::Task gpsTask_;
        wk::Task lightningTask_;
        wk::Task sensorTask_;
        wk::Task ledTask_;
    };

    App *appInstance = nullptr;

} // namespace

extern "C" void App_Init(void)
{
    static App app{startMicrosClock() ? readMicros : nullptr};
    app.start();
    appInstance = &app;
    vTaskStartScheduler();
    WK_FreeRtosAssert();
}

lora_ulp::NetworkManager* App_Network() noexcept
{
    return appInstance ? appInstance->network() : nullptr;
}

extern "C" void TIM2_IRQHandler(void)
{
    if (appInstance) { appInstance->timerIrq(); }
}

extern "C" void USART3_LPUART1_IRQHandler(void)
{
    if (appInstance) { appInstance->gpsUartIrq(); }
}

extern "C" void HAL_GPIO_EXTI_Rising_Callback(std::uint16_t pin)
{
    if (appInstance != nullptr)
    {
        appInstance->onExti(pin);
    }
}

extern "C" [[noreturn]] void WK_FreeRtosAssert(void)
{
    __disable_irq();
    Error_Handler();
    for (;;)
    {
    }
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *)
{
    WK_FreeRtosAssert();
}
