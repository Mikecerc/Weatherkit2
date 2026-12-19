#include "Sx1262Radio.hpp"
#include "soc/soc_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "irq.hpp"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace wk {
using namespace pins;
using S = PhyStatus;

namespace {
constexpr char Tag[] = "sx1262";
constexpr uint8_t GetStatus = 0xc0, GetIrqStatus = 0x12, GetDeviceErrors = 0x17;
constexpr uint8_t SetTx = 0x83, SetRx = 0x82, SetCad = 0xc5, SetSleep = 0x84;
constexpr uint16_t TxDone = 0x0001, RxDone = 0x0002, CadDone = 0x0080, CadDetected = 0x0100,
                   RadioTimeout = 0x0200, HeaderError = 0x0020, CrcError = 0x0040,
                   XoscStartError = 0x0020;
constexpr uint32_t MaxTimeoutTicks = 0xfffffe;

void selectReceivePath(bool enabled) {
  if constexpr (LORA_PIN_RXSW != GPIO_NUM_NC)
    gpio_set_level(LORA_PIN_RXSW, enabled);
}

uint64_t timeoutTicks(uint32_t us) {
  return (uint64_t(us) * 64 + 999) / 1000;
}

bool validStatus(uint8_t status) {
  const unsigned mode = (status >> 4) & 7;
  const unsigned command = (status >> 1) & 7;
  return mode >= 2 && mode <= 6 && (command < 3 || command == 6);
}
} // namespace

void IRAM_ATTR Sx1262Radio::edge(void *self) {
  auto cb = static_cast<Sx1262Radio *>(self)->callback.load(
      std::memory_order_relaxed);
  if (cb)
    cb();
}

Sx1262Radio::~Sx1262Radio() { release(); }

void Sx1262Radio::release() {
  if (receiveSwitchConfigured) {
    selectReceivePath(false);
    receiveSwitchConfigured = false;
  }
  if (attached) {
    gpio_isr_handler_remove(LORA_PIN_DIO1);
    attached = false;
  }
  if (device) {
    // Hold the radio in reset so a failed setup cannot leave its PA active.
    gpio_set_level(LORA_PIN_RST, 0);
    spi_bus_remove_device(device);
    device = nullptr;
  }
  if (bus) {
    spi_bus_free(LORA_SPI_HOST);
    bus = false;
  }
  sleeping = continuousRx = cadRx = packetParamsValid = txPrepared = false;
  initialized = slotTiming = inStandby = false;
  imageCalibrated = false;
  lastStatus = 0;
}

S Sx1262Radio::waitReady(uint32_t timeoutUs) const {
  if (!timeoutUs)
    timeoutUs = initialized ? RuntimeBusyTimeoutUs : InitBusyTimeoutUs;
  const int64_t deadline = esp_timer_get_time() + timeoutUs;
  while (gpio_get_level(LORA_PIN_BUSY)) {
    if (esp_timer_get_time() >= deadline)
      return S::Timeout;
    esp_rom_delay_us(5);
  }
  return S::Ok;
}

S Sx1262Radio::exchange(const uint8_t *header, size_t headerSize, size_t n,
                       const uint8_t *payload, uint32_t busyTimeoutUs) {
  if (!device || sleeping)
    return S::NotReady;
  auto s = waitReady(busyTimeoutUs);
  if (s != S::Ok)
    return s;

  std::memcpy(txBuffer, header, headerSize);
  if (payload)
    std::memcpy(txBuffer + headerSize, payload, n - headerSize);
  else
    std::memset(txBuffer + headerSize, 0, n - headerSize);
  // Keep NSS asserted while polling FIFO-sized chunks. The SX1262 keeps its
  // command position across the gaps, and ESP-IDF needs no DMA bounce buffer.
  gpio_set_level(LORA_PIN_CS, 0);
  esp_err_t error = ESP_OK;
  for (size_t offset = 0; offset < n && error == ESP_OK;) {
    const auto count = std::min(n - offset, size_t{SOC_SPI_MAXIMUM_BUFFER_SIZE});
    spi_transaction_t transaction{};
    transaction.length = count * 8;
    transaction.tx_buffer = txBuffer + offset;
    transaction.rx_buffer = rxBuffer + offset;
    error = spi_device_polling_transmit(device, &transaction);
    offset += count;
  }
  gpio_set_level(LORA_PIN_CS, 1);
  return error == ESP_OK ? S::Ok : S::IoError;
}

void Sx1262Radio::logFailure(const char *step, S result, uint8_t status) {
  const int busy = gpio_get_level(LORA_PIN_BUSY);
  uint16_t errors = 0, irqs = 0;
  bool haveErrors = false, haveIrqs = false;
  if (device && !sleeping && !busy) {
    // Read diagnostics even when CmdStatus still contains the failed command.
    const uint8_t errorsCmd = GetDeviceErrors, irqCmd = GetIrqStatus;
    if (exchange(&errorsCmd, 1, 4) == S::Ok) {
      errors = uint16_t(rxBuffer[2] << 8) | rxBuffer[3];
      haveErrors = true;
    }
    if (!gpio_get_level(LORA_PIN_BUSY) && exchange(&irqCmd, 1, 4) == S::Ok) {
      irqs = uint16_t(rxBuffer[2] << 8) | rxBuffer[3];
      haveIrqs = true;
    }
  }
  ESP_LOGE(Tag,
           "%s failed (HAL=%d status=0x%02x CmdStatus=%u BUSY=%d DIO1=%d "
           "DeviceErrors=%s0x%04x IrqFlags=%s0x%04x)",
           step, int(result), status, unsigned((status >> 1) & 7), busy,
           gpio_get_level(LORA_PIN_DIO1), haveErrors ? "" : "unavailable/",
           errors, haveIrqs ? "" : "unavailable/", irqs);
}

S Sx1262Radio::readCommand(const uint8_t *header, size_t headerSize, size_t n) {
  auto s = exchange(header, headerSize, n);
  if (s == S::Ok) {
    lastStatus = rxBuffer[1];
    const auto mode = (lastStatus >> 4) & 7;
    const auto command = (lastStatus >> 1) & 7;
    // CmdStatus can describe the preceding RX timeout, even on a valid IRQ read.
    const bool timeoutIrq = header[0] == GetIrqStatus && n == 4 && command == 3 &&
                            mode >= 2 && mode <= 6 && (rxBuffer[2] & (RadioTimeout >> 8));
    if (!validStatus(lastStatus) && !timeoutIrq)
      s = S::IoError;
  }
  if (s != S::Ok && s != S::NotReady) {
    char step[32];
    std::snprintf(step, sizeof(step), "read opcode 0x%02x", header[0]);
    logFailure(step, s, lastStatus);
  }
  return s;
}

S Sx1262Radio::writeCommand(const uint8_t *header, size_t headerSize,
                           const uint8_t *payload, size_t size, uint32_t settleUs) {
  const uint8_t opcode = header[0];
  auto s = exchange(header, headerSize, headerSize + size, payload);
  const bool startAsync = slotTiming && (opcode == SetTx || opcode == SetRx || opcode == SetCad);
  if (s == S::Ok && opcode != SetSleep && !startAsync) {
    // MISO during a write can only describe the previous command. Read
    // GetStatus after BUSY goes low, including for one-byte commands.
    esp_rom_delay_us(settleUs ? settleUs : 1); // BUSY can assert after NSS rises.
    // Allow an oscillator startup interval if packet parameters hold BUSY
    // during the transition from a completed transmit to receive.
    const uint32_t busyTimeoutUs =
        opcode == 0x8c || opcode == SetTx || opcode == SetRx || opcode == SetCad
            ? slotTimingProfile().wakeup_from_sleep_us : 0;
    s = exchange(&GetStatus, 1, 2, nullptr, busyTimeoutUs);
    if (s == S::Ok) {
      lastStatus = rxBuffer[1];
      const auto mode = (lastStatus >> 4) & 7;
      const bool clearedTimeout = opcode == 0x02 && headerSize == 3 &&
                                  (header[1] & (RadioTimeout >> 8)) &&
                                  ((lastStatus >> 1) & 7) == 3 && (mode == 2 || mode == 3);
      if (!validStatus(lastStatus) && !clearedTimeout)
        s = S::IoError;
    }
  }
  if (s != S::Ok && s != S::NotReady) {
    char step[32];
    std::snprintf(step, sizeof(step), "write opcode 0x%02x", opcode);
    logFailure(step, s, lastStatus);
  }
  return s;
}

S Sx1262Radio::send(std::initializer_list<uint8_t> cmd, uint32_t settleUs) {
  return writeCommand(cmd.begin(), cmd.size(), nullptr, 0, settleUs);
}

S Sx1262Radio::readWord(uint8_t opcode, uint16_t &value) {
  auto s = readCommand(&opcode, 1, 4);
  if (s == S::Ok)
    value = uint16_t(rxBuffer[2] << 8) | rxBuffer[3];
  return s;
}

S Sx1262Radio::verifyDeviceErrors(const char *step, bool allowPowerOnXosc) {
  uint16_t errors = 0;
  auto s = readWord(GetDeviceErrors, errors);
  if (s != S::Ok || !errors)
    return s;
  if (allowPowerOnXosc && errors == XoscStartError) {
    ESP_LOGW(Tag, "%s: clearing oscillator startup DeviceErrors=0x%04x", step, errors);
    s = send({0x07, 0, 0});
    if (s != S::Ok)
      return s;
    s = readWord(GetDeviceErrors, errors);
    if (s != S::Ok || !errors)
      return s;
  }
  ESP_LOGE(Tag, "%s: latched DeviceErrors=0x%04x", step, errors);
  logFailure(step, S::IoError, lastStatus);
  return S::IoError;
}

S Sx1262Radio::clearIrqs(uint16_t flags) {
  return send({0x02, uint8_t(flags >> 8), uint8_t(flags)});
}

S Sx1262Radio::configureTcxo() {
  return send({0x97, LORA_TCXO_VOLTAGE, uint8_t(LORA_TCXO_DELAY_TICKS >> 16),
               uint8_t(LORA_TCXO_DELAY_TICKS >> 8), uint8_t(LORA_TCXO_DELAY_TICKS)});
}

S Sx1262Radio::updateRegister(uint16_t reg, uint8_t mask, uint8_t value) {
  const uint8_t hi = reg >> 8, lo = uint8_t(reg), cmd[] = {0x1d, hi, lo};
  auto s = readCommand(cmd, sizeof(cmd), 5);
  if (s != S::Ok)
    return s;
  return send({0x0d, hi, lo, uint8_t((rxBuffer[4] & ~mask) | (value & mask))});
}

S Sx1262Radio::init() {
  if (bus)
    release();
  auto s = initDevice();
  if (s != S::Ok)
    release();
  else
    initialized = true;
  return s;
}

S Sx1262Radio::initDevice() {
  auto setup = [](const char *step, esp_err_t err) {
    if (err == ESP_OK)
      return true;
    ESP_LOGE(Tag, "%s failed (%s, BUSY=%d)", step, esp_err_to_name(err),
             gpio_get_level(LORA_PIN_BUSY));
    return false;
  };
  gpio_config_t io{};
  io.mode = GPIO_MODE_OUTPUT;
  io.pin_bit_mask = (1ull << LORA_PIN_RST) | (1ull << LORA_PIN_CS);
  if (!setup("reset RESET pin", gpio_reset_pin(LORA_PIN_RST)) ||
      !setup("reset NSS pin", gpio_reset_pin(LORA_PIN_CS)) ||
      !setup("configure RESET and NSS", gpio_config(&io)))
    return S::IoError;
  gpio_set_level(LORA_PIN_RST, 0);
  gpio_set_level(LORA_PIN_CS, 1);
  if constexpr (LORA_PIN_RXSW != GPIO_NUM_NC) {
    io.pin_bit_mask = 1ull << LORA_PIN_RXSW;
    if (!setup("configure RXSW", gpio_config(&io)))
      return S::IoError;
    selectReceivePath(false);
    receiveSwitchConfigured = true;
  }
  io.mode = GPIO_MODE_INPUT;
  io.pin_bit_mask = 1ull << LORA_PIN_BUSY;
  if (!setup("configure BUSY", gpio_config(&io)))
    return S::IoError;
  vTaskDelay(pdMS_TO_TICKS(10) + 1);
  gpio_set_level(LORA_PIN_RST, 1);
  vTaskDelay(pdMS_TO_TICKS(10) + 1);

  spi_bus_config_t cfg{};
  cfg.sclk_io_num = LORA_PIN_SCLK;
  cfg.mosi_io_num = LORA_PIN_MOSI;
  cfg.miso_io_num = LORA_PIN_MISO;
  cfg.quadwp_io_num = cfg.quadhd_io_num = cfg.data4_io_num = cfg.data5_io_num =
      cfg.data6_io_num = cfg.data7_io_num = -1;
  cfg.max_transfer_sz = SOC_SPI_MAXIMUM_BUFFER_SIZE;
  if (!setup("initialize SPI bus",
             spi_bus_initialize(LORA_SPI_HOST, &cfg, SPI_DMA_DISABLED)))
    return S::IoError;
  bus = true;
  spi_device_interface_config_t dev{};
  dev.clock_speed_hz = LORA_SPI_CLOCK_HZ;
  dev.spics_io_num = -1; // NSS must be driven independently for warm wakeup.
  dev.queue_size = 1;
  if (!setup("add SPI device", spi_bus_add_device(LORA_SPI_HOST, &dev, &device)))
    return S::IoError;

  // A warm ESP reset can leave the separately powered radio in RX or sleep.
  // Wake it on NSS if BUSY prevents the first SPI command, then establish RC standby.
  auto s = waitReady();
  if (s == S::Timeout) {
    sleeping = true;
    s = wake();
  }
  if (s != S::Ok || (s = standby()) != S::Ok)
    return s;
  if (((lastStatus >> 4) & 7) != 2) {
    logFailure("startup STDBY_RC probe", S::IoError, lastStatus);
    return S::IoError;
  }
  if ((s = verifyDeviceErrors("startup STDBY_RC probe", true)) != S::Ok ||
      (s = send({0x96, 1})) != S::Ok ||
      (s = configureTcxo()) != S::Ok ||
      (s = send({0x89, 0x7f})) != S::Ok ||
      (s = verifyDeviceErrors("startup calibration", true)) != S::Ok ||
      (s = send({0x80, 1}, TcxoStartupUs)) != S::Ok ||
      (s = verifyDeviceErrors("TCXO startup")) != S::Ok ||
      (s = send({0x80, 0})) != S::Ok ||
      (s = send({0x9d, 1})) != S::Ok ||
      (s = send({0x95, 4, 7, 0, 1})) != S::Ok ||
      (s = updateRegister(0x08d8, 0x1e, 0x1e)) != S::Ok || // SX1262 PA clamp
      (s = send({0x8f, 0, 0})) != S::Ok ||
      (s = configureLoRa(config)) != S::Ok ||
      (s = setTxPower(14)) != S::Ok)
    return s;

  const uint8_t typeCmd = 0x11;
  s = readCommand(&typeCmd, 1, 3);
  if (s != S::Ok)
    return s;
  if (rxBuffer[2] != 1) {
    logFailure("verify LoRa packet type", S::IoError, lastStatus);
    return S::IoError;
  }

  if ((s = clearIrqs()) != S::Ok ||
      (s = send({0x08, 3, 0xe3, 2, 0xe3, 0, 0, 0, 0})) != S::Ok)
    return s;
  attached = attachEdge(LORA_PIN_DIO1, false, edge, this);
  if (!attached) {
    logFailure("attach DIO1 IRQ", S::IoError, lastStatus);
    return S::IoError;
  }
  ESP_LOGI(Tag, "Ready at %d Hz SPI, status=0x%02x, BUSY=%d, DIO1=%d",
           LORA_SPI_CLOCK_HZ, lastStatus, gpio_get_level(LORA_PIN_BUSY),
           gpio_get_level(LORA_PIN_DIO1));
  return S::Ok;
}

S Sx1262Radio::configureLoRa(const LoRaConfig &c) {
  const uint8_t bw = c.bandwidth_hz == 125000   ? 4
                     : c.bandwidth_hz == 250000 ? 5
                     : c.bandwidth_hz == 500000 ? 6
                                                : 0;
  if (!bw || c.sf < 5 || c.sf > 12 || c.coding_rate < 1 || c.coding_rate > 4 ||
      c.preamble_symbols < 4 || c.frequency_hz < 902000000 ||
      c.frequency_hz > 928000000)
    return S::Invalid;
  auto s = standby();
  if (s != S::Ok || (s = send({0x8a, 1})) != S::Ok)
    return s;
  // All supported frequencies use the same image-calibration band. The first
  // configuration runs during init, before the tighter slot BUSY timeout.
  if (!imageCalibrated) {
    if ((s = send({0x98, 0xe1, 0xe9})) != S::Ok ||
        (s = verifyDeviceErrors("LoRa image calibration")) != S::Ok)
      return s;
    imageCalibrated = true;
  }
  const auto word = (uint64_t(c.frequency_hz) << 25) / 32000000;
  if ((s = send({0x86, uint8_t(word >> 24), uint8_t(word >> 16),
                 uint8_t(word >> 8), uint8_t(word)})) != S::Ok ||
      (s = send({0x8b, c.sf, bw, c.coding_rate,
                 uint8_t((1u << c.sf) * 1000u >= 16 * c.bandwidth_hz)})) != S::Ok ||
      (s = send({0x0d, 0x07, 0x40, uint8_t(c.sync_word >> 8),
                 uint8_t(c.sync_word)})) != S::Ok)
    return s;
  // Semtech modulation-quality and standard-IQ polarity workarounds.
  if ((s = updateRegister(0x0889, 4, bw == 6 ? 0 : 4)) != S::Ok ||
      (s = updateRegister(0x0736, 4, 4)) != S::Ok)
    return s;
  s = packetParams(c, 255);
  if (s == S::Ok)
    config = c;
  return s;
}

S Sx1262Radio::packetParams(const LoRaConfig &c, uint8_t n) {
  const uint8_t command[]{0x8c, uint8_t(c.preamble_symbols >> 8), uint8_t(c.preamble_symbols),
                          0, n, 1, 0};
  if (packetParamsValid && std::memcmp(packetParamsCache, command + 1, sizeof(packetParamsCache)) == 0)
    return S::Ok;
  const auto status = writeCommand(command, sizeof(command), nullptr, 0);
  packetParamsValid = status == S::Ok;
  if (packetParamsValid)
    std::memcpy(packetParamsCache, command + 1, sizeof(packetParamsCache));
  return status;
}

S Sx1262Radio::setTxPower(int8_t dbm) {
  if (dbm < -9 || dbm > 22)
    return S::Invalid;
  auto s = standby();
  return s == S::Ok ? send({0x8e, uint8_t(dbm), 4}) : s;
}

S Sx1262Radio::wake() {
  // Keep NSS low from the wake edge through the first command.
  gpio_set_level(LORA_PIN_CS, 0);
  esp_rom_delay_us(150);
  auto s = waitReady(initialized ? slotTimingProfile().wakeup_from_sleep_us : InitBusyTimeoutUs);
  if (s == S::Ok) {
    txBuffer[0] = GetStatus;
    txBuffer[1] = 0;
    spi_transaction_t t{};
    t.length = 16;
    t.tx_buffer = txBuffer;
    t.rx_buffer = rxBuffer;
    if (spi_device_polling_transmit(device, &t) != ESP_OK)
      s = S::IoError;
  }
  gpio_set_level(LORA_PIN_CS, 1);
  esp_rom_delay_us(1);
  if (s != S::Ok) {
    logFailure("warm wakeup", s, lastStatus);
    return s;
  }
  sleeping = false;
  return S::Ok;
}

S Sx1262Radio::recover() {
  recoveryPending = false;
  auto status = init(); // initDevice reapplies the cached LoRa configuration.
  if (status == S::Ok)
    status = enableSlotTiming();
  recoveryPending = status != S::Ok;
  // A reset crosses the current radio window. Resume on the next window.
  return status == S::Ok ? S::Timeout : status;
}

S Sx1262Radio::enableSlotTiming() {
  auto s = send({0x93, 0x30}); // STDBY_XOSC after TX or RX
  if (s == S::Ok) {
    s = send({0x80, 1}, TcxoStartupUs);
    if (s == S::Ok)
      s = verifyDeviceErrors("slot standby oscillator");
    if (s == S::Ok)
      slotTiming = inStandby = true;
  }
  return s;
}

S Sx1262Radio::standby() {
  txPrepared = false;
  if (recoveryPending)
    return recover();
  if (inStandby)
    return S::Ok;
  const bool waking = sleeping;
  if (waking) {
    packetParamsValid = false;
    auto s = wake();
    if (s != S::Ok)
      return slotTiming && s == S::Timeout ? recover() : s;
  }
  const bool startXosc = slotTiming && !waking;
  auto s = send({0x80, uint8_t(startXosc)}, startXosc ? TcxoStartupUs : 0);
  if (s == S::Ok && waking) {
    s = configureTcxo();
    if (s == S::Ok)
      s = updateRegister(0x08d8, 0x1e, 0x1e);
    if (s == S::Ok)
      s = updateRegister(0x0889, 4, config.bandwidth_hz == 500000 ? 0 : 4);
    if (s == S::Ok)
      s = updateRegister(0x0736, 4, 4);
    if (s == S::Ok && slotTiming) {
      s = send({0x80, 1}, TcxoStartupUs);
      if (s == S::Ok && ((lastStatus >> 4) & 7) == 3)
        s = verifyDeviceErrors("wake standby oscillator", true);
      else if (s == S::Ok)
        s = S::IoError;
    }
  }
  if (s == S::Ok) {
    inStandby = true;
    continuousRx = cadRx = false;
    selectReceivePath(false);
  }
  return s;
}

S Sx1262Radio::start(uint8_t op, uint32_t ticks, bool continuous) {
  auto s = clearIrqs();
  if (s != S::Ok)
    return s;

  selectReceivePath(op == SetRx || op == SetCad);
  inStandby = false;
  s = op == SetCad
          ? send({SetCad})
          : send({op, uint8_t(ticks >> 16), uint8_t(ticks >> 8), uint8_t(ticks)});
  if (s == S::Ok && !slotTiming) {
    const char *step = op == SetTx ? "SetTx" : op == SetRx ? "SetRx" : "SetCad";
    s = verifyDeviceErrors(step);
  }
  if (s == S::Ok) {
    continuousRx = continuous;
  } else {
    selectReceivePath(false);
    if (!gpio_get_level(LORA_PIN_BUSY))
      (void)standby();
  }
  return s;
}

S Sx1262Radio::startTransmitAsync(const uint8_t *data, size_t n, uint32_t us) {
  if (timeoutTicks(us) > MaxTimeoutTicks)
    return S::Invalid;
  const auto s = prepareTransmit(data, n);
  return s == S::Ok ? launchTransmit(us) : s;
}

S Sx1262Radio::prepareTransmit(const uint8_t *data, size_t n) {
  if (!data || !n || n > 255)
    return S::Invalid;
  auto s = standby();
  if (s == S::Ok)
    s = packetParams(config, uint8_t(n));
  if (s == S::Ok) {
    const uint8_t writeBuffer[] = {0x0e, 0};
    s = writeCommand(writeBuffer, sizeof(writeBuffer), data, n);
  }
  txPrepared = s == S::Ok;
  return s;
}

S Sx1262Radio::launchTransmit(uint32_t timeoutUs) {
  const auto ticks = timeoutTicks(timeoutUs);
  if (ticks > MaxTimeoutTicks)
    return S::Invalid;
  if (!txPrepared)
    return S::NotReady;
  txPrepared = false;
  return start(SetTx, ticks, false);
}

S Sx1262Radio::startReceiveAsync(uint32_t us) {
  const auto ticks = timeoutTicks(us);
  if (ticks > MaxTimeoutTicks)
    return S::Invalid;
  if (!us && continuousRx)
    return S::Ok;
  auto s = standby();
  if (s == S::Ok)
    s = packetParams(config, 255);
  return s == S::Ok ? start(SetRx, us ? ticks : 0xffffff, !us) : s;
}

S Sx1262Radio::readPacket(uint8_t *data, size_t capacity, RadioPacket &packet) {
  const uint8_t getBufferStatus = 0x13;
  auto s = readCommand(&getBufferStatus, 1, 4);
  if (s != S::Ok)
    return s;
  const size_t n = rxBuffer[2];
  if (!data || n > capacity)
    return S::Invalid;
  const uint8_t readBuffer[] = {0x1e, rxBuffer[3]};
  s = readCommand(readBuffer, sizeof(readBuffer), n + 3);
  if (s != S::Ok)
    return s;
  std::memcpy(data, rxBuffer + 3, n);
  const uint8_t getPacketStatus = 0x14;
  s = readCommand(&getPacketStatus, 1, 5);
  if (s == S::Ok)
    packet = {n, -rxBuffer[2] / 2.f, int8_t(rxBuffer[3]) / 4.f};
  return s;
}

S Sx1262Radio::readEvent(uint16_t &flags) {
  flags = 0;
  if (sleeping)
    return S::Ok; // The next window clears IRQs before starting an operation.
  auto s = readWord(GetIrqStatus, flags);
  if (s != S::Ok || !flags)
    return s;
  if (flags & RadioTimeout)
    continuousRx = false;
  const bool cadExited = (flags & CadDone) && (!cadRx || !(flags & CadDetected));
  if (cadExited || (flags & RadioTimeout) ||
      (!continuousRx && (flags & (RxDone | HeaderError | CrcError)))) {
    cadRx = false;
    selectReceivePath(false);
  }

  s = clearIrqs(flags);
  if (s == S::Ok && (cadExited || (flags & (TxDone | RadioTimeout)) ||
                      (!continuousRx && (flags & (RxDone | HeaderError | CrcError)))))
    inStandby = !cadExited && !(flags & (HeaderError | CrcError)) &&
                (!slotTiming || ((lastStatus >> 4) & 7) == 3);
  if (s == S::Ok && (flags & TxDone))
    s = verifyDeviceErrors("TxDone");
  return s;
}

S Sx1262Radio::setPreambleSymbols(uint16_t symbols) {
  if (symbols < 8)
    return S::Invalid;
  config.preamble_symbols = symbols;
  return S::Ok;
}

S Sx1262Radio::startCadRx(uint32_t timeoutUs) {
  constexpr uint8_t peaks[] = {18, 19, 22, 22, 23, 24, 25, 28};
  const uint8_t symbol_count = config.sf == 11 ? 2 : 1; // Four symbols at SF11 per Semtech AN1200.48.
  const auto ticks = timeoutTicks(timeoutUs);
  if (!ticks || ticks > MaxTimeoutTicks)
    return S::Invalid;
  auto s = standby();
  if (s == S::Ok)
    s = packetParams(config, 255);
  if (s == S::Ok)
    s = send({0x88, symbol_count, peaks[config.sf - 5], 10, 1,
              uint8_t(ticks >> 16), uint8_t(ticks >> 8), uint8_t(ticks)});
  if (s == S::Ok)
    s = start(SetCad, 0, false);
  cadRx = s == S::Ok;
  return s;
}

S Sx1262Radio::startCad() {
  constexpr uint8_t peaks[] = {18, 19, 22, 22, 23, 24, 25, 28};
  const uint8_t symbol_count = config.sf == 11 ? 2 : 1;
  const bool hadPreparedTx = txPrepared;
  auto s = standby();
  if (s == S::Ok)
    s = send({0x88, symbol_count, peaks[config.sf - 5], 10, 0, 0, 0, 0});
  if (s == S::Ok)
    s = start(SetCad, 0, false);
  txPrepared = s == S::Ok && hadPreparedTx;
  return s;
}

S Sx1262Radio::sleep() {
  if (sleeping)
    return S::Ok;
  auto s = standby();
  if (s == S::Ok)
    s = clearIrqs();
  if (s == S::Ok)
    s = send({SetSleep, 4});
  if (s == S::Ok) {
    inStandby = false;
    esp_rom_delay_us(500); // Warm-start retention is still being saved.
    if (!gpio_get_level(LORA_PIN_BUSY)) {
      logFailure("SetSleep did not assert BUSY", S::IoError, lastStatus);
      return S::IoError;
    }
    sleeping = true;
  }
  return s;
}
} // namespace wk

