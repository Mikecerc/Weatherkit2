#pragma once
#include "board_pins.hpp"
#include "hal/IRadioPhy.hpp"
#include <atomic>
#include <initializer_list>
namespace wk {
// One task owns the radio and its SPI buffers. The GPIO ISR only notifies it.
class Sx1262Radio final : public IRadioPhy {
  static constexpr size_t MaxFrame = 258;
  static constexpr uint32_t InitBusyTimeoutUs = 25000;
  static constexpr uint32_t RuntimeBusyTimeoutUs = 2000;
  static constexpr uint32_t TcxoStartupUs = pins::LORA_TCXO_DELAY_TICKS * 1000 / 64;
  spi_device_handle_t device = nullptr;
  uint8_t txBuffer[MaxFrame]{}, rxBuffer[MaxFrame]{};
  bool bus = false, attached = false, sleeping = false;
  bool receiveSwitchConfigured = false, continuousRx = false, cadRx = false;
  bool initialized = false, slotTiming = false, inStandby = false;
  bool imageCalibrated = false, packetParamsValid = false, txPrepared = false;
  bool recoveryPending = false;
  uint8_t packetParamsCache[6]{};
  uint8_t lastStatus = 0;
  LoRaConfig config{};
  std::atomic<IrqCallback> callback{nullptr};
  static void IRAM_ATTR edge(void *);
  void release();
  PhyStatus initDevice();
  PhyStatus waitReady(uint32_t timeoutUs = 0) const;
  PhyStatus exchange(const uint8_t *, size_t, size_t, const uint8_t * = nullptr,
                     uint32_t busyTimeoutUs = 0);
  PhyStatus readCommand(const uint8_t *, size_t, size_t);
  PhyStatus writeCommand(const uint8_t *, size_t, const uint8_t * = nullptr,
                         size_t = 0, uint32_t settleUs = 0);
  PhyStatus send(std::initializer_list<uint8_t>, uint32_t settleUs = 0);
  PhyStatus readWord(uint8_t, uint16_t &);
  PhyStatus verifyDeviceErrors(const char *, bool = false);
  PhyStatus configureTcxo();
  void logFailure(const char *, PhyStatus, uint8_t status);
  PhyStatus wake();
  PhyStatus recover();
  PhyStatus clearIrqs(uint16_t = 0x03ff);
  PhyStatus updateRegister(uint16_t, uint8_t, uint8_t);
  PhyStatus packetParams(const LoRaConfig &, uint8_t);
  PhyStatus start(uint8_t, uint32_t, bool);

public:
  ~Sx1262Radio() override;
  PhyStatus init() override;
  PhyStatus configureLoRa(const LoRaConfig &) override;
  PhyStatus enableSlotTiming();
  PhyStatus setTxPower(int8_t) override;
  PhyStatus standby() override;
  PhyStatus startTransmitAsync(const uint8_t *, size_t, uint32_t) override;
  PhyStatus startReceiveAsync(uint32_t) override;
  PhyStatus readPacket(uint8_t *, size_t, RadioPacket &) override;
  PhyStatus readEvent(uint16_t &) override;
  PhyStatus startCad() override;
  PhyStatus startCadRx(uint32_t timeoutUs);
  PhyStatus prepareTransmit(const uint8_t *data, size_t count);
  PhyStatus launchTransmit(uint32_t timeoutUs);
  PhyStatus setPreambleSymbols(uint16_t symbols);
  PhyStatus sleep() override;
  static constexpr RadioTimingProfile slotTimingProfile() {
    // Allow 2 ms after the TCXO delay to wake and restore the LoRa registers.
    return {TcxoStartupUs + 2000, 2000, 1500, 1500, 2000};
  }
  RadioTimingProfile getTimingProfile() const override { return slotTimingProfile(); }
  void setIrqCallback(IrqCallback cb) override { callback.store(cb); }
};
} // namespace wk
