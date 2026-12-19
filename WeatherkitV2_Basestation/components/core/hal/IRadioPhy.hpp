#pragma once
#include <cstddef>
#include <cstdint>
namespace wk {
enum class PhyStatus { Ok, Invalid, NotReady, Timeout, IoError };
struct LoRaConfig {
  uint32_t frequency_hz = 915000000, bandwidth_hz = 500000;
  uint16_t preamble_symbols = 8;
  uint8_t sf = 7, coding_rate = 1;
  uint16_t sync_word = 0x1424;
};
struct RadioTimingProfile {
  uint32_t wakeup_from_sleep_us, tx_prep_us, rx_prep_us, tx_rx_turnaround_us;
  // Budget for one SPI frame, excluding the wait for radio BUSY.
  uint32_t max_spi_op_us;
};
struct RadioPacket {
  size_t size;
  float rssi_dbm, snr_db;
};
using IrqCallback = void (*)(); // ISR context. Notify a task, then call
                                // readEvent in task context.
struct IRadioPhy {
  virtual ~IRadioPhy() = default;
  [[nodiscard]] virtual PhyStatus init() = 0;
  [[nodiscard]] virtual PhyStatus configureLoRa(const LoRaConfig &) = 0;
  [[nodiscard]] virtual PhyStatus setTxPower(int8_t) = 0;
  [[nodiscard]] virtual PhyStatus standby() = 0;
  [[nodiscard]] virtual PhyStatus startTransmitAsync(const uint8_t *, size_t,
                                                     uint32_t timeout_us) = 0;
  [[nodiscard]] virtual PhyStatus startReceiveAsync(uint32_t timeout_us) = 0;
  [[nodiscard]] virtual PhyStatus readPacket(uint8_t *, size_t,
                                             RadioPacket &) = 0;
  [[nodiscard]] virtual PhyStatus readEvent(uint16_t &irq_flags) = 0;
  [[nodiscard]] virtual PhyStatus startCad() = 0;
  [[nodiscard]] virtual PhyStatus sleep() = 0;
  [[nodiscard]] virtual RadioTimingProfile getTimingProfile() const = 0;
  virtual void setIrqCallback(IrqCallback) = 0;
};
} // namespace wk
