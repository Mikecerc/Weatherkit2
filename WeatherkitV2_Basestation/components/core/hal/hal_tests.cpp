#include "IRadioPhy.hpp"
#include "LoRaTestPacket.hpp"
#include "Ubx.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>
namespace wk {
namespace {
class LoopbackRadio final : public IRadioPhy {
  bool ready = false;
  std::vector<uint8_t> packet;
  uint16_t event = 0;
  IrqCallback irq = nullptr;

public:
  PhyStatus init() override {
    ready = true;
    return PhyStatus::Ok;
  }
  PhyStatus configureLoRa(const LoRaConfig &) override { return standby(); }
  PhyStatus setTxPower(int8_t) override { return standby(); }
  PhyStatus standby() override {
    return ready ? PhyStatus::Ok : PhyStatus::NotReady;
  }
  PhyStatus startTransmitAsync(const uint8_t *data, size_t n,
                               uint32_t) override {
    if (!ready)
      return PhyStatus::NotReady;
    if (!data || !n || n > 255)
      return PhyStatus::Invalid;
    packet.assign(data, data + n);
    event = 1;
    if (irq)
      irq();
    return PhyStatus::Ok;
  }
  PhyStatus startReceiveAsync(uint32_t) override { return standby(); }
  PhyStatus readPacket(uint8_t *out, size_t size, RadioPacket &meta) override {
    if (!out || size < packet.size())
      return PhyStatus::Invalid;
    std::copy(packet.begin(), packet.end(), out);
    meta = {packet.size(), -72, 8};
    return PhyStatus::Ok;
  }
  PhyStatus readEvent(uint16_t &out) override {
    out = event;
    event = 0;
    return PhyStatus::Ok;
  }
  PhyStatus startCad() override { return standby(); }
  PhyStatus sleep() override {
    ready = false;
    return PhyStatus::Ok;
  }
  RadioTimingProfile getTimingProfile() const override {
    return {6000, 2000, 2000, 2000, 2000};
  }
  void setIrqCallback(IrqCallback cb) override { irq = cb; }
};
} // namespace
void testHal() {
  auto require = [](bool ok) {
    if (!ok)
      throw std::runtime_error("HAL contract or UBX fixture failed");
  };
  Fletcher8 sum;
  for (auto v : {1, 7, 92, 0})
    sum.add(v);
  require(sum.a == 100 && sum.b == 209); // 1 + 8 + 100 + 100
  std::array<uint8_t, 100> frame{0xb5, 0x62, 1, 7, 92, 0};
  auto p = frame.data() + 6;
  p[4] = 0xe8;
  p[5] = 7;
  p[6] = 1;
  p[7] = 1;
  p[11] = 3;
  p[20] = 3;
  p[21] = 1;
  p[23] = 12;
  p[12] = 50;
  auto set = [&](int i, int32_t n) {
    for (int k = 0; k < 4; k++)
      p[i + k] = uint32_t(n) >> (8 * k);
  };
  set(24, -836875000);
  set(28, 430125000);
  set(36, 250500);
  set(40, 1800);
  sum = {};
  for (size_t i = 2; i < 98; i++)
    sum.add(frame[i]);
  frame[98] = sum.a;
  frame[99] = sum.b;
  UbxParser parser;
  GpsFix fix;
  frame[99] ^= 1;
  for (auto b : frame)
    require(!parser.feed(b));
  require(!parser.fix(fix));
  frame[99] ^= 1;
  unsigned got = 0;
  for (auto b : frame)
    got += parser.feed(b);
  require(got == 1 && parser.fix(fix) && fix.valid && fix.num_sv == 12 &&
          fix.fix_type == 3 && fix.utc_timestamp_s == 1704067200 &&
          fix.time_acc_ns == 50 && fix.horizontal_accuracy_mm == 1800);
  require(std::abs(fix.lon + 83.6875) < 1e-8 &&
          std::abs(fix.lat - 43.0125) < 1e-8 && fix.altitude_m == 250.5);

  auto feedDiagnostic = [&](uint8_t cls, uint8_t id, const auto &payload,
                            bool corrupt = false) {
    const uint8_t header[]{cls, id, uint8_t(payload.size()),
                          uint8_t(payload.size() >> 8)};
    Fletcher8 checksum;
    require(!parser.feed(0xb5) && !parser.feed(0x62));
    for (auto bytes : {std::pair{header, sizeof(header)},
                       std::pair{payload.data(), payload.size()}}) {
      for (size_t i = 0; i < bytes.second; ++i) {
        checksum.add(bytes.first[i]);
        require(!parser.feed(bytes.first[i]));
      }
    }
    require(!parser.feed(checksum.a) && !parser.feed(checksum.b ^ corrupt));
  };
  std::array<uint8_t, 8 + 12 * 30> satellites{};
  satellites[4] = 1;
  satellites[5] = 30;
  satellites[10] = 20;
  satellites[16] = 2; // Acquired signal, but no code lock.
  satellites[10 + 12 * 29] = 39;
  satellites[16 + 12 * 29] = 5;
  feedDiagnostic(1, 0x35, satellites);
  require(parser.signal_frames == 1 && parser.signals.reported == 30 &&
          parser.signals.tracked == 1 && parser.signals.strongest_cno == 39);
  satellites[5] = 31; // Payload length disagrees with the record count.
  feedDiagnostic(1, 0x35, satellites);
  require(parser.signal_frames == 1);
  std::array<uint8_t, 28> rf{};
  rf[1] = 1;
  rf[6] = 2;
  rf[7] = 1;
  rf[16] = 0x34;
  rf[17] = 0x12;
  rf[18] = 0x10;
  rf[19] = 0x01;
  rf[20] = 7;
  feedDiagnostic(0x0a, 0x38, rf, true);
  require(parser.rf_frames == 0);
  feedDiagnostic(0x0a, 0x38, rf);
  require(parser.rf_frames == 1 && parser.rf.noise == 0x1234 &&
          parser.rf.agc == 0x110 && parser.rf.antenna == 2 &&
          parser.rf.antenna_power == 1 && parser.rf.interference == 7 &&
          parser.nav_frames == 1);

  std::unique_ptr<IRadioPhy> radio = std::make_unique<LoopbackRadio>();
  static int edges;
  edges = 0;
  radio->setIrqCallback([] { ++edges; });
  uint8_t data[] = {9, 8}, out[2]{};
  RadioPacket meta{};
  uint16_t flags{};
  require(radio->standby() == PhyStatus::NotReady &&
          radio->init() == PhyStatus::Ok);
  require(radio->configureLoRa({}) == PhyStatus::Ok &&
          radio->setTxPower(14) == PhyStatus::Ok);
  require(radio->startTransmitAsync(data, 2, 1000) == PhyStatus::Ok &&
          edges == 1 && radio->readEvent(flags) == PhyStatus::Ok && flags == 1);
  require(radio->startReceiveAsync(2000) == PhyStatus::Ok &&
          radio->readPacket(out, 2, meta) == PhyStatus::Ok && meta.size == 2 &&
          !std::memcmp(out, data, 2));
  require(radio->startCad() == PhyStatus::Ok &&
          radio->getTimingProfile().max_spi_op_us <= 3000 &&
          radio->sleep() == PhyStatus::Ok);

  LoRaTestPacket pkt{};
  pkt.flags = LoRaTestPacket::kFlagTempValid | LoRaTestPacket::kFlagHumidityValid |
              LoRaTestPacket::kFlagGpsOnline | LoRaTestPacket::kFlagGpsPosValid |
              LoRaTestPacket::kFlagGpsNavFresh | LoRaTestPacket::kFlagGpsPpsActive |
              LoRaTestPacket::kFlagGpsSatValid | LoRaTestPacket::kFlagPressureValid;
  pkt.stationId = 2;
  pkt.sequence = 77;
  pkt.txPowerDbm = 14;
  pkt.tempCentiC = -1234;
  pkt.humidityCentiPct = 6543;
  pkt.pressurePa = 101325;
  pkt.gpsFixType = 3;
  pkt.gpsSatsUsed = 8;
  pkt.gpsSatsTracked = 11;
  pkt.gpsSatsVisible = 15;
  pkt.gpsStrongestCno = 42;
  pkt.gpsLatE7 = 430125000;
  pkt.gpsLonE7 = -836875000;
  pkt.gpsAltMslMm = -1500;
  pkt.gpsHAccMm = 1850;
  pkt.gpsNavFrames = 123;
  pkt.gpsPpsCount = 121;
  pkt.gpsVAccMm = 5600;
  pkt.gpsPDopCenti = 250;
  pkt.gpsValidityFlags = 1;
  std::array<uint8_t, LoRaTestPacket::kEncodedSize> encoded{};
  encodeLoRaTestPacket(pkt, encoded);
  require(encoded[0] == 'W' && encoded[1] == 'T' && encoded[2] == LoRaTestPacket::kVersion);
  LoRaTestPacket decoded{};
  require(decodeLoRaTestPacket(encoded.data(), encoded.size(), decoded));
  require(decoded.flags == pkt.flags && decoded.stationId == 2 &&
          decoded.sequence == 77 && decoded.txPowerDbm == 14 &&
          decoded.tempCentiC == -1234 && decoded.humidityCentiPct == 6543 &&
          decoded.pressurePa == 101325 && decoded.gpsFixType == 3 &&
          decoded.gpsSatsUsed == 8 && decoded.gpsSatsTracked == 11 &&
          decoded.gpsSatsVisible == 15 && decoded.gpsStrongestCno == 42 &&
          decoded.gpsLatE7 == 430125000 && decoded.gpsLonE7 == -836875000 &&
          decoded.gpsAltMslMm == -1500 && decoded.gpsHAccMm == 1900 &&
          decoded.gpsNavFrames == 123 && decoded.gpsPpsCount == 121 &&
          decoded.gpsDiagnosticsAvailable && decoded.gpsVAccMm == 5600 &&
          decoded.gpsPDopCenti == 250 && decoded.gpsValidityFlags == 1);
  require(!decodeLoRaTestPacket(encoded.data(), encoded.size() - 1, decoded));
  std::array<uint8_t, LoRaTestPacket::kLegacyEncodedSize> legacy{};
  legacy[0] = 'W';
  legacy[1] = 'T';
  legacy[2] = 1;
  legacy[3] = LoRaTestPacket::kFlagGpsNavFresh;
  legacy[36] = 0x3a;
  legacy[37] = 0x07;
  require(decodeLoRaTestPacket(legacy.data(), legacy.size(), decoded));
  require(!decoded.gpsDiagnosticsAvailable && decoded.gpsHAccMm == 1850);
  encoded[0] = 'X';
  require(!decodeLoRaTestPacket(encoded.data(), encoded.size(), decoded));
}
} // namespace wk
