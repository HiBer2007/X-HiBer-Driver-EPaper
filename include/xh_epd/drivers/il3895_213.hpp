#ifndef XH_EPD_DRIVERS_IL3895_213_HPP
#define XH_EPD_DRIVERS_IL3895_213_HPP

#include <cstdint>

#include "xh_epd/core.hpp"

namespace XH {
namespace EPD {
inline namespace v2 {

/**
 * Legacy 2.13" 122x250 IL3895 / LI3895 monochrome e-paper driver.
 *
 * The controller has a single bit plane (RAM 0x24) whose bits read back as
 * 1 = white and 0 = black, while this driver's row input follows the common
 * 1 = ink convention.  Primary rows are therefore stored bit-inverted.
 * There is no red/colour plane: Red, Yellow and BitmapLayer::Accent are
 * rejected with XH_STATUS_NOT_SUPPORT.
 *
 * The panel scans with a decrementing Y address: the window is 0x45
 * {start 249, end 0} and the address counter is homed to (0, 249), so the
 * first streamed row lands at RAM row 249 and each following row at
 * row - 1.  BUSY is active high.
 *
 * Update power model: Init() and the first layer write power the panel's
 * analog section on (0x22 = 0xC0, 0x20).  A full update (0xC4) powers it off
 * again, so the next BeginLayer()/Clear() re-runs the power-on sequence
 * before touching the RAM window.  DeepSleep() enters deep sleep 2
 * (0x10 = 0x01) and requires Init() before the next use.
 *
 * Life cycle: Init() -> [Clear / Primary layer writes / Refresh / Commit] ->
 * DeepSleep().  Any operation that talks to the panel requires
 * Inited() && !Asleep() and returns XH_STATUS_STATE_ERR otherwise.
 */
class Il3895Mono213 {
 public:
  struct Config {
    BusConfig bus;
    uint32_t refresh_timeout_ms = 4000u;
  };

  /** Preset with the default 4000 ms full-update timeout. */
  static Config MakeConfig(const BusConfig &bus) {
    Config config;
    config.bus = bus;
    return config;
  }

  explicit Il3895Mono213(const Config &config) : cfg_(config), bus_(config.bus) {}
  explicit Il3895Mono213(const BusConfig &bus) : Il3895Mono213(MakeConfig(bus)) {}

  /**
   * Configure the bus pins, reset the controller, load the waveform and
   * power the panel on.  Also serves as wake-up after DeepSleep() and as
   * error recovery: any layer that is still open is abandoned because the
   * hardware reset ends its data stream.
   */
  XH_Status Init() {
    inited_ = false;
    asleep_ = false;
    powered_ = false;
    layer_open_ = false;
    rows_written_ = 0u;

    XH_Status s = bus_.Init();
    if (s == XH_STATUS_OK) {
      s = bus_.HardwareReset(kResetPreMs, kResetLowMs, kResetPostMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      const uint8_t driver_output[3] = {0xF9u, 0x00u, 0x00u};  // 249 = 250 lines - 1.
      s = bus_.WriteCommandData(0x01u, driver_output, 3u);
    }
    if (s == XH_STATUS_OK) {
      const uint8_t booster_start[3] = {0xD7u, 0xD6u, 0x9Du};
      s = bus_.WriteCommandData(0x0Cu, booster_start, 3u);
    }
    if (s == XH_STATUS_OK) {
      const uint8_t vcom_interval = 0xA8u;
      s = bus_.WriteCommandData(0x2Cu, &vcom_interval, 1u);
    }
    if (s == XH_STATUS_OK) {
      const uint8_t dummy_line = 0x1Au;
      s = bus_.WriteCommandByte(0x3Au, dummy_line);
    }
    if (s == XH_STATUS_OK) {
      const uint8_t gate_scan_start = 0x08u;
      s = bus_.WriteCommandByte(0x3Bu, gate_scan_start);
    }
    if (s == XH_STATUS_OK) {
      static const uint8_t kWaveform[29] = {
          0x22u, 0x55u, 0xAAu, 0x55u, 0xAAu, 0x55u, 0xAAu, 0x11u,
          0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
          0x1Eu, 0x1Eu, 0x1Eu, 0x1Eu, 0x1Eu, 0x1Eu, 0x1Eu, 0x1Eu,
          0x01u, 0x00u, 0x00u, 0x00u, 0x00u,
      };
      s = bus_.WriteCommandData(0x32u, kWaveform, static_cast<uint32_t>(sizeof(kWaveform)));
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandByte(0x22u, 0xC0u);  // Power on.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x20u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitBusyCycle(true, kPowerAssertMs, kPowerReleaseMs);
    }
    if (s == XH_STATUS_OK) {
      powered_ = true;
      s = SetAddressWindow();
    }
    if (s == XH_STATUS_OK) {
      inited_ = true;
    } else {
      powered_ = false;
    }
    return s;
  }

  /**
   * Fill the single bit plane with White or Black and optionally start a
   * full update.  Red and Yellow are rejected with NOT_SUPPORT.
   */
  XH_Status Clear(InkColor color, bool refresh = false) {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    uint8_t value = 0u;
    if (color == InkColor::White) {
      value = 0xFFu;
    } else if (color == InkColor::Black) {
      value = 0x00u;
    } else {
      return XH_STATUS_NOT_SUPPORT;
    }
    XH_Status s = EnsurePowered();
    if (s == XH_STATUS_OK) {
      s = SetAddressWindow();
    }
    if (s == XH_STATUS_OK) {
      s = bus_.BeginStream(0x24u);
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    s = StreamFilled(kRamWidthBytes * kHeight, value);
    const XH_Status end = bus_.EndStream();
    if (s != XH_STATUS_OK) {
      return s;
    }
    if (end != XH_STATUS_OK) {
      return end;
    }
    if (refresh) {
      return Refresh();
    }
    return XH_STATUS_OK;
  }

  /**
   * Open the monochrome RAM data stream.  Only BitmapLayer::Primary is
   * supported; BitmapLayer::Accent (and unknown values) yields NOT_SUPPORT.
   * The panel is powered on and the address window/counter are re-homed if
   * the previous update powered it off.
   */
  XH_Status BeginLayer(BitmapLayer layer) {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    if (layer != BitmapLayer::Primary) {
      return XH_STATUS_NOT_SUPPORT;
    }
    XH_Status s = EnsurePowered();
    if (s == XH_STATUS_OK) {
      s = SetAddressWindow();
    }
    if (s == XH_STATUS_OK) {
      s = bus_.BeginStream(0x24u);
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    layer_open_ = true;
    rows_written_ = 0u;
    return XH_STATUS_OK;
  }

  /**
   * Send one complete RAM row in stream order (y == rows already written,
   * 0 .. 249).  byte_count must equal 16.  Input bit 1 means ink and is
   * stored inverted so the controller reads 1 = white.
   */
  XH_Status WriteRow(uint16_t y, const uint8_t *bits, uint32_t byte_count) {
    if (!layer_open_) {
      return XH_STATUS_STATE_ERR;
    }
    if (bits == nullptr) {
      return XH_STATUS_PTR_NULL;
    }
    if (byte_count != static_cast<uint32_t>(kRamWidthBytes)) {
      return XH_STATUS_SIZE_ERR;
    }
    if (y >= kHeight) {
      return XH_STATUS_OUT_OF_RANGE;
    }
    if ((rows_written_ >= kHeight) || (y != rows_written_)) {
      return XH_STATUS_STATE_ERR;
    }
    const XH_Status s = StreamMapped(bits, byte_count);
    if (s != XH_STATUS_OK) {
      layer_open_ = false;
      rows_written_ = 0u;
      return s;
    }
    rows_written_++;
    return XH_STATUS_OK;
  }

  /**
   * Close the Primary layer opened by BeginLayer().  All height rows must
   * have been written; otherwise SIZE_ERR is returned and the layer stays
   * open so the remaining rows can still be supplied.
   */
  XH_Status EndLayer(BitmapLayer layer) {
    if (!layer_open_ || (layer != BitmapLayer::Primary)) {
      return XH_STATUS_STATE_ERR;
    }
    if (rows_written_ != kHeight) {
      return XH_STATUS_SIZE_ERR;
    }
    const XH_Status s = bus_.EndStream();
    layer_open_ = false;
    rows_written_ = 0u;
    return s;
  }

  /** Optionally start the full panel update for the rows written so far. */
  XH_Status Commit(bool refresh) {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    if (!refresh) {
      return XH_STATUS_OK;
    }
    return Refresh();
  }

  /**
   * Start a full panel update (0x22 = 0xC4, 0x20 = update), wait for the
   * complete BUSY cycle and finish with the 0xFF trailer.  TIMEOUT is
   * reported when BUSY never asserts within 50 ms or does not release within
   * Config::refresh_timeout_ms.  The panel is marked unpowered afterwards so
   * the next layer write powers it on again.
   */
  XH_Status Refresh() {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    XH_Status s = bus_.WriteCommandByte(0x22u, 0xC4u);  // Display update.
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x20u);
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    powered_ = false;
    const XH_Status wait = bus_.WaitBusyCycle(true, kPowerAssertMs, cfg_.refresh_timeout_ms);
    if (wait != XH_STATUS_OK) {
      return wait;
    }
    return bus_.WriteCommand(0xFFu);  // Trailer issued by the reference sequence.
  }

  /**
   * Deep sleep: if the analog section is on, power it off (0x22 = 0xC3,
   * 0x20) and wait for the power-off BUSY cycle, then send 0x10 = 0x01.
   * Not allowed while a layer is open.  Already asleep returns OK.
   */
  XH_Status DeepSleep() {
    if (!inited_) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    if (asleep_) {
      return XH_STATUS_OK;
    }
    XH_Status s = XH_STATUS_OK;
    XH_Status wait = XH_STATUS_OK;
    if (powered_) {
      s = bus_.WriteCommandByte(0x22u, 0xC3u);  // Power off.
      if (s == XH_STATUS_OK) {
        s = bus_.WriteCommand(0x20u);
      }
      if (s == XH_STATUS_OK) {
        wait = bus_.WaitBusyCycle(true, kPowerAssertMs, kHibernateBusyMs);
        if (wait == XH_STATUS_TIMEOUT) {
          // A power-off pulse may be shorter than one poll interval; accept
          // an already idle BUSY line as long as it is not stuck active.
          wait = bus_.WaitIdle(true, kHibernateBusyMs);
        }
      }
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    const XH_Status sleep = bus_.WriteCommandByte(0x10u, 0x01u);  // Deep sleep mode 2.
    if ((wait == XH_STATUS_OK) && (sleep == XH_STATUS_OK)) {
      asleep_ = true;
      powered_ = false;
      return XH_STATUS_OK;
    }
    return (wait != XH_STATUS_OK) ? wait : sleep;
  }

  bool Inited() const { return inited_; }
  bool Asleep() const { return asleep_; }
  uint16_t Width() const { return kWidth; }
  uint16_t Height() const { return kHeight; }
  const DriverStats &Stats() const { return bus_.Stats(); }
  const Config &Configuration() const { return cfg_; }

 private:
  static constexpr uint16_t kWidth = 122u;
  static constexpr uint16_t kHeight = 250u;
  static constexpr uint16_t kRamWidthBytes = 16u;  // ceil(122 / 8)
  static constexpr uint32_t kResetPreMs = 20u;
  static constexpr uint32_t kResetLowMs = 10u;
  static constexpr uint32_t kResetPostMs = 20u;
  static constexpr uint32_t kInitBusyTimeoutMs = 3000u;
  static constexpr uint32_t kPowerAssertMs = 50u;
  static constexpr uint32_t kPowerReleaseMs = 300u;
  static constexpr uint32_t kHibernateBusyMs = 500u;
  static constexpr uint32_t kChunkBytes = 32u;

  bool IsReady() const { return inited_ && !asleep_; }

  /** Power on when the previous update (or reset) left the panel unpowered. */
  XH_Status EnsurePowered() {
    if (powered_) {
      return XH_STATUS_OK;
    }
    XH_Status s = bus_.WriteCommandByte(0x22u, 0xC0u);
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x20u);
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    s = bus_.WaitBusyCycle(true, kPowerAssertMs, kPowerReleaseMs);
    if (s == XH_STATUS_OK) {
      powered_ = true;
    }
    return s;
  }

  /**
   * 0x11 = 0x01 (X increment, Y decrement), 0x44/0x45 window and 0x4E/0x4F
   * address counter.  The counter starts at (0, 249) and walks down to row 0.
   */
  XH_Status SetAddressWindow() {
    XH_Status s = bus_.WriteCommandByte(0x11u, 0x01u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    const uint8_t x_window[2] = {0x00u, 0x0Fu};
    s = bus_.WriteCommandData(0x44u, x_window, 2u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    const uint8_t y_window[4] = {0xF9u, 0x00u, 0x00u, 0x00u};  // start 249, end 0.
    s = bus_.WriteCommandData(0x45u, y_window, 4u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    s = bus_.WriteCommandByte(0x4Eu, 0x00u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    const uint8_t y_cursor[2] = {0xF9u, 0x00u};
    return bus_.WriteCommandData(0x4Fu, y_cursor, 2u);
  }

  /** Stream one row through the open RAM stream, bit-inverting 1 = ink. */
  XH_Status StreamMapped(const uint8_t *bits, uint32_t byte_count) {
    uint8_t chunk[kChunkBytes];
    for (uint32_t offset = 0u; offset < byte_count;) {
      const uint32_t remaining = byte_count - offset;
      const uint32_t count = (remaining < kChunkBytes) ? remaining : kChunkBytes;
      for (uint32_t i = 0u; i < count; ++i) {
        chunk[i] = static_cast<uint8_t>(~bits[offset + i]);
      }
      const XH_Status s = bus_.Stream(chunk, count);
      if (s != XH_STATUS_OK) {
        return s;
      }
      offset += count;
    }
    return XH_STATUS_OK;
  }

  /** Stream total_bytes copies of value through the open RAM stream. */
  XH_Status StreamFilled(uint32_t total_bytes, uint8_t value) {
    uint8_t chunk[kChunkBytes];
    for (uint32_t i = 0u; i < kChunkBytes; ++i) {
      chunk[i] = value;
    }
    for (uint32_t offset = 0u; offset < total_bytes;) {
      const uint32_t remaining = total_bytes - offset;
      const uint32_t count = (remaining < kChunkBytes) ? remaining : kChunkBytes;
      const XH_Status s = bus_.Stream(chunk, count);
      if (s != XH_STATUS_OK) {
        return s;
      }
      offset += count;
    }
    return XH_STATUS_OK;
  }

  Config cfg_;
  SpiDevice bus_;
  bool inited_ = false;
  bool asleep_ = false;
  bool powered_ = false;
  bool layer_open_ = false;
  uint16_t rows_written_ = 0u;
};

}  // namespace v2
}  // namespace EPD
}  // namespace XH

#endif
