#ifndef XH_EPD_V2_DRIVERS_JD79661_HPP
#define XH_EPD_V2_DRIVERS_JD79661_HPP

#include <cstdint>

#include "xh_epd/core.hpp"

namespace XH {
namespace EPD {
inline namespace v2 {

/**
 * JD79661 2.13" tri-colour panel (KEGM021308T03), 128 x 250 visible pixels.
 *
 * The controller RAM row is 32 bytes (256 pixels) while only the first 16
 * bytes (128 pixels) are visible; bytes 16..31 of every RAM row are padded
 * with 0xFF so the hidden pixels stay white in both planes.  Callers supply
 * 16 source bytes per row with MSB of byte 0 at the left-most visible pixel
 * and bit 1 = ink in either plane:
 *  - BitmapLayer::Primary -> command 0x10: mapped = reverse_bits(~bits)
 *  - BitmapLayer::Accent  -> command 0x13: mapped = reverse_bits(~bits)
 * The controller takes bit 0 as the left-most pixel and a clear bit as ink
 * in both planes (primary: 0 = black, accent: 0 = red), which is why each
 * source byte is inverted and then bit-reversed.  The planes occupy
 * 32 * 250 = 8000 RAM bytes each (kFrameBytes); the visible payload is
 * 16 * 250 = 4000 bytes per plane.
 *
 * BUSY is active low.  Reset is 20 ms high, 10 ms low, 20 ms high; Init()
 * finishes with 0x04 (power on) and a complete BUSY cycle (50 ms to assert,
 * 5000 ms to release).  Refresh() issues 0x50 {0x37} and 0x12 {0x00}, waits
 * for the complete BUSY cycle (TIMEOUT when BUSY never asserts within 50 ms
 * or never releases within Config::refresh_timeout_ms) and then waits
 * Config::post_refresh_ms.  No POF command is part of the verified refresh
 * sequence, so the controller stays powered.
 *
 * DeepSleep(): the reference sequence for this glass did not verify a sleep
 * or power-off command, therefore DeepSleep() only returns
 * XH_STATUS_NOT_SUPPORT.  It sends nothing on the bus, leaves the controller
 * powered and Asleep() stays false; the panel remains usable.
 *
 * There is no Yellow ink: Clear(Yellow) returns ARG_ERR.  Life cycle: Init()
 * -> [Clear / BeginLayer+WriteRow+EndLayer / Commit / Refresh].  Any call that
 * talks to the panel needs Inited() && !Asleep() and returns STATE_ERR
 * otherwise; opening a layer while one is open, or Clear/Commit/Refresh with
 * an open layer, returns BUSY.
 */
class Jd79661Panel {
 public:
  static constexpr uint16_t kWidth = 128u;
  static constexpr uint16_t kHeight = 250u;
  static constexpr uint32_t kRowBytes = 16u;
  static constexpr uint32_t kRamRowBytes = 32u;
  static constexpr uint32_t kFrameBytes = 8000u;

  struct Config {
    BusConfig bus;
    uint32_t refresh_timeout_ms = 30000u;
    uint32_t post_refresh_ms = 500u;
  };

  explicit Jd79661Panel(const Config &config) : cfg_(config), bus_(config.bus) {}
  Jd79661Panel(const Jd79661Panel &) = delete;
  Jd79661Panel &operator=(const Jd79661Panel &) = delete;

  /**
   * Configure the pins, hardware-reset (20 ms high, 10 ms low, 20 ms high),
   * wait for idle BUSY, load the setup and power on with 0x04 + complete BUSY
   * cycle (TIMEOUT when BUSY never asserts).  Re-calling it re-initialises
   * the panel; an open layer yields BUSY.
   */
  XH_Status Init() {
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    inited_ = false;
    asleep_ = false;
    rows_written_ = 0u;

    XH_Status s = bus_.Init();
    if (s == XH_STATUS_OK) {
      s = bus_.HardwareReset(kResetPreMs, kResetLowMs, kResetPostMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitIdle(false, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandByte(0xE9u, 0x01u);
    }
    if (s == XH_STATUS_OK) {
      const uint8_t panel_setting[2] = {0x0Fu, 0x29u};
      s = bus_.WriteCommandData(0x00u, panel_setting, 2u);
    }
    if (s == XH_STATUS_OK) {
      const uint8_t resolution[4] = {0x00u, 0xFAu, 0x00u, 0x80u};
      s = bus_.WriteCommandData(0x61u, resolution, 4u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x04u);  // PON
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitBusyCycle(false, kBusyAssertMs, kPowerOnReleaseMs);
    }
    if (s == XH_STATUS_OK) {
      inited_ = true;
    }
    return s;
  }

  /**
   * Fill both planes with one colour (White, Black or Red; Yellow and unknown
   * values yield ARG_ERR) and optionally start a full update.
   */
  XH_Status Clear(InkColor color, bool refresh = false) {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    uint8_t primary_ink = 0x00u;
    uint8_t accent_ink = 0x00u;
    switch (color) {
      case InkColor::White:
        break;
      case InkColor::Black:
        primary_ink = 0xFFu;
        break;
      case InkColor::Red:
        accent_ink = 0xFFu;
        break;
      default:
        return XH_STATUS_ARG_ERR;
    }
    XH_Status s = FillLayer(BitmapLayer::Primary, primary_ink);
    if (s == XH_STATUS_OK) {
      s = FillLayer(BitmapLayer::Accent, accent_ink);
    }
    if ((s == XH_STATUS_OK) && refresh) {
      s = Refresh();
    }
    return s;
  }

  /** Open the RAM data stream (0x10 primary / 0x13 accent) for a full frame. */
  XH_Status BeginLayer(BitmapLayer layer) {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    if ((layer != BitmapLayer::Primary) && (layer != BitmapLayer::Accent)) {
      return XH_STATUS_ARG_ERR;
    }
    const XH_Status s =
        bus_.BeginStream((layer == BitmapLayer::Primary) ? 0x10u : 0x13u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    layer_ = layer;
    layer_open_ = true;
    rows_written_ = 0u;
    return XH_STATUS_OK;
  }

  /**
   * Send row y (top to bottom, y == rows already written).  bits holds
   * kRowBytes = 16 source bytes, MSB-left, bit 1 = ink; it is inverted,
   * bit-reversed and padded with 16 bytes of 0xFF to the 32-byte RAM row.
   * byte_count must be 16 (SIZE_ERR), nullptr yields PTR_NULL and y outside
   * 0..249 yields OUT_OF_RANGE.  Out-of-order rows -> STATE_ERR.
   */
  XH_Status WriteRow(uint16_t y, const uint8_t *bits, uint32_t byte_count) {
    if (!layer_open_) {
      return XH_STATUS_STATE_ERR;
    }
    if (bits == nullptr) {
      return XH_STATUS_PTR_NULL;
    }
    if (byte_count != kRowBytes) {
      return XH_STATUS_SIZE_ERR;
    }
    if (y >= kHeight) {
      return XH_STATUS_OUT_OF_RANGE;
    }
    if ((rows_written_ >= kHeight) || (y != rows_written_)) {
      return XH_STATUS_STATE_ERR;
    }
    uint8_t mapped[kRamRowBytes];
    for (uint32_t i = 0u; i < kRowBytes; ++i) {
      mapped[i] = ReverseBits(static_cast<uint8_t>(~bits[i]));
    }
    for (uint32_t i = kRowBytes; i < kRamRowBytes; ++i) {
      mapped[i] = 0xFFu;  // Hidden pixels 128..255: white in both planes.
    }
    const XH_Status s = bus_.Stream(mapped, kRamRowBytes);
    if (s != XH_STATUS_OK) {
      // SpiDevice already closed the stream on a failed transfer.
      layer_open_ = false;
      rows_written_ = 0u;
      return s;
    }
    rows_written_++;
    return XH_STATUS_OK;
  }

  /** Convenience overload for strictly sequential top-to-bottom writing. */
  XH_Status WriteRow(const uint8_t *bits, uint32_t byte_count) {
    return WriteRow(static_cast<uint16_t>(rows_written_), bits, byte_count);
  }

  /**
   * Close the stream of the layer opened by BeginLayer(layer).  All kHeight
   * rows must have been written; otherwise SIZE_ERR is returned and the layer
   * stays open so the remaining rows can still be supplied.
   */
  XH_Status EndLayer(BitmapLayer layer) {
    if (!layer_open_ || (layer != layer_)) {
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

  /** Convenience overload closing whichever layer is currently open. */
  XH_Status EndLayer() { return EndLayer(layer_); }

  /** Optionally start a full panel update for the data written so far. */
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
   * Start a full display refresh: 0x50 {0x37}, 0x12 {0x00}, wait for the
   * complete BUSY cycle (active low; TIMEOUT when it never asserts within
   * 50 ms or never releases within Config::refresh_timeout_ms), then wait
   * Config::post_refresh_ms.  No power-off command is sent.
   */
  XH_Status Refresh() {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    const uint8_t vcom[1] = {0x37u};
    XH_Status s = bus_.WriteCommandData(0x50u, vcom, 1u);
    if (s == XH_STATUS_OK) {
      const uint8_t display_refresh[1] = {0x00u};
      s = bus_.WriteCommandData(0x12u, display_refresh, 1u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitBusyCycle(false, kBusyAssertMs, cfg_.refresh_timeout_ms);
    }
    if (s == XH_STATUS_OK) {
      bus_.Delay(cfg_.post_refresh_ms);
    }
    return s;
  }

  /**
   * Not supported for this glass: the reference sequence did not verify a
   * sleep or power-off command.  No bus traffic is generated, the controller
   * stays powered and usable, and Asleep() remains false.
   */
  XH_Status DeepSleep() { return XH_STATUS_NOT_SUPPORT; }

  bool Inited() const { return inited_; }
  bool Asleep() const { return asleep_; }
  uint16_t Width() const { return kWidth; }
  uint16_t Height() const { return kHeight; }
  const DriverStats &Stats() const { return bus_.Stats(); }
  const Config &Configuration() const { return cfg_; }

 private:
  static constexpr uint32_t kResetPreMs = 20u;
  static constexpr uint32_t kResetLowMs = 10u;
  static constexpr uint32_t kResetPostMs = 20u;
  static constexpr uint32_t kInitBusyTimeoutMs = 3000u;
  static constexpr uint32_t kBusyAssertMs = 50u;
  static constexpr uint32_t kPowerOnReleaseMs = 5000u;

  bool IsReady() const { return inited_ && !asleep_; }

  /** Reverse the eight bits of one byte (bit 7 -> bit 0). */
  static uint8_t ReverseBits(uint8_t value) {
    uint8_t reversed = 0u;
    for (uint32_t bit = 0u; bit < 8u; ++bit) {
      reversed = static_cast<uint8_t>((reversed << 1u) | (value & 0x01u));
      value = static_cast<uint8_t>(value >> 1u);
    }
    return reversed;
  }

  /** Stream one uniform layer; the 1-bits in ink_row_byte are ink pixels. */
  XH_Status FillLayer(BitmapLayer layer, uint8_t ink_row_byte) {
    XH_Status s = BeginLayer(layer);
    if (s != XH_STATUS_OK) {
      return s;
    }
    uint8_t row[kRowBytes];
    for (uint32_t i = 0u; i < kRowBytes; ++i) {
      row[i] = ink_row_byte;
    }
    for (uint32_t y = 0u; y < kHeight; ++y) {
      s = WriteRow(static_cast<uint16_t>(y), row, kRowBytes);
      if (s != XH_STATUS_OK) {
        return s;  // Stream failures already close the layer.
      }
    }
    return EndLayer(layer);
  }

  Config cfg_;
  SpiDevice bus_;
  bool inited_ = false;
  bool asleep_ = false;
  bool layer_open_ = false;
  BitmapLayer layer_ = BitmapLayer::Primary;
  uint32_t rows_written_ = 0u;
};

}  // namespace v2
}  // namespace EPD
}  // namespace XH

#endif
