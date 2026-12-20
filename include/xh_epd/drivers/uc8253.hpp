#ifndef XH_EPD_V2_DRIVERS_UC8253_HPP
#define XH_EPD_V2_DRIVERS_UC8253_HPP

#include <cstdint>

#include "xh_epd/core.hpp"

namespace XH {
namespace EPD {
inline namespace v2 {

/**
 * UC8253 2.9" tri-colour (black / white / red) panel, 168 x 384 pixels.
 *
 * Two RAM planes, 21 bytes per row (MSB of byte 0 is the left-most pixel,
 * bit 1 = ink in the caller's buffer):
 *  - BitmapLayer::Primary -> command 0x10, stored inverted (~bits): 0 = black.
 *  - BitmapLayer::Accent  -> command 0x13, stored inverted (~bits): 0 = red.
 * The controller takes LSB-first bytes where a clear bit selects ink, hence
 * both planes are bit-inverted on the way out and no bit re-ordering is done.
 *
 * BUSY is active low (the caller must configure the pin as input pull-up).
 * The reset pulse is 10 ms low followed by 20 ms high.  Init() performs the
 * power-on sequence 0x04 + complete BUSY cycle and loads the panel setup;
 * a successful Refresh() ends with 0x02 (POF), so the next Clear()/BeginLayer()
 * re-runs power-on and the setup.  Refresh() itself therefore requires a
 * powered panel (STATE_ERR otherwise).  DeepSleep() only issues POF (no
 * sleep-mode command was verified for this glass); Init() resets the
 * controller and brings it back.  There is no Yellow ink: Clear(Yellow)
 * returns ARG_ERR.
 *
 * Life cycle: Init() -> [Clear / BeginLayer+WriteRow+EndLayer / Commit /
 * Refresh] -> DeepSleep().  Any call that talks to the panel needs
 * Inited() && !Asleep() and returns STATE_ERR otherwise; a second layer or a
 * Clear/Commit/Refresh/DeepSleep while a layer is open returns BUSY.
 */
class Uc8253Panel {
 public:
  static constexpr uint16_t kWidth = 168u;
  static constexpr uint16_t kHeight = 384u;
  static constexpr uint32_t kRowBytes = 21u;
  static constexpr uint32_t kFrameBytes = 8064u;

  struct Config {
    BusConfig bus;
    uint32_t refresh_timeout_ms = 45000u;
  };

  explicit Uc8253Panel(const Config &config) : cfg_(config), bus_(config.bus) {}
  Uc8253Panel(const Uc8253Panel &) = delete;
  Uc8253Panel &operator=(const Uc8253Panel &) = delete;

  /**
   * Configure the pins, hardware-reset (10 ms low, 20 ms high), wait for an
   * idle BUSY and power the controller on (0x04 + complete BUSY cycle),
   * then load the panel setup.  Also re-initialises after DeepSleep().
   * An open layer yields BUSY.  If the power-on BUSY cycle is never seen the
   * result is TIMEOUT and the panel stays un-initialised.
   */
  XH_Status Init() {
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    inited_ = false;
    asleep_ = false;
    powered_ = false;
    rows_written_ = 0u;

    XH_Status s = bus_.Init();
    if (s == XH_STATUS_OK) {
      s = bus_.HardwareReset(0u, kResetLowMs, kResetPostMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitIdle(false, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x04u);  // PON
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitBusyCycle(false, kBusyAssertMs, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      s = WritePanelConfig();
    }
    if (s == XH_STATUS_OK) {
      powered_ = true;
      inited_ = true;
    }
    return s;
  }

  /**
   * Fill both planes with one colour (White, Black or Red; Yellow and unknown
   * values yield ARG_ERR) and optionally start a full update.  Powers the
   * panel on first when the previous Refresh() ended with POF.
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
    XH_Status s = EnsurePowered();
    if (s == XH_STATUS_OK) {
      s = FillLayer(BitmapLayer::Primary, primary_ink);
    }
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
    XH_Status s = EnsurePowered();
    if (s != XH_STATUS_OK) {
      return s;
    }
    s = bus_.BeginStream((layer == BitmapLayer::Primary) ? 0x10u : 0x13u);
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
   * kRowBytes = 21 bytes, MSB-left, bit 1 = ink; both planes are transmitted
   * inverted.  byte_count must be 21 (SIZE_ERR), nullptr yields PTR_NULL and
   * y outside 0..383 yields OUT_OF_RANGE.  Out-of-order rows -> STATE_ERR.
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
    uint8_t mapped[kRowBytes];
    for (uint32_t i = 0u; i < kRowBytes; ++i) {
      mapped[i] = static_cast<uint8_t>(~bits[i]);
    }
    const XH_Status s = bus_.Stream(mapped, kRowBytes);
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
   * Start a full display refresh: 0x12 (DRF), then wait for the complete BUSY
   * cycle (active low; TIMEOUT if it never asserts within 50 ms or never
   * releases within Config::refresh_timeout_ms).  On success the panel is
   * powered down with 0x02 (POF) and BUSY is only awaited until idle, which
   * may already be the case.  Requires a powered, non-sleeping panel.
   */
  XH_Status Refresh() {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    if (!powered_) {
      return XH_STATUS_STATE_ERR;
    }
    XH_Status s = bus_.WriteCommand(0x12u);  // DRF
    if (s == XH_STATUS_OK) {
      s = bus_.WaitBusyCycle(false, kBusyAssertMs, cfg_.refresh_timeout_ms);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x02u);  // POF
      if (s == XH_STATUS_OK) {
        powered_ = false;
        s = bus_.WaitIdle(false, kInitBusyTimeoutMs);
      }
    }
    return s;
  }

  /**
   * Power the controller off (0x02 POF, then wait until BUSY is idle) and mark
   * the panel asleep.  No sleep-mode command is verified for this glass, so a
   * hardware reset through Init() is required before the next frame.  Calling
   * it on a panel that is already asleep or already powered off returns OK
   * without bus traffic.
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
    if (powered_) {
      s = bus_.WriteCommand(0x02u);  // POF
      if (s == XH_STATUS_OK) {
        powered_ = false;
        s = bus_.WaitIdle(false, kInitBusyTimeoutMs);
      }
      if (s != XH_STATUS_OK) {
        return s;
      }
    }
    asleep_ = true;
    return XH_STATUS_OK;
  }

  bool Inited() const { return inited_; }
  bool Asleep() const { return asleep_; }
  uint16_t Width() const { return kWidth; }
  uint16_t Height() const { return kHeight; }
  const DriverStats &Stats() const { return bus_.Stats(); }
  const Config &Configuration() const { return cfg_; }

 private:
  static constexpr uint32_t kResetLowMs = 10u;
  static constexpr uint32_t kResetPostMs = 20u;
  static constexpr uint32_t kInitBusyTimeoutMs = 3000u;
  static constexpr uint32_t kBusyAssertMs = 50u;

  bool IsReady() const { return inited_ && !asleep_; }

  /** Panel setup shared by Init() and the re-power path. */
  XH_Status WritePanelConfig() {
    const uint8_t panel_setting[1] = {0x0Fu};
    XH_Status s = bus_.WriteCommandData(0x00u, panel_setting, 1u);
    if (s == XH_STATUS_OK) {
      const uint8_t resolution[3] = {0xA8u, 0x01u, 0x80u};
      s = bus_.WriteCommandData(0x61u, resolution, 3u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandByte(0x50u, 0x77u);
    }
    return s;
  }

  /** Apply 0x04 (PON) + BUSY cycle + setup unless the panel is still on. */
  XH_Status EnsurePowered() {
    if (powered_) {
      return XH_STATUS_OK;
    }
    XH_Status s = bus_.WriteCommand(0x04u);  // PON
    if (s == XH_STATUS_OK) {
      s = bus_.WaitBusyCycle(false, kBusyAssertMs, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      s = WritePanelConfig();
    }
    if (s == XH_STATUS_OK) {
      powered_ = true;
    }
    return s;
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
  bool powered_ = false;
  bool layer_open_ = false;
  BitmapLayer layer_ = BitmapLayer::Primary;
  uint32_t rows_written_ = 0u;
};

}  // namespace v2
}  // namespace EPD
}  // namespace XH

#endif
