#ifndef XH_EPD_V2_DRIVERS_WFH0420_HPP
#define XH_EPD_V2_DRIVERS_WFH0420_HPP

#include <cstdint>

#include "xh_epd/core.hpp"

namespace XH {
namespace EPD {
inline namespace v2 {

/**
 * Controller fitted to the WFH0420CZ35LW 4.2" tri-colour glass.  The variant
 * is selected explicitly through Config::ic; there is no auto-detection.
 */
enum class WfhIc : uint8_t {
  Uc8176,   ///< UC8176 / IL0398 style: BUSY active low, both planes inverted.
  Ssd1683,  ///< SSD1683: BUSY active high, only the primary plane is inverted.
  Uc8276,   ///< UC8276 / SSD1619 style: BUSY active high, only primary inverted.
};

/**
 * WFH0420CZ35LW 4.2" tri-colour (black / white / red) panel, 400 x 300.
 *
 * Both RAM planes use 50 bytes per row (MSB of byte 0 is the left-most pixel,
 * bit 1 = ink in the caller's buffer).  The controller memory format differs
 * between the fitted ICs, so Config::ic must name the real one:
 *
 *   variant   BUSY   primary stream               accent stream
 *   Uc8176    low    0x10, ~bits                  0x13, ~bits  (0 = ink on both)
 *   Ssd1683   high   0x24, ~bits                  0x26, bits   (accent 1 = red)
 *   Uc8276    high   0x10, ~bits                  0x13, bits   (accent 1 = red)
 *
 * Uc8176 uses a clear bit as ink on both planes, so both are inverted.
 * SSD1683 and UC8276 use a clear bit for black on the primary plane but
 * 1 = red on the accent plane, which is therefore written unchanged.  Before each
 * SSD1683 layer the full-screen window (0x44/0x45) and address counter
 * (0x4E/0x4F) are reset because the reference only sets them once in Init.
 *
 * Refresh: Uc8176 -> 0x12, Uc8276 -> 0x12, SSD1683 -> 0x22 {0xF7} + 0x20,
 * each followed by a complete BUSY cycle (TIMEOUT when BUSY never asserts
 * within 50 ms or never releases within Config::refresh_timeout_ms).
 * DeepSleep: Uc8176 -> 0x02 + idle, 0x07 {0xA5}; Uc8276 -> 0x02 + idle,
 * 0x07 {0xA5}; SSD1683 -> 0x10 {0x01}.  There is no Yellow ink: Clear(Yellow)
 * returns ARG_ERR.  Init() must be called again to wake from deep sleep.
 *
 * Life cycle: Init() -> [Clear / BeginLayer+WriteRow+EndLayer / Commit /
 * Refresh] -> DeepSleep().  Any call that talks to the panel needs
 * Inited() && !Asleep() and returns STATE_ERR otherwise; opening a layer while
 * one is open, or Clear/Commit/Refresh/DeepSleep with an open layer, returns
 * BUSY.
 */
class Wfh0420Panel {
 public:
  static constexpr uint16_t kWidth = 400u;
  static constexpr uint16_t kHeight = 300u;
  static constexpr uint32_t kRowBytes = 50u;
  static constexpr uint32_t kFrameBytes = 15000u;

  struct Config {
    BusConfig bus;
    WfhIc ic = WfhIc::Ssd1683;
    uint32_t reset_pre_ms = 20u;
    uint32_t reset_low_ms = 10u;
    uint32_t reset_post_ms = 20u;
    uint32_t refresh_timeout_ms = 30000u;
  };

  explicit Wfh0420Panel(const Config &config) : cfg_(config), bus_(config.bus) {}
  Wfh0420Panel(const Wfh0420Panel &) = delete;
  Wfh0420Panel &operator=(const Wfh0420Panel &) = delete;

  /**
   * Configure the pins, hardware-reset, wait for idle and load the setup of
   * Config::ic.  An unknown IC selector yields ARG_ERR, an open layer BUSY.
   * Also re-initialises after DeepSleep().
   */
  XH_Status Init() {
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    inited_ = false;
    asleep_ = false;
    rows_written_ = 0u;
    if (!IcKnown()) {
      return XH_STATUS_ARG_ERR;
    }

    XH_Status s = bus_.Init();
    if (s == XH_STATUS_OK) {
      s = bus_.HardwareReset(cfg_.reset_pre_ms, cfg_.reset_low_ms, cfg_.reset_post_ms);
    }
    if (s == XH_STATUS_OK) {
      switch (cfg_.ic) {
        case WfhIc::Uc8176:
          s = SetupUc8176();
          break;
        case WfhIc::Ssd1683:
          s = SetupSsd1683();
          break;
        case WfhIc::Uc8276:
          s = SetupUc8276();
          break;
      }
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

  /** Open the RAM data stream of one plane for a full frame. */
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
    const bool primary = (layer == BitmapLayer::Primary);
    XH_Status s = XH_STATUS_OK;
    uint8_t command = 0x10u;
    switch (cfg_.ic) {
      case WfhIc::Uc8176:
        command = primary ? 0x10u : 0x13u;
        break;
      case WfhIc::Ssd1683:
        command = primary ? 0x24u : 0x26u;
        s = SetSsd1683Area();
        break;
      case WfhIc::Uc8276:
        command = primary ? 0x10u : 0x13u;
        break;
    }
    if (s == XH_STATUS_OK) {
      s = bus_.BeginStream(command);
    }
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
   * kRowBytes = 50 bytes, MSB-left, bit 1 = ink; the controller format
   * conversion depends on Config::ic and layer as described above.
   * byte_count must be 50 (SIZE_ERR), nullptr yields PTR_NULL and y outside
   * 0..299 yields OUT_OF_RANGE.  Out-of-order rows -> STATE_ERR.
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
    MapRow(layer_, bits, mapped);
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
   * Start a full update using the command sequence of Config::ic and wait
   * for the complete BUSY cycle (TIMEOUT when BUSY never asserts within
   * 50 ms or never releases within Config::refresh_timeout_ms).
   */
  XH_Status Refresh() {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    XH_Status s = XH_STATUS_OK;
    switch (cfg_.ic) {
      case WfhIc::Uc8176:
        s = bus_.WriteCommand(0x12u);  // DRF
        if (s == XH_STATUS_OK) {
          s = bus_.WaitBusyCycle(false, kBusyAssertMs, cfg_.refresh_timeout_ms);
        }
        break;
      case WfhIc::Ssd1683: {
        const uint8_t update_sequence[1] = {0xF7u};
        s = bus_.WriteCommandData(0x22u, update_sequence, 1u);
        if (s == XH_STATUS_OK) {
          s = bus_.WriteCommand(0x20u);  // Master activation.
        }
        if (s == XH_STATUS_OK) {
          s = bus_.WaitBusyCycle(true, kBusyAssertMs, cfg_.refresh_timeout_ms);
        }
        break;
      }
      case WfhIc::Uc8276:
        s = bus_.WriteCommand(0x12u);  // DRF
        if (s == XH_STATUS_OK) {
          s = bus_.WaitBusyCycle(true, kBusyAssertMs, cfg_.refresh_timeout_ms);
        }
        break;
    }
    return s;
  }

  /**
   * Enter the controller deep sleep mode of Config::ic and mark the panel
   * asleep.  Uc8176 / Uc8276: 0x02 (POF), wait idle, 0x07 {0xA5}.
   * Ssd1683: 0x10 {0x01}.  Calling it on a sleeping panel returns OK without
   * bus traffic; Init() is required to wake the panel again.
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
    const uint8_t deep_sleep_mode[1] = {0xA5u};
    XH_Status s = XH_STATUS_OK;
    switch (cfg_.ic) {
      case WfhIc::Uc8176:
        s = bus_.WriteCommand(0x02u);  // POF
        if (s == XH_STATUS_OK) {
          s = bus_.WaitIdle(false, kInitBusyTimeoutMs);
        }
        if (s == XH_STATUS_OK) {
          s = bus_.WriteCommandData(0x07u, deep_sleep_mode, 1u);  // DSLP
        }
        break;
      case WfhIc::Ssd1683: {
        const uint8_t deep_sleep_mode1[1] = {0x01u};
        s = bus_.WriteCommandData(0x10u, deep_sleep_mode1, 1u);
        break;
      }
      case WfhIc::Uc8276:
        s = bus_.WriteCommand(0x02u);  // POF
        if (s == XH_STATUS_OK) {
          s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
        }
        if (s == XH_STATUS_OK) {
          s = bus_.WriteCommandData(0x07u, deep_sleep_mode, 1u);  // DSLP
        }
        break;
    }
    if (s == XH_STATUS_OK) {
      asleep_ = true;
    }
    return s;
  }

  bool Inited() const { return inited_; }
  bool Asleep() const { return asleep_; }
  uint16_t Width() const { return kWidth; }
  uint16_t Height() const { return kHeight; }
  const DriverStats &Stats() const { return bus_.Stats(); }
  const Config &Configuration() const { return cfg_; }

 private:
  static constexpr uint32_t kInitBusyTimeoutMs = 3000u;
  static constexpr uint32_t kBusyAssertMs = 50u;

  // SSD1683 window / cursor payloads: full 400 x 300 frame, reused per layer.
  static constexpr uint8_t kSsdXWindow[2] = {0x00u, 0x31u};
  static constexpr uint8_t kSsdYWindow[4] = {0x00u, 0x00u, 0x2Bu, 0x01u};
  static constexpr uint8_t kSsdXCursor[1] = {0x00u};
  static constexpr uint8_t kSsdYCursor[2] = {0x00u, 0x00u};

  bool IsReady() const { return inited_ && !asleep_; }

  bool IcKnown() const {
    return (cfg_.ic == WfhIc::Uc8176) || (cfg_.ic == WfhIc::Ssd1683) ||
           (cfg_.ic == WfhIc::Uc8276);
  }

  /** UC8176 / IL0398 style setup: BUSY active low, PON with plain idle wait. */
  XH_Status SetupUc8176() {
    const uint8_t panel_setting[5] = {0x03u, 0x00u, 0x2Bu, 0x2Bu, 0x09u};
    const uint8_t resolution[3] = {0x17u, 0x17u, 0x17u};
    const uint8_t power_setting[1] = {0x0Fu};
    const uint8_t resolution_2[4] = {0x01u, 0x90u, 0x01u, 0x2Cu};
    const uint8_t vcom[1] = {0x77u};
    XH_Status s = bus_.WaitIdle(false, kInitBusyTimeoutMs);
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x01u, panel_setting, 5u);  // Panel setting.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x06u, resolution, 3u);  // Booster soft start.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x04u);  // PON; only wait until BUSY reads idle.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitIdle(false, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x00u, power_setting, 1u);  // Panel setting.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x61u, resolution_2, 4u);  // Resolution setting.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x50u, vcom, 1u);  // VCOM and data interval.
    }
    return s;
  }

  /** SSD1683 setup: BUSY active high, software reset pulse, full window. */
  XH_Status SetupSsd1683() {
    const uint8_t driver_output[3] = {0x2Bu, 0x01u, 0x00u};  // 300 gate lines.
    const uint8_t data_entry[1] = {0x03u};  // X increment, Y increment.
    const uint8_t border[1] = {0x05u};
    const uint8_t temperature[1] = {0x80u};  // Internal temperature sensor.
    XH_Status s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x12u);  // Software reset.
    }
    if (s == XH_STATUS_OK) {
      bus_.Delay(10u);
      s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x01u, driver_output, 3u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x11u, data_entry, 1u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x44u, kSsdXWindow, sizeof(kSsdXWindow));
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x45u, kSsdYWindow, sizeof(kSsdYWindow));
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x3Cu, border, 1u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x18u, temperature, 1u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x4Eu, kSsdXCursor, sizeof(kSsdXCursor));
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x4Fu, kSsdYCursor, sizeof(kSsdYCursor));
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    }
    return s;
  }

  /** UC8276 / SSD1619 style setup: BUSY active high, no PON command. */
  XH_Status SetupUc8276() {
    const uint8_t panel_setting[2] = {0x0Fu, 0x29u};
    const uint8_t resolution[4] = {0x01u, 0x90u, 0x01u, 0x2Cu};
    const uint8_t vcom[1] = {0x77u};
    XH_Status s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x00u, panel_setting, 2u);  // Panel setting.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x61u, resolution, 4u);  // Resolution setting.
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x50u, vcom, 1u);  // VCOM and data interval.
    }
    return s;
  }

  /** Home the SSD1683 window and address counter to the whole frame. */
  XH_Status SetSsd1683Area() {
    XH_Status s = bus_.WriteCommandData(0x44u, kSsdXWindow, sizeof(kSsdXWindow));
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x45u, kSsdYWindow, sizeof(kSsdYWindow));
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x4Eu, kSsdXCursor, sizeof(kSsdXCursor));
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandData(0x4Fu, kSsdYCursor, sizeof(kSsdYCursor));
    }
    return s;
  }

  /** Convert one MSB-left ink row into the controller byte format. */
  void MapRow(BitmapLayer layer, const uint8_t *bits, uint8_t *mapped) const {
    bool invert_bits = false;
    switch (cfg_.ic) {
      case WfhIc::Uc8176:
        invert_bits = true;  // Both planes: clear bit = ink.
        break;
      case WfhIc::Ssd1683:
      case WfhIc::Uc8276:
        invert_bits = (layer == BitmapLayer::Primary);  // Accent: 1 = red.
        break;
    }
    for (uint32_t i = 0u; i < kRowBytes; ++i) {
      mapped[i] = invert_bits ? static_cast<uint8_t>(~bits[i]) : bits[i];
    }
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
