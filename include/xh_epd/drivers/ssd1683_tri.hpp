#ifndef XH_EPD_DRIVERS_SSD1683_TRI_HPP
#define XH_EPD_DRIVERS_SSD1683_TRI_HPP

#include <cstdint>

#include "xh_epd/core.hpp"

namespace XH {
namespace EPD {
inline namespace v2 {

/**
 * SSD1683 tri-color (black / white / red) e-paper driver.
 *
 * One frame owns two independent bit planes:
 *  - BitmapLayer::Primary -> RAM 0x24, bit 1 = white, bit 0 = black
 *  - BitmapLayer::Accent  -> RAM 0x26, bit 1 = red,   bit 0 = no red
 * The caller paints the planes row by row (BeginLayer / WriteRow / EndLayer)
 * and starts a single panel update with Commit(true).  Clearing with
 * InkColor::Red writes a white primary plane plus a full red accent plane.
 *
 * Geometry is taken from Config; the defaults describe the 2.13" 122x250
 * GDEY0213Z98 glass.  MakeWfh042Config() selects the 4.2" 400x300 variant.
 * The controller drives BUSY high while an operation is in progress.
 *
 * Life cycle: Init() -> [Clear / layer writes / Refresh / Commit] -> DeepSleep().
 * Any operation that talks to the panel requires Inited() && !Asleep() and
 * returns XH_STATUS_STATE_ERR otherwise.  Init() may be called at any time
 * (except with an open layer) to re-initialize or to wake the panel from sleep.
 */
class Ssd1683Tri {
 public:
  struct Config {
    BusConfig bus;
    uint16_t width = 122u;              ///< Visible pixels per row.
    uint16_t ram_width_bytes = 16u;     ///< Controller bytes per row, ceil(width / 8).
    uint16_t height = 250u;             ///< Visible rows.
    uint16_t mux = 250u;                ///< Driven gate lines; 0x01 receives mux - 1.
    bool send_update_control1 = true;   ///< Emit 0x21 {0x00, 0x80} for GDEY0213Z98.
    uint8_t border = 0x05u;             ///< 0x3C border setting.
    uint8_t refresh_sequence = 0xF7u;   ///< 0x22 update sequence for Commit(true).
    uint32_t reset_pre_ms = 20u;
    uint32_t reset_low_ms = 10u;
    uint32_t reset_post_ms = 20u;
    uint32_t refresh_timeout_ms = 30000u;
    uint32_t busy_assert_ms = 50u;
  };

  /** Preset for the 2.13" GDEY0213Z98: 122x250, 16 bytes per row，写 0x21 {00,80}。 */
  static Config MakeGdey0213Z98Config(const BusConfig &bus) {
    Config config;
    config.bus = bus;
    return config;
  }

  /** Preset for the 4.2" WFH glass: 400x300, 50 bytes per row, no 0x21. */
  static Config MakeWfh042Config(const BusConfig &bus) {
    Config config;
    config.bus = bus;
    config.width = 400u;
    config.ram_width_bytes = 50u;
    config.height = 300u;
    config.mux = 300u;
    config.send_update_control1 = false;
    return config;
  }

  explicit Ssd1683Tri(const Config &config) : cfg_(config), bus_(config.bus) {}
  explicit Ssd1683Tri(const BusConfig &bus) : Ssd1683Tri(MakeGdey0213Z98Config(bus)) {}

  /**
   * Configure the bus pins, reset the controller and load the panel setup.
   * Also serves as wake-up after DeepSleep() and as error recovery: any
   * layer that is still open is abandoned because the hardware reset ends
   * its data stream.
   */
  XH_Status Init() {
    if (!ConfigValid()) {
      return XH_STATUS_ARG_ERR;
    }
    inited_ = false;
    asleep_ = false;
    layer_open_ = false;
    rows_written_ = 0u;

    XH_Status s = bus_.Init();
    if (s == XH_STATUS_OK) {
      s = bus_.HardwareReset(cfg_.reset_pre_ms, cfg_.reset_low_ms, cfg_.reset_post_ms);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x12u);  // Software reset.
    }
    if (s == XH_STATUS_OK) {
      bus_.Delay(10u);
      s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      const uint16_t lines = static_cast<uint16_t>(cfg_.mux - 1u);
      const uint8_t driver_output[3] = {
          static_cast<uint8_t>(lines & 0xFFu),
          static_cast<uint8_t>((lines >> 8u) & 0xFFu),
          0x00u,
      };
      s = bus_.WriteCommandData(0x01u, driver_output, 3u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandByte(0x11u, 0x03u);  // X increment, Y increment.
    }
    if ((s == XH_STATUS_OK) && cfg_.send_update_control1) {
      const uint8_t update_control[2] = {0x00u, 0x80u};
      s = bus_.WriteCommandData(0x21u, update_control, 2u);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandByte(0x3Cu, cfg_.border);
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommandByte(0x18u, 0x80u);  // Internal temperature sensor.
    }
    if (s == XH_STATUS_OK) {
      s = SetAddressWindow();
    }
    if (s == XH_STATUS_OK) {
      s = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    }
    if (s == XH_STATUS_OK) {
      inited_ = true;
    }
    return s;
  }

  /**
   * Fill both bit planes with one uniform colour.  Supported colours are
   * White, Black and Red; Yellow (and unknown values) yields NOT_SUPPORT.
   * With refresh == true a full update is started after the fill.
   */
  XH_Status Clear(InkColor color, bool refresh = false) {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    uint8_t primary_value = 0xFFu;
    uint8_t accent_value = 0x00u;
    switch (color) {
      case InkColor::White:
        break;
      case InkColor::Black:
        primary_value = 0x00u;
        break;
      case InkColor::Red:
        accent_value = 0xFFu;
        break;
      default:
        return XH_STATUS_NOT_SUPPORT;
    }
    XH_Status s = FillRam(0x24u, primary_value);
    if (s == XH_STATUS_OK) {
      s = FillRam(0x26u, accent_value);
    }
    if ((s == XH_STATUS_OK) && refresh) {
      s = Refresh();
    }
    return s;
  }

  /**
   * Open the data stream of one bit plane.  The window is set to the whole
   * visible frame and the address counter is homed to (0, 0).
   */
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
    XH_Status s = bus_.WriteCommandByte(0x11u, 0x03u);
    if (s == XH_STATUS_OK) {
      s = SetAddressWindow();
    }
    if (s == XH_STATUS_OK) {
      s = bus_.BeginStream((layer == BitmapLayer::Primary) ? 0x24u : 0x26u);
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
   * Send one complete RAM row.  Rows must be supplied top to bottom
   * (y == number of rows already written) because the RAM is streamed in
   * address order.  byte_count must equal ram_width_bytes.  Input bits use
   * 1 = ink for both layers: the primary plane is stored inverted (1 = white)
   * while the accent plane is stored as supplied (1 = red).
   */
  XH_Status WriteRow(uint16_t y, const uint8_t *bits, uint32_t byte_count) {
    if (!layer_open_) {
      return XH_STATUS_STATE_ERR;
    }
    if (bits == nullptr) {
      return XH_STATUS_PTR_NULL;
    }
    if (byte_count != static_cast<uint32_t>(cfg_.ram_width_bytes)) {
      return XH_STATUS_SIZE_ERR;
    }
    if (y >= cfg_.height) {
      return XH_STATUS_OUT_OF_RANGE;
    }
    if ((rows_written_ >= cfg_.height) || (y != rows_written_)) {
      return XH_STATUS_STATE_ERR;
    }
    const XH_Status s = StreamMapped(bits, byte_count, layer_ == BitmapLayer::Primary);
    if (s != XH_STATUS_OK) {
      layer_open_ = false;
      rows_written_ = 0u;
      return s;
    }
    rows_written_++;
    return XH_STATUS_OK;
  }

  /**
   * Close the data stream of the layer opened by BeginLayer(layer).  All
   * height rows must have been written; otherwise SIZE_ERR is returned and
   * the layer stays open so the remaining rows can still be supplied.
   */
  XH_Status EndLayer(BitmapLayer layer) {
    if (!layer_open_ || (layer != layer_)) {
      return XH_STATUS_STATE_ERR;
    }
    if (rows_written_ != cfg_.height) {
      return XH_STATUS_SIZE_ERR;
    }
    const XH_Status s = bus_.EndStream();
    layer_open_ = false;
    rows_written_ = 0u;
    return s;
  }

  /** Optionally start the panel update for the layers written so far. */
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
   * Start a full panel update (0x22 = refresh_sequence, 0x20 = update) and
   * wait for the complete BUSY cycle.  TIMEOUT is reported when BUSY never
   * asserts within busy_assert_ms or does not release within
   * refresh_timeout_ms.
   */
  XH_Status Refresh() {
    if (!IsReady()) {
      return XH_STATUS_STATE_ERR;
    }
    if (layer_open_) {
      return XH_STATUS_BUSY;
    }
    XH_Status s = bus_.WriteCommandByte(0x22u, cfg_.refresh_sequence);
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x20u);
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    return bus_.WaitBusyCycle(true, cfg_.busy_assert_ms, cfg_.refresh_timeout_ms);
  }

  /**
   * Power the controller off (0x22 = 0x83, 0x20) and enter deep sleep
   * (0x10 = 0x01).  Not allowed while a layer is open.  Calling it on an
   * already sleeping panel is a no-op that returns OK.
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
    XH_Status s = bus_.WriteCommandByte(0x22u, 0x83u);
    if (s == XH_STATUS_OK) {
      s = bus_.WriteCommand(0x20u);
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    const XH_Status wait = bus_.WaitIdle(true, kInitBusyTimeoutMs);
    const XH_Status sleep = bus_.WriteCommandByte(0x10u, 0x01u);
    if ((wait == XH_STATUS_OK) && (sleep == XH_STATUS_OK)) {
      asleep_ = true;
      return XH_STATUS_OK;
    }
    return (wait != XH_STATUS_OK) ? wait : sleep;
  }

  bool Inited() const { return inited_; }
  bool Asleep() const { return asleep_; }
  uint16_t Width() const { return cfg_.width; }
  uint16_t Height() const { return cfg_.height; }
  const DriverStats &Stats() const { return bus_.Stats(); }
  const Config &Configuration() const { return cfg_; }

 private:
  static constexpr uint32_t kInitBusyTimeoutMs = 3000u;
  static constexpr uint32_t kChunkBytes = 32u;

  bool IsReady() const { return inited_ && !asleep_; }

  bool ConfigValid() const {
    if ((cfg_.width == 0u) || (cfg_.ram_width_bytes == 0u) || (cfg_.height == 0u) ||
        (cfg_.mux == 0u) || (cfg_.height > cfg_.mux)) {
      return false;
    }
    const uint32_t required = (static_cast<uint32_t>(cfg_.width) + 7u) / 8u;
    return (required == static_cast<uint32_t>(cfg_.ram_width_bytes)) &&
           (static_cast<uint32_t>(cfg_.ram_width_bytes) <= 64u);
  }

  /** 0x44 / 0x45 window plus 0x4E / 0x4F address counter, origin at (0, 0). */
  XH_Status SetAddressWindow() {
    const uint8_t x_window[2] = {0x00u, static_cast<uint8_t>(cfg_.ram_width_bytes - 1u)};
    XH_Status s = bus_.WriteCommandData(0x44u, x_window, 2u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    const uint16_t y_end = static_cast<uint16_t>(cfg_.height - 1u);
    const uint8_t y_window[4] = {
        0x00u,
        0x00u,
        static_cast<uint8_t>(y_end & 0xFFu),
        static_cast<uint8_t>((y_end >> 8u) & 0xFFu),
    };
    s = bus_.WriteCommandData(0x45u, y_window, 4u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    s = bus_.WriteCommandByte(0x4Eu, 0x00u);
    if (s != XH_STATUS_OK) {
      return s;
    }
    const uint8_t y_cursor[2] = {0x00u, 0x00u};
    return bus_.WriteCommandData(0x4Fu, y_cursor, 2u);
  }

  /** Stream one row through the open RAM stream, optionally bit-inverting it. */
  XH_Status StreamMapped(const uint8_t *bits, uint32_t byte_count, bool invert) {
    uint8_t chunk[kChunkBytes];
    for (uint32_t offset = 0u; offset < byte_count;) {
      const uint32_t remaining = byte_count - offset;
      const uint32_t count = (remaining < kChunkBytes) ? remaining : kChunkBytes;
      if (invert) {
        for (uint32_t i = 0u; i < count; ++i) {
          chunk[i] = static_cast<uint8_t>(~bits[offset + i]);
        }
      } else {
        for (uint32_t i = 0u; i < count; ++i) {
          chunk[i] = bits[offset + i];
        }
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

  /** Fill the whole RAM window of ram_command with value. */
  XH_Status FillRam(uint8_t ram_command, uint8_t value) {
    XH_Status s = bus_.WriteCommandByte(0x11u, 0x03u);
    if (s == XH_STATUS_OK) {
      s = SetAddressWindow();
    }
    if (s == XH_STATUS_OK) {
      s = bus_.BeginStream(ram_command);
    }
    if (s != XH_STATUS_OK) {
      return s;
    }
    const uint32_t total = static_cast<uint32_t>(cfg_.ram_width_bytes) *
                           static_cast<uint32_t>(cfg_.height);
    s = StreamFilled(total, value);
    const XH_Status end = bus_.EndStream();
    return (s != XH_STATUS_OK) ? s : end;
  }

  Config cfg_;
  SpiDevice bus_;
  bool inited_ = false;
  bool asleep_ = false;
  bool layer_open_ = false;
  BitmapLayer layer_ = BitmapLayer::Primary;
  uint16_t rows_written_ = 0u;
};

}  // namespace v2
}  // namespace EPD
}  // namespace XH

#endif
