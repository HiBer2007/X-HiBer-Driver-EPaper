#ifndef XH_EPD_V2_ST7789_TFT240_HPP
#define XH_EPD_V2_ST7789_TFT240_HPP

#include "xh_epd/core.hpp"

#include "xh_os.h"

namespace XH {
namespace EPD {
inline namespace v2 {

/**
 * 2.4" 240x320 ST7789 TFT 的最小独立 STM32 驱动（RGB565，四线 SPI）。
 *
 * 这是 TFT，不是双稳态电子纸；没有 BUSY 握手。仅提供初始化、窗口、
 * 填充、单像素写入与旋转，不实现 LovyanGFX 之类的字体/图形/动画引擎。
 * 初始化流程采用公开的 ST7789 标准寄存器；参考工程只用于确认面板尺寸、
 * mode0/8bit、invert=true 与 rgb_order=false 的硬件事实，未经实物验证。
 */
class St7789Tft240 {
 public:
  struct Config {
    SpiOps spi;
    GpioOps gpio;
    GpioPin cs;
    GpioPin dc;
    GpioPin rst;
    GpioPin backlight;       ///< 可选：backlight.port==nullptr 时忽略。
    bool configure_pins = true;
    bool invert = true;      ///< 参考面板配置 invert=true。
    bool bgr_order = false;  ///< 参考面板配置 rgb_order=false。
    void *delay_ctx = nullptr;
    void (*delay_ms)(void *, uint32_t) = nullptr;
  };

  explicit St7789Tft240(const Config &cfg) : cfg_(cfg) {}
  St7789Tft240(const St7789Tft240 &) = delete;
  St7789Tft240 &operator=(const St7789Tft240 &) = delete;

  XH_Status Init()
  {
    if ((cfg_.spi.write == nullptr) || (cfg_.gpio.write == nullptr) ||
        (cfg_.configure_pins && (cfg_.gpio.configure == nullptr)) ||
        !Usable(cfg_.cs) || !Usable(cfg_.dc) || !Usable(cfg_.rst)) {
      return XH_STATUS_ARG_ERR;
    }
    if (cfg_.configure_pins) {
      XH_Status s = cfg_.gpio.configure(cfg_.gpio.ctx, cfg_.cs);
      if (s != XH_STATUS_OK) return s;
      s = cfg_.gpio.configure(cfg_.gpio.ctx, cfg_.dc);
      if (s != XH_STATUS_OK) return s;
      s = cfg_.gpio.configure(cfg_.gpio.ctx, cfg_.rst);
      if (s != XH_STATUS_OK) return s;
      if (Usable(cfg_.backlight)) {
        s = cfg_.gpio.configure(cfg_.gpio.ctx, cfg_.backlight);
        if (s != XH_STATUS_OK) return s;
      }
    }
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, true);
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.rst, true);
    inited_ = false;
    Delay(10u);
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.rst, false);
    Delay(20u);
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.rst, true);
    Delay(120u);

    XH_Status s = Command(0x01u);           /* SWRESET */
    if (s == XH_STATUS_OK) { Delay(150u); s = Command(0x11u); } /* SLPOUT */
    if (s == XH_STATUS_OK) {
      Delay(120u);
      s = CommandByte(0x3Au, 0x55u);        /* COLMOD: 16-bit RGB565 */
    }
    if (s == XH_STATUS_OK) s = CommandByte(0x36u, Madctl());
    if (s == XH_STATUS_OK) {
      const uint8_t porch[] = {0x0Cu, 0x0Cu, 0x00u, 0x33u, 0x33u};
      s = CommandData(0xB2u, porch, sizeof(porch));
    }
    if (s == XH_STATUS_OK) s = CommandByte(0xB7u, 0x35u);
    if (s == XH_STATUS_OK) s = CommandByte(0xBBu, 0x19u);
    if (s == XH_STATUS_OK) s = CommandByte(0xC0u, 0x2Cu);
    if (s == XH_STATUS_OK) s = CommandByte(0xC2u, 0x01u);
    if (s == XH_STATUS_OK) s = CommandByte(0xC3u, 0x12u);
    if (s == XH_STATUS_OK) s = CommandByte(0xC4u, 0x20u);
    if (s == XH_STATUS_OK) s = CommandByte(0xC6u, 0x0Fu);
    if (s == XH_STATUS_OK) {
      const uint8_t power[] = {0xA4u, 0xA1u};
      s = CommandData(0xD0u, power, sizeof(power));
    }
    if (s == XH_STATUS_OK) {
      const uint8_t gamma_pos[] = {
          0xD0u, 0x04u, 0x0Du, 0x11u, 0x13u, 0x2Bu, 0x3Fu,
          0x54u, 0x4Cu, 0x18u, 0x0Du, 0x0Bu, 0x1Fu, 0x23u};
      s = CommandData(0xE0u, gamma_pos, sizeof(gamma_pos));
    }
    if (s == XH_STATUS_OK) {
      const uint8_t gamma_neg[] = {
          0xD0u, 0x04u, 0x0Cu, 0x11u, 0x13u, 0x2Cu, 0x3Fu,
          0x44u, 0x51u, 0x2Fu, 0x1Fu, 0x1Fu, 0x20u, 0x23u};
      s = CommandData(0xE1u, gamma_neg, sizeof(gamma_neg));
    }
    if (s == XH_STATUS_OK) s = cmd_(cfg_, 0x21u); /* INVON: 参考 invert=true */
    if (s == XH_STATUS_OK) s = Command(0x13u);    /* NORON */
    if (s == XH_STATUS_OK) s = Command(0x29u);    /* DISPON */
    if (s == XH_STATUS_OK) {
      if (Usable(cfg_.backlight)) {
        cfg_.gpio.write(cfg_.gpio.ctx, cfg_.backlight, true);
      }
      inited_ = true;
    }
    return s;
  }

  bool Inited() const { return inited_; }
  uint16_t NativeWidth() const { return 240u; }
  uint16_t NativeHeight() const { return 320u; }
  uint16_t Width() const { return (rotation_ == 0u || rotation_ == 2u) ? 240u : 320u; }
  uint16_t Height() const { return (rotation_ == 0u || rotation_ == 2u) ? 320u : 240u; }

  /** rotation 0..3，对应 MADCTL 的 MV/MX/MY 组合。 */
  XH_Status SetRotation(uint8_t rotation)
  {
    if (rotation > 3u) return XH_STATUS_ARG_ERR;
    rotation_ = rotation;
    if (!inited_) return XH_STATUS_OK;
    return CommandByte(0x36u, Madctl());
  }

  XH_Status FillScreen(uint16_t rgb565)
  {
    if (!inited_) return XH_STATUS_STATE_ERR;
    XH_Status s = SetWindow(0u, 0u, Width() - 1u, Height() - 1u);
    if (s != XH_STATUS_OK) return s;
    s = Command(0x2Cu); /* RAMWR */
    if (s != XH_STATUS_OK) return s;
    uint8_t chunk[64];
    const uint8_t hi = static_cast<uint8_t>(rgb565 >> 8);
    const uint8_t lo = static_cast<uint8_t>(rgb565 & 0xFFu);
    for (uint32_t i = 0u; i < sizeof(chunk); i += 2u) {
      chunk[i] = hi;
      chunk[i + 1u] = lo;
    }
    uint32_t pixels = static_cast<uint32_t>(Width()) * Height();
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, true);
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, false);
    while ((pixels > 0u) && (s == XH_STATUS_OK)) {
      const uint32_t n = (pixels > 32u) ? 32u : pixels;
      s = cfg_.spi.write(cfg_.spi.ctx, chunk, n * 2u, 1000u);
      pixels -= n;
    }
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
    return s;
  }

  XH_Status DrawPixel(uint16_t x, uint16_t y, uint16_t rgb565)
  {
    if (!inited_) return XH_STATUS_STATE_ERR;
    if ((x >= Width()) || (y >= Height())) return XH_STATUS_OUT_OF_RANGE;
    XH_Status s = SetWindow(x, y, x, y);
    if (s != XH_STATUS_OK) return s;
    s = Command(0x2Cu);
    if (s != XH_STATUS_OK) return s;
    const uint8_t px[2] = {static_cast<uint8_t>(rgb565 >> 8),
                           static_cast<uint8_t>(rgb565 & 0xFFu)};
    return Data(px, sizeof(px));
  }

  XH_Status SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
  {
    if (!inited_) return XH_STATUS_STATE_ERR;
    if ((x0 > x1) || (y0 > y1) || (x1 >= Width()) || (y1 >= Height())) {
      return XH_STATUS_ARG_ERR;
    }
    const uint8_t xs[4] = {static_cast<uint8_t>((x0 >> 8) & 0xFFu),
                           static_cast<uint8_t>(x0 & 0xFFu),
                           static_cast<uint8_t>((x1 >> 8) & 0xFFu),
                           static_cast<uint8_t>(x1 & 0xFFu)};
    const uint8_t ys[4] = {static_cast<uint8_t>((y0 >> 8) & 0xFFu),
                           static_cast<uint8_t>(y0 & 0xFFu),
                           static_cast<uint8_t>((y1 >> 8) & 0xFFu),
                           static_cast<uint8_t>(y1 & 0xFFu)};
    XH_Status s = CommandData(0x2Au, xs, sizeof(xs));
    if (s == XH_STATUS_OK) s = CommandData(0x2Bu, ys, sizeof(ys));
    return s;
  }

 private:
  static bool Usable(const GpioPin &p)
  {
    return (p.port != nullptr) && (p.pin != 0u);
  }

  void Delay(uint32_t ms) const
  {
    if (ms == 0u) return;
    if (cfg_.delay_ms != nullptr) cfg_.delay_ms(cfg_.delay_ctx, ms);
    else XH_OS_v1_Delay(ms);
  }

  uint8_t Madctl() const
  {
    static const uint8_t m[4] = {0x00u, 0x60u, 0xC0u, 0xA0u};
    return static_cast<uint8_t>(m[rotation_ & 3u] |
                                (cfg_.bgr_order ? 0x08u : 0x00u));
  }

  static XH_Status cmd_(const Config &c, uint8_t command)
  {
    c.gpio.write(c.gpio.ctx, c.dc, false);
    c.gpio.write(c.gpio.ctx, c.cs, false);
    const XH_Status s = c.spi.write(c.spi.ctx, &command, 1u, 1000u);
    c.gpio.write(c.gpio.ctx, c.cs, true);
    return s;
  }

  XH_Status Command(uint8_t command) const { return cmd_(cfg_, command); }

  XH_Status Data(const uint8_t *data, uint32_t len) const
  {
    if ((data == nullptr) && (len != 0u)) return XH_STATUS_PTR_NULL;
    if (len == 0u) return XH_STATUS_OK;
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, true);
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, false);
    const XH_Status s = cfg_.spi.write(cfg_.spi.ctx, data, len, 1000u);
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
    return s;
  }

  XH_Status CommandData(uint8_t command, const uint8_t *data, uint32_t len) const
  {
    XH_Status s = Command(command);
    if (s == XH_STATUS_OK) s = Data(data, len);
    return s;
  }

  XH_Status CommandByte(uint8_t command, uint8_t value) const
  {
    return CommandData(command, &value, 1u);
  }

  Config cfg_;
  bool inited_ = false;
  uint8_t rotation_ = 0u;
};

}  // namespace v2
}  // namespace EPD
}  // namespace XH

#endif
