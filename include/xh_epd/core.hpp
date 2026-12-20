#ifndef XH_EPD_V2_CORE_HPP
#define XH_EPD_V2_CORE_HPP

#include <cstddef>
#include <cstdint>

#include "xh_def.h"

namespace XH {
namespace EPD {
inline namespace v2 {

enum class SpiWriteMode : uint8_t { Auto, Blocking, Dma };
enum class InkColor : uint8_t { White, Black, Red, Yellow };
enum class BitmapLayer : uint8_t { Primary, Accent };

struct GpioPin {
  void *port = nullptr;
  uint16_t pin = 0u;
  uint32_t mode = 0u;
  uint32_t pull = 0u;
  uint32_t speed = 0u;
};

struct GpioOps {
  void *ctx = nullptr;
  XH_Status (*configure)(void *, const GpioPin &) = nullptr;
  void (*write)(void *, const GpioPin &, bool) = nullptr;
  bool (*read)(void *, const GpioPin &) = nullptr;
};

struct SpiOps {
  void *ctx = nullptr;
  XH_Status (*write)(void *, const uint8_t *, uint32_t, uint32_t) = nullptr;
  XH_Status (*write_dma)(void *, const uint8_t *, uint32_t, uint32_t) = nullptr;
};

struct BusConfig {
  SpiOps spi;
  GpioOps gpio;
  GpioPin cs;
  GpioPin dc;
  GpioPin rst;
  GpioPin busy;
  bool configure_pins = true;
  SpiWriteMode write_mode = SpiWriteMode::Auto;
  uint32_t dma_threshold = 32u;
  uint32_t spi_timeout_ms = 1000u;
  uint32_t busy_poll_ms = 5u;
  void *delay_ctx = nullptr;
  void (*delay_ms)(void *, uint32_t) = nullptr;
};

struct DriverStats {
  uint32_t commands = 0u;
  uint32_t data_transfers = 0u;
  uint32_t dma_transfers = 0u;
  uint32_t busy_polls = 0u;
  uint32_t busy_timeouts = 0u;
  uint32_t io_errors = 0u;
};

/**
 * 控制器无关的四线 SPI/GPIO 传输层：片选、DC、硬件复位、流式数据、
 * DMA 自动回退与 BUSY 轮询。控制器/面板驱动只描述自己的命令协议。
 */
class SpiDevice {
 public:
  explicit SpiDevice(const BusConfig &cfg);
  ~SpiDevice();
  SpiDevice(const SpiDevice &) = delete;
  SpiDevice &operator=(const SpiDevice &) = delete;

  XH_Status Init();
  bool Inited() const { return inited_; }

  XH_Status WriteCommand(uint8_t command);
  XH_Status WriteData(const uint8_t *data, uint32_t len);
  XH_Status WriteCommandData(uint8_t command, const uint8_t *data, uint32_t len);
  XH_Status WriteCommandByte(uint8_t command, uint8_t data);
  XH_Status BeginStream(uint8_t command);
  XH_Status Stream(const uint8_t *data, uint32_t len);
  XH_Status EndStream();
  bool Streaming() const { return streaming_; }

  XH_Status HardwareReset(uint32_t pre_ms, uint32_t low_ms, uint32_t post_ms);
  bool ReadBusyPin() const;
  /** 轮询到 BUSY 不再处于 active_high 指定电平（不要求先观察到忙）。 */
  XH_Status WaitIdle(bool active_high, uint32_t timeout_ms, uint32_t poll_ms = 0u);
  /**
   * 完整忙周期：先在 assert_timeout_ms 内观察到 active_high 指定电平，
   * 再等它释放，最长 release_timeout_ms。刷新命令用这个接口，避免 BUSY
   * 尚未拉高就被误判成“已完成”而提前下发休眠。
   */
  XH_Status WaitBusyCycle(bool active_high, uint32_t assert_timeout_ms,
                          uint32_t release_timeout_ms, uint32_t poll_ms = 0u);

  void Delay(uint32_t ms) const;
  const BusConfig &Config() const { return cfg_; }
  const DriverStats &Stats() const { return stats_; }

 private:
  XH_Status Transfer(const uint8_t *data, uint32_t len);
  bool PinUsable(const GpioPin &pin) const;
  static uint32_t Min(uint32_t a, uint32_t b) { return a < b ? a : b; }

  BusConfig cfg_;
  DriverStats stats_;
  bool inited_ = false;
  bool streaming_ = false;
};

}  // namespace v2
}  // namespace EPD
}  // namespace XH

#endif
