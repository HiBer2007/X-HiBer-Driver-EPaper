#include "xh_epd/core.hpp"

#include "xh_os.h"

namespace XH {
namespace EPD {
inline namespace v2 {

namespace {
bool IsOk(XH_Status s) { return s == XH_STATUS_OK; }
}  // namespace

SpiDevice::SpiDevice(const BusConfig &cfg) : cfg_(cfg) {}

SpiDevice::~SpiDevice()
{
  if ((cfg_.gpio.write != nullptr) && PinUsable(cfg_.cs)) {
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
  }
}

bool SpiDevice::PinUsable(const GpioPin &pin) const
{
  return (pin.port != nullptr) && (pin.pin != 0u);
}

void SpiDevice::Delay(uint32_t ms) const
{
  if (ms == 0u) {
    return;
  }
  if (cfg_.delay_ms != nullptr) {
    cfg_.delay_ms(cfg_.delay_ctx, ms);
    return;
  }
  XH_OS_v1_Delay(ms);
}

XH_Status SpiDevice::Init()
{
  if (inited_) {
    return XH_STATUS_OK;
  }
  if ((cfg_.spi.write == nullptr) || (cfg_.gpio.write == nullptr) ||
      (cfg_.gpio.read == nullptr) ||
      (cfg_.configure_pins && (cfg_.gpio.configure == nullptr))) {
    return XH_STATUS_ARG_ERR;
  }
  if (!PinUsable(cfg_.cs) || !PinUsable(cfg_.dc) || !PinUsable(cfg_.rst) ||
      !PinUsable(cfg_.busy)) {
    return XH_STATUS_ARG_ERR;
  }
  if ((cfg_.busy_poll_ms == 0u) || (cfg_.spi_timeout_ms == 0u)) {
    return XH_STATUS_ARG_ERR;
  }
  if (cfg_.configure_pins) {
    const GpioPin *pins[4] = {&cfg_.cs, &cfg_.dc, &cfg_.rst, &cfg_.busy};
    for (uint32_t i = 0u; i < 4u; ++i) {
      const XH_Status s = cfg_.gpio.configure(cfg_.gpio.ctx, *pins[i]);
      if (!IsOk(s)) {
        stats_.io_errors++;
        return s;
      }
    }
  }
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, true);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.rst, true);
  inited_ = true;
  streaming_ = false;
  return XH_STATUS_OK;
}

XH_Status SpiDevice::Transfer(const uint8_t *data, uint32_t len)
{
  const bool want_dma = (cfg_.write_mode == SpiWriteMode::Dma) ||
      ((cfg_.write_mode == SpiWriteMode::Auto) && (cfg_.spi.write_dma != nullptr) &&
       (len >= cfg_.dma_threshold));
  if (want_dma && (cfg_.spi.write_dma != nullptr)) {
    const XH_Status s = cfg_.spi.write_dma(cfg_.spi.ctx, data, len, cfg_.spi_timeout_ms);
    if (IsOk(s)) {
      stats_.dma_transfers++;
      return XH_STATUS_OK;
    }
    if ((s != XH_STATUS_NOT_SUPPORT) || (cfg_.write_mode == SpiWriteMode::Dma)) {
      return s;
    }
  } else if (cfg_.write_mode == SpiWriteMode::Dma) {
    return XH_STATUS_NOT_SUPPORT;
  }
  return cfg_.spi.write(cfg_.spi.ctx, data, len, cfg_.spi_timeout_ms);
}

XH_Status SpiDevice::WriteCommand(uint8_t command)
{
  if (!inited_) {
    return XH_STATUS_STATE_ERR;
  }
  if (streaming_) {
    return XH_STATUS_BUSY;
  }
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, false);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, false);
  const XH_Status s = Transfer(&command, 1u);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
  stats_.commands++;
  if (!IsOk(s)) {
    stats_.io_errors++;
  }
  return s;
}

XH_Status SpiDevice::WriteData(const uint8_t *data, uint32_t len)
{
  if (!inited_) {
    return XH_STATUS_STATE_ERR;
  }
  if (streaming_) {
    return XH_STATUS_BUSY;
  }
  if ((data == nullptr) && (len != 0u)) {
    return XH_STATUS_PTR_NULL;
  }
  if (len == 0u) {
    return XH_STATUS_OK;
  }
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, true);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, false);
  const XH_Status s = Transfer(data, len);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
  stats_.data_transfers++;
  if (!IsOk(s)) {
    stats_.io_errors++;
  }
  return s;
}

XH_Status SpiDevice::WriteCommandData(uint8_t command, const uint8_t *data, uint32_t len)
{
  XH_Status s = WriteCommand(command);
  if (!IsOk(s) || (len == 0u)) {
    return s;
  }
  return WriteData(data, len);
}

XH_Status SpiDevice::WriteCommandByte(uint8_t command, uint8_t data)
{
  return WriteCommandData(command, &data, 1u);
}

XH_Status SpiDevice::BeginStream(uint8_t command)
{
  if (!inited_) {
    return XH_STATUS_STATE_ERR;
  }
  if (streaming_) {
    return XH_STATUS_BUSY;
  }
  const XH_Status s = WriteCommand(command);
  if (!IsOk(s)) {
    return s;
  }
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, true);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, false);
  streaming_ = true;
  return XH_STATUS_OK;
}

XH_Status SpiDevice::Stream(const uint8_t *data, uint32_t len)
{
  if (!streaming_) {
    return XH_STATUS_STATE_ERR;
  }
  if (len == 0u) {
    return XH_STATUS_OK;
  }
  if (data == nullptr) {
    return XH_STATUS_PTR_NULL;
  }
  const XH_Status s = Transfer(data, len);
  stats_.data_transfers++;
  if (!IsOk(s)) {
    stats_.io_errors++;
    cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
    streaming_ = false;
  }
  return s;
}

XH_Status SpiDevice::EndStream()
{
  if (!streaming_) {
    return XH_STATUS_STATE_ERR;
  }
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.cs, true);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.dc, true);
  streaming_ = false;
  return XH_STATUS_OK;
}

XH_Status SpiDevice::HardwareReset(uint32_t pre_ms, uint32_t low_ms, uint32_t post_ms)
{
  if (!inited_) {
    return XH_STATUS_STATE_ERR;
  }
  if (streaming_) {
    (void)EndStream();
  }
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.rst, true);
  Delay(pre_ms);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.rst, false);
  Delay(low_ms);
  cfg_.gpio.write(cfg_.gpio.ctx, cfg_.rst, true);
  Delay(post_ms);
  return XH_STATUS_OK;
}

bool SpiDevice::ReadBusyPin() const
{
  return cfg_.gpio.read(cfg_.gpio.ctx, cfg_.busy);
}

XH_Status SpiDevice::WaitIdle(bool active_high, uint32_t timeout_ms, uint32_t poll_ms)
{
  if (!inited_) {
    return XH_STATUS_STATE_ERR;
  }
  const uint32_t step = (poll_ms == 0u) ? cfg_.busy_poll_ms : poll_ms;
  uint32_t elapsed = 0u;
  for (;;) {
    stats_.busy_polls++;
    if (ReadBusyPin() != active_high) {
      return XH_STATUS_OK;
    }
    if (elapsed >= timeout_ms) {
      stats_.busy_timeouts++;
      return XH_STATUS_TIMEOUT;
    }
    const uint32_t wait = Min(step, timeout_ms - elapsed);
    Delay(wait);
    elapsed += wait;
  }
}

XH_Status SpiDevice::WaitBusyCycle(bool active_high, uint32_t assert_timeout_ms,
                                   uint32_t release_timeout_ms, uint32_t poll_ms)
{
  if (!inited_) {
    return XH_STATUS_STATE_ERR;
  }
  const uint32_t step = (poll_ms == 0u) ? cfg_.busy_poll_ms : poll_ms;
  uint32_t elapsed = 0u;
  bool asserted = false;
  for (;;) {
    stats_.busy_polls++;
    if (ReadBusyPin() == active_high) {
      asserted = true;
      break;
    }
    if (elapsed >= assert_timeout_ms) {
      break;
    }
    const uint32_t wait = Min(step, assert_timeout_ms - elapsed);
    Delay(wait);
    elapsed += wait;
  }
  if (!asserted) {
    stats_.busy_timeouts++;
    return XH_STATUS_TIMEOUT;
  }
  elapsed = 0u;
  for (;;) {
    stats_.busy_polls++;
    if (ReadBusyPin() != active_high) {
      return XH_STATUS_OK;
    }
    if (elapsed >= release_timeout_ms) {
      stats_.busy_timeouts++;
      return XH_STATUS_TIMEOUT;
    }
    const uint32_t wait = Min(step, release_timeout_ms - elapsed);
    Delay(wait);
    elapsed += wait;
  }
}

}  // namespace v2
}  // namespace EPD
}  // namespace XH
