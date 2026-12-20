#include "xh_epd/bsp_hal.hpp"

#ifdef XH_EPD_BSP_HAL1

namespace XH {
namespace EPD {
inline namespace v2 {

namespace {

XH_Status FromHal(HAL_StatusTypeDef s)
{
  switch (s) {
    case HAL_OK: return XH_STATUS_OK;
    case HAL_BUSY: return XH_STATUS_BUSY;
    case HAL_TIMEOUT: return XH_STATUS_TIMEOUT;
    default: return XH_STATUS_FAILED;
  }
}

XH_Status GpioConfigure(void *, const GpioPin &pin)
{
  if ((pin.port == nullptr) || (pin.pin == 0u)) {
    return XH_STATUS_ARG_ERR;
  }
  GPIO_TypeDef *port = static_cast<GPIO_TypeDef *>(pin.port);
  if (port == GPIOA) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
#ifdef GPIOB
  } else if (port == GPIOB) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
#endif
#ifdef GPIOC
  } else if (port == GPIOC) {
    __HAL_RCC_GPIOC_CLK_ENABLE();
#endif
#ifdef GPIOD
  } else if (port == GPIOD) {
    __HAL_RCC_GPIOD_CLK_ENABLE();
#endif
  } else {
    return XH_STATUS_NOT_SUPPORT;
  }
  if (pin.mode == GPIO_MODE_OUTPUT_PP) {
    HAL_GPIO_WritePin(port, static_cast<uint16_t>(pin.pin), GPIO_PIN_SET);
  }
  GPIO_InitTypeDef init{};
  init.Pin = pin.pin;
  init.Mode = pin.mode;
  init.Pull = pin.pull;
  init.Speed = pin.speed;
  HAL_GPIO_Init(port, &init);
  return XH_STATUS_OK;
}

void GpioWrite(void *, const GpioPin &pin, bool high)
{
  HAL_GPIO_WritePin(static_cast<GPIO_TypeDef *>(pin.port),
                    static_cast<uint16_t>(pin.pin),
                    high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool GpioRead(void *, const GpioPin &pin)
{
  return HAL_GPIO_ReadPin(static_cast<GPIO_TypeDef *>(pin.port),
                          static_cast<uint16_t>(pin.pin)) == GPIO_PIN_SET;
}

XH_Status SpiBlocking(void *ctx, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
  if ((ctx == nullptr) || ((data == nullptr) && (len != 0u))) {
    return XH_STATUS_ARG_ERR;
  }
  if (len > 0xFFFFu) {
    return XH_STATUS_SIZE_ERR;
  }
  return FromHal(HAL_SPI_Transmit(static_cast<SPI_HandleTypeDef *>(ctx),
                                  const_cast<uint8_t *>(data),
                                  static_cast<uint16_t>(len), timeout_ms));
}

XH_Status SpiDma(void *ctx, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
  if ((ctx == nullptr) || ((data == nullptr) && (len != 0u))) {
    return XH_STATUS_ARG_ERR;
  }
  if (len > 0xFFFFu) {
    return XH_STATUS_SIZE_ERR;
  }
  SPI_HandleTypeDef *hspi = static_cast<SPI_HandleTypeDef *>(ctx);
  if (hspi->hdmatx == nullptr) {
    return XH_STATUS_NOT_SUPPORT;
  }
  XH_Status s = FromHal(HAL_SPI_Transmit_DMA(hspi, const_cast<uint8_t *>(data),
                                             static_cast<uint16_t>(len)));
  if (s != XH_STATUS_OK) {
    return s;
  }
  const uint32_t start = HAL_GetTick();
  while (hspi->State != HAL_SPI_STATE_READY) {
    if ((HAL_GetTick() - start) >= timeout_ms) {
      (void)HAL_SPI_Abort(hspi);
      return XH_STATUS_TIMEOUT;
    }
  }
  return (hspi->ErrorCode == HAL_SPI_ERROR_NONE) ? XH_STATUS_OK : XH_STATUS_FAILED;
}

}  // namespace

SpiOps MakeHalSpi(SPI_HandleTypeDef *hspi)
{
  SpiOps ops{};
  ops.ctx = hspi;
  ops.write = &SpiBlocking;
  ops.write_dma = &SpiDma;
  return ops;
}

GpioOps MakeHalGpio()
{
  GpioOps ops{};
  ops.configure = &GpioConfigure;
  ops.write = &GpioWrite;
  ops.read = &GpioRead;
  return ops;
}

GpioPin HalOutputPin(GPIO_TypeDef *port, uint16_t pin, uint32_t speed, uint32_t pull)
{
  GpioPin p{};
  p.port = port;
  p.pin = pin;
  p.mode = GPIO_MODE_OUTPUT_PP;
  p.pull = pull;
  p.speed = speed;
  return p;
}

GpioPin HalInputPin(GPIO_TypeDef *port, uint16_t pin, uint32_t pull)
{
  GpioPin p{};
  p.port = port;
  p.pin = pin;
  p.mode = GPIO_MODE_INPUT;
  p.pull = pull;
  p.speed = GPIO_SPEED_FREQ_LOW;
  return p;
}

}  // namespace v2
}  // namespace EPD
}  // namespace XH

#endif
