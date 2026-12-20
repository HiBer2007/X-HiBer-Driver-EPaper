#ifndef XH_EPD_V2_BSP_HAL_HPP
#define XH_EPD_V2_BSP_HAL_HPP

#include "xh_epd/core.hpp"

#ifdef XH_EPD_BSP_HAL1
#include "main.h"

namespace XH {
namespace EPD {
inline namespace v2 {

SpiOps MakeHalSpi(SPI_HandleTypeDef *hspi);
GpioOps MakeHalGpio();
GpioPin HalOutputPin(GPIO_TypeDef *port, uint16_t pin, uint32_t speed,
                     uint32_t pull = GPIO_NOPULL);
GpioPin HalInputPin(GPIO_TypeDef *port, uint16_t pin, uint32_t pull = GPIO_NOPULL);

}  // namespace v2
}  // namespace EPD
}  // namespace XH
#endif

#endif
