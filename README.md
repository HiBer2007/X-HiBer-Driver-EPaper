# X-HiBer-Driver-EPaper

多尺寸电子纸/小尺寸 TFT 可移植驱动集（C++17，OIHS 1.3）。  
本仓库用我们自己的分层结构重写各面板的**设备驱动部分**：

- `SpiDevice`：控制器无关的四线 SPI / GPIO 传输层，负责片选、DC、硬件复位、
  阻塞/DMA 写出与 DMA 不可用回退、完整 BUSY 周期等待和统计。
- 各控制器/面板类：只描述自己的几何、初始化命令、RAM 极性、刷新时序与休眠。
- `bsp_hal.hpp`：可选的 STM32 HAL1 适配器；主机测试用假 SPI/GPIO 后端。
- 示例/测试部分为自写，不照搬参考资料中的程序结构或“盲试”波形实验逻辑。

> **验证边界**：本仓库所有驱动已通过主机假后端测试并参与 STM32F103 交叉编译；
> 已有独立仓库的 YMC400300 4.2 寸三色屏已在 STM32F103 实物验证（全刷约 16.1s，正常显示）；
> 本仓库新移植的 2.13/2.9/WFH/JD/IL3895/TFT 面板**没有逐一接入实物验证**。
> 三色电子纸全刷很慢，禁止高频连续刷新；每帧必须等待 BUSY 释放且只在内容变化时刷新。

## 驱动一览

| 驱动类 / 头文件 | 参考屏幕 | 控制器 | 分辨率（驱动可见区） | 颜色 | BUSY 忙电平 |
|---|---|---|---|---|---|
| `Ssd1683Tri` `ssd1683_tri.hpp` | GDEY0213Z98 2.13" 三色；WFH0420 的 SSD1683 变体 | SSD1683 | 122×250（RAM 128 列）；变体 400×300 | 白/黑/红 | 高 |
| `Ssd1680Tri` `ssd1680_tri.hpp` | GDEY029 C90c / DEPG0290RNS 2.9" 三色 | SSD1680 | 128×296 | 白/黑/红 | 高 |
| `Uc8253Panel` `uc8253.hpp` | 2.9" 全新三色屏（长 384） | UC8253 | 168×384 | 白/黑/红 | 低 |
| `Wfh0420Panel` `wfh0420.hpp` | WFH0420CZ35LW 4.2" 三色 | 可选 UC8176、SSD1683、UC8276 | 400×300 | 白/黑/红 | 低（UC8176）/ 高（其余） |
| `Jd79661Panel` `jd79661.hpp` | KEGM021308T03 2.13" 三色 | JD79661 | 128×250（RAM 每行 32B，前 16B 可见） | 白/黑/红 | 低 |
| `Il3895Mono213` `il3895_213.hpp` | HINK-E0213A04-G01 2.13" 单色旧款 | IL3895 | 122×250（RAM 128 列） | 白/黑 | 高 |
| `St7789Tft240` `st7789_tft240.hpp` | 2.4" TFT（参考程序为 ESP32-C3） | ST7789 | 240×320 | RGB565 | 无 BUSY 脚 |

说明：

- **2.9 寸旧版 DEPG0290RNS** 与文件夹里的“SSD1680 长排线”测试共用
  `Ssd1680Tri` 驱动；参考代码也明确把它归为 SSD1680 / GDEM029C90 同类。
- **2.9 寸 UC8253** 的 ESP32-C3 与 ESP8266 两套参考程序使用同一组命令与
  168×384 几何，合并为一个驱动实现。
- **4.2 寸 SSD1683 的 YMC400300** 已单独在
  `X-HiBer-Driver-SSD1683` + `X-HiBer-Driver-YMC400300_042EABMFGN_R` 两仓库维护；
  本仓库 `Ssd1683Tri` 负责 2.13 与 WFH 变体，并可用于其它 3 色 SSD1683 玻璃。
- WFH 多 IC 版本必须显式选择 `WfhIc::Uc8176 / Ssd1683 / Uc8276`。没有把参考程序
  的“靠 BUSY 早晚猜 IC”逻辑写进驱动；控制芯片应由硬件资料或可靠的识别方法确定。
- `Jd79661Panel::DeepSleep()` 返回 `XH_STATUS_NOT_SUPPORT`：参考资料未给出经过
  验证的休眠命令，本实现不猜命令。
- `Il3895Mono213` 仅实现单色全刷；没有可验证的局刷/灰度路径。输入行按控制器
  Y 地址递减顺序流式写入（第 0 行先写，控制器游标从 Y=249 递减）。
- ST7789 为非电子纸 TFT，初始化使用公开的 ST7789 标准寄存器流程，仅作基础
  窗口/RGB565 填充/写像素支持，不等同于 LovyanGFX 的完整图形/字体/DMA 引擎。

## 统一 API

```cpp
#include "xh_epd/core.hpp"
#include "xh_epd/bsp_hal.hpp"
#include "xh_epd/drivers/ssd1680_tri.hpp"

using namespace XH::EPD::v2;

BusConfig bus;
bus.spi  = MakeHalSpi(&hspi1);
bus.gpio = MakeHalGpio();
bus.cs   = HalOutputPin(GPIOB, GPIO_PIN_10, GPIO_SPEED_FREQ_HIGH);
bus.dc   = HalOutputPin(GPIOB, GPIO_PIN_1,  GPIO_SPEED_FREQ_HIGH);
bus.rst  = HalOutputPin(GPIOB, GPIO_PIN_0,  GPIO_SPEED_FREQ_HIGH);
bus.busy = HalInputPin(GPIOB, GPIO_PIN_11, GPIO_NOPULL);
bus.write_mode = SpiWriteMode::Auto;
bus.dma_threshold = 32u;

Ssd1680Tri panel(bus);          // 或传入 Config 修改时序/分辨率
if (panel.Init() != XH_STATUS_OK) { /* 处理错误 */ }
if (panel.Clear(InkColor::White, true) != XH_STATUS_OK) { /* BUSY/IO 错误 */ }

const uint8_t row[16] = {0};
panel.BeginLayer(BitmapLayer::Primary);   // 输入 bit1=墨（黑/红），MSB 在左
panel.WriteRow(0, row, sizeof(row));      // y 必须从 0 顺序递增
// ... 其余行
panel.EndLayer(BitmapLayer::Primary);
panel.BeginLayer(BitmapLayer::Accent);    // 支持三色的型号
// ... 红墨行
panel.EndLayer(BitmapLayer::Accent);
panel.Commit(true);                        // 发送刷新并等待完整 BUSY 周期
panel.DeepSleep();
```

- 初始化时显式指定 CS/DC/RST/BUSY 引脚对象、引脚模式与速率（`HalOutputPin`/
  `HalInputPin` 或自建 `GpioPin`），SPI 模式/时钟由 MCU 的 SPI 外设配置决定；
  四线 SPI 数据格式固定为 Mode0、MSB first、8-bit。
- 所有数据/命令通过注入的 `SpiOps` / `GpioOps` 发送；可选 DMA 在
  `SpiWriteMode::Dma` 强制、`Auto` 达阈值尝试，后端返回 `NOT_SUPPORT` 时 Auto 回退阻塞。
- `WaitBusyCycle()` 先等 BUSY 到达忙电平（默认上限 50ms），再等释放；若 BUSY
  始终不拉高，刷新返回 `XH_STATUS_TIMEOUT`，不会提前下发深睡破坏波形。
- 面板层错误约定：
  - 未初始化/已休眠调用面板操作返回 `STATE_ERR`；Incomplete `EndLayer` 返回
    `SIZE_ERR` 且层保持打开，可继续补写剩余行后再次 `EndLayer`。
  - 校验 `y` 顺序、`byte_count`、空指针与颜色；不支持的硬件能力返回 `NOT_SUPPORT`。
  - 三色 SSD/JD/WFH/UC8253 输入约定相同：`Primary` bit1=黑色，`Accent` bit1=红/彩色；
    `Clear()` 的极性由各驱动内部按控制器要求转换。

## 主机测试与交叉编译

```powershell
# 主机单测（MinGW g++ 15.2，-Werror）
g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror `
  -I ..\X-HiBer-OS\Interface\include -I include `
  -DXH_EPAPER_VERSION_STRING=\"0.1.0\" `
  src\xh_epd_core.cpp tests\test_drivers.cpp -o test_epaper.exe
.\test_epaper.exe          # test_epaper: ALL PASS
```

测试用假 SPI/GPIO 后端记录每个 xfer，覆盖：

- SPI/GPIO 初始化校验、命令/数据、流式写入、DMA 成功与 `NOT_SUPPORT` 回退；
- 每个驱动的初始化命令/参数、全白/全黑/全红两平面逐字节极性；
- SSD1683/SSD1680 的 `0x20` 全刷、IL3895 的 `0xF9` 输出控制、LUT、`0xC0/C4/C3`
  电源状态机、UC8253 的低有效 BUSY 与 PON/POF、WFH 三种 IC、JD79661 的 bit0 在左反转；
- BUSY 晚拉高时完整忙周期仍能等待成功；BUSY 始终不拉高时返回 `TIMEOUT`。

STM32F103C8T6 工程把本仓库作为 OBJECT 对象库链接，HAL1 BSP 自动编入
（存在 `stm32cubemx` 目标）。交叉编译占用以主工程构建日志为准。

## 参考资料边界

硬件事实来自用户提供的 Arduino IDE 屏幕测试程序、GxEPD2 面板类/手册与 SSD1683
Rev1.0 数据手册。参考程序只用于确认引脚、命令码、初始化参数、RAM 极性、时序与
已知限制；新驱动采用独立的 `SpiDevice` + 面板类设计、独立状态机与自写测试，
没有复制其代码结构或波形实验逻辑。详见 `THIRD-PARTY-NOTICES.md`。

## 许可

本仓库原创代码按 **OIHS 1.3** 授权，附 `LICENSE` / `LICENSE.CN`；  
`SPDX-License-Identifier: LicenseRef-OIHS-1.3`。
