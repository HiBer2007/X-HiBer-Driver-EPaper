#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

#include "xh_epd/core.hpp"
#include "xh_epd/drivers/il3895_213.hpp"
#include "xh_epd/drivers/jd79661.hpp"
#include "xh_epd/drivers/ssd1680_tri.hpp"
#include "xh_epd/drivers/ssd1683_tri.hpp"
#include "xh_epd/drivers/st7789_tft240.hpp"
#include "xh_epd/drivers/uc8253.hpp"
#include "xh_epd/drivers/wfh0420.hpp"

using namespace XH::EPD::v2;

extern "C" void XH_OS_v1_Delay(uint32_t ms)
{
  (void)ms;
}

namespace {

int g_failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
      ++g_failures;                                                            \
    }                                                                          \
  } while (0)

constexpr uint16_t kCs = 0x0001u;
constexpr uint16_t kDc = 0x0002u;
constexpr uint16_t kRst = 0x0004u;
constexpr uint16_t kBusy = 0x0008u;

struct Xfer {
  std::vector<uint8_t> bytes;
  bool dc_high = false;
  bool dma = false;
};

struct Fake {
  std::vector<Xfer> xfers;
  std::vector<uint32_t> configured;
  std::vector<uint8_t> busy_on_command;
  uint32_t busy_duration_ms = 30u;
  uint32_t now_ms = 0u;
  uint32_t busy_start_ms = 0u;
  uint32_t busy_until_ms = 0u;
  bool busy_active_high = true;
  bool dma_available = true;
  bool dma_returns_not_support = false;
  uint32_t dma_calls = 0u;
  uint32_t blocking_calls = 0u;
  bool level_cs = true;
  bool level_dc = true;
  bool level_rst = true;
  uint32_t rst_low_pulses = 0u;

  static Fake *Self(void *ctx) { return static_cast<Fake *>(ctx); }

  static XH_Status Configure(void *ctx, const GpioPin &pin)
  {
    Fake *f = Self(ctx);
    if ((pin.port == nullptr) || (pin.pin == 0u)) {
      return XH_STATUS_ARG_ERR;
    }
    f->configured.push_back(pin.pin);
    return XH_STATUS_OK;
  }

  static void Write(void *ctx, const GpioPin &pin, bool high)
  {
    Fake *f = Self(ctx);
    if (pin.pin == kCs) {
      f->level_cs = high;
    } else if (pin.pin == kDc) {
      f->level_dc = high;
    } else if (pin.pin == kRst) {
      if (!high && f->level_rst) {
        f->rst_low_pulses++;
      }
      f->level_rst = high;
    }
  }

  bool PhysicalBusy() const
  {
    return (now_ms >= busy_start_ms) && (now_ms < busy_until_ms);
  }

  static bool Read(void *ctx, const GpioPin &pin)
  {
    const Fake *f = Self(ctx);
    if (pin.pin != kBusy) {
      return false;
    }
    return f->busy_active_high ? f->PhysicalBusy() : !f->PhysicalBusy();
  }

  void OnCommandByte(uint8_t b)
  {
    if (std::find(busy_on_command.begin(), busy_on_command.end(), b) !=
        busy_on_command.end()) {
      busy_start_ms = now_ms;
      busy_until_ms = now_ms + busy_duration_ms;
    }
  }

  void Record(bool dc_high, const uint8_t *data, uint32_t len, bool dma)
  {
    Xfer x;
    x.dc_high = dc_high;
    x.dma = dma;
    if ((data != nullptr) && (len != 0u)) {
      x.bytes.assign(data, data + len);
    }
    xfers.push_back(x);
    if (!dc_high && (len == 1u)) {
      OnCommandByte(data[0]);
    }
  }

  static XH_Status SpiBlocking(void *ctx, const uint8_t *data, uint32_t len, uint32_t)
  {
    Fake *f = Self(ctx);
    f->blocking_calls++;
    f->Record(f->level_dc, data, len, false);
    return XH_STATUS_OK;
  }

  static XH_Status SpiDma(void *ctx, const uint8_t *data, uint32_t len, uint32_t)
  {
    Fake *f = Self(ctx);
    if (f->dma_returns_not_support) {
      return XH_STATUS_NOT_SUPPORT;
    }
    if (!f->dma_available) {
      return XH_STATUS_FAILED;
    }
    f->dma_calls++;
    f->Record(f->level_dc, data, len, true);
    return XH_STATUS_OK;
  }

  static void Delay(void *ctx, uint32_t ms)
  {
    Self(ctx)->now_ms += ms;
  }

  BusConfig Config(SpiWriteMode mode = SpiWriteMode::Auto, uint32_t threshold = 32u)
  {
    BusConfig c{};
    c.spi.ctx = this;
    c.spi.write = &Fake::SpiBlocking;
    c.spi.write_dma = &Fake::SpiDma;
    c.gpio.ctx = this;
    c.gpio.configure = &Fake::Configure;
    c.gpio.write = &Fake::Write;
    c.gpio.read = &Fake::Read;
    const void *port = reinterpret_cast<const void *>(static_cast<uintptr_t>(0x40011000u));
    c.cs.port = const_cast<void *>(port);
    c.cs.pin = kCs;
    c.dc = c.cs;
    c.dc.pin = kDc;
    c.rst = c.cs;
    c.rst.pin = kRst;
    c.busy = c.cs;
    c.busy.pin = kBusy;
    c.write_mode = mode;
    c.dma_threshold = threshold;
    c.busy_poll_ms = 5u;
    c.delay_ctx = this;
    c.delay_ms = &Fake::Delay;
    return c;
  }

  void ClearCaptured() { xfers.clear(); }

  void ClearBusy()
  {
    busy_start_ms = 0u;
    busy_until_ms = 0u;
  }

  std::vector<uint8_t> Plane(uint8_t command) const
  {
    std::vector<uint8_t> out;
    uint8_t current = 0u;
    for (const auto &x : xfers) {
      if (!x.dc_high) {
        if (!x.bytes.empty()) {
          current = x.bytes[0];
        }
      } else if (current == command) {
        out.insert(out.end(), x.bytes.begin(), x.bytes.end());
      }
    }
    return out;
  }

  bool HasCommand(uint8_t command) const
  {
    for (const auto &x : xfers) {
      if (!x.dc_high && (x.bytes.size() == 1u) && (x.bytes[0] == command)) {
        return true;
      }
    }
    return false;
  }

  std::vector<uint8_t> CommandData(uint8_t command) const
  {
    std::vector<uint8_t> out;
    for (std::size_t i = 0u; i + 1u < xfers.size(); ++i) {
      if (!xfers[i].dc_high && (xfers[i].bytes.size() == 1u) &&
          (xfers[i].bytes[0] == command) && xfers[i + 1u].dc_high) {
        out.insert(out.end(), xfers[i + 1u].bytes.begin(), xfers[i + 1u].bytes.end());
        break;
      }
    }
    return out;
  }
};

bool AllEqual(const std::vector<uint8_t> &v, uint8_t value)
{
  if (v.empty()) {
    return false;
  }
  for (uint8_t b : v) {
    if (b != value) {
      return false;
    }
  }
  return true;
}

std::vector<uint8_t> Bytes(std::initializer_list<uint8_t> list)
{
  return std::vector<uint8_t>(list);
}

template <typename Panel>
void InitPanel(Panel &panel, Fake &fake, std::initializer_list<uint8_t> busy_cmds)
{
  static uint32_t seq = 0u;
  ++seq;
  fake.busy_on_command.assign(busy_cmds.begin(), busy_cmds.end());
  CHECK(panel.Init() == XH_STATUS_OK);
  CHECK(panel.Inited());
  (void)seq;
  /* Init 结束后片选/复位必须为高；DC 空闲电平不强制。 */
  CHECK(fake.level_cs && fake.level_rst);
  CHECK(fake.configured.size() == 4u);
}

// ---------------------------------------------------------------------------
// SSD1683 2.13" 250x122 visible tri-color
// ---------------------------------------------------------------------------
void TestSsd1683_213()
{
  Fake fake;
  Ssd1683Tri::Config cfg;
  cfg.bus = fake.Config();
  cfg.width = 122u;
  cfg.ram_width_bytes = 16u;
  cfg.height = 250u;
  cfg.mux = 250u;
  cfg.send_update_control1 = true;
  Ssd1683Tri p(cfg);
  InitPanel(p, fake, {0x20u});
  CHECK(p.Width() == 122u && p.Height() == 250u);
  CHECK(fake.HasCommand(0x12u));
  CHECK(fake.CommandData(0x01u) == Bytes({0xF9u, 0x00u, 0x00u}));
  CHECK(fake.CommandData(0x21u) == Bytes({0x00u, 0x80u}));
  CHECK(fake.CommandData(0x3Cu) == Bytes({0x05u}));
  CHECK(fake.CommandData(0x18u) == Bytes({0x80u}));
  CHECK(fake.CommandData(0x44u) == Bytes({0x00u, 0x0Fu}));
  CHECK(fake.CommandData(0x45u) == Bytes({0x00u, 0x00u, 0xF9u, 0x00u}));
  fake.ClearCaptured();
  fake.busy_on_command.clear();
  fake.ClearBusy();
  p.Refresh();
  CHECK(p.Stats().busy_timeouts == 1u);
  /* 未观察到 BUSY 变忙：Refresh 必须失败，不能误报成功。 */
  CHECK(p.Stats().commands >= 3u);

  fake.ClearBusy();
  fake.busy_on_command = {0x20u};
  fake.busy_duration_ms = 30u;
  const uint32_t t0 = fake.now_ms;
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Red, true) == XH_STATUS_OK);
  CHECK(fake.now_ms >= t0 + 30u);
  CHECK(AllEqual(fake.Plane(0x24u), 0xFFu));
  CHECK(AllEqual(fake.Plane(0x26u), 0xFFu));
  CHECK(fake.Plane(0x24u).size() == 4000u);
  CHECK(fake.Plane(0x26u).size() == 4000u);
  CHECK(fake.HasCommand(0x22u) && fake.CommandData(0x22u) == Bytes({0xF7u}));
  CHECK(fake.HasCommand(0x20u));

  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Black, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x24u), 0x00u));
  CHECK(AllEqual(fake.Plane(0x26u), 0x00u));
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::White, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x24u), 0xFFu));
  CHECK(AllEqual(fake.Plane(0x26u), 0x00u));
  CHECK(p.Clear(InkColor::Yellow, false) == XH_STATUS_NOT_SUPPORT);
  fake.ClearCaptured();
  CHECK(p.DeepSleep() == XH_STATUS_OK);
  CHECK(p.Asleep());
  CHECK(fake.HasCommand(0x10u) && fake.CommandData(0x10u) == Bytes({0x01u}));
  CHECK(p.Refresh() == XH_STATUS_STATE_ERR);
  CHECK(p.Clear(InkColor::White, false) == XH_STATUS_STATE_ERR);
}

// ---------------------------------------------------------------------------
// SSD1683 4.2" geometry parameterization + DMA fallback
// ---------------------------------------------------------------------------
void TestSsd1683_420()
{
  Fake fake;
  fake.dma_returns_not_support = true;
  Ssd1683Tri::Config cfg;
  cfg.bus = fake.Config(SpiWriteMode::Auto, 32u);
  cfg.width = 400u;
  cfg.ram_width_bytes = 50u;
  cfg.height = 300u;
  cfg.mux = 300u;
  cfg.send_update_control1 = false;
  Ssd1683Tri p(cfg);
  InitPanel(p, fake, {0x20u});
  CHECK(!fake.HasCommand(0x21u));
  CHECK(fake.CommandData(0x44u) == Bytes({0x00u, 0x31u}));
  CHECK(fake.CommandData(0x45u) == Bytes({0x00u, 0x00u, 0x2Bu, 0x01u}));
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Red, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x24u), 0xFFu));
  CHECK(AllEqual(fake.Plane(0x26u), 0xFFu));
  CHECK(fake.Plane(0x24u).size() == 15000u);
  CHECK(fake.dma_calls == 0u); /* DMA 返回 NOT_SUPPORT 后自动回退阻塞。 */
  CHECK(p.Stats().io_errors == 0u);
  CHECK(p.Stats().dma_transfers == 0u);
  CHECK(fake.blocking_calls > 300u);

  Fake fast_dma;
  auto cfg2 = cfg;
  cfg2.bus = fast_dma.Config(SpiWriteMode::Auto, 32u);
  Ssd1683Tri p2(cfg2);
  InitPanel(p2, fast_dma, {0x20u});
  fast_dma.ClearCaptured();
  CHECK(p2.Clear(InkColor::Black, false) == XH_STATUS_OK);
  CHECK(fast_dma.dma_calls > 0u);
  CHECK(p2.Stats().dma_transfers == fast_dma.dma_calls);
  CHECK(p2.Stats().io_errors == 0u);
}

// ---------------------------------------------------------------------------
// SSD1680 2.9" 128x296 tri-color (C90c / DEPG0290RNS)
// ---------------------------------------------------------------------------
void TestSsd1680()
{
  Fake fake;
  Ssd1680Tri::Config cfg;
  cfg.bus = fake.Config();
  Ssd1680Tri p(cfg);
  InitPanel(p, fake, {0x20u});
  CHECK(p.Width() == 128u && p.Height() == 296u);
  CHECK(fake.CommandData(0x01u) == Bytes({0x27u, 0x01u, 0x00u}));
  CHECK(fake.CommandData(0x21u) == Bytes({0x00u, 0x80u}));
  CHECK(fake.CommandData(0x44u) == Bytes({0x00u, 0x0Fu}));
  CHECK(fake.CommandData(0x45u) == Bytes({0x00u, 0x00u, 0x27u, 0x01u}));
  fake.ClearCaptured();
  fake.busy_on_command = {0x20u};
  fake.busy_duration_ms = 25u;
  const uint32_t t0 = fake.now_ms;
  CHECK(p.Clear(InkColor::Red, true) == XH_STATUS_OK);
  CHECK(fake.now_ms >= t0 + 25u);
  CHECK(fake.Plane(0x24u).size() == 4736u);
  CHECK(fake.Plane(0x26u).size() == 4736u);
  CHECK(AllEqual(fake.Plane(0x24u), 0xFFu));
  CHECK(AllEqual(fake.Plane(0x26u), 0xFFu));
  CHECK(fake.HasCommand(0x22u) && fake.CommandData(0x22u) == Bytes({0xF7u}));
  fake.ClearCaptured();
  CHECK(p.DeepSleep() == XH_STATUS_OK);
  CHECK(p.Asleep());
  CHECK(fake.HasCommand(0x10u) && fake.CommandData(0x10u) == Bytes({0x01u}));
}

// ---------------------------------------------------------------------------
// UC8253 2.9" 168x384 tri-color, BUSY 低有效
// ---------------------------------------------------------------------------
void TestUc8253()
{
  Fake fake;
  fake.busy_active_high = false;
  Uc8253Panel::Config cfg;
  cfg.bus = fake.Config();
  Uc8253Panel p(cfg);
  InitPanel(p, fake, {0x04u});
  CHECK(p.Width() == 168u && p.Height() == 384u);
  CHECK(fake.HasCommand(0x04u));
  CHECK(fake.CommandData(0x00u) == Bytes({0x0Fu}));
  CHECK(fake.CommandData(0x61u) == Bytes({0xA8u, 0x01u, 0x80u}));
  CHECK(fake.CommandData(0x50u) == Bytes({0x77u}));
  CHECK(p.Stats().busy_timeouts == 0u);
  fake.busy_on_command = {0x04u, 0x12u};
  fake.busy_duration_ms = 35u;
  const uint32_t t0 = fake.now_ms;
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Red, true) == XH_STATUS_OK);
  CHECK(fake.now_ms >= t0 + 35u);
  CHECK(fake.Plane(0x10u).size() == 8064u);
  CHECK(fake.Plane(0x13u).size() == 8064u);
  CHECK(AllEqual(fake.Plane(0x10u), 0xFFu));
  CHECK(AllEqual(fake.Plane(0x13u), 0x00u));
  CHECK(fake.HasCommand(0x12u) && fake.HasCommand(0x02u));
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Black, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x10u), 0x00u));
  CHECK(AllEqual(fake.Plane(0x13u), 0xFFu));
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::White, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x10u), 0xFFu));
  CHECK(AllEqual(fake.Plane(0x13u), 0xFFu));
  CHECK(p.Clear(InkColor::Yellow, false) == XH_STATUS_ARG_ERR);
  fake.ClearCaptured();
  fake.busy_on_command.clear();
  fake.ClearBusy();
  p.Refresh(); /* 未配置 0x12 busy：必须超时，不能把未刷新当作成功。 */
  CHECK(p.Stats().busy_timeouts >= 1u);

  Fake failing;
  failing.busy_active_high = false;
  Uc8253Panel::Config c2;
  c2.bus = failing.Config();
  Uc8253Panel p2(c2);
  failing.busy_on_command.clear();
  failing.ClearBusy();
  /* PON 0x04 必须观察到 BUSY；不触发时 Init 返回 TIMEOUT。 */
  CHECK(p2.Init() == XH_STATUS_TIMEOUT);
  CHECK(failing.HasCommand(0x04u));
  CHECK(p2.Stats().busy_timeouts == 1u);
}

// ---------------------------------------------------------------------------
// WFH0420CZ35LW 4.2" 400x300: three controller variants
// ---------------------------------------------------------------------------
void TestWfhVariant(WfhIc ic)
{
  Fake fake;
  Wfh0420Panel::Config cfg;
  cfg.bus = fake.Config();
  cfg.ic = ic;
  Wfh0420Panel p(cfg);
  if (ic == WfhIc::Uc8176) {
    fake.busy_active_high = false;
    InitPanel(p, fake, {0x04u});
    CHECK(!fake.HasCommand(0x12u));
  } else if (ic == WfhIc::Ssd1683) {
    fake.busy_active_high = true;
    InitPanel(p, fake, {0x20u});
    CHECK(fake.CommandData(0x12u).empty());
    CHECK(fake.HasCommand(0x12u));
  } else {
    fake.busy_active_high = true;
    InitPanel(p, fake, {});
    CHECK(fake.CommandData(0x00u) == Bytes({0x0Fu, 0x29u}));
    CHECK(fake.CommandData(0x61u) == Bytes({0x01u, 0x90u, 0x01u, 0x2Cu}));
    CHECK(fake.CommandData(0x50u) == Bytes({0x77u}));
  }
  CHECK(p.Width() == 400u && p.Height() == 300u);
  CHECK(p.Stats().io_errors == 0u);
  fake.ClearCaptured();
  fake.busy_on_command = {0x12u, 0x20u};
  fake.busy_duration_ms = 40u;
  const uint32_t t0 = fake.now_ms;
  CHECK(p.Clear(InkColor::Red, true) == XH_STATUS_OK);
  CHECK(fake.now_ms >= t0 + 40u);
  const uint8_t primary = (ic == WfhIc::Ssd1683) ? 0x24u : 0x10u;
  const uint8_t accent = (ic == WfhIc::Ssd1683) ? 0x26u : 0x13u;
  CHECK(fake.Plane(primary).size() == 15000u);
  CHECK(fake.Plane(accent).size() == 15000u);
  CHECK(AllEqual(fake.Plane(primary), 0xFFu));
  const uint8_t red_plane = (ic == WfhIc::Uc8176) ? 0x00u : 0xFFu;
  CHECK(AllEqual(fake.Plane(accent), red_plane));
  if (ic == WfhIc::Ssd1683) {
    CHECK(fake.CommandData(0x22u) == Bytes({0xF7u}));
    CHECK(fake.HasCommand(0x20u));
  } else if (ic == WfhIc::Uc8276) {
    CHECK(fake.HasCommand(0x12u));
    CHECK(fake.CommandData(0x12u).empty());
  }
  fake.ClearBusy();
  fake.ClearCaptured();
  CHECK(p.DeepSleep() == XH_STATUS_OK);
  CHECK(p.Asleep());
  if (ic == WfhIc::Ssd1683) {
    CHECK(fake.HasCommand(0x10u) && fake.CommandData(0x10u) == Bytes({0x01u}));
  } else {
    CHECK(fake.HasCommand(0x02u));
    CHECK(fake.HasCommand(0x07u) && fake.CommandData(0x07u) == Bytes({0xA5u}));
  }
  CHECK(p.Clear(InkColor::White, false) == XH_STATUS_STATE_ERR);
}

void TestWfhAll()
{
  TestWfhVariant(WfhIc::Uc8176);
  TestWfhVariant(WfhIc::Ssd1683);
  TestWfhVariant(WfhIc::Uc8276);
}

// ---------------------------------------------------------------------------
// JD79661 2.13" KEGM021308T03: 128x250 visible, 32B RAM row, reversed bit order
// ---------------------------------------------------------------------------
void TestJd79661()
{
  Fake fake;
  fake.busy_active_high = false;
  Jd79661Panel::Config cfg;
  cfg.bus = fake.Config();
  Jd79661Panel p(cfg);
  InitPanel(p, fake, {0x04u});
  CHECK(p.Width() == 128u && p.Height() == 250u);
  CHECK(fake.CommandData(0xE9u) == Bytes({0x01u}));
  CHECK(fake.CommandData(0x00u) == Bytes({0x0Fu, 0x29u}));
  CHECK(fake.CommandData(0x61u) == Bytes({0x00u, 0xFAu, 0x00u, 0x80u}));
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Black, false) == XH_STATUS_OK);
  std::vector<uint8_t> bw = fake.Plane(0x10u);
  std::vector<uint8_t> rd = fake.Plane(0x13u);
  CHECK(bw.size() == 8000u && rd.size() == 8000u);
  CHECK(AllEqual(bw, 0xFFu) == false);
  for (uint16_t y = 0u; y < 250u; ++y) {
    const std::size_t off = static_cast<std::size_t>(y) * 32u;
    bool ok_bw = true;
    bool ok_rd = true;
    for (uint32_t b = 0u; b < 32u; ++b) {
      ok_bw = ok_bw && (bw[off + b] == ((b < 16u) ? 0x00u : 0xFFu));
      ok_rd = ok_rd && (rd[off + b] == 0xFFu);
    }
    CHECK(ok_bw && ok_rd);
    if (g_failures != 0) {
      break;
    }
  }
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Red, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x10u), 0xFFu));
  bw = fake.Plane(0x13u);
  CHECK(bw.size() == 8000u);
  bool red_ok = true;
  for (uint16_t y = 0u; y < 250u; ++y) {
    const std::size_t off = static_cast<std::size_t>(y) * 32u;
    for (uint32_t b = 0u; b < 32u; ++b) {
      red_ok = red_ok && (bw[off + b] == ((b < 16u) ? 0x00u : 0xFFu));
    }
  }
  CHECK(red_ok);
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::White, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x10u), 0xFFu));
  CHECK(AllEqual(fake.Plane(0x13u), 0xFFu));
  fake.busy_on_command = {0x12u};
  fake.busy_duration_ms = 45u;
  const uint32_t t0 = fake.now_ms;
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Black, true) == XH_STATUS_OK);
  CHECK(fake.now_ms >= t0 + 45u + cfg.post_refresh_ms);
  CHECK(fake.CommandData(0x50u) == Bytes({0x37u}));
  CHECK(fake.CommandData(0x12u) == Bytes({0x00u}));
  CHECK(p.DeepSleep() == XH_STATUS_NOT_SUPPORT);
  CHECK(!p.Asleep());

  /* 单独验证 MSB-left 输入映射到控制器 bit0=left。 */
  Fake bitfake;
  bitfake.busy_active_high = false;
  Jd79661Panel::Config c2;
  c2.bus = bitfake.Config(SpiWriteMode::Blocking);
  Jd79661Panel p2(c2);
  bitfake.busy_on_command = {0x04u};
  CHECK(p2.Init() == XH_STATUS_OK);
  bitfake.ClearCaptured();
  CHECK(p2.BeginLayer(BitmapLayer::Primary) == XH_STATUS_OK);
  const uint8_t bits[16] = {0x80u, 0x01u, 0xAAu, 0x55u, 0, 0, 0, 0,
                            0, 0, 0, 0, 0, 0, 0, 0};
  CHECK(p2.WriteRow(0u, bits, 16u) == XH_STATUS_OK);
  CHECK(p2.EndLayer(BitmapLayer::Primary) == XH_STATUS_SIZE_ERR);
  CHECK(bitfake.Plane(0x10u).size() == 32u);
  const auto row = bitfake.Plane(0x10u);
  CHECK(row.size() >= 16u && row[0] == 0xFEu && row[1] == 0x7Fu &&
        row[2] == 0xAAu && row[3] == 0x55u);
}

// ---------------------------------------------------------------------------
// Legacy IL3895 2.13" 122x250 mono
// ---------------------------------------------------------------------------
void TestIl3895()
{
  Fake fake;
  fake.busy_on_command = {0x20u};
  fake.busy_duration_ms = 20u;
  Il3895Mono213::Config cfg;
  cfg.bus = fake.Config();
  Il3895Mono213 p(cfg);
  CHECK(p.Init() == XH_STATUS_OK);
  CHECK(p.Inited());
  CHECK(p.Width() == 122u && p.Height() == 250u);
  CHECK(fake.CommandData(0x01u) == Bytes({0xF9u, 0x00u, 0x00u}));
  CHECK(fake.CommandData(0x0Cu) == Bytes({0xD7u, 0xD6u, 0x9Du}));
  CHECK(fake.CommandData(0x2Cu) == Bytes({0xA8u}));
  CHECK(fake.CommandData(0x3Au) == Bytes({0x1Au}));
  CHECK(fake.CommandData(0x3Bu) == Bytes({0x08u}));
  const auto lut = fake.CommandData(0x32u);
  CHECK(lut.size() == 29u && lut[0] == 0x22u && lut[1] == 0x55u &&
        lut[16] == 0x1Eu && lut[24] == 0x01u);
  CHECK(fake.HasCommand(0x22u));
  CHECK(fake.CommandData(0x11u) == Bytes({0x01u}));
  CHECK(fake.CommandData(0x44u) == Bytes({0x00u, 0x0Fu}));
  CHECK(fake.CommandData(0x45u) == Bytes({0xF9u, 0x00u, 0x00u, 0x00u}));
  CHECK(fake.CommandData(0x4Fu) == Bytes({0xF9u, 0x00u}));

  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Red, false) == XH_STATUS_NOT_SUPPORT);
  CHECK(p.BeginLayer(BitmapLayer::Accent) == XH_STATUS_NOT_SUPPORT);
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::White, false) == XH_STATUS_OK);
  CHECK(fake.Plane(0x24u).size() == 4000u);
  CHECK(AllEqual(fake.Plane(0x24u), 0xFFu));
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::Black, false) == XH_STATUS_OK);
  CHECK(AllEqual(fake.Plane(0x24u), 0x00u));
  fake.busy_on_command = {0x20u};
  fake.busy_duration_ms = 25u;
  const uint32_t t0 = fake.now_ms;
  fake.ClearCaptured();
  CHECK(p.Clear(InkColor::White, true) == XH_STATUS_OK);
  CHECK(fake.now_ms >= t0 + 25u);
  CHECK(fake.CommandData(0x22u) == Bytes({0xC4u}));
  const auto x0 = fake.Plane(0x24u);
  CHECK(x0.size() == 4000u && AllEqual(x0, 0xFFu));

  /* 刷新后再次写屏应重新上电（0xC0）并恢复窗口。 */
  fake.ClearCaptured();
  CHECK(p.BeginLayer(BitmapLayer::Primary) == XH_STATUS_OK);
  CHECK(fake.HasCommand(0x22u) && fake.CommandData(0x22u) == Bytes({0xC0u}));
  CHECK(p.EndLayer(BitmapLayer::Primary) == XH_STATUS_SIZE_ERR);
  CHECK(p.DeepSleep() == XH_STATUS_BUSY);
  const uint8_t row_zero[16] = {0};
  for (uint16_t y = 0u; y < 250u; ++y) {
    CHECK(p.WriteRow(y, row_zero, 16u) == XH_STATUS_OK);
  }
  CHECK(p.EndLayer(BitmapLayer::Primary) == XH_STATUS_OK);

  fake.busy_duration_ms = 20u;
  fake.ClearCaptured();
  CHECK(p.DeepSleep() == XH_STATUS_OK);
  CHECK(p.Asleep());
  CHECK(fake.HasCommand(0x10u) && fake.CommandData(0x10u) == Bytes({0x01u}));
  CHECK(p.Refresh() == XH_STATUS_STATE_ERR);
}

void TestCoreValidationAndCycle()
{
  Fake fake;
  BusConfig bad{};
  SpiDevice d0(bad);
  CHECK(d0.Init() == XH_STATUS_ARG_ERR);
  auto cfg = fake.Config(SpiWriteMode::Blocking);
  cfg.busy_poll_ms = 0u;
  SpiDevice d1(cfg);
  CHECK(d1.Init() == XH_STATUS_ARG_ERR);
  cfg.busy_poll_ms = 5u;
  SpiDevice d(cfg);
  CHECK(d.Init() == XH_STATUS_OK);
  CHECK(d.Init() == XH_STATUS_OK); /* 幂等 */
  CHECK(fake.configured.size() == 4u);
  CHECK(d.WriteCommand(0xAAu) == XH_STATUS_OK);
  const uint8_t buf[3] = {1u, 2u, 3u};
  CHECK(d.WriteCommandData(0xBBu, buf, 3u) == XH_STATUS_OK);
  CHECK(fake.xfers.size() == 3u);
  CHECK(d.BeginStream(0xCCu) == XH_STATUS_OK);
  CHECK(d.WriteCommand(0x11u) == XH_STATUS_BUSY);
  CHECK(d.WriteData(buf, 1u) == XH_STATUS_BUSY);
  CHECK(d.Stream(buf, 3u) == XH_STATUS_OK);
  CHECK(d.EndStream() == XH_STATUS_OK);
  CHECK(d.EndStream() == XH_STATUS_STATE_ERR);

  /* BUSY 延迟出现：no busy -> assert timeout; busy 30ms later -> cycle works. */
  fake.ClearBusy();
  fake.busy_on_command.clear();
  CHECK(d.WaitBusyCycle(true, 20u, 100u) == XH_STATUS_TIMEOUT);
  fake.ClearBusy();
  fake.busy_start_ms = fake.now_ms + 5u;
  fake.busy_until_ms = fake.now_ms + 20u;
  /* BUSY 晚于命令数毫秒才拉高：等待完整忙周期，而不是读到低电平就返回。 */
  CHECK(d.WaitBusyCycle(true, 15u, 100u) == XH_STATUS_OK);
  CHECK(fake.now_ms >= fake.busy_until_ms);
  fake.ClearBusy();
  fake.busy_on_command = {0xDDu};
  fake.busy_duration_ms = 25u;
  CHECK(d.WriteCommand(0xDDu) == XH_STATUS_OK);
  CHECK(d.WaitBusyCycle(true, 10u, 200u) == XH_STATUS_OK);
  CHECK(fake.PhysicalBusy() == false);
}

// ---------------------------------------------------------------------------
// 2.4" ST7789 TFT 240x320 RGB565: no BUSY, standard register flow + fill
// ---------------------------------------------------------------------------
void TestSt7789()
{
  Fake fake;
  const BusConfig bus = fake.Config(SpiWriteMode::Blocking);
  St7789Tft240::Config cfg;
  cfg.spi = bus.spi;
  cfg.gpio = bus.gpio;
  cfg.cs = bus.cs;
  cfg.dc = bus.dc;
  cfg.rst = bus.rst;
  cfg.delay_ctx = &fake;
  cfg.delay_ms = &Fake::Delay;
  St7789Tft240 tft(cfg);
  CHECK(tft.Init() == XH_STATUS_OK);
  CHECK(tft.Inited());
  CHECK(fake.configured.size() == 3u);
  CHECK(fake.HasCommand(0x01u) && fake.HasCommand(0x11u) &&
        fake.HasCommand(0x29u));
  CHECK(fake.CommandData(0x3Au) == Bytes({0x55u}));
  CHECK(fake.CommandData(0x36u) == Bytes({0x00u}));
  CHECK(tft.Width() == 240u && tft.Height() == 320u);
  fake.ClearCaptured();
  CHECK(tft.SetRotation(1u) == XH_STATUS_OK);
  CHECK(tft.Width() == 320u && tft.Height() == 240u);
  CHECK(fake.CommandData(0x36u) == Bytes({0x60u}));
  CHECK(tft.SetRotation(4u) == XH_STATUS_ARG_ERR);
  CHECK(tft.SetRotation(0u) == XH_STATUS_OK);

  fake.ClearCaptured();
  CHECK(tft.FillScreen(0x1234u) == XH_STATUS_OK);
  CHECK(fake.CommandData(0x2Au) == Bytes({0x00u, 0x00u, 0x00u, 0xEFu}));
  CHECK(fake.CommandData(0x2Bu) == Bytes({0x00u, 0x00u, 0x01u, 0x3Fu}));
  const auto pixels = fake.Plane(0x2Cu);
  CHECK(pixels.size() == 240u * 320u * 2u);
  CHECK(pixels.size() >= 2u && pixels[0] == 0x12u && pixels[1] == 0x34u);
  CHECK(pixels.back() == 0x34u);

  fake.ClearCaptured();
  CHECK(tft.DrawPixel(239u, 319u, 0xABCDu) == XH_STATUS_OK);
  CHECK(fake.CommandData(0x2Au) == Bytes({0x00u, 0xEFu, 0x00u, 0xEFu}));
  CHECK(fake.CommandData(0x2Bu) == Bytes({0x01u, 0x3Fu, 0x01u, 0x3Fu}));
  CHECK(fake.Plane(0x2Cu) == Bytes({0xABu, 0xCDu}));
  CHECK(tft.DrawPixel(240u, 0u, 0u) == XH_STATUS_OUT_OF_RANGE);
}

}  // namespace

int main()
{
  TestCoreValidationAndCycle();
  TestSsd1683_213();
  TestSsd1683_420();
  TestSsd1680();
  TestUc8253();
  TestWfhAll();
  TestJd79661();
  TestIl3895();
  TestSt7789();
  if (g_failures == 0) {
    std::printf("test_epaper: ALL PASS\n");
    return 0;
  }
  std::printf("test_epaper: %d FAILURE(S)\n", g_failures);
  return 1;
}
