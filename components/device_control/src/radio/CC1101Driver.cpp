#include <freertos/FreeRTOS.h>

#include "OpenShock.h"

#ifdef CONFIG_OPENSHOCK_CC1101_ENABLE

#include "radio/CC1101Driver.h"

const char* const TAG = "CC1101";

#include "Logging.h"
#include "Temporal.h"

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_err.h>
#include <esp_rom_sys.h>
#include <freertos/task.h>

#include <cstring>

using namespace OpenShock;

namespace {
  // CC1101 SPI header flag bits
  constexpr uint8_t kWriteSingle = 0x00;
  constexpr uint8_t kWriteBurst  = 0x40;
  constexpr uint8_t kReadSingle  = 0x80;
  constexpr uint8_t kReadBurst   = 0xC0;  // Required when reading status registers (0x30-0x3D)

  // Configuration registers
  constexpr uint8_t kRegIocfg2   = 0x00;
  constexpr uint8_t kRegIocfg1   = 0x01;
  constexpr uint8_t kRegIocfg0   = 0x02;
  constexpr uint8_t kRegFifothr  = 0x03;
  constexpr uint8_t kRegPktctrl1 = 0x07;
  constexpr uint8_t kRegPktctrl0 = 0x08;
  constexpr uint8_t kRegFsctrl1  = 0x0B;
  constexpr uint8_t kRegFsctrl0  = 0x0C;
  constexpr uint8_t kRegFreq2    = 0x0D;
  constexpr uint8_t kRegFreq1    = 0x0E;
  constexpr uint8_t kRegFreq0    = 0x0F;
  constexpr uint8_t kRegMdmcfg4  = 0x10;
  constexpr uint8_t kRegMdmcfg3  = 0x11;
  constexpr uint8_t kRegMdmcfg2  = 0x12;
  constexpr uint8_t kRegMdmcfg1  = 0x13;
  constexpr uint8_t kRegMdmcfg0  = 0x14;
  constexpr uint8_t kRegDeviatn  = 0x15;
  constexpr uint8_t kRegMcsm2    = 0x16;
  constexpr uint8_t kRegMcsm1    = 0x17;
  constexpr uint8_t kRegMcsm0    = 0x18;
  constexpr uint8_t kRegFoccfg   = 0x19;
  constexpr uint8_t kRegBscfg    = 0x1A;
  constexpr uint8_t kRegAgcctrl2 = 0x1B;
  constexpr uint8_t kRegAgcctrl1 = 0x1C;
  constexpr uint8_t kRegAgcctrl0 = 0x1D;
  constexpr uint8_t kRegFrend1   = 0x21;
  constexpr uint8_t kRegFrend0   = 0x22;
  constexpr uint8_t kRegFscal3   = 0x23;
  constexpr uint8_t kRegFscal2   = 0x24;
  constexpr uint8_t kRegFscal1   = 0x25;
  constexpr uint8_t kRegFscal0   = 0x26;
  constexpr uint8_t kRegFstest   = 0x29;
  constexpr uint8_t kRegTest2    = 0x2C;
  constexpr uint8_t kRegTest1    = 0x2D;
  constexpr uint8_t kRegTest0    = 0x2E;
  constexpr uint8_t kRegPatable  = 0x3E;

  // Command strobes
  constexpr uint8_t kStrobeSres  = 0x30;
  constexpr uint8_t kStrobeScal  = 0x33;
  constexpr uint8_t kStrobeStx   = 0x35;
  constexpr uint8_t kStrobeSidle = 0x36;
  constexpr uint8_t kStrobeSftx  = 0x3B;

  // Status registers (must be read with kReadBurst)
  constexpr uint8_t kStatPartnum   = 0x30;
  constexpr uint8_t kStatVersion   = 0x31;
  constexpr uint8_t kStatMarcstate = 0x35;

  // MARCSTATE values (bits 4:0)
  constexpr uint8_t kMarcIdle = 0x01;
  constexpr uint8_t kMarcTx   = 0x13;

  // Standard 26 MHz crystal on CC1101 modules
  constexpr uint64_t kXtalFreqHz = 26'000'000ULL;

  constexpr uint32_t kStateTimeoutMs = 15;
}  // namespace

CC1101Driver::CC1101Driver()
  : m_spiDevice(nullptr)
  , m_busOwned(false)
  , m_initialized(false)
  , m_inTx(false)
{
}

CC1101Driver::~CC1101Driver()
{
  Deinit();
}

bool CC1101Driver::manualReset(const Config& config)
{
  // CC1101 Datasheet Section 19.1.2 (Manual Reset):
  // Ensure clean reset even after a warm ESP32 reboot where CC1101 stayed powered.
  const gpio_num_t outPins[] = {config.csPin, config.sckPin, config.mosiPin};
  for (gpio_num_t pin : outPins) {
    gpio_reset_pin(pin);
    gpio_config_t outCfg = {
      .pin_bit_mask = 1ULL << pin,
      .mode         = GPIO_MODE_OUTPUT,
      .pull_up_en   = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&outCfg) != ESP_OK) {
      return false;
    }
  }

  gpio_reset_pin(config.misoPin);
  gpio_config_t inCfg = {
    .pin_bit_mask = 1ULL << config.misoPin,
    .mode         = GPIO_MODE_INPUT,
    .pull_up_en   = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type    = GPIO_INTR_DISABLE,
  };
  if (gpio_config(&inCfg) != ESP_OK) {
    return false;
  }

  gpio_set_level(config.sckPin, 0);
  gpio_set_level(config.mosiPin, 0);
  gpio_set_level(config.csPin, 1);
  esp_rom_delay_us(5);
  gpio_set_level(config.csPin, 0);
  esp_rom_delay_us(5);
  gpio_set_level(config.csPin, 1);
  esp_rom_delay_us(45);

  // Pull CSN low and wait for SO (MISO) to drop low (CHIP_RDYn = 0, crystal oscillator ready).
  gpio_set_level(config.csPin, 0);
  int64_t readyDeadline = OpenShock::millis() + 20;
  bool chipReady        = false;
  while (OpenShock::millis() < readyDeadline) {
    if (gpio_get_level(config.misoPin) == 0) {
      chipReady = true;
      break;
    }
    esp_rom_delay_us(100);
  }
  gpio_set_level(config.csPin, 1);
  esp_rom_delay_us(5);

  if (!chipReady) {
    OS_LOGW(TAG, "CC1101 MISO (GPIO %d) stayed HIGH while CSN (GPIO %d) was LOW - check VCC(3.3V), GND, CSN, and SO/MISO wiring", config.misoPin, config.csPin);
  }

  // Release pins cleanly before handing them to SPI2
  gpio_reset_pin(config.csPin);
  gpio_reset_pin(config.sckPin);
  gpio_reset_pin(config.mosiPin);
  gpio_reset_pin(config.misoPin);
  return true;
}

bool CC1101Driver::Init(const Config& config)
{
  if (m_initialized) {
    return true;
  }

  if (config.sckPin == GPIO_NUM_NC || config.misoPin == GPIO_NUM_NC || config.mosiPin == GPIO_NUM_NC || config.csPin == GPIO_NUM_NC) {
    OS_LOGE(TAG, "Invalid CC1101 SPI pin configuration (SCK=%d MISO=%d MOSI=%d CS=%d)", config.sckPin, config.misoPin, config.mosiPin, config.csPin);
    return false;
  }

  if (!manualReset(config)) {
    OS_LOGE(TAG, "Failed to perform manual reset pulse on CC1101 SPI pins");
    return false;
  }

  spi_bus_config_t busConfig = {};
  busConfig.mosi_io_num      = config.mosiPin;
  busConfig.miso_io_num      = config.misoPin;
  busConfig.sclk_io_num      = config.sckPin;
  busConfig.quadwp_io_num    = -1;
  busConfig.quadhd_io_num    = -1;
  busConfig.max_transfer_sz  = 32;

  esp_err_t err = spi_bus_initialize(SPI2_HOST, &busConfig, SPI_DMA_DISABLED);
  if (err == ESP_OK) {
    m_busOwned = true;
  } else if (err == ESP_ERR_INVALID_STATE) {
    // Bus already initialized elsewhere; attach device without taking ownership of the bus.
    m_busOwned = false;
  } else {
    OS_LOGE(TAG, "spi_bus_initialize(SPI2_HOST) failed: %s", esp_err_to_name(err));
    return false;
  }

  spi_device_interface_config_t devConfig = {};
  devConfig.mode                          = 0;
  devConfig.clock_speed_hz                = config.spiClockHz;
  devConfig.spics_io_num                  = config.csPin;
  devConfig.queue_size                    = 1;
  // Give CC1101 time after CSN falls for CHIP_RDYn before the first SCLK edge, and hold CSN after last edge.
  devConfig.cs_ena_pretrans  = 4;
  devConfig.cs_ena_posttrans = 2;

  err = spi_bus_add_device(SPI2_HOST, &devConfig, &m_spiDevice);
  if (err != ESP_OK) {
    OS_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
    Deinit();
    return false;
  }

  // Soft reset and wait for oscillator startup
  if (!strobe(kStrobeSres)) {
    OS_LOGE(TAG, "Failed to send SRES strobe");
    Deinit();
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(5));

  uint8_t partnum = 0;
  uint8_t version = 0;
  if (!readStatusReg(kStatPartnum, partnum) || !readStatusReg(kStatVersion, version)) {
    OS_LOGE(TAG, "Failed to read CC1101 PARTNUM/VERSION");
    Deinit();
    return false;
  }

  if (version == 0x00 || version == 0xFF) {
    OS_LOGE(TAG, "CC1101 not detected on SPI (PARTNUM=0x%02X VERSION=0x%02X) - check 3.3V, GND, SCK(%d), MISO(%d), MOSI(%d), CS(%d)", partnum, version, config.sckPin, config.misoPin, config.mosiPin, config.csPin);
    Deinit();
    return false;
  }

  OS_LOGI(TAG, "CC1101 detected (PARTNUM=0x%02X, VERSION=0x%02X)", partnum, version);

  if (!configureOokAsyncTx(config.frequencyHz, config.paPower)) {
    OS_LOGE(TAG, "Failed to configure CC1101 for OOK asynchronous TX");
    Deinit();
    return false;
  }

  m_initialized = true;
  m_inTx        = false;
  OS_LOGI(TAG, "CC1101 ready: %lu Hz OOK async TX (PA=0x%02X, SPI SCK=%d MISO=%d MOSI=%d CS=%d)", static_cast<unsigned long>(config.frequencyHz), config.paPower, config.sckPin, config.misoPin, config.mosiPin, config.csPin);
  return true;
}

void CC1101Driver::Deinit()
{
  if (m_spiDevice != nullptr) {
    if (m_initialized) {
      EnterIdle();
    }
    spi_bus_remove_device(m_spiDevice);
    m_spiDevice = nullptr;
  }

  if (m_busOwned) {
    spi_bus_free(SPI2_HOST);
    m_busOwned = false;
  }

  m_initialized = false;
  m_inTx        = false;
}

bool CC1101Driver::strobe(uint8_t cmd)
{
  if (m_spiDevice == nullptr) {
    return false;
  }

  spi_transaction_t t = {};
  t.flags             = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
  t.length            = 8;
  t.tx_data[0]        = cmd;

  return spi_device_polling_transmit(m_spiDevice, &t) == ESP_OK;
}

bool CC1101Driver::writeReg(uint8_t reg, uint8_t value)
{
  if (m_spiDevice == nullptr) {
    return false;
  }

  spi_transaction_t t = {};
  t.flags             = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
  t.length            = 16;
  t.tx_data[0]        = reg | kWriteSingle;
  t.tx_data[1]        = value;

  return spi_device_polling_transmit(m_spiDevice, &t) == ESP_OK;
}

bool CC1101Driver::writeBurst(uint8_t reg, const uint8_t* data, std::size_t len)
{
  if (m_spiDevice == nullptr || data == nullptr || len == 0 || len > 16) {
    return false;
  }

  uint8_t txBuf[17];
  uint8_t rxBuf[17];
  txBuf[0] = reg | kWriteBurst;
  std::memcpy(txBuf + 1, data, len);

  spi_transaction_t t = {};
  t.length            = (len + 1) * 8;
  t.tx_buffer         = txBuf;
  t.rx_buffer         = rxBuf;

  return spi_device_polling_transmit(m_spiDevice, &t) == ESP_OK;
}

bool CC1101Driver::readReg(uint8_t reg, uint8_t& out)
{
  if (m_spiDevice == nullptr) {
    return false;
  }

  spi_transaction_t t = {};
  t.flags             = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
  t.length            = 16;
  t.tx_data[0]        = reg | kReadSingle;
  t.tx_data[1]        = 0x00;

  if (spi_device_polling_transmit(m_spiDevice, &t) != ESP_OK) {
    return false;
  }
  out = t.rx_data[1];
  return true;
}

bool CC1101Driver::readStatusReg(uint8_t reg, uint8_t& out)
{
  if (m_spiDevice == nullptr) {
    return false;
  }

  spi_transaction_t t = {};
  t.flags             = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
  t.length            = 16;
  t.tx_data[0]        = reg | kReadBurst;
  t.tx_data[1]        = 0x00;

  if (spi_device_polling_transmit(m_spiDevice, &t) != ESP_OK) {
    return false;
  }
  out = t.rx_data[1];
  return true;
}

bool CC1101Driver::readMarcState(uint8_t& state)
{
  // TI CC1101 Errata SWRZ020E: status registers can momentarily read corrupt values during
  // internal state transitions; read until two consecutive samples agree.
  uint8_t prev = 0xFF;
  for (int i = 0; i < 6; ++i) {
    uint8_t curr = 0;
    if (!readStatusReg(kStatMarcstate, curr)) {
      return false;
    }
    curr &= 0x1F;
    if (curr == prev) {
      state = curr;
      return true;
    }
    prev = curr;
  }
  state = prev;
  return true;
}

bool CC1101Driver::waitForState(uint8_t targetState, uint32_t timeoutMs)
{
  int64_t deadline = OpenShock::millis() + static_cast<int64_t>(timeoutMs);
  while (true) {
    uint8_t state = 0;
    if (!readMarcState(state)) {
      return false;
    }
    if (state == targetState) {
      return true;
    }
    if (OpenShock::millis() >= deadline) {
      OS_LOGW(TAG, "Timed out waiting for MARCSTATE 0x%02X (current=0x%02X)", targetState, state);
      return false;
    }
    esp_rom_delay_us(100);
  }
}

bool CC1101Driver::configureOokAsyncTx(uint32_t frequencyHz, uint8_t paPower)
{
  if (!strobe(kStrobeSidle) || !waitForState(kMarcIdle, kStateTimeoutMs)) {
    OS_LOGE(TAG, "CC1101 failed to enter IDLE before configuration");
    return false;
  }

  // FREQ = round(frequencyHz * 2^16 / 26 MHz). For 433.92 MHz -> 0x10B071 (433.91983 MHz).
  const uint32_t freqWord = static_cast<uint32_t>((static_cast<uint64_t>(frequencyHz) * 65536ULL + (kXtalFreqHz / 2)) / kXtalFreqHz);

  const struct {
    uint8_t reg;
    uint8_t val;
  } regs[] = {
    // High-Z on GDO2/GDO1/GDO0 in IDLE so GDO0 never drives against the ESP32 RMT pin.
    // In TX asynchronous serial mode (PKTCTRL0.PKT_FORMAT=3), CC1101 automatically uses GDO0 as TX data input.
    {kRegIocfg2,   0x2E},
    {kRegIocfg1,   0x2E},
    {kRegIocfg0,   0x2E},
    {kRegFifothr,  0x47},
    {kRegPktctrl1, 0x00},
    {kRegPktctrl0, 0x32},  // Async serial mode (PKT_FORMAT=3), infinite packet length, no CRC, no whitening
    {kRegFsctrl1,  0x06},
    {kRegFsctrl0,  0x00},
    {kRegFreq2,    static_cast<uint8_t>((freqWord >> 16) & 0xFF)},
    {kRegFreq1,    static_cast<uint8_t>((freqWord >> 8) & 0xFF)},
    {kRegFreq0,    static_cast<uint8_t>(freqWord & 0xFF)},
    {kRegMdmcfg4,  0xC8},  // ~10 kBaud symbol rate for clean 200+ us OOK edges
    {kRegMdmcfg3,  0x93},
    {kRegMdmcfg2,  0x30},  // ASK/OOK modulation, no preamble/sync
    {kRegMdmcfg1,  0x22},
    {kRegMdmcfg0,  0xF8},
    {kRegDeviatn,  0x00},
    {kRegMcsm2,    0x07},
    {kRegMcsm1,    0x00},  // Always clear CCA, stay IDLE after TX
    {kRegMcsm0,    0x18},  // FS_AUTOCAL = 01 (calibrate automatically on IDLE -> TX)
    {kRegFoccfg,   0x16},
    {kRegBscfg,    0x6C},
    {kRegAgcctrl2, 0x03},
    {kRegAgcctrl1, 0x00},
    {kRegAgcctrl0, 0x91},
    {kRegFrend1,   0x56},
    {kRegFrend0,   0x11},  // LODIV_BUF_CURRENT_TX=1, PA_POWER=1 (logic 0 -> PATABLE[0], logic 1 -> PATABLE[1])
    {kRegFscal3,   0xE9},
    {kRegFscal2,   0x2A},
    {kRegFscal1,   0x00},
    {kRegFscal0,   0x1F},
    {kRegFstest,   0x59},
    {kRegTest2,    0x81},
    {kRegTest1,    0x35},
    {kRegTest0,    0x09},
  };

  for (const auto& r : regs) {
    if (!writeReg(r.reg, r.val)) {
      OS_LOGE(TAG, "Failed to write CC1101 reg 0x%02X", r.reg);
      return false;
    }
  }

  // OOK PATABLE: index 0 = 0x00 (carrier OFF for logic 0), index 1 = paPower (carrier ON for logic 1).
  const uint8_t paTable[8] = {0x00, paPower, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  if (!writeBurst(kRegPatable, paTable, sizeof(paTable))) {
    OS_LOGE(TAG, "Failed to write CC1101 PATABLE");
    return false;
  }

  // Read back critical registers to verify SPI writes took effect.
  uint8_t pktctrl0 = 0;
  uint8_t mdmcfg2  = 0;
  uint8_t frend0   = 0;
  if (!readReg(kRegPktctrl0, pktctrl0) || !readReg(kRegMdmcfg2, mdmcfg2) || !readReg(kRegFrend0, frend0)) {
    OS_LOGE(TAG, "Failed to verify CC1101 configuration registers");
    return false;
  }
  if (pktctrl0 != 0x32 || mdmcfg2 != 0x30 || frend0 != 0x11) {
    OS_LOGE(TAG, "CC1101 register verify mismatch (PKTCTRL0=0x%02X MDMCFG2=0x%02X FREND0=0x%02X)", pktctrl0, mdmcfg2, frend0);
    return false;
  }

  // Run an initial synthesizer calibration and return to IDLE.
  if (!strobe(kStrobeScal) || !waitForState(kMarcIdle, kStateTimeoutMs)) {
    OS_LOGE(TAG, "CC1101 initial frequency calibration failed");
    return false;
  }

  return true;
}

bool CC1101Driver::EnterTx()
{
  if (!m_initialized) {
    return false;
  }
  if (m_inTx) {
    return true;
  }

  if (strobe(kStrobeStx) && waitForState(kMarcTx, kStateTimeoutMs)) {
    m_inTx = true;
    return true;
  }

  // Recovery path: clear any latched TX state and retry once.
  strobe(kStrobeSidle);
  waitForState(kMarcIdle, kStateTimeoutMs);
  strobe(kStrobeSftx);

  if (strobe(kStrobeStx) && waitForState(kMarcTx, kStateTimeoutMs)) {
    m_inTx = true;
    return true;
  }

  OS_LOGE(TAG, "CC1101 failed to enter TX mode");
  m_inTx = false;
  return false;
}

bool CC1101Driver::EnterIdle()
{
  if (!m_initialized) {
    return true;
  }
  if (!m_inTx) {
    return true;
  }

  bool ok = strobe(kStrobeSidle) && waitForState(kMarcIdle, kStateTimeoutMs);
  m_inTx  = false;
  return ok;
}

#endif  // CONFIG_OPENSHOCK_CC1101_ENABLE
