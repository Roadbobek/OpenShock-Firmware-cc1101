#include <freertos/FreeRTOS.h>

#include "Common.h"

#ifdef OPENSHOCK_CC1101_ENABLE

#include "radio/CC1101Driver.h"

const char* const TAG = "CC1101";

#include "Core.h"
#include "Logging.h"

#include <Arduino.h>
#include <SPI.h>
#include <driver/gpio.h>
#include <freertos/task.h>

#include <algorithm>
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
  : m_csPin(GPIO_NUM_NC)
  , m_misoPin(GPIO_NUM_NC)
  , m_spiClockHz(1'000'000)
  , m_spiBegun(false)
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
  pinMode(static_cast<uint8_t>(config.csPin), OUTPUT);
  pinMode(static_cast<uint8_t>(config.sckPin), OUTPUT);
  pinMode(static_cast<uint8_t>(config.mosiPin), OUTPUT);
  pinMode(static_cast<uint8_t>(config.misoPin), INPUT_PULLUP);

  digitalWrite(static_cast<uint8_t>(config.sckPin), LOW);
  digitalWrite(static_cast<uint8_t>(config.mosiPin), LOW);
  digitalWrite(static_cast<uint8_t>(config.csPin), HIGH);
  delayMicroseconds(10);
  const int misoWhileCsHigh = digitalRead(static_cast<uint8_t>(config.misoPin));

  digitalWrite(static_cast<uint8_t>(config.csPin), LOW);
  delayMicroseconds(10);
  digitalWrite(static_cast<uint8_t>(config.csPin), HIGH);
  delayMicroseconds(50);

  digitalWrite(static_cast<uint8_t>(config.csPin), LOW);
  int64_t readyDeadline = OpenShock::millis() + 20;
  bool chipReady        = false;
  while (OpenShock::millis() < readyDeadline) {
    if (digitalRead(static_cast<uint8_t>(config.misoPin)) == LOW) {
      chipReady = true;
      break;
    }
    delayMicroseconds(100);
  }
  const int misoWhileCsLow = digitalRead(static_cast<uint8_t>(config.misoPin));
  digitalWrite(static_cast<uint8_t>(config.csPin), HIGH);
  delayMicroseconds(10);

  OS_LOGI(TAG, "Reset check: MISO(CS=HIGH)=%d MISO(CS=LOW)=%d chipReady=%d", misoWhileCsHigh, misoWhileCsLow, chipReady ? 1 : 0);
  return true;
}

bool CC1101Driver::waitChipReady(uint32_t timeoutMs)
{
  int64_t deadline = OpenShock::millis() + static_cast<int64_t>(timeoutMs);
  while (gpio_get_level(m_misoPin) != 0) {
    if (OpenShock::millis() >= deadline) {
      return false;
    }
    delayMicroseconds(10);
  }
  return true;
}

void CC1101Driver::runBitBangDiagnostic(const Config& config)
{
  auto bitBangReadStatus = [&](uint8_t reg, uint8_t& statusByte, uint8_t& valByte) {
    auto xferByte = [&](uint8_t out) -> uint8_t {
      uint8_t in = 0;
      for (int bit = 7; bit >= 0; --bit) {
        digitalWrite(static_cast<uint8_t>(config.mosiPin), (out >> bit) & 1);
        delayMicroseconds(10);
        digitalWrite(static_cast<uint8_t>(config.sckPin), HIGH);
        delayMicroseconds(5);
        in = static_cast<uint8_t>((in << 1) | (digitalRead(static_cast<uint8_t>(config.misoPin)) & 1));
        delayMicroseconds(5);
        digitalWrite(static_cast<uint8_t>(config.sckPin), LOW);
      }
      return in;
    };

    digitalWrite(static_cast<uint8_t>(config.csPin), LOW);
    int64_t deadline = OpenShock::millis() + 10;
    while (digitalRead(static_cast<uint8_t>(config.misoPin)) != LOW && OpenShock::millis() < deadline) {
      delayMicroseconds(10);
    }
    statusByte = xferByte(reg | kReadBurst);
    valByte    = xferByte(0x00);
    delayMicroseconds(10);
    digitalWrite(static_cast<uint8_t>(config.csPin), HIGH);
    delayMicroseconds(20);
  };

  pinMode(static_cast<uint8_t>(config.csPin), OUTPUT);
  pinMode(static_cast<uint8_t>(config.sckPin), OUTPUT);
  pinMode(static_cast<uint8_t>(config.mosiPin), OUTPUT);
  pinMode(static_cast<uint8_t>(config.misoPin), INPUT_PULLUP);
  digitalWrite(static_cast<uint8_t>(config.csPin), HIGH);
  digitalWrite(static_cast<uint8_t>(config.sckPin), LOW);
  digitalWrite(static_cast<uint8_t>(config.mosiPin), LOW);
  delayMicroseconds(50);

  uint8_t pSt = 0, pVal = 0, vSt = 0, vVal = 0;
  bitBangReadStatus(kStatPartnum, pSt, pVal);
  bitBangReadStatus(kStatVersion, vSt, vVal);
  OS_LOGW(TAG, "BitBang(50kHz) diagnostic: PARTNUM=[st=0x%02X val=0x%02X] VERSION=[st=0x%02X val=0x%02X]", pSt, pVal, vSt, vVal);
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

  m_csPin      = config.csPin;
  m_misoPin    = config.misoPin;
  m_spiClockHz = std::min<uint32_t>(config.spiClockHz, 1'000'000U);

  if (!manualReset(config)) {
    OS_LOGE(TAG, "Failed to perform manual reset pulse on CC1101 SPI pins");
    return false;
  }

  SPI.begin(static_cast<int8_t>(config.sckPin), static_cast<int8_t>(config.misoPin), static_cast<int8_t>(config.mosiPin), -1);
  m_spiBegun = true;

  pinMode(static_cast<uint8_t>(m_csPin), OUTPUT);
  digitalWrite(static_cast<uint8_t>(m_csPin), HIGH);
  gpio_pullup_en(m_misoPin);

  uint8_t sresStatus = 0;
  if (!strobe(kStrobeSres, &sresStatus)) {
    OS_LOGE(TAG, "Failed to send SRES strobe");
    Deinit();
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(5));

  uint8_t partnum = 0, partStatus = 0;
  uint8_t version = 0, verStatus  = 0;
  if (!readStatusReg(kStatPartnum, partnum, &partStatus) || !readStatusReg(kStatVersion, version, &verStatus)) {
    OS_LOGE(TAG, "Failed to read CC1101 PARTNUM/VERSION");
    Deinit();
    return false;
  }

  if (version == 0x00 || version == 0xFF) {
    OS_LOGE(TAG, "CC1101 not detected on SPI (SRES_ST=0x%02X PARTNUM=[st=0x%02X val=0x%02X] VERSION=[st=0x%02X val=0x%02X]) - check 3.3V, GND, SCK(%d), MISO(%d), MOSI(%d), CS(%d)", sresStatus, partStatus, partnum, verStatus, version, config.sckPin, config.misoPin, config.mosiPin, config.csPin);
    Deinit();
    runBitBangDiagnostic(config);
    return false;
  }

  OS_LOGI(TAG, "CC1101 detected (PARTNUM=0x%02X, VERSION=0x%02X, STATUS=0x%02X)", partnum, version, verStatus);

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
  if (m_spiBegun) {
    if (m_initialized) {
      EnterIdle();
    }
    SPI.end();
    m_spiBegun = false;
  }

  if (m_csPin != GPIO_NUM_NC) {
    digitalWrite(static_cast<uint8_t>(m_csPin), HIGH);
  }

  m_initialized = false;
  m_inTx        = false;
}

bool CC1101Driver::transfer(const uint8_t* tx, uint8_t* rx, std::size_t len)
{
  if (!m_spiBegun || m_csPin == GPIO_NUM_NC || tx == nullptr || len == 0 || len > 17) {
    return false;
  }

  SPI.beginTransaction(SPISettings(m_spiClockHz, MSBFIRST, SPI_MODE0));
  digitalWrite(static_cast<uint8_t>(m_csPin), LOW);
  waitChipReady(5);

  for (std::size_t i = 0; i < len; ++i) {
    uint8_t received = SPI.transfer(tx[i]);
    if (rx != nullptr) {
      rx[i] = received;
    }
  }

  delayMicroseconds(1);
  digitalWrite(static_cast<uint8_t>(m_csPin), HIGH);
  SPI.endTransaction();
  delayMicroseconds(1);
  return true;
}

bool CC1101Driver::strobe(uint8_t cmd, uint8_t* statusOut)
{
  uint8_t rx = 0;
  if (!transfer(&cmd, &rx, 1)) {
    return false;
  }
  if (statusOut != nullptr) {
    *statusOut = rx;
  }
  return true;
}

bool CC1101Driver::writeReg(uint8_t reg, uint8_t value)
{
  const uint8_t tx[2] = {static_cast<uint8_t>(reg | kWriteSingle), value};
  uint8_t rx[2]       = {};
  return transfer(tx, rx, sizeof(tx));
}

bool CC1101Driver::writeBurst(uint8_t reg, const uint8_t* data, std::size_t len)
{
  if (data == nullptr || len == 0 || len > 16) {
    return false;
  }

  uint8_t txBuf[17];
  uint8_t rxBuf[17];
  txBuf[0] = reg | kWriteBurst;
  std::memcpy(txBuf + 1, data, len);
  return transfer(txBuf, rxBuf, len + 1);
}

bool CC1101Driver::readReg(uint8_t reg, uint8_t& out)
{
  const uint8_t tx[2] = {static_cast<uint8_t>(reg | kReadSingle), 0x00};
  uint8_t rx[2]       = {};
  if (!transfer(tx, rx, sizeof(tx))) {
    return false;
  }
  out = rx[1];
  return true;
}

bool CC1101Driver::readStatusReg(uint8_t reg, uint8_t& out, uint8_t* statusOut)
{
  const uint8_t tx[2] = {static_cast<uint8_t>(reg | kReadBurst), 0x00};
  uint8_t rx[2]       = {};
  if (!transfer(tx, rx, sizeof(tx))) {
    return false;
  }
  if (statusOut != nullptr) {
    *statusOut = rx[0];
  }
  out = rx[1];
  return true;
}

bool CC1101Driver::readMarcState(uint8_t& state)
{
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
    delayMicroseconds(100);
  }
}

bool CC1101Driver::configureOokAsyncTx(uint32_t frequencyHz, uint8_t paPower)
{
  if (!strobe(kStrobeSidle) || !waitForState(kMarcIdle, kStateTimeoutMs)) {
    OS_LOGE(TAG, "CC1101 failed to enter IDLE before configuration");
    return false;
  }

  const uint32_t freqWord = static_cast<uint32_t>((static_cast<uint64_t>(frequencyHz) * 65536ULL + (kXtalFreqHz / 2)) / kXtalFreqHz);

  const struct {
    uint8_t reg;
    uint8_t val;
  } regs[] = {
    {kRegIocfg2,   0x2E},
    {kRegIocfg1,   0x2E},
    {kRegIocfg0,   0x2E},
    {kRegFifothr,  0x47},
    {kRegPktctrl1, 0x00},
    {kRegPktctrl0, 0x32},
    {kRegFsctrl1,  0x06},
    {kRegFsctrl0,  0x00},
    {kRegFreq2,    static_cast<uint8_t>((freqWord >> 16) & 0xFF)},
    {kRegFreq1,    static_cast<uint8_t>((freqWord >> 8) & 0xFF)},
    {kRegFreq0,    static_cast<uint8_t>(freqWord & 0xFF)},
    {kRegMdmcfg4,  0xC8},
    {kRegMdmcfg3,  0x93},
    {kRegMdmcfg2,  0x30},
    {kRegMdmcfg1,  0x22},
    {kRegMdmcfg0,  0xF8},
    {kRegDeviatn,  0x00},
    {kRegMcsm2,    0x07},
    {kRegMcsm1,    0x00},
    {kRegMcsm0,    0x18},
    {kRegFoccfg,   0x16},
    {kRegBscfg,    0x6C},
    {kRegAgcctrl2, 0x03},
    {kRegAgcctrl1, 0x00},
    {kRegAgcctrl0, 0x91},
    {kRegFrend1,   0x56},
    {kRegFrend0,   0x11},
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

  const uint8_t paTable[8] = {0x00, paPower, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  if (!writeBurst(kRegPatable, paTable, sizeof(paTable))) {
    OS_LOGE(TAG, "Failed to write CC1101 PATABLE");
    return false;
  }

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

#endif  // OPENSHOCK_CC1101_ENABLE
