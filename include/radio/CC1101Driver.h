#pragma once

#include "Common.h"

#include <hal/gpio_types.h>

#include <cstddef>
#include <cstdint>

namespace OpenShock {
  /// @brief SPI driver for the TI CC1101 sub-GHz transceiver configured in 433.92 MHz OOK
  ///        asynchronous serial TX mode, where ESP32 RMT drives the CC1101 GDO0 pin directly.
  class CC1101Driver {
    DISABLE_COPY(CC1101Driver);
    DISABLE_MOVE(CC1101Driver);

  public:
    struct Config {
      gpio_num_t sckPin;
      gpio_num_t misoPin;
      gpio_num_t mosiPin;
      gpio_num_t csPin;
      uint32_t frequencyHz;
      uint8_t paPower;
      uint32_t spiClockHz;
    };

    CC1101Driver();
    ~CC1101Driver();

    bool Init(const Config& config);
    void Deinit();

    inline bool IsInitialized() const { return m_initialized; }
    inline bool IsInTx() const { return m_inTx; }

    bool EnterTx();
    bool EnterIdle();

  private:
    bool manualReset(const Config& config);
    bool waitChipReady(uint32_t timeoutMs);
    bool transfer(const uint8_t* tx, uint8_t* rx, std::size_t len);
    bool strobe(uint8_t cmd, uint8_t* statusOut = nullptr);
    bool writeReg(uint8_t reg, uint8_t value);
    bool writeBurst(uint8_t reg, const uint8_t* data, std::size_t len);
    bool readReg(uint8_t reg, uint8_t& out);
    bool readStatusReg(uint8_t reg, uint8_t& out, uint8_t* statusOut = nullptr);
    bool readMarcState(uint8_t& state);
    bool waitForState(uint8_t targetState, uint32_t timeoutMs);
    bool configureOokAsyncTx(uint32_t frequencyHz, uint8_t paPower);
    void runBitBangDiagnostic(const Config& config);

    gpio_num_t m_csPin;
    gpio_num_t m_misoPin;
    uint32_t m_spiClockHz;
    bool m_spiBegun;
    bool m_initialized;
    bool m_inTx;
  };
}  // namespace OpenShock
