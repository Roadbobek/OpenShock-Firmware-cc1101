#pragma once

#include "Common.h"
#include "ShockerCommandType.h"
#include "ShockerModelType.h"
#ifdef OPENSHOCK_CC1101_ENABLE
#include "radio/CC1101Driver.h"
#endif

#include <esp32-hal-rmt.h>
#include <hal/gpio_types.h>

#include <freertos/queue.h>
#include <freertos/task.h>

#include <cstdint>

namespace OpenShock {
  class RFTransmitter {
    DISABLE_COPY(RFTransmitter);
    DISABLE_MOVE(RFTransmitter);

  public:
    RFTransmitter(gpio_num_t gpioPin);
    ~RFTransmitter();

    inline gpio_num_t GetTxPin() const { return m_txPin; }

    inline bool ok() const { return m_rmtHandle != nullptr && m_queueHandle != nullptr && m_taskHandle != nullptr; }

    bool SendCommand(ShockerModelType model, uint16_t shockerId, ShockerCommandType type, uint8_t intensity, uint16_t durationMs, bool overwriteExisting = true);
    void ClearPendingCommands();

  private:
    void destroy();
    void TransmitTask();
#ifdef OPENSHOCK_CC1101_ENABLE
    bool ensureCc1101Tx(uint32_t& failures);
#endif

    struct Command;

    gpio_num_t m_txPin;
    rmt_obj_t* m_rmtHandle;
#ifdef OPENSHOCK_CC1101_ENABLE
    CC1101Driver m_cc1101;
#endif
    QueueHandle_t m_queueHandle;
    TaskHandle_t m_taskHandle;
  };
}  // namespace OpenShock
