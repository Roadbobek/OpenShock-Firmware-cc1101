#include <freertos/FreeRTOS.h>

#include "radio/RFTransmitter.h"

const char* const TAG = "RFTransmitter";

#include "Core.h"
#include "estop/EStopManager.h"
#include "Logging.h"
#include "radio/rmt/Sequence.h"
#include "util/FnProxy.h"
#include "util/TaskUtils.h"

#include <freertos/queue.h>

#include <algorithm>
#include <vector>

const UBaseType_t kQueueSize        = 64;
const BaseType_t kTaskPriority      = 1;
const uint32_t kTaskStackSize       = 4096;  // PROFILED: 1.4KB stack usage
const float kTickrateNs             = 1000;
const int64_t kTerminatorDurationMs = 300;
const uint8_t kFlagOverwrite        = 1 << 0;
const uint8_t kFlagDeleteTask       = 1 << 1;
const TickType_t kTaskIdleDelay     = pdMS_TO_TICKS(5);
#ifdef OPENSHOCK_CC1101_ENABLE
const uint32_t kMaxConsecutiveFailures = 20;
const uint32_t kMaxFailureBackoffMs    = 100;
#endif

using namespace OpenShock;

#ifdef OPENSHOCK_CC1101_ENABLE
#ifndef OPENSHOCK_CC1101_FREQ_HZ
#define OPENSHOCK_CC1101_FREQ_HZ 433920000
#endif
#ifndef OPENSHOCK_CC1101_PA_POWER
#define OPENSHOCK_CC1101_PA_POWER 0xC0
#endif
#ifndef OPENSHOCK_CC1101_SPI_CLOCK_HZ
#define OPENSHOCK_CC1101_SPI_CLOCK_HZ 1000000
#endif

static CC1101Driver::Config defaultCc1101Config()
{
  return CC1101Driver::Config {
    .sckPin      = static_cast<gpio_num_t>(OPENSHOCK_CC1101_SPI_SCK_GPIO),
    .misoPin     = static_cast<gpio_num_t>(OPENSHOCK_CC1101_SPI_MISO_GPIO),
    .mosiPin     = static_cast<gpio_num_t>(OPENSHOCK_CC1101_SPI_MOSI_GPIO),
    .csPin       = static_cast<gpio_num_t>(OPENSHOCK_CC1101_SPI_CS_GPIO),
    .frequencyHz = static_cast<uint32_t>(OPENSHOCK_CC1101_FREQ_HZ),
    .paPower     = static_cast<uint8_t>(OPENSHOCK_CC1101_PA_POWER),
    .spiClockHz  = static_cast<uint32_t>(OPENSHOCK_CC1101_SPI_CLOCK_HZ),
  };
}
#endif

struct RFTransmitter::Command {
  int64_t transmitEnd;
  ShockerModelType modelType;
  ShockerCommandType type;
  uint16_t shockerId;
  uint8_t intensity;
  uint8_t flags;
};

RFTransmitter::RFTransmitter(gpio_num_t gpioPin)
  : m_txPin(gpioPin)
  , m_rmtHandle(nullptr)
  , m_queueHandle(nullptr)
  , m_taskHandle(nullptr)
{
  OS_LOGD(TAG, "[pin-%hhi] Creating RFTransmitter", m_txPin);

#ifdef OPENSHOCK_CC1101_ENABLE
  const CC1101Driver::Config ccConfig = defaultCc1101Config();
  if (m_txPin == ccConfig.sckPin || m_txPin == ccConfig.misoPin || m_txPin == ccConfig.mosiPin || m_txPin == ccConfig.csPin) {
    OS_LOGE(TAG, "[pin-%hhi] RF TX (GDO0) pin conflicts with CC1101 SPI pins", m_txPin);
    destroy();
    return;
  }
#endif

  m_rmtHandle = rmtInit(static_cast<int>(m_txPin), RMT_TX_MODE, RMT_MEM_64);
  if (m_rmtHandle == nullptr) {
    OS_LOGE(TAG, "[pin-%hhi] Failed to create rmt object", m_txPin);
    destroy();
    return;
  }

  float realTick = rmtSetTick(m_rmtHandle, kTickrateNs);
  OS_LOGD(TAG, "[pin-%hhi] real tick set to: %fns", m_txPin, realTick);

#ifdef OPENSHOCK_CC1101_ENABLE
  if (!m_cc1101.Init(ccConfig)) {
    OS_LOGE(TAG, "[pin-%hhi] CC1101 initialization failed - check wiring; will retry before transmitting", m_txPin);
  }
#endif

  m_queueHandle = xQueueCreate(kQueueSize, sizeof(Command));
  if (m_queueHandle == nullptr) {
    OS_LOGE(TAG, "[pin-%hhi] Failed to create queue", m_txPin);
    destroy();
    return;
  }

  char name[32];
  snprintf(name, sizeof(name), "RFTransmitter-%u", m_txPin);

  if (TaskUtils::TaskCreateExpensive(Util::FnProxy<&RFTransmitter::TransmitTask>, name, kTaskStackSize, this, kTaskPriority, &m_taskHandle) != pdPASS) {
    OS_LOGE(TAG, "[pin-%hhi] Failed to create task", m_txPin);
    destroy();
    return;
  }
}

RFTransmitter::~RFTransmitter()
{
  destroy();
}

bool RFTransmitter::SendCommand(ShockerModelType model, uint16_t shockerId, ShockerCommandType type, uint8_t intensity, uint16_t durationMs, bool overwriteExisting)
{
  if (m_queueHandle == nullptr) {
    OS_LOGE(TAG, "[pin-%hhi] Queue is null", m_txPin);
    return false;
  }

  // Stop logic
  if (type == ShockerCommandType::Stop) {
    OS_LOGV(TAG, "Stop command received");

    type              = ShockerCommandType::Vibrate;
    intensity         = 0;
    durationMs        = 300;
    overwriteExisting = true;
  } else {
    OS_LOGD(TAG, "Command received: %u %u %u %u", model, shockerId, type, intensity);
  }

  Command cmd = Command {.transmitEnd = OpenShock::millis() + durationMs, .modelType = model, .type = type, .shockerId = shockerId, .intensity = intensity, .flags = overwriteExisting ? kFlagOverwrite : (uint8_t)0};

  // Add the command to the queue, wait max 10 ms (Adjust this)
  if (xQueueSend(m_queueHandle, &cmd, pdMS_TO_TICKS(10)) != pdTRUE) {
    OS_LOGE(TAG, "[pin-%hhi] Failed to send command to queue", m_txPin);
    return false;
  }

  return true;
}

void RFTransmitter::ClearPendingCommands()
{
  if (m_queueHandle == nullptr) {
    return;
  }

  OS_LOGI(TAG, "[pin-%hhi] Clearing pending commands", m_txPin);

  Command command;
  while (xQueueReceive(m_queueHandle, &command, 0) == pdPASS) {
  }
}

void RFTransmitter::destroy()
{
  if (m_taskHandle != nullptr) {
    OS_LOGD(TAG, "[pin-%hhi] Stopping task", m_txPin);

    // Send kill command + wait for task to exit
    Command cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.flags = kFlagDeleteTask;
    xQueueSend(m_queueHandle, &cmd, pdMS_TO_TICKS(10));

    TaskUtils::StopTask(m_taskHandle, TAG, "RFTransmitter task");

    OS_LOGD(TAG, "[pin-%hhi] Task stopped", m_txPin);

    // Clear the queue
    ClearPendingCommands();

    m_taskHandle = nullptr;
  }
#ifdef OPENSHOCK_CC1101_ENABLE
  m_cc1101.Deinit();
#endif
  if (m_queueHandle != nullptr) {
    vQueueDelete(m_queueHandle);
    m_queueHandle = nullptr;
  }
  if (m_rmtHandle != nullptr) {
    rmtDeinit(m_rmtHandle);
    m_rmtHandle = nullptr;
  }
}

static bool addSequence(std::vector<Rmt::Sequence>& sequences, ShockerModelType modelType, uint16_t shockerId, ShockerCommandType commandType, uint8_t intensity, int64_t transmitEnd)
{
  Rmt::Sequence sequence(modelType, shockerId, transmitEnd);
  if (!sequence.is_valid()) return false;

  if (!sequence.fill(commandType, intensity)) return false;

  sequences.push_back(std::move(sequence));

  return true;
}

static bool modifySequence(std::vector<Rmt::Sequence>& sequences, ShockerModelType modelType, uint16_t shockerId, ShockerCommandType commandType, uint8_t intensity, int64_t transmitEnd)
{
  for (auto& seq : sequences) {
    if (seq.shockerModel() == modelType && seq.shockerId() == shockerId) {
      bool ok = seq.fill(commandType, intensity);
      seq.setTransmitEnd(ok ? transmitEnd : 0);  // Remove this immediately if fill didnt succeed
      return ok;                                 // Returns whether modification succeeded; caller should generate a new sequence if this fails
    }
  }

  return false;
}

static void writeSequences(rmt_obj_t* rmt_handle, std::vector<Rmt::Sequence>& sequences)
{
  // Send queued commands
  for (auto seq = sequences.begin(); seq != sequences.end();) {
    int64_t timeToLive = seq->transmitEnd() - OpenShock::millis();

    if (timeToLive > 0) {
      // Send the command
      rmtWriteBlocking(rmt_handle, seq->payload(), seq->size());
    } else {
      // Remove command if it has sent out its termination sequence for long enough
      if (timeToLive <= -kTerminatorDurationMs) {
        seq = sequences.erase(seq);
        continue;
      }

      // Send the termination sequence to stop the shocker
      rmtWriteBlocking(rmt_handle, seq->terminator(), seq->size());
    }

    // Move to the next command
    ++seq;
  }
}

#ifdef OPENSHOCK_CC1101_ENABLE
bool RFTransmitter::ensureCc1101Tx(uint32_t& failures)
{
  if (!m_cc1101.IsInitialized()) {
    if (!m_cc1101.Init(defaultCc1101Config())) {
      if (failures++ % 10 == 0) {
        OS_LOGE(TAG, "[pin-%hhi] CC1101 not ready (%lu failures in a row)", m_txPin, static_cast<unsigned long>(failures));
      }
      vTaskDelay(pdMS_TO_TICKS(std::min<uint32_t>(1U << std::min<uint32_t>(failures, 7), kMaxFailureBackoffMs)));
      return false;
    }
  }

  if (!m_cc1101.EnterTx()) {
    if (failures++ % 10 == 0) {
      OS_LOGE(TAG, "[pin-%hhi] CC1101 failed to enter TX (%lu failures in a row)", m_txPin, static_cast<unsigned long>(failures));
    }
    vTaskDelay(pdMS_TO_TICKS(std::min<uint32_t>(1U << std::min<uint32_t>(failures, 7), kMaxFailureBackoffMs)));
    return false;
  }

  failures = 0;
  return true;
}
#endif

void RFTransmitter::TransmitTask()
{
  OS_LOGD(TAG, "[pin-%hhi] RMT loop running on core %d", m_txPin, xPortGetCoreID());

  bool wasEstopped = false;
#ifdef OPENSHOCK_CC1101_ENABLE
  uint32_t ccFailures = 0;
#endif
  std::vector<Rmt::Sequence> sequences;
  while (true) {
#ifdef OPENSHOCK_CC1101_ENABLE
    if (sequences.empty()) {
      m_cc1101.EnterIdle();
    }
#endif
    // Receive commands
    Command cmd;
    while (xQueueReceive(m_queueHandle, &cmd, sequences.empty() ? portMAX_DELAY : 0) == pdTRUE) {
      // Destroy task if we receive destroy command
      if ((cmd.flags & kFlagDeleteTask) != 0) {
#ifdef OPENSHOCK_CC1101_ENABLE
        m_cc1101.EnterIdle();
#endif
        goto exit;  // Break out of nested loop so locals destruct before vTaskDelete
      }

      // Discard any command received while estopped
      if (OpenShock::EStopManager::IsEStopped()) {
        // Immediately break out to stop sequences; we can empty the queue later
        if (!wasEstopped) {
          break;
        }

        // Discard next item in queue
        continue;
      }

      if ((cmd.flags & kFlagOverwrite) != 0) {
        // Replace the sequence if it already exists
        if (modifySequence(sequences, cmd.modelType, cmd.shockerId, cmd.type, cmd.intensity, cmd.transmitEnd)) {
          continue;
        }
      }

      if (!addSequence(sequences, cmd.modelType, cmd.shockerId, cmd.type, cmd.intensity, cmd.transmitEnd)) {
        OS_LOGD(TAG, "[pin-%hhi] Failed to add sequence", m_txPin);
      }
    }

    // Terminate all remaining sequences
    bool isEstopped = OpenShock::EStopManager::IsEStopped();
    if (isEstopped != wasEstopped) {
      wasEstopped = isEstopped;

      if (isEstopped) {
        // Set all sequences to transmit their terminators
        int64_t now = OpenShock::millis();
        for (auto seq = sequences.begin(); seq != sequences.end(); ++seq) {
          seq->setTransmitEnd(now);
        }
      }
    }

    if (!sequences.empty()) {
#ifdef OPENSHOCK_CC1101_ENABLE
      if (!ensureCc1101Tx(ccFailures)) {
        if (ccFailures >= kMaxConsecutiveFailures) {
          OS_LOGE(TAG, "CC1101 keeps failing, dropping %zu pending sequences", sequences.size());
          sequences.clear();
          ccFailures = 0;
          m_cc1101.EnterIdle();
        }
        continue;
      }
#endif
      writeSequences(m_rmtHandle, sequences);
    }
  }

exit:  // Locals (sequences) destruct here before task deletion
  vTaskDelete(nullptr);
}
