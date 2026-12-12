#include <OpenHaldexC6_canfd.h>
#include <SPI.h>
#include <ACAN2517FD.h>

// See the header for the design. Everything here is a no-op on the TWAI board.

static ACAN2517FD *fdDrv[2] = {nullptr, nullptr};
static bool fdUp[2] = {false, false};
static uint32_t fdBeginError[2] = {0, 0};
static volatile uint32_t fdTxDrops[2] = {0, 0};
static volatile uint32_t fdRxFrames[2] = {0, 0};
static volatile uint32_t fdRxFdFrames[2] = {0, 0};
static uint32_t fdArbActual = 0, fdDataActual = 0;
// The task blocked in canFdReceive() for each bus; the INT edge ISR wakes it.
static TaskHandle_t fdRxWaiter[2] = {nullptr, nullptr};
static SemaphoreHandle_t fdCfgLock = nullptr; // serialises setup/restart against transmit/receive

static const uint8_t fdCsPin[2] = {CANFD_CS0, CANFD_CS1};
static const uint8_t fdIntPin[2] = {CANFD_INT0, CANFD_INT1};

static void IRAM_ATTR fdIsr0()
{
  BaseType_t woken = pdFALSE;
  if (fdRxWaiter[0]) vTaskNotifyGiveFromISR(fdRxWaiter[0], &woken);
  portYIELD_FROM_ISR(woken);
}
static void IRAM_ATTR fdIsr1()
{
  BaseType_t woken = pdFALSE;
  if (fdRxWaiter[1]) vTaskNotifyGiveFromISR(fdRxWaiter[1], &woken);
  portYIELD_FROM_ISR(woken);
}

bool canFdActive()
{
  return boardRev == BOARD_REV_CANFD && (fdUp[0] || fdUp[1]);
}

uint8_t canFdPadLen(uint8_t len)
{
  if (len <= 8) return len;
  if (len <= 12) return 12;
  if (len <= 16) return 16;
  if (len <= 20) return 20;
  if (len <= 24) return 24;
  if (len <= 32) return 32;
  if (len <= 48) return 48;
  return 64;
}

void canFdFromTwai(const twai_message_t &m, CanFdFrame &f)
{
  f.id = m.identifier;
  f.ext = m.extd ? 1 : 0;
  f.rtr = m.rtr ? 1 : 0;
  f.fd = 0;
  f.brs = 0;
  f.len = m.data_length_code > 8 ? 8 : m.data_length_code;
  memset(f.data, 0, sizeof(f.data));
  memcpy(f.data, m.data, f.len);
}

bool canFdToTwai(const CanFdFrame &f, twai_message_t &m)
{
  if (f.fd || f.len > 8) return false;
  memset(&m, 0, sizeof(m));
  m.identifier = f.id;
  m.extd = f.ext ? 1 : 0;
  m.rtr = f.rtr ? 1 : 0;
  m.data_length_code = f.len;
  memcpy(m.data, f.data, f.len);
  return true;
}

static bool fdBeginOne(uint8_t bus, uint16_t arbKbps, uint8_t dataFactor)
{
  if (fdDrv[bus] == nullptr)
    fdDrv[bus] = new ACAN2517FD(fdCsPin[bus], SPI, 255); // 255: library does not touch INT; we own the pin
  if (dataFactor < 1) dataFactor = 1;
  if (dataFactor > 10) dataFactor = 10;
  ACAN2517FDSettings settings(ACAN2517FDSettings::OSC_40MHz, (uint32_t)arbKbps * 1000UL,
                              (DataBitRateFactor)dataFactor);
  settings.mRequestedMode = ACAN2517FDSettings::NormalFD;
  // 2 KB of controller RAM: 8 x 64-byte TX slots + 16 x 64-byte RX slots. The
  // driver-side buffers (heap) take the burst: standalone fires ~10 frames
  // back to back every 10 ms on Bus 1, and a live evo chassis bus is busy.
  settings.mControllerTransmitFIFOSize = 8;
  settings.mControllerTransmitFIFOPayload = ACAN2517FDSettings::PAYLOAD_64;
  settings.mControllerReceiveFIFOSize = 16;
  settings.mControllerReceiveFIFOPayload = ACAN2517FDSettings::PAYLOAD_64;
  settings.mDriverTransmitFIFOSize = 32;
  settings.mDriverReceiveFIFOSize = 64;
  settings.mControllerTXQSize = 0;
  const uint32_t err = fdDrv[bus]->begin(settings, nullptr);
  fdBeginError[bus] = err;
  fdUp[bus] = (err == 0);
  fdArbActual = settings.actualArbitrationBitRate();
  fdDataActual = settings.actualDataBitRate();
  DEBUG("CAN FD - controller %u begin: 0x%08lX (arb %lu bit/s, data %lu bit/s, exact %d/%d)",
        (unsigned)bus, (unsigned long)err, (unsigned long)fdArbActual, (unsigned long)fdDataActual,
        settings.exactArbitrationBitRate() ? 1 : 0, settings.exactDataBitRate() ? 1 : 0);
  return fdUp[bus];
}

bool canFdSetup()
{
  if (boardRev != BOARD_REV_CANFD) return false;
  if (fdCfgLock == nullptr) fdCfgLock = xSemaphoreCreateMutex();
  SPI.begin(CANFD_SCK, CANFD_MISO, CANFD_MOSI, -1);
  for (uint8_t b = 0; b < 2; b++)
  {
    pinMode(fdCsPin[b], OUTPUT);
    digitalWrite(fdCsPin[b], HIGH); // both deselected before either begin() talks on the shared bus
    pinMode(fdIntPin[b], INPUT_PULLUP);
  }
  bool ok = true;
  for (uint8_t b = 0; b < 2; b++)
    ok = fdBeginOne(b, canFdArbKbps, canFdDataFactor) && ok;
  attachInterrupt(digitalPinToInterrupt(CANFD_INT0), fdIsr0, FALLING);
  attachInterrupt(digitalPinToInterrupt(CANFD_INT1), fdIsr1, FALLING);
  return ok;
}

bool canFdRestart(uint16_t arbKbps, uint8_t dataFactor)
{
  if (boardRev != BOARD_REV_CANFD || fdCfgLock == nullptr) return false;
  xSemaphoreTake(fdCfgLock, portMAX_DELAY);
  bool ok = true;
  for (uint8_t b = 0; b < 2; b++)
  {
    if (fdDrv[b] && fdUp[b]) fdDrv[b]->end();
    fdUp[b] = false;
    ok = fdBeginOne(b, arbKbps, dataFactor) && ok;
  }
  xSemaphoreGive(fdCfgLock);
  return ok;
}

bool canFdTransmit(uint8_t bus, const CanFdFrame &f)
{
  if (bus > 1 || !fdUp[bus]) return false;
  CANFDMessage m;
  m.id = f.id;
  m.ext = f.ext != 0;
  m.idx = 0;
  m.len = f.len;
  if (f.rtr && !f.fd) m.type = CANFDMessage::CAN_REMOTE;
  else if (!f.fd) m.type = CANFDMessage::CAN_DATA;
  else m.type = f.brs ? CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH : CANFDMessage::CANFD_NO_BIT_RATE_SWITCH;
  memcpy(m.data, f.data, f.len);
  if (m.type != CANFDMessage::CAN_REMOTE && m.type != CANFDMessage::CAN_DATA) m.pad();
  const bool ok = fdDrv[bus]->tryToSend(m);
  if (!ok) fdTxDrops[bus] = fdTxDrops[bus] + 1;
  return ok;
}

static bool fdPull(uint8_t bus, CanFdFrame &f)
{
  CANFDMessage m;
  if (!fdDrv[bus]->receive(m)) return false; // also services the controller (polled mode)
  f.id = m.id;
  f.ext = m.ext ? 1 : 0;
  f.rtr = (m.type == CANFDMessage::CAN_REMOTE) ? 1 : 0;
  f.fd = (m.type == CANFDMessage::CANFD_NO_BIT_RATE_SWITCH || m.type == CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH) ? 1 : 0;
  f.brs = (m.type == CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH) ? 1 : 0;
  f.len = m.len > 64 ? 64 : m.len;
  memcpy(f.data, m.data, f.len);
  if (f.len < 64) memset(f.data + f.len, 0, 64 - f.len);
  fdRxFrames[bus] = fdRxFrames[bus] + 1;
  if (f.fd || f.len > 8) fdRxFdFrames[bus] = fdRxFdFrames[bus] + 1;
  return true;
}

bool canFdReceive(uint8_t bus, CanFdFrame &f, TickType_t wait)
{
  if (bus > 1 || !fdUp[bus])
  {
    if (wait) vTaskDelay(wait == portMAX_DELAY ? pdMS_TO_TICKS(100) : wait);
    return false;
  }
  // The first task to block here owns the INT wake-up for this bus (it is the
  // parse task). Anyone else polls at the tick rate, which only the bench
  // no-bridge UDS path ever does.
  const TaskHandle_t me = xTaskGetCurrentTaskHandle();
  if (fdRxWaiter[bus] == nullptr) fdRxWaiter[bus] = me;
  const bool owner = (fdRxWaiter[bus] == me);
  const TickType_t start = xTaskGetTickCount();
  for (;;)
  {
    if (fdPull(bus, f)) return true;
    if (wait == 0) return false;
    TickType_t slice = pdMS_TO_TICKS(2); // fallback poll: a frame that arrived mid-service raises no new edge
    if (wait != portMAX_DELAY)
    {
      const TickType_t elapsed = xTaskGetTickCount() - start;
      if (elapsed >= wait) return false;
      const TickType_t left = wait - elapsed;
      if (left < slice) slice = left;
    }
    if (owner) ulTaskNotifyTake(pdTRUE, slice);
    else vTaskDelay(slice ? slice : 1);
  }
}

bool canFdGetStatus(uint8_t bus, CanFdStatus &out)
{
  memset(&out, 0, sizeof(out));
  if (bus > 1 || fdDrv[bus] == nullptr) return false;
  out.up = fdUp[bus];
  out.beginError = fdBeginError[bus];
  out.txDrops = fdTxDrops[bus];
  out.rxFrames = fdRxFrames[bus];
  out.rxFdFrames = fdRxFdFrames[bus];
  out.arbKbps = fdArbActual / 1000;
  out.dataKbps = fdDataActual / 1000;
  if (!fdUp[bus]) return true;
  out.mode = (uint8_t)fdDrv[bus]->currentOperationMode();
  out.trec = fdDrv[bus]->errorCounters();
  out.hwRxOverflow = fdDrv[bus]->hardwareReceiveBufferOverflowCount();
  out.drvRxPeak = fdDrv[bus]->driverReceiveBufferPeakCount();
  out.drvTxCount = fdDrv[bus]->driverTransmitBufferCount();
  out.drvTxPeak = fdDrv[bus]->driverTransmitBufferPeakCount();
  return true;
}

bool canFdBusFault(uint8_t bus)
{
  if (bus > 1 || !fdUp[bus]) return false;
  const uint32_t trec = fdDrv[bus]->errorCounters();
  // TXBO (bus-off) or either side error-passive.
  return (trec & ((1UL << 21) | (1UL << 20) | (1UL << 19))) != 0;
}

void canFdRecover(uint8_t bus)
{
  if (bus > 1 || !fdUp[bus]) return;
  // Bus-off recovery is automatic on the MCP2518FD (128 x 11 recessive bits);
  // what needs a nudge is Restricted Operation, which it drops into after
  // repeated transmit failures with no other node acknowledging.
  if (fdDrv[bus]->currentOperationMode() == ACAN2517FDSettings::RestrictedOperation)
  {
    fdDrv[bus]->recoverFromRestrictedOperationMode();
    DEBUG("CAN FD - controller %u left Restricted Operation", (unsigned)bus);
  }
}
