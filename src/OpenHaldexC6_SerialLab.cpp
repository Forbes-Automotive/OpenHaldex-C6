#include <OpenHaldexC6_defs.h>
#include <OpenHaldexC6_Calculations.h>
#include <OpenHaldexC6_Analyzer.h>
#include <OpenHaldexC6_can.h> // canTransmit (serial-lab UDS transactions on Bus 1)
#include <OpenHaldexC6_UDS.h> // FAULTS / FAULTSCLR -> dtcTask (V11.00.5)

// =============================================================================
// Serial Lab - USB diagnostic brute-forcer
// =============================================================================
// Py-based control + telemetry over the USB CDC port so a host script can
// change one value at a time and watch what the Haldex actually does, in real
// time without reflashing per experiment. Built to answer questions the code
// alone can't: which byte/value moves engagement, why lock fades from 100%,
// what a given torque ceiling really delivers.
//
// Telemetry (one line per interval, CSV after the tag):
//   BPK,<t_ms>,<ceiling_nm>,<floor_pct>,<lockTarget>,<cf>,<torque_nm>,
//       <ist_nm>,<solf_nm>,<engagement>,<raw_engagement>,<fixhunt>,<qbit>,
//       <mode>,<speed>,<standalone>,<hdx_can>,<chs_can>
//
// Commands (ASCII, newline-terminated, case-insensitive):
//   PING                -> OK,PING
//   GET                 -> one STAT line (same fields as BPK, tagged STAT)
//   LOG <ms>            stream telemetry every <ms> (0 = off, min 20)
//   CEIL <10..500>      bpkCeilingNm
//   FLOOR <0..100>      esp14MinFloorPct
//   FIXHUNT <0|1>       Motor_11 BPK packing on/off
//   QBIT <0|1>          Motor_11 MO_QBit_Motormomente (0x20 vs 0xA0)
//   MODE <0..5>         state.mode (Stock/FWD/50:50/60:40/75:25/Expert)
//   CF <0..100>         drive the raw lock request directly (learn-style),
//                       bypassing mode/lockTarget - the lock request for sweeps
//   CF OFF              release the direct request, back to normal control
//   GEN <n>             haldexGeneration live (1,2,3,4,21,41,42,43,44,50,51,52) - not persisted
//                       (except to/from 21, which needs 250 kbit/s: saved + restart)
//   SA <0|1>            isStandalone live (frame tasks resumed/suspended) - not persisted
//   RXIDS / RXCLR       census of every CAN ID seen on Bus 1 (what the module sends)
//   DIAGID <req> <rsp>  pin the UDS request/response pair (hex, > 7FF = 29-bit); DIAGID AUTO = by generation
//   UDSRAW <hex bytes>  one UDS request to the module, reply as UDSR,<hex> (multi-frame ok)
//   DTC                 ReadDTCInformation (0x19 02) -> DTCR lines + OK,DTC,<n>
//   DTCCLR              ClearDiagnosticInformation (0x14 FF FF FF)
//   SESS <1|3>          DiagnosticSessionControl;  TP = TesterPresent
//   WSLR <raw>          front left-vs-right wheel-speed split (VL - VR), VAQ lock request
//   TXADD <id> <ms> <bytes..> [MAGIC <hex>] [CNT <byte> <mask>]   extra periodic frame (bench); TXDEL / TXCLR / TXS
//   TXMUTE <id> | ALL | CLR   drop the generation's own frame(s) (bench bisect / whole-set replay)
//   MON <id..> | ALL | OFF    raw receive: RX,<bus>,<ms>,<id>,<dlc>,<hex> per frame (named IDs stay off the other bus)
//   TX <id> <bytes> / TX0     one raw frame now on Bus 1 / Bus 0 - the host runs TP2.0 / ISO-TP / D2 itself
//   ANALYZER <0|1>      1 = hand this USB port to Serial GVRET (V11.00.19; GVRET F1 7E or a reset hands it back)
//   UDSFD <0|1>         lab UDS requests + flow control as CAN FD frames (CAN FD board); 8..62-byte requests then fit
//   UDSTO <ms>          UDSRAW reply wait (default 1500)
//   BOARD / FDSTAT      board revision (1 TWAI, 2 CAN FD) / MCP2518FD controller status
//   FDRATE [kbps x]     CAN FD board bit rates (arbitration kbit/s, data-phase factor), saved
//   FDTX <bus> <id> <bytes>   one raw frame, up to 64 bytes (> 8 = CAN FD, FD board only)
//   FDMON <0|1|2|OFF>   every received frame as RX,<t_us>,<bus>,<id>,<ext>,<fd>,<len>,<hex>
//   HELP                -> list of commands
// Telemetry also carries an FB line per sample: the raw feedback frame the
// per-generation decoder last accepted (0x118 / 0x137 / 0x2C0 ...), its age,
// and the decoded engagement/state - what the module said, next to what we sent.
// Every command answers with a single OK,... or ERR,... line so a host can
// wait for a deterministic reply rather than guessing at timing.
//
// NOTE: SavvyCAN's serial GVRET mode (analyzerSerial) also owns the serial
// port and speaks binary. This task stands down entirely while that is on, so
// the two can't fight over Serial.read().
// =============================================================================

// ---- Defines -------------------------------------------------------------------

// ---- Extra periodic frames (bench only). Transmit an ID the standalone set  ----
#define LAB_EXTRA_MAX 32 // was 4: a whole replayed frame set (Ford C1 = 24 IDs) has to fit

// ---- Statics -------------------------------------------------------------------

static uint32_t labLogIntervalMs = 0; // 0 = telemetry off
static uint32_t labLastEmitMs = 0;
static char labLine[224]; // V11.00.19: was 96 - FDTX with a 64-byte payload is ~200 characters
static uint8_t labLineLen = 0;
// ---- Serial-lab UDS transactions (Bus 1, module under test) ----
// One ISO-TP request/response against udsHaldexReqId/udsHaldexRespId. Replies
// arrive through the /api/uds/read copy-tap in parseCANHdx (udsWebRxQueue),
// which also keeps them off Bus 0 - the same plumbing the web endpoint uses,
// so the two share its one-at-a-time rule (udsWebRespId doubles as the busy
// flag). Handles SF and FF/CF replies, sends the flow control itself, and
// waits through 0x78 responsePending. Refuses to run while the live-diag
// poller owns the channel: two testers interleaving on one ECU would give
// answers attributed to the wrong question.
static uint8_t labUdsBuf[512]; // V11.00.19: was 256 - a 0x23 read of 255 bytes plus header filled it exactly
struct LabExtraFrame
{
  uint32_t id;
  uint16_t periodMs;
  uint8_t dlc;
  uint8_t data[8];
  int16_t magic; // -1 = raw bytes as given, else CRC + rolling counter
  uint8_t ctr;
  int8_t cntByte; // -1 = none, else byte that carries a rolling counter
  uint8_t cntMask;
  uint8_t cntVal;
  uint32_t lastMs;
};
static LabExtraFrame labExtra[LAB_EXTRA_MAX] = {};

// ---- Raw frame bridge (bench, V11.00.18): MON + TX ----
// A host speaks any diagnostic protocol itself (TP2.0, ISO-TP, Volvo D2, KWP) by sending single frames
// with TX and reading the module's frames back as RX lines. Nothing here decodes a protocol, so a new
// controller on the bench needs no firmware change. The CAN RX tasks call labMonTap(); the lab task
// prints what it queued:  RX,<bus>,<ms>,<id hex>,<dlc>,<data hex>
#define LAB_MON_MAX 8
#define LAB_MON_DEPTH 128
static QueueHandle_t labMonQueue = nullptr;
struct LabMonFrame
{
  uint32_t ms;
  uint32_t id;
  uint8_t bus;
  uint8_t extd;
  uint8_t dlc;
  uint8_t data[8];
};
static volatile bool labMonAll = false;   // MON ALL: every frame, both buses (copied, still forwarded)
static volatile uint8_t labMonCount = 0;  // explicit IDs in labMonIds (frames kept off the other bus)
static uint32_t labMonIds[LAB_MON_MAX] = {};
static volatile uint32_t labMonDropped = 0;

// ---- FDMON (V11.00.19, from the 12.00.x FD tree): every received frame, classic and CAN FD ----
// RX,<t_us>,<bus>,<id hex>,<ext>,<fd>,<len>,<payload hex> - the format the Magna tools
// (magna_mem_probe / magna_xcp_dump) parse. Taps queue (never print) from the receive
// tasks, the lab task prints, so lines can't interleave with command replies. The queue
// (~3.6 KB) is made the first time FDMON is switched on.
#define LAB_FDMON_DEPTH 48
struct LabFdMonFrame
{
  uint32_t us;
  uint32_t id;
  uint8_t bus;
  uint8_t ext;
  uint8_t fd;
  uint8_t len;
  uint8_t data[64];
};
static QueueHandle_t labFdMonQueue = nullptr;
static volatile int8_t labFdMonBus = -1; // -1 off, 0 / 1 = that bus, 2 = both
static volatile uint32_t labFdMonDropped = 0;

// ---- Small helpers -------------------------------------------------------------

static const char *labUdsErr(int rc)
{
  switch (rc)
  {
  case -1: return "busy (web UDS read in flight)";
  case -2: return "live-diag poller owns the channel - send UDS 0 first";
  case -3: return "no memory for rx queue";
  case -4: return "CAN transmit failed on Bus 1";
  case -5: return "request must be 1..7 bytes (8..62 need UDSFD 1 on the CAN FD board)";
  case -6: return "timeout (no reply on response ID)";
  default: return "unknown";
  }
}

static void labPrintHex(const uint8_t *b, size_t n)
{
  for (size_t i = 0; i < n; i++)
    Serial.printf("%02X", b[i]);
}

// Called from parseCANHdx (bus 1) and parseCANChs (bus 0) for every received frame. Cheap when MON is
// off (two loads). Never blocks: a full queue counts a drop, reported by MON with no argument.
bool labMonTap(const twai_message_t &m, uint8_t bus)
{
  if (labMonQueue == nullptr || (!labMonAll && labMonCount == 0))
    return false;
  bool named = false;
  const uint8_t cnt = labMonCount;
  for (uint8_t i = 0; i < cnt && i < LAB_MON_MAX; i++)
    if (labMonIds[i] == m.identifier)
    {
      named = true;
      break;
    }
  if (!named && !labMonAll)
    return false;
  LabMonFrame f;
  f.ms = millis();
  f.id = m.identifier;
  f.bus = bus;
  f.extd = m.extd ? 1 : 0;
  f.dlc = m.data_length_code > 8 ? 8 : m.data_length_code;
  memcpy(f.data, m.data, 8);
  if (xQueueSend(labMonQueue, &f, 0) != pdTRUE)
    labMonDropped = labMonDropped + 1;
  return named;
}

// Print what labMonTap queued. Runs in the lab task only.
static void labMonDrain()
{
  if (labMonQueue == nullptr)
    return;
  LabMonFrame f;
  uint8_t budget = 64; // keep the command parser responsive under a flood
  while (budget-- && xQueueReceive(labMonQueue, &f, 0) == pdTRUE)
  {
    Serial.printf("RX,%u,%lu,%0*lX,%u,", (unsigned)f.bus, (unsigned long)f.ms, f.extd ? 8 : 3,
                  (unsigned long)f.id, (unsigned)f.dlc);
    for (uint8_t i = 0; i < f.dlc; i++)
      Serial.printf("%02X", f.data[i]);
    Serial.print('\n');
  }
}

// Called from rxCensusRecord (can.cpp) for every received frame, both buses, both boards.
void labFdMonTap(uint8_t bus, uint32_t id, bool extd, bool fd, uint8_t len, const uint8_t *data)
{
  const int8_t want = labFdMonBus;
  if (want < 0 || labFdMonQueue == nullptr || analyzerSerial)
    return;
  if (want != 2 && want != (int8_t)bus)
    return;
  LabFdMonFrame f;
  f.us = micros();
  f.id = id;
  f.bus = bus;
  f.ext = extd ? 1 : 0;
  f.fd = fd ? 1 : 0;
  f.len = len > 64 ? 64 : len;
  memcpy(f.data, data, f.len);
  if (xQueueSend(labFdMonQueue, &f, 0) != pdTRUE)
    labFdMonDropped = labFdMonDropped + 1;
}

static void labFdMonDrain()
{
  if (labFdMonQueue == nullptr)
    return;
  LabFdMonFrame f;
  uint8_t budget = 32; // keep the command parser responsive under a flood
  char line[200];
  while (budget-- && xQueueReceive(labFdMonQueue, &f, 0) == pdTRUE)
  {
    int p = snprintf(line, sizeof(line), "RX,%lu,%u,%0*lX,%u,%u,%u,", (unsigned long)f.us, (unsigned)f.bus,
                     f.ext ? 8 : 3, (unsigned long)f.id, (unsigned)f.ext, (unsigned)f.fd, (unsigned)f.len);
    for (uint8_t i = 0; i < f.len && p < (int)sizeof(line) - 3; i++)
      p += snprintf(line + p, sizeof(line) - p, "%02X", f.data[i]);
    line[p++] = '\n';
    Serial.write((const uint8_t *)line, p);
  }
}

// Parse "22 F1 87" or "22F187" into bytes. Returns count, 0 on a bad token.
static size_t labParseHexBytes(const char *s, uint8_t *out, size_t cap)
{
  char buf[160]; // V11.00.19: was 64 (32 bytes) - an FD request / FDTX payload is up to 64 bytes
  size_t k = 0;
  for (; *s && k < sizeof(buf) - 1; s++)
    if (*s != ' ' && *s != ',')
      buf[k++] = *s;
  buf[k] = '\0';
  if (k == 0 || (k & 1))
    return 0;
  if (k / 2 > cap)
    return 0; // V11.00.19: more bytes than the caller takes - refuse, never truncate silently
  size_t n = 0;
  for (size_t i = 0; i < k && n < cap; i += 2)
  {
    char h[3] = {buf[i], buf[i + 1], '\0'};
    char *end = nullptr;
    long v = strtol(h, &end, 16);
    if (end != h + 2)
      return 0;
    out[n++] = (uint8_t)v;
  }
  return n;
}

static void labSetStandalone(bool on)
{
  setStandaloneMode(on); // Stock -> FWD when switching on (V11.00.12)
}

// Direct lock request. Piggybacks the learn plumbing (haldexLearnActive makes
// every lock-derived byte scale by haldexLearnCF/100), which is exactly what
// the learn sweeps already use - so a CF here produces the same CAN output a
// sweep would at that step, without running a whole sweep.
static void labSetCF(int cf)
{
  if (cf < 0)
  {
    haldexLearnActive = false;
    haldexLearnCF = 0;
    haldexLearnStep = 0;
    return;
  }
  haldexLearnCancel = false;
  haldexLearnActive = true;
  haldexLearnCF = (uint8_t)cf;
  haldexLearnStep = (uint8_t)cf;
}

static bool labArgInt(const char *s, int &out)
{
  while (*s == ' ')
    s++;
  if (*s == '\0')
    return false;
  char *end = nullptr;
  const long v = strtol(s, &end, 10);
  if (end == s)
    return false;
  out = (int)v;
  return true;
}

static void labPrintStat(const char *tag)
{
  // Snapshot once so every field in a line belongs to the same instant.
  const uint32_t t = millis();
  // Haldex-reported status bits packed into one field, so a dropout can be
  // attributed rather than guessed at: b0 temp protection, b1 coupling open,
  // b2 speed limit, b3 limp, b4 AWD warning, b5/b6 clutch reports.
  const uint8_t flags =
      (uint8_t)((receivedTempProtection ? 0x01 : 0) |
                (receivedCouplingOpen ? 0x02 : 0) |
                (receivedSpeedLimit ? 0x04 : 0) |
                (receivedLimpMode ? 0x08 : 0) |
                (receivedAwdWarning ? 0x10 : 0) |
                (receivedReportClutch1 ? 0x20 : 0) |
                (receivedReportClutch2 ? 0x40 : 0));

  Serial.printf("%s,%lu,%u,%u,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u"
                ",%u,%u,%u,%u,%u,%u,%u,%d,%d"
                ",%02X%02X%02X%02X%02X%02X%02X%02X\n",
                tag,
                (unsigned long)t,
                (unsigned)bpkCeilingNm,
                (unsigned)esp14MinFloorPct,
                (int)lockTarget,
                (unsigned)haldexLearnCF,
                (unsigned)bpkLastTorqueNm,
                (unsigned)bpkLastIstNm,
                (unsigned)bpkLastSolfNm,
                (unsigned)receivedHaldexEngagement,
                (unsigned)receivedHaldexEngagementRaw,
                (unsigned)(fixHunting ? 1 : 0),
                (unsigned)((bpkStatusFl & 0x80) ? 1 : 0),
                (unsigned)state.mode,
                (unsigned)receivedVehicleSpeed,
                (unsigned)(isStandalone ? 1 : 0),
                (unsigned)(hasCANHaldex ? 1 : 0),
                (unsigned)(hasCANChassis ? 1 : 0),
                // extended fields
                (unsigned)flags,
                (unsigned)receivedLongLockState,
                (unsigned)bpkFloorNm,
                (unsigned)bpkSlewIst,
                (unsigned)bpkSlewSolf,
                (unsigned)bpkStatusFl,
                (unsigned)(wsFreeze ? 1 : 0),
                (int)wsBaseRaw,
                (int)wsFrontDeltaRaw,
                bpkLastFrame[0], bpkLastFrame[1], bpkLastFrame[2], bpkLastFrame[3],
                bpkLastFrame[4], bpkLastFrame[5], bpkLastFrame[6], bpkLastFrame[7]);

  // UDS live-diagnostics tail on its own line, tagged so the host can pair it
  // with the sample above. Only meaningful while liveDiagEnabled and Gen5;
  // values hold their last polled reading otherwise.
  // Trailing fields: session in use (0 idle / 1 default / 3 extended) and the
  // canTransmit() drop counters, so a lab run can correlate faults with the
  // diagnostic channel state and bridge health.
  Serial.printf("UDS,%lu,%u,%.3f,%.2f,%.2f,%.2f,%.3f,%u,%u,%lu,%lu\n",
                (unsigned long)t,
                (unsigned)udsClutchPWM,
                (double)udsClutchCurrent,
                (double)udsClutchTemp,
                (double)udsCoolingFinTemp,
                (double)udsModuleTemp,
                (double)udsClutchVoltage,
                (unsigned)(liveDiagEnabled ? 1 : 0),
                (unsigned)udsSessionMode,
                (unsigned long)canTxDropBus0,
                (unsigned long)canTxDropBus1);

  // Module feedback: last accepted engagement frame, raw, plus what was decoded
  // from it. Age lets a host tell "module went quiet" from "module reports 0".
  //   FB,<t>,<id hex>,<dlc>,<8 bytes hex>,<age_ms>,<eng%>,<eng_raw>,<quer_state>,<quer_sync>,<long_lock_state>,<hdx_state>
  const uint32_t fbMs = hdxFbMs;
  Serial.printf("FB,%lu,%03lX,%u,%02X%02X%02X%02X%02X%02X%02X%02X,%lu,%u,%u,%u,%u,%u,%u\n",
                (unsigned long)t,
                (unsigned long)hdxFbId,
                (unsigned)hdxFbDlc,
                hdxFbData[0], hdxFbData[1], hdxFbData[2], hdxFbData[3],
                hdxFbData[4], hdxFbData[5], hdxFbData[6], hdxFbData[7],
                (unsigned long)(fbMs ? (t - fbMs) : 0xFFFFFFFFUL),
                (unsigned)receivedHaldexEngagement,
                (unsigned)receivedHaldexEngagementRaw,
                (unsigned)receivedQuerState,
                (unsigned)receivedQuerSync,
                (unsigned)receivedLongLockState,
                (unsigned)receivedHaldexState);
}

// ---------------------------------------------------------------------------
// Serial-lab UDS transactions (Bus 1, module under test)
// ---------------------------------------------------------------------------

// V11.00.19 (ported from the 12.00.x FD tree, extended): replies are read as whole
// CanFdFrames (udsLabFdQueue), filled by the classic tap in HDX.cpp and by the FD path
// in can.cpp, so a unit that answers in CAN FD format (MQB evo / Magna 08E) works.
// ISO-TP layouts handled (ISO 15765-2):
//   single frame  classic:  b0 = 0x0N (N bytes follow)
//                 CAN FD :  b0 = 0x00, b1 = length, data from b2 (frames > 8 bytes)
//   first frame   b0 = 0x1H, b1 = L (12-bit total length), data from b2
//                 (b0..b1 = 0x1000 means a 32-bit length in b2..b5, data from b6)
//   consecutive   b0 = 0x2n, data from b1 to the end of the frame
// Requests: 1..7 bytes as a classic single frame; 8..62 bytes as a CAN FD single frame
// (UDSFD 1 on the CAN FD board). IDs above 0x7FF go out as 29-bit frames.
static uint32_t labUdsRawTimeoutMs = 1500; // UDSRAW reply wait, ms (UDSTO changes it for address scans)
#define LAB_UDS_REQ_MAX 62                 // longest CAN FD single frame (64 - 2 PCI bytes)

static bool labUdsFdReady()
{
  return udsLabSendFd && canFdActive();
}

// One diagnostic frame (request or flow control) on Bus 1 to the request ID. `data`
// holds `len` bytes, already padded with 0xAA up to a legal CAN FD length when > 8.
static bool labUdsSendFrame(const uint8_t *data, uint8_t len)
{
  CanFdFrame f;
  memset(&f, 0, sizeof(f));
  f.id = udsHaldexReqId;
  f.ext = (udsHaldexReqId > 0x7FF) ? 1 : 0;
  f.len = len;
  memcpy(f.data, data, len);
  if (labUdsFdReady())
  {
    f.fd = 1; // CAN FD format, like the evo units' own frames
    f.brs = (canFdDataFactor > 1) ? 1 : 0;
  }
  return canTransmitFd(CAN_BUS_1, f);
}

static int labUdsTransact(const uint8_t *req, size_t reqLen, uint8_t *rsp, size_t cap,
                          size_t &rspLen, uint32_t timeoutMs)
{
  rspLen = 0;
  if (reqLen == 0 || reqLen > LAB_UDS_REQ_MAX || (reqLen > 7 && !labUdsFdReady()))
    return -5;
  udsManualLastMs = millis(); // V11.00.10: the Ford live poll stands down while the lab drives the module
  {
    // A background live poll (Ford Kuga, Volvo D2) holds the tap for at most ~300 ms - wait it out
    const uint32_t until = millis() + 400;
    while (udsWebRespId != 0 && (int32_t)(until - millis()) > 0)
      vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (udsWebRespId != 0)
    return -1; // web read in flight
  if (udsPollActive)
    return -2; // live-diag poller owns the channel (UDS 0 first)
  if (udsLabFdQueue == nullptr)
    udsLabFdQueue = xQueueCreate(8, sizeof(CanFdFrame));
  if (udsLabFdQueue == nullptr)
    return -3;
  xQueueReset(udsLabFdQueue);
  udsWebBus = 1;
  udsLabOwnsRead = true;
  udsWebRespId = udsHaldexRespId;

  uint8_t out[64];
  memset(out, 0xAA, sizeof(out));
  uint8_t outLen = 8;
  if (reqLen <= 7)
  {
    out[0] = (uint8_t)reqLen; // classic SF PCI
    memcpy(&out[1], req, reqLen);
  }
  else
  {
    out[0] = 0x00; // CAN FD SF escape: length in byte 1
    out[1] = (uint8_t)reqLen;
    memcpy(&out[2], req, reqLen);
    outLen = canFdPadLen((uint8_t)(reqLen + 2));
  }
  if (!labUdsSendFrame(out, outLen))
  {
    udsWebRespId = 0;
    udsLabOwnsRead = false;
    return -4;
  }

  int rc = -6; // timeout unless something lands
  uint32_t deadline = millis() + timeoutMs;
  CanFdFrame f;
  uint32_t total = 0; // total length of a multi-frame answer
  size_t got = 0;     // bytes of it collected so far
  bool multi = false;
  while ((int32_t)(deadline - millis()) > 0)
  {
    const uint32_t rem = deadline - millis();
    if (xQueueReceive(udsLabFdQueue, &f, pdMS_TO_TICKS(rem < 50 ? rem : 50)) != pdTRUE)
      continue;
    if (f.len == 0)
      continue;
    const uint8_t pci = f.data[0] & 0xF0;
    if (!multi)
    {
      if (pci == 0x00)
      {
        size_t n = f.data[0] & 0x0F;
        size_t first = 1; // index of the first data byte
        if (n == 0 && f.len > 8)
        {
          n = f.data[1]; // CAN FD single frame: length in byte 1
          first = 2;
        }
        if (first + n > f.len)
          n = f.len - first; // never read past the frame
        if (n >= 3 && f.data[first] == 0x7F && f.data[first + 2] == 0x78)
        {
          deadline = millis() + timeoutMs; // responsePending - the real answer follows
          continue;
        }
        if (n > cap)
          n = cap;
        memcpy(rsp, &f.data[first], n);
        rspLen = n;
        rc = 0;
        break;
      }
      if (pci == 0x10)
      {
        total = ((uint32_t)(f.data[0] & 0x0F) << 8) | f.data[1];
        size_t first = 2;
        if (total == 0 && f.len >= 6)
        {
          // escape: 32-bit length in bytes 2..5
          total = ((uint32_t)f.data[2] << 24) | ((uint32_t)f.data[3] << 16) | ((uint32_t)f.data[4] << 8) | f.data[5];
          first = 6;
        }
        size_t n = f.len > first ? f.len - first : 0;
        if (n > total)
          n = total;
        if (n > cap)
          n = cap;
        memcpy(rsp, &f.data[first], n);
        got = n;
        multi = true;
        uint8_t fc[8] = {0x30, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA}; // CTS, BS all, STmin 0
        labUdsSendFrame(fc, 8);
        if (got >= total || got >= cap)
        {
          rspLen = got;
          rc = 0;
          break;
        }
        continue;
      }
      continue; // stray FC / CF - not ours
    }
    if (pci != 0x20)
      continue;
    // consecutive frame: data from byte 1 to the end of the frame (7 classic, up to 63 FD)
    size_t n = f.len - 1;
    if (got + n > total)
      n = total - got;
    if (got + n > cap)
      n = cap - got;
    memcpy(rsp + got, &f.data[1], n);
    got += n;
    if (got >= total || got >= cap)
    {
      rspLen = got;
      rc = 0;
      break;
    }
  }
  udsWebRespId = 0;
  udsLabOwnsRead = false;
  return rc;
}

// ReadDTCInformation / reportDTCByStatusMask. Walks a few status masks because
// implementations differ in which ones they accept (0xFF everything, 0x09 /
// 0x08 confirmed, 0xAE the VW tester default). One DTCR line per record:
//   DTCR,<3-byte DTC hex>,<status hex>,<SAE code>-<failure type>
static void labDtcRead()
{
  static const uint8_t masks[] = {0xFF, 0xAE, 0x09, 0x08, 0x01};
  for (uint8_t mi = 0; mi < sizeof(masks); mi++)
  {
    const uint8_t req[3] = {0x19, 0x02, masks[mi]};
    size_t n = 0;
    const int rc = labUdsTransact(req, sizeof(req), labUdsBuf, sizeof(labUdsBuf), n, 1500);
    if (rc < 0)
    {
      Serial.printf("ERR,DTC,%s\n", labUdsErr(rc));
      return;
    }
    if (n >= 3 && labUdsBuf[0] == 0x7F)
    {
      const uint8_t nrc = labUdsBuf[2];
      // 0x31 requestOutOfRange / 0x12 subFunctionNotSupported: try the next mask.
      if ((nrc == 0x31 || nrc == 0x12) && mi + 1 < sizeof(masks))
        continue;
      Serial.printf("ERR,DTC,NRC 0x%02X (mask 0x%02X)\n", nrc, masks[mi]);
      return;
    }
    if (n < 3 || labUdsBuf[0] != 0x59 || labUdsBuf[1] != 0x02)
    {
      Serial.print("ERR,DTC,unexpected reply ");
      labPrintHex(labUdsBuf, n);
      Serial.println();
      return;
    }
    const uint8_t avail = labUdsBuf[2];
    uint16_t count = 0;
    for (size_t i = 3; i + 4 <= n; i += 4)
    {
      const uint8_t b0 = labUdsBuf[i], b1 = labUdsBuf[i + 1], b2 = labUdsBuf[i + 2], st = labUdsBuf[i + 3];
      static const char letters[4] = {'P', 'C', 'B', 'U'};
      Serial.printf("DTCR,%02X%02X%02X,%02X,%c%u%X%02X-%02X\n", b0, b1, b2, st,
                    letters[(b0 >> 6) & 0x03], (unsigned)((b0 >> 4) & 0x03), (unsigned)(b0 & 0x0F), b1, b2);
      count++;
    }
    Serial.printf("OK,DTC,%u,0x%02X,0x%02X\n", (unsigned)count, masks[mi], avail);
    return;
  }
}

// One request, reply printed raw. Negative responses come back as UDSR too
// (7F <sid> <nrc>) so a host can see exactly what the module said.
static void labUdsRawCmd(const uint8_t *req, size_t reqLen, uint32_t timeoutMs)
{
  size_t n = 0;
  const int rc = labUdsTransact(req, reqLen, labUdsBuf, sizeof(labUdsBuf), n, timeoutMs);
  if (rc < 0)
  {
    Serial.printf("ERR,UDS,%s\n", labUdsErr(rc));
    return;
  }
  Serial.print("UDSR,");
  labPrintHex(labUdsBuf, n);
  Serial.println();
}

// ---------------------------------------------------------------------------
// Extra periodic frames (bench only). Transmit an ID the standalone set does
// not generate - e.g. Klemmen_Status_01 0x3C0 - to test whether the module
// under test wants it, without a firmware change per candidate.
//   TXADD <id hex> <period ms> <b0..b7 hex> [MAGIC <hex>]
//     With MAGIC: b1 low nibble rolls 0..15 on every send and b0 is the VW
//     E2E CRC-8 (B1..B7 then the constant DataID), like ESP_14 / LWI_01.
//   TXADD ... CNT <byte> <mask hex>   rolling counter in that byte, under the
//     mask, stepping by the mask's lowest bit (FF = 8-bit, 0F = nibble, E0 =
//     0x20 steps ...) - Ford C1 frames count like this (Kuga bench, V11.00.9).
//   TXDEL <id hex>   TXCLR   TXS
//   TXMUTE <id hex> | ALL | CLR    drop the generation's own frame(s) in
//     standaloneTx() (TXADD frames are never muted); no argument = list.
// ---------------------------------------------------------------------------

static void labExtraSend(uint32_t now)
{
  for (uint8_t i = 0; i < LAB_EXTRA_MAX; i++)
  {
    LabExtraFrame &e = labExtra[i];
    if (e.id == 0 || now - e.lastMs < e.periodMs)
      continue;
    e.lastMs = now;
    twai_message_t m = {};
    m.identifier = e.id;
    m.extd = e.id > 0x7FF;
    m.data_length_code = e.dlc;
    for (uint8_t b = 0; b < 8; b++)
      m.data[b] = e.data[b];
    if (e.cntByte >= 0 && e.cntByte < e.dlc && e.cntMask)
    {
      m.data[e.cntByte] = (uint8_t)((e.data[e.cntByte] & ~e.cntMask) | (e.cntVal & e.cntMask));
      e.cntVal = (uint8_t)(e.cntVal + (e.cntMask & (uint8_t)(-e.cntMask))); // + lowest set bit
    }
    if (e.magic >= 0 && e.dlc >= 2)
    {
      m.data[1] = (uint8_t)((e.data[1] & 0xF0) | (e.ctr & 0x0F));
      e.ctr = (uint8_t)((e.ctr + 1) & 0x0F);
      // CRC covers B1..B(dlc-1) then the DataID - short frames (DLC 4, e.g.
      // Klemmen_Status_01) are not zero-padded to 8.
      uint8_t in[8];
      uint8_t n = 0;
      for (uint8_t b = 1; b < e.dlc; b++)
        in[n++] = m.data[b];
      in[n++] = (uint8_t)e.magic;
      m.data[0] = crc8Autosar(in, n);
    }
    canTransmit(CAN_BUS_1, &m);
  }
}

static void labExtraCmd(const char *verb, char *arg)
{
  if (strcmp(verb, "TXCLR") == 0)
  {
    for (uint8_t i = 0; i < LAB_EXTRA_MAX; i++) labExtra[i].id = 0;
    Serial.println("OK,TXCLR");
    return;
  }
  if (strcmp(verb, "TXS") == 0)
  {
    for (uint8_t i = 0; i < LAB_EXTRA_MAX; i++)
      if (labExtra[i].id)
      {
        Serial.printf("TXS,%03lX,%u,%u,", (unsigned long)labExtra[i].id, (unsigned)labExtra[i].periodMs,
                      (unsigned)labExtra[i].dlc);
        for (uint8_t b = 0; b < 8; b++) Serial.printf("%02X", labExtra[i].data[b]);
        if (labExtra[i].magic >= 0) Serial.printf(",MAGIC %02X", (unsigned)labExtra[i].magic);
        if (labExtra[i].cntByte >= 0)
          Serial.printf(",CNT %d %02X", (int)labExtra[i].cntByte, (unsigned)labExtra[i].cntMask);
        Serial.println();
      }
    Serial.println("OK,TXS");
    return;
  }
  char *tok = strtok(arg, " ");
  if (!tok) { Serial.printf("ERR,%s needs <id hex> ...\n", verb); return; }
  const uint32_t id = (uint32_t)strtoul(tok, nullptr, 16);
  if (id == 0 || id > 0x1FFFFFFF) { Serial.printf("ERR,%s bad id\n", verb); return; }
  if (strcmp(verb, "TXDEL") == 0)
  {
    for (uint8_t i = 0; i < LAB_EXTRA_MAX; i++)
      if (labExtra[i].id == id) labExtra[i].id = 0;
    Serial.printf("OK,TXDEL,%03lX\n", (unsigned long)id);
    return;
  }
  // TXADD
  tok = strtok(nullptr, " ");
  const int period = tok ? atoi(tok) : 0;
  if (period < 10 || period > 10000) { Serial.println("ERR,TXADD period 10..10000 ms"); return; }
  LabExtraFrame e = {};
  e.id = id;
  e.periodMs = (uint16_t)period;
  e.magic = -1;
  e.cntByte = -1;
  while ((tok = strtok(nullptr, " ")) != nullptr)
  {
    if (strcmp(tok, "CNT") == 0)
    {
      char *b = strtok(nullptr, " ");
      char *mk = b ? strtok(nullptr, " ") : nullptr;
      if (!b || !mk) { Serial.println("ERR,TXADD CNT needs <byte> <mask hex>"); return; }
      const int bi = atoi(b);
      if (bi < 0 || bi > 7) { Serial.println("ERR,TXADD CNT byte 0..7"); return; }
      e.cntByte = (int8_t)bi;
      e.cntMask = (uint8_t)strtoul(mk, nullptr, 16);
      continue;
    }
    if (strcmp(tok, "MAGIC") == 0)
    {
      tok = strtok(nullptr, " ");
      if (!tok) { Serial.println("ERR,TXADD MAGIC needs a hex byte"); return; }
      e.magic = (int16_t)(strtoul(tok, nullptr, 16) & 0xFF);
      continue;
    }
    if (e.dlc >= 8) { Serial.println("ERR,TXADD more than 8 data bytes"); return; }
    e.data[e.dlc++] = (uint8_t)strtoul(tok, nullptr, 16);
  }
  if (e.dlc == 0) { Serial.println("ERR,TXADD needs data bytes"); return; }
  int slot = -1;
  for (uint8_t i = 0; i < LAB_EXTRA_MAX; i++)
    if (labExtra[i].id == id) { slot = i; break; }
  if (slot < 0)
    for (uint8_t i = 0; i < LAB_EXTRA_MAX; i++)
      if (labExtra[i].id == 0) { slot = i; break; }
  if (slot < 0) { Serial.println("ERR,TXADD no free slots (TXCLR first)"); return; }
  labExtra[slot] = e;
  Serial.printf("OK,TXADD,%03lX,%u,%u%s%s\n", (unsigned long)id, (unsigned)e.periodMs, (unsigned)e.dlc,
                e.magic >= 0 ? ",CRC" : "", e.cntByte >= 0 ? ",CNT" : "");
}

static void labMuteCmd(char *arg)
{
  while (*arg == ' ')
    arg++;
  if (*arg == 0)
  {
    Serial.printf("TXMUTE,ALL,%d", labMuteAll ? 1 : 0);
    for (uint8_t i = 0; i < LAB_MUTE_MAX; i++)
      if (labMuteIds[i]) Serial.printf(",%03lX", (unsigned long)labMuteIds[i]);
    Serial.println();
    Serial.println("OK,TXMUTE");
    return;
  }
  if (strncasecmp(arg, "ALL", 3) == 0) { labMuteAll = true; Serial.println("OK,TXMUTE,ALL"); return; }
  if (strncasecmp(arg, "CLR", 3) == 0)
  {
    labMuteAll = false;
    for (uint8_t i = 0; i < LAB_MUTE_MAX; i++) labMuteIds[i] = 0;
    Serial.println("OK,TXMUTE,CLR");
    return;
  }
  const uint32_t id = (uint32_t)strtoul(arg, nullptr, 16);
  if (id == 0 || id > 0x1FFFFFFF) { Serial.println("ERR,TXMUTE <id hex> | ALL | CLR"); return; }
  for (uint8_t i = 0; i < LAB_MUTE_MAX; i++)
    if (labMuteIds[i] == id) { Serial.printf("OK,TXMUTE,%03lX\n", (unsigned long)id); return; }
  for (uint8_t i = 0; i < LAB_MUTE_MAX; i++)
    if (labMuteIds[i] == 0)
    {
      labMuteIds[i] = id;
      Serial.printf("OK,TXMUTE,%03lX\n", (unsigned long)id);
      return;
    }
  Serial.println("ERR,TXMUTE no free slots (TXMUTE CLR first)");
}

static void labHandleLine(char *line)
{
  // Split verb / argument.
  char *arg = line;
  while (*arg && *arg != ' ')
    arg++;
  if (*arg == ' ')
    *arg++ = '\0';
  for (char *p = line; *p; p++)
    *p = (char)toupper((unsigned char)*p);

  int v = 0;

  if (strcmp(line, "PING") == 0)
  {
    Serial.println("OK,PING");
  }
  else if (strcmp(line, "GET") == 0)
  {
    labPrintStat("STAT");
  }
  else if (strcmp(line, "LOG") == 0)
  {
    if (!labArgInt(arg, v))
    {
      Serial.println("ERR,LOG needs ms");
      return;
    }
    labLogIntervalMs = (v <= 0) ? 0 : (uint32_t)max(v, 20);
    Serial.printf("OK,LOG,%lu\n", (unsigned long)labLogIntervalMs);
  }
  else if (strcmp(line, "CEIL") == 0)
  {
    if (!labArgInt(arg, v))
    {
      Serial.println("ERR,CEIL needs Nm");
      return;
    }
    bpkCeilingNm = (uint16_t)constrain(v, 10, 500);
    Serial.printf("OK,CEIL,%u\n", (unsigned)bpkCeilingNm);
  }
  else if (strcmp(line, "FLOOR") == 0)
  {
    if (!labArgInt(arg, v))
    {
      Serial.println("ERR,FLOOR needs %");
      return;
    }
    esp14MinFloorPct = (uint8_t)constrain(v, 0, 100);
    Serial.printf("OK,FLOOR,%u\n", (unsigned)esp14MinFloorPct);
  }
  else if (strcmp(line, "FIXHUNT") == 0)
  {
    if (!labArgInt(arg, v))
    {
      Serial.println("ERR,FIXHUNT needs 0|1");
      return;
    }
    fixHunting = (v != 0);
    Serial.printf("OK,FIXHUNT,%u\n", (unsigned)(fixHunting ? 1 : 0));
  }
  else if (strcmp(line, "QBIT") == 0)
  {
    if (!labArgInt(arg, v))
    {
      Serial.println("ERR,QBIT needs 0|1");
      return;
    }
    // MO_QBit_Motormomente is bit 63 = 0x80 of the byte-7 status field.
    bpkStatusFl = (uint8_t)(v ? (bpkStatusFl | 0x80) : (bpkStatusFl & ~0x80));
    Serial.printf("OK,QBIT,%u,STATUS,0x%02X\n", (unsigned)(v ? 1 : 0), (unsigned)bpkStatusFl);
  }
  else if (strcmp(line, "BPKFLOOR") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,BPKFLOOR needs Nm"); return; }
    bpkFloorNm = (uint16_t)constrain(v, 0, 500);
    Serial.printf("OK,BPKFLOOR,%u\n", (unsigned)bpkFloorNm);
  }
  else if (strcmp(line, "SLEWIST") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,SLEWIST needs Nm/cycle (0=instant)"); return; }
    bpkSlewIst = (uint16_t)constrain(v, 0, 1000);
    Serial.printf("OK,SLEWIST,%u\n", (unsigned)bpkSlewIst);
  }
  else if (strcmp(line, "SLEWSOLF") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,SLEWSOLF needs Nm/cycle (0=instant)"); return; }
    bpkSlewSolf = (uint16_t)constrain(v, 0, 1000);
    Serial.printf("OK,SLEWSOLF,%u\n", (unsigned)bpkSlewSolf);
  }
  else if (strcmp(line, "TRAEG") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,TRAEG needs raw 0..1023 (509=0Nm)"); return; }
    bpkTraegRaw = (uint16_t)constrain(v, 0, 1023);
    Serial.printf("OK,TRAEG,%u\n", (unsigned)bpkTraegRaw);
  }
  else if (strcmp(line, "SCHUB") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,SCHUB needs raw 0..511 (509=0Nm)"); return; }
    bpkSchubRaw = (uint16_t)constrain(v, 0, 511);
    Serial.printf("OK,SCHUB,%u\n", (unsigned)bpkSchubRaw);
  }
  else if (strcmp(line, "STATUS") == 0)
  {
    // Accepts decimal or 0x-prefixed hex for the whole byte-7 status field.
    while (*arg == ' ') arg++;
    long sv = strtol(arg, nullptr, 0);
    if (arg[0] == '\0') { Serial.println("ERR,STATUS needs a byte e.g. 0xA0"); return; }
    bpkStatusFl = (uint8_t)(sv & 0xFF);
    Serial.printf("OK,STATUS,0x%02X\n", (unsigned)bpkStatusFl);
  }
  else if (strcmp(line, "FORCEIST") == 0)
  {
    while (*arg == ' ') arg++;
    if (strncasecmp(arg, "AUTO", 4) == 0) { bpkForceIstNm = -1; Serial.println("OK,FORCEIST,AUTO"); return; }
    if (!labArgInt(arg, v)) { Serial.println("ERR,FORCEIST needs Nm or AUTO"); return; }
    bpkForceIstNm = constrain(v, 0, 500);
    Serial.printf("OK,FORCEIST,%d\n", (int)bpkForceIstNm);
  }
  else if (strcmp(line, "FORCESOLF") == 0)
  {
    while (*arg == ' ') arg++;
    if (strncasecmp(arg, "AUTO", 4) == 0) { bpkForceSolfNm = -1; Serial.println("OK,FORCESOLF,AUTO"); return; }
    if (!labArgInt(arg, v)) { Serial.println("ERR,FORCESOLF needs Nm or AUTO"); return; }
    bpkForceSolfNm = constrain(v, 0, 500);
    Serial.printf("OK,FORCESOLF,%d\n", (int)bpkForceSolfNm);
  }
  else if (strcmp(line, "WSFREEZE") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,WSFREEZE needs 0|1"); return; }
    wsFreeze = (v != 0);
    Serial.printf("OK,WSFREEZE,%u\n", (unsigned)(wsFreeze ? 1 : 0));
  }
  else if (strcmp(line, "WSBASE") == 0)
  {
    // Raw ESP_19 counts per corner; 0 restores the legacy free-running counter.
    // 0.0075 km/h per count, so 1333 counts ~= 10 km/h.
    if (!labArgInt(arg, v)) { Serial.println("ERR,WSBASE needs raw counts (0=legacy)"); return; }
    wsBaseRaw = (uint16_t)constrain(v, 0, 65535);
    Serial.printf("OK,WSBASE,%u\n", (unsigned)wsBaseRaw);
  }
  else if (strcmp(line, "WSDITHER") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,WSDITHER needs raw counts"); return; }
    wsDitherRaw = (uint16_t)constrain(v, 0, 10000);
    Serial.printf("OK,WSDITHER,%u\n", (unsigned)wsDitherRaw);
  }
  else if (strcmp(line, "WSFRONT") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,WSFRONT needs raw counts (can be negative)"); return; }
    wsFrontDeltaRaw = constrain(v, -20000, 20000);
    Serial.printf("OK,WSFRONT,%d\n", (int)wsFrontDeltaRaw);
  }
  else if (strcmp(line, "WSLR") == 0)
  {
    // Front left-vs-right split (VL - VR) in raw counts, 0.0075 km/h each.
    // Works in both legacy and WSBASE mode. The VAQ-specific slip lock request.
    if (!labArgInt(arg, v)) { Serial.println("ERR,WSLR needs raw counts (VL-VR, can be negative)"); return; }
    wsLeftRightDeltaRaw = constrain(v, -40000, 40000);
    Serial.printf("OK,WSLR,%d\n", (int)wsLeftRightDeltaRaw);
  }
  else if (strcmp(line, "MODE") == 0)
  {
    if (!labArgInt(arg, v) || v < 0 || v > 5)
    {
      Serial.println("ERR,MODE needs 0..5");
      return;
    }
    // Same rules as the web / buttons (requestMode, IO.cpp): refused while the
    // controller is disabled, and Stock in standalone keeps the last driving mode.
    // The reply carries the mode actually set.
    if (!requestMode((uint8_t)v))
    {
      Serial.println("ERR,MODE controller disabled");
      return;
    }
    Serial.printf("OK,MODE,%u\n", (unsigned)state.mode);
  }
  else if (strcmp(line, "CF") == 0)
  {
    while (*arg == ' ')
      arg++;
    if (strncasecmp(arg, "OFF", 3) == 0)
    {
      labSetCF(-1);
      Serial.println("OK,CF,OFF");
      return;
    }
    if (!labArgInt(arg, v) || v < 0 || v > 100)
    {
      Serial.println("ERR,CF needs 0..100 or OFF");
      return;
    }
    labSetCF(v);
    Serial.printf("OK,CF,%u\n", (unsigned)haldexLearnCF);
  }
  else if (strcmp(line, "DANGER") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,DANGER needs 0|1"); return; }
    dangerZoneEnabled = (v != 0);
    Serial.printf("OK,DANGER,%u\n", (unsigned)(dangerZoneEnabled ? 1 : 0));
  }
  else if (strcmp(line, "DANGERNM") == 0)
  {
    // Motor_11 BPK ceiling applied while Danger Zone is live (same range as CEIL).
    if (!labArgInt(arg, v)) { Serial.println("ERR,DANGERNM needs Nm"); return; }
    dangerZoneNm = (uint16_t)constrain(v, 10, 500);
    Serial.printf("OK,DANGERNM,%u\n", (unsigned)dangerZoneNm);
  }
  else if (strcmp(line, "UDS") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.println("ERR,UDS needs 0|1"); return; }
    liveDiagEnabled = (v != 0);
    Serial.printf("OK,UDS,%u\n", (unsigned)(liveDiagEnabled ? 1 : 0));
  }
  else if (strcmp(line, "BLOCKS") == 0)
  {
    // List the frame-edit blocks for the live generation, so individual CAN
    // frames can be isolated - the lock request for attributing behaviour to a frame.
    const int gi = frameEditGenIdx(haldexGeneration);
    if (gi < 0) { Serial.println("ERR,BLOCKS,no gated blocks for this generation"); return; }
    const uint64_t m = activeFrameEditMask()[gi];
    for (uint16_t i = 0; i < frameEditBlockCount; i++)
    {
      if (frameEditBlocks[i].genIdx != (uint8_t)gi) continue;
      const uint8_t b = frameEditBlocks[i].bit;
      Serial.printf("BLK,%u,%u,%s\n", (unsigned)b,
                    (unsigned)((m >> b) & 0x1ULL), frameEditBlocks[i].name);
    }
    Serial.printf("OK,BLOCKS,0x%08lX\n", (unsigned long)(m & 0xFFFFFFFFULL));
  }
  else if (strcmp(line, "BLOCK") == 0)
  {
    // BLOCK <bit> <0|1> - enable/disable editing of one CAN frame live.
    while (*arg == ' ') arg++;
    char *sp2 = arg;
    while (*sp2 && *sp2 != ' ') sp2++;
    if (*sp2 != ' ') { Serial.println("ERR,BLOCK needs <bit> <0|1>"); return; }
    *sp2++ = '\0';
    int bit = atoi(arg), on = atoi(sp2);
    const int gi = frameEditGenIdx(haldexGeneration);
    if (gi < 0 || bit < 0 || bit > 63) { Serial.println("ERR,BLOCK bad bit"); return; }
    if (longLearnActive) { Serial.println("ERR,BLOCK Long Learn is running"); return; } // it swaps blocks itself
    uint64_t *mask = activeFrameEditMask();
    if (on) mask[gi] |= (1ULL << bit);
    else    mask[gi] &= ~(1ULL << bit);
    Serial.printf("OK,BLOCK,%d,%d,0x%08lX\n", bit, on ? 1 : 0,
                  (unsigned long)(mask[gi] & 0xFFFFFFFFULL));
  }
  else if (strcmp(line, "OVR") == 0)
  {
    // OVR <hexCanId> <byteIdx> <value|AUTO> - force one byte of one frame.
    while (*arg == ' ') arg++;
    char *a2 = arg; while (*a2 && *a2 != ' ') a2++;
    if (*a2 != ' ') { Serial.println("ERR,OVR needs <hexid> <byte> <val|AUTO>"); return; }
    *a2++ = '\0';
    char *a3 = a2; while (*a3 && *a3 != ' ') a3++;
    if (*a3 != ' ') { Serial.println("ERR,OVR needs <hexid> <byte> <val|AUTO>"); return; }
    *a3++ = '\0';
    const uint32_t id = (uint32_t)strtoul(arg, nullptr, 16); // 32-bit: Volvo IDs are 29-bit
    const uint8_t bi = (uint8_t)atoi(a2);
    if (bi > 7) { Serial.println("ERR,OVR byte must be 0..7"); return; }
    const bool clear = (strncasecmp(a3, "AUTO", 4) == 0);
    // Replace an existing slot for this id/byte, else take a free one.
    int slot = -1;
    for (uint8_t i = 0; i < LAB_OVR_MAX; i++)
      if (labOverrides[i].canId == id && labOverrides[i].byteIdx == bi) { slot = i; break; }
    if (clear)
    {
      if (slot >= 0) labOverrides[slot].canId = 0;
      Serial.printf("OK,OVR,%03lX,%u,AUTO\n", (unsigned long)id, bi);
      return;
    }
    if (slot < 0)
      for (uint8_t i = 0; i < LAB_OVR_MAX; i++)
        if (labOverrides[i].canId == 0) { slot = i; break; }
    if (slot < 0) { Serial.println("ERR,OVR no free slots (OVRCLR first)"); return; }
    labOverrides[slot].canId = id;
    labOverrides[slot].byteIdx = bi;
    labOverrides[slot].value = (uint8_t)strtol(a3, nullptr, 0);
    Serial.printf("OK,OVR,%03lX,%u,0x%02X\n", (unsigned long)id, bi, labOverrides[slot].value);
  }
  else if (strcmp(line, "OVRCLR") == 0)
  {
    for (uint8_t i = 0; i < LAB_OVR_MAX; i++) labOverrides[i].canId = 0;
    Serial.println("OK,OVRCLR");
  }
  else if (strcmp(line, "OVRS") == 0)
  {
    for (uint8_t i = 0; i < LAB_OVR_MAX; i++)
      if (labOverrides[i].canId)
        Serial.printf("OVRS,%03lX,%u,0x%02X\n", (unsigned long)labOverrides[i].canId,
                      labOverrides[i].byteIdx, labOverrides[i].value);
    Serial.println("OK,OVRS");
  }
  else if (strcmp(line, "TXADD") == 0 || strcmp(line, "TXDEL") == 0 || strcmp(line, "TXCLR") == 0 ||
           strcmp(line, "TXS") == 0)
  {
    labExtraCmd(line, arg);
  }
  else if (strcmp(line, "TXMUTE") == 0)
  {
    labMuteCmd(arg);
  }
  else if (strcmp(line, "GEN") == 0)
  {
    // Live generation switch (not persisted). Lets one bench session A/B the
    // 0CQ and VAQ frame sets, and moves the UDS pair with it.
    if (!labArgInt(arg, v))
    {
      // No argument: report. A host script needs to know what it is driving.
      Serial.printf("OK,GEN,%u,DIAGID,%03lX,%03lX\n", (unsigned)haldexGeneration,
                    (unsigned long)udsHaldexReqId, (unsigned long)udsHaldexRespId);
      return;
    }
    // The user list, plus 42 (Ford, untested) for bench work only - it isn't in the UI
    if (!isSupportedGeneration((uint8_t)v) && v != 42)
    { Serial.println("ERR,GEN unsupported generation"); return; }
    if (longLearnActive)
    { Serial.println("ERR,GEN Long Learn is running"); return; }
    // Note: moving to/from 21 (Volvo P2 Gen2, 250 kbit/s) saves the generation and
    // restarts the controller ~2 s later, so unlike the others it does persist.
    haldexGeneration = (uint8_t)v;
    udsApplyDefaultIds();
    Serial.printf("OK,GEN,%u,DIAGID,%03lX,%03lX\n", (unsigned)haldexGeneration,
                  (unsigned long)udsHaldexReqId, (unsigned long)udsHaldexRespId);
  }
  else if (strcmp(line, "SA") == 0)
  {
    if (!labArgInt(arg, v)) { Serial.printf("OK,SA,%u\n", (unsigned)(isStandalone ? 1 : 0)); return; }
    if (longLearnActive) { Serial.println("ERR,SA Long Learn is running"); return; } // it works on one mode's mask
    labSetStandalone(v != 0);
    Serial.printf("OK,SA,%u\n", (unsigned)(isStandalone ? 1 : 0));
  }
  else if (strcmp(line, "ANALYZER") == 0)
  {
    // V11.00.19: ANALYZER 1 hands this USB port to Serial GVRET (SavvyCAN / HaldexTool) -
    // the same as the web UI's "Serial analyzer" switch, without the web UI. Not saved
    // (analyzerSerial never is): GVRET command F1 7E, or a reset, hands the port back to
    // this lab. Standalone frames keep running. ANALYZER 0 is accepted (already the lab).
    // No argument: OK,ANALYZER,<serial>,<wifi>,<frames dropped by the analyzer queue>
    if (!labArgInt(arg, v))
    {
      Serial.printf("OK,ANALYZER,%u,%u,%lu\n", (unsigned)(analyzerSerial ? 1 : 0), (unsigned)(analyzerMode ? 1 : 0),
                    (unsigned long)analyzerDroppedFrames());
      return;
    }
    Serial.printf("OK,ANALYZER,%u\n", (unsigned)(v ? 1 : 0));
    Serial.flush();
    if (v)
    {
      labLogIntervalMs = 0; // no telemetry lines into the binary stream
      setAnalyzerSerialMode(true);
    }
  }
  else if (strcmp(line, "RXIDS") == 0)
  {
    // Every CAN ID seen on Bus 1 since boot / RXCLR. In standalone that is
    // exactly what the module transmits.
    //   RXID,<id hex>,<ext>,<count>,<period ms>,<dlc>,<8 bytes hex>,<age ms>
    const uint32_t now = millis();
    unsigned n = 0;
    for (uint8_t i = 0; i < HDX_RX_STATS_MAX; i++)
    {
      const HdxRxStat &s = hdxRxStats[i];
      if (s.id == 0) continue;
      Serial.printf("RXID,%0*lX,%u,%lu,%u,%u,%02X%02X%02X%02X%02X%02X%02X%02X,%lu\n",
                    s.extd ? 8 : 3, (unsigned long)s.id, (unsigned)s.extd, (unsigned long)s.count,
                    (unsigned)s.periodMs, (unsigned)s.dlc,
                    s.data[0], s.data[1], s.data[2], s.data[3], s.data[4], s.data[5], s.data[6], s.data[7],
                    (unsigned long)(now - s.lastMs));
      n++;
    }
    Serial.printf("OK,RXIDS,%u,%lu\n", n, (unsigned long)hdxRxDroppedIds);
  }
  else if (strcmp(line, "RXCLR") == 0)
  {
    canRxCensusClear(); // both buses (V11.00.12)
    Serial.println("OK,RXCLR");
  }
  else if (strcmp(line, "DIAGID") == 0)
  {
    // DIAGID <reqhex> <rsphex> pins the pair; DIAGID AUTO hands it back to the
    // per-generation default (0x70F/0x779 Haldex, 0x71E/0x788 VAQ).
    while (*arg == ' ') arg++;
    if (*arg == '\0')
    {
      Serial.printf("OK,DIAGID,%s,%03lX,%03lX\n", udsIdsManual ? "MANUAL" : "AUTO",
                    (unsigned long)udsHaldexReqId, (unsigned long)udsHaldexRespId);
      return;
    }
    if (strncasecmp(arg, "AUTO", 4) == 0)
    {
      udsIdsManual = false;
      udsApplyDefaultIds();
      Serial.printf("OK,DIAGID,AUTO,%03lX,%03lX\n", (unsigned long)udsHaldexReqId, (unsigned long)udsHaldexRespId);
      return;
    }
    char *a2 = arg; while (*a2 && *a2 != ' ') a2++;
    if (*a2 != ' ') { Serial.println("ERR,DIAGID needs <reqhex> <rsphex> or AUTO"); return; }
    *a2++ = '\0';
    const uint32_t rq = (uint32_t)strtoul(arg, nullptr, 16);
    const uint32_t rs = (uint32_t)strtoul(a2, nullptr, 16);
    // V11.00.19: IDs above 7FF go out as 29-bit frames (Magna 08E 1C4000CC / 17FC00CC, Volvo D2 ...)
    if (rq == 0 || rs == 0 || rq > 0x1FFFFFFF || rs > 0x1FFFFFFF) { Serial.println("ERR,DIAGID ids must be 001..1FFFFFFF"); return; }
    udsHaldexReqId = rq;
    udsHaldexRespId = rs;
    udsIdsManual = true;
    Serial.printf("OK,DIAGID,%03lX,%03lX\n", (unsigned long)udsHaldexReqId, (unsigned long)udsHaldexRespId);
  }
  else if (strcmp(line, "UDSRAW") == 0)
  {
    uint8_t req[LAB_UDS_REQ_MAX];
    const size_t n = labParseHexBytes(arg, req, sizeof(req));
    if (n == 0) { Serial.println("ERR,UDSRAW needs 1..7 hex bytes e.g. 22 F1 87 (up to 62 with UDSFD 1 on the CAN FD board)"); return; }
    labUdsRawCmd(req, n, labUdsRawTimeoutMs);
  }
  else if (strcmp(line, "UDSFD") == 0)
  {
    // UDSFD <0|1> (V11.00.19): lab diagnostic requests + flow control as classic frames
    // (0, default) or as CAN FD frames (1, CAN FD board only). The MQB evo / Magna units
    // send all their own frames in CAN FD format and may only answer FD requests.
    if (labArgInt(arg, v))
    {
      if (v != 0 && boardRev != BOARD_REV_CANFD) { Serial.println("ERR,UDSFD needs the CAN FD board"); return; }
      udsLabSendFd = (v != 0);
    }
    Serial.printf("OK,UDSFD,%u\n", (unsigned)(udsLabSendFd ? 1 : 0));
  }
  else if (strcmp(line, "UDSTO") == 0)
  {
    // UDSTO <ms> (V11.00.19): how long UDSRAW waits for an answer. 1500 by default; an
    // address scan sets ~150 (a VW module answers TesterPresent within 50 ms).
    if (!labArgInt(arg, v)) { Serial.printf("OK,UDSTO,%lu\n", (unsigned long)labUdsRawTimeoutMs); return; }
    if (v < 50 || v > 5000) { Serial.println("ERR,UDSTO range 50..5000 ms"); return; }
    labUdsRawTimeoutMs = (uint32_t)v;
    Serial.printf("OK,UDSTO,%lu\n", (unsigned long)labUdsRawTimeoutMs);
  }
  else if (strcmp(line, "BOARD") == 0)
  {
    // OK,BOARD,<rev>,PIN,<id pin>,FD,<active>,<arb kbps>,<data factor>   (rev 1 = TWAI, 2 = CAN FD)
    Serial.printf("OK,BOARD,%u,PIN,%d,FD,%u,%u,%u\n", (unsigned)boardRev, BOARD_ID_PIN,
                  (unsigned)(canFdActive() ? 1 : 0), (unsigned)canFdArbKbps, (unsigned)canFdDataFactor);
  }
  else if (strcmp(line, "FDSTAT") == 0)
  {
    // FDS,<bus>,<up>,<begin err>,<mode>,<tec>,<rec>,<trec flags hex>,<hw rx ovf>,<drv rx peak>,
    //     <drv tx count>,<drv tx peak>,<tx drops>,<rx frames>,<rx fd frames>
    for (uint8_t b = 0; b < 2; b++)
    {
      CanFdStatus st;
      if (!canFdGetStatus(b, st)) { Serial.printf("FDS,%u,0,-,-,-,-,-,-,-,-,-,-,-,-\n", (unsigned)b); continue; }
      Serial.printf("FDS,%u,%u,0x%lX,%u,%u,%u,0x%02lX,%u,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    (unsigned)b, (unsigned)(st.up ? 1 : 0), (unsigned long)st.beginError, (unsigned)st.mode,
                    (unsigned)((st.trec >> 8) & 0xFF), (unsigned)(st.trec & 0xFF),
                    (unsigned long)((st.trec >> 16) & 0x3F), (unsigned)st.hwRxOverflow,
                    (unsigned long)st.drvRxPeak, (unsigned long)st.drvTxCount, (unsigned long)st.drvTxPeak,
                    (unsigned long)st.txDrops, (unsigned long)st.rxFrames, (unsigned long)st.rxFdFrames);
    }
    CanFdStatus st0;
    canFdGetStatus(0, st0);
    Serial.printf("OK,FDSTAT,%u,%lu,%lu\n", (unsigned)(canFdActive() ? 1 : 0),
                  (unsigned long)st0.arbKbps, (unsigned long)st0.dataKbps);
  }
  else if (strcmp(line, "FDRATE") == 0)
  {
    // FDRATE [arb_kbps data_factor]: report, or re-time both MCP2518FDs live (saved).
    while (*arg == ' ') arg++;
    if (*arg == '\0')
    {
      Serial.printf("OK,FDRATE,%u,%u,%u\n", (unsigned)canFdArbKbps, (unsigned)canFdDataFactor,
                    (unsigned)(canFdActive() ? 1 : 0));
      return;
    }
    char *a2 = arg; while (*a2 && *a2 != ' ') a2++;
    if (*a2 != ' ') { Serial.println("ERR,FDRATE needs <arb kbps> <data factor>"); return; }
    *a2++ = '\0';
    const int kbps = atoi(arg), fac = atoi(a2);
    if (kbps < 125 || kbps > 1000 || fac < 1 || fac > 10) { Serial.println("ERR,FDRATE range: kbps 125..1000, factor 1..10"); return; }
    if (boardRev != BOARD_REV_CANFD) { Serial.println("ERR,FDRATE needs the CAN FD board"); return; }
    canFdArbKbps = (uint16_t)kbps;
    canFdDataFactor = (uint8_t)fac; // saved by the EEPROM task
    const bool ok = canFdRestart(canFdArbKbps, canFdDataFactor);
    canBusSpeedKbps = canFdArbKbps; // what GVRET bus info reports
    Serial.printf("OK,FDRATE,%u,%u,%u\n", (unsigned)canFdArbKbps, (unsigned)canFdDataFactor, (unsigned)(ok ? 1 : 0));
  }
  else if (strcmp(line, "FDTX") == 0)
  {
    // FDTX <bus> <hexid> <hexbytes> - one raw frame now; > 8 bytes goes out as CAN FD
    // (padded to a legal length with 00). id > 7FF = 29-bit. TWAI board: 0..8 bytes only.
    while (*arg == ' ') arg++;
    char *a2 = arg; while (*a2 && *a2 != ' ') a2++;
    if (*a2 != ' ') { Serial.println("ERR,FDTX needs <bus> <hexid> <hexbytes>"); return; }
    *a2++ = '\0';
    while (*a2 == ' ') a2++;
    char *a3 = a2; while (*a3 && *a3 != ' ') a3++;
    if (*a3 == ' ') *a3++ = '\0';
    const int bus = atoi(arg);
    if (bus < 0 || bus > 1) { Serial.println("ERR,FDTX bus must be 0 or 1"); return; }
    CanFdFrame f;
    memset(&f, 0, sizeof(f));
    f.id = (uint32_t)strtoul(a2, nullptr, 16);
    if (f.id == 0 || f.id > 0x1FFFFFFF) { Serial.println("ERR,FDTX bad id"); return; }
    f.ext = (f.id > 0x7FF) ? 1 : 0;
    size_t n = 0;
    while (*a3 == ' ') a3++;
    if (*a3)
    {
      n = labParseHexBytes(a3, f.data, 64);
      if (n == 0) { Serial.println("ERR,FDTX 0..64 data bytes"); return; }
    }
    f.len = canFdPadLen((uint8_t)n);
    if (f.len > 8)
    {
      if (boardRev != BOARD_REV_CANFD) { Serial.println("ERR,FDTX > 8 bytes needs the CAN FD board"); return; }
      f.fd = 1;
      f.brs = (canFdDataFactor > 1) ? 1 : 0;
    }
    const bool ok = canTransmitFd((uint8_t)bus, f);
    Serial.printf("%s,FDTX,%d,%lX,%u,%u\n", ok ? "OK" : "ERR", bus, (unsigned long)f.id, (unsigned)f.len, (unsigned)f.fd);
  }
  else if (strcmp(line, "FDMON") == 0)
  {
    // FDMON <0|1|2|OFF>: stream every received frame (classic + CAN FD) as text - a
    // candump-style log that needs no SavvyCAN. 0 = chassis, 1 = Haldex / diff, 2 = both.
    //   RX,<t_us>,<bus>,<id>,<ext>,<fd>,<len>,<hex>
    // No argument: OK,FDMON,<bus or -1>,<dropped>
    while (*arg == ' ') arg++;
    if (*arg == '\0') { Serial.printf("OK,FDMON,%d,%lu\n", (int)labFdMonBus, (unsigned long)labFdMonDropped); return; }
    if (strncasecmp(arg, "OFF", 3) == 0)
    {
      labFdMonBus = -1;
      if (labFdMonQueue) xQueueReset(labFdMonQueue);
      Serial.println("OK,FDMON,OFF");
      return;
    }
    if (!labArgInt(arg, v) || v < 0 || v > 2) { Serial.println("ERR,FDMON needs 0|1|2|OFF"); return; }
    if (labFdMonQueue == nullptr)
      labFdMonQueue = xQueueCreate(LAB_FDMON_DEPTH, sizeof(LabFdMonFrame));
    if (labFdMonQueue == nullptr) { Serial.println("ERR,FDMON no memory"); return; }
    xQueueReset(labFdMonQueue);
    labFdMonDropped = 0;
    labFdMonBus = (int8_t)v;
    Serial.printf("OK,FDMON,%d\n", (int)labFdMonBus);
  }
  else if (strcmp(line, "DTC") == 0)
  {
    labDtcRead();
  }
  else if (strcmp(line, "DTCCLR") == 0)
  {
    const uint8_t req[4] = {0x14, 0xFF, 0xFF, 0xFF};
    size_t n = 0;
    const int rc = labUdsTransact(req, sizeof(req), labUdsBuf, sizeof(labUdsBuf), n, 2000);
    if (rc < 0) { Serial.printf("ERR,DTCCLR,%s\n", labUdsErr(rc)); return; }
    if (n >= 1 && labUdsBuf[0] == 0x54) { Serial.println("OK,DTCCLR"); return; }
    Serial.print("ERR,DTCCLR,reply ");
    labPrintHex(labUdsBuf, n);
    Serial.println();
  }
  else if (strcmp(line, "SESS") == 0)
  {
    if (!labArgInt(arg, v) || v < 1 || v > 0x7F) { Serial.println("ERR,SESS needs 1|2|3|4..."); return; }
    const uint8_t req[2] = {0x10, (uint8_t)v};
    labUdsRawCmd(req, sizeof(req), 1500);
  }
  else if (strcmp(line, "TP") == 0)
  {
    const uint8_t req[2] = {0x3E, 0x00};
    labUdsRawCmd(req, sizeof(req), 800);
  }
  else if (strcmp(line, "HTEMP") == 0)
  {
    // V11.00.5: the Haldex temperature the dashboard shows (-128 = none)
    Serial.printf("OK,HTEMP,%d\n", (int)receivedHaldexTempC);
  }
  else if (strcmp(line, "FAULTS") == 0 || strcmp(line, "FAULTSCLR") == 0)
  {
    // V11.00.5: the same fault-code read / clear as the web page (dtcTask, any
    // supported generation). Prints FLT,<code>,<detail> per code then OK / ERR.
    if (dtcState == DTC_BUSY || dtcRequest != 0) { Serial.println("ERR,FAULTS,busy"); return; }
    dtcState = DTC_BUSY;
    dtcRequest = (strcmp(line, "FAULTS") == 0) ? 1 : 2;
    const uint32_t until = millis() + 8000;
    while (dtcState == DTC_BUSY && (int32_t)(until - millis()) > 0) vTaskDelay(pdMS_TO_TICKS(50));
    if (dtcState != DTC_DONE) { Serial.printf("ERR,FAULTS,%s\n", dtcMessage); return; }
    for (uint8_t i = 0; i < dtcCount; i++) Serial.printf("FLT,%s,%s\n", dtcList[i].code, dtcList[i].detail);
    Serial.printf("OK,FAULTS,%u,%s,%s\n", (unsigned)dtcCount, dtcProtocol, dtcMessage);
  }
  else if (strcmp(line, "MON") == 0)
  {
    // MON                 list (and the drop count)
    // MON OFF             stop
    // MON ALL             every frame on both buses, copied (still forwarded)
    // MON <id> [<id>..]   only these IDs (up to 8, hex; > 7FF = 29-bit); they are kept off the other bus
    while (*arg == ' ') arg++;
    if (*arg == '\0')
    {
      Serial.printf("MON,ALL,%u,DROPPED,%lu", labMonAll ? 1 : 0, (unsigned long)labMonDropped);
      for (uint8_t i = 0; i < labMonCount; i++) Serial.printf(",%lX", (unsigned long)labMonIds[i]);
      Serial.println();
      Serial.println("OK,MON");
      return;
    }
    if (labMonQueue == nullptr) { Serial.println("ERR,MON no queue"); return; }
    if (strncasecmp(arg, "OFF", 3) == 0)
    {
      labMonAll = false;
      labMonCount = 0;
      xQueueReset(labMonQueue);
      labMonDropped = 0;
      Serial.println("OK,MON,OFF");
      return;
    }
    if (strncasecmp(arg, "ALL", 3) == 0)
    {
      labMonCount = 0;
      xQueueReset(labMonQueue);
      labMonDropped = 0;
      labMonAll = true;
      Serial.println("OK,MON,ALL");
      return;
    }
    uint32_t ids[LAB_MON_MAX];
    uint8_t n = 0;
    char *p = arg;
    while (*p && n < LAB_MON_MAX)
    {
      while (*p == ' ') p++;
      if (!*p) break;
      char *end = nullptr;
      const uint32_t id = (uint32_t)strtoul(p, &end, 16);
      if (end == p || id == 0 || id > 0x1FFFFFFF) { Serial.println("ERR,MON bad id"); return; }
      ids[n++] = id;
      p = end;
    }
    labMonAll = false;
    labMonCount = 0; // tap sees an empty list while the IDs change
    for (uint8_t i = 0; i < n; i++) labMonIds[i] = ids[i];
    xQueueReset(labMonQueue);
    labMonDropped = 0;
    labMonCount = n;
    Serial.printf("OK,MON,%u\n", (unsigned)n);
  }
  else if (strcmp(line, "TX") == 0 || strcmp(line, "TX0") == 0)
  {
    // TX <id hex> [b0 .. b7]   one frame on Bus 1 (TX0 = Bus 0), now. id > 7FF = 29-bit.
    while (*arg == ' ') arg++;
    char *end = nullptr;
    const uint32_t id = (uint32_t)strtoul(arg, &end, 16);
    if (end == arg || id == 0 || id > 0x1FFFFFFF) { Serial.println("ERR,TX needs <id hex> [bytes]"); return; }
    twai_message_t m{};
    m.identifier = id;
    m.extd = id > 0x7FF;
    uint8_t b[9];
    size_t n = 0;
    while (*end == ' ') end++;
    if (*end)
    {
      n = labParseHexBytes(end, b, sizeof(b));
      if (n == 0 || n > 8) { Serial.println("ERR,TX 0..8 data bytes"); return; }
    }
    m.data_length_code = (uint8_t)n;
    memcpy(m.data, b, n);
    const bool bus0 = (line[2] == '0');
    if (!canTransmit(bus0 ? CAN_BUS_0 : CAN_BUS_1, &m)) { Serial.println("ERR,TX transmit failed"); return; }
    Serial.println("OK,TX");
  }
  else if (strcmp(line, "HELP") == 0)
  {
    Serial.println("OK,HELP,PING GET LOG CEIL FLOOR FIXHUNT QBIT MODE CF"
                   " BPKFLOOR SLEWIST SLEWSOLF TRAEG SCHUB STATUS FORCEIST FORCESOLF"
                   " WSFREEZE WSBASE WSDITHER WSFRONT WSLR UDS BLOCKS BLOCK OVR OVRS OVRCLR DANGER DANGERNM"
                   " GEN SA ANALYZER RXIDS RXCLR DIAGID UDSRAW UDSFD UDSTO DTC DTCCLR SESS TP TXADD TXDEL TXCLR TXS TXMUTE MON TX TX0"
                   " BOARD FDSTAT FDRATE FDTX FDMON HELP");
  }
  else
  {
    Serial.printf("ERR,unknown,%s\n", line);
  }
}

static void serialLabTask(void *arg)
{
  while (1)
  {
    // SavvyCAN serial mode owns the port (binary GVRET) - stay out of its way.
    if (analyzerSerial)
    {
      labLogIntervalMs = 0;
      labLineLen = 0;
      vTaskDelay(200 / portTICK_PERIOD_MS);
      continue;
    }

    while (!analyzerSerial && Serial.available()) // ANALYZER 1: whatever follows belongs to GVRET
    {
      const char c = (char)Serial.read();
      if (c == '\r')
        continue;
      if (c == '\n')
      {
        labLine[labLineLen] = '\0';
        if (labLineLen > 0)
          labHandleLine(labLine);
        labLineLen = 0;
        continue;
      }
      if (labLineLen < sizeof(labLine) - 1)
        labLine[labLineLen++] = c;
      else
        labLineLen = 0; // overlong garbage - resync on the next newline
    }

    if (isStandalone)
      labExtraSend(millis());

    labMonDrain();
    labFdMonDrain();

    if (labLogIntervalMs > 0)
    {
      const uint32_t now = millis();
      if (now - labLastEmitMs >= labLogIntervalMs)
      {
        labLastEmitMs = now;
        labPrintStat("BPK");
      }
    }

    // 1 ms while MON is on: a TP2.0 / ISO-TP host answers flow control and ACKs through this loop.
    vTaskDelay((labMonAll || labMonCount || labFdMonBus >= 0) ? 1 : (10 / portTICK_PERIOD_MS));
  }
}

void setupSerialLab()
{
  // main.cpp only calls Serial.begin() inside a #if on the debug flags, and in
  // a normal build every one of those is 0 - so Serial (native USB CDC) is
  // never actually started. The port still enumerates because the USB
  // Serial/JTAG peripheral is hardware, and ESP-IDF's own log output still
  // gets through on its own path, which makes it look alive: but nothing
  // drains host writes (they time out) and nothing the app prints arrives.
  // Start it here so the harness works in a normal build. Beginning twice is
  // harmless if a debug build already did it, and the short TX timeout stops
  // a detached host from blocking this task on a full buffer.
  Serial.begin(500000);
  Serial.setTxTimeoutMs(10);
  labMonQueue = xQueueCreate(LAB_MON_DEPTH, sizeof(LabMonFrame));
  xTaskCreate(serialLabTask, "serialLab", 4096, NULL, 2, NULL);
  Serial.println("OK,LAB,READY"); // positive sign-of-life after a reset
}
