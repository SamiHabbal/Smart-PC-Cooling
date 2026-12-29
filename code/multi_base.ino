
#include <WiFi.h>
#include <esp_now.h>

#define NETWORK_ID 0x04  // our group number, so we ignore other groups' boards
#define MAX_NODES 3
#define MAX_ZONES 8
enum : uint8_t { MSG_TEMP = 1, MSG_CMD = 2, MSG_SLEEP = 3 };
enum : uint8_t { INTAKE = 1, EXHAUST = 2 };

// Temperatures in C
const float ON_ABOVE_C = 28.0f;   // zone starts cooling above this (also the wake-up temperature)
const float OFF_BELOW_C = 26.0f;  // zone stops cooling below this
const float FULL_AT_C = 32.0f;    // fans at 100 % from here up
const float STAGE_ON_C = 30.0f;   // intake fans join above this
const float STAGE_OFF_C = 29.0f;  // intake fans stop below this
const uint8_t MIN_PCT = 70;       // the fans stall below about 70 %

const uint8_t COLD_READINGS = 5;  // cold reports in a row before a node is put to sleep
const uint16_t SLEEP_S = 60;      // how long a sleeping node keeps its radio off

// Message layouts - these have to match speed_node.ino exactly
struct __attribute__((packed)) TempMsg {  // node -> base
  uint8_t net, type;
  uint32_t seq;
  int16_t temp_c100;  // temperature x 100
  uint16_t mv;        // raw sensor voltage
  uint8_t speedPct;   // speed the node's fan is running at right now
  uint8_t fanType;    // 1 = intake, 2 = exhaust
  uint8_t zone;
};
struct __attribute__((packed)) CmdMsg {  // base -> node: set your fan to this speed
  uint8_t net, type;
  uint32_t seq;
  uint8_t speedPct;
};
struct __attribute__((packed)) SleepMsg {  // base -> node: turn your radio off
  uint8_t net, type;
  uint32_t seq;
  uint16_t sleepS;    // for this many seconds,
  int16_t wake_c100;  // or until you get hotter than this (x 100)
};

// Incoming reports go into a small queue so two nodes talking at once don't overwrite each other
struct RxItem {
  TempMsg msg;
  uint8_t mac[6];
};
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
const int QUEUE_LEN = 8;
RxItem rxQueue[QUEUE_LEN];
volatile int qHead = 0, qTail = 0;

struct Node {
  bool used;
  uint8_t mac[6];
  uint8_t fanType, zone;
  float temp;          // latest reading
  uint8_t speedCmd;    // last speed we told it
  uint8_t coldCount;   // cold reports in a row
  bool asleep;         // radio is off
  uint32_t lastSeq, lost;           // to count missed reports
  uint32_t sleepStartMs, asleepMs;  // total time with the radio off
};
Node nodes[MAX_NODES] = {};

struct Zone {
  bool cooling;   // zone fans are on
  bool intakeOn;  // intake fans have joined
  float temp;     // hottest reading in the zone
};
Zone zones[MAX_ZONES + 1] = {};  // zones are numbered 1-8

uint32_t cmdSeq = 0;

// Runs when a message arrives. Keep it short: just check it's ours and queue it.
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(TempMsg) || data[0] != NETWORK_ID || data[1] != MSG_TEMP) return;
  portENTER_CRITICAL(&lock);
  memcpy(&rxQueue[qHead].msg, data, sizeof(TempMsg));
  memcpy(rxQueue[qHead].mac, info->src_addr, 6);
  qHead = (qHead + 1) % QUEUE_LEN;
  portEXIT_CRITICAL(&lock);
}

// Look the node up by its MAC address. The first time we hear from a node, add it.
int findNode(const uint8_t *mac) {
  for (int i = 0; i < MAX_NODES; i++)
    if (nodes[i].used && memcmp(nodes[i].mac, mac, 6) == 0) return i;
  for (int i = 0; i < MAX_NODES; i++)
    if (!nodes[i].used) {
      nodes[i].used = true;
      memcpy(nodes[i].mac, mac, 6);
      esp_now_peer_info_t peer = {};
      memcpy(peer.peer_addr, mac, 6);
      esp_now_add_peer(&peer);
      Serial.printf("### new node %d\n", i + 1);
      return i;
    }
  return -1;  // no room
}

void sendCommand(int i) {
  CmdMsg c = {NETWORK_ID, MSG_CMD, ++cmdSeq, nodes[i].speedCmd};
  esp_now_send(nodes[i].mac, (const uint8_t *)&c, sizeof(c));
}

void sendSleep(int i) {
  SleepMsg c = {NETWORK_ID, MSG_SLEEP, ++cmdSeq, SLEEP_S, (int16_t)(ON_ABOVE_C * 100)};
  esp_now_send(nodes[i].mac, (const uint8_t *)&c, sizeof(c));
}

// Work out a zone's temperature (hottest node) and whether its fans should be on.
void updateZone(uint8_t z) {
  Zone &zn = zones[z];
  zn.temp = -100;
  for (int i = 0; i < MAX_NODES; i++)
    if (nodes[i].used && nodes[i].zone == z && nodes[i].temp > zn.temp) zn.temp = nodes[i].temp;

  // The gaps between the on and off temperatures stop the fans flicking on and off
  if (zn.temp > ON_ABOVE_C) zn.cooling = true;
  if (zn.temp < OFF_BELOW_C) zn.cooling = false;
  if (zn.temp > STAGE_ON_C) zn.intakeOn = true;
  if (zn.temp < STAGE_OFF_C || !zn.cooling) zn.intakeOn = false;
}

// Is there an exhaust fan in this zone that's awake and can take orders?
bool exhaustAwake(uint8_t z) {
  for (int i = 0; i < MAX_NODES; i++)
    if (nodes[i].used && nodes[i].zone == z && nodes[i].fanType == EXHAUST && !nodes[i].asleep)
      return true;
  return false;
}

// Fan speed for one node, based on its zone.
uint8_t fanSpeed(const Node &n) {
  const Zone &zn = zones[n.zone];
  if (!zn.cooling) return 0;
  // intake waits for the second stage, unless there's no exhaust fan to do the job
  if (n.fanType == INTAKE && !zn.intakeOn && exhaustAwake(n.zone)) return 0;
  float pct = MIN_PCT + (zn.temp - ON_ABOVE_C) * (100 - MIN_PCT) / (FULL_AT_C - ON_ABOVE_C);
  return constrain(lroundf(pct), MIN_PCT, 100);
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // lower power = smaller current spikes, fewer brownouts
  if (esp_now_init() != ESP_OK) ESP.restart();
  esp_now_register_recv_cb(onReceive);
  Serial.println("BASE ready");
}

void loop() {
  while (qTail != qHead) {
    // take the next report off the queue
    RxItem it;
    portENTER_CRITICAL(&lock);
    it = rxQueue[qTail];
    qTail = (qTail + 1) % QUEUE_LEN;
    portEXIT_CRITICAL(&lock);

    int i = findNode(it.mac);
    if (i < 0) continue;
    Node &n = nodes[i];
    const TempMsg &m = it.msg;

    if (n.lastSeq && m.seq > n.lastSeq + 1) n.lost += m.seq - n.lastSeq - 1;  // gap = missed
    n.lastSeq = m.seq;

    if (n.asleep) {  // hearing from it means its radio is back on
      n.asleep = false;
      n.asleepMs += millis() - n.sleepStartMs;
    }

    n.zone = m.zone;
    n.fanType = m.fanType;
    n.temp = m.temp_c100 / 100.0f;
    updateZone(n.zone);
    n.speedCmd = fanSpeed(n);

    // count cold reports; once there are enough, send the node to sleep instead
    if (n.temp < OFF_BELOW_C && !zones[n.zone].cooling) {
      if (n.coldCount < COLD_READINGS) n.coldCount++;
    } else {
      n.coldCount = 0;
    }
    if (n.coldCount >= COLD_READINGS) {
      sendSleep(i);
      n.asleep = true;
      n.sleepStartMs = millis();
    } else {
      sendCommand(i);
    }

    Serial.printf("node %d (zone %u %s) %.2f C | zone %.2f C | ", i + 1, n.zone,
                  n.fanType == INTAKE ? "intake" : "exhaust", n.temp, zones[n.zone].temp);
    if (n.asleep) Serial.print("SLEEP");
    else Serial.printf("fan %u%%", n.speedCmd);
    Serial.printf(" | lost %lu | radio off %lu s\n", (unsigned long)n.lost,
                  (unsigned long)(n.asleepMs / 1000));
  }
}
