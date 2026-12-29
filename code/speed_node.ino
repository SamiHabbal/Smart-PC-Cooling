#include <WiFi.h>
#include <esp_now.h>

// ======== SET THESE FOR EACH NODE ========
#define FAN_TYPE 1  // 1 = intake (blows cool air in), 2 = exhaust (pulls hot air out)
#define ZONE 1      // 1-8, nodes that share airflow get the same number
// Our setup: GPU = zone 1 intake, CPU = zone 2 exhaust, MB = zone 2 intake
// =========================================
static_assert(FAN_TYPE == 1 || FAN_TYPE == 2, "FAN_TYPE must be 1 (intake) or 2 (exhaust)");
static_assert(ZONE >= 1 && ZONE <= 8, "ZONE must be 1-8");

#define NETWORK_ID 0x04  // our group number, so we ignore other groups' boards
enum : uint8_t { MSG_TEMP = 1, MSG_CMD = 2, MSG_SLEEP = 3 };

const int TEMP_PIN = 34;
const int FAN_PIN = 25;
const uint32_t PWM_FREQ = 25000;  // 25 kHz
const uint8_t PWM_BITS = 8;       // duty goes 0-255

const uint32_t REPORT_MS = 1000;    // read (and report) once a second
const uint32_t FAILSAFE_MS = 3000;  // no word from the base for 3 s -> fan off

// Message layouts - these have to match multi_base.ino exactly
struct __attribute__((packed)) TempMsg {  // node -> base
  uint8_t net, type;
  uint32_t seq;
  int16_t temp_c100;  // temperature x 100
  uint16_t mv;        // raw sensor voltage
  uint8_t speedPct;   // speed our fan is running at right now
  uint8_t fanType;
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

// We don't know the base's address until it first replies, so until then we broadcast
const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t baseMac[6];
bool haveBase = false;

// Filled in when a message arrives
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
volatile bool gotMsg = false;
uint8_t rxData[sizeof(SleepMsg)];  // big enough for either message
int rxLen;
uint8_t rxFrom[6];

bool asleep = false;
uint8_t speedPct = 0;  // what our fan is set to
uint32_t txSeq = 0, lastCmdMs = 0, lastReadMs = 0;
uint32_t sleepStartMs = 0, sleepLenMs = 0;
float wakeAboveC = 0;
float lastT = 0;
uint16_t lastMv = 0;

// Runs when a message arrives. Just check it's ours and copy it for loop() to deal with.
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len > (int)sizeof(rxData) || data[0] != NETWORK_ID) return;
  portENTER_CRITICAL(&lock);
  memcpy(rxData, data, len);
  rxLen = len;
  memcpy(rxFrom, info->src_addr, 6);
  gotMsg = true;
  portEXIT_CRITICAL(&lock);
}

void addPeer(const uint8_t *mac) {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  esp_now_add_peer(&peer);
}

void radioOn() {
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) ESP.restart();
  esp_now_register_recv_cb(onReceive);
  addPeer(BROADCAST);
  if (haveBase) addPeer(baseMac);  // ESP-NOW forgets its peers when it's shut down
}

void radioOff() {
  esp_now_deinit();
  WiFi.mode(WIFI_OFF);  // this is what actually powers the radio down
}

void setFan(uint8_t pct) {
  speedPct = pct;
  ledcWrite(FAN_PIN, pct * 255 / 100);
}

// TMP36: 500 mV at 0 C, then 10 mV more for every degree. Average 16 reads to cut the noise.
void readSensor() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(TEMP_PIN);
  lastMv = sum / 16;
  lastT = (lastMv - 500.0f) / 10.0f;
}

void sendReport() {
  // only reports we actually send get a number, so sleeping doesn't look like lost messages
  TempMsg m = {NETWORK_ID, MSG_TEMP, ++txSeq, (int16_t)lroundf(lastT * 100),
               lastMv, speedPct, FAN_TYPE, ZONE};
  esp_now_send(haveBase ? baseMac : BROADCAST, (const uint8_t *)&m, sizeof(m));
}

// Deal with whatever the base sent: either a fan speed or a sleep order.
void handleMessage() {
  if (!gotMsg) return;
  uint8_t data[sizeof(rxData)], from[6];
  int len;
  portENTER_CRITICAL(&lock);
  memcpy(data, rxData, rxLen);
  len = rxLen;
  memcpy(from, rxFrom, 6);
  gotMsg = false;
  portEXIT_CRITICAL(&lock);

  if (data[1] == MSG_CMD && len == sizeof(CmdMsg)) {
    if (!haveBase) {  // first reply: remember the base's address and talk to it directly
      memcpy(baseMac, from, 6);
      haveBase = true;
      addPeer(baseMac);
      Serial.println("found the base");
    }
    CmdMsg c;
    memcpy(&c, data, sizeof(c));
    setFan(c.speedPct);
    lastCmdMs = millis();
  } else if (data[1] == MSG_SLEEP && len == sizeof(SleepMsg)) {
    SleepMsg s;
    memcpy(&s, data, sizeof(s));
    setFan(0);
    radioOff();
    asleep = true;
    sleepStartMs = millis();
    sleepLenMs = s.sleepS * 1000UL;
    wakeAboveC = s.wake_c100 / 100.0f;
    Serial.printf("sleeping for %u s (or until above %.1f C)\n", s.sleepS, wakeAboveC);
  }
}

void setup() {
  Serial.begin(115200);
  ledcAttach(FAN_PIN, PWM_FREQ, PWM_BITS);
  setFan(0);
  radioOn();
  Serial.printf("NODE ready: zone %d, %s fan\n", ZONE, FAN_TYPE == 1 ? "intake" : "exhaust");
}

void loop() {
  uint32_t now = millis();

  if (!asleep) {
    handleMessage();
    // lost touch with the base? don't keep running on an old order
    if (!asleep && speedPct != 0 && now - lastCmdMs > FAILSAFE_MS) setFan(0);
  }

  if (now - lastReadMs < REPORT_MS) return;
  lastReadMs = now;
  readSensor();

  if (asleep) {
    bool timeUp = now - sleepStartMs >= sleepLenMs;
    bool tooHot = lastT > wakeAboveC;
    if (!timeUp && !tooHot) return;  // keep sleeping
    radioOn();
    asleep = false;
    lastCmdMs = now;  // so the failsafe doesn't kick in the moment we wake up
    Serial.println(tooHot ? "woke up: too hot" : "woke up: time's up");
  }

  sendReport();
  Serial.printf("%.2f C (%u mV), fan %u%%\n", lastT, lastMv, speedPct);
}
