// ESP32 GeoFence Monitor

#include "FS.h"
#include "time.h"
#include <Arduino.h>
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>
#include <LittleFS.h>
#include <NimBLEDevice.h>
#include <NimBLEServer.h>
#include <OneWire.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>
#include <driver/gpio.h>
#include "lora_pins.h"
#include "lora_radio.h" // KEYPAD_ENABLED / LORA_ENABLED from lora_pins.h

#ifndef FW_VERSION
#define FW_VERSION "V1.1.dev"
#endif
const String VERSION = FW_VERSION;

hw_timer_t *timer = NULL;
//hw_timer_t *batLowAlertTmr = NULL;
volatile bool timeoutFlag = false;
time_t EPOCH_START_OF_TIME = 1700000000; // 2023-11-10 00:00:00
Preferences prefs;

// wifi
WiFiClient wifiClient;
PubSubClient mqttServer(wifiClient);
String ssid = "";
String password = "";
String mqttUser = "";
String mqttPassword = "";
char serverIP[16];
volatile bool pendingMqttServerUpdate = false; // wifi task: mqttServer.setServer(serverIP)
bool requestFreshMqttBrokerIp = false; // ask Base over BLE for WiFi/MQTT creds (PAIRING)
const int port = 8080;

#define WHEEL_DEBOUNCE_DELAY 10
#define BUTTON_DEBOUNCE_DELAY 100
#define DEBOUNCE_DELAY_HELD 3000
#define DISTANCE_RESET_HOLD_MS 3000
#define MS_DELAY 10

#define CASE_PAIR 10
#define CASE_START_WHEEL 20
#define CASE_OPEN_SESSION 30
#define CASE_CLOSE_SESSION 40
#define CASE_CALIBRATE 50
#define CASE_TAG_PRESENTED 60
#define CASE_LIVE_WHEEL_DATA 70
#define CASE_FACTORY_RESET 80
#define CASE_BATTERY_LOW 200
#define CASE_BATTERY_ALARM 201 // brief "Battery Low" then return
#define CASE_DISPLAY_RETURN_HOME 4
#define CASE_HOME 2

#define SUB_CASE_UKNOWN_TAG 0
#define SUB_CASE_WRONG_USER_ACCESS 2
#define SUB_CASE_NONE 255

constexpr const char *IOT_TYPE_VEHICLE = "Vehicle";
constexpr const char *IOT_TYPE_MOBILE_MACHINE = "Mobile Machine";
constexpr const char *IOT_TYPE_STATIONARY_MACHINE = "Stationary Machine";
constexpr const char *IOT_TYPE_WHEEL = "Distance Wheel";

// BLE manufacturer payload (scan response) for app Scan discovery.
// Layout after 16-bit company ID: 'G','F', unpaired(0/1), typeCode
#define BLE_MFG_COMPANY_LO 0xFF
#define BLE_MFG_COMPANY_HI 0xFF
#define BLE_IOT_TYPE_UNKNOWN 0
#define BLE_IOT_TYPE_WHEEL 1
#define BLE_IOT_TYPE_VEHICLE 2
#define BLE_IOT_TYPE_MOBILE_MACHINE 3
#define BLE_IOT_TYPE_STATIONARY_MACHINE 4

// Flash Settings
constexpr const char *FLASH_SET_TICKS_PER_M = "ticksPerM";
constexpr const char *FLASH_SET_IOT_NAME = "iotName";
constexpr const char *FLASH_SET_IOT_TYPE = "iotType";
constexpr const char *FLASH_SET_USER_DOC_ID = "userDocId";
constexpr const char *FLASH_SET_MONITOR_DOC_ID = "monDocId";
constexpr const char *FLASH_WIFI_SSID = "ssid";
constexpr const char *FLASH_WIFI_PASSWORD = "pw";
constexpr const char *FLASH_WIFI_IP = "ip";
constexpr const char *FLASH_MQTT_USER = "mqttUser";
constexpr const char *FLASH_MQTT_PASSWORD = "mqttPw";

char settingsIotType[32] = {0};
char settingsIotName[32] = {0};
char settingsUserDocId[48] = {0};
char settingsMonDocId[48] = {0};

static uint8_t bleIotTypeCode() {
  const char *t = settingsIotType[0] ? settingsIotType : IOT_TYPE_WHEEL;
  if (strcmp(t, IOT_TYPE_WHEEL) == 0) return BLE_IOT_TYPE_WHEEL;
  if (strcmp(t, IOT_TYPE_VEHICLE) == 0) return BLE_IOT_TYPE_VEHICLE;
  if (strcmp(t, IOT_TYPE_MOBILE_MACHINE) == 0) return BLE_IOT_TYPE_MOBILE_MACHINE;
  if (strcmp(t, IOT_TYPE_STATIONARY_MACHINE) == 0)
    return BLE_IOT_TYPE_STATIONARY_MACHINE;
  return BLE_IOT_TYPE_UNKNOWN;
}

// Saved at pair-start; restored if pair is cancelled / times out
static char pairBackupUserDocId[48] = {0};
static char pairBackupMonDocId[48] = {0};
static bool pairHadPriorLink = false;
float settingsTicksPerMeter = 20.0f;

int wifiCasePtr = 0;
int mainCasePtr = 0;
int subCasePtr = 0;
unsigned long wifiConnectStartedMs = 0;
bool isBluetoothConnected = false;
bool isWifiConnected = false;
bool isMqttServiceConnected = false;
bool isRPiConnectingBusy = false;
bool isRPiConnected = false;
bool gotWifiCredentials = false;
bool gotPing = false;
bool gotSync = false;
volatile int wheelTicksCount = 0;
volatile int wheelTicksForward = 0;  // completed forward sequences
volatile int wheelTicksReverse = 0;  // completed reverse sequences (also -- count)
volatile bool pendingWheelLcdActivity = false;

// Commands
const String CMD_SHARED_WIFI_CREDENTIALS =
    "wificred:"; // Format: wificred:ssid>password>ip>mqttUser>mqttPassword
const String CMD_BT_PAIRING = "PAIRING";
const String CMD_BT_IDLE = "IDLE";
const String CMD_BT_WIFI_OK = "WIFI_OK";
const String CMD_BT_SHOESH = "SHOESH"; // Base reject: stop MQTT to this broker
// Direct Android operator push over BLE (no WiFi / base). Subscribe to NOTIFY.
// 1) Request MTU 512
// 2) ops:begin><operatorsVer>><totalJsonBytes>
//    → notify OPS_ACK>BEGIN><totalJsonBytes>
// 3) ops:data><utf8 chunk>   (sequential; chunk size ≤ MTU−3−9)
//    → notify OPS_ACK>RX><bytesReceivedSoFar>
// 4) ops:end
//    → notify OPS_ACK>END then OPS_OK><userCount> (or OPS_ERR>…)
// Small lists: ops:json>{"operatorsVer":"1","operatorsList":[...]}  (or raw [...])
const String CMD_BT_OPS_BEGIN = "ops:begin>";
const String CMD_BT_OPS_DATA = "ops:data>";
const String CMD_BT_OPS_END = "ops:end";
const String CMD_BT_OPS_JSON = "ops:json>";
const String CMD_BT_OPS_ACK_BEGIN = "OPS_ACK>BEGIN>";
const String CMD_BT_OPS_ACK_RX = "OPS_ACK>RX>";
const String CMD_BT_OPS_ACK_END = "OPS_ACK>END";
const String CMD_BT_OPS_OK = "OPS_OK>";
const String CMD_BT_OPS_ERR = "OPS_ERR>";
const char *BT_OPS_TEMP_FILE = "/ops_bt.tmp";
// Android tag enroll over BLE (no WiFi / base):
//   write tag:req  → notify TAG_ACK>LISTEN
//   present Dallas tag → notify TAG_DATA><16 hex chars>
//   write tag:cancel → notify TAG_ACK>CANCEL
const String CMD_BT_TAG_REQ = "tag:req";
const String CMD_BT_TAG_CANCEL = "tag:cancel";
const String CMD_BT_TAG_ACK_LISTEN = "TAG_ACK>LISTEN";
const String CMD_BT_TAG_ACK_CANCEL = "TAG_ACK>CANCEL";
const String CMD_BT_TAG_DATA = "TAG_DATA>";
// Android wheel calibrate / ticksPerM push over BLE (no WiFi / base):
//   write cal:req              → CAL_OK><ticks>           or CAL_ERR>no_ticks
//   write cal:req><meters>     → CAL_OK><ticks>><tpm>     (applies ticks/m)
//   write set:tpm><float>      → SET_OK><tpm>             or SET_ERR>bad_tpm
const String CMD_BT_CAL_REQ = "cal:req";
const String CMD_BT_CAL_OK = "CAL_OK>";
const String CMD_BT_CAL_ERR = "CAL_ERR>";
const String CMD_BT_SET_TPM = "set:tpm>";
const String CMD_BT_SET_OK = "SET_OK>";
const String CMD_BT_SET_ERR = "SET_ERR>";
// App Scan pair complete (no MQTT required):
//   write pair:ok><monDocId>><userDocId>><iotType>
//   → notify PAIR_OK
const String CMD_BT_PAIR_OK_CMD = "pair:ok>";
const String CMD_BT_PAIR_OK_ACK = "PAIR_OK";
const String CMD_BT_PAIR_ERR = "PAIR_ERR>";
volatile bool btTagListenActive = false;
unsigned long btTagListenDeadlineMs = 0;
#define BT_TAG_LISTEN_TIMEOUT_MS 60000UL
bool mqttBlockedByBase = false;        // set by SHOESH; cleared on pair / new creds
// MQTT is WiFi-task only — other tasks set these flags
volatile bool pendingMqttDisconnect = false;
volatile bool pendingMqttReportTag = false;
volatile bool pendingMqttReportLive = false;
volatile bool pendingMqttDisconnectMonitor = false;
volatile bool pendingMqttSendSync = false; // pair done / deferred #SYNC from UI task

// Button Debounce
volatile bool debPairFallEdge = false;
volatile bool debPairPressed = false;
volatile bool debPairHeld = false;
volatile int debPairLastTime = 0;
bool btnPairPressed = false;

// Wheel 1 sensor Debounce
// UH81046
volatile bool debWheel1FallEdge = false;
volatile bool debWheel1RiseEdge = false;
volatile bool debWheel1High = false;
volatile bool debWheel1Low = false;
volatile int debWheel1LastTime = 0;
volatile bool wheelSensor1Low = false;

// Wheel 2 sensor Debounce
volatile bool debWheel2FallEdge = false;
volatile bool debWheel2RiseEdge = false;
volatile bool debWheel2High = false;
volatile bool debWheel2Low = false;
volatile int debWheel2LastTime = 0;
volatile bool wheelSensor2Low = false;

// Wheel pulse FSM — polled (same sequence that was counting before quad rewrite)
static volatile bool wheelFsmReset = false;
static int wheelCasePtr = 0;
#define LCD_TICK_REFRESH_EVERY 2 // rewrite LCD every N ticks (I2C is slow)

static void resetWheelPulseState();
constexpr size_t JSON_MAX_CMD = 32; // MAX Len
const String MQTT_CMD_DISCOVER = "#DISCOVER";
const String MQTT_CMD_FOUND_MONITOR = "#FOUND_MONITOR";
const String MQTT_CMD_CONNECT_MONITOR = "#CONNECT_MONITOR";
const String MQTT_CMD_DISCONNECT_MONITOR = "#DISCONNECT_MONITOR";
const String MQTT_CMD_UNPAIR_MONITOR = "#UNPAIR_MONITOR";
const String MQTT_CMD_CALIBRATE = "#CALIBRATE";
const String MQTT_CMD_SYNC_SETTINGS = "#SYNC_SETTINGS";
const String MQTT_CMD_DEVICE_ID = "#DEVICE_ID";
const String MQTT_CMD_ACK = "#ACK";
const String MQTT_CMD_PING = "#PING";
const String MQTT_CMD_FIND = "#FIND";
const String MQTT_CMD_TAG_DATA = "#TAG_DATA";
const String MQTT_CMD_LIVE_MONITOR_DATA = "#MONITOR_DATA";
const String MQTT_CMD_IOT_DATA = "#IOT_DATA";
const String MQTT_CMD_SETTINGS = "#REQ_SETTINGS";
const String MQTT_CMD_SYNC = "#SYNC";
const String MQTT_CMD_OPERATORS = "#OPERATORS";
const String MQTT_CMD_REQ_OPERATORS = "#REQ_OPERATORS"; // Base asks for local tags
const String MQTT_CMD_NEW_DATA_AVAILABLE = "#NEW_DATA_AVAILABLE";


// MQTT Topics
constexpr size_t JSON_MAX_TOPIC = 32; // MAX Len
const String MQTT_TOPIC_FROM_IOT = "mqtt/from/iot";
const String MQTT_TOPIC_TO_IOT = "mqtt/to/iot";
String MQTT_TOPIC_TO_IOT_PRIVATE = "";
const String MQTT_TOPIC_CRED = "mqtt/credentials";

// MQTT Device ID
constexpr size_t JSON_MAX_DEVICE_ID = 32;

// MQTT JSON
const String MQTT_JSON_FROM_DEVICE_ID = "from";
const String MQTT_JSON_TO_DEVICE_ID = "to";
const String MQTT_JSON_TOPIC = "topic";
const String MQTT_JSON_PAYLOAD = "payload";
const String MQTT_JSON_CMD = "cmd";
const String MQTT_JSON_WHEEL_DISTANCE = "wheel_distance";
const String MQTT_JSON_MEASUREMENTS = "measurements";
const String MQTT_JSON_DATA = "data";
const String MQTT_JSON_TAG_DATA = "tag_data";

const String JSON_SET_OPERATOR = "operator";
const String JSON_SET_SUPERVISOR = "supervisor";
const String JSON_SET_TICKS_PER_M = "ticksPerM";
const String JSON_MEASURE_DISTANCE = "distance";
const String JSON_MEASURE_LINES = "lines";
const String JSON_MEASURE_TICKS = "ticks";
const String JSON_MEASURE_SESSION = "session";
const String JSON_TIMESTAMP = "timestamp";
const String JSON_USER_DOC_ID = "userDocId";
const String JSON_MON_DOC_ID = "monDocId";
const String JSON_MON_DEVICE_ID = "monitorId";
const String JSON_IOT_WRITE_ID = "iotWriteId";
const String JSON_IOT_TYPE = "iotType";
const String JSON_IOT_NAME = "iotName";
const String JSON_OPERATORS_VERSION = "operatorsVer";
const String JSON_OPERATORS_LIST = "operatorsList";
const String JSON_OPERATOR_NAME = "name";
const String JSON_OPERATOR_SURNAME = "surname";
const String JSON_OPERATOR_TAG_ID = "tagId";
const String JSON_OPERATOR_ACCESS_LEVEL = "accessLevel";
const String JSON_DOC_ID = "docId";
const String JSON_OPERATOR_DOC_ID = "operatorDocId";
const String JSON_SUPERVISOR_DOC_ID = "supervisorDocId";

const char * ACCESS_LEVEL_SUPERVISOR = "supervisor";
const char * ACCESS_LEVEL_OPERATOR = "operator";

const char *FLASH_READINGS_KEY = "readings";
const char *FLASH_READINGS_DATA = "data";
const char *FLASH_SETTINGS = "settings";
const char *FLASH_WIFI_CRED = "wifi";

#define MQTT_PAYLOAD_MAX 512
#define MQTT_RX_BUFFER_SIZE 12288
#define MQTT_TX_OPERATORS_MAX 12288
#define MAX_OPERATORS_JSON_SIZE 12288
using MqttJsonDoc =
    StaticJsonDocument<JSON_OBJECT_SIZE(5) +        // root
                       JSON_OBJECT_SIZE(2) +        // payload
                       JSON_ARRAY_SIZE(10) +        // measurements[]
                       (JSON_OBJECT_SIZE(4) * 10) + // Readings structs
                       JSON_MAX_DEVICE_ID + JSON_MAX_CMD + JSON_MAX_TOPIC +
                       80 // JSON key strings
                       >;

// IO
#define BATTERY_VIN 36        // Battery Analog Voltage
#define CHARGE_CURRENT_IN 39  // Battery Charge Current
#define CHARGER_DETECT 32          // Battery Charger ON
#define TAG_READER 13         // Tag Reader
//#define LED_TAG 33            // Tag Reader LED
#define BUZZER 26             // Buzzer
#define SENSOR_WHEEL_1 34     // Wheel distance sensor1
#define SENSOR_WHEEL_2 35     // Wheel distance sensor2
#define LED_BLUETOOTH 27      // Blue
#define LED_WIFI_CONNECTED 14 // Red
#define LED_MQTT_CONNECTED 12 // Green
#define LED_CHARGE_BUSY 33    // Red
#define LED_CHARGE_FULL 25    // Green


#define SDA_PIN 21
#define SCL_PIN 22

#define KEY_COL1 2
#define KEY_COL2 0
#define KEY_COL3 4
#define KEY_COL4 16
#define KEY_ROW1 17
#define KEY_ROW2 5
#define KEY_ROW3 18
#define KEY_ROW4 19

#define ADC_BATTERY 36

// IOT Readings
#define MAX_MEASURE 100
struct IotData_Wheel {
  char operatorDocId[21];  
  char supervisorDocId[21];  
  char operatorName[17];   // 16 chars + \0
  char supervisorName[17];
  char userDocId[29]; // 28 + \0 
  char monDocId[29]; 
  char gpsCoord[21];  
  float distance;
  int lines;
  int ticks;
  char timestamp[15]; // 14 chars + \0
  char iotWriteId[33]; // 32 chars + \0
};

IotData_Wheel iotDataWheel [MAX_MEASURE];
IotData_Wheel currentIotDataWheel;
int iotDataCount = 0;
int8_t iotDataIndex = 0;
int session = 0;
bool isSessionOpen = false;
volatile bool isCalibrating = false;
bool hasNewCalibrateValue = false;
bool calibrationCompleteUiPending = false;
bool syncSettingsUiPending = false;


// User Tags
struct User {
  uint8_t tag[8];
  char docId[21];
  char name[30];
  char accessLevel[30];
};

#define MAX_USERS 100
OneWire dsTag(TAG_READER);
byte tagCode[8];
byte lastTagCode[8];
bool tagPresented = false;
bool tagCRCError = false;
User users[MAX_USERS];
uint16_t userCount = 0;
bool maxUsersReached = false;
static bool notPairedWarnBeeped = false;
static bool noTagsWarnBeeped = false;

static bool hasOperatorTags() { return userCount > 0; }
// Paired once base assigned a monitor doc id (saved in settings flash)
static bool isUnitPaired() { return settingsMonDocId[0] != '\0'; }

// Unpair may arrive over MQTT (in range) or later over BLE SHOESH
// (base unpaired us while we were out of WiFi).
volatile bool pendingApplyUnpair = false;
volatile bool pendingApplyPairOk = false;
volatile bool pendingLcdReinit = false;
volatile bool pendingPairOkLcd = false;
volatile bool pendingUnpairLcd = false;
static char pendingPairMonDocId[48] = {0};
static char pendingPairUserDocId[48] = {0};
static char pendingPairIotType[32] = {0};
static void requestUnpairFromBase(const char *reason);
static void applyPendingUnpair();
static void applyPendingPairOk();

// LCD
LiquidCrystal_I2C lcd_i2c(0x27, 16,
                          2); // I2C address 0x27, 16 column and 2 rows
char lcdLine1[17] = {0};
char lcdLine2[17] = {0};
bool lcdShowMeasureCnt = false;
bool lcdHasContent = false;

// Keypad
const int ROWS = 4;
const int COLS = 4;

int rowPins[ROWS] = {KEY_ROW1, KEY_ROW2, KEY_ROW3, KEY_ROW4};
int colPins[COLS] = {KEY_COL1, KEY_COL2, KEY_COL3, KEY_COL4};

// Connector front: R1,R2,R3,R3,C4,C3,C2,C1
// Pinout:          26,25,33,15,16,04,00,02

const char *keys[ROWS][COLS] = {{"1", "2", "3", "Enter"},
                                {"4", "5", "6", "Back"},
                                {"7", "8", "9", "Open"},
                                {"0", "Start", "Stop", "Close"}};

#define KEY_0 "0"
#define KEY_1 "1"
#define KEY_2 "2"
#define KEY_3 "3"
#define KEY_4 "4"
#define KEY_5 "5"
#define KEY_6 "6"
#define KEY_7 "7"
#define KEY_8 "8"
#define KEY_9 "9"
#define KEY_START "Start"
#define KEY_STOP "Stop"
#define KEY_ENTER "Enter"
#define KEY_BACK "Back"
#define KEY_OPEN "Open"
#define KEY_CLOSE "Close"
#define KEY_PAIR "Stop"

char key[10];
String prevKey = "";
int pairModePressCount = 0;
int calibrateModePressCount = 0;
int factoryResetPressCount = 0;
unsigned long pairModeLastPressMs = 0;
unsigned long calibrateModeLastPressMs = 0;
unsigned long factoryResetLastPressMs = 0;
#define PAIR_MODE_PRESS_COUNT 5
#define CALIBRATE_MODE_PRESS_COUNT 5
#define FACTORY_RESET_PRESS_COUNT 5
#define SECRET_PRESS_WINDOW_MS 5000
#define FACTORY_RESET_PIN "1852"
char factoryResetPin[5] = "";
uint8_t factoryResetPinIndex = 0;

// Task handle
TaskHandle_t GeneralTaskHandle = NULL;
TaskHandle_t ConnectWiFiTaskHandle = NULL;
TaskHandle_t IotTaskHandle = NULL;
TaskHandle_t LoRaTaskHandle = NULL;
// ESP32 Arduino: stack sizes are bytes. Leave headroom — HWM "free" should stay
// well above ~512 or the next String/JSON/I2C spike can overflow.
#define STACK_GENERAL_TASK 5120  // keypad + OneWire + String (was 3000 — tight)
#define STACK_WIFI_TASK    12288 // MQTT RX + StaticJsonDoc + mqttTX[512]
#define STACK_IOT_TASK     4096  // lean wheel FSM only
#define STACK_LORA_TASK    4096
#define STACK_HWM_WARN_BYTES 512

static void reportTaskStacks(const char *when) {
  auto hwm = [](TaskHandle_t h) -> UBaseType_t {
    return h ? uxTaskGetStackHighWaterMark(h) : 0;
  };
  const UBaseType_t gen = hwm(GeneralTaskHandle);
  const UBaseType_t wifi = hwm(ConnectWiFiTaskHandle);
  const UBaseType_t iot = hwm(IotTaskHandle);
  const UBaseType_t loopHwm = uxTaskGetStackHighWaterMark(NULL); // caller task
  Serial.printf(
      "Stack HWM free (%s): General=%u/%u WiFi=%u/%u Iot=%u/%u this=%u\n",
      when, (unsigned)gen, STACK_GENERAL_TASK, (unsigned)wifi, STACK_WIFI_TASK,
      (unsigned)iot, STACK_IOT_TASK, (unsigned)loopHwm);
  if (gen && gen < STACK_HWM_WARN_BYTES) {
    Serial.println("WARN: GeneralTask stack nearly exhausted");
  }
  if (wifi && wifi < STACK_HWM_WARN_BYTES) {
    Serial.println("WARN: ConnectWiFiTask stack nearly exhausted");
  }
  if (iot && iot < STACK_HWM_WARN_BYTES) {
    Serial.println("WARN: IotTask stack nearly exhausted");
  }
}

// Bluetooth
#define PAIR_TIMEOUT 60   // seconds (BT creds + WiFi + MQTT + discover)
#define DISPLAY_TIMEOUT 2 // seconds
#define LCD_IDLE_BACKLIGHT_MS (5UL * 60UL * 1000UL) // dim after 5 min idle
#define SERVICE_UUID "f3a1c2d0-6b4e-4e9a-9f3e-8d2f1c9b7a1e"
#define CHAR_UUID "c7b2e3f4-1a5d-4c3b-8e2f-9a6b1d8c2f3a"
const String NAME_PREFIX = "iOT_"; // Bluetooth Prefix
NimBLECharacteristic *pChar = nullptr;
NimBLEServer *pServer = nullptr;
NimBLEService *pService = nullptr;

int runningTime = 0; // seconds
bool time_1sec_Flag = false;
unsigned long pingDeadlineMs = 0;
String connectedDeviceId;
String myDeviceId;
String fromDeviceId;
String toDeviceId;
bool newIotDataPushed = false;
bool isPushingIotData = false;
bool isPushingIotDataTimeout = false;
volatile bool pendingIotDataPush = false; // set on MQTT reconnect; run after operators sync
unsigned long iotDataPushAfterMs = 0;
double wheelDistance = 0;
double oldDistance = 0;
int oldWheelTicksCount = 0;
int lastLiveMqttTicks = 0;
double lastLiveMqttDistance = 0;
char nrOfLanesToCut[3];
uint8_t laneIndex = 0;

bool startKeyPressed = false;
bool stopKeyPressed = false;
bool enterKeyPressed = false;
bool backKeyPressed = false;
bool openKeyPressed = false;
bool closeKeyPressed = false;
bool newNumKeyPressed = false;
unsigned long lastKeyHeldMs = 0;
volatile bool pendingDistanceReset = false;
bool startPairing = false;
bool manualPairMode = false;
// PAIR_TIMEOUT only for STOP×5 manual pair — not UNPAIR / auto Pairing…
bool pairTimeoutArmed = false;
bool startFactoryReset = false;
bool btConnected = false;
// bool isWifiConnected = false;
volatile bool isPairing = false;
bool clearWifiCredsOnPairFail = false; // wipe WiFi only on first-pair cancel/timeout
bool btWifiOkNotified = false;
unsigned long lastPairingNotifyMs = 0;
unsigned long pairBtCredsWaitStartMs = 0; // case 10: when we started waiting for BT wificred
#define PAIRING_NOTIFY_RETRY_MS 2000UL
// If base does not re-push wificred (already correct), proceed with flash creds
#define PAIR_BT_CREDS_FALLBACK_MS 8000UL
#define PAIR_BT_CREDS_FALLBACK_FAST_MS 3000UL // already on correct WiFi
bool androidConnected = false;
bool calibrationMode = false;
bool androidPaired = false;
bool newSettingsRecieved = false;
bool dataACK = false;
volatile bool isRunningLive = false;
bool iotTypeError = false;
bool getFirstBatReading = true;
bool newBatReadingAvailable = false;
int buzzerOnNrOfBeeps = 0;
int buzzerOnTime = 0;
int buzzerOffTime = 0;
volatile bool locateActive = false;
volatile int locateLedFlashesLeft = 0;
volatile bool btLedFlashUntilTag = false; // blue LED blinks until tag / cancel / disconnect
bool showMqttWarning = true;
volatile bool pendingOperatorsUpdate = false;
volatile bool pendingBtOpsOkNotify = false; // notify OPS_OK after apply (BLE push)
volatile bool pendingBtOpsFinalize = false; // BLE assembled JSON — apply on GeneralTask
bool newOperatorsRecieved = false;
// BLE operator push: assemble in RAM (never parse/FS inside NimBLE onWrite)
bool btOpsActive = false;
size_t btOpsExpected = 0;
size_t btOpsReceived = 0;
char btOpsVer[48] = "";
static char btOpsRam[MAX_OPERATORS_JSON_SIZE + 1];
bool wakeBacklight = false;
volatile unsigned long lcdActivityMs = 0;
volatile bool lcdBacklightIsOn = true;
volatile bool pendingLcdBacklightOn = false;

// Battery
int batteryLowAlarmRepeatCount = 0;
int batteryLevel = 0; // Percentage
bool batteryLow = false;
bool batteryPowerSaveActive = false;
volatile bool pendingBatteryLcdSleep = false; // loop(): re-init LCD, backlight off
volatile bool pendingBatteryLcdWake = false;  // loop(): re-init LCD, home screen
volatile bool pendingBatteryAlarm = false;    // loop(): brief alert, then resume
bool batteryAlarmLatched = false;             // LCD alert once until % recovers
int mainCasePtrBeforeBatteryAlarm = CASE_HOME;
char lcdLine1BeforeAlarm[17] = {0};
char lcdLine2BeforeAlarm[17] = {0};
bool lcdShowMeasureCntBeforeAlarm = false;
unsigned long batteryAlarmDeadlineMs = 0;
unsigned long batteryAlarmNextBeepMs = 0;    
int batteryAdcDisplay = 0; // Raw VIN when unplugged; synthetic ADC when charging
static bool chargerPluggedPrev = false;
static bool batteryPercentHoldAfterCharge = false;
static int batteryPercentHoldValue = 0;
static bool batteryChargeFull = false;
static int chargeFullLowCurrentSamples = 0;
static int batteryPctUnpluggedSnapshot = 0; // last V% on each unplugged sample
static bool batteryPctUnpluggedSnapshotValid = false; // true after ≥1 unplugged sample since boot
static int chargeSessionBasePct = 0;        // V% when charger was plugged in
static int chargeSessionStartIchgAdc = 0; // Ichg ADC at start of that session
static bool chargeSessionIchgCaptured = false;
static bool chargeSessionBaseFromUnplugSnapshot = false;
static long vinAdcFilteredScaled = 0; // EMA of VIN ADC << BATTERY_VIN_FILTER_SHIFT
static bool vinAdcFilterSeeded = false;
static unsigned long batteryUnplugMs = 0;
static bool batteryVinRecoverAllowed = true; // boot-only: cleared once charged since boot
volatile int chargeCalVinAdc = 0;
volatile int chargeCalIchgAdc = 0;
volatile bool pendingChargeCalLcdRefresh = false;

const bool BATTERY_UNPLUGGED_ONLY_DECREASE = true; // Dont allow Battery % to decrease when unplugged from charger
#define BAT_MAX_COUNT 3550 // 5370 = 4Vbat
#define BAT_MIN_COUNT 2400 // 2679 = 3Vbat
#define BAT_LOW_ALARM 15 // percent — soft alert (beep + LCD), keep working
#define BAT_LOW_ALARM_INTERVAL_MS 30000UL  // Battery low Alert Interval
#define BAT_LOW_ALARM_REPEAT 10  // Battery low Alert Repeat Alert
#define CHARGER_DETECT_PLUGGED LOW
#define CHARGE_CURRENT_ADC_BULK 1100    // ADC at bulk CC — calibrate to your hardware
#define CHARGE_FULL_CURRENT_ADC_MAX 190 // ~0 mA Ichg — high end of SOC map (→ 100%)
#define CHARGE_DISPLAY_100_ADC_MAX 260  // LCD shows 100% when Ichg ≤ this while charging
#define CHARGE_FULL_LOW_CURRENT_SAMPLES 40 // full LED only after V%==100 for this long (~10 s)
#define CHARGE_ICHG_COLLAPSE_ADC 250 // Ichg drop per sample this big = charger cut, not taper
#define CHARGE_PCT_STEP_MS 10000UL   // V% may rise at most 1% per this while charging
#define BATTERY_VIN_MATCH_PCT 5         // then hand off display % to VIN
#define BATTERY_VIN_SAMPLE_COUNT 32     // per poll; VIN window is only ~250 counts wide
#define BATTERY_VIN_FILTER_SHIFT 5      // EMA weight 1/32 per 250 ms poll ≈ 8 s smoothing
#define BATTERY_VIN_RECOVER_PCT 8       // allow % to rise if filtered VIN recovers this much
#define BATTERY_UNPLUG_SETTLE_MS 5000UL // ignore VIN right after unplug (load-step dip)
#define ADC_SAMPLE_COUNT 8
#define BATTERY_CHARGER_POLL_MS 250UL
#define BATTERY_CHARGE_CALIB_POLL_MS 500UL


// Debug
const bool PRINT_ERRORS = true;
const bool PRINT_GENERAL_DEBUG = true;
const bool PRINT_FLASH_DEBUG = true;
const bool PRINT_CREDENTIALS_DEBUG = true;
const bool PRINT_WIFI_DEBUG = true;
const bool PRINT_BT_DEBUG = true;
const bool PRINT_DEBOUNCE_DEBUG = false; // true floods Serial and misses wheel edges
const bool SIMULATE_WHEEL_DISTANCE = false; // debug: fake ticks while measuring

const bool SHOW_ADC_COUNT = false; // debug: fake ticks while measuring
const bool SHOW_CHARGER_CALIBRATION = false; // true: LCD line2 VIN/Ichg ADC + V% (set here, reflash)

bool simulateWheelDistance = false;       // runtime — armed each measure start
bool skipResetPin = false; // true = debug only; production must ask for PIN


// LittleFS Filenames
const String OPERATOR_VER_FILE = "/operators_version.bin";
const String OPERATORS_FILE = "/operators.bin";
const String OPERATORS_JSON_FILE = "/operators.json";
const String IOTDATA_FILE = "/iotdata.bin";
const String SESSION_NR_FILE = "/session_nr.bin";  // only used when time is not set

// Declare functions
void DebouncePairBtn();
void SendHttpMsg(String msg);
void buttonISR();
void wheelSensor1ISR();
void wheelSensor2ISR();
void DebounceWheelSensor1();
void DebounceWheelSensor2();
void bt_StopServer();
void bt_StartServer();
void bt_StartAdvertising(bool forceRestart = false);
void bt_StopAdvertising();
void bt_NotifyStatus(const String &status);
void btOpsReset(bool removeTemp);
void btOpsAbort(const char *reason);
bool btOpsAppendRam(const uint8_t *data, size_t len);
void btOpsQueueFinalize();
void processBtOpsFinalize();
void btOpsHandleWrite(const String &rxData);
void applyBatteryPowerSave();
void clearBatteryPowerSave();
void lcdReinit();
bool mqttTX(const JsonDocument &msg, const String &topic);
bool mqttTXLarge(const JsonDocument &msg, const String &topic, size_t maxBytes);
void mqttRx(char *topic, byte *payload, unsigned int length);
void PrintDebug(String, bool);
void lcdWrite(const char *line1, const char *line2);
void lcdWrite(const char *line1, const char *line2, bool showMeasureCnt);
void lcdRefresh();
static void noteLcdActivity();
bool getKeypad(char *out, size_t outSize);
void keypadInit();
void saveDistancesToNVM(int value);
void saveWifiCredToFlash(String ssid, String password, String ip, String mqttUser, String mqttPassword);
void deleteWifiCredFromFlash();
void deleteSettingsFromFlash();
void deleteOperatorsData();
void factoryReset();
void mqttSendPing();
bool mqttConnect();
void readWifiCredFromFlash();
bool mqttBrokerOnLocalSubnet();
String readOperatorVerFile();
void saveOperatorVerToFile(const char *ver);
void loadOperatorsFromJsonArray(JsonArray operatorsArray);
void saveOperatorsToFile();
void saveOperators(const char *operators);
void queueOperatorsUpdate(JsonArray operatorsArray);
void processPendingOperatorsUpdate();
void saveOperators(const char *operators);
void readOperatorsFromFile();
void removeDistancesFromNVM();
void loadDistancesFromNVM(std::vector<int> &nums);
bool readReadingsFromFlash(const char *key, IotData_Wheel &out);
void mqttReportMyID();
void mqttReportTag();
bool mqttReportLiveIotData();
void mqttSendDisconnectMonitor();
void requestLiveDisconnect(const char *reason);
void mqttPushIotData(int);
void uuid4_hex(char out[33]);
void getAllReadings(std::vector<IotData_Wheel> &data);
bool wifiCredentialsExist();
String tagToString(byte *addr);
void mqttSendSync();
void mqttSendOperatorsReport();
void mqttServiceLoop();
void mqttProcessDeferred(); // WiFi task only — disconnect / queued publishes
static float ticksPerMeterForDistance();
static void applyTicksPerMeterFromJson(JsonObject json);
static void syncWheelDistanceFromTicks();
String GetMacAddress();
String readSessionNrFromFile() ;
void writeSessionNrToFile(const char *session);
void deleteIotDataFile();
void deleteSessionNrFile();
void resetIotData();
void readIotDataFile();
void saveSettingsToFlash();
void readSettingsFromFlash();

//------------------------------------------------------------------------------------------------
// Code
//------------------------------------------------------------------------------------------------

static void chargerPlugBeepOnce() {
  buzzerOnNrOfBeeps = 1;
  buzzerOnTime = 200;
  buzzerOffTime = 0;
}

static int readAdcAverage(uint8_t pin, int samples = ADC_SAMPLE_COUNT) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(200);
  }
  return (int)(sum / samples);
}

static bool isChargerPlugged() {
  return digitalRead(CHARGER_DETECT) == CHARGER_DETECT_PLUGGED;
}

static void suppressBatteryLowBuzzerWhileCharging() {
  if (!isChargerPlugged()) {
    return;
  }
  pendingBatteryAlarm = false;
  batteryAlarmNextBeepMs = 0;
}

static int batteryPercentFromChargeCurrentAdc(int iAdc) {
  if (iAdc <= CHARGE_FULL_CURRENT_ADC_MAX) {
    return 100;
  }
  if (iAdc >= CHARGE_CURRENT_ADC_BULK) {
    return 0;
  }
  return map(iAdc, CHARGE_CURRENT_ADC_BULK, CHARGE_FULL_CURRENT_ADC_MAX, 0, 100);
}

static int batteryPercentFromVinAdc(int vinAdc) {
  int pct = map(vinAdc, BAT_MIN_COUNT, BAT_MAX_COUNT, 0, 100);
  if (pct > 100) {
    pct = 100;
  }
  if (pct < 0) {
    pct = 0;
  }
  return pct;
}

// While charging: grow from chargeSessionBasePct as Ichg drops toward CHARGE_DISPLAY_100_ADC_MAX.
static int batteryPercentWhileCharging(int iAdc) {
  if (iAdc <= CHARGE_DISPLAY_100_ADC_MAX) {
    return 100;
  }
  if (!chargeSessionIchgCaptured) {
    return chargeSessionBasePct;
  }

  const int basePct = chargeSessionBasePct;
  if (basePct >= 100) {
    return 100;
  }

  const int remainPct = 100 - basePct;
  const int ichgSpan = chargeSessionStartIchgAdc - CHARGE_DISPLAY_100_ADC_MAX;
  if (ichgSpan <= 0) {
    return 100;
  }

  const int ichgDrop = chargeSessionStartIchgAdc - iAdc;
  if (ichgDrop <= 0) {
    // CC phase: Ichg not falling yet — stay at pre-plug %
    return basePct;
  }

  int gained = (ichgDrop * remainPct) / ichgSpan;
  if (gained > remainPct) {
    gained = remainPct;
  }
  int pct = basePct + gained;
  if (pct > 100) {
    pct = 100;
  }
  return pct;
}

static void rememberUnpluggedBatteryPercent() {
  batteryPctUnpluggedSnapshot = batteryLevel;
  batteryPctUnpluggedSnapshotValid = true;
}

static void beginChargeSession() {
  chargeSessionStartIchgAdc = 0;
  chargeSessionIchgCaptured = false;
  chargeSessionBaseFromUnplugSnapshot = batteryPctUnpluggedSnapshotValid;

  if (chargeSessionBaseFromUnplugSnapshot) {
    chargeSessionBasePct = batteryPctUnpluggedSnapshot;
    if (chargeSessionBasePct < 0) {
      chargeSessionBasePct = 0;
    }
    if (chargeSessionBasePct > 100) {
      chargeSessionBasePct = 100;
    }
    PrintDebug(String("Charge session base V%=") + chargeSessionBasePct +
                   " (last unplugged sample)",
               PRINT_GENERAL_DEBUG);
  } else {
    // Power-up on charger: base V% comes from first Ichg reading (see captureChargeSessionIchgIfNeeded)
    chargeSessionBasePct = 0;
    PrintDebug("Charge session — no unplugged V% since boot; will seed base from Ichg",
               PRINT_GENERAL_DEBUG);
  }
}

static void captureChargeSessionIchgIfNeeded(int iAdc) {
  if (!chargeSessionIchgCaptured) {
    chargeSessionStartIchgAdc = iAdc;
    chargeSessionIchgCaptured = true;

    if (!chargeSessionBaseFromUnplugSnapshot) {
      chargeSessionBasePct = batteryPercentFromChargeCurrentAdc(iAdc);
      if (chargeSessionBasePct > 100) {
        chargeSessionBasePct = 100;
      }
      if (chargeSessionBasePct < 0) {
        chargeSessionBasePct = 0;
      }
      PrintDebug(String("Cold boot on charger — base V%=") + chargeSessionBasePct +
                     " from Ichg_ADC=" + iAdc +
                     " (run unplugged once for accurate start)",
                 PRINT_GENERAL_DEBUG);
    }

    const int remainPct = 100 - chargeSessionBasePct;
    const int ichgSpan = chargeSessionStartIchgAdc - CHARGE_DISPLAY_100_ADC_MAX;
    if (remainPct > 0 && ichgSpan > 0) {
      PrintDebug(String("Charge Ichg start=") + chargeSessionStartIchgAdc +
                     " span to full ADC=" + ichgSpan + " (~" +
                     (ichgSpan / remainPct) + " ADC per 1%)",
                 PRINT_GENERAL_DEBUG);
    }
  }
}

// Cal UI: VIN % unplugged; Ichg % while charging (VIN reads charger voltage, not SOC)
static int batteryPercentForCalUi() {
  if (isChargerPlugged()) {
    return batteryPercentWhileCharging((int)chargeCalIchgAdc);
  }
  return batteryPercentFromVinAdc((int)chargeCalVinAdc);
}

static void applyBatteryLevelFromDisplayAdc() {
  int pct = map(batteryAdcDisplay, BAT_MIN_COUNT, BAT_MAX_COUNT, 0, 100);
  if (pct > 100) {
    pct = 100;
  }
  if (pct < 0) {
    pct = 0;
  }
  batteryLevel = pct;
  batteryLow = (batteryAdcDisplay < BAT_MIN_COUNT);
}

static void syncBatteryAdcDisplayFromLevel() {
  batteryAdcDisplay =
      map(batteryLevel, 0, 100, BAT_MIN_COUNT, BAT_MAX_COUNT);
}

// Green FULL LED only while LCD V% is 100% (no separate Ichg/taper threshold).
static void updateBatteryChargeFullState(int displayPct) {
  if (displayPct < 100) {
    batteryChargeFull = false;
    chargeFullLowCurrentSamples = 0;
    return;
  }
  chargeFullLowCurrentSamples++;
  if (chargeFullLowCurrentSamples < CHARGE_FULL_LOW_CURRENT_SAMPLES) {
    return;
  }
  if (!batteryChargeFull) {
    PrintDebug("Battery charge full (LCD V%==100)", PRINT_GENERAL_DEBUG);
    newBatReadingAvailable = true;
  }
  batteryChargeFull = true;
}

static void sampleBatteryAndCharger() {
  const bool plugged = isChargerPlugged();
  if (plugged) {
    suppressBatteryLowBuzzerWhileCharging();
  }

  // Calibration: always live V% from VIN (no Ichg SOC, hold, or monotonic rules)
  if (SHOW_CHARGER_CALIBRATION) {
    if (!plugged) {
      chargerPluggedPrev = false;
      chargeSessionIchgCaptured = false;
      batteryPercentHoldAfterCharge = false;
      batteryChargeFull = false;
      chargeFullLowCurrentSamples = 0;
    } else if (!chargerPluggedPrev) {
      chargerPluggedPrev = true;
      batteryChargeFull = false;
      chargeFullLowCurrentSamples = 0;
      beginChargeSession();
      chargerPlugBeepOnce();
    }
    const int vinAdc = readAdcAverage(BATTERY_VIN);
    const int ichgAdc = readAdcAverage(CHARGE_CURRENT_IN, 4);
    chargeCalVinAdc = vinAdc;
    chargeCalIchgAdc = ichgAdc;
    batteryAdcDisplay = vinAdc;
    if (plugged) {
      captureChargeSessionIchgIfNeeded(ichgAdc);
      batteryLevel = batteryPercentWhileCharging(ichgAdc);
      syncBatteryAdcDisplayFromLevel();
      batteryLow = false;
      updateBatteryChargeFullState(batteryLevel);
    } else {
      batteryLevel = batteryPercentFromVinAdc(vinAdc);
      batteryLow = (vinAdc < BAT_MIN_COUNT);
      rememberUnpluggedBatteryPercent();
    }
    pendingChargeCalLcdRefresh = true;
    return;
  }

  if (!plugged) {
    if (chargerPluggedPrev) {
      batteryPercentHoldValue = batteryLevel;
      batteryPercentHoldAfterCharge = true;
      batteryUnplugMs = millis();
      batteryVinRecoverAllowed = false;
      PrintDebug(String("Unplug — hold V% ") + batteryPercentHoldValue +
                     " until VIN agrees",
                 PRINT_GENERAL_DEBUG);
    }
    chargerPluggedPrev = false;
    chargeSessionIchgCaptured = false;
    batteryChargeFull = false;
    chargeFullLowCurrentSamples = 0;

    if (batteryPercentHoldAfterCharge &&
        (millis() - batteryUnplugMs) < BATTERY_UNPLUG_SETTLE_MS) {
      batteryLevel = batteryPercentHoldValue;
      syncBatteryAdcDisplayFromLevel();
      batteryLow = false;
      rememberUnpluggedBatteryPercent();
      return;
    }

    const int vinAdcRaw = readAdcAverage(BATTERY_VIN, BATTERY_VIN_SAMPLE_COUNT);
    if (!vinAdcFilterSeeded) {
      vinAdcFilteredScaled = (long)vinAdcRaw << BATTERY_VIN_FILTER_SHIFT;
      vinAdcFilterSeeded = true;
    } else {
      vinAdcFilteredScaled +=
          vinAdcRaw - (vinAdcFilteredScaled >> BATTERY_VIN_FILTER_SHIFT);
    }
    const int vinAdc = (int)(vinAdcFilteredScaled >> BATTERY_VIN_FILTER_SHIFT);
    const int pctVin = batteryPercentFromVinAdc(vinAdc);

    if (batteryPercentHoldAfterCharge) {
      if (abs(pctVin - batteryPercentHoldValue) <= BATTERY_VIN_MATCH_PCT) {
        batteryPercentHoldAfterCharge = false;
        batteryLevel = batteryPercentHoldValue;
        if (pctVin < batteryLevel) {
          batteryLevel = pctVin;
        }
        syncBatteryAdcDisplayFromLevel();
        batteryLow = (vinAdc < BAT_MIN_COUNT);
        PrintDebug(String("VIN V% matches — now using VIN (") + batteryLevel +
                       "%)",
                   PRINT_GENERAL_DEBUG);
      } else {
        batteryLevel = batteryPercentHoldValue;
        syncBatteryAdcDisplayFromLevel();
        batteryLow = (vinAdc < BAT_MIN_COUNT);
      }
    } else {
      if (!BATTERY_UNPLUGGED_ONLY_DECREASE || batteryLevel <= 0) {
        batteryLevel = pctVin;
      } else if (pctVin < batteryLevel ||
                 (batteryVinRecoverAllowed &&
                  pctVin >= batteryLevel + BATTERY_VIN_RECOVER_PCT)) {
        // Rise only on a clear recovery (e.g. first boot sample under WiFi/BLE load)
        batteryLevel = pctVin;
      }
      batteryAdcDisplay = vinAdc;
      batteryLow = (vinAdc < BAT_MIN_COUNT);
    }
    rememberUnpluggedBatteryPercent();
    return;
  }

  batteryPercentHoldAfterCharge = false;
  vinAdcFilterSeeded = false;

  if (!chargerPluggedPrev) {
    chargerPluggedPrev = true;
    batteryChargeFull = false;
    chargeFullLowCurrentSamples = 0;
    beginChargeSession();
    chargerPlugBeepOnce();
    PrintDebug("Charger on — SOC from unplug V% + Ichg taper", PRINT_GENERAL_DEBUG);
  }

  static int prevIchgAdc = -1;
  static bool chargerCutFrozen = false;
  static unsigned long lastPctStepMs = 0;

  const int iAdc = readAdcAverage(CHARGE_CURRENT_IN, 4);
  if (!chargeSessionIchgCaptured) {
    captureChargeSessionIchgIfNeeded(iAdc);
    prevIchgAdc = -1;
    chargerCutFrozen = false;
    lastPctStepMs = millis();
    batteryLevel = chargeSessionBasePct;
  }

  // Charger switched off while detect pin still reads plugged: Ichg collapses
  // in one sample — freeze V% instead of reading that as "full"
  if (prevIchgAdc >= 0 && (prevIchgAdc - iAdc) >= CHARGE_ICHG_COLLAPSE_ADC) {
    if (!chargerCutFrozen) {
      PrintDebug(String("Ichg collapse ") + prevIchgAdc + "->" + iAdc +
                     " — charger cut, holding V%",
                 PRINT_GENERAL_DEBUG);
    }
    chargerCutFrozen = true;
  } else if (chargerCutFrozen && iAdc > CHARGE_DISPLAY_100_ADC_MAX) {
    chargerCutFrozen = false;
  }
  prevIchgAdc = iAdc;
  batteryLow = false;
  if (chargerCutFrozen) {
    return;
  }

  int target = batteryPercentWhileCharging(iAdc);
  int pct = batteryLevel;
  const unsigned long now = millis();
  if (target > pct && (now - lastPctStepMs) >= CHARGE_PCT_STEP_MS) {
    pct++;
    lastPctStepMs = now;
  }
  batteryLevel = pct;
  syncBatteryAdcDisplayFromLevel();
  updateBatteryChargeFullState(batteryLevel);
}

static void printChargeCalibrationDebug() {
  if (!SHOW_CHARGER_CALIBRATION) {
    return;
  }
  static unsigned long lastPrintMs = 0;
  const unsigned long now = millis();
  if (lastPrintMs != 0 && (now - lastPrintMs) < 10000UL) {
    return;
  }
  lastPrintMs = now;
  const int pctUi = batteryPercentForCalUi();
  PrintDebug(String("charge cal VIN_ADC=") + chargeCalVinAdc + " Ichg_ADC=" +
                 chargeCalIchgAdc + " V%=" + pctUi +
                 (isChargerPlugged() ? " charger=on" : ""),
             SHOW_CHARGER_CALIBRATION);
}

// Time and Date
void setTime() {
  struct tm timeinfo;
  time_t now;
  const char *ntpServer = "pool.ntp.org";
  const long gmtOffset_sec = 0; // adjust for your timezone
  const int daylightOffset_sec = 0;

  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
  setenv("TZ", "SAST-2", 1); // South Africa Standard Time
  tzset();

  // Short wait — never block WiFi/MQTT boot for NTP (LAN-only bases have no NTP)
  if (getLocalTime(&timeinfo, 200)) {
    time(&now);
    localtime_r(&now, &timeinfo);

    PrintDebug(String("Time synced: "), PRINT_GENERAL_DEBUG);
    Serial.println(&timeinfo, "%Y-%m-%d %H:%M:%S");
  } else {
    PrintDebug("Time FAILED synced", PRINT_GENERAL_DEBUG);
  }
}
String getTimeDateString() {
  time_t now;
  struct tm timeinfo;

  time(&now);
  localtime_r(&now, &timeinfo);

  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);

  return String(buffer);
}
time_t getTimeStamp() {
  time_t now;
  time(&now);
  
  PrintDebug("Timestamp: " + String(now), PRINT_GENERAL_DEBUG);
  if(now < 1700000000){
    now = EPOCH_START_OF_TIME; // 2023-11-10 00:00:00
  }
  return now;
}

// Timer
void IRAM_ATTR onTimerOneSec() {
  if (runningTime == 0) {
    timeoutFlag = true;
    if(simulateWheelDistance) {
      wheelTicksCount+=11;
      wheelDistance = (double)wheelTicksCount / ticksPerMeterForDistance();
      wheelDistance = roundf(wheelDistance * 100.0f) / 100.0f;
    }
    else{
      timerAlarmDisable(timer);
    }
  } 
  else {
    runningTime--;
  }
}
void startTimout(int seconds) {
  runningTime = seconds;
  timeoutFlag = false;
  // Do not reset pair/calibrate/factory press counts here — other UI
  // timeouts share this timer and were wiping mid-sequence presses.
  timerAlarmEnable(timer);
}

// Interrupts — edge flags only; counting is debounced in IotTask
void IRAM_ATTR wheelSensor1ISR() { debWheel1FallEdge = true; }
void IRAM_ATTR wheelSensor2ISR() { debWheel2FallEdge = true; }

// Tasks
void GeneralTask(void *parameter) {
  int delay = 0;
  int step = 0;
  bool startup = true;
  int cntAdvertising = 0;
  int tagReadDelay = 0;
  int tagLedDelay = 0;
  int batReadDelay = 0;
  int batChargerPollDelay = 0;

  bool ledTagState = LOW;
  bool ledState = LOW;
  bool ledWifiState = LOW;
  bool ledMqttState = LOW;
  bool ledAdvertisingState = LOW;
  bool showStack = true;

  for (;;) {
    // LED sequence during startup
    if (startup) {
      if (delay++ >= 300) {
        delay = 0;

        switch (step) {
        case 0:
        case 4:
        case 8:
          digitalWrite(LED_BLUETOOTH, HIGH);
          digitalWrite(LED_WIFI_CONNECTED, LOW);
          digitalWrite(LED_MQTT_CONNECTED, LOW);
          break;

        case 1:
        case 5:
        case 9:
          digitalWrite(LED_BLUETOOTH, HIGH);
          digitalWrite(LED_WIFI_CONNECTED, HIGH);
          digitalWrite(LED_MQTT_CONNECTED, LOW);
          break;

        case 2:
        case 6:
        case 10:
          digitalWrite(LED_BLUETOOTH, HIGH);
          digitalWrite(LED_WIFI_CONNECTED, HIGH);
          digitalWrite(LED_MQTT_CONNECTED, HIGH);
          break;

        case 3:
        case 7:
        case 11:
          digitalWrite(LED_BLUETOOTH, LOW);
          digitalWrite(LED_WIFI_CONNECTED, LOW);
          digitalWrite(LED_MQTT_CONNECTED, LOW);
          break;
        }

        step++;

        if (step > 11) {
          startup = false;
        }
      }
    }
    // Find: flash all 3 LEDs together (10×) while buzzer beeps 4×
    else if (locateActive && !batteryPowerSaveActive) {
      static int locateDelay = 0;
      static bool locateOn = false;
      static int flashesLeft = 0;

      int pending = locateLedFlashesLeft;
      if (pending > 0) {
        flashesLeft = pending;
        locateLedFlashesLeft = 0;
        locateOn = false;
        locateDelay = 0;
      }

      if (locateDelay++ >= 150) {
        locateDelay = 0;
        locateOn = !locateOn;
        int level = locateOn ? HIGH : LOW;
        digitalWrite(LED_BLUETOOTH, level);
        digitalWrite(LED_WIFI_CONNECTED, level);
        digitalWrite(LED_MQTT_CONNECTED, level);
        if (!locateOn && flashesLeft > 0) {
          flashesLeft--;
          if (flashesLeft <= 0) {
            locateActive = false;
          }
        }
      }
    }
    // Battery Low
    else if (batteryLow || batteryPowerSaveActive) {
      static bool ledBatState = false;
      if (delay++ >= 250) {
        delay = 0;
        ledBatState = !ledBatState;
      }
      digitalWrite(LED_BLUETOOTH, LOW);
      digitalWrite(LED_WIFI_CONNECTED, ledBatState ? HIGH : LOW);
      digitalWrite(LED_MQTT_CONNECTED, LOW);
    } 
    // Normal Running
    else {
      // Blue - Bluetooth (flash until tag presented / cancel / disconnect)
      if ((btLedFlashUntilTag || btTagListenActive) && !batteryPowerSaveActive) {
        static int btFlashDelay = 0;
        static bool btFlashOn = false;
        if (btFlashDelay++ >= 80) {
          btFlashDelay = 0;
          btFlashOn = !btFlashOn;
          digitalWrite(LED_BLUETOOTH, btFlashOn ? HIGH : LOW);
        }
      } else if (isBluetoothConnected) {
        digitalWrite(LED_BLUETOOTH, HIGH); // Blue
      } else {
        digitalWrite(LED_BLUETOOTH, LOW);
      }

      // Red - Wifi
      if (isWifiConnected)
        digitalWrite(LED_WIFI_CONNECTED, HIGH); // Red
      else
        digitalWrite(LED_WIFI_CONNECTED, LOW);

      // Green — blink while pairing; solid when MQTT/base ping is up
      static bool wasPairing = false;
      if (isPairing) {
        if (!wasPairing) {
          wasPairing = true;
          delay = 0;
          ledMqttState = true;
        }
        if (delay++ >= 200) {
          delay = 0;
          ledMqttState = !ledMqttState;
        }
        digitalWrite(LED_MQTT_CONNECTED, ledMqttState ? HIGH : LOW);
      } else {
        wasPairing = false;
        if (isMqttServiceConnected)
          digitalWrite(LED_MQTT_CONNECTED, HIGH);
        else
          digitalWrite(LED_MQTT_CONNECTED, LOW);
      }
    }

    // Charge LEDs — busy flashes while charging; full solid when topped up
    {
      static int chargeLedDelay = 0;
      static bool chargeBusyLedOn = false;
      const bool plugged = isChargerPlugged();
      if (!plugged) {
        digitalWrite(LED_CHARGE_BUSY, LOW);
        digitalWrite(LED_CHARGE_FULL, LOW);
        chargeLedDelay = 0;
        chargeBusyLedOn = false;
      } else if (batteryChargeFull) {
        digitalWrite(LED_CHARGE_BUSY, LOW);
        digitalWrite(LED_CHARGE_FULL, HIGH);
        chargeLedDelay = 0;
        chargeBusyLedOn = false;
      } else {
        digitalWrite(LED_CHARGE_FULL, LOW);
        if (chargeLedDelay++ >= 125) {
          chargeLedDelay = 0;
          chargeBusyLedOn = !chargeBusyLedOn;
        }
        digitalWrite(LED_CHARGE_BUSY, chargeBusyLedOn ? HIGH : LOW);
      }
    }

#if KEYPAD_ENABLED
    // Keypad
    if (getKeypad(key, sizeof(key))) {

      if (showStack) {
        showStack = false;
        reportTaskStacks("GeneralTask first key");
      }

      PrintDebug(String("Key Pressed: ") + key, PRINT_GENERAL_DEBUG);

      noteLcdActivity();

      // Wake Backlight (Battery Low)
      if(batteryLow){
        wakeBacklight = true;
      }

      // Live monitor: any reported key disconnects (STOP hold-zero is handled
      // inside getKeypad at the 3s mark and does not return a key)
      if (isRunningLive) {
        requestLiveDisconnect("key");
        continue;
      }

      // Control
      if (strcmp(key, KEY_ENTER) == 0)
        enterKeyPressed = true;
      else if (strcmp(key, KEY_BACK) == 0) {
        backKeyPressed = true;

        // Factory reset: BACK x 5 on home or while Pairing… (within 5s)
        // Pair UI lives in case 10→11; use isPairing so BACK×5 works there.
        if ((mainCasePtr == CASE_HOME || mainCasePtr == 3 || isPairing) &&
            !isSessionOpen && !isRunningLive) {
          unsigned long now = millis();
          if (factoryResetPressCount > 0 &&
              (now - factoryResetLastPressMs) > SECRET_PRESS_WINDOW_MS) {
            factoryResetPressCount = 0;
          }
          factoryResetLastPressMs = now;
          factoryResetPressCount++;

          if (factoryResetPressCount >= FACTORY_RESET_PRESS_COUNT) {
            factoryResetPressCount = 0;
            PrintDebug("Factory Reset MODE", PRINT_GENERAL_DEBUG);
            startFactoryReset = true;
            backKeyPressed = false;
          } else if (isPairing) {
            // Pair mode: BACK counts toward factory reset; do not cancel pair
            backKeyPressed = false;
          }
        }
      }
      else if (strcmp(key, KEY_OPEN) == 0)
        openKeyPressed = true;
      else if (strcmp(key, KEY_CLOSE) == 0)
        closeKeyPressed = true;

      // Start / Calibration Mode (START x 5 within 5s between presses)
      else if (strcmp(key, KEY_START) == 0) {
        startKeyPressed = true;

        if (!isSessionOpen && !isRunningLive) {
          unsigned long now = millis();
          if (calibrateModePressCount > 0 &&
              (now - calibrateModeLastPressMs) > SECRET_PRESS_WINDOW_MS) {
            calibrateModePressCount = 0;
          }
          calibrateModeLastPressMs = now;
          calibrateModePressCount++;

          if (calibrateModePressCount >= CALIBRATE_MODE_PRESS_COUNT) {
            calibrateModePressCount = 0;
            PrintDebug("Calibration MODE", PRINT_GENERAL_DEBUG);
            calibrationMode = true;
            startKeyPressed = false;
          }
        }
      }

      // Stop / Pair (STOP x 5 on home only, within 5s between presses)
      else if (strcmp(key, KEY_STOP) == 0) {
        stopKeyPressed = true;

        if (!isPairing && !isRunningLive &&
            (mainCasePtr == CASE_HOME || mainCasePtr == 3)) {
          unsigned long now = millis();
          if (pairModePressCount > 0 &&
              (now - pairModeLastPressMs) > SECRET_PRESS_WINDOW_MS) {
            pairModePressCount = 0;
          }
          pairModeLastPressMs = now;
          pairModePressCount++;

          if (pairModePressCount >= PAIR_MODE_PRESS_COUNT) {
            pairModePressCount = 0;
            PrintDebug("Pairing MODE", PRINT_GENERAL_DEBUG);
            startPairing = true;
            manualPairMode = true;
            pairTimeoutArmed = true; // STOP×5 only — enable PAIR_TIMEOUT
            stopKeyPressed = false;
          }
        }
      }
      // Number key
      else
        newNumKeyPressed = true;
    }
#endif // KEYPAD_ENABLED

    // Tag Reader
    if (tagReadDelay++ >= 250) {
      tagReadDelay = 0;

      if (!dsTag.search(tagCode)) {
        dsTag.reset_search();
      } else {

        // CRC check
        if (OneWire::crc8(tagCode, 7) != tagCode[7]) {
          tagCRCError = true;
          PrintDebug("CRC ERROR", PRINT_GENERAL_DEBUG);
          continue;
        }

        // Verify
        if (!tagPresented || memcmp(lastTagCode, tagCode, 8) != 0) {
          tagPresented = true;
          buzzerOnNrOfBeeps = 2;
          buzzerOnTime = 100;
          buzzerOffTime = 100;
          memcpy(lastTagCode, tagCode, 8);

          String tag = tagToString(tagCode);
          PrintDebug("Tag Code: " + tag, PRINT_GENERAL_DEBUG);

          // BLE enroll: notify Android immediately (bypass home lockouts /
          // not-paired / session gates that would clear tagPresented).
          if (btTagListenActive && pServer != nullptr &&
              pServer->getConnectedCount() > 0) {
            bt_NotifyStatus(CMD_BT_TAG_DATA + tag);
            btTagListenActive = false;
            btTagListenDeadlineMs = 0;
            btLedFlashUntilTag = false;
            PrintDebug(String("BT TAG_DATA (immediate) ") + tag, PRINT_BT_DEBUG);
          }
        }
      }
    }

    // Apply operators queued from MQTT or BLE (works with WiFi off)
    if (pendingOperatorsUpdate) {
      processPendingOperatorsUpdate();
    }
    // BLE push assembled in RAM — parse/save here (not in NimBLE callback)
    if (pendingBtOpsFinalize) {
      processBtOpsFinalize();
    }
    if (pendingBtOpsOkNotify) {
      pendingBtOpsOkNotify = false;
      bt_NotifyStatus(CMD_BT_OPS_OK + String(userCount));
    }

    applyPendingUnpair();
    applyPendingPairOk();
    if (btTagListenActive && btTagListenDeadlineMs != 0 &&
        (long)(millis() - btTagListenDeadlineMs) >= 0) {
      btTagListenActive = false;
      btTagListenDeadlineMs = 0;
      btLedFlashUntilTag = false;
      bt_NotifyStatus(String("TAG_ACK>TIMEOUT"));
      PrintDebug("BT tag listen timeout", PRINT_BT_DEBUG);
    }

    // Buzzer
    if (buzzerOnNrOfBeeps > 0) {
      digitalWrite(BUZZER, HIGH);
      vTaskDelay(buzzerOnTime / portTICK_PERIOD_MS);
      digitalWrite(BUZZER, LOW);
      vTaskDelay(buzzerOffTime / portTICK_PERIOD_MS);
      buzzerOnNrOfBeeps--;
    }

    // Tag LED Blink
    // if (!batteryLow && !batteryPowerSaveActive) {
    //   if (tagLedDelay == 0) {
    //     if (ledTagState) {
    //       // Off time
    //       tagLedDelay = 2000;
    //       ledTagState = LOW;
    //       digitalWrite(LED_TAG, LOW);
    //     } else {
    //       // On time
    //       tagLedDelay = 50;
    //       ledTagState = HIGH;
    //       digitalWrite(LED_TAG, HIGH);
    //     }
    //   } else {
    //     tagLedDelay--;
    //   }
    // } else if (ledTagState) {
    //   ledTagState = LOW;
    //   digitalWrite(LED_TAG, LOW);
    // }
   
    const unsigned long batPollMs = SHOW_CHARGER_CALIBRATION
                                      ? BATTERY_CHARGE_CALIB_POLL_MS
                                      : BATTERY_CHARGER_POLL_MS;
    if (batChargerPollDelay++ >= (int)batPollMs) {
      batChargerPollDelay = 0;
      sampleBatteryAndCharger(); // updates batteryAdcDisplay + batteryLevel when charging
    }
    printChargeCalibrationDebug();

    // Battery % / low-power from display ADC (charger-aware)
    if (batReadDelay++ >= 30000 || getFirstBatReading) {
      if (getFirstBatReading) {
        sampleBatteryAndCharger();
      }
      getFirstBatReading = false;
      batReadDelay = 0;

      if (batteryLow && !batteryPowerSaveActive) {
        applyBatteryPowerSave();
      } else if (!batteryLow && batteryPowerSaveActive) {
        clearBatteryPowerSave();
      }

      // Soft alarm: % below threshold — LCD + beep (not while charger plugged in)
      if (!batteryLow && !batteryPowerSaveActive && !isChargerPlugged()) {
        if (batteryLevel < BAT_LOW_ALARM) {
          if (!batteryAlarmLatched) {
            batteryAlarmLatched = true;
            batteryLowAlarmRepeatCount = 0;
            pendingBatteryAlarm = true;
            batteryAlarmNextBeepMs = millis() + BAT_LOW_ALARM_INTERVAL_MS;
          }
        } else {
          batteryAlarmLatched = false; // re-arm when charged above threshold
          batteryLowAlarmRepeatCount = 0;
          batteryAlarmNextBeepMs = 0;
        }
      } else if (isChargerPlugged()) {
        suppressBatteryLowBuzzerWhileCharging();
      }

      newBatReadingAvailable = true;
    }

    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}
void wifiConnectTask(void *parameter) {
  int retry = 0;
  bool printed = false;
  bool showMsgOnce = true;

  for (;;) {
    if (!printed) {
      PrintDebug("WIFI Task Running", PRINT_WIFI_DEBUG);
      printed = true;
    }

    // All MQTT client I/O stays on this task
    mqttProcessDeferred();

    if (pendingMqttServerUpdate) {
      pendingMqttServerUpdate = false;
      mqttServer.setServer(serverIP, 1883);
      PrintDebug(String("MQTT server set to ") + serverIP + ":1883",
                 PRINT_WIFI_DEBUG);
    }

    if (batteryLow && wifiCasePtr != 16) {
      wifiCasePtr = 16;
    }

    switch (wifiCasePtr) {
      // Start Bluetooth and Wifi
    case 0: {
      PrintDebug("Starting Bluetooth Connection", PRINT_WIFI_DEBUG);

      isBluetoothConnected = false;
      isWifiConnected = false;
      isMqttServiceConnected = false;
      gotWifiCredentials = false;
      showMsgOnce = true;

      readWifiCredFromFlash();

      bt_StartServer();
      // Advertise only while unpaired so Base/app can find us for pairing.
      // Once paired, stay quiet — Base keeps a permanent GATT link if in range.
      if (!isUnitPaired()) {
        bt_StartAdvertising();
      } else {
        bt_StopAdvertising();
      }
      
      if (!password.isEmpty() && !ssid.isEmpty()) {
        // Use Wifi Connection
        WiFi.begin(ssid, password);
        PrintDebug("Got Credentials, Start Wifi ", PRINT_WIFI_DEBUG);
        wifiCasePtr = 3;
      }
      else{
        // Use Bluetooth Connection
        startTimout(5);
        wifiCasePtr++;  
      }
    } break;

    // Wait for bluetooth Connection
    case 1: {
      if (isBluetoothConnected) {
        digitalWrite(LED_BLUETOOTH, HIGH); // Solid ON
        PrintDebug("Waiting for Wifi Credentials ... ", PRINT_WIFI_DEBUG);
        wifiCasePtr++;
      }
      if (timeoutFlag) {
        if (WiFi.status() == WL_CONNECTED) {
          PrintDebug("No Bluetooth found. Check Wifi", PRINT_WIFI_DEBUG);
          wifiCasePtr = 3; // Skip Bluetooth if already connected to WiFi
        }
      }
    } break;

    // Wait for Wifi Credentials via Bluetooth
    case 2: {
      static unsigned long case2WaitStartMs = 0;
      static unsigned long case2LastPairingMs = 0;
      if (case2WaitStartMs == 0) {
        case2WaitStartMs = millis();
        case2LastPairingMs = 0;
      }

      // Keep advertising + ask Base for wificred while we wait
      if (requestFreshMqttBrokerIp || !gotWifiCredentials) {
        if (pServer != nullptr && pServer->getConnectedCount() == 0) {
          static unsigned long lastAdvMs = 0;
          if ((millis() - lastAdvMs) > 5000UL) {
            lastAdvMs = millis();
            bt_StartAdvertising();
          }
        }
        if (isBluetoothConnected &&
            !btOpsActive && !btTagListenActive &&
            (case2LastPairingMs == 0 ||
             (millis() - case2LastPairingMs) >= PAIRING_NOTIFY_RETRY_MS)) {
          requestFreshMqttBrokerIp = true;
          bt_NotifyStatus(CMD_BT_IDLE);
          bt_NotifyStatus(CMD_BT_PAIRING);
          case2LastPairingMs = millis();
          lastPairingNotifyMs = case2LastPairingMs;
          PrintDebug("Waiting for WiFi creds — sent PAIRING to Base",
                     PRINT_WIFI_DEBUG);
        }
      }

      if (gotWifiCredentials) {
        case2WaitStartMs = 0;
        case2LastPairingMs = 0;
        PrintDebug("Got Wifi Credentials ... ", PRINT_WIFI_DEBUG);
        PrintDebug("SSID: " + ssid, PRINT_WIFI_DEBUG);
       
        isMqttServiceConnected = false;
        if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid) {
          // Already on this network — only refresh MQTT broker IP
          isWifiConnected = true;
          wifiCasePtr = 4;
        } else {
          isWifiConnected = false;
          wifiCasePtr = 3;
        }
      } else if (WiFi.status() == WL_CONNECTED && serverIP[0] == '\0' &&
                 (millis() - case2WaitStartMs) > 10000UL) {
        // Escape hatch: still no BT push — try gateway as broker
        IPAddress gw = WiFi.gatewayIP();
        if (gw[0] != 0) {
          snprintf(serverIP, sizeof(serverIP), "%u.%u.%u.%u", gw[0], gw[1],
                   gw[2], gw[3]);
          PrintDebug(String("BT creds timeout — MQTT via gateway ") + serverIP,
                     PRINT_WIFI_DEBUG);
          case2WaitStartMs = 0;
          isWifiConnected = true;
          wifiCasePtr = 4;
        }
      }
      vTaskDelay(100 / portTICK_PERIOD_MS);
    } break;

    // Connecting Wifi
    case 3: {
       // Start WiFi Connection (re-pair may land here after BT updated ssid/pw)
      PrintDebug("Connecting to Wifi ... ", PRINT_WIFI_DEBUG);
      PrintDebug("SSID: " + ssid, PRINT_WIFI_DEBUG);
      isWifiConnected = false;
      isMqttServiceConnected = false;
      if (ssid.isEmpty() || password.isEmpty()) {
        readWifiCredFromFlash();
      }
      if (ssid.isEmpty() || password.isEmpty()) {
        PrintDebug("No WiFi creds — wait for BT", PRINT_WIFI_DEBUG);
        wifiCasePtr = 1;
        startTimout(30);
        break;
      }
      if (WiFi.status() == WL_CONNECTED) {
        WiFi.disconnect(false);
        vTaskDelay(100 / portTICK_PERIOD_MS);
      }
      WiFi.mode(WIFI_STA);
      WiFi.begin(ssid, password);
      wifiConnectStartedMs = millis();
      wifiCasePtr++;
    } break;

    // Wifi Connected
    case 4: {
      if (WiFi.status() == WL_CONNECTED) {
        String ip = WiFi.localIP().toString().c_str();

        PrintDebug(String("Wifi Connected: ") + WiFi.SSID(), PRINT_WIFI_DEBUG);
        PrintDebug("IP Address: " + ip, PRINT_WIFI_DEBUG);

        isWifiConnected = true;
        digitalWrite(LED_WIFI_CONNECTED, HIGH); // Red
        wifiConnectStartedMs = 0;

        // WiFi.begin() often kills NimBLE advertising — restore only if unpaired
        if (!isUnitPaired() && pServer != nullptr &&
            pServer->getConnectedCount() == 0) {
          bt_StartAdvertising();
        }

        // Prefer a fresh broker IP from Base over BLE when subnet looks wrong,
        // but never skip MQTT — that left wheels silent after power-up.
        if (serverIP[0] != '\0' && !mqttBrokerOnLocalSubnet()) {
          PrintDebug(String("MQTT IP may be outdated: ") + serverIP +
                         " (LAN " + ip + ") — refresh via BT when linked",
                     PRINT_WIFI_DEBUG);
          requestFreshMqttBrokerIp = true;
          if (isBluetoothConnected) {
            bt_NotifyStatus(CMD_BT_PAIRING);
          }
        }

        // No broker IP in flash: try WiFi gateway (Base-as-AP / many hotspots)
        if (serverIP[0] == '\0') {
          IPAddress gw = WiFi.gatewayIP();
          if (gw[0] != 0) {
            snprintf(serverIP, sizeof(serverIP), "%u.%u.%u.%u", gw[0], gw[1],
                     gw[2], gw[3]);
            PrintDebug(String("No MQTT IP in flash — trying gateway ") +
                           serverIP,
                       PRINT_WIFI_DEBUG);
          }
          requestFreshMqttBrokerIp = true;
          if (isBluetoothConnected) {
            bt_NotifyStatus(CMD_BT_PAIRING);
          }
        }

        if (serverIP[0] == '\0') {
          PrintDebug("No MQTT broker IP — waiting for BT credentials",
                     PRINT_WIFI_DEBUG);
          gotWifiCredentials = false;
          requestFreshMqttBrokerIp = true;
          wifiCasePtr = 2;
          break;
        }

        PrintDebug(String("Start MQTT ... ") + serverIP + ":1883 user=" +
                       (mqttUser.isEmpty() ? "(none)" : mqttUser),
                   PRINT_WIFI_DEBUG);
        mqttServer.setServer(serverIP, 1883);
        mqttServer.setCallback(mqttRx);
        // Unpaired / SHOESH: stay off MQTT unless actively pairing with creds
        // (classic app PAIR needs MQTT for #DISCOVER).
        if (isPairing && (!ssid.isEmpty() && !password.isEmpty() &&
                          serverIP[0] != '\0')) {
          mqttBlockedByBase = false;
          gotWifiCredentials = true;
          wifiCasePtr = 5;
        } else if (mqttBlockedByBase ||
                   (!isUnitPaired() && !gotWifiCredentials)) {
          mqttBlockedByBase = true;
          pendingMqttDisconnect = true;
          wifiCasePtr = 15;
        } else {
          wifiCasePtr = 5;
        }
      } else {
        // Still associating — after timeout, ask Base for fresh WiFi creds over BLE
        // (wrong SSID/password in flash will never succeed by retrying alone).
        if (wifiConnectStartedMs == 0) {
          wifiConnectStartedMs = millis();
        } else if ((millis() - wifiConnectStartedMs) > 20000UL) {
          PrintDebug(
              String("WiFi failed (ssid=") + ssid +
                  ") — requesting credentials from Base over BLE",
              PRINT_WIFI_DEBUG);
          wifiConnectStartedMs = 0;
          gotWifiCredentials = false;
          requestFreshMqttBrokerIp = true;
          digitalWrite(LED_WIFI_CONNECTED, LOW);

          // Unpaired only: advertise so Base can push wificred
          if (!isUnitPaired() && pServer != nullptr &&
              pServer->getConnectedCount() == 0) {
            bt_StartAdvertising();
          }
          if (isBluetoothConnected) {
            bt_NotifyStatus(CMD_BT_IDLE);
            bt_NotifyStatus(CMD_BT_PAIRING);
            lastPairingNotifyMs = millis();
          }

          wifiCasePtr = 2; // wait for wificred via BLE
        }
        vTaskDelay(100 / portTICK_PERIOD_MS);
      }
    } break;

    // Connecting MQTT
    case 5: {
      if (mqttBlockedByBase) {
        PrintDebug("MQTT blocked by SHOESH — waiting for pair", PRINT_WIFI_DEBUG);
        wifiCasePtr = 15;
        break;
      }
      if (WiFi.status() != WL_CONNECTED) {
        isWifiConnected = false;
        isMqttServiceConnected = false;
        wifiCasePtr = 3;
        break;
      }

      mqttServer.setBufferSize(MQTT_RX_BUFFER_SIZE);
      mqttServer.setCallback(mqttRx);
      mqttServer.setServer(serverIP, 1883);

      // Re-pair / forced handshake: drop stale broker session so DEVICE_ID +
      // subscribe + PING actually run (connect() is a no-op if already up).
      if (mqttServer.connected()) {
        mqttServer.disconnect();
        vTaskDelay(100 / portTICK_PERIOD_MS);
      }

      PrintDebug(String("MQTT connect attempt → ") + serverIP + ":1883",
                 PRINT_WIFI_DEBUG);
      if (mqttConnect()) {
        PrintDebug("MQTT Connected", PRINT_WIFI_DEBUG);

        mqttServiceLoop();
        mqttReportMyID();
        showMqttWarning = true;
        requestFreshMqttBrokerIp = false;
        setTime(); // best-effort clock; already online

        wifiCasePtr++;
      } else {
        static uint8_t mqttFailStreak = 0;
        mqttFailStreak++;
        PrintDebug(String("MQTT FAILED state=") + String(mqttServer.state()) +
                       " ip=" + serverIP + " streak=" + String(mqttFailStreak),
                   PRINT_WIFI_DEBUG);

        // Broker unreachable / wrong IP or MQTT user — ask Base for fresh
        // wificred over BLE (same /24 does not mean the broker is alive).
        requestFreshMqttBrokerIp = true;
        if (requestFreshMqttBrokerIp && isBluetoothConnected &&
            !btOpsActive && !btTagListenActive &&
            (lastPairingNotifyMs == 0 ||
             (millis() - lastPairingNotifyMs) >= PAIRING_NOTIFY_RETRY_MS)) {
          bt_NotifyStatus(CMD_BT_IDLE);
          bt_NotifyStatus(CMD_BT_PAIRING);
          lastPairingNotifyMs = millis();
          PrintDebug("MQTT down — sent PAIRING (request wificred from Base)",
                     PRINT_WIFI_DEBUG);
        } else if (!isUnitPaired() && !isBluetoothConnected &&
                   pServer != nullptr && pServer->getConnectedCount() == 0) {
          bt_StartAdvertising();
        }

        // After several fails, also wait in case 2 so PAIRING is polled hard
        if (mqttFailStreak >= 3) {
          mqttFailStreak = 0;
          gotWifiCredentials = false;
          PrintDebug("MQTT still failing — waiting for BLE wificred",
                     PRINT_WIFI_DEBUG);
          wifiCasePtr = 2;
          break;
        }
        vTaskDelay(3000 / portTICK_PERIOD_MS);
      }
    } break;

    // Subscribe MQTT Topics
    case 6: {
      // Broadcast Subscribe
      mqttServer.subscribe(MQTT_TOPIC_TO_IOT.c_str());
      PrintDebug((String("MQTT Subscribe ...") + MQTT_TOPIC_TO_IOT.c_str()),
                 PRINT_WIFI_DEBUG);

      // Private Subscribe
      MQTT_TOPIC_TO_IOT_PRIVATE = MQTT_TOPIC_TO_IOT + '/' + myDeviceId;
      mqttServer.subscribe(MQTT_TOPIC_TO_IOT_PRIVATE.c_str());
      PrintDebug(
          (String("MQTT Subscribe ...") + MQTT_TOPIC_TO_IOT_PRIVATE.c_str()),
          PRINT_WIFI_DEBUG);

      // Brief pump so SUBACK is processed before first #PING
      for (int i = 0; i < 10; i++) {
        mqttServiceLoop();
        vTaskDelay(10 / portTICK_PERIOD_MS);
      }

      Serial.printf("%s Stack free: %u bytes\n", pcTaskGetName(NULL),
                    uxTaskGetStackHighWaterMark(ConnectWiFiTaskHandle));
      reportTaskStacks("after MQTT subscribe");
      retry = 6; // Ping Retry
      wifiCasePtr++;
    } break;

    // Ping Base Station
    case 7: {
      if (mqttBlockedByBase) {
        wifiCasePtr = 15;
        break;
      }
      // Unpaired Pairing…: stay on broker for #DISCOVER — do not wait for PING.
      // (#DEVICE_ID already sent; Base does not ACK it. PING would be ignored
      // or answered with UNPAIR until the app opens the pair window.)
      if (!isUnitPaired() && isPairing && mqttServer.connected()) {
        PrintDebug("Pairing: MQTT subscribed — waiting for #DISCOVER (no PING)",
                   PRINT_WIFI_DEBUG);
        isMqttServiceConnected = true;
        digitalWrite(LED_MQTT_CONNECTED, HIGH);
        pingDeadlineMs = 0;
        retry = 3;
        wifiCasePtr = 9;
        break;
      }
      mqttSendPing();
      // Dedicated ping deadline — do NOT use startTimout() (shared with pairing UI)
      pingDeadlineMs = millis() + (isPairing ? 5000UL : 2000UL);
      wifiCasePtr++;
    } break;

    // Wait Base Response
    case 8: {
      if (mqttBlockedByBase) {
        PrintDebug("MQTT Blocked by Base", PRINT_WIFI_DEBUG);
        wifiCasePtr = 15;
        break;
      }
      mqttServiceLoop(); // Keep MQTT Alive

      if (gotPing) {
        PrintDebug("PING ACK", PRINT_WIFI_DEBUG);
        gotPing = false;
        isMqttServiceConnected = true;
        digitalWrite(LED_MQTT_CONNECTED, HIGH);
        pingDeadlineMs = 0;

        // Sync operators first; defer local measurement upload so a large
        // #OPERATORS transfer does not starve #IOT_DATA / ACK.
        mqttSendSync();
        pendingIotDataPush = true;
        iotDataPushAfterMs = millis() + 4000UL;
        retry = 3; // Push IOT data retry
        wifiCasePtr = 9;
      } else if (pingDeadlineMs != 0 && (long)(millis() - pingDeadlineMs) >= 0) {
        PrintDebug("PING TIMEOUT", PRINT_WIFI_DEBUG);
        pingDeadlineMs = 0;
        retry--;

        if (retry <= 0) {
          // Broker up is enough for #DISCOVER during Pairing… (paired or not).
          if (isPairing && mqttServer.connected()) {
            PrintDebug("Pairing: MQTT broker up — continue without PING ACK",
                       PRINT_WIFI_DEBUG);
            isMqttServiceConnected = true;
            digitalWrite(LED_MQTT_CONNECTED, HIGH);
            retry = 3;
            wifiCasePtr = 9;
            break;
          }
          // Unpaired non-pairing: do not reconnect-loop on missing PING
          if (!isUnitPaired() && mqttServer.connected()) {
            PrintDebug("Unpaired: MQTT up, skip PING reconnect loop",
                       PRINT_WIFI_DEBUG);
            isMqttServiceConnected = true;
            digitalWrite(LED_MQTT_CONNECTED, HIGH);
            wifiCasePtr = 9;
            break;
          }

          PrintDebug("Connection Failed after retries", PRINT_WIFI_DEBUG);
          // MQTT-only retry — do not tear down BLE (NimBLE deinit while a
          // client is connected can InstrFetchProhibited / PC=0).
          PrintDebug("Retry MQTT without BLE restart", PRINT_WIFI_DEBUG);
          retry = 3;
          wifiCasePtr = 5;
        } else {
          wifiCasePtr = 7; // Retry ping
        }
      }

      vTaskDelay(10 / portTICK_PERIOD_MS);
    } break;

    // IDLE
    case 9: {
      if (mqttBlockedByBase) {
        wifiCasePtr = 15;
        break;
      }
      mqttServiceLoop(); // Keep MQTT Alive

      if (WiFi.status() != WL_CONNECTED) {
        // Out of range / AP lost — reconnect WiFi+MQTT only.
        // Do NOT go to case 0: that tears down NimBLE (blue LED) and blocks recovery.
        PrintDebug("Lost WIFI Connection", PRINT_WIFI_DEBUG);
        isWifiConnected = false;
        isMqttServiceConnected = false;
        if (mqttServer.connected()) {
          mqttServer.disconnect();
        }
        // Unpaired only: advertise so Base can find us again
        if (!isUnitPaired() && !isBluetoothConnected) {
          bt_StartAdvertising();
        }
        wifiCasePtr = 3;
      } else if (!mqttServer.connected()) {
        if (!isUnitPaired() && !isPairing) {
          mqttBlockedByBase = true;
          isMqttServiceConnected = false;
          wifiCasePtr = 15;
        } else {
          PrintDebug("Lost MQTT Connection", PRINT_WIFI_DEBUG);
          isMqttServiceConnected = false;
          wifiCasePtr = 5; // Reconnect MQTT (WiFi still up)
        }
      }

      // Push stored measurements when online (session may stay open).
      // Skip only while actively measuring / pairing / operators mid-apply.
      if (wifiCasePtr == 9 && !isRunningLive && !isPairing &&
          !pendingOperatorsUpdate) {
        if (pendingIotDataPush &&
            (long)(millis() - iotDataPushAfterMs) >= 0) {
          pendingIotDataPush = false;
          // Flash is source of truth after roam / partial RAM use
          readIotDataFile();
          PrintDebug(String("Reconnect push check: ") + String(iotDataCount) +
                         " measurement(s)",
                     PRINT_WIFI_DEBUG);
        }
        if (iotDataCount > 0) {
          if (retry <= 0) {
            retry = 3;
          }
          wifiCasePtr = 20;
        }
      }

      if (pServer != nullptr) {
        isBluetoothConnected = (pServer->getConnectedCount() > 0);
      }

      vTaskDelay(500 / portTICK_PERIOD_MS);
    } break;

    // Base rejected via BLE SHOESH — keep WiFi/BLE, do not MQTT until
    // pairing (with stored/BT creds) or a fresh BLE credential push.
    case 15: {
      if (!mqttBlockedByBase) {
        if (!ssid.isEmpty() && !password.isEmpty()) {
          wifiCasePtr = 3;
        } else {
          wifiCasePtr = 1;
        }
      } else if (isPairing && !ssid.isEmpty() && !password.isEmpty() &&
                 serverIP[0] != '\0') {
        // Classic PAIR: need MQTT on the broker to hear #DISCOVER
        mqttBlockedByBase = false;
        gotWifiCredentials = true;
        wifiCasePtr = (WiFi.status() == WL_CONNECTED) ? 5 : 3;
      } else if (isPairing && gotWifiCredentials) {
        mqttBlockedByBase = false;
        wifiCasePtr = 5;
      }
      vTaskDelay(100 / portTICK_PERIOD_MS);
    } break;

    // Battery low — radios off until charge recovers
    case 16: {
      if (mqttServer.connected()) {
        mqttServer.disconnect();
      }
      if (WiFi.status() == WL_CONNECTED) {
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
      }
      isWifiConnected = false;
      isMqttServiceConnected = false;

      if (pServer != nullptr) {
        bt_StopServer();
      }

      if (!batteryLow) {
        WiFi.mode(WIFI_STA);
        wifiCasePtr = 0;
      }
      vTaskDelay(500 / portTICK_PERIOD_MS);
    } break;

    // -- Push Measurements ----------------------------------------------
    case 20: {
      if (iotDataCount > 0 && retry > 0) {
        timeoutFlag = false;
        iotDataIndex = iotDataCount - 1;
        wifiCasePtr++;
      }
      else {
        wifiCasePtr = 9;
      }
    } break;

    case 21: {
      mqttServiceLoop(); // Keep MQTT Alive

      if (iotDataIndex > -1) {
        // Pushing Data to MQTT
        
        PrintDebug(String("Pushing Measurement: ") + String(iotDataIndex), PRINT_WIFI_DEBUG);
        isPushingIotData = true;
        
        mqttPushIotData(iotDataIndex);
        startTimout(5); // Timeout
        wifiCasePtr++;
      }      
      else {
        // Finished Pushing Data
        deleteIotDataFile();

        isPushingIotData = false;
        newIotDataPushed = true;
        retry = 3; // Push IOT data retry 
        wifiCasePtr = 9;
      }
    } break;

    case 22: {
      mqttServiceLoop(); // Keep MQTT going

      // Timeout (No Reply)
      if (timeoutFlag) {
        timeoutFlag = false;
     
        if (retry > 0) {
          // Retry
          retry--;
          wifiCasePtr = 21;
          PrintDebug(String("RETRY"), PRINT_WIFI_DEBUG);
        }
        else{
          // Timeout
          isPushingIotDataTimeout = true;
          PrintDebug(String("TIMEOUT"), PRINT_WIFI_DEBUG);
          wifiCasePtr = 9;  
        }
      }

      // Base ACK
      if (dataACK) {
        dataACK = false;
        iotDataIndex--;
        wifiCasePtr = 21;
      }
    } break;
    
    default:
      break;
    }
  }
}
void IotTask(void *parameter) {
  bool printed = false;

  for (;;) {
    if (!printed) {
      PrintDebug("Iot Task Running", PRINT_GENERAL_DEBUG);
      printed = true;
    }

    vTaskDelay(1 / portTICK_PERIOD_MS);

    DebounceWheelSensor1();
    DebounceWheelSensor2();

    if (wheelFsmReset) {
      wheelFsmReset = false;
      wheelCasePtr = 0;
    }

    // Lean tick path only — no LCD / Serial / stall logic here
    switch (wheelCasePtr) {
    case 0:
      if (wheelSensor1Low) {
        wheelCasePtr = 10;
      } else if (wheelSensor2Low) {
        wheelCasePtr = 20;
      }
      break;

    case 10: // forward: wait S1 release
      if (!wheelSensor1Low) {
        wheelCasePtr = 11;
      } else if (wheelSensor2Low) {
        wheelCasePtr = 0;
      }
      break;

    case 11: // forward: S2 high → count
      if (!wheelSensor2Low) {
        wheelTicksCount++;
        wheelTicksForward++;
        pendingWheelLcdActivity = true;
        wheelCasePtr = 0;
      } else if (wheelSensor1Low) {
        wheelCasePtr = 0;
      }
      break;

    case 20: // reverse: wait S2 release
      if (!wheelSensor2Low) {
        wheelCasePtr = 21;
      } else if (wheelSensor1Low) {
        wheelCasePtr = 0;
      }
      break;

    case 21: // reverse: wait S1 assert
      if (wheelSensor1Low) {
        wheelCasePtr = 22;
      } else if (wheelSensor2Low) {
        wheelCasePtr = 0;
      }
      break;

    case 22: // reverse: S1 release → decrement
      if (!wheelSensor1Low) {
        wheelTicksReverse++;
        if (wheelTicksCount > 0) {
          wheelTicksCount--;
        }
        pendingWheelLcdActivity = true;
        wheelCasePtr = 0;
      }
      break;

    default:
      wheelCasePtr = 0;
      break;
    }
  }
}

static void resetWheelPulseState() {
  wheelCasePtr = 0;
  debWheel1LastTime = 0;
  debWheel2LastTime = 0;
  debWheel1Low = (digitalRead(SENSOR_WHEEL_1) == LOW);
  debWheel2Low = (digitalRead(SENSOR_WHEEL_2) == LOW);
  wheelSensor1Low = debWheel1Low;
  wheelSensor2Low = debWheel2Low;
  wheelFsmReset = true;
}

void DebouncePairBtn() {
  // if (debPairFallEdge)
  // {
  //   debPairLastTime = millis();
  //   debPairFallEdge = false;
  // }

  // if (!debPairPressed && !debPairHeld)
  // {
  //   if (debPairLastTime > 0)
  //   {
  //     if (digitalRead(BUT_PAIR))
  //     {
  //       debPairLastTime = 0;
  //       return;
  //     }

  //     // Button Pressed
  //     uint32_t currentTime = millis();
  //     if (currentTime - debPairLastTime > BUTTON_DEBOUNCE_DELAY)
  //     {
  //       debPairPressed = true;
  //       btnPairPressed = true;
  //       PrintDebug("Button Pressed", PRINT_DEBOUNCE_DEBUG);
  //     }
  //   }
  // }
  // else if (debPairPressed && !debPairHeld)
  // {
  //   uint32_t currentTime = millis();

  //   // Start Bluetooth Pairing
  //   // Button HELD
  //   if (currentTime - debPairLastTime > DEBOUNCE_DELAY_HELD)
  //   {
  //     debPairHeld = true;
  //     PrintDebug("Button HELD", PRINT_DEBOUNCE_DEBUG);
  //   }

  //   // Wait for release before HELD
  //   if (digitalRead(BUT_PAIR) == HIGH)
  //   {
  //     debPairPressed = false;
  //     debPairHeld = false;
  //     debPairLastTime = 0;
  //     PrintDebug("Button Released", PRINT_DEBOUNCE_DEBUG);
  //   }
  // }
  // else
  // {
  //   // Button HELD (Wait for release)
  //   if (digitalRead(BUT_PAIR) == HIGH)
  //   {
  //     debPairPressed = false;
  //     debPairHeld = false;
  //     debPairLastTime = 0;
  //     PrintDebug("Button Released", PRINT_DEBOUNCE_DEBUG);
  //   }
  // }
}
void DebounceWheelSensor1() {
  if (!debWheel1Low) {
    if (digitalRead(SENSOR_WHEEL_1)) {
      return;
    }
    debWheel1Low = true;
    wheelSensor1Low = true;
  } else {
    if (digitalRead(SENSOR_WHEEL_1) == HIGH) {
      debWheel1Low = false;
      wheelSensor1Low = false;
    }
  }
}
void DebounceWheelSensor2() {
  if (!debWheel2Low) {
    if (digitalRead(SENSOR_WHEEL_2)) {
      return;
    }
    debWheel2Low = true;
    wheelSensor2Low = true;
  } else {
    if (digitalRead(SENSOR_WHEEL_2) == HIGH) {
      debWheel2Low = false;
      debWheel2LastTime = 0;
      wheelSensor2Low = false;
    }
  }
}

// General
void PrintDebug(String msg, bool print) {
  if (print) {
    Serial.printf("%s\n", msg.c_str());
  }
}
String tagToString(byte *addr) {
  String tag = "";

  for (int i = 0; i < 8; i++) {
    if (addr[i] < 16)
      tag += "0"; // leading zero
    tag += String(addr[i], HEX);
  }

  tag.toUpperCase();
  return tag;
}
bool isHexChar(char c) {
  return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') ||
         (c >= 'a' && c <= 'f');
}
uint8_t hexCharValue(char c) {
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'A' && c <= 'F')
    return 10 + (c - 'A');
  return 10 + (c - 'a');
}
bool parseTagString(const char *tagStr, uint8_t tagOut[8]) {
  if (!tagStr)
    return false;

  uint8_t byteIndex = 0;
  bool highNibble = true;
  uint8_t current = 0;

  for (const char *p = tagStr; *p && byteIndex < 8; p++) {
    if (!isHexChar(*p))
      continue;

    uint8_t value = hexCharValue(*p);
    if (highNibble) {
      current = value << 4;
      highNibble = false;
    } else {
      current |= value;
      tagOut[byteIndex++] = current;
      highNibble = true;
    }
  }

  return (byteIndex == 8 && highNibble);
}
User getUserNameByTag(uint8_t searchTag[8]) {
    for (int i = 0; i < MAX_USERS; i++) {
        if (memcmp(users[i].tag, searchTag, 8) == 0) {
            return users[i];
        }
    }
    return {}; // not found
}
String getDeviceName() {
 
  String mac = GetMacAddress();
  String deviceName = NAME_PREFIX;
  deviceName += mac;

  return deviceName;
}
String GetMacAddress() {
  uint64_t mac = ESP.getEfuseMac();

  char macStr[13];

  snprintf(
    macStr, 
    sizeof(macStr),
    "%02X%02X%02X%02X%02X%02X",
      (uint8_t)(mac >> 40),
      (uint8_t)(mac >> 32),
      (uint8_t)(mac >> 24),
      (uint8_t)(mac >> 16),
      (uint8_t)(mac >> 8),
      (uint8_t)(mac)
    );

  PrintDebug(macStr, PRINT_GENERAL_DEBUG);
  return String(macStr);
}
String GetMacAddress2() {
  // Read raw 48-bit efuse MAC (never modified)
  uint64_t mac = ESP.getEfuseMac();

  // Extract 6 bytes manually (correct order, no bit masking)
  uint8_t macBytes[6];
  for (int i = 0; i < 6; i++) {
    macBytes[i] = (mac >> (8 * (5 - i))) & 0xFF;
  }

  // Format as 12-char hex string (uppercase)
  char macStr[13]; // 12 hex chars + null
  sprintf(
    macStr, 
    "%02X%02X%02X%02X%02X%02X", 
    macBytes[5], macBytes[4], macBytes[3], macBytes[2], macBytes[1], macBytes[0]);

  PrintDebug(macStr, PRINT_GENERAL_DEBUG);
  return macStr;
}
static void lcdCopyPrintable(char *dst, size_t n, const char *src) {
  if (!dst || n == 0) {
    return;
  }
  if (!src) {
    src = "";
  }
  size_t i = 0;
  for (; i + 1 < n && src[i]; i++) {
    const unsigned char c = (unsigned char)src[i];
    dst[i] = (c >= 32 && c < 127) ? (char)c : ' ';
  }
  dst[i] = '\0';
}

static void lcdPrintRow(uint8_t row, const char *text) {
  char padded[17];
  snprintf(padded, sizeof(padded), "%-16.16s", text ? text : "");
  lcd_i2c.setCursor(0, row);
  lcd_i2c.print(padded);
}

static void chargeCalFormatLine2(char *buf, size_t n) {
  snprintf(buf, n, "%4d %4d %3d%%", (int)chargeCalVinAdc, (int)chargeCalIchgAdc,
           batteryPercentForCalUi());
}

void lcdWrite(const char* line1, const char* line2, bool showMeasureCnt) {
  char buffer1[17];
  char buffer2[17];
  char percent[6];  // " 100%"
  char measureCount[8];

  lcdCopyPrintable(lcdLine1, sizeof(lcdLine1), line1);
  lcdCopyPrintable(lcdLine2, sizeof(lcdLine2), line2);
  lcdShowMeasureCnt = showMeasureCnt;
  lcdHasContent = true;

  const int count = (iotDataCount < 0) ? 0 : iotDataCount;
  snprintf(measureCount, sizeof(measureCount), " (%d)", count);
  snprintf(percent, sizeof(percent), " %d%%", batteryLevel);

  int textWidth = 16 - (int)strlen(measureCount);
  if (textWidth < 0) {
    textWidth = 0;
  }

  if (showMeasureCnt) {
    snprintf(buffer1, sizeof(buffer1), "%-*.*s%s", textWidth, textWidth,
             lcdLine1, measureCount);
  } else {
    snprintf(buffer1, sizeof(buffer1), "%-16.16s", lcdLine1);
  }

  if (SHOW_CHARGER_CALIBRATION) {
    chargeCalFormatLine2(buffer2, sizeof(buffer2));
  } else {
    char right[12];
    if (SHOW_ADC_COUNT) {
      snprintf(right, sizeof(right), "%4d%s", batteryAdcDisplay, percent);
    } else {
      snprintf(right, sizeof(right), "%s", percent);
    }
    textWidth = 16 - (int)strlen(right);
    if (textWidth < 0) {
      textWidth = 0;
    }
    snprintf(buffer2, sizeof(buffer2), "%-*.*s%s", textWidth, textWidth,
             lcdLine2, right);
  }

  lcdPrintRow(0, buffer1);
  lcdPrintRow(1, buffer2);
}
void lcdWrite(const char* line1, const char* line2) {
  lcdCopyPrintable(lcdLine1, sizeof(lcdLine1), line1);
  lcdCopyPrintable(lcdLine2, sizeof(lcdLine2), line2);
  lcdShowMeasureCnt = false;
  lcdHasContent = true;

  if (SHOW_CHARGER_CALIBRATION) {
    char buffer2[17];
    chargeCalFormatLine2(buffer2, sizeof(buffer2));
    lcdPrintRow(0, lcdLine1);
    lcdPrintRow(1, buffer2);
    return;
  }

  lcdPrintRow(0, lcdLine1);
  lcdPrintRow(1, lcdLine2);
}
void lcdWrite(String line1, String line2) {
  lcdWrite(line1.c_str(), line2.c_str());
}
void lcdWrite(String line1, String line2, bool showMeasureCnt) {
  lcdWrite(line1.c_str(), line2.c_str(), showMeasureCnt);
}

static void noteLcdActivity() {
  lcdActivityMs = millis();
  if (!lcdBacklightIsOn) {
    lcdBacklightIsOn = true;
    pendingLcdBacklightOn = true;
  }
}
void lcdSetLanesPrompt() {
  char laneLine[17];
  snprintf(laneLine, sizeof(laneLine), "Set Lanes: %s", nrOfLanesToCut);
  lcdWrite(laneLine, "(Ent,Back)");
}
void lcdRefresh() {
  if (!lcdHasContent) {
    return;
  }

  if (lcdShowMeasureCnt) {
    lcdWrite(lcdLine1, lcdLine2, true);
  } else {
    lcdWrite(lcdLine1, lcdLine2);
  }
}
bool compareString(const char *a, const char *b) {
  if (!a || !b) {
    return false;
  }
  while (*a && *b) {
    if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) {
      return false;
    }
    a++;
    b++;
  }
  return *a == '\0' && *b == '\0';
}
void buzzerOn(int nrOfBeeps, int onTime, int offTime) {
  if (batteryLow || batteryPowerSaveActive) {
    return; // conserve power
  }
  buzzerOnNrOfBeeps = nrOfBeeps;
  buzzerOnTime = onTime;
  buzzerOffTime = offTime;
}
// Re-init after CPU freq change. Do NOT call Wire.end() on ESP32 — it leaves
// a NULL TX buffer and all later LCD I2C writes fail (backlight stuck off).
void lcdReinit() {
  delay(20);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(100);
  lcd_i2c.init();
  delay(50);
  lcd_i2c.clear();
}
void applyBatteryPowerSave() {
  if (batteryPowerSaveActive) {
    return;
  }
  batteryPowerSaveActive = true;
  PrintDebug("Battery LOW — power save ON", PRINT_GENERAL_DEBUG);

  buzzerOnNrOfBeeps = 0;
  digitalWrite(BUZZER, LOW);
  digitalWrite(LED_BLUETOOTH, LOW);
  digitalWrite(LED_WIFI_CONNECTED, LOW);
  digitalWrite(LED_MQTT_CONNECTED, LOW);
  //digitalWrite(LED_TAG, LOW);
  
  setCpuFrequencyMhz(80);
  // LCD/I2C only from loop() — avoid Wire from FreeRTOS tasks
  pendingBatteryLcdSleep = true;

  // WiFi task parks radios (MQTT/WiFi/BLE)
  pendingMqttDisconnect = true;
  isMqttServiceConnected = false;
  isWifiConnected = false;
  wifiCasePtr = 16;
  
}
void clearBatteryPowerSave() {
  if (!batteryPowerSaveActive) {
    return;
  }
  batteryPowerSaveActive = false;
  PrintDebug("Battery OK — power save OFF", PRINT_GENERAL_DEBUG);

  setCpuFrequencyMhz(240);
  // LCD/I2C only from loop()
  pendingBatteryLcdWake = true;

  // Resume network stack
  wifiCasePtr = 0;
}
#if KEYPAD_ENABLED
void keypadInit() {
  // Let strapping pins (GPIO 0, 2, 5) settle after boot — required on DevKitC.
  delay(100);

  for (int c = 0; c < COLS; c++) {
    gpio_reset_pin((gpio_num_t)colPins[c]);
    pinMode(colPins[c], OUTPUT);
    digitalWrite(colPins[c], HIGH);
  }
  for (int r = 0; r < ROWS; r++) {
    gpio_reset_pin((gpio_num_t)rowPins[r]);
    pinMode(rowPins[r], INPUT_PULLUP);
  }
}
bool getKeypad(char *out, size_t outSize) {
  for (int c = 0; c < COLS; c++) {
    for (int i = 0; i < COLS; i++) {
      digitalWrite(colPins[i], i == c ? LOW : HIGH);
    }
    delayMicroseconds(100);

    int pressedRow = -1;
    for (int r = 0; r < ROWS; r++) {
      if (digitalRead(rowPins[r]) == LOW) {
        if (pressedRow != -1) {
          pressedRow = -1;
          break;
        }
        pressedRow = r;
      }
    }

    if (pressedRow < 0) {
      continue;
    }

    delay(20);
    if (digitalRead(rowPins[pressedRow]) != LOW) {
      continue;
    }

    int confirmRow = -1;
    for (int r = 0; r < ROWS; r++) {
      if (digitalRead(rowPins[r]) == LOW) {
        if (confirmRow != -1) {
          confirmRow = -1;
          break;
        }
        confirmRow = r;
      }
    }

    if (confirmRow != pressedRow) {
      continue;
    }

    noteLcdActivity(); // press starts — wake / reset idle timer (incl. long hold)

    const unsigned long pressStartMs = millis();
    const char *src = keys[pressedRow][c];
    bool distanceResetFired = false;
    // Live/measure: STOP hold zeros distance. Calibrate: CLOSE hold zeros ticks.
    const bool holdStopZeroOk = isRunningLive || (mainCasePtr == 23);
    const bool holdCloseZeroOk = isCalibrating || (mainCasePtr == 53);

    while (digitalRead(rowPins[pressedRow]) == LOW) {
      if (!distanceResetFired &&
          ((holdStopZeroOk && strcmp(src, KEY_STOP) == 0) ||
           (holdCloseZeroOk && strcmp(src, KEY_CLOSE) == 0)) &&
          (millis() - pressStartMs) >= DISTANCE_RESET_HOLD_MS) {
        pendingDistanceReset = true;
        distanceResetFired = true;
        noteLcdActivity();
      }
      // Never block forever if a key sticks after a long cal session
      if ((millis() - pressStartMs) > 15000UL) {
        break;
      }
      vTaskDelay(1 / portTICK_PERIOD_MS);
    }
    lastKeyHeldMs = millis() - pressStartMs;

    for (int i = 0; i < COLS; i++) {
      digitalWrite(colPins[i], HIGH);
    }

    // Hold-reset already applied — do not treat release as Stop/disconnect
    if (distanceResetFired) {
      return false;
    }

    strncpy(out, src, outSize - 1);
    out[outSize - 1] = '\0';
    return true;
  }

  for (int i = 0; i < COLS; i++) {
    digitalWrite(colPins[i], HIGH);
  }
  return false;
}
#else
void keypadInit() {}

bool getKeypad(char *out, size_t outSize) {
  (void)out;
  (void)outSize;
  return false;
}
#endif

void uuid4_hex(char out[33]) {
  uint8_t bytes[16];
  esp_fill_random(bytes, sizeof(bytes));
  bytes[6] = (bytes[6] & 0x0F) | 0x40;
  bytes[8] = (bytes[8] & 0x3F) | 0x80;

  for (int i = 0; i < 16; i++) {
    snprintf(out + i * 2, 3, "%02x", bytes[i]);
  }
}

// MQTT
void mqttRx(char *topic, byte *payload, unsigned int length) {
  noteLcdActivity();
  Serial.print("MQTT RX: ");
  Serial.write(payload, length);
  Serial.println();

  if (length > MQTT_RX_BUFFER_SIZE) {
    PrintDebug("MQTT RX payload too large", PRINT_ERRORS);
    return;
  }

  const size_t docSize = length + 512;
  DynamicJsonDocument doc(docSize < 1024 ? 1024 : docSize);
  DeserializationError error = deserializeJson(doc, payload, length);
  if (error) {
    Serial.print("JSON parse failed: ");
    Serial.println(error.c_str());
    return;
  }

  String _topic = doc[MQTT_JSON_TOPIC];
  String _cmd = doc[MQTT_JSON_CMD];
  toDeviceId = doc[MQTT_JSON_TO_DEVICE_ID].as<String>();
  fromDeviceId = doc[MQTT_JSON_FROM_DEVICE_ID].as<String>();
  JsonVariant _payloadVar = doc[MQTT_JSON_PAYLOAD];
  JsonObject _payloadJson = _payloadVar.as<JsonObject>();

  
  // Broadcast RX --------------------------------------------------------------
  // Match JSON topic or the broker topic (Base may omit / alter JSON "topic").
  const bool isBroadcastToIot =
      (_topic == MQTT_TOPIC_TO_IOT) ||
      (topic && strcmp(topic, MQTT_TOPIC_TO_IOT.c_str()) == 0);

  if (isBroadcastToIot) {

    // Pair - Device ID Request
    if (_cmd == MQTT_CMD_DISCOVER) {
      // Answer when Pairing… OR unpaired (UI may still be entering CASE_PAIR
      // while MQTT is already up — that gap was ignoring #DISCOVER until timeout).
      if (!isPairing && isUnitPaired()) {
        PrintDebug("DISCOVER ignored (paired, not in pair mode)",
                   PRINT_WIFI_DEBUG);
      } else {
        if (!isPairing) {
          // Latch pair mode so UI enters CASE_PAIR; reply immediately.
          isPairing = true;
          // App-driven discover — do not arm STOP×5 timeout
        }

        String iotType = "";
        if (!_payloadJson.isNull() && !_payloadJson[JSON_IOT_TYPE].isNull()) {
          iotType = _payloadJson[JSON_IOT_TYPE].as<String>();
        } else if (!doc["payload"]["iotType"].isNull()) {
          iotType = doc["payload"]["iotType"].as<String>();
        }

        iotType.trim();
        if (iotType.isEmpty()) {
          PrintDebug("DISCOVER missing iotType", PRINT_ERRORS);
          return;
        }

        if (!iotType.equalsIgnoreCase(IOT_TYPE_WHEEL)) {
          iotTypeError = true;
          PrintDebug(String("IotType (Distance Wheel) Mismatch: ") + iotType,
                     PRINT_GENERAL_DEBUG);
          return;
        }

        MqttJsonDoc mqttPacket;

        mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
        mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
        mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
        mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_DISCOVER;

        mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
        PrintDebug("DISCOVER reply sent", PRINT_WIFI_DEBUG);
      }
    }
  
    // New Data is available
    // Trigger #SYNC
    if (_cmd == MQTT_CMD_NEW_DATA_AVAILABLE) {
    
      // IOT Type
      const char *iotType = _payloadJson[JSON_IOT_TYPE].as<const char *>();
      if (!iotType)
        return;

      if (strcmp(iotType, IOT_TYPE_WHEEL) == 0) {
        mqttSendSync();
      }
      else{
        PrintDebug("Unknown IOT Type: " + String(iotType), PRINT_ERRORS);
      }
    }

  }  

  // Private RX ----------------------------------------------------------------
  
  if (_topic == MQTT_TOPIC_TO_IOT + '/' + myDeviceId) {
    
    // CALIBRATE
    if (_cmd == MQTT_CMD_CALIBRATE) {
      connectedDeviceId = fromDeviceId;

      const int calTicks =
          hasNewCalibrateValue ? wheelTicksCount : 0;

      wheelTicksCount = 0;
      hasNewCalibrateValue = false;
      resetWheelPulseState();

      // Send Confirmation MQTT
      MqttJsonDoc mqttPacket;

      mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
      mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
      mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
      mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_CALIBRATE;

      JsonObject payload = mqttPacket.createNestedObject(MQTT_JSON_PAYLOAD);
      payload[JSON_MEASURE_TICKS] = calTicks;

      mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);

      if (calTicks > 0) {
        calibrationCompleteUiPending = true;
      }
    }

    // CONNECT MONITOR
    if (_cmd == MQTT_CMD_CONNECT_MONITOR) {
      applyTicksPerMeterFromJson(_payloadJson);
      androidConnected = true;
      connectedDeviceId = fromDeviceId;
      wheelTicksCount = 0;
      lastLiveMqttTicks = 0;
      lastLiveMqttDistance = 0;
      resetWheelPulseState();

      // Send Confirmation MQTT
      MqttJsonDoc mqttPacket;

      mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
      mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
      mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
      mqttPacket[MQTT_JSON_PAYLOAD] = "";
      mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_CONNECT_MONITOR;

      mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
    }

    // DISCONNECT MONITOR
    if (_cmd == MQTT_CMD_DISCONNECT_MONITOR) {
      androidConnected = false;
      connectedDeviceId = fromDeviceId;

      // Send Confirmation MQTT
      MqttJsonDoc mqttPacket;

      mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
      mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
      mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
      mqttPacket[MQTT_JSON_PAYLOAD] = "";
      mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_DISCONNECT_MONITOR;

      mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
    }

    // UNPAIR MONITOR — base removed us from paired list (only if we are on WiFi/MQTT)
    if (_cmd == MQTT_CMD_UNPAIR_MONITOR) {
      // While Pairing… we reconnect MQTT with stored creds; Base may still
      // reply to #PING with UNPAIR until the app #DISCOVER window opens —
      // ignore so classic PAIR can complete.
      if (isPairing) {
        PrintDebug("MQTT UNPAIR ignored (pairing)", PRINT_BT_DEBUG);
        return;
      }
      connectedDeviceId = fromDeviceId;

      // Ack while MQTT is still up
      MqttJsonDoc mqttPacket;
      mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
      mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
      mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
      mqttPacket[MQTT_JSON_PAYLOAD] = "";
      mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_UNPAIR_MONITOR;
      mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);

      requestUnpairFromBase("MQTT #UNPAIR_MONITOR");
    }

    // SYNC SETTINGS (ticks/m from app Sync button — ack back to app)
    if (_cmd == MQTT_CMD_SYNC_SETTINGS) {
      const char *iotType = _payloadJson[JSON_IOT_TYPE].as<const char *>();
      if (iotType && iotType[0]) {
        strlcpy(settingsIotType, iotType, sizeof(settingsIotType));
        newSettingsRecieved = true;
      }

      applyTicksPerMeterFromJson(_payloadJson);
      syncSettingsUiPending = true;
      resetWheelPulseState();

      MqttJsonDoc mqttPacket;
      mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
      mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
      mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
      mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_SYNC_SETTINGS;

      JsonObject replyPayload = mqttPacket.createNestedObject(MQTT_JSON_PAYLOAD);
      replyPayload[JSON_SET_TICKS_PER_M] = settingsTicksPerMeter;
      if (settingsIotType[0]) {
        replyPayload[JSON_IOT_TYPE] = settingsIotType;
      }

      mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
      PrintDebug(
          String("SYNC_SETTINGS applied ticksPerM=") +
              String(settingsTicksPerMeter, 2),
          PRINT_FLASH_DEBUG);
    }

    // FOUND MONITOR (Pair Done) (Save Settings to FLASH)
    if (_cmd == MQTT_CMD_FOUND_MONITOR) {
      // iotType
      const char *iotType = _payloadJson[JSON_IOT_TYPE].as<const char *>();
      if (iotType && iotType[0]) {
        strlcpy(settingsIotType, iotType, sizeof(settingsIotType));
      }

      applyTicksPerMeterFromJson(_payloadJson);

      // iotName
      const char *iotName = _payloadJson[JSON_IOT_NAME].as<const char *>();
      if (iotName && iotName[0]) {
        strlcpy(settingsIotName, iotName, sizeof(settingsIotName));
      }

      // Monitor Doc ID — required for a full pair ack
      const char *monId = _payloadJson[JSON_MON_DOC_ID].as<const char *>();
      if (!monId || !monId[0]) {
        monId = _payloadJson["monId"].as<const char *>();
      }
      if (monId && monId[0]) {
        strlcpy(settingsMonDocId, monId, sizeof(settingsMonDocId));
        PrintDebug(String("FOUND_MONITOR monDocId: ") + settingsMonDocId,
                   PRINT_FLASH_DEBUG);
      } else if (!newSettingsRecieved && settingsMonDocId[0] == '\0') {
        PrintDebug("FOUND_MONITOR missing monDocId and no settings to apply",
                   PRINT_ERRORS);
        return;
      }

      // User Doc ID
      const char *userId = _payloadJson[JSON_USER_DOC_ID].as<const char *>();
      if (!userId || !userId[0]) {
        userId = _payloadJson["userId"].as<const char *>();
      }
      if (userId && userId[0]) {
        strlcpy(settingsUserDocId, userId, sizeof(settingsUserDocId));
        PrintDebug(String("FOUND_MONITOR userDocId: ") + settingsUserDocId,
                   PRINT_FLASH_DEBUG);
      }

      if (settingsMonDocId[0]) {
        MqttJsonDoc mqttPacket;

        mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
        mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
        mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
        mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_FOUND_MONITOR;

        mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
        androidPaired = true;
        mqttBlockedByBase = false;
        saveSettingsToFlash();
        bt_StopAdvertising(); // paired — Base keeps permanent link if connected

        // New / re-paired units often never got #SYNC (no PING ACK during
        // pair, or iotType was empty). Pull operators now that settings exist.
        if (!settingsIotType[0]) {
          strlcpy(settingsIotType, IOT_TYPE_WHEEL, sizeof(settingsIotType));
        }
        mqttSendSync();
        PrintDebug("FOUND_MONITOR: requested operator #SYNC", PRINT_WIFI_DEBUG);
      }
    }

    // Readings Data (ACK)
    if (_cmd == MQTT_CMD_ACK) {
      dataACK = true;
    }

    // PING
    if (_cmd == MQTT_CMD_PING) {
      gotPing = true;
    }

    // FIND — locate this device among others (app Find button)
    if (_cmd == MQTT_CMD_FIND) {
      if (batteryPowerSaveActive) {
        PrintDebug("FIND skipped — power save", PRINT_GENERAL_DEBUG);
      } else {
        int beeps = _payloadJson["beeps"] | 4;
        int flashes = _payloadJson["ledFlashes"] | 10;
        if (beeps <= 0)
          beeps = 4;
        if (flashes <= 0)
          flashes = 10;
        buzzerOn(beeps, 150, 100);
        locateLedFlashesLeft = flashes;
        locateActive = true;
        PrintDebug("FIND locate", PRINT_GENERAL_DEBUG);
      }

      MqttJsonDoc mqttPacket;
      mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
      mqttPacket[MQTT_JSON_TO_DEVICE_ID] = fromDeviceId;
      mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
      mqttPacket[MQTT_JSON_PAYLOAD] = "";
      mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_FIND;
      mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
    }

    // SETTINGS
    if (_cmd == MQTT_CMD_SETTINGS) {
      // TODO: Add List of Base Stations allowed.
      // SAVE to flash
      // SEND ACK
    }

    // OPERATORS UPDATE
    if (_cmd == MQTT_CMD_OPERATORS) {

      const char *ver = _payloadJson[JSON_OPERATORS_VERSION].as<const char *>();
      JsonArray operatorsArray = _payloadJson[JSON_OPERATORS_LIST];

      if (ver) {
        saveOperatorVerToFile(ver);
      }

      if (!operatorsArray.isNull()) {
        queueOperatorsUpdate(operatorsArray);
      }
    }

    // Base requests local operators (IoT ver newer than cloud)
    if (_cmd == MQTT_CMD_REQ_OPERATORS) {
      mqttSendOperatorsReport();
    }
  }
}
bool mqttTX(const JsonDocument &msg, const String &topic) {
  if (!isWifiConnected) {
    Serial.println("WiFi not connected");
    return false;
  }

  if (!mqttServer.connected()) {
    Serial.println("MQTT not connected");
    return false;
  }

  size_t payloadSize = measureJson(msg);
  char payload[MQTT_PAYLOAD_MAX];

  if (payloadSize >= sizeof(payload)) {
    Serial.printf("MQTT payload too large %i>%i", payloadSize, sizeof(payload));
    return false;
  }

  size_t len = serializeJson(msg, payload);
  payload[len] = '\0'; // Null-terminate the string in case buffer overflows
  bool ok = mqttServer.publish(topic.c_str(), payload, len);

  Serial.print("MQTT TX: ");
  Serial.println(payload); // Safe, prints the JSON string
  Serial.printf("MQTT payload: %i/%i \n", payloadSize, sizeof(payload));

  if (ok) {
    Serial.println("OK");
  } else {
    Serial.println("MQTT publish failed");
  }
  return ok;
}
bool mqttTXLarge(const JsonDocument &msg, const String &topic, size_t maxBytes) {
  if (!isWifiConnected || !mqttServer.connected()) {
    Serial.println("MQTT not connected");
    return false;
  }

  size_t payloadSize = measureJson(msg);
  if (payloadSize == 0 || payloadSize >= maxBytes) {
    Serial.printf("MQTT large payload invalid %u (max %u)\n",
                  (unsigned)payloadSize, (unsigned)maxBytes);
    return false;
  }

  char *payload = (char *)malloc(payloadSize + 1);
  if (!payload) {
    Serial.println("MQTT TX alloc failed");
    return false;
  }

  size_t len = serializeJson(msg, payload, payloadSize + 1);
  bool ok = mqttServer.publish(topic.c_str(), (const uint8_t *)payload, len);
  Serial.printf("MQTT TX large: %u bytes %s\n", (unsigned)len, ok ? "OK" : "FAIL");
  free(payload);
  return ok;
}
void mqttSendPing() {
  // Unpaired + not pairing: do not PING (Base replies SHOESH/UNPAIR).
  // While Pairing… still skip PING — broker subscribe is enough for #DISCOVER;
  // PING before the app opens the pair window just causes UNPAIR noise.
  if (!isUnitPaired()) {
    return;
  }
  gotPing = false;
  MqttJsonDoc mqttPacket;

  mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  mqttPacket[MQTT_JSON_TO_DEVICE_ID] = "";
  mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  mqttPacket[MQTT_JSON_PAYLOAD] = "";
  mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_PING;

  mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
}
void mqttSendSync() {
  gotSync = false;
  MqttJsonDoc mqttPacket;

  mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  mqttPacket[MQTT_JSON_TO_DEVICE_ID] = "";
  mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_SYNC;

  // New wheels may not have iotType in flash until FOUND_MONITOR — default
  if (!settingsIotType[0]) {
    strlcpy(settingsIotType, IOT_TYPE_WHEEL, sizeof(settingsIotType));
  }

  // Distance Wheel (Sync Operarators)
  if (strcmp(settingsIotType, IOT_TYPE_WHEEL) == 0) {
    JsonObject payload = mqttPacket.createNestedObject(MQTT_JSON_PAYLOAD);
    String operateVer = readOperatorVerFile();
    
    payload[JSON_OPERATORS_VERSION] = operateVer;
    payload[JSON_IOT_TYPE] = settingsIotType;

    mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
    return;
  }
  else{  
    PrintDebug(String("Sync Error: Unknown IOT Type: ") + settingsIotType,
               PRINT_ERRORS);
  }
}
void mqttSendOperatorsReport() {
  // Report local tags to base (after BLE sync / #REQ_OPERATORS)
  if (userCount == 0) {
    PrintDebug("REQ_OPERATORS: no local operators", PRINT_WIFI_DEBUG);
    return;
  }

  DynamicJsonDocument doc(MQTT_TX_OPERATORS_MAX);
  doc[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  doc[MQTT_JSON_TO_DEVICE_ID] = "";
  doc[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  doc[MQTT_JSON_CMD] = MQTT_CMD_OPERATORS;

  JsonObject payload = doc.createNestedObject(MQTT_JSON_PAYLOAD);
  String operateVer = readOperatorVerFile();
  payload[JSON_OPERATORS_VERSION] = operateVer;
  payload[JSON_IOT_TYPE] = settingsIotType[0] ? settingsIotType : IOT_TYPE_WHEEL;

  JsonArray list = payload.createNestedArray(JSON_OPERATORS_LIST);
  for (uint16_t i = 0; i < userCount; i++) {
    JsonObject op = list.createNestedObject();
    String fullName = String(users[i].name);
    int sp = fullName.indexOf(' ');
    if (sp > 0) {
      op[JSON_OPERATOR_NAME] = fullName.substring(0, sp);
      op[JSON_OPERATOR_SURNAME] = fullName.substring(sp + 1);
    } else {
      op[JSON_OPERATOR_NAME] = fullName;
      op[JSON_OPERATOR_SURNAME] = "";
    }
    op[JSON_OPERATOR_ACCESS_LEVEL] = users[i].accessLevel;
    op[JSON_OPERATOR_TAG_ID] = tagToString(users[i].tag);
    op[JSON_DOC_ID] = users[i].docId;
  }

  if (doc.overflowed()) {
    PrintDebug("REQ_OPERATORS: JSON overflow", PRINT_ERRORS);
    return;
  }

  PrintDebug(String("REQ_OPERATORS: sending ") + String(userCount) + " ops ver=" + operateVer,
             PRINT_WIFI_DEBUG);
  mqttTXLarge(doc, MQTT_TOPIC_FROM_IOT, MQTT_TX_OPERATORS_MAX);
}
void mqttServiceLoop() {
  mqttServer.loop();
  if (pendingOperatorsUpdate) {
    processPendingOperatorsUpdate();
  }
}
void mqttProcessDeferred() {
  // Must only run on wifiConnectTask — never from GeneralTask / BLE / ISR
  
  if (pendingMqttDisconnect) {
    pendingMqttDisconnect = false;
    if (mqttServer.connected()) {
      mqttServer.disconnect();
    }
  }
  if (mqttBlockedByBase || !mqttServer.connected()) {
    return;
  }
  if (pendingMqttSendSync) {
    pendingMqttSendSync = false;
    mqttSendSync();
  }
  if (pendingMqttReportTag) {
    pendingMqttReportTag = false;
    mqttReportTag();
  }
  if (pendingMqttReportLive ||
      wheelTicksCount != lastLiveMqttTicks ||
      wheelDistance != lastLiveMqttDistance) {
    if (mqttReportLiveIotData()) {
      lastLiveMqttTicks = wheelTicksCount;
      lastLiveMqttDistance = wheelDistance;
      pendingMqttReportLive =
          (wheelTicksCount != lastLiveMqttTicks ||
           wheelDistance != lastLiveMqttDistance);
    }
  }
  if (pendingMqttDisconnectMonitor) {
    pendingMqttDisconnectMonitor = false;
    mqttSendDisconnectMonitor();
  }
}
bool mqttConnect() {
  if (!mqttUser.isEmpty()) {
    return mqttServer.connect(myDeviceId.c_str(), mqttUser.c_str(),
                              mqttPassword.c_str());
  }
  return mqttServer.connect(myDeviceId.c_str());
}
void mqttSendDisconnectMonitor() {
  MqttJsonDoc mqttPacket;

  mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  mqttPacket[MQTT_JSON_TO_DEVICE_ID] = connectedDeviceId;
  mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  mqttPacket[MQTT_JSON_PAYLOAD] = "";
  mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_DISCONNECT_MONITOR;

  mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
}

void requestLiveDisconnect(const char *reason) {
  if (wheelTicksCount != lastLiveMqttTicks ||
      wheelDistance != lastLiveMqttDistance) {
    pendingMqttReportLive = true;
  }
  isRunningLive = false;
  androidConnected = false;
  pendingMqttDisconnectMonitor = true;
  pendingDistanceReset = false;
  startKeyPressed = false;
  stopKeyPressed = false;
  enterKeyPressed = false;
  backKeyPressed = false;
  openKeyPressed = false;
  closeKeyPressed = false;
  newNumKeyPressed = false;
  buzzerOn(1, 200, 100);
  mainCasePtr = CASE_HOME;
  PrintDebug(String("Live disconnect: ") + reason, PRINT_GENERAL_DEBUG);
}
bool mqttReportLiveIotData() {
  MqttJsonDoc mqttPacket;

  mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  mqttPacket[MQTT_JSON_TO_DEVICE_ID] = connectedDeviceId;
  mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_LIVE_MONITOR_DATA;

  // Payload Json — always send latest counter values
  JsonObject payload = mqttPacket.createNestedObject(MQTT_JSON_PAYLOAD);
  payload[MQTT_JSON_WHEEL_DISTANCE] = wheelDistance;
  payload[JSON_MEASURE_TICKS] = wheelTicksCount;

  return mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
}
void mqttReportTag() {
  MqttJsonDoc mqttPacket;

  mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  mqttPacket[MQTT_JSON_TO_DEVICE_ID] = connectedDeviceId;
  mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_TAG_DATA;

  // Payload Json
  JsonObject payload = mqttPacket.createNestedObject(MQTT_JSON_PAYLOAD);
  String tag = tagToString(tagCode);
  payload[MQTT_JSON_TAG_DATA] = tag;

  mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
}
void mqttReportMyID() {
  // Allows base station to autosubscribe to private CH
  MqttJsonDoc mqttPacket;

  mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  mqttPacket[MQTT_JSON_PAYLOAD] = "";
  mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_DEVICE_ID;

  mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
}
void mqttPushIotData(int index) {
  MqttJsonDoc mqttPacket;
  mqttPacket[MQTT_JSON_FROM_DEVICE_ID] = myDeviceId;
  mqttPacket[MQTT_JSON_TO_DEVICE_ID] = connectedDeviceId;
  mqttPacket[MQTT_JSON_TOPIC] = MQTT_TOPIC_FROM_IOT;
  mqttPacket[MQTT_JSON_CMD] = MQTT_CMD_IOT_DATA;

  // Payload Json
  JsonObject payload = mqttPacket.createNestedObject(MQTT_JSON_PAYLOAD);

  payload[JSON_MEASURE_DISTANCE] = roundf(iotDataWheel[index].distance * 1000.0f) / 1000.0f;
  payload[JSON_SET_OPERATOR] = iotDataWheel[index].operatorName;
  payload[JSON_SET_SUPERVISOR] = iotDataWheel[index].supervisorName;
  payload[JSON_MEASURE_LINES] = iotDataWheel[index].lines;
  payload[JSON_MEASURE_TICKS] = iotDataWheel[index].ticks;
  payload[JSON_TIMESTAMP] = iotDataWheel[index].timestamp;
  payload[JSON_IOT_WRITE_ID] = iotDataWheel[index].iotWriteId;
  
  payload[JSON_USER_DOC_ID] = settingsUserDocId;
  payload[JSON_MON_DOC_ID] = settingsMonDocId;
  payload[JSON_OPERATOR_DOC_ID] = iotDataWheel[index].operatorDocId;
  payload[JSON_SUPERVISOR_DOC_ID] = iotDataWheel[index].supervisorDocId;
  payload[JSON_IOT_TYPE] = settingsIotType;
  payload[JSON_MON_DEVICE_ID] = myDeviceId;
  payload[JSON_MON_DEVICE_ID] = myDeviceId;
  
  mqttTX(mqttPacket, MQTT_TOPIC_FROM_IOT);
}

// Wifi
void wifiScanNetwork() {
  int n = WiFi.scanNetworks();
  Serial.printf("Scan done %i", n);
  for (int i = 0; i < n; i++) {
    Serial.println(WiFi.SSID(i));
  }
}
void SendHttpMsg(String msg) {
  if (wifiClient.connect(serverIP, port)) {
    wifiClient.print(String("GET ") + msg + " HTTP/1.1\r\n" + "Host: " +
                     serverIP + "\r\n" + "Connection: close\r\n" + "\r\n");

    Serial.println("MQTT TX: " + msg);
  } else {
    Serial.println("MQTT TX: Failed");
  }
}
bool wifiCredentialsExist() {
  prefs.begin("wifi", true);
  bool ok = prefs.isKey("ssid") && prefs.isKey("pw");
  prefs.end();
  return ok;
}

// Bluetooth
class BT_ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *pServer, NimBLEConnInfo &connInfo) {
    PrintDebug("BT Client connected", PRINT_BT_DEBUG);
    isBluetoothConnected = true;
    // Single central (Base): stop advertising so the app cannot join in parallel
    bt_StopAdvertising();

    // Only ask Base for wificred when we explicitly need it — never during
    // phone ops/tag/cal (PAIRING would steal the app's BLE acks).
    if ((isPairing || requestFreshMqttBrokerIp) &&
        !btOpsActive && !btTagListenActive) {
      bt_NotifyStatus(CMD_BT_IDLE);
      bt_NotifyStatus(CMD_BT_PAIRING);
      lastPairingNotifyMs = millis();
    }
  }

  void onDisconnect(NimBLEServer *pServer, NimBLEConnInfo &connInfo, int reason) {
    Serial.printf("BT Client disconnected: %s \n",
                  connInfo.getAddress().toString().c_str());
    const uint32_t left = pServer != nullptr ? pServer->getConnectedCount() : 0;
    isBluetoothConnected = left > 0;
    if (!isBluetoothConnected) {
      btLedFlashUntilTag = false;
      btTagListenActive = false;
      btTagListenDeadlineMs = 0;
      btOpsReset(true);
    }
    // Re-advertise only while unpaired (pairing / first Base link)
    if (!isUnitPaired()) {
      bt_StartAdvertising();
    }
  }
};
class BT_HandshakeCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *pCharacteristic, NimBLEConnInfo &connInfo) override {
    String rxData = pCharacteristic->getValue();
    // Avoid flooding log with large operator chunks
    if (rxData.startsWith(CMD_BT_OPS_DATA) || rxData.startsWith(CMD_BT_OPS_JSON)) {
      PrintDebug(String("BT Rx ops len=") + String(rxData.length()), PRINT_BT_DEBUG);
    } else {
      PrintDebug("BT Rx " + String(rxData), PRINT_BT_DEBUG);
    }

    // Android tag enroll (Dallas → BLE notify)
    if (rxData.equalsIgnoreCase(CMD_BT_TAG_REQ) ||
        rxData.startsWith(CMD_BT_TAG_REQ)) {
      btTagListenActive = true;
      btLedFlashUntilTag = true;
      btTagListenDeadlineMs = millis() + BT_TAG_LISTEN_TIMEOUT_MS;
      buzzerOn(2, 100, 100); // ready to present tag
      bt_NotifyStatus(CMD_BT_TAG_ACK_LISTEN);
      PrintDebug("BT tag listen ON", PRINT_BT_DEBUG);
      return;
    }
    if (rxData.equalsIgnoreCase(CMD_BT_TAG_CANCEL) ||
        rxData.startsWith(CMD_BT_TAG_CANCEL)) {
      btTagListenActive = false;
      btTagListenDeadlineMs = 0;
      btLedFlashUntilTag = false;
      bt_NotifyStatus(CMD_BT_TAG_ACK_CANCEL);
      PrintDebug("BT tag listen OFF", PRINT_BT_DEBUG);
      return;
    }

    // Android calibrate over BLE (same tick latch as MQTT #CALIBRATE).
    // Optional: cal:req><meters> applies ticksPerM in the same step.
    if (rxData.equalsIgnoreCase(CMD_BT_CAL_REQ) ||
        rxData.startsWith(CMD_BT_CAL_REQ)) {
      const int calTicks = hasNewCalibrateValue ? wheelTicksCount : 0;

      if (calTicks <= 0) {
        // Do not clear the latch — user can retry after rolling
        bt_NotifyStatus(CMD_BT_CAL_ERR + String("no_ticks"));
        PrintDebug("BT CAL_ERR no_ticks", PRINT_BT_DEBUG);
        return;
      }

      float applyMeters = 0.0f;
      // Payload is "cal:req" or "cal:req><meters>" (first '>' separates meters).
      if (rxData.length() > (int)CMD_BT_CAL_REQ.length() &&
          rxData.charAt(CMD_BT_CAL_REQ.length()) == '>') {
        String metersStr = rxData.substring(CMD_BT_CAL_REQ.length() + 1);
        metersStr.trim();
        if (metersStr.length() > 0) {
          applyMeters = metersStr.toFloat();
        }
      }

      bool appliedTpm = false;
      float appliedTpmVal = 0.0f;
      if (applyMeters > 0.0f) {
        float tpm = (float)calTicks / applyMeters;
        // Accept any finite positive ticks/m (MQTT path clamps; do not reject
        // valid long-distance / low-tick calibrations with bad_tpm).
        if (!isfinite(tpm) || tpm <= 0.0f) {
          // Keep latch so the user can retry without re-rolling.
          bt_NotifyStatus(CMD_BT_CAL_ERR + String("bad_tpm"));
          PrintDebug(String("BT CAL_ERR bad_tpm ticks=") + String(calTicks) +
                         String(" m=") + String(applyMeters, 3),
                     PRINT_BT_DEBUG);
          return;
        }
        if (tpm > 10000.0f) {
          tpm = 10000.0f;
        }
        settingsTicksPerMeter = tpm;
        newSettingsRecieved = true;
        syncSettingsUiPending = true;
        appliedTpm = true;
        appliedTpmVal = tpm;
      }

      // Success only — clear tick latch after a good CAL_OK
      wheelTicksCount = 0;
      hasNewCalibrateValue = false;
      resetWheelPulseState();
      calibrationCompleteUiPending = true;
      if (appliedTpm) {
        bt_NotifyStatus(CMD_BT_CAL_OK + String(calTicks) + String(">") +
                        String(appliedTpmVal, 4));
        PrintDebug(String("BT CAL_OK ticks=") + String(calTicks) +
                       String(" tpm=") + String(appliedTpmVal, 4),
                   PRINT_BT_DEBUG);
      } else {
        bt_NotifyStatus(CMD_BT_CAL_OK + String(calTicks));
        PrintDebug(String("BT CAL_OK ticks=") + String(calTicks), PRINT_BT_DEBUG);
      }
      return;
    }

    // Android push ticksPerM over BLE (field calibrate without MQTT)
    if (rxData.startsWith(CMD_BT_SET_TPM)) {
      String val = rxData.substring(CMD_BT_SET_TPM.length());
      val.trim();
      float tpm = val.toFloat();
      if (!isfinite(tpm) || tpm <= 0.0f) {
        bt_NotifyStatus(CMD_BT_SET_ERR + String("bad_tpm"));
        PrintDebug(String("BT SET_ERR bad_tpm raw=") + val, PRINT_BT_DEBUG);
        return;
      }
      if (tpm > 10000.0f) {
        tpm = 10000.0f;
      }
      settingsTicksPerMeter = tpm;
      newSettingsRecieved = true;
      syncSettingsUiPending = true;
      resetWheelPulseState();
      bt_NotifyStatus(CMD_BT_SET_OK + String(settingsTicksPerMeter, 4));
      PrintDebug(String("BT SET_OK ticksPerM=") + String(settingsTicksPerMeter, 4),
                 PRINT_BT_DEBUG);
      return;
    }

    // Android direct operator push (no WiFi / base)
    if (rxData.startsWith(CMD_BT_OPS_BEGIN) || rxData.startsWith(CMD_BT_OPS_DATA) ||
        rxData.equals(CMD_BT_OPS_END) || rxData.startsWith(CMD_BT_OPS_END + String(">")) ||
        rxData.startsWith(CMD_BT_OPS_JSON)) {
      btOpsHandleWrite(rxData);
      return;
    }

    // App Scan — finish pair over BLE (monDocId + userId).
    if (rxData.startsWith(CMD_BT_PAIR_OK_CMD)) {
      String rest = rxData.substring(CMD_BT_PAIR_OK_CMD.length());
      int i1 = rest.indexOf('>');
      int i2 = (i1 >= 0) ? rest.indexOf('>', i1 + 1) : -1;
      String monId = (i1 >= 0) ? rest.substring(0, i1) : rest;
      String userId = "";
      String iotType = "";
      if (i1 >= 0) {
        if (i2 >= 0) {
          userId = rest.substring(i1 + 1, i2);
          iotType = rest.substring(i2 + 1);
        } else {
          userId = rest.substring(i1 + 1);
        }
      }
      monId.trim();
      userId.trim();
      iotType.trim();
      if (monId.isEmpty()) {
        bt_NotifyStatus(CMD_BT_PAIR_ERR + String("missing_id"));
        return;
      }
      strlcpy(pendingPairMonDocId, monId.c_str(), sizeof(pendingPairMonDocId));
      strlcpy(pendingPairUserDocId, userId.c_str(), sizeof(pendingPairUserDocId));
      strlcpy(pendingPairIotType, iotType.c_str(), sizeof(pendingPairIotType));
      pendingApplyPairOk = true;
      bt_NotifyStatus(CMD_BT_PAIR_OK_ACK);
      PrintDebug(String("BT pair:ok mon=") + monId + " user=" + userId +
                     " len=" + String(rxData.length()),
                 PRINT_BT_DEBUG);
      return;
    }

    // Base reject: not on paired list (often delivered later over BLE when
    // Unpair happened while this unit was out of WiFi range).
    if (rxData.equalsIgnoreCase(CMD_BT_SHOESH) ||
        rxData.startsWith(CMD_BT_SHOESH)) {
      if (isPairing) {
        PrintDebug("BT SHOESH ignored (pairing)", PRINT_BT_DEBUG);
        return;
      }
      requestUnpairFromBase("BLE SHOESH");
      return;
    }

    // Recieved WiFi Credentials
    if (rxData.startsWith(CMD_SHARED_WIFI_CREDENTIALS)) {
      rxData.remove(0,
                    CMD_SHARED_WIFI_CREDENTIALS.length()); // remove "wificred:"

      int i1 = rxData.indexOf(">");
      int i2 = rxData.indexOf(">", i1 + 1);
      int i3 = rxData.indexOf(">", i2 + 1);
      int i4 = rxData.indexOf(">", i3 + 1);

      if (i1 != -1 && i2 != -1 && i3 != -1 && i4 != -1) {
        String newSsid = rxData.substring(0, i1);
        String newPassword = rxData.substring(i1 + 1, i2);
        String newMqttUser = rxData.substring(i3 + 1, i4);
        String newMqttPassword = rxData.substring(i4 + 1);
        char newIP[16] = "";
        bool newIPMatch = false;

        String ip = rxData.substring(i2 + 1, i3);
        ip.toCharArray(newIP, sizeof(newIP));
        newIPMatch = (strcmp(serverIP, newIP) == 0);

        bool ssidOrPwChanged =
            (password != newPassword || ssid != newSsid);
        bool mqttCredChanged =
            (mqttPassword != newMqttPassword || mqttUser != newMqttUser);

        if (ssidOrPwChanged || !newIPMatch || mqttCredChanged) {
          saveWifiCredToFlash(newSsid, newPassword, newIP, newMqttUser,
                              newMqttPassword);
          ssid = newSsid;
          password = newPassword;
          mqttUser = newMqttUser;
          mqttPassword = newMqttPassword;
          strlcpy(serverIP, newIP, sizeof(serverIP));
          PrintDebug("Save Wifi Credentials", PRINT_WIFI_DEBUG);
        } else {
          PrintDebug("WiFi Credentials did not change", PRINT_WIFI_DEBUG);
        }

        PrintDebug(String("MQTT broker IP: ") + serverIP, PRINT_WIFI_DEBUG);

        gotWifiCredentials = true;
        mqttBlockedByBase = false;
        requestFreshMqttBrokerIp = false;
        pendingMqttServerUpdate = true;
        buzzerOn(1, 100, 0);

        // SSID/password change (or not associated): must WiFi.begin again.
        // MQTT-only reconnect is not enough — ESP may still be on the old AP.
        bool onCorrectWifi =
            (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid);
        if (ssidOrPwChanged || !onCorrectWifi) {
          isWifiConnected = false;
          isMqttServiceConnected = false;
          gotPing = false;
          WiFi.disconnect(false);
          wifiCasePtr = 3;
        } else {
          // Same AP — always re-run MQTT handshake (broker IP/user may have changed)
          isMqttServiceConnected = false;
          gotPing = false;
          wifiCasePtr = 5;
        }

        // Tell base once to stop resending credentials (frees BT RF for MQTT)
        if (isPairing && !btWifiOkNotified) {
          btWifiOkNotified = true;
          bt_NotifyStatus(CMD_BT_WIFI_OK);
        } else if (!isPairing) {
          // IP/MQTT refresh without full pair UI
          bt_NotifyStatus(CMD_BT_WIFI_OK);
        }
      } else {
        PrintDebug("Invalid WiFi credentials format: " + rxData, PRINT_ERRORS);
        Serial.println();
      }
    }
  }
  void onSubscribe(NimBLECharacteristic *pCharacteristic, NimBLEConnInfo &connInfo, uint16_t subValue) override {
    Serial.println("\n");
    if (subValue == 0) {
      PrintDebug("BT Client unsubscribed from notifications", PRINT_BT_DEBUG);
      return;
    }

    PrintDebug("BT Client subscribed to notifications", PRINT_BT_DEBUG);

    // Base listening — only PAIRING when needing wificred (not phone ops/tag/cal)
    if ((isPairing || requestFreshMqttBrokerIp) &&
        !btOpsActive && !btTagListenActive) {
      bt_NotifyStatus(CMD_BT_IDLE);
      bt_NotifyStatus(CMD_BT_PAIRING);
      lastPairingNotifyMs = millis();
      PrintDebug("BT subscribe — sent PAIRING (need wificred)", PRINT_BT_DEBUG);
    } else {
      bt_NotifyStatus(CMD_BT_IDLE);
    }
  }
};
void btOpsReset(bool removeTemp) {
  btOpsActive = false;
  btOpsExpected = 0;
  btOpsReceived = 0;
  btOpsVer[0] = '\0';
  btOpsRam[0] = '\0';
  pendingBtOpsFinalize = false;
  if (removeTemp) {
    LittleFS.remove(BT_OPS_TEMP_FILE); // leftover from older firmware
  }
}
void btOpsAbort(const char *reason) {
  btOpsReset(true);
  bt_NotifyStatus(CMD_BT_OPS_ERR + String(reason ? reason : "abort"));
  PrintDebug(String("BT ops abort: ") + (reason ? reason : ""), PRINT_BT_DEBUG);
}
bool btOpsAppendRam(const uint8_t *data, size_t len) {
  if (!data || len == 0) {
    return true;
  }
  if (btOpsReceived + len > MAX_OPERATORS_JSON_SIZE) {
    return false;
  }
  memcpy(btOpsRam + btOpsReceived, data, len);
  btOpsReceived += len;
  btOpsRam[btOpsReceived] = '\0';
  return true;
}
void btOpsQueueFinalize() {
  // Signal GeneralTask — do not parse / LittleFS here (NimBLE callback).
  pendingBtOpsFinalize = true;
  pendingBtOpsOkNotify = true;
  btOpsActive = false;
}
void processBtOpsFinalize() {
  pendingBtOpsFinalize = false;

  if (btOpsReceived == 0) {
    btOpsAbort("empty");
    pendingBtOpsOkNotify = false;
    return;
  }

  DynamicJsonDocument doc(btOpsReceived + 512);
  DeserializationError err = deserializeJson(doc, btOpsRam, btOpsReceived);
  if (err) {
    PrintDebug(String("BT ops parse failed: ") + err.c_str(), PRINT_ERRORS);
    bt_NotifyStatus(CMD_BT_OPS_ERR + String("json_parse"));
    pendingBtOpsOkNotify = false;
    btOpsReset(false);
    return;
  }

  const char *ver = btOpsVer[0] ? btOpsVer : nullptr;
  JsonArray operatorsArray;
  if (doc.is<JsonObject>()) {
    const char *v = doc[JSON_OPERATORS_VERSION] | (const char *)nullptr;
    if (v && v[0]) {
      ver = v;
    }
    operatorsArray = doc[JSON_OPERATORS_LIST].as<JsonArray>();
  } else if (doc.is<JsonArray>()) {
    operatorsArray = doc.as<JsonArray>();
  }

  if (operatorsArray.isNull()) {
    bt_NotifyStatus(CMD_BT_OPS_ERR + String("json_list"));
    pendingBtOpsOkNotify = false;
    btOpsReset(false);
    return;
  }

  if (ver && ver[0]) {
    saveOperatorVerToFile(ver);
  } else {
    saveOperatorVerToFile("bt");
  }

  loadOperatorsFromJsonArray(operatorsArray);
  saveOperatorsToFile();

  pendingIotDataPush = true;
  iotDataPushAfterMs = millis() + 500UL;

  PrintDebug(String("BT ops applied: ") + String(userCount) + " users",
             PRINT_GENERAL_DEBUG);
  btOpsReset(false);
  // pendingBtOpsOkNotify already set — GeneralTask sends OPS_OK
}
void btOpsHandleWrite(const String &rxData) {
  if (rxData.startsWith(CMD_BT_OPS_BEGIN)) {
    const char *body = rxData.c_str() + CMD_BT_OPS_BEGIN.length();
    const char *sep = strchr(body, '>');
    if (!sep) {
      btOpsAbort("begin_fmt");
      return;
    }
    size_t verLen = (size_t)(sep - body);
    if (verLen >= sizeof(btOpsVer)) {
      verLen = sizeof(btOpsVer) - 1;
    }
    long total = atol(sep + 1);
    if (total <= 0 || (size_t)total > MAX_OPERATORS_JSON_SIZE) {
      btOpsAbort("begin_len");
      return;
    }
    btOpsReset(false);
    btOpsActive = true;
    btOpsExpected = (size_t)total;
    btOpsReceived = 0;
    memcpy(btOpsVer, body, verLen);
    btOpsVer[verLen] = '\0';
    btOpsRam[0] = '\0';
    bt_NotifyStatus(CMD_BT_OPS_ACK_BEGIN + String(btOpsExpected));
    PrintDebug(String("BT ops begin ver=") + btOpsVer + " len=" + String(btOpsExpected),
               PRINT_BT_DEBUG);
    return;
  }

  if (rxData.startsWith(CMD_BT_OPS_JSON)) {
    const char *payload = rxData.c_str() + CMD_BT_OPS_JSON.length();
    size_t payloadLen = rxData.length() - CMD_BT_OPS_JSON.length();
    if (payloadLen == 0 || payloadLen > MAX_OPERATORS_JSON_SIZE) {
      btOpsAbort("json_len");
      return;
    }
    btOpsReset(false);
    btOpsExpected = payloadLen;
    btOpsReceived = 0;
    if (!btOpsAppendRam(reinterpret_cast<const uint8_t *>(payload), payloadLen)) {
      btOpsAbort("overflow");
      return;
    }
    btOpsQueueFinalize();
    bt_NotifyStatus(CMD_BT_OPS_ACK_END);
    PrintDebug(String("BT ops json queued (") + String(payloadLen) + " bytes)",
               PRINT_BT_DEBUG);
    return;
  }

  if (rxData.startsWith(CMD_BT_OPS_DATA)) {
    if (!btOpsActive) {
      btOpsAbort("no_begin");
      return;
    }
    const char *payload = rxData.c_str() + CMD_BT_OPS_DATA.length();
    size_t payloadLen = rxData.length() - CMD_BT_OPS_DATA.length();
    if (btOpsReceived + payloadLen > btOpsExpected) {
      btOpsAbort("overflow");
      return;
    }
    if (!btOpsAppendRam(reinterpret_cast<const uint8_t *>(payload), payloadLen)) {
      btOpsAbort("write");
      return;
    }
    bt_NotifyStatus(CMD_BT_OPS_ACK_RX + String(btOpsReceived));
    return;
  }

  if (rxData.equals(CMD_BT_OPS_END) || rxData.startsWith(CMD_BT_OPS_END + String(">"))) {
    if (!btOpsActive) {
      btOpsAbort("no_begin");
      return;
    }
    if (btOpsReceived != btOpsExpected) {
      btOpsAbort("len_mismatch");
      return;
    }
    btOpsQueueFinalize();
    bt_NotifyStatus(CMD_BT_OPS_ACK_END);
    PrintDebug(String("BT ops end queued (") + String(btOpsExpected) + " bytes)",
               PRINT_BT_DEBUG);
    return;
  }

  btOpsAbort("unknown");
}
void bt_NotifyStatus(const String &status) {
  if (pChar == nullptr) {
    return;
  }

  pChar->setValue(status.c_str());
  pChar->notify();
  PrintDebug("BT Tx " + status, PRINT_BT_DEBUG);
}
void bt_StopServer() {
  if (pServer != nullptr) {
    PrintDebug("Stopping existing BLE server...", PRINT_BT_DEBUG);
    NimBLEDevice::stopAdvertising();
    // Drop connected peers before deinit to avoid dangling NimBLE callbacks
    // (InstrFetchProhibited / PC=0 when deinit races a disconnect notify).
    if (pServer->getConnectedCount() > 0) {
      std::vector<uint16_t> peers = pServer->getPeerDevices();
      for (uint16_t connId : peers) {
        pServer->disconnect(connId);
      }
      delay(200);
    }
    pChar = nullptr;
    pService = nullptr;
    pServer = nullptr;
    NimBLEDevice::deinit(true);
    delay(100);
  }
}
void bt_StartServer() {
  bt_StopServer();

  NimBLEDevice::init(myDeviceId.c_str());
  NimBLEDevice::setSecurityAuth(false, false, true);
  NimBLEDevice::setMTU(512); // larger ATT writes for operator JSON chunks

  // Create Server
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new BT_ServerCallbacks());
  // We control advertising: on only while unpaired (see bt_StartAdvertising)
  pServer->advertiseOnDisconnect(false);

  // Create Comms Service
  pService = pServer->createService(SERVICE_UUID);
  pChar = pService->createCharacteristic(
      CHAR_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY,
      512);
  pChar->setCallbacks(new BT_HandshakeCallbacks());
  pChar->setValue(CMD_BT_IDLE.c_str());
  pService->start();

  PrintDebug((String("BT Server Started: ") + myDeviceId), PRINT_BT_DEBUG);
}
void bt_StopAdvertising() {
  NimBLEAdvertising *pAdv = NimBLEDevice::getAdvertising();
  if (pAdv == nullptr || !pAdv->isAdvertising()) {
    return;
  }
  NimBLEDevice::stopAdvertising();
  PrintDebug("BT Advertising Stopped", PRINT_BT_DEBUG);
}

void bt_StartAdvertising(bool forceRestart) {
  if (pServer == nullptr) {
    return;
  }
  const uint32_t n = pServer->getConnectedCount();
  isBluetoothConnected = n > 0;

  // Paired units do not advertise — Base holds a permanent link when in range.
  if (isUnitPaired()) {
    bt_StopAdvertising();
    return;
  }
  // Already linked (Base): do not advertise for a second central (app)
  if (n > 0) {
    bt_StopAdvertising();
    return;
  }

  NimBLEAdvertising *pAdv = NimBLEDevice::getAdvertising();
  if (pAdv == nullptr) {
    return;
  }
  // Case 11 (PAIR wait) and wifiCase 2 call this every loop / few seconds.
  // Stop+restart while already advertising aborts an in-flight Base connect
  // ("saw advert, connect failed"). Only restart when forced (pair-state change).
  if (pAdv->isAdvertising() && !forceRestart) {
    return;
  }
  if (pAdv->isAdvertising()) {
    NimBLEDevice::stopAdvertising();
  }

  NimBLEAdvertisementData advData;
  advData.setFlags(0x06); // general discoverable + BR/EDR not supported
  advData.addServiceUUID(SERVICE_UUID);
  pAdv->setAdvertisementData(advData);

  // Scan response: full name + compact GeoFence mfg (unpaired / open for pair)
  NimBLEAdvertisementData scanResp;
  scanResp.setName(myDeviceId.c_str());
  std::string mfg;
  mfg.push_back((char)BLE_MFG_COMPANY_LO);
  mfg.push_back((char)BLE_MFG_COMPANY_HI);
  mfg.push_back('G');
  mfg.push_back('F');
  mfg.push_back((char)1); // unpaired / open for Scan
  mfg.push_back((char)bleIotTypeCode());
  scanResp.setManufacturerData(mfg);
  pAdv->setScanResponseData(scanResp);

  NimBLEDevice::startAdvertising();
  PrintDebug(String("BT Advertising Started: ") + myDeviceId + " (unpaired)",
             PRINT_BT_DEBUG);
}

// Read/Write Prevs (Credentials)
static float ticksPerMeterForDistance() {
  if (!isfinite(settingsTicksPerMeter) || settingsTicksPerMeter < 0.1f) {
    return 20.0f;
  }
  // Guard against absurd cal values that make distance appear frozen
  if (settingsTicksPerMeter > 10000.0f) {
    return 10000.0f;
  }
  return settingsTicksPerMeter;
}

static void syncWheelDistanceFromTicks() {
  wheelDistance = (double)wheelTicksCount / ticksPerMeterForDistance();
  wheelDistance = roundf(wheelDistance * 100.0f) / 100.0f;
}

static void resetWheelTickCounters() {
  wheelTicksCount = 0;
  wheelTicksForward = 0;
  wheelTicksReverse = 0;
}

static void logWheelTickBreakdown(const char *where) {
  Serial.printf("%s: dist=%.2fm net=%d fwd=%d rev=%d\n", where, wheelDistance,
                wheelTicksCount, wheelTicksForward, wheelTicksReverse);
}

static void applyTicksPerMeterFromJson(JsonObject json) {
  if (json[JSON_SET_TICKS_PER_M].isNull()) {
    return;
  }
  float tpm = json[JSON_SET_TICKS_PER_M].as<float>();
  if (!isfinite(tpm) || tpm < 0.1f) {
    tpm = 20.0f;
  } else if (tpm > 10000.0f) {
    tpm = 10000.0f;
  }
  settingsTicksPerMeter = tpm;
  newSettingsRecieved = true;
}

void saveSettingsToFlash() {
  char _iotType[32];
  char _iotName[32];
  char _uid[sizeof(settingsUserDocId)];
  char _monid[sizeof(settingsMonDocId)];
  float _ticks = 0.0f;

  prefs.begin(FLASH_SETTINGS, false); // read-write

  memset(_iotType, 0, sizeof(_iotType));
  memset(_iotName, 0, sizeof(_iotName));
  memset(_uid, 0, sizeof(_uid));
  memset(_monid, 0, sizeof(_monid));

  prefs.getString(FLASH_SET_IOT_NAME, _iotName, sizeof(_iotName));
  prefs.getString(FLASH_SET_IOT_TYPE, _iotType, sizeof(_iotType));
  prefs.getString(FLASH_SET_MONITOR_DOC_ID, _monid, sizeof(_monid));
  prefs.getString(FLASH_SET_USER_DOC_ID, _uid, sizeof(_uid));
  _ticks = prefs.getFloat(FLASH_SET_TICKS_PER_M, 0.0f);
  if (_ticks < 0.1f) {
    _ticks = (float)prefs.getInt(FLASH_SET_TICKS_PER_M, 20);
  }

  // Save New — remove first so NVS accepts a different-length string.
  // During unpair, never revive monDocId/userDocId from the old NVS values.
  if (settingsMonDocId[0] == '\0' && _monid[0] != '\0' && !pendingApplyUnpair) {
    strlcpy(settingsMonDocId, _monid, sizeof(settingsMonDocId));
  }
  if (pendingApplyUnpair || strcmp(settingsMonDocId, _monid) != 0) {
    prefs.remove(FLASH_SET_MONITOR_DOC_ID);
    if (settingsMonDocId[0] != '\0') {
      prefs.putString(FLASH_SET_MONITOR_DOC_ID, settingsMonDocId);
    }
  }
  if (pendingApplyUnpair || strcmp(settingsUserDocId, _uid) != 0) {
    prefs.remove(FLASH_SET_USER_DOC_ID);
    if (settingsUserDocId[0] != '\0') {
      prefs.putString(FLASH_SET_USER_DOC_ID, settingsUserDocId);
    }
  }
  if (strcmp(settingsIotType, _iotType) != 0) {
    prefs.remove(FLASH_SET_IOT_TYPE);
    prefs.putString(FLASH_SET_IOT_TYPE, settingsIotType);
  }
  if (strcmp(settingsIotName, _iotName) != 0) {
    prefs.remove(FLASH_SET_IOT_NAME);
    prefs.putString(FLASH_SET_IOT_NAME, settingsIotName);
  }
  if (fabsf(settingsTicksPerMeter - _ticks) > 0.001f) {
    prefs.putFloat(FLASH_SET_TICKS_PER_M, settingsTicksPerMeter);
  }

  prefs.end();

  PrintDebug(String("FLASH: ") + FLASH_SET_IOT_NAME + String(": ") +
                 settingsIotName + ", " + FLASH_SET_IOT_TYPE + String(": ") +
                 settingsIotType + ", " + FLASH_SET_USER_DOC_ID + String(": ") +
                 settingsUserDocId + ", " + FLASH_SET_MONITOR_DOC_ID +
                 String(": ") + settingsMonDocId + ", " +
                 FLASH_SET_TICKS_PER_M + String(": ") + settingsTicksPerMeter,
             PRINT_FLASH_DEBUG);
}

// Safe from MQTT / NimBLE callbacks — RAM only; flash/LCD/advertise in UI task.
static void requestUnpairFromBase(const char *reason) {
  androidConnected = false;
  isRunningLive = false;
  androidPaired = false;
  settingsMonDocId[0] = '\0';
  settingsUserDocId[0] = '\0';
  mqttBlockedByBase = true;
  gotPing = false;
  pingDeadlineMs = 0;
  isMqttServiceConnected = false;
  digitalWrite(LED_MQTT_CONNECTED, LOW);
  pendingMqttDisconnect = true;
  wifiCasePtr = 15;
  pendingApplyUnpair = true;
  PrintDebug(String("Unpair requested: ") + (reason ? reason : ""),
             PRINT_GENERAL_DEBUG);
}

static void applyPendingUnpair() {
  if (!pendingApplyUnpair) {
    return;
  }
  // Must save WHILE pendingApplyUnpair is still true — saveSettingsToFlash()
  // otherwise restores monDocId from NVS when RAM is empty, so the unit
  // stays "paired", never enters CASE_PAIR, and keeps bouncing / beeping.
  settingsMonDocId[0] = '\0';
  settingsUserDocId[0] = '\0';
  androidPaired = false;
  saveSettingsToFlash();
  deleteWifiCredFromFlash();
  pendingMqttDisconnect = true;
  isWifiConnected = false;
  isMqttServiceConnected = false;
  WiFi.disconnect(true);
  digitalWrite(LED_WIFI_CONNECTED, LOW);
  digitalWrite(LED_MQTT_CONNECTED, LOW);
  pendingApplyUnpair = false;
  notPairedWarnBeeped = false;
  manualPairMode = false;
  pairTimeoutArmed = false; // UNPAIR pair mode — no PAIR_TIMEOUT
  // True before CASE_PAIR runs so MQTT #DISCOVER is not ignored in the gap
  // while loop() has not entered case 10 yet.
  isPairing = true;
  pairHadPriorLink = false;
  pairBackupMonDocId[0] = '\0';
  pairBackupUserDocId[0] = '\0';
  clearWifiCredsOnPairFail = true; // still no creds until Base pushes wificred
  bt_StartAdvertising(true); // unpaired — advertise for Base / Scan pair
  // Re-init can race after case 10 already drew — redraw Pairing… in loop()
  pendingLcdReinit = true;
  pendingUnpairLcd = true;
  buzzerOn(2, 80, 60);
  // Enter pair mode directly (case 10 shows Pairing… + device id)
  subCasePtr = SUB_CASE_NONE;
  mainCasePtr = CASE_PAIR;
}

static void applyPendingPairOk() {
  if (!pendingApplyPairOk) {
    return;
  }
  pendingApplyPairOk = false;
  strlcpy(settingsMonDocId, pendingPairMonDocId, sizeof(settingsMonDocId));
  strlcpy(settingsUserDocId, pendingPairUserDocId, sizeof(settingsUserDocId));
  if (pendingPairIotType[0]) {
    strlcpy(settingsIotType, pendingPairIotType, sizeof(settingsIotType));
  } else if (!settingsIotType[0]) {
    strlcpy(settingsIotType, IOT_TYPE_WHEEL, sizeof(settingsIotType));
  }
  androidPaired = true;
  isPairing = false;
  startPairing = false;
  pairTimeoutArmed = false;
  mqttBlockedByBase = false;
  pendingMqttSendSync = true;
  if (wifiCasePtr == 15 && !ssid.isEmpty() && !password.isEmpty()) {
    wifiCasePtr = 3;
  }
  saveSettingsToFlash();
  bt_StopAdvertising(); // paired — no advert; keep existing Base link if any
  pendingLcdReinit = true;
  pendingPairOkLcd = true;
  buzzerOn(1, 200, 0);
  startTimout(DISPLAY_TIMEOUT);
  mainCasePtr = CASE_DISPLAY_RETURN_HOME;
  PrintDebug(String("BLE pair:ok applied mon=") + settingsMonDocId +
                 " user=" + settingsUserDocId,
             PRINT_GENERAL_DEBUG);
}

void readSettingsFromFlash() {
  prefs.begin(FLASH_SETTINGS, true); // read-only

  prefs.getString(FLASH_SET_IOT_NAME, settingsIotName, sizeof(settingsIotName));
  prefs.getString(FLASH_SET_IOT_TYPE, settingsIotType, sizeof(settingsIotType));
  prefs.getString(FLASH_SET_MONITOR_DOC_ID, settingsMonDocId,
                  sizeof(settingsMonDocId));
  prefs.getString(FLASH_SET_USER_DOC_ID, settingsUserDocId,
                  sizeof(settingsUserDocId));
  settingsTicksPerMeter = prefs.getFloat(FLASH_SET_TICKS_PER_M, 0.0f);
  if (settingsTicksPerMeter < 0.1f) {
    settingsTicksPerMeter = (float)prefs.getInt(FLASH_SET_TICKS_PER_M, 20);
  }
  if (settingsTicksPerMeter < 0.1f) {
    settingsTicksPerMeter = 20.0f;
  }

  PrintDebug(String("From FLASH -  ") + FLASH_SET_IOT_NAME + String(": ") +
                 settingsIotName + ", " + FLASH_SET_IOT_TYPE + String(": ") +
                 settingsIotType + ", " + FLASH_SET_USER_DOC_ID + String(": ") +
                 settingsUserDocId + ", " + FLASH_SET_MONITOR_DOC_ID +
                 String(": ") + settingsMonDocId,
             PRINT_FLASH_DEBUG);

  // Already paired if monitor settings were saved previously
  androidPaired = (settingsMonDocId[0] != '\0');
  if (!androidPaired) {
    mqttBlockedByBase = true;
    isMqttServiceConnected = false;
  }

  prefs.end();
}
void saveWifiCredToFlash(String ssid, String password, String ip, String mqttUser, String mqttPassword) {
  PrintDebug("Writing WIFI Cred", PRINT_FLASH_DEBUG);

  prefs.begin(FLASH_WIFI_CRED, false);
  prefs.putString(FLASH_WIFI_SSID, ssid.c_str());
  prefs.putString(FLASH_WIFI_PASSWORD, password.c_str());
  prefs.putString(FLASH_WIFI_IP, ip.c_str());
  prefs.putString(FLASH_MQTT_USER, mqttUser.c_str());
  prefs.putString(FLASH_MQTT_PASSWORD, mqttPassword.c_str());
  prefs.end();

  PrintDebug(String("Save WIFI Cred to FLASH -  ") + FLASH_WIFI_SSID +
                 String(": ") + ssid + ", " + FLASH_WIFI_PASSWORD +
                 String(": ") + password + ", " + FLASH_WIFI_IP + String(": ") +  ip + ", " + FLASH_MQTT_USER + 
                 String(": ") + mqttUser + ", " + FLASH_MQTT_PASSWORD + String(": ") + mqttPassword,
             PRINT_FLASH_DEBUG);
}
void deleteWifiCredFromFlash() {
  PrintDebug("Deleting WIFI Cred from FLASH", PRINT_FLASH_DEBUG);

  prefs.begin(FLASH_WIFI_CRED, false);
  prefs.clear();
  prefs.end();

  ssid = "";
  password = "";
  mqttUser = "";
  mqttPassword = "";
  serverIP[0] = '\0';
  gotWifiCredentials = false;

  PrintDebug("WIFI Cred deleted", PRINT_FLASH_DEBUG);
}
void deleteSettingsFromFlash() {
  PrintDebug("Deleting Settings from FLASH", PRINT_FLASH_DEBUG);

  prefs.begin(FLASH_SETTINGS, false);
  prefs.clear();
  prefs.end();

  settingsIotType[0] = '\0';
  settingsIotName[0] = '\0';
  settingsUserDocId[0] = '\0';
  settingsMonDocId[0] = '\0';
  settingsTicksPerMeter = 20.0f;
  androidPaired = false;

  PrintDebug("Settings deleted", PRINT_FLASH_DEBUG);
}
void deleteOperatorsData() {
  PrintDebug("Deleting Operators data", PRINT_FLASH_DEBUG);

  if (LittleFS.exists(OPERATORS_FILE)) {
    LittleFS.remove(OPERATORS_FILE);
  }
  if (LittleFS.exists(OPERATOR_VER_FILE)) {
    LittleFS.remove(OPERATOR_VER_FILE);
  }
  if (LittleFS.exists(OPERATORS_JSON_FILE)) {
    LittleFS.remove(OPERATORS_JSON_FILE);
  }
  if (LittleFS.exists(BT_OPS_TEMP_FILE)) {
    LittleFS.remove(BT_OPS_TEMP_FILE);
  }

  userCount = 0;
  maxUsersReached = false;
  memset(users, 0, sizeof(users));
  pendingOperatorsUpdate = false;
  pendingBtOpsOkNotify = false;
  btOpsReset(false);

  PrintDebug("Operators data deleted", PRINT_FLASH_DEBUG);
}
void factoryReset() {
  PrintDebug("FACTORY RESET starting", PRINT_GENERAL_DEBUG);

  // Disconnect network — MQTT client only from wifi task; drop WiFi here
  pendingMqttDisconnect = true;
  isWifiConnected = false;
  isMqttServiceConnected = false;
  isBluetoothConnected = false;
  WiFi.disconnect(true);

  // Preferences (NVS)
  deleteWifiCredFromFlash();
  deleteSettingsFromFlash();

  // Clear any leftover readings namespace if present
  prefs.begin(FLASH_READINGS_KEY, false);
  prefs.clear();
  prefs.end();

  // LittleFS files
  deleteIotDataFile();
  deleteSessionNrFile();
  deleteOperatorsData();

  // Runtime / pairing / session state
  androidPaired = false;
  androidConnected = false;
  isSessionOpen = false;
  isCalibrating = false;
  hasNewCalibrateValue = false;
  isPairing = false;
  isRunningLive = false;
  connectedDeviceId = "";
  wheelTicksCount = 0;
  wheelDistance = 0;
  oldDistance = 0;
  oldWheelTicksCount = 0;
  lastLiveMqttTicks = 0;
  lastLiveMqttDistance = 0;
  memset(&currentIotDataWheel, 0, sizeof(currentIotDataWheel));
  memset(lastTagCode, 0, sizeof(lastTagCode));
  tagPresented = false;

  PrintDebug("FACTORY RESET complete — rebooting", PRINT_GENERAL_DEBUG);
  digitalWrite(LED_MQTT_CONNECTED, LOW);
}
void readWifiCredFromFlash() {
  try {
    PrintDebug("Reading WIFI Cred", PRINT_FLASH_DEBUG);

    prefs.begin(FLASH_WIFI_CRED, true);
    String newSsid = prefs.getString(FLASH_WIFI_SSID, "");
    String newPassword = prefs.getString(FLASH_WIFI_PASSWORD, "");
    String ip = prefs.getString(FLASH_WIFI_IP, "");
    String newMqttUser = prefs.getString(FLASH_MQTT_USER, "");
    String newMqttPassword = prefs.getString(FLASH_MQTT_PASSWORD, "");  
    prefs.end();

    if (!newMqttUser.isEmpty()) {
      mqttUser = newMqttUser;
    }
    if (!newMqttPassword.isEmpty()) {
      mqttPassword = newMqttPassword;
    }
    if (!newPassword.isEmpty()) {
      password = newPassword;
    }
    if (!newSsid.isEmpty()) {
      ssid = newSsid;
    }

    if (ip.length() > 0 && ip.length() < sizeof(serverIP)) {
      memset(serverIP, 0, sizeof(serverIP)); // clear old data
      ip.toCharArray(serverIP, sizeof(serverIP));
    }

    if(ssid.isEmpty() || password.isEmpty() || ip.isEmpty() || mqttUser.isEmpty() || mqttPassword.isEmpty()) {
      PrintDebug("WIFI Credentials are empty", PRINT_ERRORS);
      return;
    }

    gotWifiCredentials = true;
    PrintDebug(
      String("WIFI Cred (FLASH) -  ") + FLASH_WIFI_SSID + String(": ") + newSsid + ", " + FLASH_WIFI_PASSWORD +
                   String(": ") + newPassword + ", " + FLASH_WIFI_IP +
                   String(": ") + ip + ", " + FLASH_MQTT_USER + String(": ") + newMqttUser,
             PRINT_CREDENTIALS_DEBUG);

   
  } catch (const std::exception &e) {
    PrintDebug(String("readWifiCredFromFlash(): ") + e.what(), PRINT_ERRORS);
    return;
  }
}
bool mqttBrokerOnLocalSubnet() {
  if (serverIP[0] == '\0' || WiFi.status() != WL_CONNECTED) {
    return false;
  }
  IPAddress local = WiFi.localIP();
  IPAddress broker;
  if (!broker.fromString(serverIP)) {
    return false;
  }
  // Phone hotspots are typically /24 — broker must be on same LAN as us
  return local[0] == broker[0] && local[1] == broker[1] && local[2] == broker[2];
}

// Read/Write File (Session Number)
void writeSessionNrToFile(const char *session ) {
  File f = LittleFS.open(SESSION_NR_FILE, "w");
  f.print(session);
  f.close();
  PrintDebug("Saved Session Nr to file:" + String(session), PRINT_FLASH_DEBUG);
}
String readSessionNrFromFile() {
  if (LittleFS.exists(SESSION_NR_FILE)) {
    File f = LittleFS.open(SESSION_NR_FILE, "r");
    String session = "0";

    if (f.available()) {
      session = f.readString();
    }

    f.close();
    PrintDebug("Read Session Nr from file:" + String(session), PRINT_FLASH_DEBUG);
    return session;
  }

  return "0";
}
void deleteSessionNrFile() {
  if (LittleFS.exists(SESSION_NR_FILE)) {
    LittleFS.remove(SESSION_NR_FILE);
    PrintDebug("Deleted Session Nr file", PRINT_FLASH_DEBUG);
  }
}

// Read/Write File (Operators)
void loadOperatorsFromJsonArray(JsonArray operatorsArray) {
  userCount = 0;
  for (JsonVariant v : operatorsArray) {
    if (userCount >= MAX_USERS) {
      maxUsersReached = true;
      break;
    }

    String s_fullName;
    String s_access;
    String s_docId;
    const char *tag = nullptr;

    if (v.is<JsonObject>()) {
      JsonObject opObj = v.as<JsonObject>();

      const char *firstName = opObj[JSON_OPERATOR_NAME];
      const char *surname = opObj[JSON_OPERATOR_SURNAME];
      const char *access = opObj[JSON_OPERATOR_ACCESS_LEVEL];
      const char *docId = opObj[JSON_DOC_ID];
      tag = opObj[JSON_OPERATOR_TAG_ID];

      if (firstName) {
        s_fullName = String(firstName);

        if (surname && strlen(surname) > 0) {
          s_fullName += " ";
          s_fullName += surname;
        }

        if (strlen(s_fullName.c_str()) > 29) {
          s_fullName = s_fullName.substring(0, 29);
        }
      }

      if (access) {
        s_access = String(access);

        if (s_access.length() > 29) {
          s_access = s_access.substring(0, 29);
        }
      }

      if (docId) {
        s_docId = String(docId);
      }
    } 
    else if (v.is<const char *>()) {
      tag = v.as<const char *>();
    }

    if (!tag)
      continue;

      // Tag
    if (!parseTagString(tag, users[userCount].tag)) {
      PrintDebug(String("Invalid operator tag: ") + tag, PRINT_ERRORS);
      continue;
    }

    // Full Name
    if (s_fullName.length() > 0) {
      strncpy(users[userCount].name, s_fullName.c_str(), sizeof(users[userCount].name) - 1);
      users[userCount].name[sizeof(users[userCount].name) - 1] = '\0';
    } 
    else {
      users[userCount].name[0] = '\0';
    }

    // Access Level
    if (s_access.length() > 0) {
      strncpy(users[userCount].accessLevel, s_access.c_str(), sizeof(users[userCount].accessLevel) - 1);
      users[userCount].accessLevel[sizeof(users[userCount].accessLevel) - 1] = '\0';
    } 
    else {
      users[userCount].accessLevel[0] = '\0';
    }

    // DocID
    if (s_docId.length() > 0) {
      strncpy(users[userCount].docId, s_docId.c_str(), sizeof(users[userCount].docId) - 1);
      users[userCount].docId[sizeof(users[userCount].docId) - 1] = '\0';
    } 
    else {
      users[userCount].docId[0] = '\0';
    }

    userCount++;
  }
}
void queueOperatorsUpdate(JsonArray operatorsArray) {
  File f = LittleFS.open(OPERATORS_JSON_FILE, "w");
  if (!f) {
    PrintDebug("Failed to queue operators JSON", PRINT_ERRORS);
    return;
  }

  if (serializeJson(operatorsArray, f) == 0) {
    f.close();
    LittleFS.remove(OPERATORS_JSON_FILE);
    PrintDebug("Failed to serialize operators JSON", PRINT_ERRORS);
    return;
  }

  f.close();
  pendingOperatorsUpdate = true;
}
void processPendingOperatorsUpdate() {
  pendingOperatorsUpdate = false;

  if (!LittleFS.exists(OPERATORS_JSON_FILE)) {
    return;
  }

  File f = LittleFS.open(OPERATORS_JSON_FILE, "r");
  if (!f) {
    PrintDebug("Failed to open queued operators JSON", PRINT_ERRORS);
    return;
  }

  const size_t fileSize = f.size();
  if (fileSize == 0 || fileSize > MAX_OPERATORS_JSON_SIZE) {
    f.close();
    LittleFS.remove(OPERATORS_JSON_FILE);
    PrintDebug("Queued operators JSON invalid size", PRINT_ERRORS);
    return;
  }

  DynamicJsonDocument doc(fileSize + 256);
  const DeserializationError err = deserializeJson(doc, f);
  f.close();
  LittleFS.remove(OPERATORS_JSON_FILE);

  if (err) {
    PrintDebug(String("Queued operators JSON parse failed: ") + err.c_str(),
               PRINT_ERRORS);
    return;
  }

  JsonArray operatorsArray = doc.as<JsonArray>();
  if (operatorsArray.isNull()) {
    PrintDebug("Queued operators JSON is not an array", PRINT_ERRORS);
    return;
  }

  loadOperatorsFromJsonArray(operatorsArray);
  saveOperatorsToFile();

  // Operators done — allow queued measurements to upload soon
  pendingIotDataPush = true;
  iotDataPushAfterMs = millis() + 500UL;
}
void saveOperatorsToFile() {
  File f = LittleFS.open(OPERATORS_FILE, "w");
  for (uint16_t i = 0; i < userCount; i++) {
    f.write((uint8_t *)&users[i], sizeof(User));
  }
  f.close();

  PrintDebug(String("Saved Operators to file: ") + String(userCount) + " users",
             PRINT_GENERAL_DEBUG);
  newOperatorsRecieved = true;
}
void saveOperators(const char *operators) {

  if (operators && strlen(operators) > 0) {
    DynamicJsonDocument doc(strlen(operators) + 256);
    DeserializationError err = deserializeJson(doc, operators);
    if (err) {
      PrintDebug(String("Invalid operators JSON: ") + err.c_str(),
                 PRINT_ERRORS);
      return;
    }

    JsonArray operatorsArray = doc.as<JsonArray>();
    if (operatorsArray.isNull() && doc.is<JsonObject>()) {
      operatorsArray = doc[JSON_OPERATORS_LIST].as<JsonArray>();
    }
    if (operatorsArray.isNull()) {
      PrintDebug("Operators JSON is not an array", PRINT_ERRORS);
      return;
    }

    loadOperatorsFromJsonArray(operatorsArray);
    saveOperatorsToFile();
  }
}
void readOperatorsFromFile() {
  try {
    if (!LittleFS.exists(OPERATORS_FILE)) {
      PrintDebug("Operators file does not exist", PRINT_ERRORS);
      return;
    }

    File f = LittleFS.open(OPERATORS_FILE, "r");
    userCount = 0;

    while (f.available() && userCount < MAX_USERS) {
      f.read((uint8_t *)&users[userCount], sizeof(User));
      userCount++;
    }

    f.close();

    if (PRINT_FLASH_DEBUG) {
      printf("Read Operators(%i) from file\n", userCount);

      for (int i = 0; i < userCount; i++) {
        printf("User %i: %s, Tag: %s, Access: %s\n", 
          i, 
          users[i].name, 
          tagToString(users[i].tag).c_str(), 
          users[i].accessLevel
        );
      }
    }

  } catch (const std::exception &e) {
    PrintDebug(String("readOperatorsFromFile(): ") + e.what(), PRINT_ERRORS);
    return;
  }
}
void saveOperatorVerToFile(const char *ver) {
  File f = LittleFS.open(OPERATOR_VER_FILE, "w");
  f.print(ver);
  f.close();
  printf("Saved Operator Version to file: %s \n", ver);
}
String readOperatorVerFile() {
  if (LittleFS.exists(OPERATOR_VER_FILE)) {
    File f = LittleFS.open(OPERATOR_VER_FILE, "r");
    String ver = "0";

    if (f.available()) {
      ver = f.readString();
    }

    f.close();
    printf("Read Operator Version from file: %s \n", ver.c_str());
    return ver;
  }

  return "0";
}

// Read / Write File (IotData)
void writeIotDataToFile(IotData_Wheel iotdata) {
  Serial.println("writeIotDataToFile");

  if (!LittleFS.begin()) {
    Serial.println("LittleFS mount failed");
    return;
  }

  File file = LittleFS.open(IOTDATA_FILE, FILE_APPEND);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return;
  }

  const size_t written = file.write(reinterpret_cast<const uint8_t *>(&iotdata), sizeof(iotdata));
  
  if (written == sizeof(iotdata)) {
    Serial.printf("Measure written successfully");
    if (iotDataCount < MAX_MEASURE) {
      iotDataWheel[iotDataCount++] = iotdata;
    }
  } else {
    Serial.println("Measure write failed");
  }

  file.close();
}
void readIotDataFile() {
  resetIotData();

  if(!LittleFS.exists(IOTDATA_FILE)) {
      return;
  }

  File file = LittleFS.open(IOTDATA_FILE, FILE_READ);
  if (!file) {
    Serial.println("Failed to open file");
    return;
  }

  while (file.available() && iotDataCount < MAX_MEASURE) {
    const size_t readLen =
        file.read(reinterpret_cast<uint8_t *>(&iotDataWheel[iotDataCount]),
                  sizeof(IotData_Wheel));
    
    if (readLen != sizeof(IotData_Wheel)) {
      break;
    }
    iotDataCount++;
  }

  file.close();

  if (PRINT_FLASH_DEBUG) {
    Serial.printf("Loaded %u iotData\n", static_cast<unsigned int>(iotDataCount));

    for (int i = 0; i < iotDataCount; i++) {
      printf("IOT%i: Operator: %s, Supervisor: %s, UserId: %s, MonId: %s, GPS: %s, Distance: %f, Lines: %i, Ticks: %i, Timestamp: %s\n", 
        i, 
        iotDataWheel[i].operatorName, 
        iotDataWheel[i].supervisorName, 
        iotDataWheel[i].userDocId, 
        iotDataWheel[i].monDocId, 
        iotDataWheel[i].gpsCoord, 
        iotDataWheel[i].distance, 
        iotDataWheel[i].lines,
        iotDataWheel[i].ticks,
        iotDataWheel[i].timestamp
        
      );
    }
  }
}
void deleteIotDataFile() {
  if (LittleFS.exists(IOTDATA_FILE)) {
    LittleFS.remove(IOTDATA_FILE);
    PrintDebug("Deleted IOT Data file", PRINT_FLASH_DEBUG);
  }
  
  resetIotData();
}
void resetIotData() {
  iotDataCount = 0;
  iotDataIndex = -1;
  memset(iotDataWheel, 0, sizeof(iotDataWheel));
}

void setup() {
  setCpuFrequencyMhz(240);

#if LORA_ENABLED
  loraGpioEarlyInit();
#endif

  Serial.begin(9600);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  // Do not set Wire.setTimeOut — it made LCD draw one character at a time

  pinMode(LED_BLUETOOTH, OUTPUT);
  pinMode(LED_WIFI_CONNECTED, OUTPUT);
  pinMode(LED_MQTT_CONNECTED, OUTPUT);
  pinMode(BATTERY_VIN, INPUT);
  pinMode(CHARGE_CURRENT_IN, INPUT);
  pinMode(CHARGER_DETECT, INPUT);
  pinMode(TAG_READER, INPUT);
  pinMode(LED_CHARGE_BUSY, OUTPUT);
  pinMode(LED_CHARGE_FULL, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(SENSOR_WHEEL_1, INPUT);
  pinMode(SENSOR_WHEEL_2, INPUT);
#if KEYPAD_ENABLED
  keypadInit();
#endif

  digitalWrite(LED_CHARGE_BUSY, LOW);
  digitalWrite(LED_CHARGE_FULL, LOW);
  
  digitalWrite(BUZZER, LOW);
  
  // REMOVE
  //deleteWifiCredFromFlash();
  
  myDeviceId = getDeviceName();

  // timer 0, prescaler 80 → 1 tick = 1 µs
  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &onTimerOneSec, true);

  // 1,000,000 µs = 1 second
  timerAlarmWrite(timer, 1000000, true);
  timerAlarmDisable(timer);

  // Wheel sensor ISRs unused for counting (debounce + poll in IotTask)
  attachInterrupt(digitalPinToInterrupt(SENSOR_WHEEL_1), wheelSensor1ISR,
                  FALLING);
  attachInterrupt(digitalPinToInterrupt(SENSOR_WHEEL_2), wheelSensor2ISR,
                  FALLING);

  xTaskCreatePinnedToCore(GeneralTask, 
    "GeneralTask",      // Task name
    STACK_GENERAL_TASK, // Stack size (bytes)
    NULL,               // Parameters
    1,                  // Priority
    &GeneralTaskHandle, // Task handle
    1                   // Core 1
  );

  xTaskCreatePinnedToCore(wifiConnectTask,
    "ConnectWiFiTask",      // Task name
    STACK_WIFI_TASK,        // Stack size (bytes)
    NULL,                   // Parameters
    1,                      // Priority
    &ConnectWiFiTaskHandle, // Task handle
    1                       // Core 1
  );
  vTaskSuspend(ConnectWiFiTaskHandle);
  
  xTaskCreatePinnedToCore(IotTask, 
    "IotTask",      // Task name
    STACK_IOT_TASK, // Stack size (bytes) — lean tick path
    NULL,           // Parameters
    2,              // Above loop helpers, but do not starve keypad/WiFi
    &IotTaskHandle, // Task handle
    1               // Core 1
  );

#if LORA_ENABLED
  if (loraRadioInit()) {
    PrintDebug(String("LoRa OK ") + LORA_FREQ_MHZ + " MHz SPI", PRINT_GENERAL_DEBUG);
    xTaskCreatePinnedToCore(loraRadioTask, "LoRaTask", STACK_LORA_TASK, NULL, 1,
                            &LoRaTaskHandle, 0);
  } else {
    PrintDebug("LoRa init failed (SPI/pins/freq?)", PRINT_ERRORS);
  }
#endif

  // vTaskResume(GeneralTaskHandle);
  // vTaskResume(IotTaskHandle);

  memset(&currentIotDataWheel, 0, sizeof(currentIotDataWheel));
 
  // Mount NVS Flash for users
  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed");
  }

  wifiCasePtr = 0;
  mainCasePtr = 0;

  lcd_i2c.init(); // initialize the lcd
  lcd_i2c.backlight();
  lcdBacklightIsOn = true;
  lcdActivityMs = millis();
}
void loop() {
  vTaskDelay(1 / portTICK_PERIOD_MS);

  static bool stackReportDone = false;
  static unsigned long stackReportAtMs = 0;
  if (!stackReportDone) {
    if (stackReportAtMs == 0) {
      stackReportAtMs = millis() + 15000UL;
    } else if ((long)(millis() - stackReportAtMs) >= 0) {
      stackReportDone = true;
      reportTaskStacks("loop ~15s");
    }
  }

  // BLE pair/unpair can leave the PCF8574 in a bad state — I2C only from loop()
  if (pendingLcdReinit) {
    pendingLcdReinit = false;
    lcdReinit();
    if (!batteryPowerSaveActive) {
      lcd_i2c.backlight();
      lcdBacklightIsOn = true;
    }
  }
  // Must redraw AFTER reinit: case 10 may have written, then reinit cleared it
  // while already in case 11 (which does not refresh the LCD).
  if (pendingUnpairLcd) {
    pendingUnpairLcd = false;
    lcdWrite("Pairing...p", myDeviceId.c_str());
  }
  if (pendingPairOkLcd) {
    pendingPairOkLcd = false;
    lcdWrite("Connected!", "");
  }
  if (SHOW_CHARGER_CALIBRATION && pendingChargeCalLcdRefresh) {
    pendingChargeCalLcdRefresh = false;
    char calL2[17];
    chargeCalFormatLine2(calL2, sizeof(calL2));
    if (lcdLine1[0] != '\0' && lcdShowMeasureCnt) {
      lcdWrite(lcdLine1, lcdLine2, true);
    } else if (lcdLine1[0] != '\0') {
      lcdPrintRow(0, lcdLine1);
      lcdPrintRow(1, calL2);
    } else {
      lcdPrintRow(0, "Batt cal");
      lcdPrintRow(1, calL2);
    }
    lcdHasContent = true;
  }

  // Battery power-save LCD work must run here (same context as other lcdWrite)
  if (pendingBatteryLcdSleep) {
    pendingBatteryLcdSleep = false;
    lcdReinit();
    lcd_i2c.noBacklight();
    lcdBacklightIsOn = false;
  }
  if (pendingBatteryLcdWake) {
    pendingBatteryLcdWake = false;
    lcdReinit();
    lcd_i2c.backlight();
    lcdBacklightIsOn = true;
    lcdActivityMs = millis();
    mainCasePtr = CASE_HOME; // redraw Ready / No Session
  }

  // Idle backlight wake (button / wheel) — I2C only from loop
  if (pendingLcdBacklightOn) {
    pendingLcdBacklightOn = false;
    if (!batteryPowerSaveActive) {
      lcd_i2c.backlight();
      lcdBacklightIsOn = true;
    }
  }
  if (pendingWheelLcdActivity) {
    pendingWheelLcdActivity = false;
    noteLcdActivity();
  }

  // Dim after 5 min with no wheel movement or key press
  if (!batteryLow && !batteryPowerSaveActive && lcdBacklightIsOn &&
      (millis() - lcdActivityMs) >= LCD_IDLE_BACKLIGHT_MS) {
    lcd_i2c.noBacklight();
    lcdBacklightIsOn = false;
  }

  if (calibrationCompleteUiPending) {
    calibrationCompleteUiPending = false;
    isCalibrating = false;
    lcdWrite("Calibrated", "");
    buzzerOn(1, 200, 0);
    startTimout(DISPLAY_TIMEOUT);
    mainCasePtr = CASE_DISPLAY_RETURN_HOME;
  }

  if (syncSettingsUiPending) {
    syncSettingsUiPending = false;
    if (newSettingsRecieved) {
      newSettingsRecieved = false;
      saveSettingsToFlash();
    }
    lcdWrite("Sync DONE", "");
    buzzerOn(1, 200, 0);
    startTimout(DISPLAY_TIMEOUT);
    mainCasePtr = CASE_DISPLAY_RETURN_HOME;
  }

  // Soft battery alarm — show message, then return to previous screen
  if (pendingBatteryAlarm && !isChargerPlugged() &&
      mainCasePtr != CASE_BATTERY_ALARM && mainCasePtr != CASE_BATTERY_LOW) {
    pendingBatteryAlarm = false;
    if (batteryLowAlarmRepeatCount < BAT_LOW_ALARM_REPEAT) {
      batteryLowAlarmRepeatCount++;
      mainCasePtrBeforeBatteryAlarm = mainCasePtr;
      strlcpy(lcdLine1BeforeAlarm, lcdLine1, sizeof(lcdLine1BeforeAlarm));
      strlcpy(lcdLine2BeforeAlarm, lcdLine2, sizeof(lcdLine2BeforeAlarm));
      lcdShowMeasureCntBeforeAlarm = lcdShowMeasureCnt;
      buzzerOn(1, 250, 0);
      lcd_i2c.backlight();
      lcdWrite("Battery Low", "", true);
      // Dedicated deadline — do not steal startTimout() from pairing / UI
      batteryAlarmDeadlineMs = millis() + (DISPLAY_TIMEOUT * 1000UL);
      if (batteryLowAlarmRepeatCount < BAT_LOW_ALARM_REPEAT) {
        batteryAlarmNextBeepMs = millis() + BAT_LOW_ALARM_INTERVAL_MS;
      } else {
        batteryAlarmNextBeepMs = 0; // done alerting this low-battery episode
      }
      mainCasePtr = CASE_BATTERY_ALARM;
    }
  }

  // While still below BAT_LOW_ALARM: repeat beep + LCD until BAT_LOW_ALARM_REPEAT
  if (batteryAlarmLatched && !isChargerPlugged() && !batteryLow &&
      !batteryPowerSaveActive && batteryLevel < BAT_LOW_ALARM &&
      mainCasePtr != CASE_BATTERY_ALARM &&
      !pendingBatteryAlarm && batteryAlarmNextBeepMs != 0 &&
      batteryLowAlarmRepeatCount < BAT_LOW_ALARM_REPEAT &&
      (long)(millis() - batteryAlarmNextBeepMs) >= 0) {
    pendingBatteryAlarm = true;
  }

  switch (mainCasePtr) {

  // Splash
  case 0: {
    switch (subCasePtr) {
      case 0: {
        // One-time boot init
        readOperatorsFromFile();
        readIotDataFile();
        readSettingsFromFlash();
        vTaskResume(ConnectWiFiTaskHandle);

        // Device ID on line 1 (full 16 cols; line2 would be truncated by bat %)
        lcdWrite(myDeviceId, VERSION);
        startTimout(5);
        subCasePtr = 1;
      } break;

      case 1: {
        if (timeoutFlag) {
          timeoutFlag = false;
          lcdWrite("Connecting...", "");
          startTimout(DISPLAY_TIMEOUT);
          subCasePtr = SUB_CASE_NONE;
          mainCasePtr++;
        }
      } break;

      default:
        subCasePtr = 0;
        break;
    }
  } break;

  case 1: {
    if (timeoutFlag) {
      timeoutFlag = false;
      mainCasePtr++; 
    }
  } break;

  // Ready
  case 2: {
    if (!isUnitPaired()) {
      lcdWrite("Pairing...", myDeviceId.c_str(), true);
      startPairing = true;
      if (!notPairedWarnBeeped) {
        notPairedWarnBeeped = true;
        buzzerOn(2, 150, 100);
      }
    } else if (!hasOperatorTags()) {
      lcdWrite("No Tags", "Present tag", true);
      if (!noTagsWarnBeeped) {
        noTagsWarnBeeped = true;
        buzzerOn(2, 150, 100);
      }
    } else if (isSessionOpen) {
      lcdWrite(
        "Ready", 
        "(Start,End)", 
        true
      );
    } 
    else {
      lcdWrite(
        "No Session", 
        "(Open)", 
        true
      );
    }

    oldDistance = 0;
    wheelDistance = 0;
    oldWheelTicksCount = 0;
    isRunningLive = false;
    startKeyPressed = false;
    stopKeyPressed = false;
    openKeyPressed  = false;
    closeKeyPressed = false;
    backKeyPressed = false;
    enterKeyPressed = false; 
    mainCasePtr++;
    subCasePtr = SUB_CASE_NONE;
  } break;

  // Home (Idle) ----------------------------------------------
  case 3: {
   
    // Factory Reset
    if (startFactoryReset) {
      startFactoryReset = false;
      mainCasePtr = CASE_FACTORY_RESET;
      subCasePtr = SUB_CASE_NONE;
      break;
    }

    // Battery Low
    if(batteryLow){
      applyBatteryPowerSave();
      // Brief warning — loop() may still be applying lcd sleep; force wake text
      pendingBatteryLcdSleep = false;
      lcdReinit();
      lcd_i2c.backlight();
      lcdWrite("Battery Low", String(batteryLevel) + "%");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr = CASE_BATTERY_LOW;
      break;
    }

    // Not paired — auto Pairing… for app Scan (MQTT stays blocked until
    // pair:ok or a fresh BLE wificred from Base).
    if (!isUnitPaired()) {
      if (startFactoryReset) {
        startFactoryReset = false;
        mainCasePtr = CASE_FACTORY_RESET;
        subCasePtr = SUB_CASE_NONE;
        break;
      }
      startPairing = false;
      androidPaired = false;
      mainCasePtr = CASE_PAIR;
      break;
    }

    // Paired but no tags yet — warn on home; allow tag reads so tags can be
    // reported to the base (#TAG_DATA) and synced back as operators.
    if (!hasOperatorTags()) {
      // if (startPairing) {
      //   startPairing = false;
      //   androidPaired = false;
      //   mainCasePtr = CASE_PAIR;
      //   break;
      // }
      if (startFactoryReset) {
        startFactoryReset = false;
        mainCasePtr = CASE_FACTORY_RESET;
        subCasePtr = SUB_CASE_NONE;
        break;
      }
      if (tagPresented && !isSessionOpen) {
        tagPresented = false;
        mainCasePtr = CASE_TAG_PRESENTED;
        break;
      }
      startKeyPressed = false;
      stopKeyPressed = false;
      openKeyPressed = false;
      closeKeyPressed = false;
      enterKeyPressed = false;
      calibrationMode = false;
      androidConnected = false;
      if (newBatReadingAvailable) {
        newBatReadingAvailable = false;
        lcdRefresh();
      }
      break;
    }

    // start Key Pressed
     if (startKeyPressed) {
      startKeyPressed = false;
      
      if(isSessionOpen){
        // Clear any stale ticks; real count starts when operator tag is presented
        resetWheelTickCounters();
        wheelDistance = 0;
        oldDistance = 0;
        oldWheelTicksCount = 0;
        resetWheelPulseState();
        mainCasePtr = CASE_START_WHEEL;
        subCasePtr = 0;
        break;
      }
    }

    // Pair mode (must run before stopKeyPressed clears/breaks)
    if (startPairing) {
      startPairing = false;
      androidPaired = false;
      mainCasePtr = CASE_PAIR;
      break;
    }

    // stop Key Pressed
    if (stopKeyPressed) {
      stopKeyPressed = false;
      //if(sessionOpen) subCasePtr = 0;
      break;
    }

    // Start Session Key Pressed
    if (openKeyPressed) {
      openKeyPressed = false;
      if(!isSessionOpen){
       mainCasePtr = CASE_OPEN_SESSION;
      }
    }

    // Stop Session Key Pressed
    if (closeKeyPressed) {
      closeKeyPressed = false;
      if(isSessionOpen){
        mainCasePtr = CASE_CLOSE_SESSION;
      }
    }

    // New Battery Reading
    if(newBatReadingAvailable){
      newBatReadingAvailable = false;
      lcdRefresh();
    }
    
    
    // Calibration Mode
    if (calibrationMode) {
      calibrationMode = false;
      mainCasePtr = CASE_CALIBRATE;
      break;
    }

    // Live Monitor Data
    if (androidConnected) {
      mainCasePtr = CASE_LIVE_WHEEL_DATA;
      break;
    }

    // New Settings Recieved
    if (newSettingsRecieved) {
      newSettingsRecieved = false;
      saveSettingsToFlash();
      lcdWrite("Settings Saved", "");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr = CASE_DISPLAY_RETURN_HOME;
    }

    // IOT Type Error
    if (iotTypeError) {
      iotTypeError = false;
      lcdWrite("IOT Type Mismatch", "");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr = CASE_DISPLAY_RETURN_HOME;
    }

    // New Operators Recieved
    if (newOperatorsRecieved) {
      newOperatorsRecieved = false;
      noTagsWarnBeeped = false;
      notPairedWarnBeeped = false;
      buzzerOn(1,500,0);
      
      lcdWrite("New Tags", "");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr = CASE_DISPLAY_RETURN_HOME;
    }

    // tag Presented
    if (tagPresented && !isSessionOpen) {
      tagPresented = false;
      mainCasePtr = CASE_TAG_PRESENTED;
      PrintDebug("CasePtr: " + String(mainCasePtr), PRINT_GENERAL_DEBUG);
      break;
    }

    // New IOT Data Pushed
    if (newIotDataPushed) {
      newIotDataPushed = false;
      readIotDataFile();
      lcdWrite("Cloud Sync", "DONE");
      startTimout(DISPLAY_TIMEOUT);
      buzzerOn(2, 100, 100);
      mainCasePtr++;
    }

    // Pushing IOT Data...
    if (isPushingIotData) {
      isPushingIotData = false;
      buzzerOn(1, 100, 100);
      lcdWrite("Cloud Sync", "Busy ...");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr++;
    }

    // Pushing IOT Data (Timeout)
    if (isPushingIotDataTimeout) {
      isPushingIotDataTimeout = false;
      lcdWrite("TIMEOUT", "");
      startTimout(DISPLAY_TIMEOUT);
      buzzerOn(1, 3000, 0);
      mainCasePtr++;
    }

    // Max User Reached - TO DO _ FINISH THIS CODE
    if (maxUsersReached) {
      maxUsersReached = false;
      lcdWrite("Max Users Reached", "");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr = CASE_DISPLAY_RETURN_HOME;
    }

    // Wifi Status
    if (WiFi.status() == WL_CONNECTED) {
      isWifiConnected = true;
    } 
    else {
      isWifiConnected = false;
      isMqttServiceConnected = false;
    }
  } break;

  // Display Delay - Return Home
  case 4: {
    if (timeoutFlag) {
      timeoutFlag = false;
      mainCasePtr = 2;
    }
  } break;

  // (Pairing) Start ----------------------------------------
  // Prefer a fresh Bluetooth credential push (base SSID/MQTT may have changed).
  // If none arrives within a short grace period and flash already has creds,
  // continue with stored WiFi/MQTT so re-pair is not stuck on "BT Creds...".
  // Phases (subCasePtr):
  //   0 = wait BT credentials (or stored-cred fallback)
  //   1 = wait WiFi
  //   2 = wait MQTT / base ping
  //   3 = wait #FOUND_MONITOR
  case 10: {
    // App already finished pair over BLE (pair:ok) — do not wipe monDocId.
    if ((settingsMonDocId[0] != '\0' && androidPaired) || pendingApplyPairOk) {
      isPairing = false;
      startPairing = false;
      pairTimeoutArmed = false;
      lcdWrite("Connected!", "");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      break;
    }

    isPairing = true;
    androidPaired = false;
    btWifiOkNotified = false;
    isMqttServiceConnected = false;
    pairBtCredsWaitStartMs = millis();
    // Remember prior pair link — restore on cancel/timeout so "Not Paired"
    // is not shown after a cancelled re-pair attempt.
    pairHadPriorLink = (settingsMonDocId[0] != '\0');
    strlcpy(pairBackupMonDocId, settingsMonDocId, sizeof(pairBackupMonDocId));
    strlcpy(pairBackupUserDocId, settingsUserDocId, sizeof(pairBackupUserDocId));
    // Keep monDocId in RAM/flash during Pairing… Auto pair:ok must survive
    // a power cycle. Stale ids are overwritten by pair:ok / #FOUND_MONITOR.
    // Only wipe WiFi on fail if this was a first pair (no stored creds yet)
    clearWifiCredsOnPairFail = ssid.isEmpty() || password.isEmpty();
    btnPairPressed = false;
    stopKeyPressed = false;
    backKeyPressed = false;
    digitalWrite(LED_MQTT_CONNECTED, LOW);

    // Timeout only for manual STOP×5 pair — UNPAIR / auto stay until app links
    if (pairTimeoutArmed) {
      startTimout(PAIR_TIMEOUT);
    } else {
      timerAlarmDisable(timer);
      timeoutFlag = false;
    }

    // Ensure BLE is advertising so base can push credentials
    bt_StartAdvertising();
    bt_NotifyStatus(CMD_BT_IDLE);
    delay(50);
    bt_NotifyStatus(CMD_BT_PAIRING);
    lastPairingNotifyMs = millis();

    // Have WiFi/MQTT creds (red LED path): join MQTT so classic app PAIR
    // #DISCOVER reaches us. No creds yet: wait for BLE wificred.
    const bool haveStoredCreds =
        !ssid.isEmpty() && !password.isEmpty() && serverIP[0] != '\0';
    if (haveStoredCreds) {
      mqttBlockedByBase = false;
      gotWifiCredentials = true;
      pendingMqttDisconnect = false;
      if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid) {
        wifiCasePtr = 5;
        subCasePtr = 2;
        lcdWrite("Pairing...", "MQTT...");
      } else {
        wifiCasePtr = 3;
        subCasePtr = 1;
        lcdWrite("Pairing...", "WiFi...");
      }
    } else {
      gotWifiCredentials = false;
      pendingMqttDisconnect = true;
      subCasePtr = 0;
      lcdWrite("Pairing...", myDeviceId.c_str());
    }

    mainCasePtr++;
  } break;

  // (Pairing) Wait for credentials / WiFi / MQTT / base discover
  case 11: {
    // BLE pair:ok from the app — leave pairing even with no WiFi / MQTT..3
    
    if (androidPaired && (settingsMonDocId[0] != '\0')) {
      isPairing = false;
      startPairing = false;
      pairTimeoutArmed = false;
      timerAlarmDisable(timer);
      lcdWrite("Connected!", "");
      startTimout(DISPLAY_TIMEOUT);
      mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      break;
    }

    // Factory Reset (BACK×5 while Pairing…)
    if (startFactoryReset) {
      startFactoryReset = false;
      isPairing = false;
      pairTimeoutArmed = false;
      timerAlarmDisable(timer);
      bt_NotifyStatus(CMD_BT_IDLE);
      mainCasePtr = CASE_FACTORY_RESET;
      subCasePtr = SUB_CASE_NONE;
      break;
    }

    // Cancel with STOP (BACK is reserved for factory-reset press count)
    if (btnPairPressed || stopKeyPressed) {
      btnPairPressed = false;
      stopKeyPressed = false;
      backKeyPressed = false;
      timerAlarmDisable(timer);
      isPairing = false;
      pairTimeoutArmed = false;
      bt_NotifyStatus(CMD_BT_IDLE);
      
      if (clearWifiCredsOnPairFail) {
        deleteWifiCredFromFlash();
      }
      // Restore prior pair state (enter-pair had cleared monDocId)
      if (pairHadPriorLink) {
        strlcpy(settingsMonDocId, pairBackupMonDocId, sizeof(settingsMonDocId));
        strlcpy(settingsUserDocId, pairBackupUserDocId, sizeof(settingsUserDocId));
        androidPaired = true;
        if (isMqttServiceConnected) {
          digitalWrite(LED_MQTT_CONNECTED, HIGH);
        }
        PrintDebug("User Cancelled Pairing", PRINT_GENERAL_DEBUG);
        lcdWrite("Cancelled", "");
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      } else if (settingsMonDocId[0] != '\0') {
        androidPaired = true;
        lcdWrite("Connected!", "");
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      } else {
        androidPaired = false;
        startPairing = true;
        PrintDebug("Pairing cancel — resume Scan advertise", PRINT_GENERAL_DEBUG);
        lcdWrite("Pairing...", myDeviceId.c_str());
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      }
      break;
    }

    // Timeout — only when STOP×5 armed pairTimeoutArmed
    if (timeoutFlag) {
      timeoutFlag = false;
      if (!pairTimeoutArmed) {
        break; // UNPAIR / auto Pairing… — ignore shared timer
      }
      isPairing = false;
      pairTimeoutArmed = false;
      bt_NotifyStatus(CMD_BT_IDLE);
      if (clearWifiCredsOnPairFail) {
        deleteWifiCredFromFlash();
      }
      if (pairHadPriorLink) {
        strlcpy(settingsMonDocId, pairBackupMonDocId, sizeof(settingsMonDocId));
        strlcpy(settingsUserDocId, pairBackupUserDocId, sizeof(settingsUserDocId));
        androidPaired = true;
        if (isMqttServiceConnected) {
          digitalWrite(LED_MQTT_CONNECTED, HIGH);
        }
        lcdWrite("Timeout", "");
        startTimout(DISPLAY_TIMEOUT);
        buzzerOn(1, 2000, 0);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      } else if (settingsMonDocId[0] != '\0') {
        androidPaired = true;
        lcdWrite("Connected!", "");
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      } else {
        androidPaired = false;
        PrintDebug("Pairing timeout — left manual pair mode", PRINT_GENERAL_DEBUG);
        lcdWrite("Pairing...h", myDeviceId.c_str());
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      }
      break;
    }

    // Phase 0: wait for WiFi credentials from base via Bluetooth
    if (subCasePtr == 0) {
      // Keep advertising if base dropped BLE; re-assert PAIRING until creds arrive
      if (pServer != nullptr && pServer->getConnectedCount() == 0) {
        bt_StartAdvertising();
      }
      if ((millis() - lastPairingNotifyMs) >= PAIRING_NOTIFY_RETRY_MS) {
        lastPairingNotifyMs = millis();
        if (isBluetoothConnected ||
            (pServer != nullptr && pServer->getConnectedCount() > 0)) {
          bt_NotifyStatus(CMD_BT_PAIRING);
        }
      }

      const bool haveStoredCreds =
          !ssid.isEmpty() && !password.isEmpty() && serverIP[0] != '\0';
      // Pairing with flash creds: use them so #DISCOVER can arrive on MQTT.
      unsigned long fallbackMs = PAIR_BT_CREDS_FALLBACK_MS;
      if (haveStoredCreds && WiFi.status() == WL_CONNECTED &&
          WiFi.SSID() == ssid) {
        fallbackMs = PAIR_BT_CREDS_FALLBACK_FAST_MS;
      }
      const bool allowStoredMqtt = isPairing && haveStoredCreds;
      const bool useStoredCreds =
          allowStoredMqtt && !gotWifiCredentials &&
          (long)(millis() - pairBtCredsWaitStartMs) >= (long)fallbackMs;

      if (useStoredCreds) {
        PrintDebug("Pairing: using stored WiFi/MQTT creds (no BT push)",
                   PRINT_WIFI_DEBUG);
        gotWifiCredentials = true;
      }

      if (gotWifiCredentials && haveStoredCreds) {
        PrintDebug(gotWifiCredentials && !useStoredCreds
                       ? "Pairing: got BT credentials"
                       : "Pairing: continuing with stored credentials",
                   PRINT_WIFI_DEBUG);
        if (pairTimeoutArmed) {
          startTimout(PAIR_TIMEOUT);
        }

        bool onCorrectWifi =
            (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid);

        if (onCorrectWifi) {
          // Same network — force a fresh MQTT handshake (do not leave a
          // half-finished case 5–8 from before pair started).
          gotPing = false;
          isMqttServiceConnected = false;
          wifiCasePtr = 5;
          subCasePtr = 2;
          lcdWrite("Pairing...", "MQTT...");
        } else {
          // New or different SSID/password, or not connected — full WiFi join
          isWifiConnected = false;
          isMqttServiceConnected = false;
          gotPing = false;
          wifiCasePtr = 3;
          subCasePtr = 1;
          lcdWrite("Pairing...", "WiFi...");
        }
      }
      break;
    }

    // Phase 1: wait for WiFi
    if (subCasePtr == 1) {
      if (isWifiConnected || WiFi.status() == WL_CONNECTED) {
        isWifiConnected = true;
        // Always restart MQTT handshake for pairing
        gotPing = false;
        isMqttServiceConnected = false;
        wifiCasePtr = 5;
        subCasePtr = 2;
        lcdWrite("Pairing...", "MQTT...");
      }
      break;
    }

    // Phase 2: wait for MQTT connected (+ base ping when available)
    if (subCasePtr == 2) {
      // Keep kicking handshake if WiFi task parked outside 5–9
      if (wifiCasePtr < 5 || wifiCasePtr == 15 || wifiCasePtr == 16) {
        gotPing = false;
        isMqttServiceConnected = false;
        if (wifiCasePtr == 15) {
          if (!ssid.isEmpty() && !password.isEmpty() && serverIP[0] != '\0') {
            mqttBlockedByBase = false;
            gotWifiCredentials = true;
            wifiCasePtr = 5;
          } else {
            break;
          }
        } else {
          wifiCasePtr = 5;
        }
      }

      if (isMqttServiceConnected) {
        buzzerOn(1, 500, 0);
        subCasePtr = 3;
        if(manualPairMode) {
          lcdWrite("Pairing...", "Pair in App");
        } else {
          lcdWrite("Pairing...", myDeviceId.c_str());
        }
        manualPairMode = false;

        // Fresh window for discover / FOUND_MONITOR (manual STOP×5 only)
        if (pairTimeoutArmed) {
          startTimout(PAIR_TIMEOUT);
        }
      }
      break;
    }

    // Phase 3: wait for #FOUND_MONITOR (MQTT discover already answered while isPairing)
    if (subCasePtr == 3) {
      if (androidPaired) {
        isPairing = false;
        pairTimeoutArmed = false;
        saveSettingsToFlash();
        timerAlarmDisable(timer);
        //bt_NotifyStatus(CMD_BT_IDLE);
        
        // Paired again — restore green LED if MQTT is still up
        if (isMqttServiceConnected) {
          digitalWrite(LED_MQTT_CONNECTED, HIGH);
        }

        // Ensure tags are requested even if FOUND_MONITOR sync was missed
        // (e.g. MQTT TX raced). Wifi task performs the actual #SYNC.
        if (userCount == 0) {
          pendingMqttSendSync = true;
        }

        PrintDebug("Monitor Found", PRINT_GENERAL_DEBUG);
        lcdWrite("Connected!", "");
        bt_StopAdvertising();
        buzzerOn(1, 200, 0);
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      }
      break;
    } 
  } break;

  // (Wheel) Start - Present Tag
  case 20: {
    switch (subCasePtr) {
      // Session already open — go straight to operator tag (no "Lets GO" delay)
      case 0:{
        if (isSessionOpen) {
          nrOfLanesToCut[0] = '\0';
          laneIndex = 0;
          tagPresented = false;
          mainCasePtr++;
          subCasePtr = 0;
        }
      } break;
      
      // (Open Session) Start Session
      case 2:{
          lcdWrite("Supervisor Tag", "(Back)");
          subCasePtr++;
      } break;
      
      // (Open Session) Tag / Back
      case 3:{

        if (backKeyPressed) {
          backKeyPressed = false;
          mainCasePtr = CASE_HOME;
          subCasePtr = SUB_CASE_NONE;
        }
        
        // Supervisor Tag presented
        if (tagPresented) {
          tagPresented = false;
 
          User user = getUserNameByTag(tagCode);
          
          if(user.name[0]) {
            // Found User
            strncpy(currentIotDataWheel.supervisorName, user.name,sizeof(currentIotDataWheel.supervisorName) - 1);
            strncpy(currentIotDataWheel.supervisorDocId, user.docId, sizeof(currentIotDataWheel.supervisorDocId) - 1);
            
            if(!compareString(user.accessLevel, ACCESS_LEVEL_SUPERVISOR)) {
              subCasePtr = 4;
              break;
            }
            
            isSessionOpen = true;
            subCasePtr = 6;
          } 
          else{
            subCasePtr++; // Uknown Tag
          }
        }     
      } break;  
      
      // (Open Session) Invalid Tag
      case 4:{
        lcdWrite("Invalid Tag", "");
        buzzerOn(1, 3000, 0);
        startTimout(3);
        subCasePtr++;    
      } break;
      
      // (Open Session) Back to Start
      case 5:{
        if (timeoutFlag) {
          timeoutFlag = false;
          subCasePtr = 2;    
        }
      } break;

       // (Open Session) Session Open
      case 6:{
        lcdWrite("Session Open", currentIotDataWheel.supervisorName);
        startTimout(2);
        subCasePtr++;    
      } break;
      
      // (Open Session) Proceed
      case 7:{
        if (timeoutFlag) {
          timeoutFlag = false;
          subCasePtr = 0;
          mainCasePtr++;    
        }
      } break;

      default:
        break;
    }
  } break;

  // (Wheel) Operator Tag
  case 21: {
    switch (subCasePtr)
    {
      // Operator Tag
      case 0:{
        lcdWrite("Operator Tag", "(Back)");
        subCasePtr++;
      } break;

      // Wait Tag / Back
      case 1:{

        if (backKeyPressed) {
          backKeyPressed = false;
          mainCasePtr = CASE_HOME;
          subCasePtr = SUB_CASE_NONE;
        }
        
        // Tag presented
        if (tagPresented) {
          tagPresented = false;
          User user = getUserNameByTag(tagCode);
          
          if(user.name[0]) {
            // Found User — start tick count immediately at tag present
            strncpy(currentIotDataWheel.operatorName, user.name, sizeof(currentIotDataWheel.operatorName) - 1);
            strncpy(currentIotDataWheel.operatorDocId, user.docId, sizeof(currentIotDataWheel.operatorDocId) - 1);
            resetWheelTickCounters();
            wheelDistance = 0;
            oldDistance = 0;
            oldWheelTicksCount = 0;
            resetWheelPulseState();
            PrintDebug("Measure: ticks started at operator tag", PRINT_GENERAL_DEBUG);
            subCasePtr = 4;
          } 
          else{
            subCasePtr++; // Uknown Tag
          }
        }     
      } break;  
      
      // Uknown Tag
      case 2:{
        lcdWrite("Unknown Tag", "");
        startTimout(3);
        subCasePtr++;    
      } break;
      
      // Back to Start
      case 3:{
        if (timeoutFlag) {
          timeoutFlag = false;
          subCasePtr = 0;    
        }
      } break;

       // Show Operator
      case 4:{
        lcdWrite(currentIotDataWheel.operatorName, "");
        startTimout(2);
        subCasePtr++;    
      } break;
      
      // Proceed
      case 5:{
        if (timeoutFlag) {
          timeoutFlag = false;
          subCasePtr = SUB_CASE_NONE;
          mainCasePtr++;    
        }
      } break;
      
      default:
        break;
    }
    
  } break;

  // (Wheel) Start measure UI — ticks already running since operator tag
  case 22: {
    // Do NOT reset counters here (that wiped rolls during the name delay).
    syncWheelDistanceFromTicks();
    oldWheelTicksCount = wheelTicksCount;
    oldDistance = wheelDistance;
    {
      char line1[17];
      char line2[17];
      snprintf(line1, sizeof(line1), "Dist: %.2fm", wheelDistance);
      //snprintf(line2, sizeof(line2), "T:%d (Bk,St)", wheelTicksCount);
      snprintf(line2, sizeof(line2), "     (Back,Stop)", wheelTicksCount);
      lcdWrite(line1, line2);
    }
    mainCasePtr++;
    // Arm simulation for this measure pass (stop/cancel clears it)
    simulateWheelDistance = SIMULATE_WHEEL_DISTANCE;
    if (simulateWheelDistance) {
      runningTime = 0;
      timeoutFlag = false;
      timerAlarmEnable(timer);
    }
  } break;

  // (Wheel) Reading Distance ...
  case 23: {
    if (pendingDistanceReset) {
      pendingDistanceReset = false;
      resetWheelTickCounters();
      wheelDistance = 0;
      oldDistance = 0;
      oldWheelTicksCount = 0;
      resetWheelPulseState();
      lcdWrite("Dist: 0.00m", "T:0 (Back,Stop)");
      buzzerOn(2, 80, 80);
    }

    // Refresh LCD every N ticks (I2C must not run on every pulse)
    if (wheelTicksCount != oldWheelTicksCount ||
        oldDistance != wheelDistance) {
      const int tickDelta = wheelTicksCount - oldWheelTicksCount;
      if (tickDelta >= LCD_TICK_REFRESH_EVERY || tickDelta <= -LCD_TICK_REFRESH_EVERY ||
          (wheelTicksCount == 0 && oldWheelTicksCount != 0)) {
        oldWheelTicksCount = wheelTicksCount;
        syncWheelDistanceFromTicks();
        oldDistance = wheelDistance;
        char line1[17];
        char line2[17];
        snprintf(line1, sizeof(line1), "Dist: %.2fm", wheelDistance);
        //snprintf(line2, sizeof(line2), "T:%d (Bk,St)", wheelTicksCount);
        snprintf(line2, sizeof(line2), "     (Back,Stop)", wheelTicksCount);
        lcdWrite(line1, line2);
      }
    }

    // Cancel
    if (backKeyPressed) {
      backKeyPressed = false;
      subCasePtr = 0;
      mainCasePtr++;
    }

    // Stop
    if (stopKeyPressed) {
      stopKeyPressed = false;
      syncWheelDistanceFromTicks();
      oldWheelTicksCount = wheelTicksCount;
      oldDistance = wheelDistance;
      logWheelTickBreakdown("Measure STOP");
      char line1[17];
      char line2[17];
      snprintf(line1, sizeof(line1), "Dist: %.2fm", wheelDistance);
      //snprintf(line2, sizeof(line2), "T:%d (Bk,St)", wheelTicksCount);
      snprintf(line2, sizeof(line2), "     (Back,Stop)", wheelTicksCount);
      lcdWrite(line1, line2);
      subCasePtr = 2;
      mainCasePtr++;
    }
  } break;

  // (Wheel) Confirm Cancel or Proceed
  case 24: {
    switch (subCasePtr) {
      case 0:{
        //Cancel  
        lcdWrite("Cancel?", "(Ent,Back)");
        subCasePtr++;    
      } break;
      
      case 1:{
        // Cancel - Cancel
        if (backKeyPressed) {
          backKeyPressed = false;
          subCasePtr = SUB_CASE_NONE;
          timeoutFlag = true; // re-enter measure screen + re-arm simulation
          mainCasePtr = 22;
        }

        // Cancel - Confirm
        if(enterKeyPressed) {
          enterKeyPressed = false;
          mainCasePtr = CASE_HOME;
          subCasePtr = SUB_CASE_NONE;
          simulateWheelDistance = false;    
        }
      } break;
      
      case 2:{
        // Stop
        lcdWrite("Stop?", "(Ent,Back)");
        subCasePtr++;    
      } break;
      
      case 3:{
        // Stop - Cancel
        if (backKeyPressed) {
          backKeyPressed = false;
          subCasePtr = SUB_CASE_NONE;
          timeoutFlag = true; // re-enter measure screen + re-arm simulation
          mainCasePtr = 22;
        }
        
        // Stop - Confirm
        if(enterKeyPressed) {
          enterKeyPressed = false; 
          simulateWheelDistance = false;

          laneIndex = 0;
          memset(nrOfLanesToCut, 0, sizeof(nrOfLanesToCut));
          lcdSetLanesPrompt();

          mainCasePtr++;
          subCasePtr = SUB_CASE_NONE;   
        }
      }  break;
     
      default:
        subCasePtr = SUB_CASE_NONE; 
      break;
    }
  } break;

  // (Wheel) Enter Lanes to count
  case 25: {

    // Back
    if (backKeyPressed) {
      backKeyPressed = false;
      newNumKeyPressed = false;
      key[0] = '\0';

      if (laneIndex > 0) {
        nrOfLanesToCut[--laneIndex] = '\0';
        lcdSetLanesPrompt();
      } else {
        mainCasePtr = 23;
      }
    }

    // Enter
    else if (enterKeyPressed) {
      enterKeyPressed = false;
      syncWheelDistanceFromTicks();
      currentIotDataWheel.distance = wheelDistance;
      currentIotDataWheel.ticks = wheelTicksCount;
      currentIotDataWheel.lines = strtol(nrOfLanesToCut, nullptr, 10);
      mainCasePtr++;
      subCasePtr = 0;
    }

    // Numbers
    else if (newNumKeyPressed && laneIndex < sizeof(nrOfLanesToCut) - 1) {
      newNumKeyPressed = false;
      bool isDigitKey = (key[1] == '\0' && key[0] >= '0' && key[0] <= '9');

      if (isDigitKey && !(laneIndex == 0 && strcmp(key, KEY_0) == 0)) {

        if (laneIndex < sizeof(nrOfLanesToCut) - 1) {
          nrOfLanesToCut[laneIndex++] = key[0];
          nrOfLanesToCut[laneIndex] = '\0';
        }
      }

      lcdSetLanesPrompt();
      key[0] = '\0'; // clear key
    }
  } break;
  
  // (Wheel) Save
  case 26: {
    switch (subCasePtr) {
      case 0:
        if (timeoutFlag) {
          timeoutFlag = false;
          
          // monId
          strncpy(
            currentIotDataWheel.monDocId, 
            settingsMonDocId,     
            sizeof(currentIotDataWheel.monDocId) - 1
          );
          
          // userDocId
          strncpy(
            currentIotDataWheel.userDocId, 
            settingsUserDocId,
            sizeof(currentIotDataWheel.userDocId) - 1
          );

          time_t t = getTimeStamp();
          String timestamp = String(t);
          
          // timestamp
          strncpy(
            currentIotDataWheel.timestamp, 
            timestamp.c_str(),
            sizeof(currentIotDataWheel.timestamp) - 1
          );
          
          currentIotDataWheel.monDocId[sizeof(currentIotDataWheel.monDocId) - 1] = '\0';
          currentIotDataWheel.userDocId[sizeof(currentIotDataWheel.userDocId) - 1] = '\0';
          currentIotDataWheel.timestamp[sizeof(currentIotDataWheel.timestamp) - 1] = '\0';
          currentIotDataWheel.gpsCoord[0] = '\0'; // TODO
          uuid4_hex(currentIotDataWheel.iotWriteId);

          writeIotDataToFile(currentIotDataWheel);
          lcdWrite(String(wheelDistance) + "m X " + String(nrOfLanesToCut),currentIotDataWheel.operatorName);
          startTimout(3);
          subCasePtr++;
        }    
      break;
      
      case 1:
       if (timeoutFlag) {
            mainCasePtr = CASE_HOME;
            subCasePtr = SUB_CASE_NONE; 
          }
      break;
           
      default:
        subCasePtr = SUB_CASE_NONE; 
      break;
    }
    
  } break;

// Open Session ----------------------------------------

 // (Open Session) Start Session
 case 30:{
  lcdWrite("Supervisor Tag", "(Back)");
  mainCasePtr++;
} break;

// (Open Session) Tag / Back
case 31:{
  if (backKeyPressed) {
    backKeyPressed = false;
    mainCasePtr = CASE_HOME;
    subCasePtr = SUB_CASE_NONE;
  }

  // Supervisor Tag presented
  if (tagPresented) {
    tagPresented = false;

    User user = getUserNameByTag(tagCode);
    
    if(user.name[0]) {
      // Found User
      strncpy(
        currentIotDataWheel.supervisorName, user.name,sizeof(currentIotDataWheel.supervisorName) - 1);
        strncpy(currentIotDataWheel.supervisorDocId, user.docId, sizeof(currentIotDataWheel.supervisorDocId) - 1);
      
      if(!compareString(user.accessLevel, ACCESS_LEVEL_SUPERVISOR)) {
        mainCasePtr = 32;
        break;
      }
      
      isSessionOpen = true;
      mainCasePtr = 34; // Proceed - Tag correct
    } 
    else{
      mainCasePtr++; // Uknown Tag
    }
  }     
} break;  

// (Open Session) Invalid Tag
case 32:{
  lcdWrite("Invalid Tag", "");
  startTimout(3);
  mainCasePtr++;    
} break;

// (Open Session) Back to Start
case 33:{
  if (timeoutFlag) {
    timeoutFlag = false;
    mainCasePtr = CASE_OPEN_SESSION;    
  }
} break;

// (Open Session) Session Open
case 34:{
  lcdWrite("Session Open", currentIotDataWheel.supervisorName);
  startTimout(2);
  mainCasePtr++;    
} break;

// (Open Session) Proceed
case 35:{
  if (timeoutFlag) {
    timeoutFlag = false;
    subCasePtr = 0;
    mainCasePtr = CASE_HOME;    
  }
} break;

// Close Session ----------------------------------------

  // (End Session) Confirm
  case 40:{
    lcdWrite(
      "End Session?", 
      "(Ent,Back)", 
      true
    );
    mainCasePtr++;
  } break;

  // (End Session) Confirm
  case 41:{
    if(backKeyPressed) {
      backKeyPressed = false;
      subCasePtr = SUB_CASE_NONE;
      mainCasePtr = CASE_HOME;
    }
    
    if(enterKeyPressed) {
      enterKeyPressed = false;
      mainCasePtr++;
    }
  } break;

   // (End Session) Supervisor Tag
  case 42:{
      lcdWrite("Super Tag", "(Back)", true);
      mainCasePtr++;
  } break;

  // (End Session) Confirm
  case 43: {
    if(tagPresented){
      tagPresented = false;
      
      User user = getUserNameByTag(tagCode);
      if(user.accessLevel[0]) {
        if(compareString(user.accessLevel, ACCESS_LEVEL_SUPERVISOR)) {
          strncpy(currentIotDataWheel.supervisorName, user.name, sizeof(currentIotDataWheel.supervisorName) - 1 );
          strncpy(currentIotDataWheel.supervisorDocId, user.docId, sizeof(currentIotDataWheel.supervisorDocId) - 1 );

          isSessionOpen = false;
          // Session closed — upload any stored measures when MQTT is up
          if (isMqttServiceConnected) {
            pendingIotDataPush = true;
            iotDataPushAfterMs = millis();
          }
          mainCasePtr = 46;
        }
        else{
          mainCasePtr++; // Invalid Tag
        }
      }
    }
    
    if(backKeyPressed){       
      subCasePtr = 0;
      mainCasePtr = CASE_START_WHEEL;
    };
  } break;

   // (End Session) Invalid Tag
  case 44:{
    lcdWrite("Invalid Tag", "");
    startTimout(3);
    mainCasePtr++;    
  } break;
  
  // (End Session) Back to Start
  case 45:{
    if (timeoutFlag) {
      timeoutFlag = false;
      mainCasePtr = 42;    
    }
  } break;

    // (End Session) Invalid Tag
  case 46:{
      lcdWrite("Session Ended", currentIotDataWheel.supervisorName);
      startTimout(2);
      mainCasePtr++;    
    } break;
    
    // (End Session) Back to Start
    case 47:{
      if (timeoutFlag) {
        timeoutFlag = false;
        subCasePtr = SUB_CASE_NONE;
        mainCasePtr = CASE_HOME ;   
      }
    } break;

  // Calibrate ----------------------------------------

  case 50: {
    lcdWrite("Calibrate", "(Start,Back)");
    hasNewCalibrateValue = false;
    mainCasePtr++;
  } break;

  case 51: {
    if (backKeyPressed) {
      backKeyPressed = false;
      isCalibrating = false;
      mainCasePtr = CASE_HOME;
    }

    if (startKeyPressed) {
      startKeyPressed = false;
      isCalibrating = true;
      oldDistance = 0;
      wheelDistance = 0;
      resetWheelTickCounters();
      oldWheelTicksCount = 0;
      resetWheelPulseState();
      mainCasePtr++;
    }
  } break;

  case 52: {
    char tickLine[17];
    snprintf(tickLine, sizeof(tickLine), "Ticks: %d", wheelTicksCount);
    lcdWrite(tickLine, "(Back,Stop)"); // 2-arg: no battery% / ADC on every refresh
    mainCasePtr++;
  } break;

  case 53: {
    // CLOSE held 3s — zero tick count, stay in calibration
    if (pendingDistanceReset) {
      pendingDistanceReset = false;
      resetWheelTickCounters();
      wheelDistance = 0;
      oldWheelTicksCount = 0;
      oldDistance = 0;
      resetWheelPulseState();
      lcdWrite("Ticks: 0", "(Back,Stop)");
      buzzerOn(2, 80, 80);
    }

    if (backKeyPressed) {
      backKeyPressed = false;
      isCalibrating = false;
      mainCasePtr = CASE_HOME;
    }

    if (stopKeyPressed) {
      stopKeyPressed = false;
      isCalibrating = false;
      syncWheelDistanceFromTicks();
      oldWheelTicksCount = wheelTicksCount;
      logWheelTickBreakdown("Calibrate STOP");
      char tickLine[17];
      snprintf(tickLine, sizeof(tickLine), "Ticks: %d", wheelTicksCount);
      lcdWrite(tickLine, "(Back,Stop)");
      mainCasePtr++;
    }

    // Refresh LCD once per second with current tick count
    static unsigned long lastCalLcdMs = 0;
    if ((millis() - lastCalLcdMs) >= 1000UL) {
      lastCalLcdMs = millis();
      oldWheelTicksCount = wheelTicksCount;
      syncWheelDistanceFromTicks();
      oldDistance = wheelDistance;
      char tickLine[17];
      snprintf(tickLine, sizeof(tickLine), "Ticks: %d", wheelTicksCount);
      lcdWrite(tickLine, "(Back,Stop)");
    }
  } break;

  case 54: {
    lcdWrite("Calibrate END","(Back)", false);
    hasNewCalibrateValue = true;
    mainCasePtr++;

  } break;

  case 55: {
    if (backKeyPressed) {
      backKeyPressed = false;
      isCalibrating = false;
      mainCasePtr = CASE_HOME;
    }
  } break;

  // Tag Presented -----------------------------------

  case 60: {
    if (tagCRCError) {
      tagCRCError = false;
      lcdWrite("Tag", "CRC Error");
    } 
    else {
      PrintDebug("CasePtr: " + String(mainCasePtr), PRINT_GENERAL_DEBUG);

      String tag = tagToString(tagCode);
  
      User user = getUserNameByTag(tagCode);
      if(user.name[0]) {
        // Found User
        lcdWrite(
          user.name, 
          tag.substring(0, 10).c_str(),
          false
        );
      } 
      else{
        // Found User
        lcdWrite(
          "Unknown Tag", 
          tag.substring(0, 10).c_str(), 
          false
        );
      }   
    }

    if (btTagListenActive && pServer != nullptr &&
        pServer->getConnectedCount() > 0) {
      // May already have been sent from GeneralTask; only send if still armed
      String tagHex = tagToString(tagCode);
      bt_NotifyStatus(CMD_BT_TAG_DATA + tagHex);
      btTagListenActive = false;
      btLedFlashUntilTag = false;
      btTagListenDeadlineMs = 0;
      PrintDebug(String("BT TAG_DATA ") + tagHex, PRINT_BT_DEBUG);
    } else if (isWifiConnected) {
      pendingMqttReportTag = true;
    }

    startTimout(3);
    mainCasePtr++;
  } break;

  case 61: {
    if (timeoutFlag) {
      mainCasePtr = CASE_HOME;
    }
  } break;

  // Live Monitor -----------------------------------

  case 70: {
    if (newSettingsRecieved) {
      newSettingsRecieved = false;
      saveSettingsToFlash();
    }

    oldDistance = 0;
    wheelDistance = 0;
    resetWheelTickCounters();
    oldWheelTicksCount = 0;
    lastLiveMqttTicks = 0;
    lastLiveMqttDistance = 0;
    resetWheelPulseState();
    isRunningLive = true;
    pendingDistanceReset = false;

    lcdWrite("0.00m", "Live T:0");
    buzzerOn(2, 100, 100);
    mainCasePtr++;
  } break;

  case 71: {
    // STOP held 3s — zero distance/ticks, stay in live
    if (pendingDistanceReset) {
      pendingDistanceReset = false;
      resetWheelTickCounters();
      wheelDistance = 0;
      oldWheelTicksCount = 0;
      oldDistance = 0;
      lastLiveMqttTicks = 0;
      lastLiveMqttDistance = 0;
      resetWheelPulseState();
      pendingMqttReportLive = true;
      lcdWrite("0.00m", "Live T:0");
      buzzerOn(2, 80, 80);
    }

    // Any other key (or short STOP) exits Live Monitor
    if (startKeyPressed || stopKeyPressed || enterKeyPressed ||
        backKeyPressed || openKeyPressed || closeKeyPressed ||
        newNumKeyPressed) {
      requestLiveDisconnect("key");
      break;
    }

    // Two lines — LCD every N ticks
    if (wheelTicksCount != oldWheelTicksCount ||
        oldDistance != wheelDistance) {
      const int tickDelta = wheelTicksCount - oldWheelTicksCount;
      if (tickDelta >= LCD_TICK_REFRESH_EVERY || tickDelta <= -LCD_TICK_REFRESH_EVERY ||
          (wheelTicksCount == 0 && oldWheelTicksCount != 0)) {
        oldWheelTicksCount = wheelTicksCount;
        syncWheelDistanceFromTicks();
        oldDistance = wheelDistance;
        char line1[17];
        char line2[17];
        snprintf(line1, sizeof(line1), "%.2fm", wheelDistance);
        snprintf(line2, sizeof(line2), "Live T:%d", wheelTicksCount);
        lcdWrite(line1, line2);
      }
    }

    // MQTT: queue until publish succeeds; always sends latest tick count
    syncWheelDistanceFromTicks();
    if (wheelTicksCount != lastLiveMqttTicks ||
        wheelDistance != lastLiveMqttDistance) {
      pendingMqttReportLive = true;
    }

    // Android Disconnected — flush final reading then leave live mode
    if (!androidConnected) {
      if (wheelTicksCount != lastLiveMqttTicks ||
          wheelDistance != lastLiveMqttDistance) {
        pendingMqttReportLive = true;
      }
      isRunningLive = false;
      buzzerOn(1, 200, 100);
      mainCasePtr = CASE_HOME;
    }
  } break;

  // Factory Reset -----------------------------------
  // Trigger: BACK x 5 on home or pair mode (within 5 seconds) → PIN 1852
  case 80: {
    factoryResetPinIndex = 0;
    factoryResetPin[0] = '\0';
    enterKeyPressed = false;
    backKeyPressed = false;
    newNumKeyPressed = false;
    lcdWrite("Factory Reset", "PIN: ");
    mainCasePtr++;
  } break;

  case 81: {
    if(skipResetPin){
      skipResetPin = false;
      lcdWrite("Factory Reset", "Erasing...");
      buzzerOn(3, 100, 100);
      factoryReset();
      delay(1500);
      ESP.restart();
      break;
    }

    if (backKeyPressed) {
      backKeyPressed = false;
      newNumKeyPressed = false;
      key[0] = '\0';

      if (factoryResetPinIndex > 0) {
        factoryResetPin[--factoryResetPinIndex] = '\0';
        lcdWrite("Factory Reset", String("PIN: ") + factoryResetPin);
      } else {
        lcdWrite("Cancelled", "");
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      }
      break;
    }

    if (enterKeyPressed) {
      enterKeyPressed = false;
      if (strcmp(factoryResetPin, FACTORY_RESET_PIN) == 0) {
        lcdWrite("Factory Reset", "Erasing...");
        buzzerOn(3, 100, 100);
        factoryReset();
        delay(1500);
        ESP.restart();
      } else {
        buzzerOn(2, 150, 100);
        lcdWrite("Wrong PIN", "");
        startTimout(DISPLAY_TIMEOUT);
        mainCasePtr = CASE_DISPLAY_RETURN_HOME;
      }
      break;
    }
    

    if (newNumKeyPressed && factoryResetPinIndex < sizeof(factoryResetPin) - 1) {
      newNumKeyPressed = false;
      bool isDigitKey = (key[1] == '\0' && key[0] >= '0' && key[0] <= '9');
      if (isDigitKey) {
        factoryResetPin[factoryResetPinIndex++] = key[0];
        factoryResetPin[factoryResetPinIndex] = '\0';
        lcdWrite("Factory Reset", String("PIN: ") + factoryResetPin);
      }
    }
  } break;

  // Low Battery Alarm -----------------------------------
  // Soft battery alarm — temporary overlay, then resume prior case
  case CASE_BATTERY_ALARM: {
    const bool leaveAlarm =
        isChargerPlugged() ||
        (batteryAlarmDeadlineMs != 0 &&
         (long)(millis() - batteryAlarmDeadlineMs) >= 0);
    if (leaveAlarm) {
      batteryAlarmDeadlineMs = 0;
      if (lcdShowMeasureCntBeforeAlarm) {
        lcdWrite(lcdLine1BeforeAlarm, lcdLine2BeforeAlarm, true);
      } else {
        lcdWrite(lcdLine1BeforeAlarm, lcdLine2BeforeAlarm);
      }
      mainCasePtr = mainCasePtrBeforeBatteryAlarm;
    }
  } break;

  // Battery Low — wait for charge; radios stay off via wifiCasePtr 16
  case CASE_BATTERY_LOW: {
    if (!batteryLow) {
      clearBatteryPowerSave();
      // pendingBatteryLcdWake in loop() re-inits LCD and sets CASE_HOME
      break;
    }

    // Keep backlight off after the initial warning
    if (timeoutFlag) {
      timeoutFlag = false;
      lcd_i2c.noBacklight();
      lcdBacklightIsOn = false;
    }

    if (newBatReadingAvailable) {
      newBatReadingAvailable = false;
      bool wasOff = batteryPowerSaveActive;
      lcdWrite("Battery Low", "", true);
      if (wasOff) {
        lcd_i2c.noBacklight();
      }
    }

    // Any Key - Wakes Backlight
    if (wakeBacklight) {
      wakeBacklight = false;
      lcd_i2c.backlight();
      lcdBacklightIsOn = true;
      lcdActivityMs = millis();
      lcdWrite("Battery Low",  "", true);
      startTimout(DISPLAY_TIMEOUT);
    }
  } break;

  default:
    break;
  }
  
}