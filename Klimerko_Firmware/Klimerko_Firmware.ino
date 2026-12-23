/*  ------------------------------------------- Project "KLIMERKO" ---------------------------------------------
 *  Citizen Air Quality measuring device with cloud monitoring, built at https://descon.me for the whole world.
 *  Programmed, built and maintained by Vanja Stanic // www.vanjastanic.com
 *  ------------------------------------------------------------------------------------------------------------
 *  This is a continued effort from https://descon.me/2018/winning-product/
 *  Supported by ISOC (Internet Society, Belgrade Chapter) // https://isoc.rs
 *  IoT Cloud Services and Communications SDK by AllThingsTalk // www.allthingstalk.com/
 *  3D Case for the device designed and manufactured by Dusan Nikic // nikic.dule@gmail.com
 *  ------------------------------------------------------------------------------------------------------------
 *  This sketch is downloaded from https://github.com/DesconBelgrade/Klimerko
 *  Head over there to read instructions and more about the project.
 *  Do not change anything in here unless you know what you're doing. Just upload this sketch to your device.
 *  You'll configure your WiFi and Cloud credentials once the sketch is uploaded to the device by 
 *  pressing the FLASH button on the NodeMCU for 2 seconds and connecting to Klimerko using any WiFi-enabled device.
 *  Optionally, WiFi credentials and sensor.community / openSenseMap / AQICN settings can be filled in by hand in "klimerko_config.h"
 *  (make it by copying "klimerko_config.example.h") before uploading the sketch.
 *  ------------------------------------------------------------------------------------------------------------
 *  Textual Air Quality Scale is based on PM10 criteria defined by RS Government (http://www.amskv.sepa.gov.rs/kriterijumi.php)
 *  Excellent (0-20), Good (21-40), Acceptable (41-50), Polluted (51-100), Very Polluted (Over 100)
 */

#include "src/AdafruitBME280/Adafruit_Sensor.h"
#include "src/AdafruitBME280/Adafruit_BME280.h"
#include "src/pmsLibrary/PMS.h"
#include "src/movingAvg/movingAvg.h"
#include "src/WiFiManager/WiFiManager.h"
#include "src/PubSubClient/PubSubClient.h"
#include "src/ArduinoJson-v6.18.5.h"
#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClientSecure.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include <EEPROM.h>

// Manual configuration (WiFi, sensor.community, openSenseMap, AQICN). Uses "klimerko_config.h" if you created it, otherwise the empty defaults.
#if __has_include("klimerko_config.h")
  #include "klimerko_config.h"
#else
  #include "klimerko_config.example.h"
#endif

#define BUTTON_PIN     0
#define pmsTX          D5
#define pmsRX          D6

// ------------------------- Device -----------------------------------------------------
String         firmwareVersion         = "2.2.0";
const char*    firmwareVersionPortal   = "<p>Firmware Version: 2.2.0</p>";
char           klimerkoID[32];

// -------------------------- WiFi ------------------------------------------------------
const int      wifiReconnectInterval   = 60;
bool           wifiConnectionLost      = true;
unsigned long  wifiReconnectLastAttempt;

// ------------------- WiFi Configuration Portal ----------------------------------------
char const     *wifiConfigPortalPassword = "ConfigMode"; // Password for WiFi Configuration Portal WiFi Network
const int      wifiConfigTimeout         = 1800;         // Seconds before WiFi Configuration expires
unsigned long  wifiConfigActiveSince;

// -------------------------- MQTT ------------------------------------------------------
const char*    MQTT_SERVER             = "api.allthingstalk.io";
const uint16_t MQTT_PORT               = 1883;
const char*    MQTT_PASSWORD           = "arbitrary";
uint16_t       MQTT_MAX_MESSAGE_SIZE   = 2048;
char           deviceId[32], deviceToken[64];

const int      mqttReconnectInterval   = 30; // Seconds between retries
bool           mqttConnectionLost      = true;
unsigned long  mqttReconnectLastAttempt;

char*          PM1_ASSET               = "pm1";
char*          PM2_5_ASSET             = "pm2-5";
char*          PM10_ASSET              = "pm10";
char*          AQ_ASSET                = "air-quality";
char*          TEMPERATURE_ASSET       = "temperature";
char*          TEMP_OFFSET_ASSET       = "temperature-offset";
char*          HUMIDITY_ASSET          = "humidity";
char*          PRESSURE_ASSET          = "pressure";
char*          INTERVAL_ASSET          = "interval";
char*          FIRMWARE_ASSET          = "firmware";
char*          WIFI_SIGNAL_ASSET       = "wifi-signal";

// ---------------------- sensor.community ------------------------------------------------
const char*    SENSOR_COMMUNITY_URL     = "http://api.sensor.community/v1/push-sensor-data/";
const uint8_t  SENSOR_COMMUNITY_PIN_PMS = 1;     // Virtual pin sensor.community uses for PMS sensors
const uint8_t  SENSOR_COMMUNITY_PIN_BME = 11;    // Virtual pin sensor.community uses for BME280
const uint8_t  SENSOR_COMMUNITY_PIN_BMP = 3;     // Virtual pin sensor.community uses for BMP280
const uint8_t  sensorCommunityInterval  = 5;     // [MINUTES] How often current averages are sent to sensor.community
char           sensorCommunityID[32];            // Sensor UID registered on devices.sensor.community ("esp8266-<chip id>" unless set in klimerko_config.h)
unsigned long  sensorCommunityPublishTime;

// ------------------------ openSenseMap --------------------------------------------------
const char*    OPENSENSEMAP_URL         = "https://api.opensensemap.org/boxes/";
unsigned long  openSenseMapPublishTime;

// --------------------------- AQICN ------------------------------------------------------
const char*    AQICN_URL                = "https://aqicn.org/sensor/upload";
const uint8_t  aqicnInterval            = 5;     // [MINUTES] How often current averages are sent to AQICN
unsigned long  aqicnPublishTime;

// -------------------------- HTTP --------------------------------------------------------
const uint16_t httpTimeout              = 10000; // (milliseconds) How long to wait for sensor.community/openSenseMap/AQICN to respond

// -------------------------- BUTTON ------------------------------------------------------
const int      buttonLongPressTime     = 15000; // (milliseconds) Everything above this is considered a long press
const int      buttonMediumPressTime   = 1000;  // (milliseconds) Everything above this and below long press time is considered a medium press
const int      buttonShortPressTime    = 50;    // (milliseconds) Everything above this and below medium press time is considered a short press
unsigned long  buttonPressedTime       = 0;
unsigned long  buttonReleasedTime      = 0;
bool           buttonPressed           = false;
bool           buttonLongPressDetected = false;
int            buttonLastState         = HIGH;
int            buttonCurrentState;

// -------------------------- LED ---------------------------------------------------------
bool           ledState                = false;
bool           ledSuccessBlink         = false;
const int      ledBlinkInterval        = 1000;  // (milliseconds) How often to blink LED when there's no connection
unsigned long  ledLastUpdate;

// --------------------- SENSORS (GENERAL) ------------------------------------------------
uint8_t        dataPublishInterval     = 15;    // [MINUTES] Default sensor data sending interval
const uint8_t  sensorAverageSamples    = 10;    // Number of samples used to average values from sensors
const int      sensorRetriesUntilConsideredOffline = 3;
bool           dataPublishFailed       = false; // Keeps track if a payload has failed to send so we can retry
bool           sensorDataRead          = false; // Becomes true once sensors have been read for the first time
unsigned long  sensorReadTime, dataPublishTime;

// -------------------------- PMS7003 -----------------------------------------------------
const uint8_t  pmsWakeBefore           = 30;    // [SECONDS] Seconds PMS sensor should be active before reading it
bool           pmsSensorOnline         = true;
int            pmsSensorRetry          = 0;
bool           pmsNoSleep              = false;
bool           pmsWoken                = false;
const char     *airQuality, *airQualityRaw;
int            avgPM1, avgPM25, avgPM10;

// -------------------------- BME280 -----------------------------------------------------
bool           bmeSensorOnline                = true;
bool           bmeHasHumidity                 = true; // False when the connected sensor is a BMP280 (temperature and pressure only)
int            bmeSensorRetry                 = 0;
float          bmeTemperatureOffset           = -4;   // Default temperature offset
char           bmeTemperatureOffsetChar[8];           // Used for WiFi Configuration Portal and memory
const char     bmeTemperatureOffsetDefault[8] = "-4"; // Used for WiFi Configuration Portal and memory
const int      bmeTemperatureOffsetMax        = 25;
const int      bmeTemperatureOffsetMin        = -25;
float          avgTemperature, avgHumidity, avgPressure;

// -------------------------- MEMORY -----------------------------------------------------
const uint16_t EEPROM_attStartAddress  = 0;
const uint16_t EEPROMsize              = 256;

// -------------------------- OBJECTS -----------------------------------------------------
WiFiManager wm;
WiFiManagerParameter portalDeviceID("device_id", "AllThingsTalk Device ID", deviceId, 32);
WiFiManagerParameter portalDeviceToken("device_token", "AllThingsTalk Device Token", deviceToken, 64);
WiFiManagerParameter portalTemperatureOffset("temperature_offset", "Temperature Offset", bmeTemperatureOffsetChar, 8);
WiFiManagerParameter portalDisplayFirmwareVersion(firmwareVersionPortal);
WiFiManagerParameter portalDisplayCredits("Firmware Designed and Developed by Vanja Stanic");
WiFiClient networkClient;
PubSubClient mqtt(networkClient);
SoftwareSerial pmsSerial(pmsTX, pmsRX);
PMS pms(pmsSerial);
PMS::DATA data;
Adafruit_BME280 bme;
movingAvg pm1(sensorAverageSamples);
movingAvg pm25(sensorAverageSamples);
movingAvg pm10(sensorAverageSamples);
movingAvg temp(sensorAverageSamples);
movingAvg hum(sensorAverageSamples);
movingAvg pres(sensorAverageSamples);

void sensorLoop() { // Reads and publishes sensor data and wakes up pms sensor in predefined intervals
  // Check if it's time to wake up PMS7003
  if (millis() - sensorReadTime >= readIntervalMillis() - (pmsWakeBefore * 1000) && !pmsWoken && pmsSensorOnline) {
    Serial.println("[PMS] Now waking up Air Quality Sensor");
    pmsPower(true);
  }
  
  // Read sensor data
  if (millis() - sensorReadTime >= readIntervalMillis()) {
    sensorReadTime = millis();
    readSensorData();
  }

  // Send average sensor data to AllThingsTalk
  if (attConfigured() && millis() - dataPublishTime >= dataPublishInterval * 60000) {
    if (!wifiConnectionLost) {
      if (!mqttConnectionLost) {
        dataPublishFailed = false;
        dataPublishTime = millis();
        publishSensorData();
      } else {
        if (!dataPublishFailed) {
          Serial.println("[DATA] Can't send sensor data because Klimerko is not connected to AllThingsTalk");
          dataPublishFailed = true;
        }
      }
    } else {
      if (!dataPublishFailed) {
        Serial.println("[DATA] Can't send sensor data because Klimerko is not connected to WiFi");
        dataPublishFailed = true;
      }
    }
  }

  // Send current average sensor data to sensor.community
  if (SENSOR_COMMUNITY_ENABLED && sensorDataRead && !wifiConnectionLost && millis() - sensorCommunityPublishTime >= currentAverageIntervalMillis(sensorCommunityInterval)) {
    sensorCommunityPublishTime = millis();
    publishSensorCommunity();
  }

  // Send average sensor data to openSenseMap
  if (openSenseMapEnabled() && sensorDataRead && !wifiConnectionLost && millis() - openSenseMapPublishTime >= dataPublishInterval * 60000) {
    openSenseMapPublishTime = millis();
    publishOpenSenseMap();
  }

  // Send current average sensor data to AQICN
  if (aqicnEnabled() && sensorDataRead && !wifiConnectionLost && millis() - aqicnPublishTime >= currentAverageIntervalMillis(aqicnInterval)) {
    aqicnPublishTime = millis();
    publishAqicn();
  }
}

void readSensorData() {
  Serial.println("------------------------------DATA------------------------------");
  readPMS();
  readBME();
  sensorDataRead = true;
  Serial.println("----------------------------------------------------------------");
  if (!pmsNoSleep && pmsSensorOnline) {
    Serial.print("[PMS] Air Quality Sensor will sleep until ");
    Serial.print(pmsWakeBefore);
    Serial.println(" seconds before next reading.");
    pmsPower(false);
  }
}

void publishSensorData() {
  char JSONmessageBuffer[512];
  DynamicJsonDocument doc(512);
  if (pmsSensorOnline) {
    JsonObject airQualityJson = doc.createNestedObject(AQ_ASSET);
    airQualityJson["value"] = airQuality;
    JsonObject pm1Json = doc.createNestedObject(PM1_ASSET);
    pm1Json["value"] = avgPM1;
    JsonObject pm25Json = doc.createNestedObject(PM2_5_ASSET);
    pm25Json["value"] = avgPM25;
    JsonObject pm10Json = doc.createNestedObject(PM10_ASSET);
    pm10Json["value"] = avgPM10;
  } else {
    Serial.println("[DATA] Won't send Air Quality Sensor (PMS7003) data because it seems to be offline.");
  }
  if (bmeSensorOnline) {
    JsonObject temperatureJson = doc.createNestedObject(TEMPERATURE_ASSET);
    temperatureJson["value"] = avgTemperature;
    if (bmeHasHumidity) {
      JsonObject humidityJson = doc.createNestedObject(HUMIDITY_ASSET);
      humidityJson["value"] = avgHumidity;
    }
    JsonObject pressureJson = doc.createNestedObject(PRESSURE_ASSET);
    pressureJson["value"] = avgPressure;
  } else {
    Serial.println("[DATA] Won't send Temperature/Humidity/Pressure Sensor (BME280) data because it seems to be offline.");
  }
  JsonObject firmwareJson = doc.createNestedObject(FIRMWARE_ASSET);
  firmwareJson["value"] = firmwareVersion;
  JsonObject wifiJson = doc.createNestedObject(WIFI_SIGNAL_ASSET);
  wifiJson["value"] = wifiSignal();
  serializeJson(doc, JSONmessageBuffer);

  char topic[128];
  snprintf(topic, sizeof topic, "%s%s%s", "device/", deviceId, "/state");
  mqtt.publish(topic, JSONmessageBuffer, false);
  Serial.print("[DATA] Published sensor data to AllThingsTalk: ");
  Serial.println(JSONmessageBuffer);
}

bool attConfigured() { // AllThingsTalk is only used if its credentials have been set
  return deviceId[0] != '\0' && deviceToken[0] != '\0';
}

bool openSenseMapEnabled() {
  return OPENSENSEMAP_BOX_ID[0] != '\0';
}

bool aqicnEnabled() {
  return AQICN_TOKEN[0] != '\0';
}

unsigned long currentAverageIntervalMillis(uint8_t minutes) { // Interval for services that get current averages more often than AllThingsTalk. No point in sending more often than sensors are read.
  unsigned long interval = minutes * 60000UL;
  return interval > readIntervalMillis() ? interval : readIntervalMillis();
}

bool httpRequestSucceeded(const char* tag, const char* service, HTTPClient &http, int code) { // Prints the outcome of a HTTP request
  Serial.print(tag);
  if (code >= 200 && code < 300) {
    Serial.print(" Published sensor data to ");
    Serial.println(service);
    return true;
  }
  Serial.print(" Failed to publish sensor data to ");
  Serial.print(service);
  if (code > 0) {
    Serial.print(". HTTP Code: ");
    Serial.print(code);
    Serial.print(", Response: ");
    Serial.println(http.getString());
  } else {
    Serial.print(". Reason: ");
    Serial.print(http.errorToString(code));
    Serial.print(" (Free memory: ");
    Serial.print(ESP.getFreeHeap());
    Serial.println(" bytes)");
  }
  return false;
}

void sensorCommunityAddValue(JsonArray &values, const char* type, const String &value) {
  JsonObject item = values.createNestedObject();
  item["value_type"] = type;
  item["value"] = value;
}

bool sensorCommunityPost(uint8_t pin, JsonDocument &doc) { // sensor.community expects a separate request for each sensor (pin)
  char payload[384];
  size_t payloadLength = serializeJson(doc, payload);
  WiFiClient client;
  HTTPClient http;
  http.setTimeout(httpTimeout);
  if (!http.begin(client, SENSOR_COMMUNITY_URL)) {
    Serial.println("[SC] Failed to publish sensor data to sensor.community. Reason: couldn't start the request");
    return false;
  }
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Sensor", sensorCommunityID);
  http.addHeader("X-Pin", String(pin));
  int code = http.POST((const uint8_t*)payload, payloadLength);
  Serial.print("[SC] Pin ");
  Serial.print(pin);
  Serial.print(": ");
  Serial.println(payload);
  bool result = httpRequestSucceeded("[SC]", "sensor.community", http, code);
  http.end();
  return result;
}

void publishSensorCommunity() {
  if (pmsSensorOnline) {
    DynamicJsonDocument doc(512);
    doc["software_version"] = String("Klimerko-") + firmwareVersion;
    JsonArray values = doc.createNestedArray("sensordatavalues");
    sensorCommunityAddValue(values, "P0", String(avgPM1));  // sensor.community naming: P0 = PM1, P1 = PM10, P2 = PM2.5
    sensorCommunityAddValue(values, "P1", String(avgPM10));
    sensorCommunityAddValue(values, "P2", String(avgPM25));
    sensorCommunityPost(SENSOR_COMMUNITY_PIN_PMS, doc);
  } else {
    Serial.println("[SC] Won't send Air Quality Sensor (PMS7003) data because it seems to be offline.");
  }
  if (bmeSensorOnline) {
    DynamicJsonDocument doc(512);
    doc["software_version"] = String("Klimerko-") + firmwareVersion;
    JsonArray values = doc.createNestedArray("sensordatavalues");
    sensorCommunityAddValue(values, "temperature", String(avgTemperature, 2));
    if (bmeHasHumidity) {
      sensorCommunityAddValue(values, "humidity", String(avgHumidity, 2));
    }
    sensorCommunityAddValue(values, "pressure", String(avgPressure * 100, 0)); // sensor.community expects pressure in Pa
    sensorCommunityPost(bmeHasHumidity ? SENSOR_COMMUNITY_PIN_BME : SENSOR_COMMUNITY_PIN_BMP, doc);
  } else {
    Serial.println("[SC] Won't send Temperature/Humidity/Pressure Sensor (BME280) data because it seems to be offline.");
  }
}

void openSenseMapAddValue(JsonDocument &doc, const char* sensorId, const String &value) { // Sensors without an ID in klimerko_config.h are skipped
  if (sensorId[0] != '\0') {
    doc[sensorId] = value;
  }
}

void publishOpenSenseMap() {
  char payload[512];
  DynamicJsonDocument doc(768);
  if (pmsSensorOnline) {
    openSenseMapAddValue(doc, OPENSENSEMAP_SENSOR_PM1, String(avgPM1));
    openSenseMapAddValue(doc, OPENSENSEMAP_SENSOR_PM2_5, String(avgPM25));
    openSenseMapAddValue(doc, OPENSENSEMAP_SENSOR_PM10, String(avgPM10));
  } else {
    Serial.println("[OSEM] Won't send Air Quality Sensor (PMS7003) data because it seems to be offline.");
  }
  if (bmeSensorOnline) {
    openSenseMapAddValue(doc, OPENSENSEMAP_SENSOR_TEMPERATURE, String(avgTemperature, 2));
    if (bmeHasHumidity) {
      openSenseMapAddValue(doc, OPENSENSEMAP_SENSOR_HUMIDITY, String(avgHumidity, 2));
    }
    openSenseMapAddValue(doc, OPENSENSEMAP_SENSOR_PRESSURE, String(avgPressure, 2));
  } else {
    Serial.println("[OSEM] Won't send Temperature/Humidity/Pressure Sensor (BME280) data because it seems to be offline.");
  }
  if (doc.size() == 0) {
    Serial.println("[OSEM] Nothing to send to openSenseMap. Check sensors and openSenseMap sensor IDs in klimerko_config.h");
    return;
  }
  size_t payloadLength = serializeJson(doc, payload);

  String url = String(OPENSENSEMAP_URL) + OPENSENSEMAP_BOX_ID + "/data";
  BearSSL::WiFiClientSecure client;
  client.setInsecure(); // Encrypted, but the server certificate isn't verified (keeps memory usage low and avoids expiring certificates)
  HTTPClient http;
  http.setTimeout(httpTimeout);
  if (!http.begin(client, url)) {
    Serial.println("[OSEM] Failed to publish sensor data to openSenseMap. Reason: couldn't start the request");
    return;
  }
  http.addHeader("Content-Type", "application/json");
  if (OPENSENSEMAP_ACCESS_TOKEN[0] != '\0') {
    http.addHeader("Authorization", OPENSENSEMAP_ACCESS_TOKEN);
  }
  int code = http.POST((const uint8_t*)payload, payloadLength);
  Serial.print("[OSEM] ");
  Serial.println(payload);
  httpRequestSucceeded("[OSEM]", "openSenseMap", http, code);
  http.end();
}

void aqicnAddReading(JsonArray &readings, const char* specie, const String &value, const char* unit) {
  JsonObject reading = readings.createNestedObject();
  reading["specie"] = specie;
  reading["value"] = serialized(value); // Written as a number, with exactly the decimals we chose
  reading["unit"] = unit;
  reading["averaging"] = dataPublishInterval * 60; // [SECONDS] Period the average is calculated over
}

String aqicnPayload(bool includeToken) { // Builds the JSON for AQICN. Token is left out when the result is only meant for Serial Monitor.
  String payload;
  DynamicJsonDocument doc(1536);
  if (includeToken) {
    doc["token"] = AQICN_TOKEN;
  }
  JsonObject station = doc.createNestedObject("station");
  station["id"] = klimerkoID;
  if (AQICN_STATION_NAME[0] != '\0') {
    station["name"] = AQICN_STATION_NAME;
  }
  if (AQICN_LATITUDE != 0 || AQICN_LONGITUDE != 0) {
    JsonObject location = station.createNestedObject("location");
    location["latitude"] = AQICN_LATITUDE;
    location["longitude"] = AQICN_LONGITUDE;
  }
  JsonArray readings = doc.createNestedArray("readings");
  if (pmsSensorOnline) {
    aqicnAddReading(readings, "pm1", String(avgPM1), "µg/m3");
    aqicnAddReading(readings, "pm25", String(avgPM25), "µg/m3");
    aqicnAddReading(readings, "pm10", String(avgPM10), "µg/m3");
  }
  if (bmeSensorOnline) {
    aqicnAddReading(readings, "temp", String(avgTemperature, 2), "C");
    if (bmeHasHumidity) {
      aqicnAddReading(readings, "humidity", String(avgHumidity, 2), "%");
    }
    aqicnAddReading(readings, "pressure", String(avgPressure, 2), "hPa");
  }
  if (readings.size() > 0) {
    serializeJson(doc, payload);
  }
  return payload; // Empty if there's nothing to send
}

void publishAqicn() {
  if (!pmsSensorOnline) {
    Serial.println("[AQICN] Won't send Air Quality Sensor (PMS7003) data because it seems to be offline.");
  }
  if (!bmeSensorOnline) {
    Serial.println("[AQICN] Won't send Temperature/Humidity/Pressure Sensor (BME280) data because it seems to be offline.");
  }
  String payload = aqicnPayload(true);
  if (payload.length() == 0) {
    return;
  }

  BearSSL::WiFiClientSecure client;
  client.setInsecure(); // Encrypted, but the server certificate isn't verified (keeps memory usage low and avoids expiring certificates)
  HTTPClient http;
  http.setTimeout(httpTimeout);
  if (!http.begin(client, AQICN_URL)) {
    Serial.println("[AQICN] Failed to publish sensor data to AQICN. Reason: couldn't start the request");
    return;
  }
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(payload);
  Serial.print("[AQICN] ");
  Serial.println(aqicnPayload(false));
  if (code >= 200 && code < 300) { // AQICN reports the real outcome in the "status" field of its response
    String response = http.getString();
    StaticJsonDocument<32> filter;
    filter["status"] = true;
    DynamicJsonDocument result(256);
    DeserializationError error = deserializeJson(result, response, DeserializationOption::Filter(filter));
    if (!error && strcmp(result["status"] | "", "ok") == 0) {
      Serial.println("[AQICN] Published sensor data to AQICN");
    } else {
      Serial.print("[AQICN] Failed to publish sensor data to AQICN. Response: ");
      Serial.println(response);
    }
  } else {
    httpRequestSucceeded("[AQICN]", "AQICN", http, code);
  }
  http.end();
}

void readPMS() { // Function that reads data from the PMS7003
  while (pmsSerial.available()) { pmsSerial.read(); }
  pms.requestRead(); // Now get the real data
  
  if (pms.readUntil(data)) {
    int PM1 = data.PM_AE_UG_1_0;
    int PM2_5 = data.PM_AE_UG_2_5;
    int PM10 = data.PM_AE_UG_10_0;

    avgPM1 = pm1.reading(PM1);
    avgPM25 = pm25.reading(PM2_5);
    avgPM10 = pm10.reading(PM10);

    // Assign a text value of how good the air is based on current value
    // http://www.amskv.sepa.gov.rs/kriterijumi.php
    if (PM10 <= 20) {
      airQualityRaw = "Excellent";
    } else if (PM10 >= 21 && PM10 <= 40) {
      airQualityRaw = "Good";
    } else if (PM10 >= 41 && PM10 <= 50) {
      airQualityRaw = "Acceptable";
    } else if (PM10 >= 51 && PM10 <= 100) {
      airQualityRaw = "Polluted";
    } else if (PM10 > 100) {
      airQualityRaw = "Very Polluted";
    }

    // Assign a text value of how good the air is based on average value
    // http://www.amskv.sepa.gov.rs/kriterijumi.php
    if (avgPM10 <= 20) {
      airQuality = "Excellent";
    } else if (avgPM10 >= 21 && avgPM10 <= 40) {
      airQuality = "Good";
    } else if (avgPM10 >= 41 && avgPM10 <= 50) {
      airQuality = "Acceptable";
    } else if (avgPM10 >= 51 && avgPM10 <= 100) {
      airQuality = "Polluted";
    } else if (avgPM10 > 100) {
      airQuality = "Very Polluted";
    }

    // Print via SERIAL
    Serial.print("Air Quality is ");
    Serial.print(airQualityRaw);
    Serial.print(" (Average: ");
    Serial.print(airQuality);
    Serial.println(")");
    Serial.print("PM 1:          ");
    Serial.print(PM1);
    Serial.print(" µg/m³ (Average: ");
    Serial.print(avgPM1);
    Serial.println(")");
    Serial.print("PM 2.5:        ");
    Serial.print(PM2_5);
    Serial.print(" µg/m³ (Average: ");
    Serial.print(avgPM25);
    Serial.println(")");
    Serial.print("PM 10:         ");
    Serial.print(PM10);
    Serial.print(" µg/m³ (Average: ");
    Serial.print(avgPM10);
    Serial.println(")");

    pmsSensorRetry = 0;
    if (!pmsSensorOnline) {
      pmsSensorOnline = true;
      Serial.println("[PMS] Air Quality Sensor (PMS7003) seems to be back online!");
    }
  } else {
    if (pmsSensorOnline) {
      Serial.println("[PMS] Air Quality Sensor (PMS7003) returned no data on data request this time.");
      pmsSensorRetry++;
      if (pmsSensorRetry > sensorRetriesUntilConsideredOffline) {
        pmsSensorOnline = false;
        Serial.println("[PMS] Air Quality Sensor (PMS7003) seems to be offline!");
        pm1.reset();
        pm25.reset();
        pm10.reset();
        initPMS();
      }
    } else {
      Serial.println("[PMS] Air Quality Sensor (PMS7003) is offline.");
      initPMS();
    }
  }
}

void readBME() { // Function for reading data from the BME280 Sensor (or BMP280, which is the same but without humidity)
  float temperatureRaw = bme.readTemperature();
  float temperature    = temperatureRaw + bmeTemperatureOffset;
  float humidityRaw    = bmeHasHumidity ? bme.readHumidity() : 0;
  float humidity       = humidityRaw * exp(243.12 * 17.62 * (temperatureRaw - temperature) / (243.12 + temperatureRaw) / (243.12 + temperature)); // Compensates the RH in accordance to temperature offset so the RH isn't wrong when the temp is offset
  float pressure       = bme.readPressure() / 100.0F;
  // A reading is checked for sanity using humidity. BMP280 has no humidity, so pressure (it measures 300-1100 mbar) is used instead.
  bool  readingValid   = temperatureRaw > -100 && temperatureRaw < 150 && (bmeHasHumidity ? (humidity >= 0 && humidity <= 100) : (pressure >= 300 && pressure <= 1100));

  if (readingValid) {
    avgTemperature = temp.reading(temperature*100);
    avgTemperature = avgTemperature/100;
    if (bmeHasHumidity) {
      avgHumidity  = hum.reading(humidity*100);
      avgHumidity  = avgHumidity/100;
    }
    avgPressure    = pres.reading(pressure*100);
    avgPressure    = avgPressure/100;

    Serial.print("Temperature:   ");
    Serial.print(temperature);
    Serial.print("°C (Average: ");
    Serial.print(avgTemperature);
    Serial.print(", Raw: ");
    Serial.print(temperatureRaw);
    Serial.print(", Offset: ");
    Serial.print(bmeTemperatureOffset);
    Serial.println(")");
    if (bmeHasHumidity) {
      Serial.print("Humidity:      ");
      Serial.print(humidity);
      Serial.print(" % (Average: ");
      Serial.print(avgHumidity);
      Serial.print(", Raw: ");
      Serial.print(humidityRaw);
      Serial.println(")");
    }
    Serial.print("Pressure:      ");
    Serial.print(pressure);
    Serial.print(" mbar (Average: ");
    Serial.print(avgPressure);
    Serial.println(")");

    bmeSensorRetry = 0;
    if (!bmeSensorOnline) {
      bmeSensorOnline = true;
      Serial.println("[BME] Temperature/Humidity/Pressure Sensor (BME280) is back online!");
    }
  } else {
    if (bmeSensorOnline) {
      Serial.println("[BME] Temperature/Humidity/Pressure Sensor (BME280) returned no data this time.");
      bmeSensorRetry++;
      if (bmeSensorRetry > sensorRetriesUntilConsideredOffline) {
        bmeSensorOnline = false;
        Serial.println("[BME] Temperature/Humidity/Pressure Sensor (BME280) seems to be offline!");
        temp.reset();
        hum.reset();
        pres.reset();
        initBME();
      }
    } else {
      Serial.println("[BME] Temperature/Humidity/Pressure Sensor (BME280) is offline.");
      initBME();
    }
  }
}

void pmsPower(bool state) { // Controls sleep state of PMS sensor
  if (state) {
    pms.wakeUp();
    pms.passiveMode();
    pmsWoken = true;
  } else {
    pmsSerial.flush();
    unsigned long now = millis();
    while(millis() < now + 100);
    pmsWoken = false;
    pms.sleep();
  }
}
 
void changeInterval(int interval) { // Changes sensor data reporting interval
  if (interval > 5 && interval <= 60) {
    dataPublishInterval = interval;
    pmsNoSleep = false;
    Serial.print("[DATA] Device reporting interval set to ");
    Serial.print(interval);
    Serial.println(" minutes");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    publishDiagnosticData();
  } else if (interval <= 1) {
    dataPublishInterval = 1;
    pmsNoSleep = true;
    pmsPower(true);
    Serial.println("[DATA] Reporting interval set to 1 minute (minimum).");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    Serial.println("[DATA] This prevents sleeping of Air Quality Sensor and reduces its lifespan.");
    publishDiagnosticData();
  } else if (interval <= 5) {
    dataPublishInterval = interval;
    pmsNoSleep = true;
    pmsPower(true);
    Serial.print("[DATA] Device reporting interval set to ");
    Serial.print(interval);
    Serial.println(" minutes");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    Serial.println("[DATA] This prevents sleeping of Air Quality Sensor and reduces its lifespan.");
    publishDiagnosticData();
  } else if (interval >= 60) {
    dataPublishInterval = 60;
    pmsNoSleep = false;
    Serial.print("[DATA] Device reporting interval set to ");
    Serial.print(dataPublishInterval);
    Serial.println(" minutes");
    Serial.print("[DATA] Sensor data will be read every ");
    Serial.print(readIntervalSeconds());
    Serial.println(" seconds for averaging.");
    publishDiagnosticData();
  }
}

void publishDiagnosticData() { // Publishes diagnostic data to AllThingsTalk
  if (!wifiConnectionLost) {
    if (!mqttConnectionLost) {
      char JSONmessageBuffer[256];
      DynamicJsonDocument doc(256);
      JsonObject dataPublishIntervalJson = doc.createNestedObject(INTERVAL_ASSET);
      dataPublishIntervalJson["value"] = dataPublishInterval;
      JsonObject firmwareJson = doc.createNestedObject(FIRMWARE_ASSET);
      firmwareJson["value"] = firmwareVersion;
      JsonObject wifiJson = doc.createNestedObject(WIFI_SIGNAL_ASSET);
      wifiJson["value"] = wifiSignal();
      JsonObject tempOffsetJson = doc.createNestedObject(TEMP_OFFSET_ASSET);
      tempOffsetJson["value"] = bmeTemperatureOffset;
      serializeJson(doc, JSONmessageBuffer);
    
      char topic[256];
      snprintf(topic, sizeof topic, "%s%s%s", "device/", deviceId, "/state");
      mqtt.publish(topic, JSONmessageBuffer, false);
      Serial.print("[DATA] Published diagnostic data to AllThingsTalk: ");
      Serial.println(JSONmessageBuffer);
    } else {
      Serial.println("[DATA] Can't send diagnostic data because Klimerko is not connected to AllThingsTalk");
    }
  } else {
    Serial.println("[DATA] Can't send diagnostic data because Klimerko is not connected to WiFi");
  }
}

unsigned long readIntervalMillis() {
  unsigned long result = (dataPublishInterval * 60000) / sensorAverageSamples;
  return result;
}

int readIntervalSeconds() {
  int result = (dataPublishInterval * 60) / sensorAverageSamples;
  return result;
}

void restoreData() { // Restores AllThingsTalk credentials from EEPROM as well as temperature offset data
  char okCreds[2+1];
  char okOffset[2+1];
  EEPROM.begin(EEPROMsize);
  EEPROM.get(EEPROM_attStartAddress, deviceId);
  EEPROM.get(EEPROM_attStartAddress+sizeof(deviceId), deviceToken);
  EEPROM.get(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken), okCreds);
  EEPROM.get(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken)+sizeof(okCreds), bmeTemperatureOffsetChar);
  EEPROM.get(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken)+sizeof(okCreds)+sizeof(bmeTemperatureOffsetChar), okOffset);
  EEPROM.end();
  if (String(okCreds) != String("OK")) {
    deviceId[0] = 0;
    deviceToken[0] = 0;
    Serial.println("[MEMORY] AllThingsTalk Device ID: Nothing in Memory");
  } else {
    Serial.print("[MEMORY] AllThingsTalk Device ID: ");
    Serial.println(deviceId);
//    portalDeviceID.setValue(deviceId, sizeof(deviceId)); // Set WiFi Configuration Portal to show real value
//    Serial.print("[MEMORY] AllThingsTalk Device Token: ");
//    Serial.println(deviceToken);
//    portalDeviceToken.setValue(deviceToken, sizeof(deviceToken)); // Set WiFi Configuration Portal to show real value
  }
  if (String(okOffset) != String("OK")) {
    Serial.print("[MEMORY] Temperature Offset: Nothing in Memory. Using default: ");
    Serial.println(bmeTemperatureOffset);
    portalTemperatureOffset.setValue(bmeTemperatureOffsetChar, sizeof(bmeTemperatureOffsetChar));
  } else {
    bmeTemperatureOffset = atof(bmeTemperatureOffsetChar); // Store the char that was in memory as a double (lazy)
    portalTemperatureOffset.setValue(bmeTemperatureOffsetChar, sizeof(bmeTemperatureOffsetChar)); // Update the value on WiFi Configuration Portal
    Serial.print("[MEMORY] Temperature Offset: ");
    Serial.print(bmeTemperatureOffsetChar);
    Serial.print("°C (Float: ");
    Serial.print(bmeTemperatureOffset);
    Serial.println("°C)");
  }
}

void saveData() { // Saves new ATT credentials in memory and connects to AllThingsTalk
  Serial.println("[MEMORY] Saving data in persistent memory...");
  bool deviceIdCanBeSaved = false;
  bool deviceTokenCanBeSaved = false;
  bool tempOffsetCanBeSaved = false;

  if (strlen(portalDeviceID.getValue()) >= sizeof(deviceId)) {
    Serial.print("[MEMORY] Won't save Device ID '");
    Serial.print(portalDeviceID.getValue());
    Serial.println("' because it's too long");
  } else if (String(portalDeviceID.getValue()) == "") {
    Serial.println("[MEMORY] Won't save Device ID because it's empty.");
  } else if (String(portalDeviceID.getValue()) == String(deviceId)) {
    Serial.print("[MEMORY] Won't save Device ID '");
    Serial.print(portalDeviceID.getValue());
    Serial.println("' because it's the same as the current one.");
  } else {
    snprintf(deviceId, sizeof(deviceId), "%s", portalDeviceID.getValue());
    Serial.print("[MEMORY] Saving Device ID: ");
    Serial.println(deviceId);
    deviceIdCanBeSaved = true;
  }

  if (strlen(portalDeviceToken.getValue()) >= sizeof(deviceToken)) {
    Serial.println("[MEMORY] Won't save Device Token because it's too long");
  } else if (String(portalDeviceToken.getValue()) == "") {
    Serial.println("[MEMORY] Won't save Device Token because it's empty.");
  } else if (String(portalDeviceToken.getValue()) == String(deviceToken)) {
    Serial.println("[MEMORY] Won't save Device Token because it's the same as the current one.");
  } else {
    snprintf(deviceToken, sizeof(deviceToken), "%s", portalDeviceToken.getValue());
    Serial.println("[MEMORY] Saving Device Token (not shown)");
    deviceTokenCanBeSaved = true;
  }

  if (strlen(portalTemperatureOffset.getValue()) >= sizeof(bmeTemperatureOffsetChar)) {
    Serial.print("[MEMORY] Won't save Temperature Offset '");
    Serial.print(portalTemperatureOffset.getValue());
    Serial.println("' because it's too long.");
  } else if (String(portalTemperatureOffset.getValue()) == String(bmeTemperatureOffsetChar)) {
    Serial.println("[MEMORY] Won't save Temperature Offset because it's the same as current value.");
  } else if (!isNumber(portalTemperatureOffset.getValue())) {
    Serial.print("[MEMORY] Won't save Temperature Offset '");
    Serial.print(portalTemperatureOffset.getValue());
    Serial.println("' because it's not a number.");
  } else if (atof(portalTemperatureOffset.getValue()) > bmeTemperatureOffsetMax) {
    Serial.print("[MEMORY] Won't save Temperature Offset '");
    Serial.print(portalTemperatureOffset.getValue());
    Serial.print("' because it's above the maximum of ");
    Serial.println(bmeTemperatureOffsetMax);
  } else if (atof(portalTemperatureOffset.getValue()) < bmeTemperatureOffsetMin) {
    Serial.print("[MEMORY] Won't save Temperature Offset '");
    Serial.print(portalTemperatureOffset.getValue());
    Serial.print("' because it's below the minimum of ");
    Serial.println(bmeTemperatureOffsetMin);
  } else if (String(portalTemperatureOffset.getValue()) == "") {
    Serial.println("[MEMORY] Won't save Temperature Offset because it's empty.");
  } else {
    snprintf(bmeTemperatureOffsetChar, sizeof(bmeTemperatureOffsetChar), "%s", portalTemperatureOffset.getValue()); // Convert const char* to char array for saving in memory
    portalTemperatureOffset.setValue(bmeTemperatureOffsetChar, sizeof(bmeTemperatureOffsetChar)); // Set WiFi Configuration Portal to show the real value of offset
    bmeTemperatureOffset = atof(bmeTemperatureOffsetChar); // Convert the entered value to double (even though the variable is a float - I know, I know...)
    Serial.print("[MEMORY] Saving Temperature Offset: ");
    Serial.print(bmeTemperatureOffsetChar);
    Serial.print("°C (Float: ");
    Serial.print(bmeTemperatureOffset);
    Serial.println("°C)");
    // Reset average temperature and humidity values in case the offset was changed during device operation since already-existing averaging data would be wrong due to new temperature offset.
    temp.reset();
    hum.reset();
    tempOffsetCanBeSaved = true;
  }

  portalTemperatureOffset.setValue(bmeTemperatureOffsetChar, sizeof(bmeTemperatureOffsetChar)); // Set WiFi Configuration Portal to show real value (in case user entered it wrong and it was disregarded)
  
  if (deviceIdCanBeSaved || deviceTokenCanBeSaved || tempOffsetCanBeSaved) {
    char ok[2+1] = "OK";
    EEPROM.begin(EEPROMsize);
    if (deviceIdCanBeSaved || deviceTokenCanBeSaved) {
      if (deviceIdCanBeSaved) {
        EEPROM.put(EEPROM_attStartAddress, deviceId);
      }
      if (deviceTokenCanBeSaved) {
        EEPROM.put(EEPROM_attStartAddress+sizeof(deviceId), deviceToken);
      }
      EEPROM.put(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken), ok);
    }
    if (tempOffsetCanBeSaved) {
      EEPROM.put(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken)+sizeof(ok), bmeTemperatureOffsetChar);
      EEPROM.put(EEPROM_attStartAddress+sizeof(deviceId)+sizeof(deviceToken)+sizeof(ok)+sizeof(bmeTemperatureOffsetChar), ok);
    }
    if (EEPROM.commit()) {
      Serial.println("[MEMORY] Data saved.");
      EEPROM.end();
    } else {
      Serial.println("[MEMORY] Data couldn't be saved to memory.");
      EEPROM.end();
    }
  }
}

bool isNumber(const char* value) {
  if (value[0] != '-' && value[0] != '+' && !isDigit(value[0])) {
    return false;
  }
  if (value[1] != '\0') {
    int i = 1;
    do {
      if (!isDigit(value[i]) && value[i] != '.') {
        return false;
      }
      i++;
    } while(value[i] != '\0');
  }
  return true;
}

void connectAfterSavingData() {
  connectMQTT();
}

void factoryReset() { // Deletes WiFi and AllThingsTalk credentials and reboots Klimerko
  for (int i=0;i<40;i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(50);
    digitalWrite(LED_BUILTIN, LOW);
    delay(50);
  }
  wm.resetSettings();
  ESP.eraseConfig();
  EEPROM.begin(EEPROMsize);
  for (int i=EEPROM_attStartAddress; i <= sizeof(deviceId)+sizeof(deviceToken)+3+sizeof(bmeTemperatureOffsetChar)+3; i++) {
    EEPROM.write(i, 0);
  }
  EEPROM.commit();
  EEPROM.end();
  Serial.println("[SYSTEM] Klimerko has been factory reset. All data has been erased. Rebooting in 5 seconds.");
  delay(5000);
  ESP.restart();
}

void wifiConfigWebServerStarted() {
  wm.server->on("/exit", wifiConfigStop); // If user presses Exit, turn off WiFi Configuration Portal.
}

void wifiConfigStarted(WiFiManager *wm) { // Called once WiFi Configuration Portal is started
  wifiConfigActiveSince = millis();
}

void wifiConfigStart() { // Starts WiFi Configuration Portal
  if (!wm.getConfigPortalActive()) {
    Serial.println("[WIFICONFIG] Entering WiFi Configuration Mode...");
    wm.startConfigPortal(klimerkoID, wifiConfigPortalPassword);
    Serial.println("[WIFICONFIG] WiFi Configuration Mode Activated!");
  } else {
    Serial.println("[WIFICONFIG] WiFi Configuration Mode already active!");
  }
  Serial.print("[WIFICONFIG] Use your computer or smartphone to connect to WiFi network '");
  Serial.print(klimerkoID);
  Serial.print("' (password: '");
  Serial.print(wifiConfigPortalPassword);
  Serial.println("') to configure your Klimerko.");
}

void wifiConfigStop() { // Stops WiFi Configuration Portal
  if (wm.getConfigPortalActive()) {
    wm.stopConfigPortal();
    Serial.println("[WIFICONFIG] WiFi Configuration Portal has been stopped.");
  } else {
    Serial.println("[WIFICONFIG] Can't stop WiFi Configuration Portal because it's not running.");
  }
}

void wifiConfigLoop() { // Keep WiFi Configurartion mode portal in the loop if it's supposed to be active
  if (wm.getConfigPortalActive()) {
    wm.process();
     if (millis() - wifiConfigActiveSince >= wifiConfigTimeout * 1000) {
       Serial.println("[WIFICONFIG] WiFi Configuration Mode Expired.");
       wifiConfigStop();
     }
  }
}

void buttonLoop() { // Handles the FLASH button and all it's features
  buttonCurrentState = digitalRead(BUTTON_PIN);
  if (buttonLastState == HIGH && buttonCurrentState == LOW) {
    buttonPressedTime = millis();
    buttonPressed = true;
    buttonLongPressDetected = false;
    // Button is being pressed at the moment
  } else if (buttonLastState == LOW && buttonCurrentState == HIGH) {
    buttonReleasedTime = millis();
    buttonPressed = false;
    long buttonPressDuration = buttonReleasedTime - buttonPressedTime;
    if (buttonPressDuration > buttonShortPressTime && buttonPressDuration < buttonMediumPressTime && buttonPressDuration < buttonLongPressTime) {
      Serial.println("[BUTTON] Short Press Detected!");
      wifiConfigStop();
    } else if (buttonPressDuration > buttonShortPressTime && buttonPressDuration > buttonMediumPressTime && buttonPressDuration < buttonLongPressTime) {
      Serial.println("[BUTTON] Long Press Detected!");
      wifiConfigStart();
    }
  }

  if (buttonPressed && !buttonLongPressDetected) {
    if (millis() - buttonPressedTime > buttonLongPressTime) {
      buttonLongPressDetected = true;
      Serial.println("[BUTTON] Super Long Press Detected!");
      factoryReset();
    }
  }
  buttonLastState = buttonCurrentState;
}

void ledLoop() { // Handles status LED
  if (ledSuccessBlink) {
    for (int i=0;i<6;i++) {
      digitalWrite(LED_BUILTIN, LOW);
      delay(100);
      digitalWrite(LED_BUILTIN, HIGH);
      delay(100);
    }
    ledSuccessBlink = false;
  }
  
  if (wm.getConfigPortalActive()) {
    ledState = true;
  } else {
    if (wifiConnectionLost || (attConfigured() && mqttConnectionLost)) {
      if (millis() - ledLastUpdate >= ledBlinkInterval) {
        ledState = !ledState;
        ledLastUpdate = millis();
      }
    } else {
      ledState = false;
    }
  }
  
  if (ledState) {
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    digitalWrite(LED_BUILTIN, HIGH);
  }
}

String extractAssetNameFromTopic(String topic) {
  const int devicePrefixLength = 38;
  const int stateSuffixLength = 8;
  return topic.substring(devicePrefixLength, topic.length()-stateSuffixLength);
}

void mqttCallback(char* p_topic, byte* p_payload, unsigned int p_length) {
  Serial.println("[MQTT] Message Received from AllThingsTalk");
  String topic(p_topic);
  
  // Deserialize JSON
  DynamicJsonDocument doc(256);
  auto error = deserializeJson(doc, (const char*)p_payload, p_length); // Reads exactly p_length bytes, so oversized messages can't overflow anything
  if (error) {
      Serial.print("[MQTT] Parsing JSON failed. Code: ");
      Serial.println(error.c_str());
      return;
  }

  String asset = extractAssetNameFromTopic(topic);
//  Serial.print("[MQTT] Asset Name: ");
//  Serial.println(asset);

  if (asset == INTERVAL_ASSET) {
    int value = doc["value"];
    changeInterval(value);
  }
}

String wifiSignal() {
  if (!wifiConnectionLost) {
    int signal = WiFi.RSSI();
    String signalString;
    if (signal < -87) {
        signalString = "Horrible";
    } else if (signal >= -87 && signal <= -80) {
        signalString = "Bad";
    } else if (signal > -80 && signal <= -70) {
        signalString = "Decent";
    } else if (signal > -70 && signal <= -55) {
        signalString = "Good";
    } else if (signal > -55) {
        signalString = "Excellent";
    } else {
        signalString = "Error";
    }
    return signalString;
  }
  return "Error";
}

void initPMS() {
  pmsSerial.begin(9600);
  pmsPower(true);
}

void initBME() { // Works with both BME280 and BMP280 (many modules sold as BME280 are actually BMP280)
  if (bme.begin(0x76)) {
    bmeHasHumidity = bme.chipID() != 0x58; // 0x58 = BMP280, 0x60 = BME280
    if (!bmeHasHumidity) {
      Serial.println("[BME] The connected sensor is a BMP280, not a BME280. Temperature and pressure will be measured, but not humidity.");
    }
  }
}

void generateID() {
  snprintf(klimerkoID, sizeof(klimerkoID), "%s%i", "KLIMERKO-", ESP.getChipId());
  Serial.print("[ID] Unique Klimerko ID: ");
  Serial.println(klimerkoID);
  if (SENSOR_COMMUNITY_SENSOR_UID[0] != '\0') {
    snprintf(sensorCommunityID, sizeof(sensorCommunityID), "%s", SENSOR_COMMUNITY_SENSOR_UID);
  } else {
    snprintf(sensorCommunityID, sizeof(sensorCommunityID), "%s%u", "esp8266-", ESP.getChipId());
  }
}

void printServicesInfo() { // Shows which of the optional services from klimerko_config.h are in use
  Serial.print("[SC] sensor.community: ");
  if (SENSOR_COMMUNITY_ENABLED) {
    Serial.print("Enabled. sensor.community Sensor ID: ");
    Serial.print(sensorCommunityID);
    Serial.println(" (must match the one registered at https://devices.sensor.community)");
  } else {
    Serial.println("Disabled");
  }
  Serial.print("[OSEM] openSenseMap: ");
  if (openSenseMapEnabled()) {
    Serial.print("Enabled. senseBox ID: ");
    Serial.println(OPENSENSEMAP_BOX_ID);
  } else {
    Serial.println("Disabled");
  }
  Serial.print("[AQICN] AQICN: ");
  if (aqicnEnabled()) {
    Serial.print("Enabled. Station ID: ");
    Serial.println(klimerkoID);
  } else {
    Serial.println("Disabled");
  }
}

void mqttSubscribeTopics() {
  char command_topic[256];
  snprintf(command_topic, sizeof command_topic, "%s%s%s", "device/", deviceId, "/asset/+/command");
  mqtt.subscribe(command_topic);
}

bool connectMQTT() {
  if (!wifiConnectionLost && attConfigured()) {
    Serial.print("[MQTT] Connecting to AllThingsTalk... ");
    if (mqtt.connect(klimerkoID, deviceToken, MQTT_PASSWORD)) {
      Serial.println("Connected!");
      if (mqttConnectionLost) {
        mqttConnectionLost = false;
        ledSuccessBlink = true;
      }
      mqttSubscribeTopics();
      publishDiagnosticData();
      return true;
    } else {
      Serial.print("Failed! Reason: ");
      Serial.println(mqtt.state());
      mqttConnectionLost = true;
      return false;
    }
  }
  return false;
}

void maintainMQTT() {
  mqtt.loop();
  if (mqtt.connected()) {
    if (mqttConnectionLost) {
      mqttConnectionLost = false;
      publishDiagnosticData();
    }
  } else {
    if (!mqttConnectionLost) {
      if (wifiConnectionLost) {
        Serial.println("[MQTT] Lost connection due to WiFi!");
      } else {
        Serial.print("[MQTT] Lost Connection. Reason: ");
        Serial.println(mqtt.state());
      }
      mqttConnectionLost = true;
    }
    if (millis() - mqttReconnectLastAttempt >= mqttReconnectInterval * 1000 && !wifiConnectionLost) {
      connectMQTT();
      mqttReconnectLastAttempt = millis();
    }
  }
}

bool initMQTT() {
  mqtt.setBufferSize(MQTT_MAX_MESSAGE_SIZE);
  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setKeepAlive(30);
  mqtt.setCallback(mqttCallback);
  if (!attConfigured()) {
    Serial.println("[MQTT] AllThingsTalk credentials aren't set, so AllThingsTalk won't be used until they are.");
  }
  return connectMQTT();
}

void applyManualWiFi() { // Stores WiFi credentials from klimerko_config.h (if filled in) so they're used instead of the ones from WiFi Configuration Portal
  if (WIFI_SSID[0] == '\0') {
    return;
  }
  if (WiFi.SSID() == WIFI_SSID && WiFi.psk() == WIFI_PASSWORD) {
    return; // Already stored
  }
  Serial.print("[WiFi] Storing WiFi credentials from klimerko_config.h for network: ");
  Serial.println(WIFI_SSID);
  WiFi.persistent(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.persistent(false);
}

bool connectWiFi() {
  Serial.print("[WiFi] Connecting to WiFi... ");
  if(!wm.autoConnect(klimerkoID, wifiConfigPortalPassword)) {
    Serial.print("Failed! Reason: ");
    Serial.println(WiFi.status());
    wifiConnectionLost = true;
    return false;
  } else {
    Serial.print("Connected! IP: ");
    Serial.println(WiFi.localIP());
    wifiConnectionLost = false;
    ledSuccessBlink = true;
    return true;
  }
}

void maintainWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    if (wifiConnectionLost) {
      Serial.print("[WiFi] Connection Re-Established! IP: ");
      Serial.println(WiFi.localIP());
      wifiConnectionLost = false;
      ledSuccessBlink = true;
    }
  } else {
    if (!wifiConnectionLost) {
      Serial.print("[WiFi] Connection Lost! Reason: ");
      Serial.println(WiFi.status());
      wifiConnectionLost = true;
    }
    // AutoReconnect handles this, this here exists as backup
    if (millis() - wifiReconnectLastAttempt >= wifiReconnectInterval * 1000 && !wm.getConfigPortalActive()) {
      connectWiFi();
      wifiReconnectLastAttempt = millis();
    }
  }
}

void initWiFi() {
  wm.setDebugOutput(false);
  wm.addParameter(&portalDeviceID);
  wm.addParameter(&portalDeviceToken);
  wm.addParameter(&portalTemperatureOffset);
  wm.addParameter(&portalDisplayFirmwareVersion);
  wm.addParameter(&portalDisplayCredits);
  wm.setSaveParamsCallback(saveData);
  wm.setSaveConfigCallback(connectAfterSavingData);
  wm.setWebServerCallback(wifiConfigWebServerStarted);
  wm.setAPCallback(wifiConfigStarted);
  wm.setConfigPortalBlocking(false);
  wm.setConfigPortalTimeout(wifiConfigTimeout);
  wm.setConnectRetries(2);
  wm.setConnectTimeout(5);
  wm.setDarkMode(true);
  wm.setTitle("Klimerko");
  wm.setHostname(klimerkoID);
  wm.setCountry("RS");
  wm.setEnableConfigPortal(false);
  wm.setParamsPage(false);
  wm.setSaveConnect(true);
  wm.setBreakAfterConfig(true);
  wm.setWiFiAutoReconnect(true);
  WiFi.mode(WIFI_STA);
  applyManualWiFi();
  Serial.print("[MEMORY] WiFi SSID: ");
  if (wm.getWiFiIsSaved()) {
    Serial.println((String)wm.getWiFiSSID());
  } else {
    Serial.println("Nothing in Memory");
  }
  connectWiFi();
}

void initAvg() {
  pm1.begin();
  pm25.begin();
  pm10.begin();
  temp.begin();
  hum.begin();
  pres.begin();
}

void initPins() {
  pinMode(BUTTON_PIN, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
}

void setup() {
  Serial.begin(115200);
  Serial.println("");
  Serial.println(" ------------------------------ Project 'KLIMERKO' ------------------------------");
  Serial.println("|                  https://github.com/DesconBelgrade/Klimerko                    |");
  Serial.println("|                               www.klimerko.org                                 |");
  Serial.print("|                           Firmware Version: ");
  Serial.print(firmwareVersion);
  Serial.println("                              |");
  Serial.println("|    Hold NodeMCU FLASH button for 2 seconds to enter WiFi Configuration Mode.   |");
  Serial.print("| Sensors are read every ");
  Serial.print(readIntervalSeconds());
  Serial.print(" seconds and averages are published every ");
  Serial.print(dataPublishInterval);
  Serial.println(" minutes. |");
  Serial.println(" --------------------------------------------------------------------------------");
  initAvg();
  initPins();
  initPMS();
  initBME();
  generateID();
  restoreData();
  printServicesInfo();
  initWiFi();
  initMQTT();
  Serial.println("");
}

void loop() {
  sensorLoop();
  maintainWiFi();
  maintainMQTT();
  wifiConfigLoop();
  buttonLoop();
  ledLoop();  
}
