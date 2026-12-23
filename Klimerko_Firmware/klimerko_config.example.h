/*  ------------------------------------ Klimerko Manual Configuration ------------------------------------
 *  Settings that are filled in by hand before uploading the firmware.
 *
 *  HOW TO USE: Make a copy of this file in the same folder, name it "klimerko_config.h" and fill in that copy.
 *  "klimerko_config.h" is used instead of this file when it exists, and it's ignored by git so your WiFi password
 *  and tokens don't end up in the repository. Don't put your real credentials in "klimerko_config.example.h".
 *
 *  Everything here is optional - whatever is left empty/false is simply not used.
 *  AllThingsTalk credentials are still set in WiFi Configuration Mode (FLASH button), not here.
 *  --------------------------------------------------------------------------------------------------------
 */

#ifndef KLIMERKO_CONFIG_H
#define KLIMERKO_CONFIG_H

// -------------------------- WiFi --------------------------------------------------------
// When WIFI_SSID is filled in, these credentials are used on every boot and override the
// ones set in WiFi Configuration Mode. Leave WIFI_SSID empty to keep using WiFi Configuration Mode.
const char*    WIFI_SSID                     = "";
const char*    WIFI_PASSWORD                 = "";

// ---------------------- sensor.community ------------------------------------------------
// No credentials needed. Set this to true, upload the firmware and read the "sensor.community Sensor ID"
// from Serial Monitor (esp8266-XXXXXXX). Register that ID at https://devices.sensor.community
// with sensor types "PMS7003" (pin 1) and "BME280" (pin 11). If your module is actually a BMP280
// (Klimerko says so in Serial Monitor when it starts), register "BMP280" (pin 3) instead.
const bool     SENSOR_COMMUNITY_ENABLED      = false;
// Only fill this in if the sensor is registered on sensor.community under a different ID than the one
// Klimerko generates (esp8266-<chip ID>). It must be exactly the same as the registered one.
const char*    SENSOR_COMMUNITY_SENSOR_UID   = "";

// ------------------------ openSenseMap --------------------------------------------------
// Create a senseBox at https://opensensemap.org with 6 sensors and copy its IDs here.
// Sending to openSenseMap is enabled when OPENSENSEMAP_BOX_ID is filled in.
// Leave a sensor ID empty to skip that measurement.
// Expected units: PM in µg/m³, temperature in °C, humidity in %, pressure in hPa.
const char*    OPENSENSEMAP_BOX_ID           = "";
const char*    OPENSENSEMAP_ACCESS_TOKEN     = ""; // The device's API key (access token) from its settings on openSenseMap. Leave empty if authentication is disabled for the device.
const char*    OPENSENSEMAP_SENSOR_PM1       = "";
const char*    OPENSENSEMAP_SENSOR_PM2_5     = "";
const char*    OPENSENSEMAP_SENSOR_PM10      = "";
const char*    OPENSENSEMAP_SENSOR_TEMPERATURE = "";
const char*    OPENSENSEMAP_SENSOR_HUMIDITY  = "";
const char*    OPENSENSEMAP_SENSOR_PRESSURE  = "";

// --------------------------- AQICN ------------------------------------------------------
// Get a token at https://aqicn.org/data-platform/token and paste it here - that enables sending to AQICN.
// After Klimerko uploads data for the first time, confirm your station at https://aqicn.org/data-feed/verification
// Station name and location are optional here, but AQICN needs the location to put the station on the map.
const char*    AQICN_TOKEN                   = "";
const char*    AQICN_STATION_NAME            = "";  // For example "Klimerko Vracar"
const double   AQICN_LATITUDE                = 0;   // For example 44.816667
const double   AQICN_LONGITUDE               = 0;   // For example 20.460000

#endif
