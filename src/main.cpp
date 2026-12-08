/**
 * @file main.cpp
 * @brief Implementation of an ESP32-based sensor data logger and transmitter.
 *
 * This program is designed to collect data from sensors (e.g., PMS5003, DHT22), log the data in memory and on an SD card,
 * and transmit the data to a remote server using GSM/GPRS. The program supports JSON and CSV data formats for logging
 * and transmission. It also handles network time synchronization and manages failed data transmissions by retrying
 * them later.
 *
 * @details
 * - The program initializes the PMS5003 sensor, DHT22 sensor (if available), and GSM module (if available).
 * - Data is collected at regular intervals and logged in memory or on an SD card.
 * - Data is transmitted to a server at specified intervals.
 * - Failed transmissions are stored and retried later.
 * - The program uses the ArduinoJson library for JSON handling and the TimeLib library for time management.
 * - SD card operations are performed using a custom file handling API.
 *
 * @note The program assumes the presence of specific hardware components, including an SD card module, PMS5003 sensor,
 * and GSM module. It also assumes that the GSM module supports GPRS and can fetch network time.
 *
 * @author Gideon Maina
 *
 * @dependencies
 * - ArduinoJson
 * - TimeLib
 * - PMserial
 * - SD_handler
 * - gsm::QuectelModem and gsm::GsmMqttClient
 * - dhtnew : https://github.com/RobTillaart/DHTNew
 *
 * @hardware
 * - ESP32 microcontroller
 * - PMS5003 sensor
 * - GSM module
 * - SD card module
 * - DHT22 sensor (optional)
 *
 * @todo
 * - Implement support for other network connections (e.g., WiFi, LoRa).
 * - Improve JSON validation logic.
 * - Add error handling for SD card operations.
 * - Optimize memory usage for large data sets.
 * - Improve time handling.
 * - Improve power management for battery-operated devices.
 */

#include "global_configs.h"
#include "helpers.h"
#include "PMserial.h"
#include "utils/SD_handler.h"
#include "utils/gsm/AtClient.h"
#include "utils/gsm/QuectelModem.h"
#include "utils/gsm/GsmMqttClient.h"
#include <TimeLib.h>
#include <ESP32Time.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include "dhtnew.h"
#include "utils/wifi.h"
#include "utils/deviceconfig.h"
#include "webserver/asyncserver.h"
#include "utils/mqtt_wifi.h"
#include "utils/homeassistant.h"
#include "utils/mozilla_ca_bundle.h"

namespace
{
    gsm::SerialConfig makeGsmSerialConfig()
    {
        gsm::SerialConfig config;
#ifdef QUECTEL_PWR_KEY
        config.powerKeyPin = QUECTEL_PWR_KEY;
#endif
#ifdef GSM_RST_PIN
        config.resetPin = GSM_RST_PIN;
        // Board-tested MCU waveform; the modem-side RESET_N polarity differs.
        config.resetSequence = gsm::ResetSequence::LowHighLow;
#endif
#ifdef MCU_RXD
        config.rxPin = MCU_RXD;
#endif
#ifdef MCU_TXD
        config.txPin = MCU_TXD;
#endif
#ifdef GSM_DEBUG
        config.debugEnabled = GSM_DEBUG;
#endif
        return config;
    }

    // One modem channel, owned by this translation unit and used from setup()/loop().
    // Construction order keeps each dependency alive for all of its consumers.
    HardwareSerial modemSerial(2);
    gsm::AtClient modemAt(modemSerial, Serial);
    gsm::QuectelModem modem(modemAt, Serial, makeGsmSerialConfig());
    gsm::GsmMqttClient gsmMqtt(modemAt, Serial, modem.failures());
    gsm::RuntimeInfo gsmRuntimeInfo;
    bool gsmMqttSubscriptionReady = false; // Configuration topic on MQTT_CLIENT_ID.
} // namespace

size_t max_wifi_hotspots_size = sizeof(struct_wifiInfo) * 20;
struct struct_wifiInfo *wifiInfo = (struct_wifiInfo *)malloc(max_wifi_hotspots_size);
uint8_t count_wifiInfo;

DHTNEW dht(ONEWIRE_PIN);                           // DHT sensor, pin, type
SerialPM pms(PMS5003, PM_SERIAL_RX, PM_SERIAL_TX); // PMSx003, RX, TX

const unsigned long ONE_DAY_IN_MS = 24 * 60 * 60 * 1000;
const unsigned long DURATION_BEFORE_FORCED_RESTART_MS = ONE_DAY_IN_MS * 28; // force a reboot every month /
const unsigned long SEND_TELEMETRY_INTERVAL_MS = 30 * 60 * 1000;            // 30 minutes

unsigned long act_milli;
unsigned long last_read_sensors_data = 0;
int sampling_interval = 5 * 60 * 1000; // 5 minutes
unsigned long starttime, boottime = 0;
unsigned sending_intervall_ms = 30 * 60 * 1000; // 30 minutes
unsigned long count_sends = 0;
unsigned long last_send_telemetry = 0;
bool boot_telemetry_sent = false;                        // Tracks if telemetry has been sent on boot
const unsigned long BOOT_TELEMETRY_DELAY_MS = 30 * 1000; // 30 seconds - time to allow connections to establish

char csv_header[255] = "timestamp,value_type,value,unit,sensor_type";

bool SD_Attached = false;

char ROOT_DIR[24] = {};
char BASE_SENSORS_DATA_DIR[20] = "/SENSORSDATA";
const char TESTING_SENSORS_DATA_DIR[] = "/TESTING";
char CURRENT_SENSORS_DATA_DIR[128] = {};
char SENSORS_JSON_DATA_PATH[128] = {};
char SENSORS_CSV_DATA_PATH[128] = {};
char SENSORS_FAILED_DATA_SEND_STORE_FILE[40] = "failed_send_payloads.txt";
char SENSORS_FAILED_DATA_SEND_STORE_PATH[128] = {};
char MQTT_TELEMETRY_TOPIC[128] = {};

char esp_chipid[18] = {};
bool send_now = false;
char incoming_topic_store[64];
char incoming_message_store[256];

ESP32Time RTC;
char time_buff[32] = {};
const char *ISO_time_format = "%Y-%m-%dT%H:%M:%S"; // ISO 8601 format
struct datetimetz
{
    tmElements_t datetime;
    time_t timestamp;
    char timezone[6] = {}; // e.g. +0300 // +03
} esp_datetime_tz;

enum SensorAPI_PIN
{
    PMS = PMS_API_PIN,
    DHT = DHT_API_PIN
};

enum DATA_LOGGERS
{
    JSON,
    CSV
};

struct LOGGER
{
    const char *name;
    char *path;
    DATA_LOGGERS type;
    static const int MAX_ENTRIES = 48;
    static const int ENTRY_SIZE = 255;
    char DATA_STORE[MAX_ENTRIES][ENTRY_SIZE] = {};
    int log_count = 0;
} JSON_PAYLOAD_LOGGER, CSV_PAYLOAD_LOGGER;

JsonDocument gsm_info;
JsonDocument device_info;
struct DeviceConfigState DeviceConfigState;
struct DeviceConfig DeviceConfig;

// WiFi credentials
char AP_SSID[64];
const char *AP_PWD = "admin@sensors.cfa";
JsonDocument wifi_info;

/**
 * @brief Communication Manager State
 * Tracks communication status, connectivity, and failover logic
 */
struct CommsManagerState
{
    enum PreferredComm
    {
        NONE = 0,
        WIFI = 1,
        GSM = 2
    } preferredComm;

    uint8_t wifiFailCount;
    uint8_t gsmFailCount;
    uint8_t MAX_RETRY_ATTEMPTS = 10;
    unsigned long lastWiFiAttempt;
    unsigned long lastGSMAttempt;
    unsigned long lastConnectivityCheck; // Last ping check time
    unsigned long reconnectInterval;     // Dynamic interval based on failures
    bool allCommsUnavailable;
    bool wifiOnline;
    bool gsmOnline;
    bool maxReconnectAttemptsReached;
    bool mqttConnectionInitialized;
    unsigned long lastMQTTCheck;
    bool message_received;

    // Initialize state
    void init()
    {
        preferredComm = NONE;
        wifiFailCount = 0;
        gsmFailCount = 0;
        lastWiFiAttempt = 0;
        lastGSMAttempt = 0;
        lastConnectivityCheck = 0;
        reconnectInterval = 60000 * 5; // Start with 5min interval
        allCommsUnavailable = true;
        wifiOnline = false;
        gsmOnline = false;
        maxReconnectAttemptsReached = false;
        mqttConnectionInitialized = false;
    }
} CommsManagerState;

void readDHT();
void getPMSREADINGS();
void printPM_values();
void printPM_Error();
void generateJSON_payload(char *res, JsonDocument &data, const char *timestamp, SensorAPI_PIN pin, size_t size);
bool sendData(const char *data, const int _pin, const char *url);
datetimetz extractDateTime(String datetimeStr);
String formatDateTime(time_t t, String timezone);
String getRTCdatetimetz(const char *format, char *timezone);
void init_memory_loggers();
void init_SD_loggers();
void getMonthName(int month_num, char *month);
void readSendDelete(const char *datafile);
void initCalender(int year, int month);
void updateCalendarFromRTC();
void memoryDataLog(LOGGER &logger, const char *data);
void fileDataLog(LOGGER &logger);
void resetLogger(LOGGER &logger);
void sendFromMemoryLog(LOGGER &logger);
void captureGSMInfo();
void captureWiFiInfo();
void loadInitialConfigs();
void configDeviceFromWiFiConn(); //? get a better name
void initializeAndConfigGSM();
void commsManager();
bool isConnectivityAvailable();
bool pingServer(const char *server, uint16_t port, uint16_t timeout_ms);
void updateCommsPreference();
void initComms();
bool buildMQTTTelemetryPayload(char *mqtt_payload, size_t payload_size);
bool sendGsmMQTTTelemetry(const char *broker, uint16_t port, uint8_t client_id, const char *topic,
                          const char *username, const char *password);
bool initAndSendMQTTTelemetry(const char *broker, uint16_t port, const char *topic, uint8_t client_id,
                              const char *username, const char *password, bool disconnect_after);
bool sendWiFiMQTTTelemetry(const char *broker, uint16_t port, const char *client_id, const char *topic,
                           const char *username, const char *password);
void listenSerial();
void buildDeviceInfoJSON();
void checkIncomingMQTTMessages();
void wifiMQTTCallback(char *topic, byte *payload, unsigned int length);
void processIncomingData();

enum Month
{
    _JAN = 1,
    _FEB = 2,
    _MAR = 3,
    _APR = 4,
    _MAY = 5,
    _JUN = 6,
    _JUL = 7,
    _AUG = 8,
    _SEP = 9,
    _OCT = 10,
    _NOV = 11,
    _DEC = 12
};

int current_year, current_month = 0;

JsonDocument current_sensor_data;
bool time_to_send_telemetry = false;
bool is_boot_telemetry = false;
bool ha_pending_publish_data = false;

void setup()
{
    Serial.begin(115200);
    boottime = millis();
    DeviceConfigState.state = CONFIG_BOOT_INIT;

    uint64_t chipid_num;
    chipid_num = ESP.getEfuseMac();
    snprintf(esp_chipid, sizeof(esp_chipid), "%llX", chipid_num);
    delay(3000);
    Serial.print("ESP32 Chip ID: ");
    Serial.println(esp_chipid);
    strcpy(ROOT_DIR, "/");
    strcat(ROOT_DIR, SENSOR_PREFIX); //? Refactor to copy AP_SSID if it remains unchanged
    strcat(ROOT_DIR, esp_chipid);

    strcat(MQTT_TELEMETRY_TOPIC, MQTT_BASE_TOPIC);
    strcat(MQTT_TELEMETRY_TOPIC, "/");
    strcat(MQTT_TELEMETRY_TOPIC, SENSOR_PREFIX);
    strcat(MQTT_TELEMETRY_TOPIC, esp_chipid);
    // Set Dual Access Point and Station WiFi mode
    WiFi.mode(WIFI_AP_STA); // ToDo: Configure this when not on power saving mode.
    strcat(AP_SSID, SENSOR_PREFIX);
    strcat(AP_SSID, esp_chipid);

    init_memory_loggers();
    Serial.println("Initializing PMS5003 sensor");
    pms.init();
    delay(2000);
    pms.sleep();
    dht.setType(DHTTYPE);

    loadInitialConfigs(); // from global config file after compilation

    if (!LittleFS.begin(true))
    {
        Serial.println("An error has occurred while mounting LittleFS");
    }
    else
    {
        Serial.println("LittleFS mounted successfully. Attempting to override firmware configs with saved configs");
        // Override firmware configs with saveconfigs
        loadSavedDeviceConfigs(false);
        DeviceConfigState.configurationRequired = (!DeviceConfig.useGSM && !DeviceConfig.useWiFi);
    }

    // Device configuration

    if (DeviceConfigState.configurationRequired)
    {
        DeviceConfigState.configurationRequired = false; //? This will be reset by saveConfig()
        // Step 2: Start WiFi AP
        WiFi.softAP(AP_SSID, AP_PWD);
        Serial.print("struct_wifiInfo* wifiInfo size: ");
        Serial.println(max_wifi_hotspots_size);

        wifi_networks_scan(wifiInfo, count_wifiInfo);

        // Step 3: Start Captive Portal & Web Server
        DeviceConfigState.state = CONFIG_CAPTIVE_PORTAL_ACTIVE;
        DeviceConfigState.captivePortalStartTime = millis();
        DeviceConfigState.captivePortalTimeoutMs = 5 * 60 * 1000; // 5 minutes
        // DNS server for captive portal
        dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
        setup_webserver();

        // ToDo: This should probably be spinned in another core
        startCaptivePortal(DeviceConfigState.captivePortalAccessed, DeviceConfigState.captivePortalStartTime, DeviceConfigState.captivePortalTimeoutMs);
    }
    else
    {

        WiFi.softAP(AP_SSID, AP_PWD); // start AP & webserver anyway
        setup_webserver();
    }

    // Check if a user entered new configs from the captive portal
    if (DeviceConfigState.configurationRequired)
    {
        Serial.println("Overriding current configs with captive portal configs");
        loadSavedDeviceConfigs(false);
        DeviceConfigState.configurationRequired = false;
    }

    initComms();

    // Home Assistant integration (MQTT Discovery over WiFi)
    if (DeviceConfigState.wifiConnected && DeviceConfigState.isHAConfigured && DeviceConfig.ha_enabled)
    {
        Serial.println("Initializing Home Assistant integration");
        haManager.setDeviceName(DeviceConfig.ha_device_name);
        haManager.setNodeId(SENSOR_PREFIX, esp_chipid);
        haManager.setConfig(DeviceConfig.ha_mqtt_broker, DeviceConfig.ha_mqtt_port,
                            DeviceConfig.ha_mqtt_username, DeviceConfig.ha_mqtt_password);

        // Register the sensor entities this firmware exposes. The manager stays
        // generic: it only stores keys/names/units, not what they measure.
        haManager.addSensor("temperature", "Temperature", "temperature", "°C", "mdi:thermometer");
        haManager.addSensor("humidity", "Humidity", "humidity", "%", "mdi:water-percent");
        haManager.addSensor("pm1", "PM1", "pm1", "µg/m³", "mdi:blur");
        haManager.addSensor("pm25", "PM2.5", "pm25", "µg/m³", "mdi:blur");
        haManager.addSensor("pm10", "PM10", "pm10", "µg/m³", "mdi:blur");

        haManager.begin();
        DeviceConfigState.isHAConnected = haManager.connect();
    }

// SD INIT
#ifdef REASSIGN_PINS
    SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    if (SD_Init(SD_CS))
    {
#else
    if (SD_Init(-1))
    {
#endif

        SD_Attached = SDattached();
        DeviceConfigState.sdCardInitialized = SD_Attached;

        if (SD_Attached)
        {
            init_SD_loggers();
        }
    }
    else
    {
        DeviceConfigState.sdCardInitialized = false;
    }

    buildDeviceInfoJSON();
    starttime = millis();
}

// ToDo: introduce ESP light sleep mode
void loop()
{
#if defined(SERIAL_DEBUG) && SERIAL_DEBUG
    listenSerial();
#endif

    if (DeviceConfigState.configurationRequired)
    {

        loadSavedDeviceConfigs();
        if (DeviceConfigState.restartRequired)
        {
            Serial.println("New config(s) requries a restart. Restarting...\n\n");
            ESP.restart();
        }
        if (DeviceConfig.ha_enabled)
        {
            haManager.setConfig(DeviceConfig.ha_mqtt_broker, DeviceConfig.ha_mqtt_port,
                                DeviceConfig.ha_mqtt_username, DeviceConfig.ha_mqtt_password);
        }
        DeviceConfigState.configurationRequired = false;
    }
    // Manage communication device and connectivity state
    commsManager();

    act_milli = millis();

    if (DeviceConfig.power_saving_mode)
    {
        if (act_milli - last_read_sensors_data > sampling_interval && !send_now) // only send data after the memory logger is full
        {
            getPMSREADINGS();
            readDHT();
            last_read_sensors_data = millis();
        }
    }
    else
    {
        send_now = act_milli - starttime > sending_intervall_ms;

        if (act_milli - last_read_sensors_data > sampling_interval)
        {
            getPMSREADINGS();
            readDHT();
            last_read_sensors_data = millis();
            ha_pending_publish_data = true;
        }
    }

    if (send_now && CommsManagerState.preferredComm != CommsManagerState.PreferredComm::NONE)
    {

        init_SD_loggers(); // Refresh SD paths in case DeviceConfig.isLive changed at runtime.
        // Send data from memory loggers
        sendFromMemoryLog(JSON_PAYLOAD_LOGGER);
        // send payloads from the files that stores data that failed posting previously
        readSendDelete(SENSORS_FAILED_DATA_SEND_STORE_PATH);

        if (DeviceConfigState.gsmConnected && DeviceConfigState.gsmInternetAvailable)
        {
            modem.sleep();
        }

        starttime = millis();
    }

    if (DeviceConfigState.isMQTTConfigured && !CommsManagerState.allCommsUnavailable)
    {
        // Check if setup is complete and we haven't sent boot telemetry yet
        if (!boot_telemetry_sent && !DeviceConfigState.configurationRequired && millis() - boottime > BOOT_TELEMETRY_DELAY_MS)
        {
            time_to_send_telemetry = true;
            is_boot_telemetry = true;
            Serial.println("Time for boot telemetry send");
        }
        // Check if it's time for regular interval-based telemetry
        else if (millis() - last_send_telemetry > SEND_TELEMETRY_INTERVAL_MS)
        {
            time_to_send_telemetry = true;
            Serial.println("Time for regular interval telemetry send");
        }

        if (time_to_send_telemetry && (CommsManagerState.preferredComm != CommsManagerState.PreferredComm::NONE))
        {
            bool telemetry_sent = false;
            // Try WiFi MQTT first if WiFi is available
            if (DeviceConfigState.wifiConnected && WiFi.status() == WL_CONNECTED)
            {
                Serial.println("Sending telemetry via WiFi MQTT");
                telemetry_sent = sendWiFiMQTTTelemetry(MQTT_BROKER, MQTT_PORT, esp_chipid, MQTT_TELEMETRY_TOPIC, MQTT_USERNAME, MQTT_PASSWORD);
            }
            // Fall back to GSM MQTT if WiFi is not available but GSM is
            else if (DeviceConfigState.gsmConnected && DeviceConfigState.gsmInternetAvailable)
            {
                Serial.println("Sending telemetry via GSM MQTT");
                telemetry_sent = initAndSendMQTTTelemetry(MQTT_BROKER, MQTT_PORT, MQTT_TELEMETRY_TOPIC, MQTT_CLIENT_ID, MQTT_USERNAME, MQTT_PASSWORD, false);
            }
            else
            {
                Serial.println("No internet connectivity available for MQTT telemetry");
            }

            // Update telemetry tracking
            if (is_boot_telemetry && telemetry_sent && !boot_telemetry_sent)
            {
                boot_telemetry_sent = true;
                Serial.println("Boot telemetry sent successfully");
            }

            if (telemetry_sent)
                last_send_telemetry = millis();
            time_to_send_telemetry = false;
        }
    }
    if (CommsManagerState.message_received)
    {
        processIncomingData();
    }
    if (DeviceConfigState.isMQTTConfigured)
        checkIncomingMQTTMessages();

    // Maintain the Home Assistant MQTT connection and publish current sensor data if connected
    if (DeviceConfigState.wifiConnected && DeviceConfigState.isHAConfigured && DeviceConfig.ha_enabled)
    {
        haManager.loop();
        DeviceConfigState.isHAConnected = haManager.isConnected();

        if (ha_pending_publish_data)
        {
            bool published = false;

            JsonVariantConst dht = current_sensor_data["DHT"];
            if (!dht.isNull())
            {
                if (!dht["temperature"].isNull())
                    published |= haManager.publishState("temperature", dht["temperature"].as<float>());
                if (!dht["humidity"].isNull())
                    published |= haManager.publishState("humidity", dht["humidity"].as<float>());
            }

            JsonVariantConst pm = current_sensor_data["PM"];
            if (!pm.isNull())
            {
                if (!pm["PM1"].isNull())
                    published |= haManager.publishState("pm1", pm["PM1"].as<float>());
                if (!pm["PM2.5"].isNull())
                    published |= haManager.publishState("pm25", pm["PM2.5"].as<float>());
                if (!pm["PM10"].isNull())
                    published |= haManager.publishState("pm10", pm["PM10"].as<float>());
            }

            if (published)
                ha_pending_publish_data = false;
        }
    }

    if (millis() - boottime > DURATION_BEFORE_FORCED_RESTART_MS)
    {
        ESP.restart();
    }
}

void readDHT()
{

    delay(2000);
    char resultDHT[255] = {};
    Serial.print("Reading DHT22...");
    uint32_t start = millis();
    int chk = dht.read();
    uint32_t stop = millis();

    switch (chk)
    {
    case DHTLIB_OK:
    {
        uint32_t duration = stop - start;
        Serial.print("DHT read duration: ");
        Serial.println(duration);
        char buf[128] = {};
        float temperature = dht.getTemperature();
        float humidity = dht.getHumidity();
        String datetime = getRTCdatetimetz(ISO_time_format, esp_datetime_tz.timezone);
        sprintf(buf, "Temperature %0.1f C, Humidity %0.1f %% RH", temperature, humidity);

        Serial.println(buf);
        if (datetime != "")
        {
            updateCalendarFromRTC(); // In case we roll into a new year or month.
            // Generate JSON data
            JsonDocument DHT_data_doc;
            JsonArray DHT_data = DHT_data_doc.to<JsonArray>();
            add_value2JSON_array(DHT_data, "temperature", temperature);
            add_value2JSON_array(DHT_data, "humidity", humidity);
            // serializeJsonPretty(DHT_data_doc, Serial);
            generateJSON_payload(resultDHT, DHT_data_doc, datetime.c_str(), SensorAPI_PIN::DHT, sizeof(resultDHT));
            memoryDataLog(JSON_PAYLOAD_LOGGER, resultDHT);

            // Generate CSV data and log to memory
            generateCSV_payload(resultDHT, sizeof(resultDHT), datetime.c_str(), "temperature", temperature, "°C", "DHT22");
            generateCSV_payload(resultDHT, sizeof(resultDHT), datetime.c_str(), "humidity", humidity, "%", "DHT22");
            memoryDataLog(CSV_PAYLOAD_LOGGER, resultDHT);

            // update current sensor data
            JsonObject dht_obj = DHT_data_doc.to<JsonObject>();
            dht_obj["temperature"] = temperature;
            dht_obj["humidity"] = humidity;
            current_sensor_data["DHT"] = dht_obj;
            serializeJsonPretty(current_sensor_data, Serial);
        }

        break;
    }
    case DHTLIB_ERROR_CHECKSUM:
        Serial.print("Checksum error,\t");
        break;
    case DHTLIB_ERROR_TIMEOUT_A:
        Serial.print("Time out A error,\t");
        break;
    case DHTLIB_ERROR_TIMEOUT_B:
        Serial.print("Time out B error,\t");
        break;
    case DHTLIB_ERROR_TIMEOUT_C:
        Serial.print("Time out C error,\t");
        break;
    case DHTLIB_ERROR_TIMEOUT_D:
        Serial.print("Time out D error,\t");
        break;
    case DHTLIB_ERROR_SENSOR_NOT_READY:
        Serial.print("Sensor not ready,\t");
        break;
    case DHTLIB_ERROR_BIT_SHIFT:
        Serial.print("Bit shift error,\t");
        break;
    case DHTLIB_WAITING_FOR_READ:
        Serial.print("Waiting for read,\t");
        break;
    default:
        Serial.print("Unknown: ");
        Serial.print(chk);
        Serial.print(",\t");
        break;
    }
}

void getPMSREADINGS()
{
    pms.wake();
    delay(30000); // wait for 30 seconds warm-up to get an accurate reading

    // pms.sleep();
    char result_PMS[255] = {};
    pms.read();
    if (pms) // Successfull read
    {
        pms.sleep();
        String datetime = getRTCdatetimetz(ISO_time_format, esp_datetime_tz.timezone);

        // print the results
        printPM_values();

        if (datetime == "") // ! extra validation needed now that RTC is being used
        {
            Serial.println("Datetime is empty...discarding data point");
        }
        else
        {
            updateCalendarFromRTC(); // In case we roll into a new year or month.

            // Generate JSON data
            JsonDocument PM_data_doc;
            JsonArray PM_data = PM_data_doc.to<JsonArray>();

            add_value2JSON_array(PM_data, "P0", pms.pm01);
            add_value2JSON_array(PM_data, "P1", pms.pm10);
            add_value2JSON_array(PM_data, "P2", pms.pm25);

            // serializeJsonPretty(PM_data_doc, Serial);
            generateJSON_payload(result_PMS, PM_data_doc, datetime.c_str(), SensorAPI_PIN::PMS, sizeof(result_PMS));

            memoryDataLog(JSON_PAYLOAD_LOGGER, result_PMS);

            // Generate CSV data and log to memory

            generateCSV_payload(result_PMS, sizeof(result_PMS), datetime.c_str(), "PM0", pms.pm01, "ug/m3", "PMS");
            memoryDataLog(CSV_PAYLOAD_LOGGER, result_PMS);
            generateCSV_payload(result_PMS, sizeof(result_PMS), datetime.c_str(), "PM2.5", pms.pm25, "ug/m3", "PMS");
            memoryDataLog(CSV_PAYLOAD_LOGGER, result_PMS);
            generateCSV_payload(result_PMS, sizeof(result_PMS), datetime.c_str(), "PM10", pms.pm10, "ug/m3", "PMS");
            memoryDataLog(CSV_PAYLOAD_LOGGER, result_PMS);

            // update current sensor data
            JsonObject pm_obj = PM_data_doc.to<JsonObject>();
            pm_obj["PM2.5"] = pms.pm25;
            pm_obj["PM10"] = pms.pm10;
            pm_obj["PM1"] = pms.pm01;

            current_sensor_data["PM"] = pm_obj;
        }
    }
    else // something went wrong
    {
        pms.sleep();
        printPM_Error();
    }
}

void printPM_values()
{
    Serial.print(F("PM1.0 "));
    Serial.print(pms.pm01);
    Serial.print(F(", "));
    Serial.print(F("PM2.5 "));
    Serial.print(pms.pm25);
    Serial.print(F(", "));
    Serial.print(F("PM10 "));
    Serial.print(pms.pm10);
    Serial.println(F(" [ug/m3]"));
}

void printPM_Error()
{
    Serial.print(F("Error reading PMS5003 sensor: "));
    switch (pms.status)
    {
    case pms.OK: // should never come here
        break;   // included to compile without warnings
    case pms.ERROR_TIMEOUT:
        Serial.println(F(PMS_ERROR_TIMEOUT));
        break;
    case pms.ERROR_MSG_UNKNOWN:
        Serial.println(F(PMS_ERROR_MSG_UNKNOWN));
        break;
    case pms.ERROR_MSG_HEADER:
        Serial.println(F(PMS_ERROR_MSG_HEADER));
        break;
    case pms.ERROR_MSG_BODY:
        Serial.println(F(PMS_ERROR_MSG_BODY));
        break;
    case pms.ERROR_MSG_START:
        Serial.println(F(PMS_ERROR_MSG_START));
        break;
    case pms.ERROR_MSG_LENGTH:
        Serial.println(F(PMS_ERROR_MSG_LENGTH));
        break;
    case pms.ERROR_MSG_CKSUM:
        Serial.println(F(PMS_ERROR_MSG_CKSUM));
        break;
    case pms.ERROR_PMS_TYPE:
        Serial.println(F(PMS_ERROR_PMS_TYPE));
        break;
    }
}

/**
    @brief Generate JSON payload
    @param res : buffer to store the generated JSON payload
    @param data : JSON document containing the sensor data
    @param timestamp : timestamp of the data
    @param pin : sensor pin type as configured in the API
    @param size : size of the buffer
    @return : void
**/
void generateJSON_payload(char *res, JsonDocument &data, const char *timestamp, SensorAPI_PIN pin, size_t size)
{
    JsonDocument payload;

    payload["software_version"] = "NRZ-2020-129";
    payload["timestamp"] = timestamp;
    payload["sensordatavalues"] = data;

    // char sensor_type[24] = ",\"type\":\"";
    switch (pin)
    {
    case SensorAPI_PIN::PMS:
        // strcat(res, "PMS\"");
        payload["sensor_type"] = "PMS";
        payload["API_PIN"] = pin;
        break;
    case SensorAPI_PIN::DHT:
        // strcat(res, "DHT\"");
        payload["sensor_type"] = "DHT";
        payload["API_PIN"] = pin;
        break;
    default:
        Serial.println("Unsupported sensor pin");
        break;
    }

    serializeJson(payload, res, size);
}

datetimetz extractDateTime(String datetimeStr)
{
    datetimetz dtz;
    dtz.datetime = {0, 0, 0, 0, 0, 0, 0};
    dtz.timestamp = 0;

    // Serial.println("Received date string: " + datetimeStr); //! format looks like "25/02/24,05:55:53+00" and may include the quotes!

    // check if received string is empty
    if (datetimeStr == "")
    {
        Serial.println("Datetime string is empty");

        return dtz;
    }

    // check if the datetime string has leading or trailing quotes
    if (datetimeStr[0] == '"', datetimeStr[datetimeStr.length() - 1] == '"')
    {
        // remove the first and last character of the string (")
        datetimeStr = datetimeStr.substring(1, datetimeStr.length() - 1);
    }

    // Parse the datetime string

    int _year = datetimeStr.substring(0, 2).toInt();
    int _month = datetimeStr.substring(3, 5).toInt();
    int _day = datetimeStr.substring(6, 8).toInt();
    int _hour = datetimeStr.substring(9, 11).toInt();
    int _minute = datetimeStr.substring(12, 14).toInt();
    int _second = datetimeStr.substring(15, 17).toInt();

    // perform sanity check on the parsed values
    if (_year < 0 || _year > 99 || _month < 1 || _month > 12 || _day < 1 || _day > 31 ||
        _hour < 0 || _hour > 23 || _minute < 0 || _minute > 59 || _second < 0 || _second > 59)
    {
        Serial.println("Invalid date/time values");
        return dtz;
    }

#if defined(QUECTEL)

    // time zone = indicates the difference, expressed in quarters of an hour, between the local time and GMT; range: -48 to +56)
    int tz = datetimeStr.substring(18).toInt() / 4;
    String timezone = datetimeStr.substring(17, 18); // extract timezone sign
    if (tz < 10)
    {
        timezone += "0" + String(tz);
    }
    else
    {
        timezone += String(tz);
    }
#else
    String timezone = datetimeStr.substring(17); // +00

#endif
    strncpy(dtz.timezone, timezone.c_str(), 6); // copy timezone to the provided buffer

    Serial.println("Day: " + String(_day));
    Serial.println("Month: " + String(_month));
    Serial.println("Year: " + String(_year));
    Serial.println("Hour: " + String(_hour));
    Serial.println("Minute: " + String(_minute));
    Serial.println("Second: " + String(_second));

    // Adjust year for TimeLib (TimeLib expects years since 1970)
    _year += 2000; // Assuming 24 is 2024
    _year -= 1970;

    dtz.datetime.Second = _second;
    dtz.datetime.Minute = _minute;
    dtz.datetime.Hour = _hour;
    dtz.datetime.Day = _day;
    dtz.datetime.Month = _month;
    dtz.datetime.Year = _year;

    // Create a time_t value
    dtz.timestamp = makeTime(dtz.datetime);
    Serial.print("Parsed timestamp: ");
    Serial.println(dtz.timestamp); // Print the time_t value

    return dtz;
}

String formatDateTime(time_t t, String timezone)
{
    String yearStr = String(year(t)); // Adjust year back to 20xx
    String monthStr = String(month(t));
    String dayStr = String(day(t));
    String hourStr = String(hour(t));
    String minuteStr = String(minute(t));
    String secondStr = String(second(t));

    // Pad with leading zeros if necessary
    if (monthStr.length() == 1)
        monthStr = "0" + monthStr;
    if (dayStr.length() == 1)
        dayStr = "0" + dayStr;
    if (hourStr.length() == 1)
        hourStr = "0" + hourStr;
    if (minuteStr.length() == 1)
        minuteStr = "0" + minuteStr;
    if (secondStr.length() == 1)
        secondStr = "0" + secondStr;

    return yearStr + "-" + monthStr + "-" + dayStr + "T" + hourStr + ":" + minuteStr + ":" + secondStr + timezone;
}

String getRTCdatetimetz(const char *format, char *timezone)
{
    if (!DeviceConfigState.timeSet)
    {
        return "";
    }
    String datetimetz = RTC.getTime(format);
    datetimetz += timezone;
    return datetimetz;
}

/*****************************************************************
 * send data via WiFi                                            *
 *****************************************************************/
/**
    @brief: Send data to the server via WiFi
    @param data : JSON payload to send
    @param _pin : pin number of the sensor as configured in the API
    @param url : full URL of the server endpoint
    @return: true if data is sent successfully, false otherwise
**/
bool sendDataViaWiFi(const char *data, const int _pin, const char *url)
{
    if (!DeviceConfigState.wifiConnected || !DeviceConfigState.wifiInternetAvailable)
    {
        Serial.println("WiFi not connected or no internet available");
        return false;
    }

    char host[128];
    char path[256];
    uint16_t port;
    bool useWiFiSecure;

    if (!parseURL(url, host, sizeof(host), port, path, sizeof(path), useWiFiSecure))
    {
        log_e("URL parsing failed");
        return false;
    }
    // ToDo: Refactor to use WiFiClientSecure if useWiFiSecure is true. This will require additional handling for certificates and may increase memory usage significantly, so it should be implemented with care.

    WiFiClient client;
    char pin[4];
    itoa(_pin, pin, 10);

    // Build HTTP request
    char http_headers[3][40] = {};
    strcat(http_headers[0], "X-PIN: ");
    strcat(http_headers[0], pin);

    strcat(http_headers[1], "X-Sensor: ");
    strcat(http_headers[1], SENSOR_PREFIX);
    strcat(http_headers[1], esp_chipid);
    strcat(http_headers[2], "Content-Type: application/json");

    // Connect to server
    if (!client.connect(host, PORT_CFA))
    {
        Serial.println("WiFi: Failed to connect to server");
        return false;
    }

    // Build HTTP POST request
    String http_request = "POST ";
    http_request += path;
    http_request += " HTTP/1.1\r\n";
    http_request += "Host: ";
    http_request += host;
    http_request += "\r\n";
    http_request += "Content-Length: ";
    http_request += strlen(data);
    http_request += "\r\n";
    http_request += http_headers[0]; // X-PIN
    http_request += "\r\n";
    http_request += http_headers[1]; // X-Sensor
    http_request += "\r\n";
    http_request += http_headers[2]; // Content-Type
    http_request += "\r\n";
    http_request += "Connection: close\r\n";
    http_request += "\r\n";
    http_request += data;

    // Send the request
    client.print(http_request);

    // Wait for response and check status code
    unsigned long timeout = millis() + 10000; // 10 second timeout
    uint16_t statuscode = 0;
    bool parsing_status = false;

    while (client.connected() && millis() < timeout)
    {
        String line = client.readStringUntil('\n');
        if (line.length() == 0)
            break;

        // Parse HTTP status code (first line: HTTP/1.1 200 OK)
        if (!parsing_status && line.startsWith("HTTP/1."))
        {
            int space_pos = line.indexOf(' ');
            if (space_pos > 0)
            {
                String status_str = line.substring(space_pos + 1, space_pos + 4);
                statuscode = status_str.toInt();
                parsing_status = true;
                Serial.print("WiFi: HTTP Status Code: ");
                Serial.println(statuscode);
            }
        }
    }

    client.stop();

    if (statuscode == 200 || statuscode == 201)
    {
        Serial.println("WiFi: Data sent successfully");
        return true;
    }
    else
    {
        Serial.println("WiFi: Data send failed with HTTP status: " + String(statuscode));
        return false;
    }
}

// bool sendDataViaGSM(const char *data, const int _pin, const char *url)
// {
//     return sendDataViaGSM(data, _pin, GSM_HOST, url);
// }

/*****************************************************************
 * send data via GSM                                             *
 *****************************************************************/
/**
    @brief: Send data to the server via GSM/GPRS
    @param data : JSON payload to send
    @param _pin : pin number of the sensor as configured in the API
    @param url : full URL of the server endpoint
    @return: true if data is sent successfully, false otherwise
**/
bool sendDataViaGSM(const char *data, const int _pin, const char *url)
{
    if (!gsm_capable || !DeviceConfigState.gsmInternetAvailable || !modem.state().gprsConnected)
    {
        Serial.println("GSM not capable or GPRS not connected");
        return false;
    }

    char pin[4];
    itoa(_pin, pin, 10);

#ifdef QUECTEL
    char http_headers[3][256] = {};
    strcat(http_headers[0], "X-PIN: ");
    strcat(http_headers[0], pin);

    strcat(http_headers[1], "X-Sensor: ");
    strcat(http_headers[1], SENSOR_PREFIX);
    strcat(http_headers[1], esp_chipid);
    strcat(http_headers[2], "Content-Type: application/json");

    const int statuscode = modem.post(url, http_headers, 3, data, strlen(data));

    if (statuscode == 200 || statuscode == 201)
    {
        Serial.println("GSM: Data sent successfully");
        return true;
    }
    else
    {
        Serial.println("GSM: Data send failed with HTTP status: " + String(statuscode));
        return false;
    }

    // ToDo: close HTTP session/ PDP context
#else
    return false;
#endif
}

/*****************************************************************
 * send data to rest api with fallback                           *
 *****************************************************************/
/**
    @brief: Send data to the server with communication priority and fallback
    @param data : JSON payload to send
    @param _pin : pin number of the sensor as configured in the API
    @param url : url path to send the data
    @return: true if data is sent successfully via any method, false otherwise
    @note: Respects CommunicationPriority order and attempts fallback method if primary fails
**/
bool sendData(const char *data, const int _pin, const char *url)
{
    bool send_result = false;

    // Check if any communication method is available
    if (CommsManagerState.allCommsUnavailable)
    {
        Serial.println("SendData: All communication methods are unavailable - data will be stored for later transmission");
        return false;
    }

    // Use preferred communication method determined by CommsManager
    switch (CommsManagerState.preferredComm)
    {
    case CommsManagerState.PreferredComm::WIFI:
        if (DeviceConfig.useWiFi && CommsManagerState.wifiOnline)
        {
            Serial.println("SendData: Attempting WiFi (preferred)...");
            send_result = sendDataViaWiFi(data, _pin, url);

            if (send_result)
            {
                return true;
            }

            // WiFi failed, try GSM fallback
            CommsManagerState.wifiFailCount++;
            Serial.println("SendData: WiFi failed, attempting GSM fallback...");

            if (DeviceConfig.useGSM && CommsManagerState.gsmOnline)
            {
                send_result = sendDataViaGSM(data, _pin, url);
                if (send_result)
                {
                    CommsManagerState.wifiFailCount = 0; // Reset on success
                    return true;
                }
                CommsManagerState.gsmFailCount++;
            }
        }
        break;

    case CommsManagerState.PreferredComm::GSM:
        if (DeviceConfig.useGSM && CommsManagerState.gsmOnline)
        {
            Serial.println("SendData: Attempting GSM (preferred)...");
            send_result = sendDataViaGSM(data, _pin, url);

            if (send_result)
            {
                return true;
            }

            // GSM failed, try WiFi fallback
            CommsManagerState.gsmFailCount++;
            Serial.println("SendData: GSM failed, attempting WiFi fallback...");

            if (DeviceConfig.useWiFi && CommsManagerState.wifiOnline)
            {
                send_result = sendDataViaWiFi(data, _pin, url);
                if (send_result)
                {
                    CommsManagerState.gsmFailCount = 0; // Reset on success
                    return true;
                }
                CommsManagerState.wifiFailCount++;
            }
        }
        break;

    case CommsManagerState.PreferredComm::NONE:
        // No preferred comms available, attempt either if configured
        if (DeviceConfig.useWiFi && CommsManagerState.wifiOnline)
        {
            Serial.println("SendData: Attempting WiFi (no preferred)...");
            send_result = sendDataViaWiFi(data, _pin, url);
            if (send_result)
                return true;
            CommsManagerState.wifiFailCount++;
        }

        if (DeviceConfig.useGSM && CommsManagerState.gsmOnline)
        {
            Serial.println("SendData: Attempting GSM (no preferred)...");
            send_result = sendDataViaGSM(data, _pin, url);
            if (send_result)
                return true;
            CommsManagerState.gsmFailCount++;
        }
        break;
    }

    if (!send_result)
    {
        Serial.println("SendData: Data transmission failed via all available methods - will retry later");
    }

    return send_result;
}

void init_memory_loggers()
{
    // Initialize memory loggers
    JSON_PAYLOAD_LOGGER.name = "JSON";
    JSON_PAYLOAD_LOGGER.path = SENSORS_JSON_DATA_PATH;
    JSON_PAYLOAD_LOGGER.type = DATA_LOGGERS::JSON;

    CSV_PAYLOAD_LOGGER.name = "CSV";
    CSV_PAYLOAD_LOGGER.path = SENSORS_CSV_DATA_PATH;
    CSV_PAYLOAD_LOGGER.type = DATA_LOGGERS::CSV;
}

static bool shouldUseTestingDataDir()
{
    return !DeviceConfig.isLive;
}

/// @brief Init directories for logging files
void init_SD_loggers()
{
    // Root directory
    createDir(SD, ROOT_DIR);

    char sensors_data_root_dir[128] = {};
    snprintf(sensors_data_root_dir, sizeof(sensors_data_root_dir), "%s%s", ROOT_DIR, BASE_SENSORS_DATA_DIR);
    createDir(SD, sensors_data_root_dir); // Create base sensor directory "/ESP_CHIP_ID/SENSORSDATA"

    bool use_testing_data_dir = shouldUseTestingDataDir();
    char sensors_data_parent_dir[128] = {};
    strcpy(sensors_data_parent_dir, sensors_data_root_dir);

    if (use_testing_data_dir)
    {
        strcat(sensors_data_parent_dir, TESTING_SENSORS_DATA_DIR);
        createDir(SD, sensors_data_parent_dir); // Create testing directory "/ESP_CHIP_ID/SENSORSDATA/TESTING"
    }

    bool use_testing_failed_store = shouldUseTestingDataDir();
    char failed_send_payloads_parent_dir[128] = {};

    if (use_testing_failed_store)
    {
        snprintf(failed_send_payloads_parent_dir, sizeof(failed_send_payloads_parent_dir), "%s%s", sensors_data_root_dir, TESTING_SENSORS_DATA_DIR);
        createDir(SD, failed_send_payloads_parent_dir);
    }
    else
    {
        strcpy(failed_send_payloads_parent_dir, sensors_data_root_dir);
    }

    // Init failed-payload path before the calendar check so retry storage follows the runtime live/testing state.
    snprintf(SENSORS_FAILED_DATA_SEND_STORE_PATH, sizeof(SENSORS_FAILED_DATA_SEND_STORE_PATH), "%s/%s",
             failed_send_payloads_parent_dir, SENSORS_FAILED_DATA_SEND_STORE_FILE);

    if (current_year != 0 && current_month != 0)
    {
        char _year[5] = {};
        snprintf(_year, sizeof(_year), "%d", current_year);
        snprintf(CURRENT_SENSORS_DATA_DIR, sizeof(CURRENT_SENSORS_DATA_DIR), "%s/%s", sensors_data_parent_dir, _year);

        createDir(SD, CURRENT_SENSORS_DATA_DIR); // Create year directory "/ESP_CHIP_ID/SENSORSDATA/2025"
    }

    else
    {
        Serial.println("Year or month not set");
        return;
    }

    memset(SENSORS_JSON_DATA_PATH, 0, sizeof(SENSORS_JSON_DATA_PATH));
    memset(SENSORS_CSV_DATA_PATH, 0, sizeof(SENSORS_CSV_DATA_PATH));
    char month[4] = {};
    getMonthName(current_month, month);

    // Update sensors JSON data path
    snprintf(SENSORS_JSON_DATA_PATH, sizeof(SENSORS_JSON_DATA_PATH), "%s/%s.txt", CURRENT_SENSORS_DATA_DIR, month);

    // Update sensors CSV data path
    snprintf(SENSORS_CSV_DATA_PATH, sizeof(SENSORS_CSV_DATA_PATH), "%s/%s.csv", CURRENT_SENSORS_DATA_DIR, month);

    int _from = 0;
    int _to = 0;
    if (readLine(SD, SENSORS_CSV_DATA_PATH, _to, _from, true) != (String)csv_header)
    {
        appendFile(SD, SENSORS_CSV_DATA_PATH, csv_header);
    }

    // write files to SD
    // writeFile(SD, SENSORS_JSON_DATA_PATH, "");                   // create file if it does not exist
    // writeFile(SD, SENSORS_FAILED_DATA_SEND_STORE_PATH, ""); // create file if it does not exist

    // Debug runtime logger;
}

static void updateLoggerPath(LOGGER &logger)
{
    switch (logger.type)
    {
    case DATA_LOGGERS::JSON:
        logger.path = SENSORS_JSON_DATA_PATH;
        break;
    case DATA_LOGGERS::CSV:
        logger.path = SENSORS_CSV_DATA_PATH;
        break;
    }
}

static void refreshLoggerPath(LOGGER &logger)
{
    init_SD_loggers();
    updateLoggerPath(logger);
}

/**
    @brief convert number of month to name
    @param month_num : range from 1 to 12
    @param month : name of the month
    @return : void
**/
void getMonthName(int month_num, char *month)
{
    switch (month_num)
    {
    case (Month::_JAN):
        strcpy(month, "JAN");
        break;

    case (Month::_FEB):
        strcpy(month, "FEB");
        break;

    case (Month::_MAR):
        strcpy(month, "MAR");
        break;

    case (Month::_APR):
        strcpy(month, "APR");
        break;

    case (Month::_MAY):
        strcpy(month, "MAY");
        break;

    case (Month::_JUN):
        strcpy(month, "JUN");
        break;

    case (Month::_JUL):
        strcpy(month, "JUL");
        break;
    case (Month::_AUG):
        strcpy(month, "AUG");
        break;
    case (Month::_SEP):
        strcpy(month, "SEP");
        break;
    case (Month::_OCT):
        strcpy(month, "OCT");
        break;
    case (Month::_NOV):
        strcpy(month, "NOV");
        break;
    case (Month::_DEC):
        strcpy(month, "DEC");
        break;
    }
}

/// @brief : Read data from SD card and send it to the server
/// @param datafile : file name to read from
/// @return : void
/// @note : The function will read the data from the file and send it to the server. If the send fails, the data will be appended to a temporary file for later sending.
/// @note : The function will also update the file contents to remove the data that was sent successfully.
void readSendDelete(const char *datafile)
{
    String data;
    const char *tempFile = "/temp_sensor_payload.txt";

    Serial.println("Attempting to send data that previoudly failed to send.");

    int next_byte = -1;
    int next_line_index = 0;

    // readline continously
    do
    {

        data = readLine(SD, datafile, next_byte, next_line_index, false);

        if (next_byte == -1) // End of file reached
        {
            Serial.println("End of file read");
        }

        if (!validateJson(data.c_str()))
        {
            Serial.println("Invalid JSON data: " + data);
            continue;
        }

        if (data != "")
        {
            JsonDocument doc;
            deserializeJson(doc, data);        // Extract API_PIN from the JSON data
            int api_pin = doc["API_PIN"] | -1; // Default to -1 if not found

            if (api_pin == -1)
            {
                Serial.println("API_PIN not found in JSON data ");
                continue; // Skip this data if API_PIN is not found
            }
            // Attempt send payload
            // Serial.println("Attempting to send data from SD card: " + data);
            if (!sendData(data.c_str(), api_pin, DeviceConfig.active_api_url))
            {
                // store data in temp file
                appendFile(SD, tempFile, data.c_str(), true);
            }
        }
    } while (next_byte != -1);

    updateFileContents(SD, datafile, tempFile);

    // close files
    closeFile(SD, datafile);
}

void updateCalendarFromRTC()
{
    bool calendarUpdated = false;
    int year = RTC.getYear();
    int month = RTC.getMonth() + 1; // ESP32Time month is 0 based

    if (year > current_year)
    {
        Serial.print("Updating year from: ");
        Serial.print(current_year);
        Serial.print(" to: ");
        Serial.println(year);

        current_year = year;
        current_month = month; // Also update the month. Ideally, Jan.
        calendarUpdated = true;
    }
    else if (month > current_month)
    {
        Serial.print("Updating year from: ");
        Serial.print(current_month);
        Serial.print(" to: ");
        Serial.println(month);

        current_month = month;
        calendarUpdated = true;
    }
    if (calendarUpdated)
    {
        init_SD_loggers();
    }
}

void initCalender(int year, int month)
{
    Serial.print("Initializing calendar with year: ");
    Serial.print(year);
    Serial.print(" and month: ");
    Serial.println(month);
    if (year != 0 && month != 0)
    {
        current_year = year;
        current_month = month;
    }
}

/**
    @brief Log data to memory
    @param logger : logger to log the data to
    @param data : data to log
    @return : void
    @note : The function will log the data to the logger. If the logger is full, it will append the data to a file.
**/
void memoryDataLog(LOGGER &logger, const char *data)
{

    if (logger.log_count < logger.MAX_ENTRIES)
    {
        strcpy(logger.DATA_STORE[logger.log_count], data);
        Serial.println("Logged data: " + String(logger.DATA_STORE[logger.log_count]));
        logger.log_count++;
    }
    else
    {
        Serial.println("Logger data log count exceeded for " + String(logger.name));
        switch (logger.type)
        {
        case DATA_LOGGERS::JSON:
            // Append to JSON file
            fileDataLog(logger);
            send_now = true;
            break;
        case DATA_LOGGERS::CSV:
            fileDataLog(logger);
            resetLogger(logger);
            break;
        }
    }
}

/**
    @brief Log data to file
    @param logger : logger to log the data to
    @return : void
    @note : The function will log the data to the file. If the file is full, it will append the data to a new file.
**/
void fileDataLog(LOGGER &logger)
{
    refreshLoggerPath(logger);
    Serial.println("Logging data to file: " + String(logger.path));
    for (int i = 0; i < logger.MAX_ENTRIES; i++)
    {
        if (strlen(logger.DATA_STORE[i]) != 0)
        {
            appendFile(SD, logger.path, logger.DATA_STORE[i]);
        }
    }
}

/**
    @brief Reset logger
    @param logger : logger to reset
    @return : void
    @note : The function will reset the logger. It will clear the data store and set the log count to 0.
**/
void resetLogger(LOGGER &logger)
{
    logger.log_count = 0;
    memset(logger.DATA_STORE, 0, sizeof(logger.DATA_STORE));
}

/**
    @brief Send data from memory loggers
    @param logger : logger to send data from
    @return : void
    @note : The function will send the data from the logger. If the send fails, the data will be appended to a file for later sending.
**/
void sendFromMemoryLog(LOGGER &logger)
{
    for (int i = 0; i < logger.log_count; i++)
    {
        if (strlen(logger.DATA_STORE[i]) != 0)
        {
            JsonDocument doc;
            deserializeJson(doc, logger.DATA_STORE[i]); // Extract API_PIN from the JSON data
            int api_pin = doc["API_PIN"] | -1;
            if (api_pin != -1)
            {
                if (!sendData(logger.DATA_STORE[i], api_pin, DeviceConfig.active_api_url))
                {
                    // Append to file for sending later // ToDo: Check the state of DeviceConfigState.sdCardInitialized before attempting to write to SD card
                    appendFile(SD, SENSORS_FAILED_DATA_SEND_STORE_PATH, logger.DATA_STORE[i]);
                }
            }

            memset(logger.DATA_STORE[i], '\0', 255);
        }
    }
    logger.log_count = 0;

    //? call resetLogger(logger) to reset the logger
    //? or just clear the memory
}

// Get current sensor data;

JsonDocument getCurrentSensorData()
{
    return current_sensor_data;
}

void captureGSMInfo()
{
    // ToDo: Reduce memory footprint by moving global gsm_info doc to  scoped local variable asyncwebserver
    gsm_info["Network Name"] = gsmRuntimeInfo.operatorName = modem.networkName();
    gsm_info["Signal Strength"] = gsmRuntimeInfo.signalStrength = modem.signalStrength();
    strcpy(gsmRuntimeInfo.simCcid, modem.state().simCcid);
    gsm_info["SIM ICCID"] = gsmRuntimeInfo.simCcid;
    gsm_info["Model ID"] = gsmRuntimeInfo.modelId = modem.modelId();
    gsm_info["Firmware Version"] = gsmRuntimeInfo.firmwareVersion = modem.firmwareVersion();
    gsm_info["IMEI"] = gsmRuntimeInfo.imei = modem.imei();
}

void configDeviceFromWiFiConn()
{

    captureWiFiInfo();

    if (!DeviceConfigState.timeSet)
    {
        // configTime starts NTP asynchronously; wait for a valid clock before using it.
        constexpr uint32_t NTP_TIMEOUT_MS = 10000;
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        struct tm timeInfo = {};
        // getLocalTime rejects uninitialized dates (including 1970).
        if (!getLocalTime(&timeInfo, NTP_TIMEOUT_MS))
        {
            Serial.println("NTP synchronization timed out; RTC and calendar not initialized.");
            return;
        }
        Serial.println("NTP synchronized time: " + String(asctime(&timeInfo)));
        time_t now = time(nullptr);
        RTC.setTime(now);
        initCalender(RTC.getYear(), RTC.getMonth() + 1);
        DeviceConfigState.timeSet = true;
    }
}

void captureWiFiInfo()
{
    wifi_info["SSID"] = WiFi.SSID();
    wifi_info["BSSID"] = WiFi.BSSIDstr();
    wifi_info["Signal Strength"] = WiFi.RSSI();
    wifi_info["IP Address"] = WiFi.localIP().toString();
}

/**
    @brief Initialize and configure GSM module
    @details This function handles GSM serial initialization, GSM module initialization,
             network registration with timeout, GPRS initialization, time fetching, and puts GSM to sleep.
    @return : void
**/
void initializeAndConfigGSM()
{
    DeviceConfigState.state = ConfigurationState::CONFIG_GSM;
    DeviceConfigState.gsmInternetAvailable = false;
    CommsManagerState.gsmOnline = false;
    CommsManagerState.allCommsUnavailable = !CommsManagerState.wifiOnline;
    CommsManagerState.mqttConnectionInitialized = mqttClient.connected();
    gsmMqttSubscriptionReady = false;

    // The UART is shared with modemAt. initialize() owns software reset and
    // hardware recovery, including when this initial AT probe fails.
    if (!modem.beginSerial(modemSerial))
        Serial.println("Initial modem communication unavailable; attempting recovery");

    DeviceConfigState.gsmConnected = modem.initialize(DeviceConfig.sim_pin);
    if (!DeviceConfigState.gsmConnected)
        return;

    // Store the CA certificate in the modem's UFS.
    if (!modem.fileSystem().exists(MOZILLA_PEM_FILENAME))
    {
        Serial.print("Writing modem file: ");
        Serial.println(MOZILLA_PEM_FILENAME);

        if (!modem.fileSystem().writeText(MOZILLA_PEM_FILENAME, MOZILLA_CA_BUNDLE))
        {
            Serial.println("Failed to write to file");
        }
        else
        {
            if (!modem.setCaCertificate(MOZILLA_PEM_FILENAME))
            {
                Serial.println("Failed to set CA certificate for secure connections");
            }
        }
    }
    else
    {
        if (!modem.setCaCertificate(MOZILLA_PEM_FILENAME))
        {
            Serial.println("Failed to set CA certificate for secure connections");
        }
    }

    if (!modemAt.synchronized())
    {
        Serial.println("Modem file transfer lost synchronization; retry GSM initialization");
        DeviceConfigState.gsmConnected = false;
        return;
    }

    const gsm::NetworkMode modes[] = {gsm::NetworkMode::Auto, gsm::NetworkMode::G2, gsm::NetworkMode::G4};
    bool network_registered = false;

    for (auto mode : modes)
    {
        if (modem.setNetworkMode(mode) && modem.registerToNetwork())
        {
            network_registered = true;
            break;
        }
    }

    if (!network_registered)
    {
        Serial.println("Failed to register to GSM network");
        return;
    }

    // GPRS initialization
    DeviceConfigState.gsmInternetAvailable = modem.initializeGprs();
    CommsManagerState.gsmOnline = DeviceConfigState.gsmInternetAvailable;
    CommsManagerState.allCommsUnavailable = !(CommsManagerState.wifiOnline || CommsManagerState.gsmOnline);

    // Fetch network time and update RTC
    if (!DeviceConfigState.timeSet)
    {
        if (modem.getNetworkTime(time_buff, sizeof(time_buff)))
        {
            // Update RTC time and calendar
            Serial.println("GSM Network Time: " + String(time_buff));
            esp_datetime_tz = extractDateTime(String(time_buff));
            RTC.setTime(esp_datetime_tz.timestamp);
            initCalender(RTC.getYear(), RTC.getMonth() + 1);
            DeviceConfigState.timeSet = true;
        }
        else
        {
            Serial.println("Failed to fetch time from network");
        }
    }
    if (DeviceConfigState.gsmInternetAvailable && DeviceConfigState.isMQTTConfigured)
    {
        // initialize() reset the modem, so any previous GSM MQTT session is gone.
        const bool mqttReady = gsmMqtt.configure(MQTT_CLIENT_ID, 1, 1) &&
                               gsmMqtt.open(MQTT_CLIENT_ID, MQTT_BROKER, MQTT_PORT) &&
                               gsmMqtt.connect(MQTT_CLIENT_ID, esp_chipid, MQTT_USERNAME, MQTT_PASSWORD) &&
                               gsmMqtt.subscribe(MQTT_CLIENT_ID, 1, MQTT_SUBSCRIBE_TOPIC, 0);
        gsmMqttSubscriptionReady = mqttReady;
        CommsManagerState.mqttConnectionInitialized = mqttClient.connected() || mqttReady;
    }
    captureGSMInfo();
    modem.sleep();
}

void loadInitialConfigs()
{

#if defined(POWER_SAVING_MODE)
    DeviceConfig.power_saving_mode = POWER_SAVING_MODE;
#endif
#if defined(GSM_APN)
    strncpy(DeviceConfig.gsm_apn, GSM_APN, sizeof(DeviceConfig.gsm_apn) - 1);
    DeviceConfig.gsm_apn[sizeof(DeviceConfig.gsm_apn) - 1] = '\0';
#endif
#if defined(GSM_APN_PWD)
    strncpy(DeviceConfig.gsm_apn_pwd, GSM_APN_PWD, sizeof(DeviceConfig.gsm_apn_pwd) - 1);
    DeviceConfig.gsm_apn_pwd[sizeof(DeviceConfig.gsm_apn_pwd) - 1] = '\0';
#endif
#if defined(WIFI_STA_SSID)
    strncpy(DeviceConfig.wifi_sta_ssid, WIFI_STA_SSID, sizeof(DeviceConfig.wifi_sta_ssid) - 1);
    DeviceConfig.wifi_sta_ssid[sizeof(DeviceConfig.wifi_sta_ssid) - 1] = '\0';
#endif
#if defined(WIFI_STA_PWD)
    strncpy(DeviceConfig.wifi_sta_pwd, WIFI_STA_PWD, sizeof(DeviceConfig.wifi_sta_pwd) - 1);
    DeviceConfig.wifi_sta_pwd[sizeof(DeviceConfig.wifi_sta_pwd) - 1] = '\0';
#endif
#if defined(GSM_PIN)
    strncpy(DeviceConfig.sim_pin, GSM_PIN, sizeof(DeviceConfig.sim_pin) - 1);
    DeviceConfig.sim_pin[sizeof(DeviceConfig.sim_pin) - 1] = '\0';
#endif

    if (gsm_capable)
        DeviceConfig.useGSM = use_gsm;

    DeviceConfig.useWiFi = use_wifi;

    if (!DeviceConfig.useWiFi && !DeviceConfig.useGSM)
        DeviceConfigState.configurationRequired = true;

#if defined(MQTT_BROKER) && defined(MQTT_USERNAME) && defined(MQTT_PASSWORD)
    if (MQTT_BROKER[0] != '\0' && MQTT_USERNAME[0] != '\0' && MQTT_PASSWORD[0] != '\0')
    {
        DeviceConfigState.isMQTTConfigured = true;
    }
#endif

    strcpy(DeviceConfig.production_url, PRODUCTION_URL);
    strcpy(DeviceConfig.staging_url, STAGING_URL);

#if defined(IS_LIVE)
    DeviceConfig.isLive = (IS_LIVE != 0);
    if (DeviceConfig.isLive)
    {
        strcpy(DeviceConfig.active_api_url, DeviceConfig.production_url);
    }
    else
    {
        strcpy(DeviceConfig.active_api_url, DeviceConfig.staging_url);
    }
#else
    DeviceConfig.isLive = false;
    strcpy(DeviceConfig.active_api_url, DeviceConfig.staging_url);
#endif

#if defined(HA_ENABLE)
    DeviceConfig.ha_enabled = (HA_ENABLE != 0);
#endif
#if defined(HA_MQTT_BROKER)
    strncpy(DeviceConfig.ha_mqtt_broker, HA_MQTT_BROKER, sizeof(DeviceConfig.ha_mqtt_broker) - 1);
    DeviceConfig.ha_mqtt_broker[sizeof(DeviceConfig.ha_mqtt_broker) - 1] = '\0';
#endif
#if defined(HA_MQTT_PORT)
    DeviceConfig.ha_mqtt_port = HA_MQTT_PORT;
#endif
#if defined(HA_MQTT_USERNAME)
    strncpy(DeviceConfig.ha_mqtt_username, HA_MQTT_USERNAME, sizeof(DeviceConfig.ha_mqtt_username) - 1);
    DeviceConfig.ha_mqtt_username[sizeof(DeviceConfig.ha_mqtt_username) - 1] = '\0';
#endif
#if defined(HA_MQTT_PASSWORD)
    strncpy(DeviceConfig.ha_mqtt_password, HA_MQTT_PASSWORD, sizeof(DeviceConfig.ha_mqtt_password) - 1);
    DeviceConfig.ha_mqtt_password[sizeof(DeviceConfig.ha_mqtt_password) - 1] = '\0';
#endif

    DeviceConfigState.isHAConfigured = (DeviceConfig.ha_enabled && DeviceConfig.ha_mqtt_broker[0] != '\0');
    Serial.println("Firmware Device Configs:");
    Serial.print("  wifi_sta_ssid: ");
    Serial.println(DeviceConfig.wifi_sta_ssid);
    Serial.print("  wifi_sta_pwd: ");
    Serial.println(DeviceConfig.wifi_sta_pwd);
    Serial.print("  gsm_apn: ");
    Serial.println(DeviceConfig.gsm_apn);
    Serial.print("  gsm_apn_pwd: ");
    Serial.println(DeviceConfig.gsm_apn_pwd);
    Serial.print("  sim_pin: ");
    Serial.println(DeviceConfig.sim_pin);
    Serial.print("  power_saving_mode: ");
    Serial.println(DeviceConfig.power_saving_mode ? "true" : "false");
    Serial.print("  useWiFi: ");
    Serial.println(DeviceConfig.useWiFi ? "true" : "false");
    Serial.print("  useGSM: ");
    Serial.println(DeviceConfig.useGSM ? "true" : "false");
    Serial.print("  isLive: ");
    Serial.println(DeviceConfig.isLive ? "true" : "false");
    Serial.print("  active_api_url: ");
    Serial.println(DeviceConfig.active_api_url);
    Serial.print("  staging_url: ");
    Serial.println(DeviceConfig.staging_url);
    Serial.print("  production_url: ");
    Serial.println(DeviceConfig.production_url);

    // if (DeviceConfig.power_saving_mode)
    //     {
    //         sampling_interval = 15 * 60 * 1000; // 15 minutes
    //         sending_intervall_ms = 60 * 60 * 1000; // 1 hour
    //     }
    // else
    //     {
    //         sampling_interval = 1 * 60 * 1000; // 1 minute
    //         sending_intervall_ms = 5 * 60 * 1000; // 5 minutes
    //     }
}

/**
 * @brief Ping a server to verify internet connectivity
 * @param server : Server address/hostname to ping
 * @param port : Port number (typically 80 for HTTP, 443 for HTTPS)
 * @param timeout_ms : Timeout in milliseconds
 * @return : true if ping successful, false otherwise
 * @note : This function simplistically checks connectivity by attempting a TCP connection
 */
bool pingServer(const char *server, uint16_t port, uint16_t timeout_ms)
{
    if (server == nullptr)
        return false;

    // Try WiFi if available
    if (DeviceConfig.useWiFi && DeviceConfigState.wifiConnected)
    {
        bool wifi_internet_access = wifiHasInternet(server, port, timeout_ms);
        if (wifi_internet_access)
        {
            return true;
        }
    }

    // Try GSM if WiFi failed and GSM is available
    if (DeviceConfig.useGSM && DeviceConfigState.gsmConnected && modem.state().gprsConnected)
    {
        bool ping_success = modem.pingIp(server);

        if (ping_success)
            return true;
    }

    return false;
}

/**
 * @brief Check if any communication method has internet connectivity
 * @details Attempts to ping a known server to verify actual internet availability
 *          Updates DeviceConfigState.wifiOnline and gsmOnline flags
 * @return : true if any communication is available, false if all failed
 */
bool isConnectivityAvailable()
{
    const char *PING_SERVER = "8.8.8.8";
    const uint16_t PING_PORT = 53;
    const uint16_t PING_TIMEOUT = 5000;

    unsigned long now = millis();

    // Perform connectivity check at regular intervals (every 15 minutes) to avoid excessive pinging
    if (now - CommsManagerState.lastConnectivityCheck < 60000 * 15)
    {
        return !CommsManagerState.allCommsUnavailable;
    }

    CommsManagerState.lastConnectivityCheck = now;

    // Check WiFi connectivity
    if (DeviceConfig.useWiFi && DeviceConfigState.wifiConnected)
    {
        CommsManagerState.wifiOnline = pingServer(PING_SERVER, PING_PORT, PING_TIMEOUT);
        if (CommsManagerState.wifiOnline)
        {
            return true;
        }
    }
    else
    {
        CommsManagerState.wifiOnline = false;
    }

    // Check GSM connectivity
    if (DeviceConfig.useGSM && DeviceConfigState.gsmConnected && DeviceConfigState.gsmInternetAvailable)
    {
        CommsManagerState.gsmOnline = pingServer(PING_SERVER, PING_PORT, PING_TIMEOUT);
        if (CommsManagerState.gsmOnline)
        {
            return true;
        }
    }
    else
    {
        CommsManagerState.gsmOnline = false;
    }

    // Both comms unavailable
    CommsManagerState.allCommsUnavailable = !(CommsManagerState.wifiOnline || CommsManagerState.gsmOnline);
    return !CommsManagerState.allCommsUnavailable;
}

/**
 * @brief Update communication preference based on current state
 * @details Determines the best communication method to use based on:
 *          - Device configuration preferences (useWiFi, useGSM)
 *          - Communication priority settings
 *          - Current connectivity status
 *          - Failure counts and retry logic
 */
void updateCommsPreference()
{
    unsigned long now = millis();

    // Determine if we should attempt to reconnect to failed comms
    bool attemptWiFi = (DeviceConfig.wifi_sta_ssid[0] != '\0') && DeviceConfig.useWiFi &&
                       (CommsManagerState.wifiFailCount < CommsManagerState.MAX_RETRY_ATTEMPTS) &&
                       (now - CommsManagerState.lastWiFiAttempt > CommsManagerState.reconnectInterval);

    bool attemptGSM = DeviceConfig.useGSM &&
                      (CommsManagerState.gsmFailCount < CommsManagerState.MAX_RETRY_ATTEMPTS) &&
                      (now - CommsManagerState.lastGSMAttempt > CommsManagerState.reconnectInterval);

    // Determine preferred communication based on priority and online status
    if (CommunicationPriority::WIFI == 0) // WiFi has priority
    {
        if (CommsManagerState.wifiOnline)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::WIFI;
            CommsManagerState.wifiFailCount = 0; // Reset fail count on successful connection
            return;
        }
        else if (CommsManagerState.gsmOnline)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::GSM;
            CommsManagerState.gsmFailCount = 0;
            return;
        }
    }
    else if (CommunicationPriority::GSM == 0) // GSM has priority
    {
        if (CommsManagerState.gsmOnline)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::GSM;
            CommsManagerState.gsmFailCount = 0;
            return;
        }
        else if (CommsManagerState.wifiOnline)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::WIFI;
            CommsManagerState.wifiFailCount = 0;
            return;
        }
    }

    // If here, preferred comms is not available, attempt reconnection if allowed
    if (attemptWiFi && DeviceConfig.useWiFi && !CommsManagerState.wifiOnline)
    {
        Serial.println("CommsManager: Attempting WiFi reconnection...");
        CommsManagerState.lastWiFiAttempt = now;
        CommsManagerState.wifiFailCount++;

        // For WiFi, attempt to reconnect
        if (!DeviceConfigState.wifiConnected)
        {
            DeviceConfigState.state = ConfigurationState::CONFIG_WIFI;
            DeviceConfigState.wifiConnected = wifiConnect(DeviceConfig.wifi_sta_ssid, DeviceConfig.wifi_sta_pwd);
            if (DeviceConfigState.wifiConnected)
            {
                configDeviceFromWiFiConn();
                Serial.println("CommsManager: WiFi reconnected successfully");
                CommsManagerState.wifiFailCount = 0;
                CommsManagerState.preferredComm = CommsManagerState.PreferredComm::WIFI;
                return;
            }
        }
    }

    if (attemptGSM && DeviceConfig.useGSM && !CommsManagerState.gsmOnline)
    {
        Serial.println("CommsManager: Attempting GSM reconnection...");
        CommsManagerState.lastGSMAttempt = now;
        CommsManagerState.gsmFailCount++;

        // For GSM, attempt to wake and reconnect
        if (!DeviceConfigState.gsmConnected || !DeviceConfigState.gsmInternetAvailable)
        {
            DeviceConfigState.state = ConfigurationState::CONFIG_GSM;
            initializeAndConfigGSM();
            if (DeviceConfigState.gsmInternetAvailable)
            {
                Serial.println("CommsManager: GSM reconnected successfully");
                CommsManagerState.gsmFailCount = 0;
                CommsManagerState.preferredComm = CommsManagerState.PreferredComm::GSM;
                return;
            }
        }
    }

    // Increase reconnect interval with each failure (exponential backoff: 30s, 60s, 120s, etc.)
    if (CommsManagerState.wifiFailCount > 0 || CommsManagerState.gsmFailCount > 0)
    {
        uint8_t maxFailCount = max(CommsManagerState.wifiFailCount, CommsManagerState.gsmFailCount);
        CommsManagerState.reconnectInterval = 30000 * (1 << min(maxFailCount, (uint8_t)4)); // Cap at 8 minutes
    }

    // If both have exceeded max retries, mark all comms as unavailable
    if (CommsManagerState.wifiFailCount >= CommsManagerState.MAX_RETRY_ATTEMPTS &&
        CommsManagerState.gsmFailCount >= CommsManagerState.MAX_RETRY_ATTEMPTS)
    {
        CommsManagerState.allCommsUnavailable = true;
        CommsManagerState.preferredComm = CommsManagerState.PreferredComm::NONE;
        CommsManagerState.maxReconnectAttemptsReached = true;
        Serial.println("CommsManager: All communication methods have failed. Giving up on reconnection attempts.");
    }
}

/**
 * @brief Communication Manager - runs in main loop
 * @details Manages communication device selection, monitors connectivity, and handles failover
 *          Should be called frequently from loop() to maintain up-to-date communication state
 */
void commsManager()
{
    static unsigned long lastCommsCheck = 0;
    if (millis() - lastCommsCheck < 60000 * 15)
        return;
    lastCommsCheck = millis();
    if (CommsManagerState.preferredComm == CommsManagerState.PreferredComm::NONE)
    {
        // If all comms are unavailable, attempt to update connectivity status and preference
        Serial.print("[CommsManager]: No communication methods available: [Reason]: ");
        if (CommsManagerState.maxReconnectAttemptsReached)
        {
            Serial.println("Max reconnect attempts reached for all communication methods. No further attempts will be made until next device restart.");
        }
        else if (!DeviceConfig.useWiFi && !DeviceConfig.useGSM)
        {
            Serial.println("All communication methods are disabled in configuration. Please enable at least one communication method to allow data transmission.");
        }

        return;
    }
    // Set initial preferred comms based on configuration
    if (DeviceConfig.useWiFi && DeviceConfigState.wifiConnected || CommunicationPriority::WIFI == 0)
    {
        CommsManagerState.preferredComm = CommsManagerState.PreferredComm::WIFI;
    }
    else if (DeviceConfig.useGSM && DeviceConfigState.gsmConnected || CommunicationPriority::GSM == 0)
    {
        CommsManagerState.preferredComm = CommsManagerState.PreferredComm::GSM;
    }

    // Check network connectivity status
    isConnectivityAvailable();

    // Update communication preference based on current state
    updateCommsPreference();

    Serial.println("----- Communication Manager State Unsolicited Report -----");
    Serial.print("CommsManager State - WiFi: ");
    Serial.print(CommsManagerState.wifiOnline ? "Online" : "Offline");
    Serial.print(" (fails: ");
    Serial.print(CommsManagerState.wifiFailCount);
    Serial.print(") | GSM: ");
    Serial.print(CommsManagerState.gsmOnline ? "Online" : "Offline");
    Serial.print(" (fails: ");
    Serial.print(CommsManagerState.gsmFailCount);
    Serial.print(") | Preferred: ");
    switch (CommsManagerState.preferredComm)
    {
    case CommsManagerState.PreferredComm::WIFI:
        Serial.println("WiFi");
        break;
    case CommsManagerState.PreferredComm::GSM:
        Serial.println("GSM");
        break;
    case CommsManagerState.PreferredComm::NONE:
        Serial.println("None (All Failed)");
        break;
    }
}

/// @brief Initialize communication modules based on configuration and priority
void initComms()
{
    // ToDo: Shift DeviceConfigState comms tracking to CommManagerState struct to simplify comms state management
    CommsManagerState.init();
    if (DeviceConfig.useGSM || DeviceConfig.useWiFi)
    {
        // Set preferredComm based on CommunicationPriority and DeviceConfig states
        if (DeviceConfig.useWiFi && CommunicationPriority::WIFI == 0)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::WIFI;
        }
        else if (DeviceConfig.useGSM && CommunicationPriority::GSM == 0)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::GSM;
        }
        else if (DeviceConfig.useWiFi)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::WIFI;
        }
        else if (DeviceConfig.useGSM)
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::GSM;
        }
        else
        {
            CommsManagerState.preferredComm = CommsManagerState.PreferredComm::NONE;
        }
    }
    else
    {
        CommsManagerState.preferredComm = CommsManagerState.PreferredComm::NONE;
        Serial.println("All communication methods are disabled in configuration. Please enable at least one communication method to allow data transmission");
        return;
    }

    if (DeviceConfig.useWiFi && CommunicationPriority::WIFI == 0 || (DeviceConfig.useWiFi && !DeviceConfig.useGSM))
    {
        if (DeviceConfig.wifi_sta_ssid[0] == '\0')
        {
            Serial.println("DeviceConfig wifi ssid empty!");
            if (DeviceConfig.useGSM)
            {
                CommsManagerState.preferredComm = CommsManagerState.PreferredComm::GSM;
            }
        }
        else
        {
            DeviceConfigState.state = ConfigurationState::CONFIG_WIFI;
            DeviceConfigState.wifiConnected = wifiConnect(DeviceConfig.wifi_sta_ssid, DeviceConfig.wifi_sta_pwd);

            // wifiConnect already checks for internet; record it for diagnostics
            DeviceConfigState.wifiInternetAvailable = DeviceConfigState.wifiConnected;
            DeviceConfigState.internetAvailable = DeviceConfigState.wifiInternetAvailable;

            if (DeviceConfigState.wifiConnected)
            {
                CommsManagerState.allCommsUnavailable = false;
                CommsManagerState.wifiOnline = true;
                configDeviceFromWiFiConn();

                // init MQTT connection
                if (DeviceConfigState.isMQTTConfigured && !CommsManagerState.mqttConnectionInitialized)
                {
                    CommsManagerState.mqttConnectionInitialized = wifiMQTTConnect(MQTT_BROKER, MQTT_PORT, esp_chipid, MQTT_USERNAME, MQTT_PASSWORD);
                    if (CommsManagerState.mqttConnectionInitialized)
                    {
                        Serial.println("Attempting to subscribe to MQTT topic: " + String(MQTT_SUBSCRIBE_TOPIC));
                        mqttClient.setCallback(wifiMQTTCallback);
                        if (!mqttClient.subscribe(MQTT_SUBSCRIBE_TOPIC))
                        {
                            Serial.println("Failed to subscribe to MQTT topic");
                        }
                    }
                }
            }
        }
    }

    if (DeviceConfig.useGSM && CommunicationPriority::GSM == 0 || (DeviceConfig.useGSM && !DeviceConfig.useWiFi) || DeviceConfig.useGSM && CommsManagerState.preferredComm == CommsManagerState.PreferredComm::GSM)
    {
        initializeAndConfigGSM();
    }
}

void listenSerial()
{
    if (Serial.available() > 0)
    {
        String command = Serial.readStringUntil('\n');
        command.trim();

        if (command == "restart")
        {
            Serial.println("Restarting device...");
            ESP.restart();
        }
        else if (command == "sendNow")
        {
            Serial.println("Triggering data send...");
            send_now = true;
        }
        else if (command == "clearConfig")
        {
            Serial.println("Clearing device config...");
            deleteFile(LittleFS, "/config.json");
        }
        else
        {
            Serial.println("Unknown command: " + command);
        }
    }
}

/// @brief Build MQTT telemetry JSON payload with device, GSM, WiFi, and sensor information
/// @param mqtt_payload Buffer to store the JSON payload
/// @param payload_size Size of the payload buffer
/// @return true if payload built successfully, false otherwise
bool buildMQTTTelemetryPayload(char *mqtt_payload, size_t payload_size)
{
    try
    {
        JsonDocument telemetry_doc;

        // Timestamp
        String datetime = getRTCdatetimetz(ISO_time_format, esp_datetime_tz.timezone);
        telemetry_doc["timestamp"] = datetime;

        telemetry_doc["device_id"] = esp_chipid;

        // GSM Information
        if (gsm_capable && DeviceConfigState.gsmConnected)
        {
            JsonObject gsm = telemetry_doc["gsm"].to<JsonObject>();
            gsm["connected"] = modem.state().gprsConnected;
            gsm["network_name"] = gsmRuntimeInfo.operatorName;
            gsm["signal_strength"] = gsmRuntimeInfo.signalStrength;
            gsm["imei"] = gsmRuntimeInfo.imei;
            gsm["model"] = gsmRuntimeInfo.modelId;
            gsm["firmware"] = gsmRuntimeInfo.firmwareVersion;
            gsm["sim_ccid"] = gsmRuntimeInfo.simCcid;
            gsm["battery_status"] = modem.batteryStatus();
        }

        // WiFi Information
        if (DeviceConfigState.wifiConnected)
        {
            JsonObject wifi = telemetry_doc["wifi"].to<JsonObject>();
            wifi["connected"] = true;
            wifi["ssid"] = wifi_info["SSID"];
            wifi["signal_strength"] = wifi_info["Signal Strength"];
            wifi["ip_address"] = wifi_info["IP Address"];
        }
        else
        {
            JsonObject wifi = telemetry_doc["wifi"].to<JsonObject>();
            wifi["connected"] = false;
        }

        // Device Configuration
        JsonObject config = telemetry_doc["config"].to<JsonObject>();
        config["power_saving_mode"] = DeviceConfig.power_saving_mode;
        config["wifi_enabled"] = DeviceConfig.useWiFi;
        config["gsm_enabled"] = DeviceConfig.useGSM;
        config["sampling_interval_ms"] = sampling_interval;
        config["sending_interval_ms"] = sending_intervall_ms;

        // Communication Status
        JsonObject comms = telemetry_doc["communications"].to<JsonObject>();
        comms["wifi_available"] = CommsManagerState.wifiOnline;
        comms["gsm_available"] = CommsManagerState.gsmOnline;
        comms["internet_available"] = DeviceConfigState.internetAvailable;
        comms["preferred"] = (CommsManagerState.preferredComm == CommsManagerState.PreferredComm::WIFI) ? "WiFi" : (CommsManagerState.preferredComm == CommsManagerState.PreferredComm::GSM) ? "GSM"
                                                                                                                                                                                             : "None";

        // System Status
        JsonObject system = telemetry_doc["system"].to<JsonObject>();
        system["uptime_ms"] = millis();
        system["free_heap"] = ESP.getFreeHeap();
        system["data_sends_count"] = count_sends;
        system["data_points_logged"] = JSON_PAYLOAD_LOGGER.log_count;

        // Serialize to buffer
        if (serializeJson(telemetry_doc, mqtt_payload, payload_size) == 0)
        {
            Serial.println("buildMQTTTelemetryPayload: Failed to serialize JSON - buffer too small");
            return false;
        }

        return true;
    }
    catch (...)
    {
        Serial.println("buildMQTTTelemetryPayload: Exception occurred while building payload");
        return false;
    }
}

/// @brief Send telemetry data to MQTT broker
/// @param broker MQTT broker hostname/IP address
/// @param port MQTT broker port (default 1883)
/// @param client_id MQTT client ID (0-5)
/// @param topic MQTT topic to publish to
/// @param username MQTT username (optional)
/// @param password MQTT password (optional)
/// @return true if telemetry sent successfully, false otherwise
bool sendGsmMQTTTelemetry(const char *broker, uint16_t port, uint8_t client_id, const char *topic,
                          const char *username = nullptr, const char *password = nullptr)
{
    // Check if GPRS is available (required for MQTT over GSM)
    if (!CommsManagerState.gsmOnline || !modem.state().gprsConnected)
    {
        Serial.println("sendMQTTTelemetry: GPRS not connected - cannot send telemetry");
        return false;
    }
    const gsm::MqttConnectionStatus status = gsmMqtt.status(client_id);
    if (status == gsm::MqttConnectionStatus::Disconnected)
    {
        Serial.println("sendMQTTTelemetry: Opening MQTT broker connection...");
        if (!gsmMqtt.configure(client_id, 1, 1) || !gsmMqtt.open(client_id, broker, port))
        {
            Serial.print("sendMQTTTelemetry: Failed to open MQTT broker - Error: ");
            Serial.println(modem.failures().mqttInitError);
            return false;
        }
    }
    // BrokerOpen still requires MQTT authentication; do not reopen the transport.
    if (status != gsm::MqttConnectionStatus::Connected)
    {
        if (client_id == MQTT_CLIENT_ID)
            gsmMqttSubscriptionReady = false;
        Serial.println("sendMQTTTelemetry: Connecting MQTT client...");
        if (!gsmMqtt.connect(client_id, esp_chipid, username, password))
        {
            Serial.print("sendMQTTTelemetry: Failed to connect MQTT client - Error: ");
            Serial.println(modem.failures().mqttInitError);
            return false;
        }
    }

    // Build telemetry payload
    char mqtt_payload[2048] = {}; // Large buffer for comprehensive telemetry
    if (!buildMQTTTelemetryPayload(mqtt_payload, sizeof(mqtt_payload)))
    {
        Serial.println("sendMQTTTelemetry: Failed to build telemetry payload");
        return false;
    }

    Serial.print("sendMQTTTelemetry: Payload size: ");
    Serial.print(strlen(mqtt_payload));
    Serial.println(" bytes");

    // Publish telemetry
    Serial.print("sendMQTTTelemetry: Publishing to topic: ");
    Serial.println(topic);

    if (!gsmMqtt.publish(client_id, 1, topic, mqtt_payload, 1, 0))
    {
        Serial.println("sendMQTTTelemetry: Failed to publish telemetry");
        return false;
    }

    Serial.println("sendMQTTTelemetry: Telemetry published successfully");
    count_sends++;
    return true;
}

/// @brief Initialize MQTT and send telemetry, with automatic cleanup
/// @param broker MQTT broker hostname/IP
/// @param port MQTT broker port
/// @param topic MQTT topic for telemetry
/// @param client_id MQTT client ID
/// @param username MQTT username (optional)
/// @param password MQTT password (optional)
/// @param disconnect_after If true, disconnect and close broker after sending
/// @return true if successful, false otherwise
bool initAndSendMQTTTelemetry(const char *broker, uint16_t port, const char *topic, uint8_t client_id = 0,
                              const char *username = nullptr, const char *password = nullptr,
                              bool disconnect_after = true)
{
    bool result = sendGsmMQTTTelemetry(broker, port, client_id, topic, username, password);

    if (disconnect_after && gsmMqtt.isBrokerConnected(client_id))
    {
        delay(500);
        Serial.println("initAndSendMQTTTelemetry: Disconnecting MQTT...");
        gsmMqtt.disconnect(client_id);
        if (client_id == MQTT_CLIENT_ID)
            gsmMqttSubscriptionReady = false;
    }

    return result;
}

/// @brief Send telemetry data to MQTT broker via WiFi (PubSubClient)
/// @param broker MQTT broker hostname/IP address
/// @param port MQTT broker port (default 1883)
/// @param client_id MQTT client ID
/// @param topic MQTT topic to publish to
/// @param username MQTT username (optional)
/// @param password MQTT password (optional)
/// @return true if telemetry sent successfully, false otherwise
bool sendWiFiMQTTTelemetry(const char *broker, uint16_t port, const char *client_id, const char *topic,
                           const char *username = nullptr, const char *password = nullptr)
{
    // Check if WiFi is connected
    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("sendWiFiMQTTTelemetry: WiFi not connected - cannot send telemetry");
        return false;
    }

    Serial.println("sendWiFiMQTTTelemetry: WiFi connected, proceeding with MQTT publish");

    // Build telemetry payload
    char mqtt_payload[2048] = {}; // Large buffer for comprehensive telemetry
    if (!buildMQTTTelemetryPayload(mqtt_payload, sizeof(mqtt_payload)))
    {
        Serial.println("sendWiFiMQTTTelemetry: Failed to build telemetry payload");
        return false;
    }

    Serial.print("sendWiFiMQTTTelemetry: Payload size: ");
    Serial.print(strlen(mqtt_payload));
    Serial.println(" bytes");

    // Send telemetry via WiFi MQTT
    bool result = wifiMQTTSendTelemetry(broker, port, topic, client_id, mqtt_payload, username, password, false);

    if (result)
    {
        Serial.println("sendWiFiMQTTTelemetry: Telemetry sent successfully via WiFi");
        count_sends++;
    }
    else
    {
        Serial.println("sendWiFiMQTTTelemetry: Failed to send telemetry via WiFi");
    }

    return result;
}

void buildDeviceInfoJSON()
{
    try
    {
        // Clear previous data
        device_info.clear();

        // Add GSM configuration if GSM is capable and has valid data
        if (gsm_capable && (gsmRuntimeInfo.operatorName.length() > 0 ||
                            gsmRuntimeInfo.imei.length() > 0 ||
                            gsmRuntimeInfo.simCcid[0] != '\0'))
        {
            JsonObject gsm = device_info["GSM"].to<JsonObject>();

            if (gsmRuntimeInfo.operatorName.length() > 0)
                gsm["Operator Name"] = gsmRuntimeInfo.operatorName;
            if (gsmRuntimeInfo.signalStrength > 0)
                gsm["Signal Strength"] = gsmRuntimeInfo.signalStrength;
            if (gsmRuntimeInfo.networkTechnology[0] != '\0')
                gsm["Network Technology"] = gsmRuntimeInfo.networkTechnology;
            if (gsmRuntimeInfo.imei.length() > 0)
                gsm["IMEI"] = gsmRuntimeInfo.imei;
            if (gsmRuntimeInfo.modelId.length() > 0)
                gsm["Model"] = gsmRuntimeInfo.modelId;
            if (gsmRuntimeInfo.firmwareVersion.length() > 0)
                gsm["Firmware"] = gsmRuntimeInfo.firmwareVersion;
            if (gsmRuntimeInfo.simCcid[0] != '\0')
                gsm["SIM CCID"] = gsmRuntimeInfo.simCcid;
        }

        // Add WiFi configuration if WiFi is connected and has valid data
        if (wifi_info["SSID"].as<String>().length() > 0 ||
            wifi_info["IP Address"].as<String>().length() > 0)
        {
            JsonObject wifi = device_info["WIFI"].to<JsonObject>();

            if (wifi_info["SSID"].as<String>().length() > 0)
                wifi["SSID"] = wifi_info["SSID"];
            if (wifi_info["BSSID"].as<String>().length() > 0)
                wifi["BSSID"] = wifi_info["BSSID"];
            if (wifi_info["Signal Strength"].as<int>() != 0)
                wifi["Signal Strength"] = wifi_info["Signal Strength"];
            if (wifi_info["IP Address"].as<String>().length() > 0)
                wifi["IP Address"] = wifi_info["IP Address"];
        }

        // Add Home Assistant configuration if enabled and has valid data
        if (DeviceConfigState.isHAConfigured)
        {
            JsonObject ha = device_info["HomeAssistant"].to<JsonObject>();

            ha["Enabled"] = DeviceConfig.ha_enabled;
            ha["Connected"] = DeviceConfigState.isHAConnected;
            if (DeviceConfig.ha_mqtt_broker[0] != '\0')
                ha["MQTT Broker"] = DeviceConfig.ha_mqtt_broker;
            if (DeviceConfig.ha_mqtt_port > 0)
                ha["MQTT Port"] = DeviceConfig.ha_mqtt_port;
            if (DeviceConfig.ha_mqtt_username[0] != '\0')
                ha["MQTT Username"] = DeviceConfig.ha_mqtt_username;
        }

        Serial.println("buildDeviceInfoJSON: Device info JSON built successfully");
    }
    catch (...)
    {
        Serial.println("buildDeviceInfoJSON: Exception occurred while building device info JSON");
    }
}

void checkIncomingMQTTMessages()
{
    if (CommsManagerState.preferredComm == CommsManagerState.PreferredComm::NONE)
        return;

    if (CommsManagerState.preferredComm == CommsManagerState.PreferredComm::WIFI && CommsManagerState.wifiOnline && CommsManagerState.mqttConnectionInitialized)
    {
        if (!mqttClient.connected())
        {
            if (wifiMQTTConnect(MQTT_BROKER, MQTT_PORT, esp_chipid, MQTT_USERNAME, MQTT_PASSWORD))
                mqttClient.subscribe(MQTT_SUBSCRIBE_TOPIC);
        }

        mqttClient.loop();
    }

    else if (CommsManagerState.preferredComm == CommsManagerState::GSM && CommsManagerState.gsmOnline)
    {
        const gsm::MqttConnectionStatus status = gsmMqtt.status(MQTT_CLIENT_ID);
        if (status != gsm::MqttConnectionStatus::Connected)
            gsmMqttSubscriptionReady = false;
        if (status == gsm::MqttConnectionStatus::Disconnected)
        {
            if (!gsmMqtt.configure(MQTT_CLIENT_ID, 1, 1) ||
                !gsmMqtt.open(MQTT_CLIENT_ID, MQTT_BROKER, MQTT_PORT))
            {
                Serial.print("receiveMQTTTelemetry: Failed to open MQTT broker - Error: ");
                Serial.println(modem.failures().mqttInitError);
                return;
            }
        }
        if (status != gsm::MqttConnectionStatus::Connected)
        {
            Serial.println("receiveMQTTTelemetry: Connecting MQTT client...");
            if (!gsmMqtt.connect(MQTT_CLIENT_ID, esp_chipid, MQTT_USERNAME, MQTT_PASSWORD))
            {
                Serial.print("receiveMQTTTelemetry: Failed to connect MQTT client - Error: ");
                Serial.println(modem.failures().mqttInitError);
                return;
            }
        }

        if (!gsmMqttSubscriptionReady)
        {
            gsmMqttSubscriptionReady = gsmMqtt.subscribe(MQTT_CLIENT_ID, 1, MQTT_SUBSCRIBE_TOPIC, 0);
            if (!gsmMqttSubscriptionReady)
            {
                Serial.println("receiveMQTTTelemetry: Failed to subscribe to configuration updates");
                return;
            }
        }

        if (gsmMqtt.hasBufferedMessage(MQTT_CLIENT_ID))
        {
            CommsManagerState.message_received = gsmMqtt.readBufferedMessage(MQTT_CLIENT_ID, incoming_topic_store, sizeof(incoming_topic_store), incoming_message_store, sizeof(incoming_message_store));
        }
    }
}

void wifiMQTTCallback(char *topic, byte *payload, unsigned int length)
{
    if (strcmp(topic, MQTT_SUBSCRIBE_TOPIC) == 0)
    {
        Serial.println("wifiMQTTCallback: Received configuration update");
        // ToDO: Process configuration update (e.g., parse JSON and apply settings)
        CommsManagerState.message_received = true;
    }
    int topic_len = strlen(topic);
    if ((topic_len < sizeof(incoming_topic_store)) && (length < sizeof(incoming_message_store)))
    {
        strcpy(incoming_topic_store, topic);
        incoming_topic_store[topic_len] = '\0';
        memcpy(incoming_message_store, payload, length);
        incoming_message_store[length] = '\0';
    }

    String dbg = "wifiMQTTCallback: Message | topic: " + String(topic) + "| Payload length:" + "| Payload: " + String((char *)payload, length);
    Serial.println(dbg);
}

void processIncomingData()
{

    if (!strstr(incoming_message_store, esp_chipid))
    {
        CommsManagerState.message_received = false;
        return;
    }
    JsonDocument doc;
    if (validateJson(incoming_message_store))
    {
        deserializeJson(doc, incoming_message_store);
    }
    else
    {
        CommsManagerState.message_received = false;
        return;
    }

    auto hasString = [&](JsonVariant v)
    {
        return !v.isNull() && v.is<const char *>() && v.as<const char *>()[0] != '\0';
    };

    if (hasString(doc["action"]))
    {
        if (doc["action"] == "restart")
        {
            Serial.println("Device restarting from remote command...");
            delay(2000);
            ESP.restart();
        }
    }

    CommsManagerState.message_received = false; //! Very important
}
