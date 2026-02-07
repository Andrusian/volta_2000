// src/main.cpp
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <SPI.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <time.h>

// OLED Display Settings
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// NTP Server for RTC sync
const char* ntpServer = "pool.ntp.org";
const long gmtOffset_sec = -18000;  // EST = -5 hours
const int daylightOffset_sec = 3600;

// WiFi Manager
WiFiManager wm;

// Reset button for WiFi settings
#define WIFI_RESET_BUTTON 27  // GPIO 27

// ADS1256 Pin Definitions (VSPI)
#define ADS_CS 5
#define ADS_DRDY 4
#define ADS_SCLK 18
#define ADS_MISO 19
#define ADS_MOSI 23

// ADS1256 Register Definitions
#define REG_STATUS 0x00
#define REG_MUX 0x01
#define REG_ADCON 0x02
#define REG_DRATE 0x03
#define REG_IO 0x04
#define REG_OFC0 0x05
#define REG_OFC1 0x06
#define REG_OFC2 0x07
#define REG_FSC0 0x08
#define REG_FSC1 0x09
#define REG_FSC2 0x0A

// ADS1256 Commands
#define CMD_WAKEUP 0x00
#define CMD_RDATA 0x01
#define CMD_RDATAC 0x03
#define CMD_SDATAC 0x0F
#define CMD_RREG 0x10
#define CMD_WREG 0x50
#define CMD_SELFCAL 0xF0
#define CMD_SELFOCAL 0xF1
#define CMD_SELFGCAL 0xF2
#define CMD_SYSOCAL 0xF3
#define CMD_SYSGCAL 0xF4
#define CMD_SYNC 0xFC
#define CMD_STANDBY 0xFD
#define CMD_RESET 0xFE

// Data rate settings
#define DRATE_1000SPS 0xA1
#define DRATE_500SPS 0x92
#define DRATE_100SPS 0x82

// Constants
#define VREF 2.5          // Reference voltage
#define GAIN 1            // PGA gain
float DC_OFFSET = 1.232;  // Will be auto-detected

// Sampling parameters - 1 second averaging window
const int SAMPLE_RATE = 1000;  // Samples per second
const int BUFFER_SIZE = 1000;  // 1 full second of samples (60 cycles at 60Hz)

boolean startupFlag = true;

// Calibration
float CALIBRATION_FACTOR = 214.347;
bool autoCalibrated = false;
bool calibrationRequested = false;

// Event log structure
struct EventLog {
    char timestamp[20];
    char description[30];
    float voltage;
};

const int MAX_EVENTS = 10;
EventLog eventLog[MAX_EVENTS];
int eventCount = 0;

// Shared data structure - protected by mutex
struct VoltageData {
    float currentVoltage;
    float lowVoltage;
    float highVoltage;
    unsigned long totalSamples;
    unsigned long lastUpdateTime;
    char lastEventTime[32];
    bool lowVoltageEvent;
    bool highVoltageEvent;
    bool samplingActive;
    bool systemReady;
} voltageData;

// Voltage buffer for RMS calculation
float voltageBuffer[BUFFER_SIZE];
int bufferIndex = 0;

// Mutex for thread-safe access
SemaphoreHandle_t dataMutex;

// Web server
WebServer server(80);

// Task handles
TaskHandle_t samplingTaskHandle;

// Interrupt flag
volatile bool dataReady = false;

SPIClass* aspi = nullptr;

//-------------------------------------------------------
// Function Prototypes
//-------------------------------------------------------
void IRAM_ATTR drdyISR();
void initADS1256();
void writeRegister(uint8_t reg, uint8_t value);
uint8_t readRegister(uint8_t reg);
void sendCommand(uint8_t cmd);
int32_t readADC();
float convertToVoltage(int32_t raw);
void waitDRDY();
void scaleRMS();
void calibrateADCtoRMS();
void autoDetectOffset();
void diagnosticRawReadings();
void setupRTC();
void getTimestamp(char* buffer, size_t bufferSize);
void setupWiFi();
void checkResetButton();
void addEvent(const char* description, float voltage);
void doStatus(void);
void samplingTask(void* parameter);
void handleRoot();
void handleData();
void handleCalibrate();
void handleReset();
void updateDisplay();
void initDisplay();

// ==============================================================================
// Setup
//

void setup() {
    Serial.begin(115200);
    delay(2500);

    Serial.println("\n=== VOLTA2000 AC Voltage Monitor STARTUP ===");

    // Setup WiFi reset button
    pinMode(WIFI_RESET_BUTTON, INPUT_PULLUP);

    // Initialize I2C for OLED display
    Serial.println("🗸 Starting I2C Display...");
    Wire.begin();
    initDisplay();

    // startup web server

    // WiFi setup
    Serial.println("🗸 Starting WiFi...");
    setupWiFi();

    Serial.println("🗸 Starting Real Time Clock...");
    setupRTC();

    server.on("/", handleRoot);
    server.on("/data", handleData);
    server.on("/calibrate", handleCalibrate);
    server.on("/reset", handleReset);
    server.begin();

    // Initialize mutex FIRST
    // We should only need this at certain critical
    // spots like the event list

    dataMutex = xSemaphoreCreateMutex();

    // Initialize voltage data
    voltageData.currentVoltage = 120.0;  // assume we are powered
    voltageData.lowVoltage = 120.0;
    voltageData.highVoltage = 120.0;
    voltageData.totalSamples = 0;
    voltageData.lastUpdateTime = 0;
    voltageData.lowVoltageEvent = false;
    voltageData.highVoltageEvent = false;
    voltageData.samplingActive = false;
    voltageData.systemReady = false;
    strcpy(voltageData.lastEventTime, "No events");

    // Initialize SPI for ADS1256 BEFORE display
    Serial.println("🗸 Initializing SPI bus on VSPI...");
    aspi = new SPIClass(VSPI);
    // aspi->begin(ADS_SCLK, ADS_MISO, ADS_MOSI, ADS_CS);
    // Force mapping: SCLK, MISO, MOSI, SS
    aspi->begin(18, 19, 23, 5);

    // Setup ADS1256 pins
    pinMode(ADS_CS, OUTPUT);
    pinMode(ADS_DRDY, INPUT);
    digitalWrite(ADS_CS, HIGH);
    delay(100);

    // Initialize ADS1256
    Serial.println("🗸 Initializing ADS1256...");
    initADS1256();

    // Verify registers were written correctly
    digitalWrite(ADS_CS, LOW);
    uint8_t status = readRegister(REG_STATUS);
    uint8_t mux = readRegister(REG_MUX);
    uint8_t adcon = readRegister(REG_ADCON);
    uint8_t drate = readRegister(REG_DRATE);
    digitalWrite(ADS_CS, HIGH);

    Serial.printf(
        "🗸 ADS1256 Status: 0x%02X, MUX: 0x%02X, ADCON: 0x%02X, DRATE: 0x%02X\n",
        status, mux, adcon, drate);

    if (drate != DRATE_1000SPS) {
        Serial.printf(
            "⚠⚠⚠ ERROR: DRATE register write failed! Expected 0x%02X, got "
            "0x%02X\n",
            DRATE_1000SPS, drate);
        Serial.println("Retrying configuration...");

        // Try again with longer delays
        digitalWrite(ADS_CS, LOW);
        sendCommand(CMD_SDATAC);
        delay(10);
        writeRegister(REG_DRATE, DRATE_1000SPS);
        delay(10);
        digitalWrite(ADS_CS, HIGH);
        delay(10);

        // Verify again
        digitalWrite(ADS_CS, LOW);
        drate = readRegister(REG_DRATE);
        digitalWrite(ADS_CS, HIGH);
        Serial.printf("After retry: DRATE = 0x%02X\n", drate);
    }

    // Auto-detect DC offset
    autoDetectOffset();

    // Attach interrupt for DRDY
    attachInterrupt(digitalPinToInterrupt(ADS_DRDY), drdyISR, FALLING);

    // Create tasks
    xTaskCreatePinnedToCore(samplingTask, "SamplingTask", 10000, NULL, 2,
                            &samplingTaskHandle, 1);

    Serial.println("🗸 Created sampling task.");
    delay(1000);

    // xSemaphoreTake(dataMutex, portMAX_DELAY);
    unsigned long samples = voltageData.totalSamples;
    // xSemaphoreGive(dataMutex);

    Serial.println("\nVOLTA2000 Terminal Commands are:");
    Serial.println("Commands: 'c' = Calibrate Again");
    Serial.println("Commands: 'd' = ADS1256 Diagnostic");
    Serial.println("Commands: 's' = Sampling Status\n");

    Serial.print("Web interface is: http://");
    Serial.println(WiFi.localIP());
    Serial.println("\n");
}

//=====================================================================
// LOOP
//
// Main loop runs on the lower speed core and only handles
// user interactions.

void loop() {
    // Handle web server
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    bool sampling = voltageData.samplingActive;
    xSemaphoreGive(dataMutex);

    if (!sampling) {
        server.handleClient();
    }

    // Check WiFi reset button
    checkResetButton();

    // Check WiFi connection and reconnect if needed
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("‼ WiFi disconnected, attempting reconnect...");
        setupWiFi();
    }

    // Handle serial commands
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim();

        if (input.equalsIgnoreCase("c")) {
            calibrateADCtoRMS();
        } else if (input.equalsIgnoreCase("d")) {
            diagnosticRawReadings();
        } else if (input.equalsIgnoreCase("s")) {
            doStatus();
        }
    }

    // Update OLED display every 2 seconds
    static unsigned long lastDisplayUpdate = 0;
    if (millis() - lastDisplayUpdate >= 2000) {
        lastDisplayUpdate = millis();
        updateDisplay();
    }
    // print status once in a while.

    static unsigned long lastPrintTime = 0;
    if (millis() - lastPrintTime >= 10000) {
        lastPrintTime = millis();

        if (startupFlag) {
        } else {
            Serial.printf("%ld - Voltage: %.2f V RMS\n",
                          voltageData.totalSamples, voltageData.currentVoltage);
        }
    }

    delay(100);
}

//======================================================================
// Sampling Task
//
//

void samplingTask(void* parameter) {
    // first few seconds of data tend to be garbage until the ADS1256 gets
    // settled. Don't know why.

    static int starupDelay = 5;

    Serial.println("🗸 Voltage monitoring task started on core " + String(xPortGetCoreID()));

    // Mark system as ready
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    voltageData.systemReady = true;
    xSemaphoreGive(dataMutex);

    while (true) {
        if (dataReady) {
            dataReady = false;

            // xSemaphoreTake(dataMutex, portMAX_DELAY);
            voltageData.samplingActive = true;
            // xSemaphoreGive(dataMutex);

            // Read ADC value
            int32_t rawValue = readADC();
            float voltage = convertToVoltage(rawValue);

            // xSemaphoreTake(dataMutex, portMAX_DELAY);
            voltageData.samplingActive = false;
            // xSemaphoreGive(dataMutex);

            // Store in buffer
            voltageBuffer[bufferIndex] = voltage;
            bufferIndex++;

            // Calculate RMS when buffer is full (1 second of data)
            if (bufferIndex >= BUFFER_SIZE) {
                if (starupDelay > 0) {  // countdown
                    starupDelay--;
                    startupFlag = true;
                }
                // trigger autocalibration after startup delay

                if (starupDelay == 1) {
                    calibrateADCtoRMS();
                    starupDelay = false;
                }

                if (starupDelay == 0) {  // start recording/reporting
                    startupFlag = false;
                    scaleRMS();
                }

                bufferIndex = 0;
            }
        }

        vTaskDelay(1);
    }
}

//-----------------------------------------------------------------
// CALIBRATE ADS1256 FOR RMS
// This is automatically called shortly after sampling starts.
// It can be manually called from main loop.

void calibrateADCtoRMS() {
    Serial.println("\n🗸 RMS voltage calibration in progress.");
    Serial.println("\n⚠ This calibration assumes 120V currently.");

    // Get current measurement
    // xSemaphoreTake(dataMutex, portMAX_DELAY);
    unsigned long startSamples = voltageData.totalSamples;
    // xSemaphoreGive(dataMutex);

    // xSemaphoreTake(dataMutex, portMAX_DELAY);
    unsigned long newSamples = voltageData.totalSamples;
    float currentReading = voltageData.currentVoltage;
    // xSemaphoreGive(dataMutex);

    // Calculate new calibration factor
    float oldFactor = CALIBRATION_FACTOR;
    float uncalibratedReading = currentReading / oldFactor;
    // Serial.printf("DEBUG old calibration: %.3f\n", oldFactor);
    // Serial.printf("DEBUG currentReading: %.3f\n", currentReading);
    if (uncalibratedReading > 0.001) {
        CALIBRATION_FACTOR = 120.0 / uncalibratedReading;
        Serial.println("🗸 Calibration complete:");
        Serial.printf("🗸 Old calibration factor: %.3f\n", oldFactor);
        Serial.printf("🗸 New calibration factor: %.3f\n\n", CALIBRATION_FACTOR);
    } else {
        Serial.println("⚠ ⚠ ⚠ Calibration failed: input voltage low or ADC not working");
    }
}

//======================================================================
// Display Functions
//

void initDisplay() {
    if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        Serial.println("⚠ SSD1306 allocation failed");
        for (;;);  // Don't proceed, loop forever
    }

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);

    // Show startup message
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Volta2000");
    display.println("Initializing...");
    display.display();

    Serial.println("🗸 OLED Display initialized");
}

void updateDisplay() {
    display.clearDisplay();

    // Get current time
    char timeStr[16];
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
        strftime(timeStr, sizeof(timeStr), "%H:%M:%S", &timeinfo);
    } else {
        snprintf(timeStr, sizeof(timeStr), "--:--:--");
    }

    // Get voltage data
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    float voltage = voltageData.currentVoltage;
    float lowV = voltageData.lowVoltage;
    float highV = voltageData.highVoltage;
    xSemaphoreGive(dataMutex);

    // Yellow area (top 16 pixels): Current voltage and time
    display.setTextSize(2);
    display.setCursor(0, 0);
    display.print(voltage, 1);
    display.print("V");

    // Draw divider line between yellow and blue sections
    display.drawLine(0, 15, SCREEN_WIDTH - 1, 15, SSD1306_WHITE);

    // Blue area: Low/High voltage (starts at y=16)
    display.setTextSize(1);
    display.setCursor(0, 18);
    display.print(lowV, 1);
    display.print("V Low");

    display.setCursor(0, 28);
    display.print(highV, 1);
    display.print("V High");

    // IP Address at bottom
    display.setCursor(0, 54);
    display.setTextSize(1);
    String ipStr = WiFi.localIP().toString();
    if (ipStr.length() > 15) {
        // Truncate if too long
        ipStr = ipStr.substring(0, 15);
    }
    display.print(ipStr);
    display.print(" ");
    display.print(timeStr);

    display.display();
}

//-------------------------------------------------------
// ISR
//-------------------------------------------------------
void IRAM_ATTR drdyISR() { dataReady = true; }

//-------------------------------------------------------
// Event Log Functions
//-------------------------------------------------------

void addEvent(const char* description, float voltage) {
    char timestamp[20];
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
        strftime(timestamp, sizeof(timestamp), "%b %d %H:%M", &timeinfo);
    } else {
        snprintf(timestamp, sizeof(timestamp), "No time");
    }

    // Shift events down if log is full
    if (eventCount >= MAX_EVENTS) {
        for (int i = 0; i < MAX_EVENTS - 1; i++) {
            eventLog[i] = eventLog[i + 1];
        }
        eventCount = MAX_EVENTS - 1;
    }

    // Add new event
    strncpy(eventLog[eventCount].timestamp, timestamp,
            sizeof(eventLog[eventCount].timestamp) - 1);
    strncpy(eventLog[eventCount].description, description,
            sizeof(eventLog[eventCount].description) - 1);
    eventLog[eventCount].voltage = voltage;
    eventCount++;
}

//-------------------------------------------------------
// WiFi Functions

void checkResetButton() {
    if (digitalRead(WIFI_RESET_BUTTON) == LOW) {
        delay(1000);
        if (digitalRead(WIFI_RESET_BUTTON) == LOW) {
            Serial.println("🗸 WIFI Reset requested: resetting WiFi settings.");
            wm.resetSettings();
            ESP.restart();
        }
    }
}
//--------------------

void setupWiFi() {
    wm.setConfigPortalTimeout(180);

    // Custom AP name and password
    if (!wm.autoConnect("volta2000", "volta2000")) {
        Serial.println("‼ Failed to connect and timeout occurred");
        delay(3000);
        ESP.restart();
    }

    Serial.print("🗸 WiFi Connected: ");
    Serial.println(WiFi.localIP());
}

//-------------------------------------------------------
// ADS1256 Functions

void initADS1256() {
    Serial.println("🗸 Setting up ADS1256 ADC interface.");

    // Reset
    digitalWrite(ADS_CS, LOW);
    delay(1);
    sendCommand(CMD_RESET);
    delay(100);
    digitalWrite(ADS_CS, HIGH);
    delay(100);

    // Configure registers
    digitalWrite(ADS_CS, LOW);
    delay(1);

    // Stop continuous read mode
    sendCommand(CMD_SDATAC);
    delay(10);  // Longer delay

    // Configure STATUS register
    writeRegister(REG_STATUS, 0x06);
    delay(5);

    // Configure MUX register
    writeRegister(REG_MUX, 0x01);
    delay(5);

    // Configure ADCON register
    writeRegister(REG_ADCON, 0x00);
    delay(5);

    // Configure DRATE register - THIS IS CRITICAL
    writeRegister(REG_DRATE, DRATE_1000SPS);
    delay(10);

    // Perform self-calibration

    sendCommand(CMD_SELFCAL);
    delay(500);  // Wait for cal to complete
    waitDRDY();
    Serial.println("🗸 ADS1256 ADC self calibration complete.");

    // Start continuous conversion
    sendCommand(CMD_SYNC);
    delayMicroseconds(50);
    sendCommand(CMD_WAKEUP);
    delay(10);

    digitalWrite(ADS_CS, HIGH);
}

//-----------------------

void writeRegister(uint8_t reg, uint8_t value) {
    aspi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    aspi->transfer(CMD_WREG | (reg & 0x0F));
    aspi->transfer(0x00);
    aspi->transfer(value);
    aspi->endTransaction();
    delayMicroseconds(10);
}

//------------------------

uint8_t readRegister(uint8_t reg) {
    uint8_t value = 0;
    digitalWrite(ADS_CS, LOW);
    delayMicroseconds(2);

    aspi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    aspi->transfer(CMD_RREG | (reg & 0x0F));
    aspi->transfer(0x00);
    delayMicroseconds(10);  // t6 delay
    value = aspi->transfer(0xFF);
    aspi->endTransaction();

    digitalWrite(ADS_CS, HIGH);
    return value;
}

//-------------------------

void sendCommand(uint8_t cmd) {
    aspi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    aspi->transfer(cmd);
    aspi->endTransaction();
}

//------------------------

int32_t readADC() {
    // Pull CS low and wait a tiny bit for the high-speed bus to settle
    digitalWrite(ADS_CS, LOW);
    delayMicroseconds(2);

    aspi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));

    // 1. Send the command to read
    aspi->transfer(CMD_RDATA);

    // 2. CRITICAL: The ADS1256 needs t6 delay (6.51 microseconds)
    // before you start clocking out the bits.
    delayMicroseconds(10);

    // 3. Clock out the 24 bits
    uint8_t msb = aspi->transfer(0xFF);
    uint8_t mid = aspi->transfer(0xFF);
    uint8_t lsb = aspi->transfer(0xFF);

    aspi->endTransaction();
    digitalWrite(ADS_CS, HIGH);

    int32_t value = ((int32_t)msb << 16) | ((int32_t)mid << 8) | lsb;

    // Sign extend
    if (value & 0x800000) value |= 0xFF000000;

    return value;
}

//----------------------------

float convertToVoltage(int32_t raw) {
    // ADS1256: -8388608 to +8388607 (24-bit signed)
    // Voltage = (raw / 8388608) * VREF / GAIN
    return ((float)raw / 8388608.0) * (VREF / GAIN);
}

//--------------------------

void waitDRDY() {
    while (digitalRead(ADS_DRDY) == HIGH) {
        delayMicroseconds(10);
    }
}

//=====================================================================
// This function scales from measured voltages to RMS.
// Note that an RMS value is measured over time... it is an average power
// equivalent not an actual voltage measurement.
//
// Normally, 169V sin(60t) peak equates to 120V RMS.
//

void scaleRMS() {
    float sumSquares = 0;
    int validSamples = 0;

    // sum up the squares of the samples

    for (int i = 0; i < bufferIndex; i++) {
        // TODO: kick out zero voltages from buffer

        float acVoltage = voltageBuffer[i] - DC_OFFSET;
        sumSquares += acVoltage * acVoltage;
        validSamples++;
    }

    // check to make sure we at least some valid samples

    if (validSamples > 0) {
        // calculate the overall RMS

        float rms = sqrt(sumSquares / validSamples);

        // Apply calibration factor
        float calibratedRMS = rms * CALIBRATION_FACTOR;

        // Update shared data
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        float previousVoltage = voltageData.currentVoltage;
        voltageData.currentVoltage = calibratedRMS;
        voltageData.totalSamples++;

        // Track min/max and log events

        if (calibratedRMS < voltageData.lowVoltage) {
            voltageData.lowVoltage = calibratedRMS;
        }
        if (calibratedRMS > voltageData.highVoltage) {
            voltageData.highVoltage = calibratedRMS;
        }

        if (calibratedRMS < 110.0) {
            if (calibratedRMS < voltageData.lowVoltage) {
                voltageData.lowVoltageEvent = true;
                getTimestamp(voltageData.lastEventTime,
                             sizeof(voltageData.lastEventTime));

                // Add event to log
                char eventDesc[30];
                snprintf(eventDesc, sizeof(eventDesc), "undervolt");
                addEvent(eventDesc, calibratedRMS);
            }
        } else if (calibratedRMS > 130.0) {
            if (calibratedRMS > voltageData.highVoltage) {
                voltageData.highVoltageEvent = true;
                getTimestamp(voltageData.lastEventTime,
                             sizeof(voltageData.lastEventTime));

                // Add event to log
                char eventDesc[30];
                snprintf(eventDesc, sizeof(eventDesc), "overvolt");
                addEvent(eventDesc, calibratedRMS);
            }
        }

        xSemaphoreGive(dataMutex);
    }
}

//-------------------------------------------

void autoDetectOffset() {
    Serial.println("🗸 Auto-detecting DC Offset for ZMPT101B interface to ADC...");

    float sumVolt = 0;
    int samples = 1000;

    voltageData.samplingActive = true;

    for (int i = 0; i < samples; i++) {
        while (digitalRead(ADS_DRDY) == HIGH) {
            delayMicroseconds(10);
        }

        int32_t raw = readADC();
        float voltage = convertToVoltage(raw);
        sumVolt += voltage;
        delay(1);
    }

    voltageData.samplingActive = false;

    DC_OFFSET = sumVolt / samples;

    Serial.printf("🗸 detected DC offset: %.4f V\n", DC_OFFSET);
}

//-------------------------------------------------------
// RTC Functions
//-------------------------------------------------------

void setupRTC() {
    Serial.println("🗸 Configuring clock via NTP.");
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

    struct tm timeinfo;
    int attempts = 0;
    while (!getLocalTime(&timeinfo) && attempts < 10) {
        Serial.print(".");
        delay(1000);
        attempts++;
    }

    if (attempts < 10) {
        Serial.print("🗸 Clock synchronized to internet: ");
        Serial.println(&timeinfo, "%A, %B %d %Y %H:%M:%S");
    } else {
        Serial.println("⚠ Error - Failed to sync clock.");
    }
}

//------------------------

void getTimestamp(char* buffer, size_t bufferSize) {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
        strftime(buffer, bufferSize, "%Y-%m-%d %H:%M:%S", &timeinfo);
    } else {
        snprintf(buffer, bufferSize, "Time not set");
    }
}

//-----------------------------------------------------------
// DIAGNOSTIC: prints out a status display on sampling

void doStatus() {
    // Status command
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    Serial.println("\n=== Sampling Status ===");
    Serial.printf("Updates: %lu\n", voltageData.totalSamples);
    Serial.printf("Current voltage: %.2f V\n", voltageData.currentVoltage);
    Serial.printf("System ready: %s\n", voltageData.systemReady ? "YES" : "NO");
    Serial.printf("Sampling active: %s\n",
                  voltageData.samplingActive ? "YES" : "NO");
    Serial.printf("Buffer index: %d / %d\n", bufferIndex, BUFFER_SIZE);
    Serial.printf("DC Offset: %.4f V\n", DC_OFFSET);
    Serial.printf("Cal Factor: %.3f\n", CALIBRATION_FACTOR);
    Serial.printf("DRDY pin state: %s\n",
                  digitalRead(ADS_DRDY) ? "HIGH" : "LOW");
    uint8_t chip_id = readRegister(REG_STATUS);
    Serial.printf(
        "ADS1256 ID/STATUS: 0x%02X (Should be 0xXn where n is revision)\n",
        chip_id);
    xSemaphoreGive(dataMutex);
    Serial.println("======================\n");
}

//--------------------------------------------------------------------
// DIAGNOSTIC: RAW READINGS

void diagnosticRawReadings() {
    Serial.println("\n=== Raw ADC Diagnostic ===");
    Serial.println("Reading 100 samples...");

    int32_t minRaw = 8388607;
    int32_t maxRaw = -8388608;
    float minVolt = 999;
    float maxVolt = -999;
    float sumVolt = 0;

    for (int i = 0; i < 100; i++) {
        while (digitalRead(ADS_DRDY) == HIGH) {
            delayMicroseconds(10);
        }

        int32_t raw = readADC();
        float voltage = convertToVoltage(raw);

        if (raw < minRaw) minRaw = raw;
        if (raw > maxRaw) maxRaw = raw;
        if (voltage < minVolt) minVolt = voltage;
        if (voltage > maxVolt) maxVolt = voltage;
        sumVolt += voltage;

        // Print first 10 samples
        if (i < 10) {
            Serial.printf("Sample %d: Raw=%ld, Voltage=%.4f V\n", i, raw,
                          voltage);
        }

        delay(2);
    }

    float avgVolt = sumVolt / 100;
    float peakToPeak = maxVolt - minVolt;

    Serial.println("\nRaw Readings:");
    Serial.printf("- Raw range: %ld to %ld\n", minRaw, maxRaw);
    Serial.printf("- Voltage range: %.4f V to %.4f V\n", minVolt, maxVolt);
    Serial.printf("- Average: %.4f V\n", avgVolt);
    Serial.printf("- Peak-to-Peak: %.4f V (%.2f mV)\n", peakToPeak,
                  peakToPeak * 1000);

    // Calculate what the calibration factor should be
    float estimatedRMS = peakToPeak / (2.0 * sqrt(2.0));
    Serial.printf("\nEstimated RMS (uncalibrated): %.3f V\n", estimatedRMS);
    if (estimatedRMS > 0.1) {
        Serial.printf("Suggested calibration factor for 120VAC: %.1f\n",
                      120.0 / estimatedRMS);
    }
    Serial.println("\n");
}

//=========================================================================================================
// WEB INTERFACE

void handleRoot() {
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    bool sampling = voltageData.samplingActive;
    xSemaphoreGive(dataMutex);

    String html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='UTF-8'>";
    html +=
        "<meta name='viewport' content='width=device-width, "
        "initial-scale=1.0'>";
    html += "<title>Volta2000 Voltage Monitor</title>";
    html += "<style>";
    html +=
        "body { font-family: Arial, sans-serif; margin: 20px; background: "
        "#f0f0f0; }";
    html +=
        ".container { max-width: 800px; margin: 0 auto; background: white; "
        "padding: 20px; border-radius: 10px; box-shadow: 0 2px 5px "
        "rgba(0,0,0,0.1); }";
    html +=
        "h1 { color: #333; border-bottom: 2px solid #007bff; padding-bottom: "
        "10px; }";
    html +=
        ".metric { background: #f8f9fa; padding: 15px; margin: 10px 0; "
        "border-radius: 5px; border-left: 4px solid #007bff; }";
    html += ".metric-label { font-weight: bold; color: #666; }";
    html += ".metric-value { font-size: 24px; color: #333; margin-top: 5px; }";
    html += ".warning { border-left-color: #dc3545; background: #fff3cd; }";
    html += ".normal { border-left-color: #28a745; }";
    html += ".status-good { color: #28a745; }";
    html += ".status-warning { color: #dc3545; }";
    html +=
        ".note { font-size: 12px; color: #666; margin-top: 10px; font-style: "
        "italic; }";
    html += ".event-table { width: 100%; border-collapse: collapse; margin-top: 10px; }";
    html += ".event-table th { background: #007bff; color: white; padding: 8px; text-align: left; }";
    html += ".event-table td { padding: 8px; border-bottom: 1px solid #ddd; }";
    html += ".event-table tr:hover { background: #f5f5f5; }";
    html += ".btn { display: inline-block; padding: 10px 20px; margin: 5px; background: #007bff; color: white; text-decoration: none; border-radius: 5px; border: none; cursor: pointer; }";
    html += ".btn:hover { background: #0056b3; }";
    html += ".btn-danger { background: #dc3545; }";
    html += ".btn-danger:hover { background: #c82333; }";
    html += ".button-row { text-align: center; margin: 20px 0; }";
    html += ".copyright { text-align: center; margin-top: 30px; font-size: 11px; color: #999; }";
    html += "</style>";
    html +=
        "<script>setInterval(function() { location.reload(); }, "
        "2000);</script>";
    html += "</head><body>";
    html += "<div class='container'>";
    html += "<h1>⚡ Volta2000</h1>";

    // xSemaphoreTake(dataMutex, portMAX_DELAY);
    float voltage = voltageData.currentVoltage;
    float lowV = voltageData.lowVoltage;
    float highV = voltageData.highVoltage;
    unsigned long samples = voltageData.totalSamples;
    bool hasLowWarning = voltageData.lowVoltageEvent;
    bool hasHighWarning = voltageData.highVoltageEvent;
    String lastEvent = String(voltageData.lastEventTime);
    // xSemaphoreGive(dataMutex);

    if (startupFlag) {
        html += "<div class='warning'>Startup and calibration in progress.</div>";
        html += "</div></body></html>";
        server.send(200, "text/html", html);
        return;
    }

    String voltageClass =
        (hasLowWarning || hasHighWarning) ? "metric warning" : "metric normal";
    html += "<div class='" + voltageClass + "'>";
    html += "<div class='metric-label'>Current Voltage</div>";
    html += "<div class='metric-value'>" + String(voltage, 1) + " V RMS</div>";
    html +=
        "<div class='note'>24-bit ADS1256 @ 1000 SPS | 1-second averaging (60 "
        "cycles) | Auto-calibrated</div>";
    html += "</div>";

    html += "<div class='metric'>";
    html += "<div class='metric-label'>System Status</div>";
    html += "<div class='metric-value'>";
    if (hasLowWarning) {
        html += "<span class='status-warning'>⚠ LOW VOLTAGE</span>";
    } else if (hasHighWarning) {
        html += "<span class='status-warning'>⚠ HIGH VOLTAGE</span>";
    } else {
        html += "<span class='status-good'>✓ Normal</span>";
    }
    html += "</div></div>";

    html += "<div class='metric'>";
    html += "<div class='metric-label'>Voltage Range</div>";
    html += "<div class='metric-value' style='font-size: 18px;'>";
    html += "Low: " + String(lowV, 1) + " V | High: " + String(highV, 1) + " V";
    html += "</div></div>";

    // Event log table
    html += "<div class='metric'>";
    html += "<div class='metric-label'>Voltage Events</div>";

    xSemaphoreTake(dataMutex, portMAX_DELAY);
    if (eventCount == 0) {
        html += "<div style='margin-top: 10px; color: #666; font-style: italic;'>No voltage events recorded.</div>";
    } else {
        html += "<table class='event-table'>";
        html += "<tr><th>Timestamp</th><th>Event</th><th>Voltage</th></tr>";
        for (int i = eventCount - 1; i >= 0; i--) {  // Show newest first
            html += "<tr>";
            html += "<td>" + String(eventLog[i].timestamp) + "</td>";
            html += "<td>" + String(eventLog[i].description) + "</td>";
            html += "<td>" + String(eventLog[i].voltage, 1) + " V</td>";
            html += "</tr>";
        }
        html += "</table>";
    }
    xSemaphoreGive(dataMutex);
    html += "</div>";

    html += "<div class='metric'>";
    html += "<div class='metric-label'>Statistics</div>";
    html += "<div style='font-size: 16px; margin-top: 5px;'>";
    html += "Updates: " + String(samples) + "<br>";
    html += "DC Offset: " + String(DC_OFFSET, 3) + " V<br>";
    html += "Calibration Factor: " + String(CALIBRATION_FACTOR, 3) + "<br>";
    html += "Uptime: " + String(millis() / 1000) + " seconds<br>";
    html += "</div></div>";

    // Control buttons
    html += "<div class='button-row'>";
    html += "<a href='/calibrate' class='btn'>Calibrate to 120V</a>";
    html += "<a href='/reset' class='btn btn-danger'>Reset Min/Max & Events</a>";
    html += "</div>";

    char timestamp[32];
    getTimestamp(timestamp, sizeof(timestamp));
    html +=
        "<div style='text-align: center; margin-top: 20px; color: #666; "
        "font-size: 14px;'>";
    html += "Last Update: " + String(timestamp);
    html += "</div>";

    // Copyright
    html += "<div class='copyright'>";
    html += "&copy; D. Lapointe Echus Systems Corp.";
    html += "</div>";

    html += "</div></body></html>";

    server.send(200, "text/html", html);
}

//-----------------------------------------------------

void handleCalibrate() {
    String html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='UTF-8'>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
    html += "<title>Calibrating - Volta2000</title>";
    html += "<style>";
    html += "body { font-family: Arial, sans-serif; margin: 20px; background: #f0f0f0; text-align: center; }";
    html += ".container { max-width: 600px; margin: 50px auto; background: white; padding: 40px; border-radius: 10px; box-shadow: 0 2px 5px rgba(0,0,0,0.1); }";
    html += "h1 { color: #007bff; }";
    html += ".spinner { border: 4px solid #f3f3f3; border-top: 4px solid #007bff; border-radius: 50%; width: 50px; height: 50px; animation: spin 1s linear infinite; margin: 20px auto; }";
    html += "@keyframes spin { 0% { transform: rotate(0deg); } 100% { transform: rotate(360deg); } }";
    html += "</style>";
    html += "<script>setTimeout(function() { window.location.href = '/'; }, 4000);</script>";
    html += "</head><body>";
    html += "<div class='container'>";
    html += "<h1>⚡ Calibrating to 120V RMS</h1>";
    html += "<div class='spinner'></div>";
    html += "<p>Please wait... Calibration in progress.</p>";
    html += "<p>You will be redirected automatically.</p>";
    html += "</div></body></html>";

    server.send(200, "text/html", html);

    // Trigger calibration
    calibrateADCtoRMS();
}

//-----------------------------------------------------

void handleReset() {
    // Reset min/max voltages and clear event log
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    voltageData.lowVoltage = 120.0;
    voltageData.highVoltage = 120.0;
    voltageData.lowVoltageEvent = false;
    voltageData.highVoltageEvent = false;
    strcpy(voltageData.lastEventTime, "No events");
    eventCount = 0;
    xSemaphoreGive(dataMutex);

    String html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='UTF-8'>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
    html += "<title>Reset - Volta2000</title>";
    html += "<style>";
    html += "body { font-family: Arial, sans-serif; margin: 20px; background: #f0f0f0; text-align: center; }";
    html += ".container { max-width: 600px; margin: 50px auto; background: white; padding: 40px; border-radius: 10px; box-shadow: 0 2px 5px rgba(0,0,0,0.1); }";
    html += "h1 { color: #28a745; }";
    html += "</style>";
    html += "<script>setTimeout(function() { window.location.href = '/'; }, 2000);</script>";
    html += "</head><body>";
    html += "<div class='container'>";
    html += "<h1>✓ Reset Complete</h1>";
    html += "<p>Min/Max voltages reset to 120V</p>";
    html += "<p>Event log cleared</p>";
    html += "<p>Redirecting...</p>";
    html += "</div></body></html>";

    server.send(200, "text/html", html);
}

//-----------------------------------------------------

void handleData() {
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    String json = "{";
    json += "\"voltage\":" + String(voltageData.currentVoltage, 2) + ",";
    json += "\"lowVoltage\":" + String(voltageData.lowVoltage, 2) + ",";
    json += "\"highVoltage\":" + String(voltageData.highVoltage, 2) + ",";
    json += "\"hasLowWarning\":" +
            String(voltageData.lowVoltageEvent ? "true" : "false") + ",";
    json += "\"hasHighWarning\":" +
            String(voltageData.highVoltageEvent ? "true" : "false") + ",";
    json += "\"lastEvent\":\"" + String(voltageData.lastEventTime) + "\"";
    json += "}";
    xSemaphoreGive(dataMutex);

    server.send(200, "application/json", json);
}