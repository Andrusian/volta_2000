// src/main.cpp
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <SPI.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <time.h>
#include <Preferences.h>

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
Preferences preferences;

float calibrationFactor = 1.0;
float CALIBRATION_FACTOR_DEFAULT = 214.347;  // default
bool autoCalibrated = false;
bool calibrationRequested = false;

// Event log structure
struct EventLog {
    char timestamp[20];
    char description[51];
    float voltage;
};

const int MAX_EVENTS = 30;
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
void handleWifiReset();
void handleCurrent();
void handleGraph();
void updateDisplay1();
void updateDisplay2();
void initDisplay();
bool loadCalibration(void);
void saveCalibration(void);

// ==============================================================================
// Setup
//

void setup() {
    Serial.begin(115200);
    delay(2500);

    Serial.println("\n=== VOLTA2000 AC Voltage Monitor STARTUP ===");

    // load calibration from previous operation

    bool success = loadCalibration();
    if (!success) {
        calibrationFactor = CALIBRATION_FACTOR_DEFAULT;
    }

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
    server.on("/wifireset", handleWifiReset);
    server.on("/graph", handleGraph);
    server.on("/current", handleCurrent);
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

    // DIAGNOSTIC: Read a few samples to verify ADS1256 is working
    Serial.println("🗸 Testing ADS1256 with 5 sample readings...");
    for (int i = 0; i < 5; i++) {
        waitDRDY();
        int32_t raw = readADC();
        float voltage = convertToVoltage(raw);
        Serial.printf("  Sample %d: Raw=%ld (0x%06lX), Voltage=%.4fV\n",
                      i + 1, raw, raw & 0xFFFFFF, voltage);
        delay(10);
    }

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
    addEvent("Restart from power interruption", 0.0);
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
        updateDisplay1();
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
    addEvent("Voltage calibration", 120.);

    // Get current measurement
    // xSemaphoreTake(dataMutex, portMAX_DELAY);
    unsigned long startSamples = voltageData.totalSamples;
    // xSemaphoreGive(dataMutex);

    // xSemaphoreTake(dataMutex, portMAX_DELAY);
    unsigned long newSamples = voltageData.totalSamples;
    float currentReading = voltageData.currentVoltage;
    // xSemaphoreGive(dataMutex);

    // Calculate new calibration factor
    float oldFactor = calibrationFactor;
    float uncalibratedReading = currentReading / oldFactor;
    // Serial.printf("DEBUG old calibration: %.3f\n", oldFactor);
    // Serial.printf("DEBUG currentReading: %.3f\n", currentReading);
    if (uncalibratedReading > 0.001) {
        calibrationFactor = 120.0 / uncalibratedReading;
        Serial.println("🗸 Calibration complete:");
        Serial.printf("🗸 Old calibration factor: %.3f\n", oldFactor);
        Serial.printf("🗸 New calibration factor: %.3f\n\n", CALIBRATION_FACTOR_DEFAULT);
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
    display.println("AP: Volta2000");
    display.println("IP: 192.168.4.1");
    display.println("Initializing...");
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.display();

    Serial.println("🗸 OLED Display initialized");
}

void updateDisplay2() {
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

    // Blue area: Show DC offset and calibration factor
    display.setTextSize(1);
    display.setCursor(0, 18);
    display.print("DC:");
    display.print(DC_OFFSET, 3);
    display.print("V");

    display.setCursor(0, 28);
    display.print("Cal:");
    display.print(calibrationFactor, 1);

    display.setCursor(0, 38);
    display.print(lowV, 1);
    display.print("V/");
    display.print(highV, 1);
    display.print("V");

    // IP Address and time at bottom
    display.setCursor(0, 54);
    display.setTextSize(1);
    String ipStr = WiFi.localIP().toString();
    if (ipStr.length() > 15) {
        ipStr = ipStr.substring(0, 15);
    }
    display.print(ipStr);
    display.print(" ");
    display.print(timeStr);

    display.display();
}

void updateDisplay1() {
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
        strftime(timestamp, sizeof(timestamp), "%b %d %H:%M:%S", &timeinfo);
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

//--------------------

void setupWiFi() {
    wm.setConfigPortalTimeout(300);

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
    writeRegister(REG_STATUS, 0x04);
    delay(5);

    writeRegister(REG_MUX, 0x01);  // 0x08 = AIN0(+) to AINCOM(-)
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
    boolean spikeDetected = false;
    boolean spikeValue = 0.0;
    int spikeCounter = 0;

    // sum up the squares of the samples

    for (int i = 0; i < bufferIndex; i++) {
        // TODO: kick out zero voltages from buffer

        float acVoltage = voltageBuffer[i] - DC_OFFSET;
        sumSquares += acVoltage * acVoltage;

        // look for narrow voltage spikes that would
        // be lost in the RMS values

        if (acVoltage > 200) {  //~20% over 169V
            spikeDetected = true;
            spikeCounter++;
            if (acVoltage > spikeValue) {
                spikeValue = acVoltage;
            }
        }

        validSamples++;
    }

    // report spike if it occured, max once per sampling

    if (spikeDetected) {
        // max spike voltage reported
        // assumes spike voltages are contiguous, that is, only one spike

        char eventDesc[30];
        snprintf(eventDesc, sizeof(eventDesc), "Spike %d ms", spikeCounter);
        addEvent(eventDesc, spikeValue);
    }
    spikeDetected = false;  // clear detection, this code not needed but...
    spikeCounter = 0;
    spikeValue = 0;

    // check to make sure we at least some valid samples

    if (validSamples > 0) {
        // calculate the overall RMS

        float rms = sqrt(sumSquares / validSamples);

        // Apply calibration factor
        float calibratedRMS = rms * calibrationFactor;

        // Update shared data
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        float previousVoltage = voltageData.currentVoltage;
        voltageData.currentVoltage = calibratedRMS;
        voltageData.totalSamples++;

        // Track min/max and log events

        if (calibratedRMS < voltageData.lowVoltage) {
            voltageData.lowVoltage = calibratedRMS;

            // only do a log if it is fairly low
            // low voltage events are frequent

            if (calibratedRMS < 117.5) {
                // Add event to log
                char eventDesc[50];
                snprintf(eventDesc, sizeof(eventDesc), "New min volt");
                addEvent(eventDesc, calibratedRMS);
            }
        }
        if (calibratedRMS > voltageData.highVoltage) {
            voltageData.highVoltage = calibratedRMS;

            // only do a log if voltage is unusually high
            // low voltage events are more common than high
            // ones but are more concerning

            if (calibratedRMS > 121.5) {
                // Add event to log
                char eventDesc[50];
                snprintf(eventDesc, sizeof(eventDesc), "New max volt");
                addEvent(eventDesc, calibratedRMS);
            }
        }

        if (calibratedRMS < 114.0) {
            if (calibratedRMS < voltageData.lowVoltage) {
                voltageData.lowVoltageEvent = true;
                getTimestamp(voltageData.lastEventTime,
                             sizeof(voltageData.lastEventTime));

                // Add event to log
                char eventDesc[50];
                snprintf(eventDesc, sizeof(eventDesc), "Undervolt -5%%");
                addEvent(eventDesc, calibratedRMS);
            }
        } else if (calibratedRMS > 126.0) {
            if (calibratedRMS > voltageData.highVoltage) {
                voltageData.highVoltageEvent = true;
                getTimestamp(voltageData.lastEventTime,
                             sizeof(voltageData.lastEventTime));

                // Add event to log
                char eventDesc[50];
                snprintf(eventDesc, sizeof(eventDesc), "Overvolt +5%%");
                addEvent(eventDesc, calibratedRMS);
            }
        }

        xSemaphoreGive(dataMutex);
    }
}

//----------------- save calibration to NVRam

void saveCalibration() {
    preferences.begin("cal", false);  // namespace "cal", RW mode

    preferences.putFloat("vtorms", calibrationFactor);

    preferences.end();  // Close storage
}

//---------------- load calibration from NVram

bool loadCalibration() {
    preferences.begin("cal", true);  // read-only mode

    bool has = preferences.isKey("vtorms");

    if (has) {
        calibrationFactor = preferences.getFloat("vtorms", 0.0f);
        preferences.end();
        return true;
    }

    preferences.end();
    return false;  // Not previously stored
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

//================================================================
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
    Serial.printf("Cal Factor: %.3f\n", calibrationFactor);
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
    Serial.println("\n=== CONTINUOUS RAW ADC MONITORING ===");
    Serial.println("Sampling for 10 seconds...");

    float minVolt = 999;
    float maxVolt = -999;
    float sumVolt = 0;
    int samples = 0;

    unsigned long startTime = millis();
    while (millis() - startTime < 10000) {  // 10 seconds
        if (digitalRead(ADS_DRDY) == LOW) {
            int32_t raw = readADC();
            float voltage = convertToVoltage(raw);

            if (voltage < minVolt) minVolt = voltage;
            if (voltage > maxVolt) maxVolt = voltage;
            sumVolt += voltage;
            samples++;

            // Print every 100ms
            if (samples % 100 == 0) {
                Serial.printf("Sample %d: raw: %d V=%.4f, Min=%.4f, Max=%.4f, Avg=%.4f\n",
                              samples, raw, voltage, minVolt, maxVolt, sumVolt / samples);
            }
        }
    }

    float avgVolt = sumVolt / samples;
    float peakToPeak = maxVolt - minVolt;
    float peakAmplitude = peakToPeak / 2.0;
    float estimatedRMS = peakAmplitude / 1.414;

    Serial.println("\n=== RESULTS ===");
    Serial.printf("Samples collected: %d\n", samples);
    Serial.printf("DC Average: %.4f V\n", avgVolt);
    Serial.printf("Min: %.4f V, Max: %.4f V\n", minVolt, maxVolt);
    Serial.printf("Peak-to-Peak: %.4f V (%.2f mV)\n", peakToPeak, peakToPeak * 1000);
    Serial.printf("Peak Amplitude: %.4f V\n", peakAmplitude);
    Serial.printf("Estimated RMS (uncalibrated): %.4f V\n", estimatedRMS);
    Serial.printf("Required cal factor for 120V: %.1f\n", 120.0 / estimatedRMS);
    Serial.printf("Current DC_OFFSET global: %.4f V\n", DC_OFFSET);
    Serial.printf("DC drift from measured: %.4f V\n", avgVolt - DC_OFFSET);
    Serial.println("===================\n");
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
    html += ".btn-good { background: #00cc00; }";
    html += ".btn-warning { background: #999900; }";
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
    html += "Calibration Factor: " + String(calibrationFactor, 3) + "<br>";
    html += "Uptime: " + String(millis() / 1000) + " seconds<br>";
    html += "</div></div>";

    // Control buttons
    html += "<div class='button-row'>";
    html += "<a href='/graph' class='btn btn-good'>Graph</a>";
    html += "<a href='/calibrate' class='btn'>Calibrate to 120V</a>";
    html += "<a href='/reset' class='btn btn-warning'>Clear Events</a>";
    html += "<a href='/wifireset' class='btn btn-danger'>Reset WIFI</a>";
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

//------------------------------------------------------
// fetches current timestamp and voltage

void handleCurrent() {
    // Get current timestamp
    char timeStr[32];
    getTimestamp(timeStr, sizeof(timeStr));

    // Get current voltage
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    float voltage = voltageData.currentVoltage;
    xSemaphoreGive(dataMutex);

    // Return JSON
    String json = "{";
    json += "\"timestamp\":\"" + String(timeStr) + "\",";
    json += "\"voltage\":" + String(voltage, 2);
    json += "}";

    server.send(200, "application/json", json);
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

    // reset high/low events
    // but don't clear event log!!

    xSemaphoreTake(dataMutex, portMAX_DELAY);
    voltageData.lowVoltage = 120.0;
    voltageData.highVoltage = 120.0;
    voltageData.lowVoltageEvent = false;
    voltageData.highVoltageEvent = false;
    xSemaphoreGive(dataMutex);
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

    server.send(200, "text/html", json);
}

void handleWifiReset() {
    String json = "{";
    json += "Erasing WIFI presets!<p>";
    json += "You'll need to reconnect to Volta2000 on your phone<br>";
    json += "and connect to a wifi.";
    json += "}";
    server.send(200, "application/json", json);

    wm.resetSettings();
    ESP.restart();
}

void handleGraph() {
    String html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='UTF-8'>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
    html += "<title>Voltage Graph - Volta2000</title>";
    html += "<style>";
    html += "body { font-family: Arial, sans-serif; margin: 20px; background: #f0f0f0; }";
    html += ".container { max-width: 1300px; margin: 0 auto; background: white; padding: 20px; border-radius: 10px; box-shadow: 0 2px 5px rgba(0,0,0,0.1); }";
    html += "h1 { color: #333; border-bottom: 2px solid #007bff; padding-bottom: 10px; }";
    html += ".chart-container { width: 1200px; height: 900px; margin: 20px auto; overflow-x: auto; }";
    html += "#chart { width: 1200px; height: 900px; }";
    html += ".stats { display: flex; justify-content: space-around; margin: 20px 0; }";
    html += ".stat { text-align: center; padding: 10px; background: #f8f9fa; border-radius: 5px; }";
    html += ".stat-value { font-size: 24px; font-weight: bold; color: #007bff; }";
    html += ".stat-label { font-size: 12px; color: #666; }";
    html += ".btn { display: inline-block; padding: 10px 20px; margin: 10px 5px; background: #007bff; color: white; text-decoration: none; border-radius: 5px; }";
    html += ".btn:hover { background: #0056b3; }";
    html += "</style>";
    html += "<script src='https://cdn.jsdelivr.net/npm/chart.js@3.9.1/dist/chart.min.js'></script>";
    html += "</head><body>";
    html += "<div class='container'>";
    html += "<h1>⚡ Volta2000 - Real-Time Voltage Graph</h1>";
    html += "<div class='stats'>";
    html += "<div class='stat'><div class='stat-value' id='currentV'>--</div><div class='stat-label'>Current (V RMS)</div></div>";
    html += "<div class='stat'><div class='stat-value' id='minV'>--</div><div class='stat-label'>Minimum (V)</div></div>";
    html += "<div class='stat'><div class='stat-value' id='maxV'>--</div><div class='stat-label'>Maximum (V)</div></div>";
    html += "<div class='stat'><div class='stat-value' id='avgV'>--</div><div class='stat-label'>Average (V)</div></div>";
    html += "</div>";
    html += "<div class='chart-container'>";
    html += "<canvas id='chart' width='1200' height='900'></canvas>";
    html += "</div>";
    html += "<div style='text-align: center;'>";
    html += "<a href='/' class='btn'>Back to Dashboard</a>";
    html += "</div>";
    html += "</div>";

    // JavaScript for chart and data fetching
    html += "<script>";
    html += "const MAX_POINTS = 600;";                              // 600 seconds = 10 minutes
    html += "let voltageData = new Array(MAX_POINTS).fill(null);";  // Pre-allocate array with nulls
    html += "let currentIndex = 0;";
    html += "let startTime = Date.now();";

    // Create fixed time labels 0-599
    html += "let timeLabels = [];";
    html += "for(let i = 0; i < MAX_POINTS; i++) { timeLabels.push(i); }";

    html += "const ctx = document.getElementById('chart').getContext('2d');";
    html += "const chart = new Chart(ctx, {";
    html += "  type: 'line',";
    html += "  data: {";
    html += "    labels: timeLabels,";
    html += "    datasets: [{";
    html += "      label: 'Voltage (V RMS)',";
    html += "      data: voltageData,";
    html += "      borderColor: '#007bff',";
    html += "      backgroundColor: 'rgba(0, 123, 255, 0.1)',";
    html += "      borderWidth: 2,";
    html += "      pointRadius: 1,";
    html += "      tension: 0.1,";
    html += "      spanGaps: false";  // Don't connect across null values
    html += "    }]";
    html += "  },";
    html += "  options: {";
    html += "    responsive: false,";
    html += "    maintainAspectRatio: false,";
    html += "    scales: {";
    html += "      x: { ";
    html += "        title: { display: true, text: 'Time (seconds)' },";
    html += "        min: 0,";
    html += "        max: 599";
    html += "      },";
    html += "      y: { ";
    html += "        title: { display: true, text: 'Voltage (V RMS)' },";
    html += "        min: 100,";
    html += "        max: 150";
    html += "      }";
    html += "    },";
    html += "    animation: { duration: 0 },";
    html += "    plugins: {";
    html += "      legend: { display: true, position: 'top' }";
    html += "    }";
    html += "  }";
    html += "});";

    html += "function updateChart() {";
    html += "  fetch('/current')";
    html += "    .then(response => response.json())";
    html += "    .then(data => {";
    html += "      const elapsed = Math.floor((Date.now() - startTime) / 1000);";
    html += "      if (elapsed < MAX_POINTS) {";
    html += "        voltageData[elapsed] = data.voltage;";
    html += "        currentIndex = elapsed;";
    html += "      } else {";
    html += "        const idx = elapsed % MAX_POINTS;";
    html += "        voltageData[idx] = data.voltage;";
    html += "        currentIndex = idx;";
    html += "      }";
    html += "      chart.update();";
    html += "      document.getElementById('currentV').textContent = data.voltage.toFixed(1);";
    html += "      const validData = voltageData.filter(v => v !== null);";
    html += "      if (validData.length > 0) {";
    html += "        const min = Math.min(...validData);";
    html += "        const max = Math.max(...validData);";
    html += "        const avg = (validData.reduce((a,b) => a+b, 0) / validData.length);";
    html += "        document.getElementById('minV').textContent = min.toFixed(1);";
    html += "        document.getElementById('maxV').textContent = max.toFixed(1);";
    html += "        document.getElementById('avgV').textContent = avg.toFixed(1);";
    html += "      }";
    html += "    })";
    html += "    .catch(error => console.error('Error:', error));";
    html += "}";

    html += "updateChart();";
    html += "setInterval(updateChart, 1000);";  // Update every second
    html += "</script>";

    html += "</body></html>";

    server.send(200, "text/html", html);
}