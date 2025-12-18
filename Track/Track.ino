//------------------------------- Includes -------------------------------
#include <Arduino.h>
#include "SerialTransfer.h"
#include <esp_now.h>
#include <WiFi.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "Spule.h"

//------------------------------- WiFi Settings -------------------------------
const char* ssid = "WLun";
const char* password = "WLun_123";

//------------------------------- Pin Definitions -------------------------------
#define RXD2 16           // UART RX
#define TXD2 17           // UART TX
#define ONE_WIRE_BUS 32   // Temperature sensor data line

// Motor control pins: R_EN, L_EN, RPWM, LPWM
Spule spule1(21, 22, 23, 33);
Spule spule2(4, 5, 18, 19);
Spule spule3(14, 27, 26, 25);

//------------------------------- Message IDs -------------------------------
#define FREQUENT_FROM_POD           0x01   
#define INFREQUENT_FROM_POD         0x02   
#define FROM_TRACK                  0x03
#define PING_FROM_GUI               0x04
#define DIRECTION_FROM_GUI          0x05
#define POSITION_SET                0x06
#define DIRTOPOD                    0x07
#define POSITION_FROM_GUI           0x08
#define CALIBRATION_STATUS          0x09
#define ESPNOW_HB_TRACK_TO_GUI      0x0A

//------------------------------- Local Variables -------------------------------
bool drivable = false;        // Indicates if system can drive
bool status_gui = 0;          // GUI heartbeat status
volatile bool status_pod = 0; // POD heartbeat status

float boundary_right = 168;   // Right track boundary
float boundary_left = 8;      // Left track boundary

//------------------------------- Shared Variables -------------------------------
float set_position_gui = 0;   // Target position from GUI
uint8_t calibrate = 0;        // Calibration flag

int channel = 1;              // Default WiFi channel for ESP-NOW

// Data structure for track information
struct __attribute__((packed)) FromTrack {
  float temp_track;
  uint8_t direction_is;       // [0=stop, 1=right, 2=left, 8=off]
} fromTrack;

// Data structure for frequent POD updates
struct __attribute__((packed)) FrequentFromPod {
  float position;
  float velocity;
  float obstacle_right;
  float height;
  float obstacle_left;
} frequentFromPod;

//------------------------------- Timing Variables -------------------------------
unsigned long currentMillis;

unsigned long lastFrequentSendToGui = 0;
const long frequentIntervalToGui = 500;

const long IntervalPing = 1000;
unsigned long lastPingFromTrack = 0;
volatile uint32_t lastPingFromPod = 0;
unsigned long lastPingFromGui = 0;

unsigned long lastCheckedStatus = 0;

const long HbToPodInterval = 10000;
unsigned long lastHbToPod = 0;

unsigned long lastTempMillis = 0;
const long tempInterval = 1000;

//------------------------------- Mutex for Critical Sections -------------------------------
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

//------------------------------- UART and Serial Transfer -------------------------------
HardwareSerial SerialPort(2); // UART2
SerialTransfer GuiTransfer;
uint8_t incomingID;

//------------------------------- Temperature Sensor -------------------------------
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature tempsensor(&oneWire);

//------------------------------- ESP-NOW POD MAC -------------------------------
uint8_t slave_pod[] = {0x28, 0x56, 0x2F, 0x77, 0xB6, 0x38};

//------------------------------- Functions -------------------------------

// Send current direction to POD via ESP-NOW
void SendDirectionToPod() {
    uint8_t buffer[1 + sizeof(uint8_t)];
    buffer[0] = DIRTOPOD; // Set message ID
    memcpy(buffer + 1, &fromTrack.direction_is, sizeof(uint8_t)); 
    esp_err_t result = esp_now_send(slave_pod, buffer, sizeof(buffer));
}

// Send calibration status to POD
void SendCalibrationStatusToPod() {
    uint8_t buffer[1 + sizeof(uint8_t)];
    buffer[0] = CALIBRATION_STATUS;  
    memcpy(buffer + 1, &calibrate, sizeof(uint8_t));
    esp_now_send(slave_pod, buffer, sizeof(buffer));
}

// Send target position from GUI to POD
void SendGuiPositionToPod() {
    uint8_t buffer[1 + sizeof(float)];
    buffer[0] = POSITION_FROM_GUI;  
    memcpy(buffer + 1, &set_position_gui, sizeof(float));
    esp_now_send(slave_pod, buffer, sizeof(buffer));
}

// Send a heartbeat to POD (for debugging purposes)
void SendHBToPod() {
    uint8_t buffer[1 + sizeof(uint8_t)];
    buffer[0] = ESPNOW_HB_TRACK_TO_GUI;  
    uint8_t beat = 1;
    memcpy(buffer + 1, &beat, sizeof(uint8_t));
    esp_now_send(slave_pod, buffer, sizeof(buffer));
}

//------------------------------- ESP-NOW Callback -------------------------------

// Called when data is received from POD
void OnDataRecv(const uint8_t* mac, const uint8_t* incomingData, int len) {
    if (len < 1) return; // Safety check for at least 1 byte

    uint8_t msgID = incomingData[0];
    const uint8_t* payload = incomingData + 1;
    int payloadLen = len - 1;

    switch (msgID) { 
        case FREQUENT_FROM_POD:
            if (payloadLen == sizeof(FrequentFromPod)) {
                portENTER_CRITICAL_ISR(&mux);
                memcpy(&frequentFromPod, payload, sizeof(FrequentFromPod));
                status_pod = 1;
                lastPingFromPod = millis();
                portEXIT_CRITICAL_ISR(&mux);
            }
            break;
    }
}

//------------------------------- WiFi Initialization -------------------------------
void initWiFi() {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);
    Serial.print("Connecting to WiFi...");
    while (WiFi.status() != WL_CONNECTED) {
        Serial.print('.');
        delay(1000);
    }
    Serial.println(WiFi.localIP());
    channel = WiFi.channel();
    Serial.print("WiFi Channel: "); Serial.println(channel);
}

//------------------------------- Setup -------------------------------
void setup() {
    Serial.begin(115200); // USB serial
    SerialPort.begin(115200, SERIAL_8N1, RXD2, TXD2); // UART2
    GuiTransfer.begin(SerialPort);

    initWiFi();

    // Initialize coils/motors
    spule1.begin();
    spule2.begin();
    spule3.begin();

    // Initialize temperature sensor
    tempsensor.begin();
    tempsensor.setWaitForConversion(false);

    // Initialize ESP-NOW
    if (esp_now_init() != ESP_OK) {
        Serial.println("Error initializing ESP-NOW");
        return;
    }
    esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));

    // Setup POD peer for ESP-NOW communication
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, slave_pod, 6);
    peerInfo.channel = channel;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("Error adding ESP-NOW peer");
        return;
    }

    fromTrack.direction_is = 0; // Initialize track direction
}

//------------------------------- Loop -------------------------------
const unsigned long coilControlSeq = 20; // Coil control interval in ms
unsigned long lastcoilControlSeq = 0;

void loop() {
    currentMillis = millis();

    //------------------- Coil Control -------------------
    if ((currentMillis - lastcoilControlSeq >= coilControlSeq) && drivable) {
        // Safety: stop if hitting boundaries or obstacles
        if (fromTrack.direction_is == 2 && 
            (frequentFromPod.position <= boundary_left || frequentFromPod.obstacle_left < 8)) {
            fromTrack.direction_is = 0;
            SendDirectionToPod();   
        } else if (fromTrack.direction_is == 1 && 
            (frequentFromPod.position >= boundary_right || frequentFromPod.obstacle_right < 8)) {
            fromTrack.direction_is = 0;
            SendDirectionToPod();   
        }

        coilControll(spule1, spule2, spule3, fromTrack.direction_is, 700, 20, frequentFromPod.position);
        lastcoilControlSeq = currentMillis;
    }

    //------------------- Temperature Measurement -------------------
    if (currentMillis - lastTempMillis >= tempInterval) {
        if (tempsensor.isConversionComplete()) {
            fromTrack.temp_track = round(tempsensor.getTempCByIndex(0));
        }
        tempsensor.requestTemperatures();  // Non-blocking
        lastTempMillis = currentMillis;
    }

    //------------------- UART Receive -------------------
    if (GuiTransfer.available()) {
        uint8_t id = GuiTransfer.currentPacketID();
        uint16_t recSize = 0;

        switch (id) {
            case PING_FROM_GUI:
                status_gui = 1;
                lastPingFromGui = currentMillis;
                break;

            case DIRECTION_FROM_GUI:
                recSize = GuiTransfer.rxObj(fromTrack.direction_is, recSize);
                Serial.print("Direction received: "); Serial.println((int)fromTrack.direction_is);
                SendDirectionToPod();
                break;

            case CALIBRATION_STATUS:
                recSize = GuiTransfer.rxObj(calibrate, recSize);
                Serial.print("Calibration status received: "); Serial.println((int)calibrate);
                SendCalibrationStatusToPod();
                break;

            case POSITION_FROM_GUI:
                recSize = GuiTransfer.rxObj(set_position_gui, recSize);
                Serial.print("Position received from GUI: "); Serial.println(set_position_gui);
                SendGuiPositionToPod();
                break;
        }
    }

    //------------------- UART Send -------------------
    if (currentMillis - lastFrequentSendToGui >= frequentIntervalToGui) {
        uint16_t sendSize = 0;
        sendSize = GuiTransfer.txObj(fromTrack, sendSize);
        GuiTransfer.sendData(sendSize, FROM_TRACK);
        lastFrequentSendToGui = currentMillis;
    }

    //------------------- Periodic Heartbeat to POD -------------------
    if (currentMillis - lastHbToPod >= HbToPodInterval) {
        SendHBToPod();
        lastHbToPod = currentMillis;
    }

    //------------------- System Status Check -------------------
    if (currentMillis - lastCheckedStatus >= IntervalPing) {
        bool newdrivable = drivable;

        // Overheat protection
        if (fromTrack.temp_track > 70) {
            fromTrack.direction_is = 8;
            newdrivable = false;
            Serial.print("Overheat: "); Serial.println(fromTrack.temp_track);
        } 
        // Connection check
        else if (status_gui == 0 || status_pod == 0) {
            fromTrack.direction_is = 0;
            newdrivable = false;
            Serial.print("GUI connection: "); Serial.println(status_gui);
            Serial.print("POD connection: "); Serial.println(status_pod);
        } 
        else {
            newdrivable = true;
        }

        // Update POD if drivable changed to false
        if ((newdrivable != drivable) && (newdrivable == false)) {
            SendDirectionToPod();
        }

        drivable = newdrivable;
        lastCheckedStatus = currentMillis;
    }

    //------------------- Heartbeat Timeout -------------------
    if (currentMillis - lastPingFromGui >= IntervalPing && status_gui == 1) {
        status_gui = 0;
    }
    if (currentMillis - lastPingFromPod >= IntervalPing && status_pod == 1) {
        status_pod = 0;
    }
}