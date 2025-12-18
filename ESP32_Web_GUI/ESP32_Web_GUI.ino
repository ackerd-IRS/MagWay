//------------------------------- Includes -------------------------------
#include <Arduino.h>
#include "SerialTransfer.h"
#include <esp_now.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "LittleFS.h"
#include <Arduino_JSON.h>
#include <ESPmDNS.h>

//------------------------------- WiFi Settings -------------------------------
const char* ssid = "WLun";
const char* password = "WLun_123";

//------------------------------- UART Pins -------------------------------
#define RXD2 16 // UART RX
#define TXD2 17 // UART TX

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
volatile bool status_pod = 0;      // Heartbeat from POD
bool status_track = 0;             // Heartbeat from Track
uint8_t battery_soc = 0;           // Battery state of charge
int channel = 1;                   // WiFi/ESP-NOW channel

//------------------------------- Shared Variables -------------------------------
float set_position_gui = 0;        // Target position from GUI
uint8_t calibrate = 0;             // Calibration flag
uint8_t direction_cmd = 0;         // Direction command: [0=stop,1=right,2=left,8=off]

// Track data from track
struct __attribute__((packed)) FromTrack {
  float temp_track;
  uint8_t direction_is;            // [0=stop,1=right,2=left,8=off]
} fromTrack;

// Frequent POD updates
struct __attribute__((packed)) FrequentFromPod {
  float position;
  float velocity;
  float obstacle_right;
  float height;
  float obstacle_left;
} frequentFromPod;

// Infrequent POD updates
struct __attribute__((packed)) InfrequentFromPod {
  float R_object1;
  float R_object2;
  float R_object3;
  float L_object1;
  float L_object2;
  float L_object3;
  float temp_pod;
  float battery_voltage;
} infrequentFromPod;

//------------------------------- Timing Variables -------------------------------
unsigned long currentMillis;
const long frequentIntervalToGui = 100;      
unsigned long lastFrequentSendToGui = 0;
const long infrequentIntervalToGui = 500;    
unsigned long lastInfrequentSendToGui = 0;
const long Ping = 1000;                      
unsigned long lastPingFromTrack = 0;
volatile uint32_t lastPingFromPod = 0;
unsigned long lastPingFromGui = 0;

//------------------------------- Mutex for Critical Sections -------------------------------
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

//------------------------------- UART -------------------------------
HardwareSerial SerialPort(2); // UART2
SerialTransfer GuiTransfer;
uint8_t incomingID;

//------------------------------- Webserver -------------------------------
AsyncWebServer server(80);
AsyncEventSource events("/events");

//------------------------------- Functions -------------------------------

// Calculate battery state of charge based on voltage
int SoC(float U) {
    if (U > 4.15) return 100;
    if (U > 4.05) return 90;
    if (U > 3.975) return 80;
    if (U > 3.925) return 70;
    if (U > 3.875) return 60;
    if (U > 3.825) return 50;
    if (U > 3.75) return 40;
    if (U > 3.6) return 30;
    if (U > 3.35) return 20;
    if (U > 2.8) return 10;
    return 0;
}

// Convert POD/Track data to JSON for website
String statusPodToJson(int status) {
    JSONVar doc;
    doc["status_pod"] = status;
    return JSON.stringify(doc);
}
String statusTrackToJson(int status) {
    JSONVar doc;
    doc["status_track"] = status;
    return JSON.stringify(doc);
}
String batterysocToJson(int soc) {
    JSONVar doc;
    doc["battery_soc"] = soc;
    return JSON.stringify(doc);
}
String frequentFromPodToJson(const FrequentFromPod &data) {
    JSONVar doc;
    doc["position"] = data.position;
    doc["velocity"] = data.velocity;
    doc["obstacle_right"] = data.obstacle_right;
    doc["height"] = data.height;
    doc["obstacle_left"] = data.obstacle_left;
    return JSON.stringify(doc);
}
String infrequentFromPodToJson(const InfrequentFromPod &data) {
    JSONVar doc;
    doc["R_object1"] = data.R_object1;
    doc["R_object2"] = data.R_object2;
    doc["R_object3"] = data.R_object3;
    doc["L_object1"] = data.L_object1;
    doc["L_object2"] = data.L_object2;
    doc["L_object3"] = data.L_object3;
    doc["temp_pod"] = data.temp_pod;
    doc["battery_voltage"] = data.battery_voltage;
    return JSON.stringify(doc);
}
String fromTrackToJson(const FromTrack &data) {
    JSONVar doc;
    doc["temp_track"] = data.temp_track;
    doc["direction_is"] = data.direction_is;
    return JSON.stringify(doc);
}

//------------------------------- ESP-NOW Callback -------------------------------
// Handle data received from POD
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
    if (len < 1) return; // At least 1 byte needed for ID

    uint8_t msgID = incomingData[0];   // First byte = message ID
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
        case INFREQUENT_FROM_POD:
            if (payloadLen == sizeof(InfrequentFromPod)) {
                portENTER_CRITICAL_ISR(&mux);
                memcpy(&infrequentFromPod, payload, sizeof(InfrequentFromPod));
                portEXIT_CRITICAL_ISR(&mux);
            }
            break;
    }
}

//------------------------------- Website POST Callback -------------------------------
auto handleGuiPost = [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    String jsonString = "";
    for (size_t i = 0; i < len; i++) jsonString += (char)data[i];
    onNewGuiData(jsonString);
    request->send(200, "text/plain", "OK");
};

// Handle GUI input from website and forward via UART to track
void onNewGuiData(const String &jsonString) {
    JSONVar doc = JSON.parse(jsonString);
    if (JSON.typeof(doc) == "undefined") return;

    // Direction
    if (doc.hasOwnProperty("direction")) {
        direction_cmd = (uint8_t) doc["direction"];
        uint16_t sendSize = 0;
        sendSize = GuiTransfer.txObj(direction_cmd, sendSize);
        GuiTransfer.sendData(sendSize, DIRECTION_FROM_GUI);
        Serial.print("Direction: "); Serial.println(direction_cmd);
    }

    // Calibration
    if (doc.hasOwnProperty("calibrate")) {
        calibrate = (uint8_t) doc["calibrate"];
        uint16_t sendSize = 0;
        sendSize = GuiTransfer.txObj(calibrate, sendSize);
        GuiTransfer.sendData(sendSize, CALIBRATION_STATUS);
        Serial.print("Calibration Status: "); Serial.println(calibrate);
    }

    // Target Position
    if (doc.hasOwnProperty("position_to_set")) {
        set_position_gui = (float) double(doc["position_to_set"]);
        uint16_t sendSize = 0;
        sendSize = GuiTransfer.txObj(set_position_gui, sendSize);
        GuiTransfer.sendData(sendSize, POSITION_FROM_GUI);
        Serial.print("GUI Position: "); Serial.println(set_position_gui);
    }
}

//------------------------------- Filesystem & WiFi -------------------------------
void initLittleFS() {
    if (!LittleFS.begin()) Serial.println("Error mounting LittleFS");
    else Serial.println("LittleFS mounted successfully");
}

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
    Serial.print("AP Channel: "); Serial.println(channel);
}

//------------------------------- Setup -------------------------------
void setup() {
    Serial.begin(115200); 
    SerialPort.begin(115200, SERIAL_8N1, RXD2, TXD2);
    GuiTransfer.begin(SerialPort);

    initWiFi();
    initLittleFS();

    // Initialize ESP-NOW
    if (esp_now_init() != ESP_OK) return;
    esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));

    // Start mDNS
    if (!MDNS.begin("esp32")) Serial.println("mDNS error");
    else Serial.println("mDNS started: esp32.local");

    // Webserver endpoints
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(LittleFS, "/index.html", "text/html");
    });
    server.serveStatic("/", LittleFS, "/");
    server.addHandler(&events);

    server.on("/gui_direction", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL, handleGuiPost);
    server.on("/gui_calibrate", HTTP_POST, [](AsyncWebServerRequest *request){}, NULL, handleGuiPost);
    server.on("/gui_position", HTTP_POST,  [](AsyncWebServerRequest *request){}, NULL, handleGuiPost);

    server.begin();
}

//------------------------------- Main Loop -------------------------------
void loop() {
    currentMillis = millis();

    // ----- Send frequent data to website -----
    if (currentMillis - lastFrequentSendToGui >= frequentIntervalToGui) {
        events.send(frequentFromPodToJson(frequentFromPod).c_str(), "frequentFromPod", currentMillis);
        events.send(fromTrackToJson(fromTrack).c_str(), "fromTrack", currentMillis);
        lastFrequentSendToGui = currentMillis;
    }

    // ----- Send infrequent data to website -----
    if (currentMillis - lastInfrequentSendToGui >= infrequentIntervalToGui) {
        events.send(infrequentFromPodToJson(infrequentFromPod).c_str(), "infrequentFromPod", currentMillis);
        battery_soc = SoC(infrequentFromPod.battery_voltage);    
        events.send(batterysocToJson(battery_soc).c_str(), "battery_soc", currentMillis);
        events.send(statusTrackToJson(status_track).c_str(), "status_track", currentMillis);
        events.send(statusPodToJson(status_pod).c_str(), "status_pod", currentMillis);
        lastInfrequentSendToGui = currentMillis;
    }

    // ----- UART receive from track -----
    if (GuiTransfer.available()) {
        uint8_t id = GuiTransfer.currentPacketID();
        uint16_t recSize = 0;
        switch (id) {
            case FROM_TRACK:
                recSize = GuiTransfer.rxObj(fromTrack, recSize);
                status_track = 1;
                lastPingFromTrack = currentMillis;
                break;
        }
    }

    // ----- UART ping to GUI -----
    if (currentMillis - lastPingFromGui >= Ping) {
        uint8_t alive = 1;
        uint16_t sendSize = 0;
        sendSize = GuiTransfer.txObj(alive, sendSize);
        GuiTransfer.sendData(sendSize, PING_FROM_GUI);
        lastPingFromGui = currentMillis;
    }

    // ----- Heartbeat timeout -----
    if (currentMillis - lastPingFromTrack >= Ping && status_track == 1) status_track = 0;
    if (currentMillis - lastPingFromPod >= Ping && status_pod == 1) status_pod = 0;
}
