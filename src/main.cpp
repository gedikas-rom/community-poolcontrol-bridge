/**
 * ESP32 #2 - ESP-NOW Bridge (bidirectional)
 *
 * Direction Node -> Poolcontrol:
 *   1. Receive ESP-NOW packet (sensor_message) from a node
 *   2. Build uart_message: node MAC + sensor_message
 *   3. Send as raw bytes + '\n' via Serial1 to Poolcontrol
 *
 * Direction Poolcontrol -> Node:
 *   1. Read uart_message (206 bytes + '\n') from Poolcontrol over Serial2
 *   2. Register target node by MAC as ESP-NOW peer (if not known yet)
 *   3. Send sensor_message to the node via ESP-NOW
 *
 * Wiring to ESP32 #1 (Poolcontrol):
 *   Bridge  GPIO17 (TX2)  ->  Poolcontrol RX
 *   Bridge  GPIO16 (RX2)  <-  Poolcontrol TX
 *   GND <-> GND
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <ArduinoJson.h>
#include "sensor_message.h"

#define ESPNOW_CHANNEL  1
#define BRIDGE_SERIAL   Serial1
#define BRIDGE_BAUD     115200
#define BRIDGE_RX_PIN   16
#define BRIDGE_TX_PIN   17

// XIAO ESP32-C6 RF switch pins:
// GPIO3  -> WiFi function enable (LOW = enabled)
// GPIO14 -> antenna select (HIGH = external antenna, LOW = onboard antenna)
static constexpr uint8_t XIAO_C6_WIFI_ENABLE_PIN = 3;
static constexpr uint8_t XIAO_C6_WIFI_ANT_PIN    = 14;

static const char *firmware = "0.2.1";
static bool poolcontrolReady = false;
static bool startupInfoSent = false;
static unsigned long lastHelloMs = 0;
static const unsigned long HELLO_INTERVAL_MS = 1500;

static void ensurePeer(const uint8_t *mac, wifi_interface_t ifidx);

static void getStaMac(uint8_t out[6]) {
    if (esp_wifi_get_mac(WIFI_IF_STA, out) != ESP_OK) {
        // Fallback for cores where esp_wifi_get_mac is not ready yet.
        WiFi.macAddress(out);
    }
}

static void formatMac(const uint8_t *mac, char *out, size_t outSize) {
    snprintf(out, outSize, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void sendBridgeAnnounce(const uint8_t *dstMac) {
    sensor_message msg = {};
    strncpy(msg.id, "bridge/announce", sizeof(msg.id) - 1);

    uint8_t staMac[6] = {0};
    getStaMac(staMac);

    char macStr[18] = {0};
    formatMac(staMac, macStr, sizeof(macStr));

    JsonDocument doc;
    doc["mac"] = macStr;
    doc["channel"] = ESPNOW_CHANNEL;
    doc["firmware"] = firmware;
    serializeJson(doc, msg.payload, sizeof(msg.payload));

    ensurePeer(dstMac, WIFI_IF_STA);
    esp_err_t result = esp_now_send(dstMac, (uint8_t *)&msg, sizeof(sensor_message));
    Serial.printf("[BRIDGE] Sent announce to %02X:%02X:%02X:%02X:%02X:%02X result=%s\n",
                  dstMac[0], dstMac[1], dstMac[2], dstMac[3], dstMac[4], dstMac[5],
                  result == ESP_OK ? "OK" : "ERROR");
}

static void sendUartControlMessage(const char *id, const char *payload = "") {
    uart_message umsg = {};
    uint8_t staMac[6] = {0};
    getStaMac(staMac);
    memcpy(umsg.mac, staMac, 6);

    strncpy(umsg.msg.id, id, sizeof(umsg.msg.id) - 1);
    strncpy(umsg.msg.payload, payload, sizeof(umsg.msg.payload) - 1);

    BRIDGE_SERIAL.write((uint8_t *)&umsg, sizeof(uart_message));
    BRIDGE_SERIAL.write('\n');
}

static void sendBridgeStartupInfo() {
    JsonDocument doc;
    doc["sensor"] = "bridge";
    doc["firmware"] = firmware;

    char payload[180] = {0};
    serializeJson(doc, payload, sizeof(payload));
    sendUartControlMessage("set-sensordata", payload);
    Serial.printf("[BRIDGE] Startup info sent. firmware=%s\n", firmware);
}

static void sendBridgeHelloIfNeeded() {
    if (poolcontrolReady) return;

    const unsigned long now = millis();
    if (lastHelloMs != 0 && (now - lastHelloMs < HELLO_INTERVAL_MS)) return;

    lastHelloMs = now;
    sendUartControlMessage("bridge/hello", "");
    Serial.println("[BRIDGE] Sent handshake: bridge/hello");
}

// Helper function: register MAC as peer with correct Wi-Fi interface
static void ensurePeer(const uint8_t *mac, wifi_interface_t ifidx = WIFI_IF_STA) {
    esp_now_peer_info_t peer = {};
    const bool exists = esp_now_is_peer_exist(mac);

    if (exists && esp_now_get_peer(mac, &peer) == ESP_OK) {
        if (peer.ifidx == ifidx && peer.channel == ESPNOW_CHANNEL) {
            return;
        }

        // Re-create peer when interface/channel changed.
        esp_now_del_peer(mac);
    }

    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx = ifidx;
    peer.encrypt = false;

    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.printf("[BRIDGE] Failed to add peer (if=%d): "
                      "%02X:%02X:%02X:%02X:%02X:%02X\n",
                      (int)ifidx,
                      mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
}

// Direction Node -> Poolcontrol
void onDataReceived(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int len) {
    const uint8_t *mac = esp_now_info->src_addr;
    
    if (len != sizeof(sensor_message)) {
        Serial.printf("[BRIDGE] Invalid ESP-NOW length: %d\n", len);
        return;
    }

    sensor_message inMsg = {};
    memcpy(&inMsg, data, sizeof(sensor_message));
    inMsg.id[sizeof(inMsg.id) - 1] = '\0';
    inMsg.payload[sizeof(inMsg.payload) - 1] = '\0';

    if (strcmp(inMsg.id, "bridge/discover") == 0) {
        sendBridgeAnnounce(mac);
        return;
    }

    // Keep node as a peer so we can respond later
    ensurePeer(mac, WIFI_IF_STA);

    // Build uart_message: node MAC + received sensor_message
    uart_message umsg;
    memcpy(umsg.mac, mac, 6);
    memcpy(&umsg.msg, data, sizeof(sensor_message));

    // Raw bytes + '\n' to Poolcontrol
    BRIDGE_SERIAL.write((uint8_t *)&umsg, sizeof(uart_message));
    BRIDGE_SERIAL.write('\n');

    Serial.printf("[BRIDGE] Node→PC  MAC=%02X:%02X:%02X:%02X:%02X:%02X  id='%s'\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                  umsg.msg.id);
}

// Direction Poolcontrol -> Node
// Buffer for incoming uart_message bytes from Poolcontrol
static uint8_t _rxBuf[sizeof(uart_message)];
static size_t  _rxLen = 0;

static void handleUartInput() {
    while (BRIDGE_SERIAL.available()) {
        uint8_t b = (uint8_t)BRIDGE_SERIAL.read();

        if (b == '\n') {
            if (_rxLen == sizeof(uart_message)) {
                uart_message umsg;
                memcpy(&umsg, _rxBuf, sizeof(uart_message));
                umsg.msg.id[sizeof(umsg.msg.id) - 1]           = '\0';
                umsg.msg.payload[sizeof(umsg.msg.payload) - 1] = '\0';

                if (strcmp(umsg.msg.id, "bridge/ready") == 0) {
                    poolcontrolReady = true;
                    Serial.println("[BRIDGE] Handshake complete: bridge/ready");
                    if (!startupInfoSent) {
                        sendBridgeStartupInfo();
                        startupInfoSent = true;
                    }
                    _rxLen = 0;
                    continue;
                }

                Serial.printf("[BRIDGE] PC→Node  MAC=%02X:%02X:%02X:%02X:%02X:%02X"
                              "  id='%s' payload='%s'\n",
                              umsg.mac[0], umsg.mac[1], umsg.mac[2],
                              umsg.mac[3], umsg.mac[4], umsg.mac[5],
                              umsg.msg.id, umsg.msg.payload);
                // Ensure target peer and send sensor_message via ESP-NOW
                ensurePeer(umsg.mac, WIFI_IF_STA);
                esp_err_t result = esp_now_send(umsg.mac,
                                                (uint8_t *)&umsg.msg,
                                                sizeof(sensor_message));

                Serial.printf("[BRIDGE] PC→Node  MAC=%02X:%02X:%02X:%02X:%02X:%02X"
                              "  id='%s'  result=%s\n",
                              umsg.mac[0], umsg.mac[1], umsg.mac[2],
                              umsg.mac[3], umsg.mac[4], umsg.mac[5],
                              umsg.msg.id,
                              result == ESP_OK ? "OK" : "ERROR");
                if (result != ESP_OK) {
                    switch (result)
                    {
                    case ESP_ERR_ESPNOW_NOT_INIT:
                        Serial.println("[BRIDGE] ESP-NOW not initialized");
                        break;
                    case ESP_ERR_ESPNOW_ARG:
                        Serial.println("[BRIDGE] Invalid argument");
                        break;
                    case ESP_ERR_ESPNOW_INTERNAL:
                        Serial.println("[BRIDGE] Internal error");
                        break;
                    case ESP_ERR_ESPNOW_NO_MEM:
                        Serial.println("[BRIDGE] Out of memory");
                        break;
                    case ESP_ERR_ESPNOW_NOT_FOUND:
                        Serial.println("[BRIDGE] Peer not found");
                        break;
                    case ESP_ERR_ESPNOW_IF:
                        Serial.println("[BRIDGE] Current WiFi interface doesn't match that of peer");
                        break;
                    default:
                        Serial.printf("[BRIDGE] Failed to send to node: "
                                  "%02X:%02X:%02X:%02X:%02X:%02X\n",
                                  umsg.mac[0], umsg.mac[1], umsg.mac[2],
                                  umsg.mac[3], umsg.mac[4], umsg.mac[5]);

                        break;
                    }
                }
            } else if (_rxLen > 0) {
                Serial.printf("[BRIDGE] Invalid UART length: %d (expected %d)\n",
                              _rxLen, sizeof(uart_message));
            }
            _rxLen = 0;

        } else {
            if (_rxLen < sizeof(_rxBuf)) {
                _rxBuf[_rxLen++] = b;
            } else {
                Serial.println("[BRIDGE] UART Buffer Overflow – re-sync.");
                _rxLen = 0;
            }
        }
    }
}

// Setup / Loop
void setup() {
    Serial.begin(115200);
    delay(2000); // Wait for Serial to initialize
    Serial.println("[BRIDGE] Starting ESP-NOW Bridge...");
    BRIDGE_SERIAL.begin(BRIDGE_BAUD, SERIAL_8N1, BRIDGE_RX_PIN, BRIDGE_TX_PIN);

#if defined(ARDUINO_XIAO_ESP32C6)
    pinMode(XIAO_C6_WIFI_ENABLE_PIN, OUTPUT);
    digitalWrite(XIAO_C6_WIFI_ENABLE_PIN, LOW);
    pinMode(XIAO_C6_WIFI_ANT_PIN, OUTPUT);
    digitalWrite(XIAO_C6_WIFI_ANT_PIN, HIGH);
    Serial.println("[BRIDGE] XIAO C6 antenna set to EXTERNAL");
#endif

    // STA mode: keep ESPNOW channel fixed and avoid AP visibility
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_wifi_start();
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    uint8_t staMac[6] = {0};
    getStaMac(staMac);
    Serial.printf("[BRIDGE] STA ready  MAC=%02X:%02X:%02X:%02X:%02X:%02X  Channel=%d\n",
                  staMac[0], staMac[1], staMac[2], staMac[3], staMac[4], staMac[5], ESPNOW_CHANNEL);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[BRIDGE] esp_now_init() failed - restarting");
        delay(1000);
        ESP.restart();
    }
    esp_now_register_recv_cb(onDataReceived);
    Serial.printf("[BRIDGE] Ready. uart_message=%d bytes, sensor_message=%d bytes\n",
                  sizeof(uart_message), sizeof(sensor_message));
    sendBridgeHelloIfNeeded();
}

void loop() {
    handleUartInput();
    sendBridgeHelloIfNeeded();
}
