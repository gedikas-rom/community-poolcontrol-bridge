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
#include <esp_now.h>
#include "sensor_message.h"

#define ESPNOW_CHANNEL  1
#define AP_SSID         "ESPNOW-Bridge"

#define BRIDGE_SERIAL   Serial1
#define BRIDGE_BAUD     115200
#define BRIDGE_RX_PIN   16
#define BRIDGE_TX_PIN   17

// Helper function: register MAC as peer (idempotent)
static void ensurePeer(const uint8_t *mac) {
    if (!esp_now_is_peer_exist(mac)) {
        esp_now_peer_info_t peer = {};
        memcpy(peer.peer_addr, mac, 6);
        peer.channel = ESPNOW_CHANNEL;
        peer.encrypt = false;
        if (esp_now_add_peer(&peer) != ESP_OK) {
            Serial.printf("[BRIDGE] Failed to add peer: "
                          "%02X:%02X:%02X:%02X:%02X:%02X\n",
                          mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        }
    }
}

// Direction Node -> Poolcontrol
void onDataReceived(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int len) {
    const uint8_t *mac = esp_now_info->src_addr;
    
    if (len != sizeof(sensor_message)) {
        Serial.printf("[BRIDGE] Invalid ESP-NOW length: %d\n", len);
        return;
    }

    // Keep node as a peer so we can respond later
    ensurePeer(mac);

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

                // Ensure target peer and send sensor_message via ESP-NOW
                ensurePeer(umsg.mac);
                esp_err_t result = esp_now_send(umsg.mac,
                                                (uint8_t *)&umsg.msg,
                                                sizeof(sensor_message));

                Serial.printf("[BRIDGE] PC→Node  MAC=%02X:%02X:%02X:%02X:%02X:%02X"
                              "  id='%s'  result=%s\n",
                              umsg.mac[0], umsg.mac[1], umsg.mac[2],
                              umsg.mac[3], umsg.mac[4], umsg.mac[5],
                              umsg.msg.id,
                              result == ESP_OK ? "OK" : "ERROR");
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

    // AP mode: pins the Wi-Fi channel permanently to ESPNOW_CHANNEL
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, nullptr, ESPNOW_CHANNEL);
    Serial.printf("[BRIDGE] AP active  MAC=%s  Channel=%d\n",
                  WiFi.softAPmacAddress().c_str(), ESPNOW_CHANNEL);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[BRIDGE] esp_now_init() failed - restarting");
        delay(1000);
        ESP.restart();
    }
    esp_now_register_recv_cb(onDataReceived);
    Serial.printf("[BRIDGE] Ready. uart_message=%d bytes, sensor_message=%d bytes\n",
                  sizeof(uart_message), sizeof(sensor_message));
}

void loop() {
    handleUartInput();
}
