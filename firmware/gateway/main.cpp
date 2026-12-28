/**
 * @file main.cpp
 * @brief Base receiver: LoRa telemetry to MQTT with Home Assistant discovery.
 *
 * Two tasks: the Arduino loop owns the radio and answers with an ACK about 50 ms after each
 * reception; the publisher task owns MQTT. They share only the station table, under a mutex
 * held for the time of a copy, so a slow broker or a missing network never delays an ACK.
 * WiFi and MQTT reconnect by themselves (Arduino auto-reconnect and ESP-MQTT task).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <esp_timer.h>
#include <mqtt_client.h>

#include <atomic>

#include "gateway_state.h"
#include "ha_discovery.h"
#include "lora_radio.h"
#include "pins_gateway.h"
#include "protocol.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.h.example"  // build without credentials (CI)
#endif

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

namespace {

constexpr uint32_t kRadioRetryMs = 10000;
/// With no packet for this time the radio is initialised again (it may have been disturbed).
constexpr uint32_t kRadioSilenceMs = 30UL * 60UL * 1000UL;
constexpr uint32_t kWifiRetryMs = 30000;

void waitWithDelay(int64_t, int) {
    delay(1);
}

drivers::LoRaRadio g_radio({gw_pins::LORA_NSS, gw_pins::LORA_MOSI, gw_pins::LORA_MISO, gw_pins::LORA_SCK,
                            gw_pins::LORA_RST, gw_pins::LORA_DIO0},
                           waitWithDelay);

logic::StationTable g_table;
SemaphoreHandle_t g_table_mutex;
TaskHandle_t g_publisher;
esp_mqtt_client_handle_t g_mqtt;
std::atomic<bool> g_mqtt_connected{false};
std::atomic<bool> g_new_session{false};

/// Time of the last DIO0 rising edge; written by the ISR, 32 bits so the access is atomic.
volatile uint32_t g_rx_done_ms = 0;

void IRAM_ATTR onDio0() {
    g_rx_done_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

/// Runs in the ESP-MQTT task: it only sets flags.
void onMqttEvent(void *, esp_event_base_t, int32_t event_id, void *) {
    if (event_id == MQTT_EVENT_CONNECTED) {
        g_new_session = true;
        g_mqtt_connected = true;
        xTaskNotifyGive(g_publisher);
    } else if (event_id == MQTT_EVENT_DISCONNECTED) {
        g_mqtt_connected = false;
    }
}

/// Publish a retained message with QoS 1. @return true if accepted by the client.
bool publish(const char *topic, const char *payload) {
    return esp_mqtt_client_enqueue(g_mqtt, topic, payload, 0, 1, 1, true) >= 0;
}

bool publishDiscovery(const logic::Station &s) {
    static char topic[logic::kTopicSize];
    static char json[logic::kDiscoveryJsonSize];
    for (const logic::HaSensor &sensor : logic::kHaSensors) {
        if (logic::discoveryTopic(sensor, s.id, topic, sizeof(topic)) == 0 ||
            logic::discoveryPayload(sensor, s.id, s.fw, json, sizeof(json)) == 0) {
            continue;  // cannot happen: sizes are covered by the native tests
        }
        if (!publish(topic, json)) {
            return false;
        }
    }
    return true;
}

/// Publish what is pending for one slot; on failure the flags are set again for a later retry.
void publishSlot(size_t i) {
    static logic::Station copy;  // too large for the stack
    xSemaphoreTake(g_table_mutex, portMAX_DELAY);
    copy = g_table.at(i);
    g_table.at(i).state_pending = false;
    g_table.at(i).discovery_pending = false;
    xSemaphoreGive(g_table_mutex);
    if (copy.id[0] == '\0') {
        return;
    }
    const bool discovery_ok = !copy.discovery_pending || publishDiscovery(copy);
    char topic[logic::kTopicSize];
    logic::stateTopic(copy.id, topic, sizeof(topic));
    const bool state_ok = !copy.state_pending || publish(topic, copy.state);
    if (!discovery_ok || !state_ok) {
        xSemaphoreTake(g_table_mutex, portMAX_DELAY);
        logic::Station *s = g_table.find(copy.id);
        if (s != nullptr) {
            s->discovery_pending = s->discovery_pending || !discovery_ok;
            s->state_pending = s->state_pending || !state_ok;
        }
        xSemaphoreGive(g_table_mutex);
    }
}

/// Waits for new data or a new broker session, then publishes everything pending.
void publisherTask(void *) {
    while (true) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));
        if (!g_mqtt_connected) {
            continue;  // the newest state of every station waits in the table
        }
        if (g_new_session.exchange(false)) {
            publish(logic::kGatewayStatusTopic, "online");
            xSemaphoreTake(g_table_mutex, portMAX_DELAY);
            g_table.republishAll();
            xSemaphoreGive(g_table_mutex);
        }
        for (size_t i = 0; i < logic::kMaxStations; ++i) {
            publishSlot(i);
        }
    }
}

void startNetwork() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);  // returns at once

    esp_mqtt_client_config_t cfg = {};
    cfg.broker.address.hostname = MQTT_HOST;
    cfg.broker.address.port = MQTT_PORT;
    cfg.broker.address.transport = MQTT_TRANSPORT_OVER_TCP;
    if (MQTT_USER[0] != '\0') {
        cfg.credentials.username = MQTT_USER;
        cfg.credentials.authentication.password = MQTT_PASSWORD;
    }
    cfg.session.keepalive = 60;
    cfg.session.last_will.topic = logic::kGatewayStatusTopic;
    cfg.session.last_will.msg = "offline";
    cfg.session.last_will.qos = 1;
    cfg.session.last_will.retain = 1;
    cfg.network.reconnect_timeout_ms = 10000;
    cfg.outbox.limit = 32 * 1024;
    g_mqtt = esp_mqtt_client_init(&cfg);
    xTaskCreate(publisherTask, "publisher", 6144, nullptr, 1, &g_publisher);
    esp_mqtt_client_register_event(g_mqtt, MQTT_EVENT_ANY, onMqttEvent, nullptr);
    esp_mqtt_client_start(g_mqtt);  // retries by itself until WiFi and the broker are reachable
}

/// Restart the connection if auto-reconnect gave up; never waits.
void superviseWifi() {
    static uint32_t last_ok = 0;
    const uint32_t now = millis();
    if (WiFi.status() == WL_CONNECTED) {
        last_ok = now;
    } else if (now - last_ok > kWifiRetryMs) {
        last_ok = now;
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

bool startRadio() {
    const drivers::LoRaParams p = {protocol::kFrequencyMHz, protocol::kBandwidthKHz,    protocol::kSpreadingFactor,
                                   protocol::kCodingRateDenominator, protocol::kSyncWord, protocol::kPreambleSymbols,
                                   protocol::kTxPowerDbm};
    const bool ok = g_radio.begin(p) && g_radio.startReceive();
    Serial.printf("radio %s (%d)\n", ok ? "ready" : "ERROR", g_radio.lastError());
    return ok;
}

/// Send the ACK about kAckDelayMs after the end of the reception.
void sendAck(const protocol::Telemetry &t, uint32_t rx_ms) {
    char ack[80];
    const size_t n = protocol::encodeAck(t.id, t.seq, ack, sizeof(ack));
    const uint32_t elapsed = millis() - rx_ms;
    if (elapsed < protocol::kAckDelayMs) {
        delay(protocol::kAckDelayMs - elapsed);
    }
    if (n == 0 || !g_radio.transmit(reinterpret_cast<const uint8_t *>(ack), n, 300)) {
        Serial.printf("ack error %d\n", g_radio.lastError());
    }
}

/**
 * @brief Read, validate, acknowledge, then hand the frame over to the publisher.
 * @return false if reception could not be restarted or DIO0 is stuck: the radio must be reset.
 */
bool handlePacket() {
    uint8_t buf[256];
    const uint32_t rx_ms = g_rx_done_ms;
    const int n = g_radio.readPacket(buf, sizeof(buf));
    const float rssi = g_radio.rssi();
    const float snr = g_radio.snr();

    protocol::Telemetry t;
    const protocol::DecodeError err =
        n > 0 ? protocol::decodeTelemetry(reinterpret_cast<const char *>(buf), static_cast<size_t>(n), t)
              : protocol::DecodeError::BadLength;
    if (err == protocol::DecodeError::Ok) {
        sendAck(t, rx_ms);  // duplicates too: the station did not get the previous ACK
    }
    const bool receiving = g_radio.startReceive();
    if (err != protocol::DecodeError::Ok) {
        Serial.printf("rejected packet: %s, %d, rssi %.0f\n", protocol::errorName(err), n, static_cast<double>(rssi));
        return receiving;
    }

    xSemaphoreTake(g_table_mutex, portMAX_DELAY);
    const logic::Accept a = g_table.accept(t, rssi, snr, millis());
    xSemaphoreGive(g_table_mutex);
    Serial.printf("%s seq %lu rssi %.0f snr %.1f%s\n", t.id, static_cast<unsigned long>(t.seq),
                  static_cast<double>(rssi), static_cast<double>(snr),
                  a == logic::Accept::Duplicate ? " (duplicate)" : "");
    if (a == logic::Accept::New) {
        xTaskNotifyGive(g_publisher);
    }
    return receiving;
}

}  // namespace

/// Start the network first: a missing radio must not prevent diagnostics.
void setup() {
    Serial.begin(115200);
    Serial.printf("\ngateway fw %s, mqtt %s:%d\n", FW_VERSION, MQTT_HOST, MQTT_PORT);
    g_table_mutex = xSemaphoreCreateMutex();
    g_radio.initPins();
    startNetwork();
    enableLoopWDT();
}

/// Radio loop; every call returns within the time of one ACK.
void loop() {
    static bool radio_ok = false;
    static bool tried = false;
    static uint32_t last_event_ms = 0;
    const uint32_t now = millis();

    if (!radio_ok && (!tried || now - last_event_ms > kRadioRetryMs)) {
        tried = true;
        radio_ok = startRadio();
        last_event_ms = now;
        if (radio_ok) {
            detachInterrupt(gw_pins::LORA_DIO0);
            attachInterrupt(gw_pins::LORA_DIO0, onDio0, RISING);
        }
    } else if (radio_ok && digitalRead(gw_pins::LORA_DIO0) == HIGH) {
        radio_ok = handlePacket();
        last_event_ms = now;
        if (!radio_ok) {
            Serial.printf("radio lost (%d), restarting\n", g_radio.lastError());
            tried = false;  // at once; if it fails, every kRadioRetryMs
        }
    } else if (radio_ok && now - last_event_ms > kRadioSilenceMs) {
        radio_ok = false;
        tried = false;
    }
    superviseWifi();
    delay(1);
}
