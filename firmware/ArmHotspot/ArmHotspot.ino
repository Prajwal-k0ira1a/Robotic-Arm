/*
  ARM HOTSPOT  (ESP32 number 2, the one on the arm)
  Board: "ESP32 Dev Module". Library: PicoMQTT.

  The ESP32 opens a Wi-Fi hotspot and serves the control page itself:
    1. Join the Wi-Fi network from wifi_config.h with a phone or a laptop.
    2. Open http://192.168.4.1
  The page controls the arm over a WebSocket (ws://192.168.4.1/ws).

  phone --Wi-Fi--> this ESP32 --serial wire--> Arduino (ArmArduino.ino) --> servos

  The glove (GloveHotspot.ino) joins the same hotspot and sends its angles to the
  MQTT broker on this board. It can move the arm after you switch it on from the page.

  WIRING: ESP32 GPIO17 -> Arduino D0, GND -> GND, Arduino 5V -> ESP32 VIN.
  See docs/arm_wiring.png. Disconnect the 5V wire while USB is connected here.
  Put the base at its home position by hand before you supply power.
*/
#include <WiFi.h>
#include <esp_http_server.h>
#include <PicoMQTT.h>
#include "ArmLink.h"
#include "Glove.h"
#include "calibration_data.h"
#include "page.h"
#if !__has_include("wifi_config.h")
#error "Copy wifi_config.example.h to wifi_config.h and set your own password"
#endif
#include "wifi_config.h"

const char TOPIC_HAND[] = "glove/hand";     // The same as in GloveHotspot.ino
const char TOPIC_LIVE[] = "arm/live";

const int PIN_ARDUINO_TX = 17;
const int PIN_LED = 2;                      // On while a device is on the hotspot
const uint32_t ARDUINO_BAUD = 38400;

ArmLink arm(Serial2, JOINT_CONFIG, BASE_PLUS_MS, BASE_MINUS_MS);
Glove glove;
SemaphoreHandle_t armLock;                  // The web server runs in its own task

PicoMQTT::Server mqtt;                      // The broker for the glove, port 1883
httpd_handle_t server = nullptr;            // The page and its WebSocket, port 80

void onHand(void *data, size_t size) {
  static uint32_t count = 0, lastPrint = 0;
  HandPacket p;
  if (size != sizeof(p)) return;
  memcpy(&p, data, sizeof(p));
  if (p.pairId != PAIR_ID || p.mode > 1) return;
  if (!isfinite(p.aRoll) || !isfinite(p.aPitch) || !isfinite(p.bRoll) || !isfinite(p.bPitch)) return;
  xSemaphoreTake(armLock, portMAX_DELAY);
  glove.receive(p, millis());
  xSemaphoreGive(armLock);
  count++;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.printf("Glove packets: %u\n", (unsigned)count);
    count = 0;
  }
}

esp_err_t sendPage(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

String configJson() {
  String json = "{\"open\":" + String(GRIPPER_OPEN) + ",\"close\":" + String(GRIPPER_CLOSE) + ",\"joints\":[";
  for (int i = 0; i < JOINTS; i++) {
    const JointConfig &c = JOINT_CONFIG[i];
    if (i) json += ",";
    json += String("{\"label\":\"") + c.label + "\",\"min\":" + c.min + ",\"home\":" + c.home + ",\"max\":" + c.max + ",\"disabled\":" + (i == DISABLED_JOINT ? "true" : "false") + "}";
  }
  json += "]}";
  return json;
}

String stateJson() {
  // The page uses these to tell a restart of this board from a lost connection
  String json = "{\"up\":" + String(millis()) + ",\"reset\":" + (int)esp_reset_reason() + ",\"homing\":";
  xSemaphoreTake(armLock, portMAX_DELAY);
  json += arm.isHoming() ? "true" : "false";
  json += String(",\"glove\":") + (glove.enabled ? "true" : "false") + ",\"gloveState\":" + (int)glove.state(millis()) + ",\"mode\":" + (ONE_MPU ? glove.mode() : -1);
  json += ",\"joints\":[";
  for (int i = 0; i < JOINTS; i++) {
    if (i) json += ",";
    json += String("{\"on\":") + (arm.isOn(i) ? "true" : "false") + ",\"angle\":" + arm.angle(i) + "}";
  }
  xSemaphoreGive(armLock);
  json += "]}";
  return json;
}

// Reads a whole number from the query, false if it is missing or not a number
bool readNumber(const char *query, const char *key, int &value) {
  char text[8];
  if (httpd_query_key_value(query, key, text, sizeof(text)) != ESP_OK) return false;
  char *end;
  value = strtol(text, &end, 10);
  return end != text && *end == 0;
}

// Message from the page: cmd=move&j=1&v=90   cmd: move, on, home, off, basehome, glove
void onCommand(const char *query) {
  char cmd[12] = "";
  httpd_query_key_value(query, "cmd", cmd, sizeof(cmd));
  int j = -1, v = 0;
  bool hasJoint = readNumber(query, "j", j) && readNumber(query, "v", v) && j >= 0 && j < JOINTS;
  bool ok = true;

  xSemaphoreTake(armLock, portMAX_DELAY);
  if (!strcmp(cmd, "move") && hasJoint) arm.move(j, v);
  else if (!strcmp(cmd, "on") && hasJoint) arm.setOn(j, v != 0);
  else if (!strcmp(cmd, "home")) {
    glove.enabled = false;
    arm.goHome(millis());
  } else if (!strcmp(cmd, "off")) {
    glove.enabled = false;
    arm.allOff();
  } else if (!strcmp(cmd, "glove") && readNumber(query, "v", v)) glove.enabled = v != 0;
  else if (!strcmp(cmd, "basehome")) arm.baseIsAtHome();
  else ok = false;
  xSemaphoreGive(armLock);

  if (!ok) Serial.println("Unknown command from the page");
}

httpd_ws_frame_t textFrame(const String &text) {
  httpd_ws_frame_t frame = {};
  frame.final = true;
  frame.type = HTTPD_WS_TYPE_TEXT;
  frame.payload = (uint8_t *)text.c_str();
  frame.len = text.length();
  return frame;
}

// Sends the state to each open page. Runs only in the web server task.
void pushState(void *) {
  int sockets[CONFIG_LWIP_MAX_SOCKETS];
  size_t count = CONFIG_LWIP_MAX_SOCKETS;
  if (httpd_get_client_list(server, &count, sockets) != ESP_OK) return;
  String json = stateJson();
  httpd_ws_frame_t frame = textFrame(json);
  for (size_t i = 0; i < count; i++) {
    if (httpd_ws_get_fd_info(server, sockets[i]) != HTTPD_WS_CLIENT_WEBSOCKET) continue;
    if (httpd_ws_send_frame_async(server, sockets[i], &frame) != ESP_OK) {
      Serial.printf("%lu Page does not answer, socket %d\n", millis(), sockets[i]);
      httpd_sess_trigger_close(server, sockets[i]);
    }
  }
}

esp_err_t onSocket(httpd_req_t *req) {
  if (req->method == HTTP_GET) {                // A page connects
    Serial.printf("%lu Page connected, socket %d\n", millis(), httpd_req_to_sockfd(req));
    return ESP_OK;
  }
  char query[64] = "";
  httpd_ws_frame_t frame = {};
  frame.payload = (uint8_t *)query;
  esp_err_t error = httpd_ws_recv_frame(req, &frame, sizeof(query) - 1);
  if (error != ESP_OK) {                        // Closes the connection
    Serial.printf("%lu Page message failed: %s\n", millis(), esp_err_to_name(error));
    return error;
  }
  if (frame.type != HTTPD_WS_TYPE_TEXT) return ESP_OK;
  if (!strcmp(query, "alive")) return ESP_OK;   // Keeps this connection in use
  if (!strcmp(query, "config")) {
    String json = configJson();
    frame = textFrame(json);
    return httpd_ws_send_frame(req, &frame);
  }
  Serial.printf("%lu Page: %s\n", millis(), query);
  onCommand(query);
  pushState(nullptr);
  return ESP_OK;
}

void addPage(const char *uri, esp_err_t (*handler)(httpd_req_t *), bool socket) {
  httpd_uri_t page = {};
  page.uri = uri;
  page.method = HTTP_GET;
  page.handler = handler;
  page.is_websocket = socket;
  httpd_register_uri_handler(server, &page);
}

// Runs in its own task, so that a slow network does not delay the servos
void mqttTask(void *) {
  uint32_t lastLive = 0;
  while (true) {
    mqtt.loop();
    // Tells the glove that the arm is there, and whether it uses the readings
    if (millis() - lastLive >= 500) {
      lastLive = millis();
      xSemaphoreTake(armLock, portMAX_DELAY);
      bool live = glove.isLive(millis());
      xSemaphoreGive(armLock);
      mqtt.publish(TOPIC_LIVE, live ? "1" : "0");
    }
    delay(2);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  if (esp_reset_reason() == ESP_RST_BROWNOUT) Serial.println("\nWARNING: restarted because the supply voltage was too low");
  Serial2.begin(ARDUINO_BAUD, SERIAL_8N1, -1, PIN_ARDUINO_TX);   // Send only
  armLock = xSemaphoreCreateMutex();

  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(WIFI_NAME, WIFI_PASSWORD);
  WiFi.setSleep(false);

  mqtt.socket_timeout_millis = 2000;
  mqtt.keep_alive_tolerance_millis = 2000;  // Forget a lost glove quickly
  mqtt.subscribe(TOPIC_HAND, onHand);
  mqtt.begin();
  xTaskCreatePinnedToCore(mqttTask, "mqtt", 8192, nullptr, 1, nullptr, 0);

  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.lru_purge_enable = true;           // Drop old connections, not new ones
  config.stack_size = 8192;
  config.close_fn = [](httpd_handle_t, int socket) {
    Serial.printf("%lu Socket %d closed\n", millis(), socket);
    close(socket);
  };
  config.send_wait_timeout = 1;             // A lost phone must not block the others
  ok = ok && httpd_start(&server, &config) == ESP_OK;
  if (ok) {
    addPage("/", sendPage, false);
    addPage("/ws", onSocket, true);
  }
  Serial.println();
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());
  Serial.println(ok ? "ARM HOTSPOT READY" : "ERROR: the hotspot did not start");
  Serial.printf("Wi-Fi: %s   Page: http://%s\n", WIFI_NAME, WiFi.softAPIP().toString().c_str());
}

void loop() {
  xSemaphoreTake(armLock, portMAX_DELAY);
  glove.update(arm, millis());
  arm.update(millis());
  xSemaphoreGive(armLock);

  static uint32_t lastState = 0;
  if (server && millis() - lastState >= 500) {
    lastState = millis();
    httpd_queue_work(server, pushState, nullptr);
  }

  static int lastDevices = -1;
  int devices = WiFi.softAPgetStationNum();
  if (devices != lastDevices) {
    lastDevices = devices;
    digitalWrite(PIN_LED, devices > 0);
    Serial.printf("Devices connected: %d\n", devices);
  }
  delay(5);
}
