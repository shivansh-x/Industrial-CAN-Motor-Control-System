#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "driver/twai.h"

#define CAN_TX_PIN GPIO_NUM_21
#define CAN_RX_PIN GPIO_NUM_22

const char* ssid = "YOUR_HOTSPOT_NAME";
const char* password = "YOUR_HOTSPOT_PASSWORD";

WebServer server(80);

int16_t live_rpm = 0;
int16_t live_deg = 0;
uint16_t live_pwm = 0;
uint16_t live_cnt = 0;

void sendCAN(uint8_t cmd, uint8_t d1 = 0, uint16_t val = 0) {
  twai_message_t msg = {};
  msg.identifier = 0x200;
  msg.data_length_code = 4;
  msg.data[0] = cmd;
  msg.data[1] = d1;
  msg.data[2] = (val >> 8) & 0xFF;
  msg.data[3] = val & 0xFF;
  twai_transmit(&msg, pdMS_TO_TICKS(50));
}

void setup() {
  Serial.begin(115200);
  delay(500);

  
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_driver_install(&g, &t, &f);
  twai_start();

  
  WiFi.begin(ssid, password);
  Serial.print("Connecting");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.print("\nESP32 IP: ");
  Serial.println(WiFi.localIP());

  
  server.enableCORS(true);

  server.on("/data", []() {
    String json = "{\"rpm\":" + String(live_rpm) + ",\"deg\":" + String(live_deg) + 
                  ",\"pwm\":" + String(live_pwm) + ",\"cnt\":" + String(live_cnt) + "}";
    server.send(200, "application/json", json);
  });

  server.on("/cmd", []() {
    if (server.hasArg("c")) sendCAN(server.arg("c")[0]);
    server.send(200, "text/plain", "OK");
  });

  server.on("/spd", []() {
    if (server.hasArg("v")) sendCAN('V', 0, server.arg("v").toInt());
    server.send(200, "text/plain", "OK");
  });

  server.on("/deg", []() {
    if (server.hasArg("v")) sendCAN('P', server.arg("d").toInt(), server.arg("v").toInt());
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

void loop() {
  server.handleClient();
  twai_message_t rx = {};

 
  while (twai_receive(&rx, 0) == ESP_OK) {
    if (rx.identifier == 0x123) {
      if (rx.data_length_code >= 2) live_rpm = (rx.data[0] << 8) | rx.data[1];
      if (rx.data_length_code >= 4) live_deg = (rx.data[2] << 8) | rx.data[3];
      if (rx.data_length_code >= 6) live_pwm = (rx.data[4] << 8) | rx.data[5];
      if (rx.data_length_code >= 8) live_cnt = (rx.data[6] << 8) | rx.data[7];

      Serial.printf("RX 0x123 -> RPM:%d | DEG:%d | PWM:%u | CNT:%u\n", 
                    live_rpm, live_deg, live_pwm, live_cnt);
    }
  }
}