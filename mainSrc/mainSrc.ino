/*
 * ESP32-CAM: GPS + 2D Kalman Smoothing 
 *  Web Dashboard and JSON endpoint were added as serial output is impossible for a standalone ESP32-CAM performing is functions
 * Requirements:
 *  - TinyGPSPlus library  for ESP32 specifically
 *  - ESP32 board package installed
 *
 * Wiring:
 *  - GPS TX -> ESP32 GPIO 13 (RX2)
 *  - GPS RX -> ESP32 GPIO 12 (TX2) 
 *  - GPS VCC -> 5V (as per module) ; GPS GND -> ESP32 GND
 *
 * Access:
 *  below I insert IP that was attributed by the router and ESP32
 *  - http://192.168.1.101/      -> HTML page (auto refresh)
 *  - http://192.168.1.101/json  -> JSON with latest raw & filtered data
 *
 * Author: Dmytro Maslov, Porto, Portugal
 */
#include "gps_module.h"
#include "kalman_filter.h"
#include "web_server.h"

GPSModule gps;
KalmanFilter kfLat(0.001, 0.01);
KalmanFilter kfLon(0.001, 0.01);

void setup() {
  Serial.begin(115200);
  gps.begin();
  webServer.begin();  // Start wifi + server on ESP32
}

void loop() {
  gps.update();

  if (gps.isValid()) {
    float latFiltered = kfLat.updateEstimate(gps.latitude);
    float lonFiltered = kfLon.updateEstimate(gps.longitude);
    webServer_updateData(latFiltered, lonFiltered, gps.satellites);
  }

  webServer.handleClient();
  delay(200);  // not to push clocks..
}
