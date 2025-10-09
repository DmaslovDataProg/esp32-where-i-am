#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <WiFi.h>
#include <WebServer.h>

extern WebServer webServer;

void setupWiFi();
void webServer_begin();
void webServer_handleClient();
void webServer_updateData(float lat, float lon, int sats);

#endif
