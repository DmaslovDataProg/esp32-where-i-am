#include "gps_module.h"
#include <HardwareSerial.h>

HardwareSerial SerialGPS(1);  // Use UART1

void GPSModule::begin() {
  SerialGPS.begin(9600, SERIAL_8N1, 12, 13);  // RX=12, TX=13 (example)
}

void GPSModule::update() {
  while (SerialGPS.available() > 0) {
    gps.encode(SerialGPS.read());
  }
  if (gps.location.isUpdated()) {
    latitude = gps.location.lat();
    longitude = gps.location.lng();
    satellites = gps.satellites.value();
  }
}

bool GPSModule::isValid() {
  return gps.location.isValid();
}
