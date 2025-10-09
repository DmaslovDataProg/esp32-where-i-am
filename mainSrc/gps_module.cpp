#include "gps_module.h"
#include <HardwareSerial.h>

HardwareSerial SerialGPS(1);  // Use UART1

void GPSModule::begin() {
  // TX and RX pins, this baudrate is for the specific NEO GPS board, check main for details
  SerialGPS.begin(115200, SERIAL_8N1, 12, 13);  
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
