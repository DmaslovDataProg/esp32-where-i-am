#ifndef GPS_MODULE_H
#define GPS_MODULE_H

#include <TinyGPSPlus.h>

class GPSModule {
public:
  float latitude;
  float longitude;
  int satellites;

  void begin();
  void update();
  bool isValid();

private:
  TinyGPSPlus gps;
};

#endif
