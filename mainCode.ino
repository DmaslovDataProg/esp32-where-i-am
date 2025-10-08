#include <WiFi.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

// === WiFi credentials ===
const char* ssid = "Casa Maslovs";
const char* password = "Guima2024.";

// === GPS setup ===
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);
#define RXD2 13
#define TXD2 12

WiFiServer server(80);

// Store last valid readings
double latitude = 0.0;
double longitude = 0.0;
double altitude = 0.0;
int satellites = 0;
String timeStr = "00:00:00";

void setup() {
  Serial.begin(115200);
  gpsSerial.begin(115200, SERIAL_8N1, RXD2, TXD2);

  Serial.println();
  Serial.println("Connecting to Wi-Fi...");
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected to Wi-Fi!");
  Serial.print("ESP32 IP address: ");
  Serial.println(WiFi.localIP());

  server.begin();
}

void loop() {
  // Read GPS data
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
    if (gps.location.isUpdated()) {
      latitude = gps.location.lat();
      longitude = gps.location.lng();
      altitude = gps.altitude.meters();
      satellites = gps.satellites.value();
      timeStr = String(gps.time.hour()) + ":" +
                String(gps.time.minute()) + ":" +
                String(gps.time.second());
    }
  }

  // Serve web page
  WiFiClient client = server.available();
  if (client) {
    String request = client.readStringUntil('\r');
    client.flush();

    String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
                  "<meta http-equiv='refresh' content='2'/>"
                  "<title>ESP32 GPS Dashboard</title>"
                  "<style>body{font-family:Arial;text-align:center;background:#222;color:#eee;}h1{color:#4CAF50;}</style>"
                  "</head><body><h1>ESP32-CAM GPS Dashboard</h1>"
                  "<p><b>Latitude:</b> " + String(latitude, 6) + "</p>"
                  "<p><b>Longitude:</b> " + String(longitude, 6) + "</p>"
                  "<p><b>Altitude:</b> " + String(altitude, 2) + " m</p>"
                  "<p><b>Satellites:</b> " + String(satellites) + "</p>"
                  "<p><b>Time (UTC):</b> " + timeStr + "</p>"
                  "<p><small>Page auto-refreshes every 2s</small></p>"
                  "</body></html>";

    client.println("HTTP/1.1 200 OK");
    client.println("Content-type:text/html");
    client.println("Connection: close");
    client.println();
    client.println(html);
    client.stop();
  }
}
