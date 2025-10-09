#include "web_server.h"
// a lot of lines, but for visuals it is important
// insert below your wifi credentials
const char* ssid = "***";
const char* password = "***";
WebServer webServer(80);

float currentLat = 0.0, currentLon = 0.0;
int currentSat = 0;

String dashboardHTML() {
  return R"rawliteral(
<!DOCTYPE html>
<html>
  <head>
    <meta charset="utf-8">
    <title>ESP32 GPS Tracker</title>
    <style>body{font-family:sans-serif;text-align:center;}</style>
    <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
  </head>
  <body>
    <h2>GPS Tracker (Kalman Filtered)</h2>
    <p>Lat: <span id="lat"></span> | Lon: <span id="lon"></span> | Sats: <span id="sats"></span></p>
    <canvas id="plot" width="400" height="200"></canvas>
    <script>
      const ctx = document.getElementById('plot').getContext('2d');
      const chart = new Chart(ctx, {
        type: 'line',
        data: { labels: [], datasets: [{ label: 'Latitude', data: [] }] },
      });
      async function update() {
        const r = await fetch('/data');
        const d = await r.json();
        document.getElementById('lat').textContent = d.lat.toFixed(6);
        document.getElementById('lon').textContent = d.lon.toFixed(6);
        document.getElementById('sats').textContent = d.sats;
        chart.data.labels.push('');
        chart.data.datasets[0].data.push(d.lat);
        chart.update();
      }
      setInterval(update, 1000);
    </script>
  </body>
</html>
)rawliteral";
}

void setupWiFi() {
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi...");
  while (WiFi.status() != WL_CONNECTED) delay(500);
  Serial.println(WiFi.localIP());
}

void webServer_begin() {
  setupWiFi();
  webServer.on("/", []() { webServer.send(200, "text/html", dashboardHTML()); });
  webServer.on("/data", []() {
    String json = "{\"lat\":" + String(currentLat, 6) +
                  ",\"lon\":" + String(currentLon, 6) +
                  ",\"sats\":" + String(currentSat) + "}";
    webServer.send(200, "application/json", json);
  });
  webServer.begin();
}

void webServer_handleClient() {
  webServer.handleClient();
}

void webServer_updateData(float lat, float lon, int sats) {
  currentLat = lat;
  currentLon = lon;
  currentSat = sats;
}
