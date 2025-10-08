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
 *  - http://<esp_ip>/      -> HTML page (auto refresh)
 *  - http://<esp_ip>/json  -> JSON with latest raw & filtered data
 *
 * Author: Dmytro Maslov, Porto, Portugal
 */

#include <WiFi.h>
#include <TinyGPSPlus.h>

// wifi
const char* ssid = "Casa Maslovs";
const char* password = "Guima2024.";

// GPS (HardwareSerial 2) 
TinyGPSPlus gps;
HardwareSerial GPSSerial(2);
const int GPS_RX_PIN = 13; // GPS TX -> ESP32 RX2
const int GPS_TX_PIN = 12; // GPS RX -> ESP32 TX2 (optional)
const unsigned long GPS_BAUD = 115200; // this specific GPS board requires this value

// simple web server 
WiFiServer server(80);

//  Earth constants constants
const double DEG2RAD = 0.017453292519943295769236907684886;
const double R_EARTH = 6378137.0; // meters

// State (meters) 
double x_state[4] = {0.0, 0.0, 0.0, 0.0}; // px, py, vx, vy
double P[4][4]; // covariance matrix 4x4

// process noise Q, similar to the UNO board project
double q_pos = 1.0;   // variance contribution to position (m^2)
double q_vel = 1.0;   // variance contribution to velocity ((m/s)^2)

// measurement noise R (2x2): measurement is position (px,py)
// If is noisy, increase Rmeas
double Rmeas = 25.0;  // variance (meters^2) - tune this (e.g., 5-100)

// reference lat/lon (first valid fix)
bool refSet = false;
double lat0 = 0.0, lon0 = 0.0;
double lat0rad = 0.0;

// timekeeping
unsigned long lastTimeMs = 0;
double lastDt = 1.0;

// last raw & filtered values (for serving)
double lastRawLat = 0.0, lastRawLon = 0.0;
double lastFiltLat = 0.0, lastFiltLon = 0.0;
double lastAlt = 0.0;
int lastSats = 0;
bool haveFix = false;
unsigned long lastUpdateMs = 0;

// ---------- Utility: convert lat/lon -> local meters relative to lat0/lon0
inline double latToMeters(double lat) {
  return R_EARTH * DEG2RAD * lat;
}
inline double lonToMeters(double lon, double latref) {
  return R_EARTH * DEG2RAD * lon * cos(latref * DEG2RAD);
}

// ---------- Matrix utility for 2x2 inverse
bool invert2x2(const double A[2][2], double invA[2][2]) {
  double det = A[0][0]*A[1][1] - A[0][1]*A[1][0];
  if (fabs(det) < 1e-9) return false;
  invA[0][0] =  A[1][1] / det;
  invA[0][1] = -A[0][1] / det;
  invA[1][0] = -A[1][0] / det;
  invA[1][1] =  A[0][0] / det;
  return true;
}

// ---------- Initialize P
void initCovariance() {
  // Start with modest uncertainty
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) P[i][j]=0.0;
  P[0][0] = 100.0; // px variance (m^2)
  P[1][1] = 100.0; // py variance
  P[2][2] = 25.0;  // vx variance ((m/s)^2)
  P[3][3] = 25.0;
}

// ---------- Kalman predict (continuous-time discrete step)
void kalmanPredict(double dt) {
  if (dt <= 0) return;
  // State transition matrix F applied to state: x' = F x
  // px' = px + vx*dt
  // py' = py + vy*dt
  // vx' = vx
  // vy' = vy
  double xpred[4];
  xpred[0] = x_state[0] + x_state[2] * dt;
  xpred[1] = x_state[1] + x_state[3] * dt;
  xpred[2] = x_state[2];
  xpred[3] = x_state[3];

  // Compute the matrix  P' = F P F^T + Q
  double F[4][4] = {
    {1.0, 0.0, dt,  0.0},
    {0.0, 1.0, 0.0, dt },
    {0.0, 0.0, 1.0, 0.0},
    {0.0, 0.0, 0.0, 1.0}
  };

  double Ptemp[4][4] = {0};
  // temp = F * P
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) {
    double s=0;
    for (int k=0;k<4;k++) s += F[i][k]*P[k][j];
    Ptemp[i][j]=s;
  }
  // Pp = temp * F^T
  double Pp[4][4] = {0};
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) {
    double s=0;
    for (int k=0;k<4;k++) s += Ptemp[i][k]*F[j][k]; // F^T indexing
    Pp[i][j]=s;
  }

  // Add process noise Q (we'll model Q diag roughly scaled with dt)
  // Q = diag(q_pos*dt, q_pos*dt, q_vel*dt, q_vel*dt)
  Pp[0][0] += q_pos * dt;
  Pp[1][1] += q_pos * dt;
  Pp[2][2] += q_vel * dt;
  Pp[3][3] += q_vel * dt;

  // Commit predictions
  for (int i=0;i<4;i++) {
    x_state[i] = xpred[i];
    for (int j=0;j<4;j++) P[i][j] = Pp[i][j];
  }
}

// ---------- Kalman update with position measurement z = [mx, my]
void kalmanUpdate(double mx, double my) {
  // H = [1 0 0 0; 0 1 0 0]
  // S = HPH^T + R => 2x2: S = [[P00 + R, P01], [P10, P11 + R]]
  double S[2][2];
  S[0][0] = P[0][0] + Rmeas;
  S[0][1] = P[0][1];
  S[1][0] = P[1][0];
  S[1][1] = P[1][1] + Rmeas;

  // invert S matrix
  double Sinv[2][2];
  if (!invert2x2(S, Sinv)) {
    // can't invert, skip update
    return;
  }

  // Compute K = P * H^T * S^-1  (4x2) = P(:,0:1) * S^-1
  double K[4][2];
  for (int i=0;i<4;i++) {
    for (int j=0;j<2;j++) {
      K[i][j] = P[i][0]*Sinv[0][j] + P[i][1]*Sinv[1][j];
    }
  }

  // Innovation y = z - H x
  double y0 = mx - x_state[0];
  double y1 = my - x_state[1];

  // State update x = x + K * y
  for (int i=0;i<4;i++) {
    x_state[i] += K[i][0]*y0 + K[i][1]*y1;
  }

  // Covariance update P = (I - K H) P
  // (I - K H) is 4x4. But KH multiplies only columns 0 and 1 of P.
  double KH[4][4] = {0};
  for (int i=0;i<4;i++) {
    // KH[i][0] = K[i][0]*1; KH[i][1] = K[i][1]*1; others zero
    KH[i][0] = K[i][0];
    KH[i][1] = K[i][1];
  }
  double newP[4][4] = {0};
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) {
    double s = 0;
    for (int k=0;k<4;k++) {
      double IMKH = (i==k ? 1.0 : 0.0) - KH[i][k];
      s += IMKH * P[k][j];
    }
    newP[i][j] = s;
  }
  // commit newP
  for (int i=0;i<4;i++) for (int j=0;j<4;j++) P[i][j] = newP[i][j];
}

// ---------- Setup & Loop
void setup() {
  Serial.begin(115200);
  delay(100);

  // Start GPS serial
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  // Wi-Fi
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected. IP: "); Serial.println(WiFi.localIP());

  server.begin();

  initCovariance();
  lastTimeMs = millis();
}

void serveClient(WiFiClient &client) {
  // Read request (simplified)
  String req = client.readStringUntil('\r');
  client.flush();

  // For root -> send HTML; for /json -> send JSON
  if (req.indexOf("GET /json") >= 0) {
    // Build JSON
    String payload = "{";
    payload += "\"time_ms\":" + String(millis()) + ",";
    payload += "\"haveFix\":" + String(haveFix ? "true":"false") + ",";
    payload += "\"raw_lat\":" + String(lastRawLat, 7) + ",";
    payload += "\"raw_lon\":" + String(lastRawLon, 7) + ",";
    payload += "\"filt_lat\":" + String(lastFiltLat, 7) + ",";
    payload += "\"filt_lon\":" + String(lastFiltLon, 7) + ",";
    payload += "\"alt_m\":" + String(lastAlt, 2) + ",";
    payload += "\"sats\":" + String(lastSats) + ",";
    // compute speed
    double speed = sqrt(x_state[2]*x_state[2] + x_state[3]*x_state[3]);
    payload += "\"speed_m_s\":" + String(speed, 3);
    payload += "}";

    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: application/json");
    client.println("Connection: close");
    client.println("Access-Control-Allow-Origin: *");
    client.print("Content-Length: ");
    client.println(payload.length());
    client.println();
    client.println(payload);
  } else {
    // Simple HTML page that auto-refreshes and fetches JSON for nicer display
    // it gets bulky as the visual part is quite a thing to view
    String html = R"rawliteral(
      <!doctype html><html>
      <head>
      <meta charset='utf-8'>
      <title>ESP32 GPS + Kalman + Chart</title>
      <meta name='viewport' content='width=device-width,initial-scale=1'>
      <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
      <style>
        body{background:#111;color:#eee;font-family:Arial;text-align:center;padding:10px}
        canvas{background:#222;border-radius:10px;margin-top:20px;}
        table{margin:auto;margin-top:10px;}
        td{padding:4px;}
      </style>
      </head>
      <body>
      <h2>ESP32 GPS + Kalman Filter Dashboard</h2>
      <table>
      <tr><td><b>Raw (lat,lon)</b></td><td id='raw'>-</td></tr>
      <tr><td><b>Filtered (lat,lon)</b></td><td id='filt'>-</td></tr>
      <tr><td><b>Satellites</b></td><td id='sats'>-</td></tr>
      <tr><td><b>Altitude (m)</b></td><td id='alt'>-</td></tr>
      <tr><td><b>Speed (m/s)</b></td><td id='speed'>-</td></tr>
      </table>
      <canvas id="chart" width="400" height="200"></canvas>
      <script>
      const ctx = document.getElementById('chart').getContext('2d');
      const data = {
        labels: [],
        datasets: [
          {label:'Raw Lat', borderColor:'orange', data:[], fill:false},
          {label:'Filtered Lat', borderColor:'lime', data:[], fill:false},
          {label:'Speed (m/s)', borderColor:'cyan', data:[], fill:false, yAxisID:'y1'}
        ]
      };
      const chart = new Chart(ctx, {
        type:'line',
        data:data,
        options:{
          animation:false,
          scales:{
            y:{type:'linear', position:'left', title:{display:true,text:'Latitude (deg)'}},
            y1:{type:'linear', position:'right', title:{display:true,text:'Speed (m/s)'}, grid:{drawOnChartArea:false}}
          },
          plugins:{legend:{labels:{color:'white'}}}
        }
      });
      async function update(){
        try {
          const r = await fetch('/json');
          const j = await r.json();
          const t = new Date().toLocaleTimeString();
          data.labels.push(t);
          data.datasets[0].data.push(j.raw_lat);
          data.datasets[1].data.push(j.filt_lat);
          data.datasets[2].data.push(j.speed_m_s);
          if(data.labels.length>30){ // keep last 30 points
            data.labels.shift();
            data.datasets.forEach(d=>d.data.shift());
          }
          chart.update();

          document.getElementById('raw').innerText = j.raw_lat.toFixed(7)+', '+j.raw_lon.toFixed(7);
          document.getElementById('filt').innerText = j.filt_lat.toFixed(7)+', '+j.filt_lon.toFixed(7);
          document.getElementById('sats').innerText = j.sats;
          document.getElementById('alt').innerText = j.alt_m.toFixed(2);
          document.getElementById('speed').innerText = j.speed_m_s.toFixed(2);
        } catch(e){ console.log(e); }
      }
      setInterval(update,1000);
      </script>
      </body>
      </html>
      )rawliteral";


    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: text/html");
    client.println("Connection: close");
    client.println();
    client.println(html);
  }
}

// ---------- loop: read GPS, run filter, serve web clients
void loop() {
  // 1) Read GPS bytes
  while (GPSSerial.available()) {
    char c = (char)GPSSerial.read();
    // feed TinyGPS++ with printable chars and dollar sign (filter some noise)
    if (isPrintable(c) || c == '\r' || c == '\n' || c == '$') {
      gps.encode(c);
    }
  }

  // 2) If we have a new location, perform filter update
  if (gps.location.isUpdated()) {
    double lat = gps.location.lat();
    double lon = gps.location.lng();
    lastRawLat = lat;
    lastRawLon = lon;
    lastAlt = gps.altitude.isValid() ? gps.altitude.meters() : 0.0;
    lastSats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    haveFix = gps.location.isValid();

    // initialize reference origin at first valid fix
    if (!refSet && haveFix) {
      lat0 = lat;
      lon0 = lon;
      lat0rad = lat0 * DEG2RAD;
      refSet = true;
      // initialize state position to first measurement
      x_state[0] = lonToMeters(lon - lon0, lat0);
      x_state[1] = latToMeters(lat - lat0);
      x_state[2] = 0.0;
      x_state[3] = 0.0;
      initCovariance();
      Serial.println("Reference set and filter initialized.");
    } else if (refSet) {
      // time delta
      unsigned long now = millis();
      double dt = (now - lastTimeMs) / 1000.0;
      if (dt <= 0) dt = lastDt;
      lastDt = dt;
      lastTimeMs = now;

      // Predict step
      kalmanPredict(dt);

      // Convert measurement to local meters
      double mx = lonToMeters(lon - lon0, lat0); // east
      double my = latToMeters(lat - lat0);       // north

      // Update step
      kalmanUpdate(mx, my);

      // Store filtered lat/lon for serving
      double filt_mx = x_state[0];
      double filt_my = x_state[1];

      // convert back to lat/lon decimals
      double filt_lat = (filt_my / (R_EARTH * DEG2RAD));
      double filt_lon = (filt_mx / (R_EARTH * DEG2RAD * cos(lat0rad)));

      // add reference
      lastFiltLat = filt_lat + lat0;
      lastFiltLon = filt_lon + lon0;

      lastUpdateMs = millis();
    }
  } else {
    // no new fix: we still might want to predict forward using dt
    if (refSet) {
      unsigned long now = millis();
      if (lastTimeMs == 0) lastTimeMs = now;
      double dt = (now - lastTimeMs) / 1000.0;
      if (dt >= 0.2) { // predict occasionally when idle
        lastTimeMs = now;
        kalmanPredict(dt);
        lastDt = dt;
        // update filtered lat/lon for page (even without new measurement)
        double filt_mx = x_state[0];
        double filt_my = x_state[1];
        double filt_lat = (filt_my / (R_EARTH * DEG2RAD));
        double filt_lon = (filt_mx / (R_EARTH * DEG2RAD * cos(lat0rad)));
        lastFiltLat = filt_lat + lat0;
        lastFiltLon = filt_lon + lon0;
      }
    }
  }

  // 3) Serve client if any (non-blocking)
  WiFiClient client = server.available();
  if (client) {
    unsigned long start = millis();
    // wait for data available or timeout
    while (!client.available() && (millis() - start) < 1000) {
      delay(1);
    }
    if (client.available()) {
      serveClient(client);
    }
    client.stop();
  }

  // small time to wait not to push the clock
  delay(5);
}
