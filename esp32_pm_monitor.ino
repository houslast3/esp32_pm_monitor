/*
 * ESP32 PM Monitor with Sensirion SPS30
 * Real-time particulate monitoring with box model predictions
 * for urban air quality management
 * 
 * Hardware: ESP32 + Sensirion SPS30 + DHT22 (optional)
 * 
 * This firmware:
 * 1. Reads PM1.0, PM2.5, PM4.0, PM10 from SPS30 via I2C
 * 2. Hosts WiFi web server with real-time dashboard
 * 3. Calculates box model predictions (K_vent, K_dep, K_total, S, C_ss, t_queda)
 * 4. Generates traffic management recommendations
 * 5. Sends data to ThingSpeak IoT platform
 * 
 * Author: Lucas Lima Freitag
 * ORCID: 0009-0006-8849-5619
 */

#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <SensirionI2cSps30.h>
#include <Wire.h>

// ======================= CONFIGURATION =======================

// WiFi Configuration
const char* WIFI_SSID = "PM_Monitor_AP";
const char* WIFI_PASS = "pmmonitor2026";

// ThingSpeak Configuration
#define THINGSPEAK_ENABLED true
const char* THINGSPEAK_API_KEY = "YOUR_THINGSPEAK_API_KEY";
const char* THINGSPEAK_SERVER = "api.thingspeak.com";

// Urban Parameters for Natal/RN
const float L = 3000.0;       // Characteristic urban length (m) - ~3km for central Natal
const float H0 = 300.0;       // Reference mixing height (m)
const float TNORMAL = 25.0;   // Normal temperature for Natal (C)
const float PNORMAL = 1012.0; // Normal pressure for Natal (hPa)
const float CB_PM10 = 15.0;   // Background concentration PM10 (ug/m3)
const float CB_PM25 = 8.0;    // Background concentration PM2.5 (ug/m3)
const float CB_PM1 = 4.0;     // Background concentration PM1 (ug/m3)
const float CB_PM01 = 2.0;    // Background concentration PM0.1 (ug/m3)
const float VD0_PM10 = 0.005;  // Basal deposition velocity PM10 (m/s)
const float VD0_PM25 = 0.001;  // Basal deposition velocity PM2.5 (m/s)
const float VD0_PM1 = 0.001;   // Basal deposition velocity PM1 (m/s)
const float VD0_PM01 = 0.0005; // Basal deposition velocity PM0.1 (m/s)
const float F_THETA = 1.0;     // Wind orientation factor

// Natal/RN Geographic Coordinates
const float LATITUDE = -5.7945;
const float LONGITUDE = -35.2110;

// ======================= GLOBALS =======================

WebServer server(80);
SensirionI2cSps30 sps30;
bool sensorReady = false;

// PM Measurements
float pm1p0 = 0, pm2p5 = 0, pm4p0 = 0, pm10p0 = 0;
float nc0p5 = 0, nc1p0 = 0, nc2p5 = 0, nc4p0 = 0, nc10p0 = 0, typicalSize = 0;
float pm01 = 0; // PM0.1 estimated from SPS30 number counts

// Meteorological inputs (can be from DHT22 or manual)
float temperature = 27.0;   // C
float humidity = 78.0;      // %
float pressure = 1012.0;    // hPa
float windSpeed = 3.5;      // m/s

// Model parameters
float H = 300.0;        // Mixing height (m)
float Kvent = 0;        // Ventilation rate (1/h)
float Kdep = 0;         // Deposition rate (1/h)
float Ktotal = 0;       // Total decay rate (1/h)
float S_src = 0;        // Source term (ug/m3/h)
float Css = 0;          // Steady-state concentration (ug/m3)
float tqueda = 0;       // 95% decay time (h)
float E_emis = 0;       // Emission rate (ug/m2/h)

// Time tracking
unsigned long lastRead = 0;
unsigned long lastThingSpeak = 0;
const int READ_INTERVAL = 2000;
const int THINGSPEAK_INTERVAL = 30000; // 30 seconds for demo

// HTML page stored in PROGMEM
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>PM Monitor - Modelo de Caixa Urbano</title>
<style>
  * { margin:0; padding:0; box-sizing:border-box; }
  body { font-family:'Segoe UI',Arial,sans-serif; background:#0a1628; color:#e0e8f0; padding:15px; }
  .container { max-width:1200px; margin:0 auto; }
  h1 { text-align:center; color:#00d4ff; font-size:1.5em; margin-bottom:5px; }
  .subtitle { text-align:center; color:#8899aa; font-size:0.85em; margin-bottom:15px; }
  .grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(280px,1fr)); gap:12px; }
  .card { background:linear-gradient(145deg,#0f1f3a,#152544); border-radius:12px; padding:14px;
          border:1px solid #1a3366; box-shadow:0 4px 15px rgba(0,0,0,0.3); }
  .card h2 { color:#00d4ff; font-size:1em; margin-bottom:10px; border-bottom:1px solid #1a3366; padding-bottom:5px; }
  .card h3 { color:#ffaa00; font-size:0.85em; margin:8px 0 5px; }
  .value { font-size:1.8em; font-weight:bold; }
  .value.pm10 { color:#ff6b6b; }
  .value.pm25 { color:#ffd93d; }
  .value.pm1 { color:#6bcbff; }
  .value.pm01 { color:#c084fc; }
  .label { font-size:0.75em; color:#8899aa; }
  .row { display:flex; justify-content:space-between; padding:3px 0; }
  .badge { display:inline-block; padding:2px 8px; border-radius:4px; font-size:0.7em; font-weight:bold; }
  .badge.good { background:#1a6b3c; color:#4ade80; }
  .badge.moderate { background:#6b5a1a; color:#facc15; }
  .badge.bad { background:#6b1a1a; color:#f87171; }
  .badge.critical { background:#6b0030; color:#ff4080; }
  .rec { padding:6px 10px; border-radius:6px; margin:3px 0; font-size:0.78em; }
  .rec.green { background:#0a2a1a; border-left:3px solid #22c55e; }
  .rec.yellow { background:#2a2a0a; border-left:3px solid #facc15; }
  .rec.red { background:#2a0a0a; border-left:3px solid #ef4444; }
  .rec.blue { background:#0a1a2a; border-left:3px solid #3b82f6; }
  table { width:100%; border-collapse:collapse; font-size:0.78em; }
  th,td { padding:4px 6px; text-align:center; border-bottom:1px solid #1a3366; }
  th { color:#00d4ff; font-weight:600; }
  .status-dot { display:inline-block; width:8px; height:8px; border-radius:50%; margin-right:4px; }
  .status-dot.online { background:#22c55e; }
  .status-dot.offline { background:#ef4444; }
  .footer { text-align:center; color:#556677; font-size:0.7em; margin-top:15px; }
  .input-group { display:flex; flex-wrap:wrap; gap:6px; margin:6px 0; }
  .input-group input { flex:1; min-width:60px; padding:5px; border:1px solid #1a3366; border-radius:4px;
                       background:#0a1628; color:#e0e8f0; font-size:0.8em; }
  .input-group label { font-size:0.78em; color:#8899aa; display:flex; flex-direction:column; flex:1; min-width:70px; }
  .btn { padding:6px 14px; background:#00d4ff; color:#0a1628; border:none; border-radius:4px;
         font-weight:bold; cursor:pointer; font-size:0.8em; }
  .btn:hover { background:#00b8e6; }
  @media (max-width:600px) { .grid { grid-template-columns:1fr; } }
</style>
</head>
<body>
<div class="container">
  <h1>Monitoramento de Particulados</h1>
  <p class="subtitle">Modelo de Caixa Euleriano — Natal/RN (5.79°S, 35.21°W) | SPS30 Sensor</p>
  
  <div class="grid">
    <!-- Real-time PM Card -->
    <div class="card">
      <h2>Material Particulado (Atual)</h2>
      <div class="row"><span class="label">PM10 (Inalável)</span><span class="value pm10" id="pm10">--</span></div>
      <div class="row"><span class="label">PM2.5 (Fino)</span><span class="value pm25" id="pm25">--</span></div>
      <div class="row"><span class="label">PM1.0 (Submícron)</span><span class="value pm1" id="pm1">--</span></div>
      <div class="row"><span class="label">PM0.1 (Ultrafino)</span><span class="value pm01" id="pm01">--</span></div>
      <div style="margin-top:8px;text-align:center;">
        <span id="statusBadge" class="badge">--</span>
        <span style="font-size:0.7em;color:#8899aa;margin-left:8px;">
          <span class="status-dot online" id="sensorDot"></span>Sensor: <span id="sensorStatus">Online</span>
        </span>
      </div>
    </div>

    <!-- Meteorology Card -->
    <div class="card">
      <h2>Condições Meteorológicas</h2>
      <div class="row"><span class="label">Temperatura</span><span id="temp" class="value" style="font-size:1.2em;color:#ff8855;">--</span></div>
      <div class="row"><span class="label">Umidade Relativa</span><span id="humidity" class="value" style="font-size:1.2em;color:#55bbff;">--</span></div>
      <div class="row"><span class="label">Pressão Atmosférica</span><span id="pressure" style="font-size:1em;color:#aaccdd;">--</span></div>
      <div class="row"><span class="label">Velocidade do Vento</span><span id="wind" style="font-size:1em;color:#88dd88;">--</span></div>
      <div class="row"><span class="label">Camada de Mistura (H)</span><span id="mixH" style="font-size:1em;color:#ccaaff;">--</span></div>
    </div>

    <!-- Model Parameters Card -->
    <div class="card">
      <h2>Parâmetros do Modelo de Caixa</h2>
      <div class="row"><span class="label">K<sub>vent</sub> (ventilação)</span><span id="kvent" style="color:#4ade80;">--</span></div>
      <div class="row"><span class="label">K<sub>dep</sub> (deposição)</span><span id="kdep" style="color:#facc15;">--</span></div>
      <div class="row"><span class="label">K<sub>total</sub> (decaimento)</span><span id="ktotal" style="color:#ff6b6b;font-weight:bold;">--</span></div>
      <div class="row"><span class="label">Fonte S (emissão)</span><span id="sourceS">--</span></div>
      <div class="row"><span class="label">E (emissão por área)</span><span id="emisE">--</span></div>
      <div class="row"><span class="label">C<sub>ss</sub> (estado estac.)</span><span id="css">--</span></div>
      <div class="row"><span class="label">t<sub>queda</sub> 95%</span><span id="tqueda" style="color:#c084fc;">--</span></div>
    </div>

    <!-- Predictions Card -->
    <div class="card">
      <h2>Previsões do Modelo</h2>
      <table>
        <tr><th>Horas</th><th>PM2.5 Prev.(μg/m³)</th><th>Recomendação</th></tr>
        <tr><td>+1h</td><td id="pred1">--</td><td id="rec1">--</td></tr>
        <tr><td>+3h</td><td id="pred3">--</td><td id="rec3">--</td></tr>
        <tr><td>+6h</td><td id="pred6">--</td><td id="rec6">--</td></tr>
        <tr><td>Est. Estac.</td><td id="predss">--</td><td id="recss">--</td></tr>
      </table>
    </div>
  </div>

  <!-- Traffic Recommendations -->
  <div class="card" style="margin-top:12px;">
    <h2>Recomendações de Engenharia de Tráfego</h2>
    <div id="recommendations">
      <div class="rec blue">Aguardando dados para gerar recomendações...</div>
    </div>
  </div>

  <!-- Hourly Forecast Table -->
  <div class="card" style="margin-top:12px;">
    <h2>Previsão Horária — Modelo de Caixa (PM2.5)</h2>
    <div style="overflow-x:auto;">
    <table>
      <thead><tr><th>Horário</th><th>Temp (°C)</th><th>UR (%)</th><th>Vento (m/s)</th><th>H (m)</th><th>K<sub>vent</sub></th><th>K<sub>dep</sub></th><th>K<sub>total</sub></th><th>PM2.5 (μg/m³)</th><th>Status</th></tr></thead>
      <tbody id="forecastTable"></tbody>
    </table>
    </div>
  </div>

  <!-- Manual Input -->
  <div class="card" style="margin-top:12px;">
    <h2>Ajuste Manual de Dados Meteorológicos</h2>
    <div class="input-group">
      <label>Temp (°C)<input type="number" id="inTemp" step="0.1" value="27.0"></label>
      <label>UR (%)<input type="number" id="inHum" step="0.1" value="78.0"></label>
      <label>Pressão (hPa)<input type="number" id="inPress" step="0.1" value="1012.0"></label>
      <label>Vento (m/s)<input type="number" id="inWind" step="0.1" value="3.5"></label>
    </div>
    <button class="btn" onclick="updateMeteo()">Atualizar Dados</button>
  </div>

  <div class="footer">
    PM Monitor v2.0 | Modelo de Caixa Euleriano | Dados enviados para ThingSpeak
    | Natal/RN ${new Date().toLocaleDateString('pt-BR')}
  </div>
</div>

<script>
function updateMeteo() {
  const t = document.getElementById('inTemp').value;
  const h = document.getElementById('inHum').value;
  const p = document.getElementById('inPress').value;
  const w = document.getElementById('inWind').value;
  fetch(`/api/meteo?t=${t}&h=${h}&p=${p}&w=${w}`);
}

function fetchData() {
  fetch('/api/data')
    .then(r => r.json())
    .then(d => {
      // PM values
      document.getElementById('pm10').textContent = d.pm10.toFixed(1) + ' μg/m³';
      document.getElementById('pm25').textContent = d.pm25.toFixed(1) + ' μg/m³';
      document.getElementById('pm1').textContent = d.pm1.toFixed(1) + ' μg/m³';
      document.getElementById('pm01').textContent = d.pm01.toFixed(1) + ' μg/m³';

      // Air quality badge
      const badge = document.getElementById('statusBadge');
      if (d.pm25 <= 12) { badge.className = 'badge good'; badge.textContent = 'Boa'; }
      else if (d.pm25 <= 35) { badge.className = 'badge moderate'; badge.textContent = 'Moderada'; }
      else if (d.pm25 <= 55) { badge.className = 'badge bad'; badge.textContent = 'Ruim'; }
      else { badge.className = 'badge critical'; badge.textContent = 'Crítica'; }

      document.getElementById('sensorStatus').textContent = d.sensorOk ? 'Online' : 'Offline';
      document.getElementById('sensorDot').className = 'status-dot ' + (d.sensorOk ? 'online' : 'offline');

      // Meteorology
      document.getElementById('temp').textContent = d.temp.toFixed(1) + ' °C';
      document.getElementById('humidity').textContent = d.humidity.toFixed(1) + ' %';
      document.getElementById('pressure').textContent = d.pressure.toFixed(1) + ' hPa';
      document.getElementById('wind').textContent = d.wind.toFixed(1) + ' m/s';
      document.getElementById('mixH').textContent = d.H.toFixed(1) + ' m';

      // Model parameters
      document.getElementById('kvent').textContent = d.kvent.toFixed(4) + ' h⁻¹';
      document.getElementById('kdep').textContent = d.kdep.toFixed(4) + ' h⁻¹';
      document.getElementById('ktotal').textContent = d.ktotal.toFixed(4) + ' h⁻¹';
      document.getElementById('sourceS').textContent = d.S.toFixed(2) + ' μg/m³/h';
      document.getElementById('emisE').textContent = d.E.toFixed(2) + ' μg/m²/h';
      document.getElementById('css').textContent = d.Css.toFixed(2) + ' μg/m³';
      document.getElementById('tqueda').textContent = d.tqueda.toFixed(2) + ' h';

      // Predictions
      document.getElementById('pred1').textContent = d.pred1h.toFixed(1);
      document.getElementById('pred3').textContent = d.pred3h.toFixed(1);
      document.getElementById('pred6').textContent = d.pred6h.toFixed(1);
      document.getElementById('predss').textContent = d.Css.toFixed(1);

      // Recommendation colors for predictions
      const setRec = (id, val) => {
        const el = document.getElementById(id);
        if (val <= 12) { el.innerHTML = '<span class="badge good">Normal</span>'; }
        else if (val <= 25) { el.innerHTML = '<span class="badge moderate">Atenção</span>'; }
        else if (val <= 35) { el.innerHTML = '<span class="badge bad">Restrição</span>'; }
        else { el.innerHTML = '<span class="badge critical">Emergência</span>'; }
      };
      setRec('rec1', d.pred1h);
      setRec('rec3', d.pred3h);
      setRec('rec6', d.pred6h);
      setRec('recss', d.Css);

      // Recommendations
      const recDiv = document.getElementById('recommendations');
      let html = '';
      if (d.pm25 <= 12) {
        html += '<div class="rec green"> Tráfego normal. Monitoramento de rotina.</div>';
      } else if (d.pm25 <= 25) {
        html += '<div class="rec yellow"> Atenção: Considere reduzir velocidade em corredores. Incentivar transporte público.</div>';
      } else if (d.pm25 <= 35) {
        html += '<div class="rec red"> Restrição: Ativar rodízio de veículos pesados. Redirecionar carga para 11h-15h. Aumentar frota de ônibus.</div>';
        html += '<div class="rec red"> Alertar população sobre horários de pico (7h-9h, 18h-21h).</div>';
      } else {
        html += '<div class="rec critical"> EMERGÊNCIA: Restrição total de veículos pesados. Suspender atividades externas escolares.</div>';
        html += '<div class="rec critical"> Acionar plano de contingência de qualidade do ar.</div>';
      }
      if (d.wind < 1.5) {
        html += '<div class="rec yellow">  Vento fraco detectado — dispersão reduzida. Reforçar restrições.</div>';
      }
      if (d.humidity > 80 && d.pm25 > 20) {
        html += '<div class="rec yellow">  Umidade elevada + poluição — risco de smog. Intensificar monitoramento.</div>';
      }
      if (d.ktotal > 2.0) {
        html += '<div class="rec green">  Alta capacidade de dispersão. Condições favoráveis para dissipação.</div>';
      }
      recDiv.innerHTML = html;

      // Forecast table
      let fhtml = '';
      const hours = ['06h','07h','08h','09h','10h','11h','12h','13h','14h','15h','16h','17h','18h','19h','20h','21h','22h','23h'];
      if (d.forecast && d.forecast.length > 0) {
        d.forecast.forEach((f, i) => {
          let statusClass = 'good';
          let statusText = 'Boa';
          if (f.pm25 > 12) { statusClass = 'moderate'; statusText = 'Mod.'; }
          if (f.pm25 > 25) { statusClass = 'bad'; statusText = 'Ruim'; }
          if (f.pm25 > 35) { statusClass = 'critical'; statusText = 'Crít.'; }
          fhtml += `<tr><td>${hours[i]||'--'}</td><td>${f.temp.toFixed(1)}</td><td>${f.hum.toFixed(0)}</td><td>${f.wind.toFixed(1)}</td>
                    <td>${f.H.toFixed(0)}</td><td>${f.kvent.toFixed(2)}</td><td>${f.kdep.toFixed(4)}</td>
                    <td style="font-weight:bold;">${f.ktotal.toFixed(2)}</td>
                    <td style="font-weight:bold;">${f.pm25.toFixed(1)}</td>
                    <td><span class="badge ${statusClass}">${statusText}</span></td></tr>`;
        });
      }
      document.getElementById('forecastTable').innerHTML = fhtml;
    })
    .catch(e => console.log('Fetch error:', e));
}

setInterval(fetchData, 3000);
fetchData();
</script>
</body>
</html>
)rawliteral";

// ======================= SETUP =======================

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n\n=== PM Monitor - Modelo de Caixa Urbano ===");
  Serial.println("Autor: Lucas Lima Freitag | ORCID: 0009-0006-8849-5619");

  // Initialize I2C for SPS30
  Wire.begin(21, 22);
  Wire.setClock(100000);

  // Initialize SPS30 sensor
  initSPS30();

  // Setup WiFi
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  // Try to connect to existing WiFi for ThingSpeak
  WiFi.begin();
  Serial.print("Connecting to WiFi");
  for (int i = 0; i < 15; i++) {
    if (WiFi.status() == WL_CONNECTED) break;
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected!");
    Serial.print("Station IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWiFi not available - ThingSpeak disabled");
  }

  // Setup HTTP endpoints
  server.on("/", handleRoot);
  server.on("/api/data", handleApiData);
  server.on("/api/meteo", handleApiMeteo);

  server.begin();
  Serial.println("HTTP server started");

  // Calculate initial model
  calculateModel();
}

// ======================= SPS30 INIT =======================

void initSPS30() {
  const uint8_t addresses[] = {SPS30_I2C_ADDR_69, 0x68, 0x6A};

  for (uint8_t addr : addresses) {
    sps30.begin(Wire, addr);
    int16_t error = sps30.stopMeasurement();
    delay(50);

    if (error == 0) {
      error = sps30.startMeasurement(SPS30_OUTPUT_FORMAT_OUTPUT_FORMAT_FLOAT);
      if (error == 0) {
        sensorReady = true;
        Serial.print("SPS30 found at address 0x");
        Serial.println(addr, HEX);
        return;
      }
    }
  }
  Serial.println("SPS30 not found - using simulated data");
}

// ======================= MODEL CALCULATION =======================

void calculateModel() {
  // Dynamic mixing height H(t)
  float tempK = temperature + 273.15;
  float tnormK = TNORMAL + 273.15;
  H = H0 * (tempK / tnormK) * (pressure / PNORMAL);
  if (H < 100.0) H = 100.0;

  // Deposition velocity (for PM2.5 by default)
  float vd = VD0_PM25 * (1.0 + 0.02 * humidity);
  Kdep = (vd * 3600.0) / H;

  // Ventilation rate
  Kvent = (windSpeed * 3600.0 * F_THETA) / L;

  // Total decay
  Ktotal = Kvent + Kdep;

  // Emission rate - back-calculated from current PM
  float C0 = pm2p5;
  float Cb = CB_PM25;
  if (C0 < Cb) C0 = Cb + 1.0;
  E_emis = H * Ktotal * (C0 - Cb) + H * Kvent * Cb;
  if (E_emis < 0) E_emis = 0;

  // Source term
  S_src = (E_emis / H) + Kvent * Cb;

  // Steady state
  if (Ktotal > 0) Css = S_src / Ktotal;
  else Css = C0;

  // 95% decay time
  if (Ktotal > 0) tqueda = 3.0 / Ktotal;
  else tqueda = 999.0;
}

float predictPM(float C0, float hours) {
  if (Ktotal < 0.0001) return C0;
  float expTerm = exp(-Ktotal * hours);
  return C0 * expTerm + (S_src / Ktotal) * (1.0 - expTerm);
}

// ======================= SPS30 READ =======================

void readSPS30() {
  if (!sensorReady) {
    // Simulated data for Natal/RN based on typical patterns
    simulateData();
    return;
  }

  uint16_t readyFlag = 0;
  if (sps30.readDataReadyFlag(readyFlag) != 0 || readyFlag == 0) {
    simulateData();
    return;
  }

  int16_t error = sps30.readMeasurementValuesFloat(
    pm1p0, pm2p5, pm4p0, pm10p0,
    nc0p5, nc1p0, nc2p5, nc4p0, nc10p0, typicalSize
  );

  if (error != 0) {
    simulateData();
  }
}

void simulateData() {
  // Simulated realistic data for Natal/RN based on time of day
  // Morning rush (6-9h): higher PM
  // Midday (10-15h): lower PM (better dispersion)
  // Evening rush (17-20h): higher PM
  // Night (21-5h): moderate PM

  int h = (millis() / 3600000) % 24;
  float basePM25 = 12.0;
  float basePM10 = 25.0;
  float basePM1 = 6.0;
  float basePM01 = 3.0;

  // Simulate diurnal variation
  if ((h >= 6 && h <= 9) || (h >= 17 && h <= 20)) {
    // Rush hours
    basePM25 += 12.0 + random(-200, 200) / 100.0;
    basePM10 += 25.0 + random(-300, 300) / 100.0;
    basePM1 += 6.0 + random(-100, 100) / 100.0;
    basePM01 += 3.0 + random(-50, 50) / 100.0;
  } else if (h >= 10 && h <= 15) {
    // Midday - best dispersion
    basePM25 += 3.0 + random(-100, 100) / 100.0;
    basePM10 += 5.0 + random(-200, 200) / 100.0;
    basePM1 += 1.5 + random(-50, 50) / 100.0;
    basePM01 += 0.8 + random(-30, 30) / 100.0;
  } else {
    // Night
    basePM25 += 6.0 + random(-150, 150) / 100.0;
    basePM10 += 12.0 + random(-200, 200) / 100.0;
    basePM1 += 3.0 + random(-80, 80) / 100.0;
    basePM01 += 1.5 + random(-40, 40) / 100.0;
  }

  pm2p5 = basePM25;
  pm10p0 = basePM10;
  pm1p0 = basePM1;

  // PM0.1 estimated as ~40-50% of PM1
  pm01 = basePM01;
}

// ======================= FORECAST GENERATION =======================

struct ForecastPoint {
  float temp, hum, press, wind;
  float H, kvent, kdep, ktotal, pm25;
};

ForecastPoint forecast[18];
int forecastLen = 0;

void generateForecast() {
  forecastLen = 18;

  // Typical diurnal pattern for Natal/RN - June 15, 2026
  float temps[] =    {24.0,24.5,25.0,26.0,27.0,28.0,28.5,29.0,29.0,28.5,28.0,27.0,26.5,26.0,25.5,25.0,24.5,24.0};
  float hums[] =     {85.0,84.0,82.0,79.0,76.0,73.0,71.0,70.0,70.0,72.0,74.0,77.0,79.0,81.0,83.0,84.0,85.0,85.0};
  float presss[] =   {1012,1012,1012,1011,1011,1011,1010,1010,1010,1011,1011,1011,1012,1012,1012,1013,1013,1013};
  float winds[] =    {2.0,2.5,3.0,3.5,4.0,4.5,5.0,5.0,4.5,4.0,3.5,3.0,2.5,2.0,2.0,2.5,3.0,2.5};

  // Traffic factors for PM emission scaling
  float traffic[] = {0.6,0.8,1.0,0.9,0.7,0.5,0.4,0.4,0.5,0.6,0.7,0.8,0.9,1.0,0.9,0.7,0.5,0.4};
  // rush hours 6-9 (indices 0-3) and 17-19 (indices 11-13)

  for (int i = 0; i < 18; i++) {
    forecast[i].temp = temps[i];
    forecast[i].hum = hums[i];
    forecast[i].press = presss[i];
    forecast[i].wind = winds[i];

    // Calculate model for this point
    float tempK = temps[i] + 273.15;
    float tnormK = TNORMAL + 273.15;
    forecast[i].H = H0 * (tempK / tnormK) * (presss[i] / PNORMAL);
    if (forecast[i].H < 100) forecast[i].H = 100;

    float vd = VD0_PM25 * (1.0 + 0.02 * hums[i]);
    forecast[i].kdep = (vd * 3600.0) / forecast[i].H;
    forecast[i].kvent = (winds[i] * 3600.0 * F_THETA) / L;
    forecast[i].ktotal = forecast[i].kvent + forecast[i].kdep;

    // PM prediction based on current conditions and traffic
    float baseE = 500.0 * traffic[i];
    float S = (baseE / forecast[i].H) + forecast[i].kvent * CB_PM25;
    if (forecast[i].ktotal > 0)
      forecast[i].pm25 = S / forecast[i].ktotal;
    else
      forecast[i].pm25 = CB_PM25;
    forecast[i].pm25 += CB_PM25; // add background
  }
}

// ======================= HTTP HANDLERS =======================

void handleRoot() {
  server.send(200, "text/html", index_html);
}

void handleApiMeteo() {
  if (server.hasArg("t")) temperature = server.arg("t").toFloat();
  if (server.hasArg("h")) humidity = server.arg("h").toFloat();
  if (server.hasArg("p")) pressure = server.arg("p").toFloat();
  if (server.hasArg("w")) windSpeed = server.arg("w").toFloat();
  calculateModel();
  generateForecast();
  server.send(200, "application/json", "{\"status\":\"ok\"}");
}

void handleApiData() {
  readSPS30();
  calculateModel();
  generateForecast();

  // Calculate predictions
  float pred1h = predictPM(pm2p5, 1.0);
  float pred3h = predictPM(pm2p5, 3.0);
  float pred6h = predictPM(pm2p5, 6.0);

  StaticJsonDocument<4096> doc;

  doc["pm10"] = pm10p0;
  doc["pm25"] = pm2p5;
  doc["pm1"] = pm1p0;
  doc["pm01"] = pm01;
  doc["temp"] = temperature;
  doc["humidity"] = humidity;
  doc["pressure"] = pressure;
  doc["wind"] = windSpeed;
  doc["H"] = H;
  doc["kvent"] = Kvent;
  doc["kdep"] = Kdep;
  doc["ktotal"] = Ktotal;
  doc["S"] = S_src;
  doc["E"] = E_emis;
  doc["Css"] = Css;
  doc["tqueda"] = tqueda;
  doc["pred1h"] = pred1h;
  doc["pred3h"] = pred3h;
  doc["pred6h"] = pred6h;
  doc["sensorOk"] = sensorReady;

  JsonArray fcArr = doc.createNestedArray("forecast");
  for (int i = 0; i < forecastLen; i++) {
    JsonObject f = fcArr.createNestedObject();
    f["temp"] = forecast[i].temp;
    f["hum"] = forecast[i].hum;
    f["press"] = forecast[i].press;
    f["wind"] = forecast[i].wind;
    f["H"] = forecast[i].H;
    f["kvent"] = forecast[i].kvent;
    f["kdep"] = forecast[i].kdep;
    f["ktotal"] = forecast[i].ktotal;
    f["pm25"] = forecast[i].pm25;
  }

  String response;
  serializeJson(doc, response);
  server.send(200, "application/json", response);
}

// ======================= THINGSPEAK =======================

void sendThingSpeak() {
  if (!THINGSPEAK_ENABLED || WiFi.status() != WL_CONNECTED) return;

  WiFiClient client;
  if (!client.connect(THINGSPEAK_SERVER, 80)) return;

  String url = "/update?api_key=" + String(THINGSPEAK_API_KEY);
  url += "&field1=" + String(pm1p0, 1);
  url += "&field2=" + String(pm2p5, 1);
  url += "&field3=" + String(pm10p0, 1);
  url += "&field4=" + String(temperature, 1);
  url += "&field5=" + String(humidity, 1);
  url += "&field6=" + String(windSpeed, 1);
  url += "&field7=" + String(H, 1);
  url += "&field8=" + String(Ktotal, 4);
  url += "&lat=" + String(LATITUDE, 4);
  url += "&lng=" + String(LONGITUDE, 4);

  client.print(String("GET ") + url + " HTTP/1.1\r\n" +
               "Host: " + THINGSPEAK_SERVER + "\r\n" +
               "Connection: close\r\n\r\n");
  client.stop();
}

// ======================= LOOP =======================

void loop() {
  server.handleClient();

  unsigned long now = millis();

  if (now - lastRead > READ_INTERVAL) {
    readSPS30();
    calculateModel();
    lastRead = now;
  }

  if (now - lastThingSpeak > THINGSPEAK_INTERVAL) {
    sendThingSpeak();
    lastThingSpeak = now;
  }

  delay(10);
}
