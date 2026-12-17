// main.cpp - Pont de telemetrie Taranis -> ESP32 -> PC
//
// Lit la telemetrie S.Port renvoyee par le port serie de la Taranis X9D+
// (mode "S-Port Mirror", 57600 8N1), la decode et la renvoie :
//   - en Bluetooth serie (SPP) : NMEA 0183 ($GPGGA + $GPRMC), vu comme un port COM sous Windows
//   - en WiFi UDP (optionnel)  : NMEA sur le port 10110, CSV sur le port 10111
//
// Cablage (compartiment batterie de la Taranis, de gauche a droite : GND, VMAIN, TX, RX) :
//   Taranis GND -> ESP32 GND
//   Taranis TX  -> ESP32 GPIO16
//   Taranis VMAIN (tension batterie !) -> regulateur 5 V -> ESP32 VIN  (jamais en direct)
//
// Necessite un ESP32 d'origine (Bluetooth classique) : pas de S2, S3 ni C3.
//
// Sortie PPM pour la prise ecolage (option OUTPUT_PPM), compatible avec camtrack :
//   camtrack.py --imu-only --serial COMx  (COMx = port Bluetooth "sortant" de l'ESP32 sous Windows)
// L'ESP32 recoit les paquets "CT" (lacet, tangage, roulis) par le Bluetooth serie et les convertit
// en PPM 8 voies (TR1-TR3) comme la Bluepill de camtrack/tracker/bluepill_ppm.
//   ESP32 GPIO25 -> resistance 1 kOhm -> pointe du jack 3,5 mm mono (prise ecolage)
//   ESP32 GND    -> corps du jack (masse deja commune via le compartiment batterie)
//   Taranis : MODEL SETUP -> Trainer mode : Master/Jack. Les GPIO de l'ESP32 ne supportent
//   PAS le 5 V : ne jamais brancher la prise en mode Slave (la radio y emet alors son PPM).

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <BluetoothSerial.h>
#include <esp_timer.h>
#include "sport_decoder.h"
#include "nmea.h"
#include "ctppm.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Bluetooth classique indisponible : il faut un ESP32 d'origine (pas S2/S3/C3)"
#endif

// ======================= Configuration =======================
// --- Sorties ---
#define OUTPUT_BLUETOOTH 1           // 1 = port serie Bluetooth
#define OUTPUT_WIFI      0           // 1 = diffusion UDP en plus
#define BT_SEND_CSV      0           // 0 = NMEA sur le Bluetooth, 1 = CSV

const char* BT_NAME = "TaranisTelem";

// --- WiFi (si OUTPUT_WIFI = 1) ---
#define USE_ACCESS_POINT 1           // 1 = l'ESP32 cree son reseau ; 0 = il rejoint un reseau existant
const char* AP_SSID  = "TaranisTelem";
const char* AP_PASS  = "taranis123"; // 8 caracteres minimum
const char* STA_SSID = "MonReseau";
const char* STA_PASS = "MonMotDePasse";
const uint16_t UDP_PORT_NMEA = 10110;
const uint16_t UDP_PORT_CSV  = 10111;

// --- Port serie S.Port ---
const int      SPORT_RX_PIN   = 16;    // <- TX de la Taranis
const int      SPORT_TX_PIN   = 17;    // non utilise
const uint32_t SPORT_BAUD     = 57600;
const bool     SPORT_INVERTED = true; // passer a true si aucune trame n'est decodee

// --- Cadence ---
const uint32_t OUTPUT_PERIOD_MS = 200;   // 5 Hz
const uint32_t GPS_TIMEOUT_MS   = 3000;  // position consideree perdue au-dela
const uint32_t STATS_PERIOD_MS  = 5000;  // statistiques sur le moniteur serie

// --- Sortie PPM (prise ecolage), donnees camtrack recues par le Bluetooth ---
#define OUTPUT_PPM 1                     // 1 = active (necessite OUTPUT_BLUETOOTH)
const int      PPM_PIN        = 25;
const bool     PPM_INVERTED   = false;   // false = impulsions hautes (comme la Bluepill)
const uint16_t PPM_FRAME_US   = 22500;
const uint16_t PPM_PULSE_US   = 300;
const int      PPM_CHANNELS   = 8;
// Sans paquet valide pendant ce delai : plus aucune impulsion (la radio detecte la perte).
// 500 ms au lieu des 250 ms de la Bluepill : le Bluetooth a des trous plus longs que l'USB.
const uint32_t PPM_FAILSAFE_MS = 500;
const AxisConfig PPM_AXES[3] = {
    {0, 90.0f, false, 0.0f},  // lacet   -> TR1
    {1, 60.0f, false, 0.0f},  // tangage -> TR2
    {2, 45.0f, false, 0.0f},  // roulis  -> TR3
};
// =============================================================

#if OUTPUT_PPM && !OUTPUT_BLUETOOTH
#error "OUTPUT_PPM recoit les donnees camtrack par le Bluetooth : OUTPUT_BLUETOOTH doit valoir 1"
#endif

HardwareSerial SPort(2);
SPortDecoder decoder;
Telemetry tel;

uint32_t lastOutput = 0, lastStats = 0;

#if OUTPUT_BLUETOOTH
BluetoothSerial SerialBT;
uint32_t btSent = 0;
#endif

#if OUTPUT_PPM
// Le PPM est produit par le peripherique RMT : la duree de chaque impulsion et de chaque voie
// est tenue par le materiel, le trafic Bluetooth ne peut pas la faire trembler. Une minuterie
// lance une trame toutes les PPM_FRAME_US ; un retard de lancement ne fait qu'allonger la
// synchro de fin de trame, que la radio ignore.
CtParser ctParser;
portMUX_TYPE ppmMux = portMUX_INITIALIZER_UNLOCKED;
uint16_t ppmChannels[PPM_CHANNELS];
volatile bool ppmOn = false;
uint32_t ppmLastValidMs = 0;
uint32_t ppmFrames = 0;
rmt_data_t ppmSymbols[PPM_CHANNELS + 1];

void ppmFrameTick(void*) {
  if (!rmtTransmitCompleted(PPM_PIN)) return;  // trame precedente pas finie (ne devrait pas arriver)
  uint16_t ch[PPM_CHANNELS];
  bool on;
  portENTER_CRITICAL(&ppmMux);
  on = ppmOn;
  for (int i = 0; i < PPM_CHANNELS; i++) ch[i] = ppmChannels[i];
  portEXIT_CRITICAL(&ppmMux);
  if (!on) return;  // signal coupe : la ligne reste au repos

  const uint32_t act = PPM_INVERTED ? 0 : 1, idle = 1 - act;
  for (int i = 0; i <= PPM_CHANNELS; i++) {
    ppmSymbols[i].level0 = act;
    ppmSymbols[i].duration0 = PPM_PULSE_US;
    ppmSymbols[i].level1 = idle;
    // N voies = intervalles entre N+1 impulsions ; apres la derniere, la ligne reste au repos
    // (synchro) jusqu'a la trame suivante.
    ppmSymbols[i].duration1 = (i < PPM_CHANNELS) ? ch[i] - PPM_PULSE_US : 100;
  }
  if (rmtWriteAsync(PPM_PIN, ppmSymbols, PPM_CHANNELS + 1)) ppmFrames++;
}

void setupPpm() {
  for (int i = 0; i < PPM_CHANNELS; i++) ppmChannels[i] = PPM_CENTER_US;
  if (!rmtInit(PPM_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 1000000)) {  // 1 tick = 1 us
    Serial.println("PPM : echec d'initialisation du RMT");
    return;
  }
  rmtSetEOT(PPM_PIN, PPM_INVERTED ? HIGH : LOW);
  esp_timer_create_args_t args = {};
  args.callback = ppmFrameTick;
  args.name = "ppm";
  esp_timer_handle_t timer;
  esp_timer_create(&args, &timer);
  esp_timer_start_periodic(timer, PPM_FRAME_US);
  Serial.printf("PPM : GPIO%d, %d voies, trame %u us%s\n", PPM_PIN, PPM_CHANNELS, PPM_FRAME_US,
                PPM_INVERTED ? " (inverse)" : "");
}

void handleCamtrack(uint32_t now) {
  for (int budget = 256; budget > 0 && SerialBT.available(); --budget) {
    HeadAngles a;
    if (!ctParser.push((uint8_t)SerialBT.read(), a)) continue;
    if (!a.valid) {  // camtrack signale qu'il n'a plus de mesure fiable
      ppmOn = false;
      continue;
    }
    uint16_t ch[PPM_CHANNELS];
    anglesToChannels(a, PPM_AXES, ch, PPM_CHANNELS);
    portENTER_CRITICAL(&ppmMux);  // les voies d'une trame viennent toutes du meme paquet
    for (int i = 0; i < PPM_CHANNELS; i++) ppmChannels[i] = ch[i];
    ppmOn = true;
    portEXIT_CRITICAL(&ppmMux);
    ppmLastValidMs = now;
  }
  if (ppmOn && now - ppmLastValidMs > PPM_FAILSAFE_MS) ppmOn = false;

  // Identification, 4 fois par seconde : camtrack n'envoie rien sur un port avant d'y avoir lu
  // "CTPPM1". Les logiciels NMEA ignorent cette ligne (elle ne commence pas par '$').
  static uint32_t lastHello = 0;
  if (now - lastHello >= 250 && SerialBT.hasClient()) {
    lastHello = now;
    char line[64];
    int n = snprintf(line, sizeof line, "CTPPM1 ppm=%d ok=%lu bad=%lu\r\n", (int)ppmOn,
                     (unsigned long)ctParser.good, (unsigned long)ctParser.bad);
    SerialBT.write((const uint8_t*)line, n);
  }
}
#endif  // OUTPUT_PPM

#if OUTPUT_WIFI
WiFiUDP udp;
uint32_t udpOk = 0, udpFail = 0;

IPAddress broadcastAddress() {
#if USE_ACCESS_POINT
  IPAddress ip = WiFi.softAPIP();
  return IPAddress(ip[0], ip[1], ip[2], 255);   // le point d'acces est en /24
#else
  IPAddress ip = WiFi.localIP(), mask = WiFi.subnetMask();
  return IPAddress(ip[0] | ~mask[0], ip[1] | ~mask[1], ip[2] | ~mask[2], ip[3] | ~mask[3]);
#endif
}

void sendUdp(uint16_t port, const char* data, size_t len) {
#if !USE_ACCESS_POINT
  if (WiFi.status() != WL_CONNECTED) return;
#endif
  if (!udp.beginPacket(broadcastAddress(), port)) { udpFail++; return; }
  udp.write((const uint8_t*)data, len);
  if (udp.endPacket()) udpOk++; else udpFail++;
}

void setupWifi() {
#if USE_ACCESS_POINT
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {
    if (e == ARDUINO_EVENT_WIFI_AP_STACONNECTED)    Serial.println("WiFi : un appareil s'est associe");
    if (e == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) Serial.println("WiFi : un appareil s'est deconnecte");
    if (e == ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED)   Serial.println("WiFi : adresse IP attribuee");
  });
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASS);
  // WiFi.setTxPower(WIFI_POWER_8_5dBm);  // a essayer si les connexions echouent
  Serial.printf("Point d'acces \"%s\" cree, IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
#else
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(STA_SSID, STA_PASS);
  Serial.printf("Connexion a \"%s\"", STA_SSID);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) { delay(250); Serial.print('.'); }
  Serial.printf("\nIP %s\n", WiFi.localIP().toString().c_str());
#endif
  Serial.printf("Diffusion UDP vers %s : NMEA port %u, CSV port %u\n",
                broadcastAddress().toString().c_str(), UDP_PORT_NMEA, UDP_PORT_CSV);
}
#endif  // OUTPUT_WIFI

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Pont telemetrie Taranis ===");

  SPort.setRxBufferSize(1024);
  SPort.begin(SPORT_BAUD, SERIAL_8N1, SPORT_RX_PIN, SPORT_TX_PIN, SPORT_INVERTED);
  Serial.printf("S.Port : %lu bauds sur GPIO%d%s\n", (unsigned long)SPORT_BAUD, SPORT_RX_PIN,
                SPORT_INVERTED ? " (inverse)" : "");

#if OUTPUT_WIFI
  setupWifi();
#else
  WiFi.mode(WIFI_OFF);
#endif

#if OUTPUT_BLUETOOTH
  SerialBT.begin(BT_NAME);
  Serial.printf("Bluetooth \"%s\" pret (sortie %s)\n", BT_NAME, BT_SEND_CSV ? "CSV" : "NMEA");
#endif
#if OUTPUT_PPM
  setupPpm();
#endif
}

void loop() {
  uint32_t now = millis();

  while (SPort.available()) decoder.feed((uint8_t)SPort.read(), now, tel);
#if OUTPUT_PPM
  handleCamtrack(now);
#endif

  if (now - lastOutput >= OUTPUT_PERIOD_MS) {
    lastOutput = now;
    bool fresh = tel.hasLat && tel.hasLon && (now - tel.gpsUpdateMs) < GPS_TIMEOUT_MS;
    bool fixValid = fresh && (tel.hasTmp2 ? tel.fix : true);

    char nmea[320], csv[160];
    size_t nNmea = buildNmea(nmea, sizeof nmea, tel, now, fixValid);
    size_t nCsv  = buildCsv(csv, sizeof csv, tel, now, fixValid);

#if OUTPUT_BLUETOOTH
    if (SerialBT.hasClient()) {
      if (BT_SEND_CSV) SerialBT.write((const uint8_t*)csv, nCsv);
      else             SerialBT.write((const uint8_t*)nmea, nNmea);
      btSent++;
    }
#endif
#if OUTPUT_WIFI
    sendUdp(UDP_PORT_NMEA, nmea, nNmea);
    sendUdp(UDP_PORT_CSV, csv, nCsv);
#endif
    (void)nNmea; (void)nCsv;
  }

  if (now - lastStats >= STATS_PERIOD_MS) {
    lastStats = now;
    Serial.printf("trames=%lu crc_err=%lu lat=%.6f lon=%.6f altGPS=%.1f altBaro=%.1f sats=%d fix=%d vbat=%.2f\n",
                  (unsigned long)tel.frames, (unsigned long)tel.crcErrors, tel.lat, tel.lon,
                  tel.gpsAltM, tel.baroAltM, tel.sats, tel.fix, tel.vbat);
#if OUTPUT_BLUETOOTH
    Serial.printf("  bluetooth : client=%d envois=%lu\n", SerialBT.hasClient(), (unsigned long)btSent);
#endif
#if OUTPUT_PPM
    Serial.printf("  ppm : actif=%d trames=%lu paquets ok=%lu crc_err=%lu TR1-3=%u %u %u\n",
                  (int)ppmOn, (unsigned long)ppmFrames, (unsigned long)ctParser.good,
                  (unsigned long)ctParser.bad, ppmChannels[0], ppmChannels[1], ppmChannels[2]);
#endif
#if OUTPUT_WIFI
    Serial.printf("  udp : ok=%lu echecs=%lu", (unsigned long)udpOk, (unsigned long)udpFail);
#if USE_ACCESS_POINT
    Serial.printf(" stations=%d", WiFi.softAPgetStationNum());
#endif
    Serial.println();
#endif
  }
}