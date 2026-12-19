/*
  Denge robotu - test ve denge firmware'i (ESP32 DevKit, Arduino core 2.x / 3.x)

  Seri monitor: 921600 baud, satir sonu "Newline". Komut listesi icin "?" yaz.
  Bosluk (space) veya "x" -> motorlar HEMEN durur.

  Ilk calistirma sirasi:
    1) test   : sensorleri kontrol et (tekerleri elle cevir, sayac artmali)
    2) eksen  : MPU yonunu ogren (robotu dik tut, mesaj gelince one yatir)
    3) yon    : tekerler havada; once sol, sonra sag teker ILERI donmeli (degilse "ters sol"/"ters sag")
    4) sifir  : robotu denge noktasinda tut (elinde hafifler), komutu yaz, 1 s kimildatma
    5) denge  : robotu dik tut; 0,3 s sonra motorlar devreye girer, yavasca birak
  Ayarlar her degisiklikte kalici bellege (NVS) yazilir.

  Kontrol: V = k1*th + k2*dth + k3*phi + k4*dphi    (durum geri beslemesi / LQR)
    th   : egim (rad, one +)          dth : egim hizi (rad/s, jiroskop)
    phi  : tekerin yere gore acisi    dphi: teker hizi (rad/s)   [phi = enkoder + th]
  Pin plani: baglanti_semasi.html ile ayni.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <stdarg.h>
#include "esp_system.h"

const char *resetNedeni() {   // son yeniden baslamanin nedeni (BROWNOUT = besleme coktu)
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "guc verildi";
    case ESP_RST_BROWNOUT: return "BROWNOUT (besleme gerilimi coktu)";
    case ESP_RST_PANIC: return "PANIC (yazilim cokmesi)";
    case ESP_RST_INT_WDT: return "WATCHDOG-KESME (kesme cok uzun surdu)";
    case ESP_RST_TASK_WDT: return "WATCHDOG-GOREV (gorev takildi)";
    case ESP_RST_WDT: return "WATCHDOG (diger)";
    case ESP_RST_SW: return "yazilim (yukleme/restart)";
    case ESP_RST_EXT: return "EN dugmesi";
    default: return "diger";
  }
}

#define BT_KULLAN 0            // 1: Bluetooth seri de acilir ("DengeRobotu"); kablosuz kayit icin
#define WIFI_KULLAN 1          // 1: ev Wi-Fi'ina baglanir; TCP 23 portundan komut + kayit ("dengerobotu.local")
#if WIFI_KULLAN
#include <WiFi.h>
#include <ESPmDNS.h>
#include "wifi_ayar.h"         // WIFI_AD / WIFI_SIFRE: kullanici doldurur
#include "hotspot_ayar.h"      // HOTSPOT_AD / HOTSPOT_SIFRE: kullanici doldurur; ROBOT_AG_AD / ROBOT_AG_SIFRE
#include <WiFiUdp.h>
#include "esp_wifi.h"
#include <WebServer.h>
#include <Update.h>
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "ota_ayar.h"          // OTA_SIFRE: kablosuz yukleme parolasi (gizli tut)
#endif
#if BT_KULLAN
#include "BluetoothSerial.h"
#include "esp_gap_bt_api.h"
BluetoothSerial SerialBT;
bool btInUse() { return true; }   // cekirdek acilista BT bellegini serbest birakmasin
bool btBasladi = false;
#endif

// ----------------------------------------------------------------- pinler
const int PIN_ENA = 25, PIN_IN1 = 27, PIN_IN2 = 14;   // sol motor  (L298N OUT1-OUT2)
const int PIN_ENB = 26, PIN_IN3 = 32, PIN_IN4 = 33;   // sag motor  (L298N OUT3-OUT4)
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_ENC_L = 34, PIN_ENC_R = 35;             // LM393 catal optik (tek kanal, 20 yarik)
const int PIN_TRIG = 19, PIN_ECHO = 18;               // HC-SR04 (ECHO 1k/2k bolucu ile)
const int PIN_OPTO = 16;                              // PC817 cikisi: 1 = sarj gerilimi var
const int PIN_PIL = 36;                               // VP: pil + -> 100k -> VP -> 10k -> GND (VP-GND arasi 100 nF)

// ----------------------------------------------------------------- sabitler
const uint32_t BAUD = 921600;
const float DT = 0.005f;                // 200 Hz
const uint32_t DT_US = 5000;
const int PWM_FREQ = 1000, PWM_BITS = 10, PWM_MAX = (1 << PWM_BITS) - 1;  // L298N yavas: 1 kHz
const float ENC_KENAR_TUR = 40.0f;      // 20 yarik x 2 kenar (CHANGE) / teker turu
const float RPE = 2.0f * PI / ENC_KENAR_TUR;
const uint32_t ENC_KILIT_MIN_US = 1500; // kenar suzgeci (asagida): en kisa / en uzun kilit suresi
const uint32_t ENC_KILIT_MAX_US = 15000;
const float DEVRILME = 14.0f * DEG_TO_RAD;   // ondan fazla egimde motorlar kesilir
const float BASLAMA = 3.0f * DEG_TO_RAD;     // denge, egim bunun altinda 0,3 s kalinca baslar
const uint8_t MPU_ADR = 0x68;

// ----------------------------------------------------------------- ayarlar (NVS)
struct Ayar {
  uint32_t surum;
  int8_t upAx, upSg, pAx, pSg, fAx, fSg;   // MPU eksenleri: yukari, egim (jiro), ileri (ivme)
  uint8_t eksenTamam;
  uint8_t ters[2];                         // motor yon ters cevirme (sol, sag)
  float gBias[3];                          // jiro sifiri (ham LSB)
  float theta0;                            // denge noktasi (rad)
  float k[4];                              // V = k1 th + k2 dth + k3 phi + k4 dphi
  float kyaw;                              // sol-sag fark duzeltmesi V/rad
  float vbus, vdrop, vmax, vdz[2];         // besleme, L298N dusumu, motor tavan gerilimi, olu bolge
  float tauF;                              // tamamlayici filtre zaman sabiti (s)
};
const uint32_t AYAR_SURUM = 0xD3A10003;
Ayar A;
Preferences nvs;

void varsayilan() {
  memset(&A, 0, sizeof(A));
  A.surum = AYAR_SURUM;
  A.upAx = 2; A.upSg = 1; A.pAx = 0; A.pSg = 1; A.fAx = 1; A.fSg = 1;
  A.eksenTamam = 0;
  A.theta0 = 0;
  A.k[0] = 61.2f; A.k[1] = 4.46f; A.k[2] = 0.535f; A.k[3] = 0.99f;   // denge_analiz.py fizik
  A.kyaw = 2.0f;
  A.vbus = 12.0f; A.vdrop = 2.0f; A.vmax = 7.5f;   // TT motor 3-6 V: 7,5 V ustu disliyi/motoru yorar
  A.vdz[0] = A.vdz[1] = 0.6f;
  A.tauF = 0.5f;
}
void ayarYaz() { nvs.putBytes("ayar", &A, sizeof(A)); }
void ayarOku() {
  if (nvs.getBytesLength("ayar") == sizeof(A)) {
    nvs.getBytes("ayar", &A, sizeof(A));
    if (A.surum == AYAR_SURUM) return;
  }
  varsayilan();
}

// ----------------------------------------------------------------- cikti (USB + BT)
#if BT_KULLAN
// SerialBT.write() kuyruk doluysa 1 s'ye kadar bekleyebilir: denge dongusu (cekirdek 1) yalnizca
// bu halkaya yazar, ayri bir gorev (cekirdek 0) halkayi Bluetooth'a bosaltir.
const uint32_t BT_HALKA = 16384;            // 2'nin kuvveti olmali
uint8_t btHalka[BT_HALKA];
volatile uint32_t btBas = 0, btSon = 0;     // btBas: yalniz yazici, btSon: yalniz BT gorevi degistirir
volatile uint32_t btKayip = 0;
bool btYaz(const uint8_t *p, int n) {
  if (!SerialBT.hasClient()) return true;
  uint32_t bas = btBas, son = btSon;
  uint32_t bos = BT_HALKA - 1 - ((bas - son) & (BT_HALKA - 1));
  if ((uint32_t)n > bos) { btKayip++; return false; }
  for (int i = 0; i < n; i++) btHalka[(bas + i) & (BT_HALKA - 1)] = p[i];
  __sync_synchronize();
  btBas = (bas + n) & (BT_HALKA - 1);
  return true;
}
void btGorev(void *) {
  static uint8_t parca[330];
  for (;;) {
    uint32_t bas = btBas, son = btSon;
    if (bas == son) { vTaskDelay(2); continue; }
    if (!SerialBT.hasClient()) { btSon = bas; vTaskDelay(20); continue; }
    uint32_t n = (bas - son) & (BT_HALKA - 1);
    if (n > sizeof(parca)) n = sizeof(parca);
    for (uint32_t i = 0; i < n; i++) parca[i] = btHalka[(son + i) & (BT_HALKA - 1)];
    __sync_synchronize();
    btSon = (son + n) & (BT_HALKA - 1);
    SerialBT.write(parca, n);
  }
}
#endif

#if WIFI_KULLAN
// Wi-Fi/TCP'nin tamami cekirdek 0'daki agGorev'de calisir; denge dongusu (cekirdek 1) yalnizca
// halkalara yazar/okur, ag yavaslasa da beklemez.
const uint32_t UZ_TX = 32768, UZ_RX = 512;     // 2'nin kuvveti
uint8_t uzTx[UZ_TX], uzRx[UZ_RX];
volatile uint32_t uzTxBas = 0, uzTxSon = 0, uzRxBas = 0, uzRxSon = 0;
volatile bool uzBagli = false;
volatile uint32_t uzKayip = 0;
bool uzYaz(const uint8_t *p, int n) {
  if (!uzBagli) return true;
  uint32_t bas = uzTxBas, son = uzTxSon;
  uint32_t bos = UZ_TX - 1 - ((bas - son) & (UZ_TX - 1));
  if ((uint32_t)n > bos) { uzKayip++; return false; }
  for (int i = 0; i < n; i++) uzTx[(bas + i) & (UZ_TX - 1)] = p[i];
  __sync_synchronize();
  uzTxBas = (bas + n) & (UZ_TX - 1);
  return true;
}
int uzOku() {
  uint32_t son = uzRxSon;
  if (son == uzRxBas) return -1;
  uint8_t c = uzRx[son];
  __sync_synchronize();
  uzRxSon = (son + 1) & (UZ_RX - 1);
  return c;
}
// Ag secimi: 1) ev Wi-Fi'i  2) telefon hotspot'u  3) ikisi de yoksa robot kendi agini acar (192.168.4.1).
// Robot agindayken kimse bagli degilse ve motorlar kapaliysa dakikada bir 1 ve 2 yeniden aranir.
enum { AG_YOK = 0, AG_EV, AG_HOTSPOT, AG_ROBOT };
volatile uint8_t agTur = AG_YOK;
volatile bool agZorla = false;         // 'ag robot': bilinen aglari arama, kendi aginda kal ('ag oto' ya da yeniden baslatma ile biter)
volatile bool motorBos = true;         // loop gunceller: ag taramasi yalnizca motorlar kapaliyken yapilir
bool agHazir() { return agTur == AG_ROBOT || (agTur != AG_YOK && WiFi.status() == WL_CONNECTED); }
IPAddress agIP() { return agTur == AG_ROBOT ? WiFi.softAPIP() : WiFi.localIP(); }
const char *agAdi() {
  switch (agTur) { case AG_EV: return WIFI_AD; case AG_HOTSPOT: return HOTSPOT_AD; case AG_ROBOT: return ROBOT_AG_AD; default: return "-"; }
}
const char *agTurAdi() {
  switch (agTur) { case AG_EV: return "ev"; case AG_HOTSPOT: return "hotspot"; case AG_ROBOT: return "robotun kendi agi"; default: return "araniyor"; }
}
bool agaBaglan(const char *ad, const char *sifre, uint8_t tur) {
  WiFi.begin(ad, sifre);
  for (int i = 0; i < 120; i++) {      // en cok 12 s
    if (WiFi.status() == WL_CONNECTED) { agTur = tur; return true; }
    vTaskDelay(100);
  }
  WiFi.disconnect();
  return false;
}
bool bilinenAgDene() {                 // havayi tara, gorunen bilinen aglari oncelik sirasiyla dene
  bool ev = false, hs = false;
  int n = WiFi.scanNetworks();
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    if (s == WIFI_AD) ev = true;
    if (s == HOTSPOT_AD) hs = true;
  }
  WiFi.scanDelete();
  if (ev && agaBaglan(WIFI_AD, WIFI_SIFRE, AG_EV)) return true;
  if (hs && agaBaglan(HOTSPOT_AD, HOTSPOT_SIFRE, AG_HOTSPOT)) return true;
  return false;
}
void robotAgiAc() {
  WiFi.mode(WIFI_AP_STA);              // STA acik kalir: arada bilinen aglar taranabilsin
  WiFi.setSleep(false);
  if (!WiFi.softAP(ROBOT_AG_AD, ROBOT_AG_SIFRE, 6)) { vTaskDelay(2000); return; }
  esp_wifi_set_inactive_time(WIFI_IF_AP, 10);   // bilgisayar koparsa 10 s'de fark et (motorlar durur)
  agTur = AG_ROBOT;
}
// Telefon uygulamasi (RobotTest) icin telemetri: TCP 24, satir basina bir JSON, TELEMETRI_MS'de bir.
// Port 23'ten (bilgisayar) bagimsizdir: telefon baglanip kopsa da motorlar durmaz, bilgisayar baglantisi da etkilenmez.
const uint32_t TELEMETRI_MS = 1000;      // sartname: 1 Hz
int telemetriYaz(char *b, int n);   // tanimi durum degiskenlerinden sonra

void agGorev(void *) {
  static WiFiServer telemSunucu(24);
  static WiFiClient telemIst;
  uint32_t sonTelem = 0;
  static WiFiServer sunucu(23);
  static WiFiClient istemci;
  static WiFiUDP bulucu;               // bilgisayar yayinla "DENGEROBOTU?" sorar, robot yanitlar (kablosuz adres bulma)
  static uint8_t parca[1460];
  bool sunucuAcik = false;
  uint32_t sonArama = 0, sonBulucu = 0;
  for (;;) {
    if (!agHazir() || (agZorla && agTur != AG_ROBOT)) {
      if (uzBagli) uzBagli = false;
      istemci.stop();
      agTur = AG_YOK;
      WiFi.disconnect();
      bool tamam = false;
      for (int i = 0; i < 2 && !tamam && !agZorla; i++) tamam = bilinenAgDene();
      if (!tamam) robotAgiAc();
      sonArama = millis();
      continue;
    }
    if (!sunucuAcik) {
      sunucu.begin(); sunucu.setNoDelay(true);
      if (MDNS.begin("dengerobotu")) { MDNS.addService("telnet", "tcp", 23); MDNS.addService("robottelemetri", "tcp", 24); }
      bulucu.begin(4210);
      telemSunucu.begin(); telemSunucu.setNoDelay(true);
      sunucuAcik = true;
    }
    if (agTur == AG_ROBOT && WiFi.softAPgetStationNum() == 0) {
      if (uzBagli) { uzBagli = false; istemci.stop(); }   // bilgisayar agdan dustu: acil dur yolu yok
      if (!agZorla && motorBos && millis() - sonArama > 60000) {
        if (bilinenAgDene()) { WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); WiFi.setSleep(false); }
        sonArama = millis();
        continue;
      }
    }
    if (millis() - sonBulucu > 100) {
      sonBulucu = millis();
      if (bulucu.parsePacket() > 0) {
        char b[16] = {0};
        bulucu.read(b, sizeof(b) - 1);
        if (!strcmp(b, "DENGEROBOTU?")) {
          bulucu.beginPacket(bulucu.remoteIP(), bulucu.remotePort());
          bulucu.print("DENGEROBOTU!");
          bulucu.endPacket();
        }
      }
    }
    // telefon telemetrisi (port 23'teki istemci olmasa da calismali, o yuzden asagidaki 'continue'dan once)
    {   // yeni telefon baglantisi eskisinin yerini alir (telefon yeniden baglaninca eski yari-acik soket takilmasin)
      WiFiClient yeniT = telemSunucu.accept();
      if (yeniT) { telemIst.stop(); telemIst = yeniT; telemIst.setNoDelay(true); sonTelem = 0; }
    }
    if (telemIst && telemIst.connected() && millis() - sonTelem >= TELEMETRI_MS) {
      sonTelem = millis();
      char tb[200];
      int tn = telemetriYaz(tb, sizeof(tb));
      if (tn > 0) telemIst.write((const uint8_t *)tb, tn);   // cekirdek 0: yavaslasa da denge dongusunu bekletmez
      while (telemIst.available()) telemIst.read();   // telefondan gelen veri yok sayilir (komut yolu degil)
    }
    if (!istemci || !istemci.connected()) {
      uzBagli = false;
      istemci.stop();
      WiFiClient yeni = sunucu.accept();
      if (!yeni) { vTaskDelay(20); continue; }
      istemci = yeni; istemci.setNoDelay(true);
      uzTxSon = uzTxBas;            // eski birikmis ciktiyi at
      uzBagli = true;
    }
    bool is = false;
    while (istemci.available()) {   // gelen komutlar
      int c = istemci.read();
      if (c < 0) break;
      uint32_t bas = uzRxBas, sonraki = (bas + 1) & (UZ_RX - 1);
      if (sonraki == uzRxSon) break;
      uzRx[bas] = (uint8_t)c;
      __sync_synchronize();
      uzRxBas = sonraki;
      is = true;
    }
    uint32_t bas = uzTxBas, son = uzTxSon;   // giden cikti + kayit
    if (bas != son) {
      uint32_t n = (bas - son) & (UZ_TX - 1);
      if (n > sizeof(parca)) n = sizeof(parca);
      for (uint32_t i = 0; i < n; i++) parca[i] = uzTx[(son + i) & (UZ_TX - 1)];
      size_t y = istemci.write(parca, n);
      if (y > 0) { __sync_synchronize(); uzTxSon = (son + y) & (UZ_TX - 1); is = true; }
    }
    if (!is) vTaskDelay(2);
  }
}
#endif

void outf(const char *fmt, ...) {
  char b[256];
  va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1;
  Serial.write((const uint8_t *)b, n);
#if BT_KULLAN
  btYaz((const uint8_t *)b, n);
#endif
#if WIFI_KULLAN
  uzYaz((const uint8_t *)b, n);
#endif
}

// ----------------------------------------------------------------- PWM
void pwmKur() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_ENB, 1);
#endif
}
void pwmYaz(int taraf, int d) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(taraf == 0 ? PIN_ENA : PIN_ENB, d);
#else
  ledcWrite(taraf, d);
#endif
}

// ----------------------------------------------------------------- enkoder
// Parazit suzgeci: motor PWM'i, yarik gecisi sirasinda LM393 cikisini titretir (kisa darbeler).
// Seviye-kararlilik suzgeci: ham seviye en az encDbUs boyunca degismeden kaldiysa ve son kabul edilen
// seviyenin tersiyse bir kenar sayilir; kenar zamani o seviyenin BASLADIGI andir. Eski "kilit" suzgeci
// yarik/dolu genisligi esit olmadigi icin gercek kenarlarin yarisini atiyordu.
volatile uint32_t encN[2] = {0, 0};
volatile uint32_t encT[2] = {0, 0};
volatile uint8_t encSeviye[2] = {0, 0};      // son kabul edilen (kararli) seviye
volatile uint8_t encHamLv[2] = {0, 0};       // son ham seviye
volatile uint32_t encHamT[2] = {0, 0};       // son ham seviyenin baslangici
volatile uint32_t encDbUs = 150;           // kararlilik suresi ('enkdb' ile)
// tani: ham kenar zamanlari ('enk' komutu)
const int HAM_N = 1500;
volatile uint32_t hamT[HAM_N]; volatile uint8_t hamL[HAM_N];
volatile int hamSay = 0; volatile int8_t hamTaraf = -1;
void IRAM_ATTR encIsr(int i, uint8_t bit) {
  uint32_t t = micros();
  uint8_t lv = (REG_READ(GPIO_IN1_REG) >> bit) & 1;   // GPIO34 = bit 2, GPIO35 = bit 3
  if (hamTaraf == i && hamSay < HAM_N) { hamT[hamSay] = t; hamL[hamSay] = lv; hamSay = hamSay + 1; }
  if (lv == encHamLv[i]) return;
  // biten ham seviye yeterince surduyse ve yeni bir kararli seviyeyse kabul et
  if (encHamLv[i] != encSeviye[i] && t - encHamT[i] >= encDbUs) {
    encSeviye[i] = encHamLv[i];
    encN[i] = encN[i] + 1;
    encT[i] = encHamT[i];
  }
  encHamLv[i] = lv;
  encHamT[i] = t;
}
// teker durunca ya da yavaslayinca son seviye bir sonraki ham kenari beklemeden kabul edilsin (200 Hz)
void encBekleyen(uint32_t simdi) {
  for (int i = 0; i < 2; i++) {
    noInterrupts();
    if (encHamLv[i] != encSeviye[i] && simdi - encHamT[i] >= encDbUs && (int32_t)(simdi - encHamT[i]) > 0) {
      encSeviye[i] = encHamLv[i];
      encN[i] = encN[i] + 1;
      encT[i] = encHamT[i];
    }
    interrupts();
  }
}
void IRAM_ATTR encIsrL() { encIsr(0, PIN_ENC_L - 32); }
void IRAM_ATTR encIsrR() { encIsr(1, PIN_ENC_R - 32); }

int8_t encYon[2] = {1, 1};      // tek kanal: yon = son motor komutunun isareti
uint32_t nOnce[2] = {0, 0}, tOnce[2] = {0, 0};
float psi[2] = {0, 0}, wHam[2] = {0, 0}, w[2] = {0, 0};

void enkoderGuncelle(uint32_t simdi) {
  encBekleyen(micros());
  for (int i = 0; i < 2; i++) {
    noInterrupts();
    uint32_t n = encN[i], te = encT[i];
    interrupts();
    uint32_t dn = n - nOnce[i];
    if (dn > 0) {
      uint32_t dte = te - tOnce[i];
      if (dte < 200) dte = 200;
      wHam[i] = encYon[i] * (float)dn * RPE / (dte * 1e-6f);
      psi[i] += encYon[i] * (float)dn * RPE;
      nOnce[i] = n; tOnce[i] = te;
    } else {
      float gecen = (simdi - tOnce[i]) * 1e-6f;
      float sinir = RPE / fmaxf(gecen, 1e-4f);
      if (fabsf(wHam[i]) > sinir) wHam[i] = copysignf(sinir, wHam[i]);
      if (gecen > 0.25f) wHam[i] = 0;
    }
    w[i] += 0.5f * (wHam[i] - w[i]);
  }
}

// ----------------------------------------------------------------- motor
float vUyg[2] = {0, 0};     // motora giden gerilim, olu bolge telafisi dahil (log)

void motorHam(int taraf, float vOut) {   // vOut: motora istenen gercek gerilim (isaretli)
  float vb = A.vbus;
  float veff = fmaxf(vb - A.vdrop, 3.0f);
  float duty = fabsf(vOut) / veff;
  if (duty > 1) duty = 1;
  int d = (int)(duty * PWM_MAX + 0.5f);
  vUyg[taraf] = copysignf(duty * veff, vOut);   // log: motora giden gerilim (telafi dahil)
  bool ileri = vOut >= 0;
  if (vOut > 0) encYon[taraf] = 1; else if (vOut < 0) encYon[taraf] = -1;
  if (A.ters[taraf]) ileri = !ileri;
  int a = taraf == 0 ? PIN_IN1 : PIN_IN3, b = taraf == 0 ? PIN_IN2 : PIN_IN4;
  if (d == 0) { digitalWrite(a, LOW); digitalWrite(b, LOW); }
  else { digitalWrite(a, ileri ? HIGH : LOW); digitalWrite(b, ileri ? LOW : HIGH); }
  pwmYaz(taraf, d);
}
void motorV(int taraf, float v, bool telafi) {   // v: model gerilimi; olu bolge telafisi eklenir
  float sinir = A.vmax - (telafi ? A.vdz[taraf] : 0);
  if (v > sinir) v = sinir;
  if (v < -sinir) v = -sinir;
  float vo = v;
  if (telafi) { float s = v / 0.3f; if (s > 1) s = 1; if (s < -1) s = -1; vo += A.vdz[taraf] * s; }
  motorHam(taraf, vo);
}
void motorDur() { motorV(0, 0, false); motorV(1, 0, false); }

// ----------------------------------------------------------------- MPU6050
int16_t ham[7];
float acc[3], gyr[3];       // g, rad/s (bias duzeltilmis)
bool mpuVar = false;
uint16_t i2cHata = 0;

bool regYaz(uint8_t adr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(adr); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool mpuKur() {
  Wire.beginTransmission(MPU_ADR); Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((int)MPU_ADR, 1);
  uint8_t who = Wire.available() ? Wire.read() : 0;
  outf("MPU WHO_AM_I = 0x%02X%s\n", who, who == 0x68 ? "" : " (klon olabilir, devam)");
  bool ok = regYaz(MPU_ADR, 0x6B, 0x01);   // uyandir, PLL jiro X
  delay(50);
  ok &= regYaz(MPU_ADR, 0x19, 4);          // 1 kHz / 5 = 200 Hz
  ok &= regYaz(MPU_ADR, 0x1A, 3);          // DLPF ~44 Hz
  ok &= regYaz(MPU_ADR, 0x1B, 0x08);       // +-500 dps (65.5 LSB/dps)
  ok &= regYaz(MPU_ADR, 0x1C, 0x08);       // +-4 g (8192 LSB/g)
  return ok;
}
bool mpuOku() {
  Wire.beginTransmission(MPU_ADR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADR, 14) != 14) return false;
  for (int i = 0; i < 7; i++) { int16_t h = Wire.read() << 8; h |= Wire.read(); ham[i] = h; }
  for (int i = 0; i < 3; i++) {
    acc[i] = ham[i] / 8192.0f;
    gyr[i] = (ham[4 + i] - A.gBias[i]) / 65.5f * DEG_TO_RAD;
  }
  return true;
}

// ----------------------------------------------------------------- pil gerilimi (GPIO36, 100k/10k bolucu)
// Yalnizca OLCUM: motor hesabi A.vbus ile surer, boylece denge ayarlari pil olcumunden etkilenmez.
float pilKat = 11.0f;       // pil V / pin V; 'pil V' komutuyla multimetreye gore ayarlanir (NVS'de ayri kayit)
float pilPinV = 0;          // pindeki gerilim (suzulmus)
float pilVolt() { return pilPinV * pilKat; }
void pilOku(bool ilk) {
  float v = analogReadMilliVolts(PIN_PIL) / 1000.0f;
  pilPinV = ilk ? v : pilPinV + 0.04f * (v - pilPinV);   // 20 ms'de bir okunur: ~0,5 s suzgec
}

// ----------------------------------------------------------------- HC-SR04 (kesmeli, bekletmez)
volatile uint32_t echoBas = 0, echoSure = 0;
volatile bool echoYeni = false;
void IRAM_ATTR echoIsr() {
  uint32_t t = micros();
  if (digitalRead(PIN_ECHO)) echoBas = t;
  else { echoSure = t - echoBas; echoYeni = true; }
}
float mesafeCm = -1;
uint32_t trigZaman = 0;
void mesafeIsle(uint32_t simdi) {
  if (echoYeni) {
    echoYeni = false;
    uint32_t s = echoSure;
    mesafeCm = (s > 100 && s < 25000) ? s / 58.0f : -1;
  }
  if (simdi - trigZaman > 60000) {
    trigZaman = simdi;
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
  }
}

// ----------------------------------------------------------------- durum
enum Mod : uint8_t { BOS = 0, DENGE_BEKLE, DENGE, DUSME_BEKLE, DUSME, MOTOR_TEST, YON_TEST, HATA, EKSEN, SIFIR, TEST };
Mod mod = BOS;
uint32_t modBas = 0;           // mod baslangic adim sayaci
uint32_t adim = 0;
float thetaAbs = 0;            // filtrelenmis mutlak egim (sifir cikarilmamis)
float th = 0, dth = 0, thAcc = 0;
float psiRef[2] = {0, 0};
float xRef = 0, vRef = 0;
// yon tutma (jiroskop): enkoderler parazitli oldugu icin sol-sag duzeltme dikey jirodan yapilir
float yawAci = 0, gz = 0;      // rad, rad/s (yukari eksen etrafinda, sola donus +)
float yawHedef = 0;            // rad: yon tutmanin hedefi (0 = dengeye basladigi yon). Istasyona yerlesme bunu degistirerek dondurur
float kyawD = 0.3f;            // V/(rad/s) donus hizi sonumu (kalici degil, 'kyawd' ile degisir)
float pertA = 0, pertV = 0; uint32_t pertSonraki = 0;
int logMod = 0;                // 0 kapali, 1 her adim, 2 iki adimda bir
uint32_t logKayip = 0;
uint16_t bekleSay = 0;
uint32_t sonDongu = 0;

// ----------------------------------------------------------------- telefon telemetrisi (TCP 24)
extern volatile uint8_t dockDurum;   // istasyona yerlesme durumu (asagida)
int pilYuzde(float v) {                  // 3S Li-ion: 9,0 V = %0, 12,6 V = %100 (kaba, dinlenme gerilimine gore)
  int y = (int)lroundf((v - 9.0f) / (12.6f - 9.0f) * 100.0f);
  return y < 0 ? 0 : (y > 100 ? 100 : y);
}
int telemetriYaz(char *b, int n) {
  float v = pilVolt();
  float yolM = 0.5f * (psi[0] + psi[1]) * 0.0325f;   // teker yaricapi 3,25 cm; kameradan bagimsiz ikinci mesafe olcumu
  return snprintf(b, n, "{\"t\":%lu,\"mod\":%d,\"egim\":%.2f,\"pilV\":%.2f,\"pilYuzde\":%d,\"sarj\":%d,\"mesafe\":%.1f,\"yol\":%.3f,\"dock\":%d}\n",
                  (unsigned long)millis(), (int)mod, th * RAD_TO_DEG, v, pilYuzde(v), digitalRead(PIN_OPTO), mesafeCm, yolM, (int)dockDurum);
}

void modAyarla(uint8_t m) { mod = (Mod)m; modBas = adim; bekleSay = 0; }

// ----------------------------------------------------------------- istasyona otonom yerlesme (HC-SR04 + PC817)
// 'dock' komutuyla, robot DENGE'deyken ve istasyonun ~30 cm yakininda, ona kabaca donukken baslar:
//  TARA   : yerinde -45..+45 derece doner, her acida on mesafeyi kaydeder
//  YONEL  : en yakin cismin (istasyon) ortasina doner
//  YAKLAS : yavasca ilerler, mesafe azaldikca yavaslar, yonu jiroyla tutar
//  YERLES : bakir pedler degip sarj gelince (PIN_OPTO=1) hafifce bastirir, 1 s sabit kalirsa motorlari keser
//  GERI   : istasyonu kaybederse/zaman asiminda 15 cm geri cekilip yeniden tarar (en fazla 3 deneme)
// 'dock dur' veya 'x' iptal eder. Ayarlar: 'dockayar' (bkz. yardim).
enum DockDurum : uint8_t { DK_YOK = 0, DK_TARA_BAS, DK_TARA, DK_YONEL, DK_YAKLAS, DK_YERLES, DK_GERI, DK_BITTI, DK_HATA };
const char *dockAd(uint8_t d) {
  static const char *ad[] = {"yok", "tara-bas", "tara", "yonel", "yaklas", "yerles", "geri", "bitti", "hata"};
  return d <= DK_HATA ? ad[d] : "?";
}
volatile uint8_t dockDurum = DK_YOK;
struct DockAyar {
  float taraAci = 60.0f;     // derece: her yone taranacak aci (90 derecelik yaklasma bolgesi + sonar huzmesi payi)
  float taraHiz = 20.0f;     // derece/s: tarama donus hizi
  float uzakHiz = 3.0f;      // rad/s (x3.25 cm/s): 15 cm'den uzakta
  float yakinHiz = 1.5f;     // rad/s: 6-15 cm arasi
  float sonHiz = 1.0f;       // rad/s: 6 cm'den yakin (HC-SR04 ~3 cm altini olcemez; durmayi PC817 verir)
  float maxMesafe = 60.0f;   // cm: taramada bundan uzak okumalar istasyon sayilmaz
  float yaklasSure = 15.0f;  // s: yaklasma zaman asimi
} DA;
float dockYaw0 = 0, dockEnIyiYaw = 0, dockEnAz = 1e9f;
uint32_t dockBas = 0, dockAltBas = 0, dockOptoBas = 0;
uint8_t dockDeneme = 0;
float dockSonMesafe = -1;
uint32_t dockSonOkuma = 0;
const int DOCK_N = 160;
float dockTaraYaw[DOCK_N], dockTaraD[DOCK_N];
int dockTaraN = 0;

float dockSaniye(uint32_t bas) { return (adim - bas) * DT; }
void dockGec(uint8_t d) { dockDurum = d; dockAltBas = adim; outf("dock: %s\n", dockAd(d)); }
void dockIptal(const char *neden) {
  if (dockDurum != DK_YOK && dockDurum != DK_BITTI && dockDurum != DK_HATA) outf("dock iptal: %s\n", neden);
  dockDurum = DK_YOK; vRef = 0;
}
void dockBaslat() {
  if (mod != DENGE) { outf("dock: once robot DENGE'de olmali\n"); return; }
  dockYaw0 = yawHedef; dockDeneme = 0; dockBas = adim; dockTaraN = 0;
  dockGec(DK_TARA_BAS);
}
// yawHedef'i hedefe dogru en fazla 'hizDerS' derece/s ile yaklastirir; vardiysa true
bool dockDon(float hedef, float hizDerS) {
  float adimRad = hizDerS * DEG_TO_RAD * DT;
  float fark = hedef - yawHedef;
  if (fabsf(fark) <= adimRad) { yawHedef = hedef; return true; }
  yawHedef += fark > 0 ? adimRad : -adimRad;
  return false;
}
bool yeniMesafe(float &d) {   // HC-SR04 60 ms'de bir yeni olcum verir
  if (trigZaman != dockSonOkuma) { dockSonOkuma = trigZaman; d = mesafeCm; return true; }
  return false;
}
// DENGE adiminda cagrilir. true donerse motorlar kesilmistir (adim bitmeli).
bool dockAdim() {
  if (dockDurum == DK_YOK || dockDurum == DK_BITTI || dockDurum == DK_HATA) return false;
  float tara = DA.taraAci * DEG_TO_RAD;
  float d;
  bool opto = digitalRead(PIN_OPTO);
  switch (dockDurum) {
    case DK_TARA_BAS:   // once sag uca (negatif = saga)
      vRef = 0;
      if (dockDon(dockYaw0 - tara, DA.taraHiz * 1.5f) && dockSaniye(dockAltBas) > 0.3f) {
        dockTaraN = 0; dockEnAz = 1e9f; dockGec(DK_TARA);
      }
      break;
    case DK_TARA: {     // saga uctan sola uca yavasca, okumalari kaydet
      vRef = 0;
      bool bitti = dockDon(dockYaw0 + tara, DA.taraHiz);
      if (yeniMesafe(d) && d > 2.0f && d < DA.maxMesafe && dockTaraN < DOCK_N) {
        dockTaraYaw[dockTaraN] = yawAci; dockTaraD[dockTaraN] = d; dockTaraN++;
        if (d < dockEnAz) dockEnAz = d;
      }
      if (bitti) {
        if (dockTaraN == 0) { outf("dock: taramada %.0f cm icinde cisim yok\n", DA.maxMesafe); vRef = 0; dockGec(DK_HATA); break; }
        // HC-SR04'un huzmesi genis: en yakin okumanin +2 cm icindeki tum acilarin ortasi istasyonun ortasidir
        float t = 0; int n = 0;
        for (int i = 0; i < dockTaraN; i++) if (dockTaraD[i] <= dockEnAz + 2.0f) { t += dockTaraYaw[i]; n++; }
        dockEnIyiYaw = t / n;
        outf("dock: istasyon %.1f cm, yon %.1f derece (%d okuma)\n", dockEnAz, (dockEnIyiYaw - dockYaw0) * RAD_TO_DEG, dockTaraN);
        dockGec(DK_YONEL);
      }
      break;
    }
    case DK_YONEL:
      vRef = 0;
      // 3 derece icine girince ya da 3 s sonra (yon tutmada kalici kucuk hata olabilir) yaklasmaya gec
      if (dockDon(dockEnIyiYaw, DA.taraHiz * 1.5f) && dockSaniye(dockAltBas) > 0.5f &&
          (fabsf(yawAci - dockEnIyiYaw) < 3.0f * DEG_TO_RAD || dockSaniye(dockAltBas) > 3.0f)) {
        dockSonMesafe = dockEnAz; dockGec(DK_YAKLAS);
      }
      break;
    case DK_YAKLAS:
      if (opto) { dockOptoBas = adim; dockGec(DK_YERLES); break; }
      // gecersiz (-1) okumada son degerle devam. 10 cm'den yakinda huzme istasyonun kenarindan kayabilir:
      // o zaman uzak okumalari yok say, son hizla PC817 temasina kadar surun (huni raylar hizalar)
      if (yeniMesafe(d) && d > 0 && (dockSonMesafe > 10.0f || d < dockSonMesafe + 5.0f)) dockSonMesafe = d;
      vRef = dockSonMesafe > 15.0f ? DA.uzakHiz : (dockSonMesafe > 6.0f ? DA.yakinHiz : DA.sonHiz);
      if (dockSonMesafe > dockEnAz + 15.0f || dockSaniye(dockAltBas) > DA.yaklasSure) {
        outf("dock: istasyon kaybedildi/zaman asimi (%.1f cm)\n", dockSonMesafe);
        dockGec(DK_GERI);
      }
      break;
    case DK_GERI:       // ~15 cm geri (2 rad/s x 6.5 cm/rad... ~2.3 s), sonra yeniden tara
      vRef = -2.0f;
      if (dockSaniye(dockAltBas) > 2.3f) {
        vRef = 0;
        if (++dockDeneme >= 3) { outf("dock: 3 denemede yerlesemedi\n"); dockGec(DK_HATA); break; }
        dockYaw0 = yawHedef; dockGec(DK_TARA_BAS);
      }
      break;
    case DK_YERLES:     // pedlere hafif bastir; sarj 1 s kesintisiz gelirse motorlari kes (robot istasyona dayanir)
      if (!opto) { if (dockSaniye(dockAltBas) > 0.3f) { outf("dock: temas kesildi, tekrar yaklasiliyor\n"); dockGec(DK_YAKLAS); } break; }
      vRef = dockSaniye(dockAltBas) < 0.4f ? 0.5f : 0.0f;
      if (dockSaniye(dockAltBas) > 1.0f) {
        vRef = 0; motorDur(); modAyarla(BOS);
        dockGec(DK_BITTI);
        outf("dock: YERLESTI, sarj geliyor, motorlar durdu (toplam %.1f s)\n", dockSaniye(dockBas));
        return true;
      }
      break;
    default: break;
  }
  return false;
}

float ivmeAci() {
  return atan2f(A.fSg * acc[(int)A.fAx], A.upSg * acc[(int)A.upAx]);
}

// eksen ogrenme
float eksA0[3], eksA1[3], eksInt[3], eksBias[3];
uint16_t eksSakin = 0; bool eksBitti = false;   // yatirma beklemesi: 15 dereceden cok donup 0,5 s sakin kalinca biter
// sifir
float sifirTop = 0; uint16_t sifirN = 0;

// motor testi: gerilim basamaklari
const float MT_V[] = {0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 0.0, -3.0, 0.0};
const uint16_t MT_MS[] = {1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1500, 1500, 1500};
const int MT_N = sizeof(MT_V) / sizeof(MT_V[0]);

void yardim() {
  outf("\n--- Komutlar ---\n"
       "x / bosluk  : motorlari durdur          ?        : bu liste\n"
       "test        : 10 s sensor raporu        durum    : ayarlar\n"
       "eksen       : MPU yonunu ogren          kal      : jiro sifiri (robot hareketsiz)\n"
       "yon         : teker yonu testi (havada) ters sol|sag : motor yonunu cevir\n"
       "sifir       : denge noktasini kaydet    denge    : dengeyi baslat\n"
       "motor       : motor tanima testi (teker havada, ~15 s)\n"
       "dusme       : motorsuz dusme kaydi (dik tut, birak)\n");
  outf("k k1 k2 k3 k4 : kazanclar   kyaw v : jiro yon tutma V/rad   kyawd v : donus sonumu   pert V : uyarim\n"
       "dn derece   : denge noktasini elle ayarla (one kaciyorsa azalt, geriye kaciyorsa artir)\n"
       "hiz v       : hedef teker hizi rad/s (denge sirasinda)\n"
       "vbus V | vdrop V | vmax V | olu Vsol Vsag | tau s : guc/motor/filtre ayarlari\n"
       "pil         : pil gerilimi              pil V    : olcumu multimetredeki degere gore duzelt\n"
       "dock        : istasyona otonom yerles (DENGE'de, istasyona ~30 cm)   dock dur : iptal   dock ? : durum\n"
       "dockayar a u y s : tarama acisi (derece), uzak/yakin/son yaklasma hizi (rad/s)\n"
       "ag          : bagli oldugu ag            ag robot|oto : kendi agina gec / bilinen aglari ara\n"
       "log 0|1|2   : seri kayit kapali / 200 Hz / 100 Hz      fabrika : varsayilanlara don\n\n");
}

void durumYaz() {
  const char *ad = "XYZ";
  outf("\n--- Durum ---\nmod=%d  MPU=%s  pil=%.2f V (pin %.3f V)  opto=%d\n", mod, mpuVar ? "var" : "YOK",
       pilVolt(), pilPinV, digitalRead(PIN_OPTO));
  outf("calisma suresi %.1f s   son yeniden baslama: %s\n", millis() / 1000.0f, resetNedeni());
  outf("eksen: %s  yukari=%c%c  egim(jiro)=%c%c  ileri(ivme)=%c%c\n", A.eksenTamam ? "OGRENILDI" : "OGRENILMEDI ('eksen')",
       A.upSg > 0 ? '+' : '-', ad[A.upAx], A.pSg > 0 ? '+' : '-', ad[A.pAx], A.fSg > 0 ? '+' : '-', ad[A.fAx]);
  outf("jiro sifiri: %.1f %.1f %.1f   denge noktasi: %.2f derece\n", A.gBias[0], A.gBias[1], A.gBias[2], A.theta0 * RAD_TO_DEG);
  outf("k: %.2f %.3f %.3f %.3f   kyaw=%.2f   pert=%.2f V   hiz=%.2f rad/s\n", A.k[0], A.k[1], A.k[2], A.k[3], A.kyaw, pertA, vRef);
  outf("vbus=%.1f V  vdrop=%.1f V  vmax=%.1f V  olu=%.2f/%.2f V  tau=%.2f s  ters=%d/%d\n",
       A.vbus, A.vdrop, A.vmax, A.vdz[0], A.vdz[1], A.tauF, A.ters[0], A.ters[1]);
  outf("su an: egim=%.2f derece  enkoder sayac L=%lu R=%lu  mesafe=%.1f cm  log=%d (kayip %lu)\n",
       th * RAD_TO_DEG, (unsigned long)encN[0], (unsigned long)encN[1], mesafeCm, logMod, (unsigned long)logKayip);
#if BT_KULLAN
  outf("bluetooth: %s, %s (ad 'DengeRobotu', MAC %s, BT kayip %lu)\n", btBasladi ? "calisiyor" : "BASLATILAMADI",
       SerialBT.hasClient() ? "BAGLI" : "bagli degil", SerialBT.getBtAddressString().c_str(), (unsigned long)btKayip);
#endif
#if WIFI_KULLAN
  outf("wifi: ag '%s' (%s) %s, IP %s, sinyal %d dBm, bilgisayar %s, kayip %lu\n", agAdi(), agTurAdi(),
       agHazir() ? "BAGLI" : "bagli degil", agIP().toString().c_str(), agTur == AG_ROBOT ? 0 : (int)WiFi.RSSI(),
       uzBagli ? "BAGLI" : "bagli degil", (unsigned long)uzKayip);
#endif
  outf("\n");
}

// ----------------------------------------------------------------- komutlar
void komut(char *s) {
  while (*s == ' ') s++;
  if (!*s) return;
  char ad[16] = {0};
  float a[4] = {NAN, NAN, NAN, NAN};
  char kelime[16] = {0};
  int n = sscanf(s, "%15s %f %f %f %f", ad, &a[0], &a[1], &a[2], &a[3]);
  sscanf(s, "%*s %15s", kelime);
  int sayi = n - 1;
  String c(ad); c.toLowerCase();

  if (c == "x" || c == "dur") { dockIptal("dur komutu"); motorDur(); modAyarla(BOS); outf("DUR\n"); return; }
  if (c == "dock") {
    String k(kelime); k.toLowerCase();
    if (k == "dur") { dockIptal("kullanici"); return; }
    if (k == "?") { outf("dock: %s  mesafe=%.1f cm  opto=%d  yon=%.1f/%.1f derece  deneme=%d\n", dockAd(dockDurum), mesafeCm,
                         digitalRead(PIN_OPTO), yawAci * RAD_TO_DEG, yawHedef * RAD_TO_DEG, dockDeneme); return; }
    dockBaslat(); return;
  }
  if (c == "dockayar") {   // dockayar <taraAci derece> <uzakHiz> <yakinHiz> <sonHiz>   (hizlar rad/s; 1 rad/s = 3.25 cm/s)
    if (sayi >= 1) DA.taraAci = constrain(a[0], 10.0f, 90.0f);
    if (sayi >= 2) DA.uzakHiz = constrain(a[1], 0.3f, 6.0f);
    if (sayi >= 3) DA.yakinHiz = constrain(a[2], 0.3f, 6.0f);
    if (sayi >= 4) DA.sonHiz = constrain(a[3], 0.3f, 6.0f);
    outf("dock ayar: tara=%.0f derece  hiz uzak/yakin/son=%.1f/%.1f/%.1f rad/s\n", DA.taraAci, DA.uzakHiz, DA.yakinHiz, DA.sonHiz); return;
  }
  if (c == "?" || c == "yardim") { yardim(); return; }
  if (c == "durum") { durumYaz(); return; }
  if (c == "log") { logMod = sayi >= 1 ? (int)a[0] : 1; if (logMod)
      outf("H,t,mod,th,dth,psiL,psiR,wL,wR,vL,vR,thacc,mesafe,dongu\n"); return; }
  if (c == "fabrika") { varsayilan(); ayarYaz(); outf("Varsayilan ayarlar yuklendi (eksen ve sifir yeniden yapilmali)\n"); return; }
  if (c == "k") {
    if (sayi == 4) { for (int i = 0; i < 4; i++) A.k[i] = a[i]; ayarYaz(); }
    outf("k = %.2f %.3f %.3f %.3f\n", A.k[0], A.k[1], A.k[2], A.k[3]); return;
  }
  if (c == "kyaw" && sayi >= 1) { A.kyaw = a[0]; ayarYaz(); outf("kyaw=%.2f V/rad (jiro yon tutma)\n", A.kyaw); return; }
  if (c == "kyawd" && sayi >= 1) { kyawD = a[0]; outf("kyawd=%.2f V/(rad/s)\n", kyawD); return; }
  if (c == "dn") {   // denge noktasi (derece), dogrudan
    if (sayi >= 1) { A.theta0 = a[0] * DEG_TO_RAD; ayarYaz(); }
    outf("denge noktasi %.2f derece\n", A.theta0 * RAD_TO_DEG); return;
  }
  if (c == "pert" && sayi >= 1) { pertA = fabsf(a[0]); outf("uyarim %.2f V\n", pertA); return; }
  if (c == "hiz" && sayi >= 1) { vRef = a[0]; outf("hedef teker hizi %.2f rad/s (%.1f cm/s)\n", vRef, vRef * 3.25f); return; }
  if (c == "vbus" && sayi >= 1) { A.vbus = a[0]; ayarYaz(); outf("vbus=%.2f\n", A.vbus); return; }
  if (c == "pil") {   // pil: oku | pil 12.34: multimetredeki degere gore katsayiyi ayarla | pil 0: 11.0'a don
    if (sayi >= 1 && a[0] == 0) { pilKat = 11.0f; nvs.putFloat("pilkat", pilKat); }
    else if (sayi >= 1) {
      float kat = pilPinV > 0.3f ? a[0] / pilPinV : 0;
      if (kat > 9.0f && kat < 13.0f) { pilKat = kat; nvs.putFloat("pilkat", pilKat); }
      else outf("HATA: pin %.3f V, katsayi %.2f cikiyor (9-13 olmali). Degisiklik yapilmadi, baglantiyi kontrol et.\n", pilPinV, kat);
    }
    outf("pil=%.2f V  pin=%.3f V  katsayi=%.3f\n", pilVolt(), pilPinV, pilKat); return;
  }
  if (c == "vdrop" && sayi >= 1) { A.vdrop = a[0]; ayarYaz(); outf("vdrop=%.2f\n", A.vdrop); return; }
  if (c == "vmax" && sayi >= 1) { A.vmax = constrain(a[0], 1.0f, 10.0f); ayarYaz(); outf("vmax=%.2f\n", A.vmax); return; }
  if (c == "olu" && sayi >= 1) { A.vdz[0] = a[0]; A.vdz[1] = sayi >= 2 ? a[1] : a[0]; ayarYaz();
    outf("olu bolge %.2f / %.2f V\n", A.vdz[0], A.vdz[1]); return; }
  if (c == "tau" && sayi >= 1) { A.tauF = constrain(a[0], 0.05f, 5.0f); ayarYaz(); outf("tau=%.2f s\n", A.tauF); return; }
  if (c == "ters") {
    String k(kelime); k.toLowerCase();
    int t = k == "sol" ? 0 : (k == "sag" ? 1 : -1);
    if (t < 0) { outf("kullanim: ters sol | ters sag\n"); return; }
    A.ters[t] ^= 1; ayarYaz(); outf("%s motor yonu %s\n", t ? "sag" : "sol", A.ters[t] ? "ters" : "normal"); return;
  }
  if (c == "kal") {
    motorDur(); modAyarla(BOS); outf("Jiro sifiri: robotu KIPIRDATMA (1 s)...\n");
    float top[3] = {0, 0, 0}; int say = 0;
    for (int i = 0; i < 200; i++) { if (mpuOku()) { for (int j = 0; j < 3; j++) top[j] += ham[4 + j]; say++; } delay(5); }
    if (say > 150) { for (int j = 0; j < 3; j++) A.gBias[j] = top[j] / say; ayarYaz(); outf("tamam: %.1f %.1f %.1f\n", A.gBias[0], A.gBias[1], A.gBias[2]); }
    else outf("MPU okunamadi\n");
    sonDongu = micros();
    return;
  }
  if (c == "i2c") {   // tani: hattaki butun adresleri tara (motorlar kapali)
    motorDur(); modAyarla(BOS);
    const uint32_t hizlar[2] = {100000, 400000};
    for (int h = 0; h < 2; h++) {
      Wire.setClock(hizlar[h]); int bulunan = 0;
      for (uint8_t adr = 0x08; adr < 0x78; adr++) {
        Wire.beginTransmission(adr);
        if (Wire.endTransmission() != 0) continue;
        bulunan++;
        outf("I2C %lu kHz: 0x%02X yanit verdi\n", (unsigned long)(hizlar[h] / 1000), adr);
      }
      outf("I2C %lu kHz: %d cihaz\n", (unsigned long)(hizlar[h] / 1000), bulunan);
    }
    Wire.setClock(400000);
    outf("I2C tarama bitti\n"); sonDongu = micros();
    return;
  }
#if WIFI_KULLAN
  if (c == "ag") {
    String k(kelime); k.toLowerCase();
    if (k == "robot") { agZorla = true; outf("Robot kendi agina geciyor: '%s' (192.168.4.1). Geri donmek icin 'ag oto'.\n", ROBOT_AG_AD); return; }
    if (k == "oto") { agZorla = false; if (agTur == AG_ROBOT) agTur = AG_YOK; outf("Bilinen aglar araniyor\n"); return; }
    outf("ag: '%s' (%s)  IP %s   hotspot ayari: %s\n", agAdi(), agTurAdi(), agIP().toString().c_str(), strlen(HOTSPOT_AD) ? "dolu" : "BOS (hotspot_ayar.h)");
    return;
  }
#endif
  if (c == "pinler") {   // tani: bos pinler disaridan 3V3'e mi, GND'ye mi cekili (motorlar kapali)
    motorDur(); modAyarla(BOS);
    for (int p : {16, 17, 4, 5, 13, 15, 23}) {
      pinMode(p, INPUT_PULLDOWN); delay(3); int a = digitalRead(p);
      pinMode(p, INPUT_PULLUP);   delay(3); int b = digitalRead(p);
      pinMode(p, p == PIN_OPTO ? INPUT_PULLDOWN : INPUT);
      outf("GPIO%d: %s\n", p, a && b ? "3V3" : (!a && !b ? "GND" : "bosta"));
    }
    sonDongu = micros(); return;
  }
  if (c == "enkdb") { if (sayi >= 1) encDbUs = (uint32_t)constrain(a[0], 50.0f, 3000.0f);
    outf("enkoder kararlilik suresi %lu us\n", (unsigned long)encDbUs); return; }
  if (c == "enk") {   // tani: enk sol|sag V  -> 1 s motoru surer, ham kenar zamanlarini yazar (teker HAVADA)
    String k(kelime); k.toLowerCase();
    int t = k == "sag" ? 1 : 0;
    float v = 4.0f, vv, ss = 1.0f;   // 3. sayi: sure (s); V=0 ile teker elle cevrilerek ham kayit alinir
    int nn = sscanf(s, "%*s %*s %f %f", &vv, &ss);
    if (nn >= 1 && vv >= -7.5f && vv <= 7.5f) v = vv;
    uint32_t sureMs = (uint32_t)(constrain(nn >= 2 ? ss : 1.0f, 0.2f, 15.0f) * 1000.0f);
    modAyarla(BOS); motorDur();
    uint32_t n0 = encN[t];
    hamSay = 0; hamTaraf = t;
    if (v != 0.0f) motorV(t, v, false);
    delay(sureMs);
    encBekleyen(micros());
    hamTaraf = -1;
    motorDur();
    outf("ENK taraf=%s V=%.1f ham=%d suzulmus=%lu\n", t ? "sag" : "sol", v, hamSay, (unsigned long)(encN[t] - n0));
    for (int j = 1; j < hamSay; j++) outf("E,%lu,%d\n", (unsigned long)(hamT[j] - hamT[j - 1]), hamL[j]);
    outf("ENK bitti\n");
    sonDongu = micros();
    return;
  }
  if (c == "yon") { modAyarla(YON_TEST); outf("Tekerler HAVADA olmali. Once SOL, sonra SAG teker ILERI (HC-SR04 yonune) donmeli.\n"); return; }
  if (c == "motor") { modAyarla(MOTOR_TEST); outf("Motor testi: tekerler HAVADA, ~15 s. Durdurmak icin bosluk.\n"); return; }
  if (c == "test") { motorDur(); modAyarla(TEST); outf("10 s sensor raporu. Tekerleri elle cevir, robotu egip dogrult, elini HC-SR04'e yaklastir.\n"); return; }
  if (!mpuVar) { outf("MPU yok: once baglantiyi duzelt (SDA21, SCL22, 3V3, GND)\n"); return; }
  if (c == "eksen") {
    motorDur(); modAyarla(EKSEN);
    for (int j = 0; j < 3; j++) { eksA0[j] = 0; eksA1[j] = 0; eksInt[j] = 0; eksBias[j] = 0; }
    outf("Robotu DIK tut ve 1 s KIPIRDATMA...\n"); return;
  }
  if (!A.eksenTamam) { outf("Once 'eksen' komutunu calistir.\n"); return; }
  if (c == "sifir") { motorDur(); modAyarla(SIFIR); sifirTop = 0; sifirN = 0; outf("Robotu denge noktasinda tut, 1 s kimildatma...\n"); return; }
  if (c == "denge" || c == "b") { motorDur(); modAyarla(DENGE_BEKLE); outf("Robotu dik tut; 0,3 s sonra motorlar devreye girer. Sonra yavasca birak.\n"); return; }
  if (c == "dusme") { motorDur(); modAyarla(DUSME_BEKLE); if (!logMod) outf("UYARI: log kapali; 'log 1' ile kaydet\n");
    outf("Robotu denge noktasinda tut; 'TUT' mesajindan sonra birak, kendi dussun.\n"); return; }
  outf("bilinmeyen komut: %s  ('?' yaz)\n", s);
}

char satir[2][64]; int satirN[2] = {0, 0};
void karakterIsle(char ch, int k) {
  if (ch == ' ' && satirN[k] == 0) { motorDur(); if (mod != BOS) { modAyarla(BOS); outf("DUR\n"); } return; }
  if (ch == '\n' || ch == '\r') {
    if (satirN[k]) { satir[k][satirN[k]] = 0; komut(satir[k]); satirN[k] = 0; }
  } else if (satirN[k] < 63) satir[k][satirN[k]++] = ch;
}
void girdiIsle(Stream &st, int k) {
  while (st.available()) karakterIsle(st.read(), k);
}

// ----------------------------------------------------------------- 200 Hz adim
void logYaz(uint32_t dongu) {
  if (!logMod || (logMod == 2 && (adim & 1))) return;
  char b[160];
  int n = snprintf(b, sizeof(b), "D,%lu,%d,%.5f,%.4f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.4f,%.1f,%lu\n",
                   (unsigned long)millis(), mod, th, dth, psi[0], psi[1], w[0], w[1], vUyg[0], vUyg[1], thAcc, mesafeCm,
                   (unsigned long)dongu);
#if BT_KULLAN
  if (SerialBT.hasClient()) {             // kablosuz kayitta kayip sayaci BT'ninkidir
    if (Serial.availableForWrite() >= n) Serial.write((const uint8_t *)b, n);
    if (!btYaz((const uint8_t *)b, n)) logKayip++;
    return;
  }
#endif
#if WIFI_KULLAN
  if (uzBagli) {                          // kablosuz kayitta kayip sayaci Wi-Fi'inkidir
    if (Serial.availableForWrite() >= n) Serial.write((const uint8_t *)b, n);
    if (!uzYaz((const uint8_t *)b, n)) logKayip++;
    return;
  }
#endif
  if (Serial.availableForWrite() >= n) Serial.write((const uint8_t *)b, n);
  else logKayip++;
}

void adimCalis(uint32_t simdi) {
  adim++;
  uint32_t t0 = micros();
  bool ok = mpuOku();
  if (!ok) {
    if (++i2cHata > 10 && mod != BOS && mod != HATA) { motorDur(); modAyarla(HATA); outf("HATA: MPU okunamiyor, motorlar durdu\n"); }
  } else i2cHata = 0;

  // egim: tamamlayici filtre
  dth = A.pSg * gyr[(int)A.pAx];
  thAcc = ivmeAci() - A.theta0;
  float alfa = A.tauF / (A.tauF + DT);
  thetaAbs = alfa * (thetaAbs + dth * DT) + (1 - alfa) * (thAcc + A.theta0);
  th = thetaAbs - A.theta0;
  gz = A.upSg * gyr[(int)A.upAx];
  enkoderGuncelle(simdi);
  mesafeIsle(simdi);

  uint32_t gecen = adim - modBas;   // bu moddaki adim sayisi
  switch (mod) {
    case BOS: case HATA: motorDur(); break;

    case TEST:
      motorDur();
      if (gecen % 50 == 0)
        outf("egim %6.2f°  ivme %6.2f°  jiro %6.1f°/s | enkoder L %5lu R %5lu | mesafe %5.1f cm | pil %5.2f V | opto %d | dongu %lu us\n",
             th * RAD_TO_DEG, thAcc * RAD_TO_DEG, dth * RAD_TO_DEG, (unsigned long)encN[0], (unsigned long)encN[1], mesafeCm,
             pilVolt(), digitalRead(PIN_OPTO), (unsigned long)sonDongu);
      if (gecen >= 2000) { modAyarla(BOS); outf("test bitti\n"); }
      break;

    case EKSEN: {
      motorDur();
      if (gecen < 200) {   // 1 s: hareketsiz, ivme ve jiro sifiri
        for (int j = 0; j < 3; j++) { eksA0[j] += acc[j] / 200; eksBias[j] += ham[4 + j] / 200.0f; }
        if (gecen == 199) outf(">>> SIMDI robotu yavasca ONE (HC-SR04 tarafina) yatir, on kalkan yere degsin (40 s icinde) <<<\n");
        for (int j = 0; j < 3; j++) eksA1[j] = acc[j];
        eksSakin = 0; eksBitti = false;
      } else if (!eksBitti && gecen < 8200) {   // en cok 40 s: yatirilmasini bekle
        float hiz = 0, donus = 0;
        for (int j = 0; j < 3; j++) {
          float g = (ham[4 + j] - eksBias[j]) / 65.5f;   // derece/s
          eksInt[j] += g * DEG_TO_RAD * DT;
          eksA1[j] += 0.05f * (acc[j] - eksA1[j]);       // son durus (~0,1 s suzgec)
          hiz = fmaxf(hiz, fabsf(g)); donus = fmaxf(donus, fabsf(eksInt[j]) * RAD_TO_DEG);
        }
        if (donus > 15 && hiz < 3) eksSakin++; else eksSakin = 0;
        if (eksSakin >= 100) eksBitti = true;
      } else {
        int up = 0;
        for (int j = 1; j < 3; j++) if (fabsf(eksA0[j]) > fabsf(eksA0[up])) up = j;
        int p = -1;
        for (int j = 0; j < 3; j++) if (j != up && (p < 0 || fabsf(eksInt[j]) > fabsf(eksInt[p]))) p = j;
        int f = 3 - up - p;
        float don = fabsf(eksInt[p]) * RAD_TO_DEG;
        if (don < 8) { outf("HATA: yeterince yatirilmadi (%.1f derece). Tekrar 'eksen'.\n", don); modAyarla(BOS); break; }
        int8_t upSg = eksA0[up] > 0 ? 1 : -1;
        int8_t pSg = eksInt[p] > 0 ? 1 : -1;
        float d = atan2f(eksA1[f], upSg * eksA1[up]) - atan2f(eksA0[f], upSg * eksA0[up]);
        int8_t fSg = d > 0 ? 1 : -1;
        A.upAx = up; A.upSg = upSg; A.pAx = p; A.pSg = pSg; A.fAx = f; A.fSg = fSg; A.eksenTamam = 1;
        for (int j = 0; j < 3; j++) A.gBias[j] = eksBias[j];
        A.theta0 = atan2f(fSg * eksA0[f], upSg * eksA0[up]);   // kaba sifir: 'sifir' ile duzelt
        thetaAbs = ivmeAci();
        ayarYaz();
        const char *ad = "XYZ";
        outf("Eksen tamam: yukari %c%c, egim jiro %c%c, ileri ivme %c%c. Jiro donusu %.1f°, ivme donusu %.1f°%s\n",
             upSg > 0 ? '+' : '-', ad[up], pSg > 0 ? '+' : '-', ad[p], fSg > 0 ? '+' : '-', ad[f], don, fabsf(d) * RAD_TO_DEG,
             fabsf(fabsf(d) * RAD_TO_DEG - don) > 0.4f * don ? "  (UYUSMUYOR: tekrar dene)" : "");
        outf("Simdi 'sifir' ile denge noktasini kaydet.\n");
        modAyarla(BOS);
      }
      break;
    }

    case SIFIR:
      motorDur();
      if (gecen > 40) { sifirTop += thetaAbs; sifirN++; }
      if (gecen >= 240) {
        A.theta0 = sifirTop / sifirN; ayarYaz();
        outf("Denge noktasi %.2f derece olarak kaydedildi\n", A.theta0 * RAD_TO_DEG);
        modAyarla(BOS);
      }
      break;

    case YON_TEST: {
      float v = 0; int t = -1;
      if (gecen < 300) { t = 0; v = 3.0f; }
      else if (gecen < 400) t = -1;
      else if (gecen < 700) { t = 1; v = 3.0f; }
      motorV(0, t == 0 ? v : 0, false); motorV(1, t == 1 ? v : 0, false);
      if (gecen == 1) outf("SOL teker donuyor...\n");
      if (gecen == 400) outf("SAG teker donuyor...\n");
      if (gecen >= 700) { motorDur(); modAyarla(BOS);
        outf("Bitti. Ileri donmeyen taraf icin 'ters sol' / 'ters sag'. Sayac: L %lu R %lu (ikisi de artmali)\n",
             (unsigned long)encN[0], (unsigned long)encN[1]); }
      break;
    }

    case MOTOR_TEST: {
      uint32_t ms = gecen * 5, top = 0; int i = 0;
      while (i < MT_N && ms >= top + MT_MS[i]) top += MT_MS[i++];
      if (i >= MT_N) { motorDur(); modAyarla(BOS); outf("motor testi bitti\n"); break; }
      motorV(0, MT_V[i], false); motorV(1, MT_V[i], false);
      if (ms == top) outf("  %.1f V\n", MT_V[i]);
      break;
    }

    case DUSME_BEKLE:
      motorDur();
      if (fabsf(th) < 2.0f * DEG_TO_RAD && fabsf(dth) < 0.3f) bekleSay++; else bekleSay = 0;
      if (bekleSay == 60) { outf("TUT -> simdi birak\n"); modAyarla(DUSME); }
      break;

    case DUSME:
      motorDur();
      if (fabsf(th) > DEVRILME + 0.1f || gecen > 600) { outf("dusus kaydedildi (%.2f s). Yine 'dusme' ile tekrarla (3-5 kez).\n", gecen * DT); modAyarla(BOS); }
      break;

    case DENGE_BEKLE:
      motorDur();
      if (fabsf(th) < BASLAMA && fabsf(dth) < 0.5f) bekleSay++; else bekleSay = 0;
      if (bekleSay >= 60) {
        psiRef[0] = psi[0]; psiRef[1] = psi[1]; xRef = 0; yawAci = 0; yawHedef = 0; vRef = 0;
        modAyarla(DENGE); outf("DENGE basladi\n");
      }
      break;

    case DENGE: {
      if (fabsf(th) > DEVRILME) { dockIptal("devrildi"); motorDur(); modAyarla(DENGE_BEKLE); outf("devrildi -> motorlar kesildi. Tekrar dik tut.\n"); break; }
      if (dockAdim()) break;   // istasyona yerlesme vRef/yawHedef'i surer; yerlesince motorlari keser
      float pL = psi[0] - psiRef[0], pR = psi[1] - psiRef[1];
      float phi = 0.5f * (pL + pR) + th;
      float dphi = 0.5f * (w[0] + w[1]) + dth;
      xRef += vRef * DT;
      if (pertA > 0 && adim >= pertSonraki) { pertV = (esp_random() & 1) ? pertA : -pertA; pertSonraki = adim + 4 + esp_random() % 36; }
      if (pertA == 0) pertV = 0;
      float V = A.k[0] * th + A.k[1] * dth + A.k[2] * (phi - xRef) + A.k[3] * (dphi - vRef) + pertV;
      // yon tutma: robot sola donerse (yawAci > 0) sol teker hizlanir (Vt > 0) ve robot saga geri doner
      yawAci += gz * DT;
      float Vt = A.kyaw * (yawAci - yawHedef) + kyawD * gz;
      Vt = constrain(Vt, -1.5f, 1.5f);
      motorV(0, V + Vt, true);
      motorV(1, V - Vt, true);
      break;
    }
  }
  sonDongu = micros() - t0;
  logYaz(sonDongu);
}

// ----------------------------------------------------------------- kablosuz kod yukleme (kablosuz_yukle.py)
// Yalnizca mod BOS/HATA iken islenir: denge sirasinda yukleme kabul edilmez. Parola (digest) ve MD5 zorunlu.
// Yeni yazilim ilk acilista "denemede"dir: Wi-Fi'a baglanip 10 s calisirsa onaylanir; cokerse ya da 90 s
// icinde baglanamazsa kart kendiliginden bir onceki yazilima doner.
#if WIFI_KULLAN
extern "C" bool verifyRollbackLater() { return true; }   // onayi otaIsle() verir
WebServer otaSunucu(80);
bool otaAcik = false, otaIzin = false, otaDenemede = false;
String otaHata;

bool otaYetki() { return otaSunucu.authenticate("robot", OTA_SIFRE); }
void otaHam() {                 // dosya parca parca gelir
  HTTPRaw &r = otaSunucu.raw();
  if (r.status == RAW_START) {
    otaIzin = false; otaHata = "";
    if (!otaYetki()) return;
    motorDur(); modAyarla(BOS);
    String md5 = otaSunucu.header("X-MD5");
    if (md5.length() != 32) { otaHata = "MD5 eksik"; return; }
    if (!Update.begin(otaSunucu.clientContentLength())) { otaHata = Update.errorString(); return; }
    Update.setMD5(md5.c_str());
    otaIzin = true;
    outf("Kablosuz yukleme basladi (%u bayt), motorlar kapali\n", (unsigned)otaSunucu.clientContentLength());
  } else if (r.status == RAW_WRITE && otaIzin) {
    if (Update.write(r.buf, r.currentSize) != r.currentSize) { otaHata = Update.errorString(); Update.abort(); otaIzin = false; }
  } else if (r.status == RAW_END && otaIzin) {
    if (!Update.end()) { otaHata = Update.errorString(); otaIzin = false; }
  } else if (r.status == RAW_ABORTED && otaIzin) {
    Update.abort(); otaIzin = false; outf("Kablosuz yukleme yarida kesildi, eski yazilim duruyor\n");
  }
}
void otaBitti() {
  if (!otaYetki()) { otaIzin = false; otaSunucu.requestAuthentication(DIGEST_AUTH, "denge robotu"); return; }
  if (!otaIzin) { otaSunucu.send(500, "text/plain", "HATA: " + otaHata); outf("Kablosuz yukleme HATASI: %s\n", otaHata.c_str()); return; }
  otaIzin = false;
  otaSunucu.send(200, "text/plain", "tamam");
  outf("Kablosuz yukleme tamam, yeniden basliyor\n");
  delay(500);
  ESP.restart();
}
void otaSurum() {               // calisan yazilimin kimligi: "<elf sha256 ilk 8 bayt> <bolum> <onayli|denemede>"
  if (!otaYetki()) { otaSunucu.requestAuthentication(DIGEST_AUTH, "denge robotu"); return; }
  char b[64]; int n = 0;
  const uint8_t *s = esp_app_get_description()->app_elf_sha256;
  for (int i = 0; i < 8; i++) n += snprintf(b + n, sizeof(b) - n, "%02x", s[i]);
  snprintf(b + n, sizeof(b) - n, " %s %s", esp_ota_get_running_partition()->label, otaDenemede ? "denemede" : "onayli");
  otaSunucu.send(200, "text/plain", b);
}
void otaKur() {
  esp_ota_img_states_t d;
  otaDenemede = esp_ota_get_state_partition(esp_ota_get_running_partition(), &d) == ESP_OK && d == ESP_OTA_IMG_PENDING_VERIFY;
  if (otaDenemede) outf("Yeni yazilim denemede: Wi-Fi'a baglanirsa onaylanacak\n");
  static const char *basliklar[] = {"X-MD5"};
  otaSunucu.collectHeaders(basliklar, 1);
  otaSunucu.enableDelay(false);
  otaSunucu.on("/surum", HTTP_GET, otaSurum);
  otaSunucu.on("/yukle", HTTP_POST, otaBitti, otaHam);
}
void otaIsle() {                // loop'tan, yalnizca motorlar kapaliyken
  bool bagli = agHazir();
  if (bagli && !otaAcik) { otaSunucu.begin(); otaAcik = true; }
  if (otaDenemede) {
    if (bagli && millis() > 10000) { esp_ota_mark_app_valid_cancel_rollback(); otaDenemede = false; outf("Yeni yazilim onaylandi\n"); }
    else if (millis() > 90000) { outf("Yeni yazilim Wi-Fi'a baglanamadi, eskisine donuluyor\n"); delay(200); esp_ota_mark_app_invalid_rollback_and_reboot(); }
  }
  if (otaAcik) otaSunucu.handleClient();
}
#endif

// ----------------------------------------------------------------- kurulum
void setup() {
#ifdef OTA_BOZUK_DENEME
  abort();                      // yalnizca geri donus denemesi icin (derleme bayragi ile acilir)
#endif
  for (int p : {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmKur(); pwmYaz(0, 0); pwmYaz(1, 0);
  Serial.setTxBufferSize(8192);
  Serial.begin(BAUD);
#if BT_KULLAN
  SerialBT.enableSSP(false, false);         // PIN'siz eslesme (Just Works)
  btBasladi = SerialBT.begin("DengeRobotu");
  if (btBasladi) {
    // Windows 11 varsayilan taramada sinifi belirsiz (CoD=0) cihazlari gostermiyor: "bilgisayar" olarak tanit
    esp_bt_cod_t cod = {};
    cod.major = ESP_BT_COD_MAJOR_DEV_COMPUTER;
    cod.minor = 0;
    esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_MAJOR_MINOR);
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
  }
  xTaskCreatePinnedToCore(btGorev, "btGonder", 4096, NULL, 1, NULL, 0);
#endif
  delay(300);
  outf("\n\n=== Denge robotu test firmware ===\n");
  outf("yeniden baslama nedeni: %s\n", resetNedeni());
#if BT_KULLAN
  outf("Bluetooth: %s  MAC %s\n", btBasladi ? "BASLADI ('DengeRobotu')" : "BASLATILAMADI", SerialBT.getBtAddressString().c_str());
#endif
#if WIFI_KULLAN
  otaKur();
  WiFi.persistent(false);                // ag bilgisi her baglanista flash'a yazilmasin
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("dengerobotu");
  WiFi.setSleep(false);                  // guc tasarrufu gecikmeyi artirir
  WiFi.setAutoReconnect(false);          // yeniden baglanmayi agGorev yonetir
  xTaskCreatePinnedToCore(agGorev, "ag", 8192, NULL, 1, NULL, 0);
  outf("Wi-Fi: ev agi, hotspot, yoksa robotun kendi agi denenecek\n");
#endif
  nvs.begin("denge", false);
  ayarOku();

  pinMode(PIN_ENC_L, INPUT); pinMode(PIN_ENC_R, INPUT);
  encSeviye[0] = encHamLv[0] = digitalRead(PIN_ENC_L); encSeviye[1] = encHamLv[1] = digitalRead(PIN_ENC_R);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), encIsrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), encIsrR, CHANGE);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoIsr, CHANGE);
  pinMode(PIN_OPTO, INPUT_PULLDOWN);
  analogSetPinAttenuation(PIN_PIL, ADC_6db);   // 0,15-1,75 V araligi; pil 12,6 V -> pinde 1,15 V
  pilKat = nvs.getFloat("pilkat", 11.0f);
  pilOku(true);

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(5);
  mpuVar = mpuKur();
  if (!mpuVar) outf("!!! MPU6050 bulunamadi (0x68). SDA/SCL/3V3/GND ve AD0->GND kontrol et.\n");

  // acilista jiro sifiri: robot hareketsizse guncelle
  if (mpuVar) {
    float top[3] = {0, 0, 0}, kare[3] = {0, 0, 0}; int say = 0;
    for (int i = 0; i < 100; i++) {
      if (mpuOku()) for (int j = 0; j < 3; j++) { top[j] += ham[4 + j]; kare[j] += (float)ham[4 + j] * ham[4 + j]; }
      say++; delay(5);
    }
    float sapma = 0;
    for (int j = 0; j < 3; j++) sapma = fmaxf(sapma, sqrtf(fmaxf(kare[j] / say - sq(top[j] / say), 0)));
    if (sapma < 20) { for (int j = 0; j < 3; j++) A.gBias[j] = top[j] / say; outf("Jiro sifiri guncellendi (robot hareketsizdi)\n"); }
    else outf("Robot hareketliydi: kayitli jiro sifiri kullaniliyor\n");
    mpuOku();
    thetaAbs = ivmeAci();
  }
  outf("Pil: %.2f V (pin %.3f V)%s\n", pilVolt(), pilPinV, pilVolt() < 6.0f ? "  -> pil kapali ya da bolucu bagli degil" : "");
  if (!A.eksenTamam) outf(">>> Ilk is: 'test', sonra 'eksen', 'yon', 'sifir', 'denge'. Liste icin '?'\n");
  durumYaz();
  sonDongu = 0;
}

uint32_t sonrakiAdim = 0, sonPilOku = 0;
void loop() {
  uint32_t simdi = micros();
  if ((int32_t)(simdi - sonrakiAdim) >= 0) {
    if ((int32_t)(simdi - sonrakiAdim) > 20000 && mod == DENGE) { motorDur(); modAyarla(DENGE_BEKLE); outf("UYARI: dongu gecikti, motorlar kesildi\n"); }
    sonrakiAdim = ((int32_t)(simdi - sonrakiAdim) > (int32_t)DT_US) ? simdi + DT_US : sonrakiAdim + DT_US;
    adimCalis(simdi);
  }
  girdiIsle(Serial, 0);
#if BT_KULLAN
  girdiIsle(SerialBT, 1);
  // Bluetooth baglantisi koparsa (kablosuz calisirken acil dur yolu kalmaz) motorlari kes
  static bool btVardi = false;
  bool btVar = SerialBT.hasClient();
  if (btVardi && !btVar && mod != BOS) { motorDur(); modAyarla(BOS); outf("Bluetooth koptu -> motorlar durdu\n"); }
  if (btVar && !btVardi) outf("Bluetooth baglandi\n");
  btVardi = btVar;
#endif
#if WIFI_KULLAN
  for (int c; (c = uzOku()) >= 0;) karakterIsle((char)c, 1);
  // Wi-Fi baglantisi koparsa (kablosuz calisirken acil dur yolu kalmaz) motorlari kes
  static bool uzVardi = false, wfVardi = false;
  bool uzVar = uzBagli;
  if (uzVardi && !uzVar && mod != BOS) { motorDur(); modAyarla(BOS); outf("Wi-Fi baglantisi koptu -> motorlar durdu\n"); }
  if (uzVar && !uzVardi) outf("Bilgisayar Wi-Fi ile baglandi (calisma %.1f s, son yeniden baslama: %s)\n", millis() / 1000.0f, resetNedeni());
  uzVardi = uzVar;
  bool wfVar = agHazir();
  if (wfVar && !wfVardi) outf("Ag hazir: '%s' (%s)  IP %s  (dengerobotu.local, port 23)\n", agAdi(), agTurAdi(), agIP().toString().c_str());
  if (!wfVar && wfVardi) outf("Ag koptu, bilinen aglar araniyor...\n");
  wfVardi = wfVar;
  motorBos = mod == BOS || mod == HATA;
  if (motorBos) otaIsle();
#endif
  if (millis() - sonPilOku >= 20) { sonPilOku = millis(); pilOku(false); }
}
