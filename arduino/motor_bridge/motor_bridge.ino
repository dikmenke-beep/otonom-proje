// motor_bridge.ino  (v2 - pozitif voltaj + ayri yon bitleri)
// Arduino Uno + L298N : Raspberry Pi'den gelen voltaj ve yon komutlarini PWM + yon sinyaline cevirir.
// Hiz/konum hesabi, PID/PI ya da geri besleme YOKTUR. Sadece aktarim + guvenlik.
//
// ---------------- SERI PROTOKOL (115200 baud, satir sonu '\n') ----------------
//   <SagV>,<SolV>,<SwSag>,<SwSol>     ornek: 3.0,2.5,0,1
//     SagV  : SAG motorlarin voltaji [V], 0 veya pozitif
//     SolV  : SOL motorlarin voltaji [V], 0 veya pozitif
//     SwSag : SAG motorlarin yonu  (0 = normal/ileri, 1 = ters/geri)
//     SwSol : SOL motorlarin yonu  (0 = normal/ileri, 1 = ters/geri)
//   S          hemen durdur (voltajlar 0, yonler korunur)
//   D,<ms>     yon degisimi bekleme suresini ayarla (0..5000 ms), ornek: D,300
//   D?         mevcut bekleme suresini sor
//
// Bir kanalin Sw degeri degisince o kanal bekleme suresi boyunca durdurulur,
// sonra yeni yonde istenen voltaj uygulanir. Diger kanal bu sirada etkilenmez.
//
// Cevaplar:
//   OK,<pwmSag>,<pwmSol>,<SwSag>,<SwSol>   (o an UYGULANAN pwm 0..255 ve istenen yonler; bekleme sirasinda pwm 0)
//   D,<ms>   /   ERR   /   TIMEOUT   /   READY
// -------------------------------------------------------------------------------

// ---------------- AYARLAR (kendi donanimina gore guncelle) ----------------
const float V_SUPPLY = 8.06f;                   // L298N'e giren pil gerilimi [V] -> multimetreyle olc, buraya yaz
const float V_MAX    = 6.0f;                    // motorlara izin verilen en yuksek ortalama voltaj [V]
const unsigned long TIMEOUT_MS = 300;           // ROS kullanimi (node 50 ms aralikla gonderir). Elle Serial Monitor testi icin 5000 yap.
const unsigned long DIR_DELAY_DEFAULT_MS = 200; // yon degisimi bekleme suresi (calisirken D,<ms> ile degisir)
const bool INVERT_SAG = false;                  // kablolama yuzunden SAG motorlar ters donuyorsa true
const bool INVERT_SOL = false;                  // kablolama yuzunden SOL motorlar ters donuyorsa true

// Olcumler (14.12.2026, tekerlekler havada, pil 8.06 V):
//   Olu bolge: SAG 2.75 V (~87 PWM), SOL 2.75 V (~87 PWM) altinda motorlar donmuyor.
//   Yon testleri: 4 tekerlek ileri/geri dogru, INVERT gerekmiyor. A kanali = SAG dogrulandi.
//   Yerde esik daha yuksek cikabilir (zemin surtunmesi).

// Pinler (14.12 kablo kontrolu sonrasi, EN kablolari PWM pinlerine tasindi):
//   L298N   kablo        Arduino
//   ENA     beyaz    ->  6  (PWM)
//   IN1     gri      ->  8
//   IN2     mor      ->  13
//   IN3     kahve    ->  12
//   IN4     lacivert ->  7
//   ENB     yesil    ->  5  (PWM)
// SAG motorlar (SagV, SwSag) = L298N A kanali
const uint8_t PIN_SAG_EN  = 6;
const uint8_t PIN_SAG_IN1 = 8;
const uint8_t PIN_SAG_IN2 = 13;
// SOL motorlar (SolV, SwSol) = L298N B kanali
const uint8_t PIN_SOL_EN  = 5;
const uint8_t PIN_SOL_IN1 = 12;
const uint8_t PIN_SOL_IN2 = 7;
// --------------------------------------------------------------------------

struct Kanal {
  uint8_t en, inA, inB;
  bool invert;
  float v;                 // istenen voltaj (>= 0)
  uint8_t yon;             // uygulanan yon (0/1)
  uint8_t yonIstek;        // istenen yon (0/1)
  bool bekliyor;           // yon degisimi beklemesinde mi
  unsigned long beklemeBas;
  int pwm;                 // o an uygulanan pwm
};

Kanal sag = {PIN_SAG_EN, PIN_SAG_IN1, PIN_SAG_IN2, INVERT_SAG, 0, 0, 0, false, 0, 0};
Kanal sol = {PIN_SOL_EN, PIN_SOL_IN1, PIN_SOL_IN2, INVERT_SOL, 0, 0, 0, false, 0, 0};

unsigned long dirDelayMs = DIR_DELAY_DEFAULT_MS;
char buf[48];
uint8_t len = 0;
bool dropping = false;
unsigned long lastCmdMs = 0;
bool timedOut = true;

// Kanalin pinlerini mevcut duruma gore sur.
void uygula(Kanal& k) {
  if (k.bekliyor || k.v <= 0.0f) {
    digitalWrite(k.inA, LOW);
    digitalWrite(k.inB, LOW);
    analogWrite(k.en, 0);
    k.pwm = 0;
    return;
  }
  long p = lroundf(255.0f * k.v / V_SUPPLY);   // PWM = round(255 * V / V_besleme)
  if (p > 255) p = 255;
  bool ters = (k.yon == 1) != k.invert;
  digitalWrite(k.inA, ters ? LOW : HIGH);
  digitalWrite(k.inB, ters ? HIGH : LOW);
  analogWrite(k.en, (int)p);
  k.pwm = (int)p;
}

// Yeni komutu kanala ver.
void ayarla(Kanal& k, float v, uint8_t sw) {
  if (v > V_MAX) v = V_MAX;
  k.v = v;
  if (sw != k.yonIstek) {          // yon istegi degisti
    k.yonIstek = sw;
    if (dirDelayMs == 0) {
      k.yon = sw;
      k.bekliyor = false;
    } else {                       // once dur, bekleme bitince yeni yone gec
      k.bekliyor = true;
      k.beklemeBas = millis();
    }
  }
  uygula(k);
}

// Bekleme suresi doldu mu?
void kontrol(Kanal& k) {
  if (k.bekliyor && millis() - k.beklemeBas >= dirDelayMs) {
    k.bekliyor = false;
    k.yon = k.yonIstek;
    uygula(k);
  }
}

void durdur() {
  sag.v = 0; sol.v = 0;
  uygula(sag); uygula(sol);
}

void cevapOK() {
  Serial.print(F("OK,"));
  Serial.print(sag.pwm); Serial.print(',');
  Serial.print(sol.pwm); Serial.print(',');
  Serial.print(sag.yonIstek); Serial.print(',');
  Serial.println(sol.yonIstek);
}

// Voltaj oku: sayi olmali ve >= 0.
bool sayiOku(const char*& p, float& out, char bitis) {
  char* end;
  double d = strtod(p, &end);
  if (end == p || *end != bitis || isnan(d) || d < 0.0) return false;
  out = (float)d;
  p = end + 1;
  return true;
}

// Yon biti oku: tam olarak '0' veya '1'.
bool bitOku(const char*& p, uint8_t& out, char bitis) {
  if ((p[0] != '0' && p[0] != '1') || p[1] != bitis) return false;
  out = (uint8_t)(p[0] - '0');
  p += 2;
  return true;
}

void satirIsle(const char* line) {
  // Durdur
  if (line[0] == 'S' && line[1] == '\0') {
    durdur();
    lastCmdMs = millis(); timedOut = false;
    cevapOK();
    return;
  }
  // Bekleme suresi
  if (line[0] == 'D') {
    if (line[1] == '?' && line[2] == '\0') {
      Serial.print(F("D,")); Serial.println(dirDelayMs);
      return;
    }
    if (line[1] == ',') {
      char* end;
      long ms = strtol(line + 2, &end, 10);
      if (end != line + 2 && *end == '\0' && ms >= 0 && ms <= 5000) {
        dirDelayMs = (unsigned long)ms;
        Serial.print(F("D,")); Serial.println(dirDelayMs);
        return;
      }
    }
    Serial.println(F("ERR"));
    return;
  }
  // SagV,SolV,SwSag,SwSol
  const char* p = line;
  float vSag, vSol;
  uint8_t swSag, swSol;
  if (!sayiOku(p, vSag, ',') || !sayiOku(p, vSol, ',') ||
      !bitOku(p, swSag, ',') || !bitOku(p, swSol, '\0')) {
    durdur();                      // hatali veri (negatif voltaj dahil) -> guvenli durum
    Serial.println(F("ERR"));
    return;
  }
  ayarla(sag, vSag, swSag);
  ayarla(sol, vSol, swSol);
  lastCmdMs = millis(); timedOut = false;
  cevapOK();
}

void setup() {
  pinMode(PIN_SAG_EN, OUTPUT); pinMode(PIN_SAG_IN1, OUTPUT); pinMode(PIN_SAG_IN2, OUTPUT);
  pinMode(PIN_SOL_EN, OUTPUT); pinMode(PIN_SOL_IN1, OUTPUT); pinMode(PIN_SOL_IN2, OUTPUT);
  durdur();
  Serial.begin(115200);
  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (!dropping && len > 0) { buf[len] = '\0'; satirIsle(buf); }
      len = 0; dropping = false;
    } else if (!dropping) {
      if (len < sizeof(buf) - 1) buf[len++] = c;
      else { len = 0; dropping = true; durdur(); Serial.println(F("ERR")); }
    }
  }

  kontrol(sag);
  kontrol(sol);

  // Haberlesme kesilirse dur (watchdog). Hiz kontrolu degil, guvenlik.
  if (!timedOut && millis() - lastCmdMs > TIMEOUT_MS) {
    durdur();
    timedOut = true;
    Serial.println(F("TIMEOUT"));
  }
}
