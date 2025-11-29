// === SMART LOCK — CR Servo + Buzzer + LED Status (D13) + DHT11 (D12 @ 3.3V) ===
// Fitur:
// - LED D13: ON saat terkunci, OFF saat terbuka, BLINK saat PIN salah
// - Servo continuous rotation: kalibrasi A/B (NEUTRAL_US)
// - PIN + '#' untuk toggle buka/tutup; 'D' toggle manual; 'C' clear
// - '*' (idle) wizard GANTI PIN (EEPROM)
// - Lockout 10s setelah 3x salah PIN
// - DHT11 dibaca periodik; '9' (idle) untuk cetak nilai terakhir
// - FIRE MODE: suhu >= 35°C → pintu buka + alarm (LED blink + buzzer beep), hanya tombol 'D' yang menonaktifkan & menutup
//
// Wiring (UNO R3):
// Keypad D2..D9, Servo D10, Buzzer D11, LED_BUILTIN (D13)
// DHT11: DATA D12, VCC 3.3V, GND bersama

#include <Servo.h>
#include <Keypad.h>
#include <EEPROM.h>
#include <DHT.h>   // Adafruit "DHT sensor library" (+ Adafruit Unified Sensor)

// ===================== KONFIG BUZZER =======================
#define BUZZER_TYPE_ACTIVE   1
#define BUZZER_TYPE_PASSIVE  2
#define BUZZER_TYPE  BUZZER_TYPE_ACTIVE

const int PIN_BUZZER  = 11;
const int PIN_BUZZER2 = -1;
const int BUZZ_TONE_HZ = 2700;

const unsigned BEEP_OK_MS   = 300;
const unsigned BEEP_ERR_MS  = 120;
const unsigned BEEP_GAP_MS  = 120;

// <<< TAMBAHAN: klik buzzer saat input digit PIN >>>
const unsigned KEY_CLICK_MS = 40;   // 30–60ms enak didengar

// ===================== LED STATUS ==========================
const int PIN_LOCK_LED = LED_BUILTIN;  // D13
void ledOn()  { digitalWrite(PIN_LOCK_LED, HIGH); }
void ledOff() { digitalWrite(PIN_LOCK_LED, LOW);  }
void ledBlink(int times, unsigned on_ms=120, unsigned off_ms=120) {
  for (int i=0;i<times;i++){ ledOn(); delay(on_ms); ledOff(); delay(off_ms); }
}

// ===================== PIN & KEYPAD ========================
const int PIN_SERVO  = 10;
char keys[4][4] = {
  {'D','C','B','A'},
  {'#','9','6','3'},
  {'0','8','5','2'},
  {'*','7','4','1'},
};
const byte ROWS = 4, COLS = 4;
byte rowPins[ROWS] = {2,3,4,5};
byte colPins[COLS] = {6,7,8,9};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// ===================== DHT11 (D12 @ 3.3V) =================
#define DHTPIN   12
#define DHTTYPE  DHT11
DHT dht(DHTPIN, DHTTYPE);

unsigned long DHT_NEXT = 0;
const unsigned long DHT_PERIOD = 1000; // 1s
float lastTempC = NAN, lastHum = NAN;

// ===================== FIRE ALARM CONFIG ===================
const float FIRE_TEMP_C = 35.0;     // ambang kebakaran
bool  fireAlarmActive = false;      // state alarm

// Non-blocking blink/beep driver
unsigned long alarmBlinkNext = 0, alarmBeepNext = 0;
bool alarmLedState = false, alarmBeepState = false;
const unsigned long ALARM_BLINK_MS = 250;
const unsigned long ALARM_BEEP_MS  = 200;

// ===================== KODE PIN (EEPROM) ===================
const byte MAX_LEN    = 6;
char passcode[MAX_LEN + 1];
char buf[8]; byte idx=0;

// EEPROM layout kecil: [0] MAGIC, [1] LEN, [2..7] PIN
const byte EEPROM_MAGIC_ADDR = 0;
const byte EEPROM_LEN_ADDR   = 1;
const byte EEPROM_PIN_ADDR   = 2;
const byte EEPROM_MAGIC      = 0x5A;

void savePasscode(const char* np){
  byte n = (byte)min((int)strlen(np), (int)MAX_LEN);
  EEPROM.update(EEPROM_MAGIC_ADDR, EEPROM_MAGIC);
  EEPROM.update(EEPROM_LEN_ADDR, n);
  for (byte i=0;i<n;i++) EEPROM.update(EEPROM_PIN_ADDR+i, (byte)np[i]);
  for (byte i=n;i<MAX_LEN;i++) EEPROM.update(EEPROM_PIN_ADDR+i, 0);
  memcpy(passcode, np, n); passcode[n] = '\0';
}

void loadPasscode(){
  if (EEPROM.read(EEPROM_MAGIC_ADDR) == EEPROM_MAGIC){
    byte n = EEPROM.read(EEPROM_LEN_ADDR);
    if (n >= 1 && n <= MAX_LEN){
      for (byte i=0;i<n;i++) passcode[i] = (char)EEPROM.read(EEPROM_PIN_ADDR+i);
      passcode[n] = '\0'; return;
    }
  }
  savePasscode("0000");
}

// ===================== STATE & SERVO CR ====================
bool  doorLocked = true;
Servo servoLock;
int  SERVO_NEUTRAL_US = 1500; // kalibrasi A/B
const int STEP_NEUTRAL = 5;
const int SERVO_OPEN_US  = 1700;
const int SERVO_CLOSE_US = 1300;
unsigned OPEN_TIME_MS  = 550;
unsigned CLOSE_TIME_MS = 550;

// ===================== AUTO-RELOCK (5 detik) ==============
bool AUTO_RELOCK_ENABLED = true;
const unsigned long AUTO_RELOCK_MS = 5000;
unsigned long t_autoRelock_deadline = 0;

// ===================== LOCKOUT (salah PIN 3x) ==============
byte wrongCount = 0;
const byte MAX_WRONG = 3;
unsigned long lockout_until = 0;
const unsigned long LOCKOUT_MS = 10000;

// ===================== BUZZER HELPERS ======================
#if BUZZER_TYPE == BUZZER_TYPE_ACTIVE
  void beep(unsigned ms){
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, HIGH); delay(ms);
    digitalWrite(PIN_BUZZER, LOW);
  }
#elif BUZZER_TYPE == BUZZER_TYPE_PASSIVE
  void beep(unsigned ms){
    if (PIN_BUZZER2 < 0){
      tone(PIN_BUZZER, BUZZ_TONE_HZ); delay(ms); noTone(PIN_BUZZER);
    } else {
      pinMode(PIN_BUZZER,  OUTPUT); pinMode(PIN_BUZZER2, OUTPUT);
      const unsigned half_us = 1000000UL / (2UL * BUZZ_TONE_HZ);
      unsigned long t_end = millis() + ms;
      while (millis() < t_end){
        digitalWrite(PIN_BUZZER,  HIGH); digitalWrite(PIN_BUZZER2, LOW);  delayMicroseconds(half_us);
        digitalWrite(PIN_BUZZER,  LOW);  digitalWrite(PIN_BUZZER2, HIGH); delayMicroseconds(half_us);
      }
      digitalWrite(PIN_BUZZER,  LOW); digitalWrite(PIN_BUZZER2, LOW);
    }
  }
#else
  #error "BUZZER_TYPE tidak valid."
#endif

// ===================== SERVO HELPERS =======================
void servoStop(){
  servoLock.attach(PIN_SERVO);
  servoLock.writeMicroseconds(SERVO_NEUTRAL_US); delay(150);
  servoLock.detach();
}
void servoSpinFor(int pulse_us, unsigned ms){
  servoLock.attach(PIN_SERVO);
  servoLock.writeMicroseconds(pulse_us); delay(ms);
  servoLock.writeMicroseconds(SERVO_NEUTRAL_US); delay(150);
  servoLock.detach();
}

// Kunci/buka + update LED status
void setLock(bool lockIt){
  doorLocked = lockIt;
  if (lockIt){
    servoSpinFor(SERVO_CLOSE_US, CLOSE_TIME_MS);
    ledOn();   Serial.println(F("DOOR: LOCKED"));
    t_autoRelock_deadline = 0;
  } else {
    servoSpinFor(SERVO_OPEN_US, OPEN_TIME_MS);
    ledOff();  Serial.println(F("DOOR: OPENED"));
    if (AUTO_RELOCK_ENABLED){ t_autoRelock_deadline = millis() + AUTO_RELOCK_MS; }
  }
}

// ===================== FIRE ALARM HELPERS ==================
void startFireAlarm(){
  if (fireAlarmActive) return;
  fireAlarmActive = true;

  setLock(false);                 // buka pintu
  t_autoRelock_deadline = 0;      // batalkan auto-relock

  unsigned long now = millis();
  alarmBlinkNext = now; alarmBeepNext = now;
  alarmLedState = false; alarmBeepState = false;

  Serial.println(F("[FIRE] SUHU >= 35°C → BUKA PINTU + ALARM. Tekan 'D' untuk menonaktifkan & menutup."));
}

void stopFireAlarm(bool closeDoor){
  fireAlarmActive = false;

#if BUZZER_TYPE == BUZZER_TYPE_PASSIVE
  noTone(PIN_BUZZER);
#else
  digitalWrite(PIN_BUZZER, LOW);
#endif

  if (doorLocked) ledOn(); else ledOff();
  if (closeDoor) setLock(true);

  Serial.println(F("[FIRE] Alarm dimatikan."));
}

// ===================== MODE (Wizard Ganti PIN) =============
enum SetPinMode : byte { MODE_NORMAL=0, MODE_SET_WAIT_CURR, MODE_SET_WAIT_NEW, MODE_SET_CONFIRM };
SetPinMode mode = MODE_NORMAL;
char newPinBuf[8];

void clearInput(){ idx=0; buf[0]='\0'; Serial.println(F("\n[Input cleared]")); }
void startSetPinWizard(){ mode = MODE_SET_WAIT_CURR; clearInput(); Serial.println(F("[Set PIN] Masukkan PIN saat ini lalu tekan '#'")); }

void handleSetPinEnter(){
  buf[idx] = '\0';
  switch(mode){
    case MODE_SET_WAIT_CURR:
      if (strcmp(buf, passcode) == 0){ Serial.println(F("[Set PIN] OK. Masukkan PIN BARU (1..6 digit) lalu '#'")); clearInput(); mode = MODE_SET_WAIT_NEW; }
      else { Serial.println(F("[Set PIN] PIN lama salah. Keluar wizard.")); mode = MODE_NORMAL; clearInput(); }
      break;
    case MODE_SET_WAIT_NEW:
      if (idx == 0){ Serial.println(F("[Set PIN] PIN baru tidak boleh kosong.")); }
      else { strncpy(newPinBuf, buf, MAX_LEN); newPinBuf[min((int)idx,(int)MAX_LEN)]='\0';
             Serial.println(F("[Set PIN] Konfirmasi PIN BARU, ketik ulang lalu '#'")); clearInput(); mode = MODE_SET_CONFIRM; }
      break;
    case MODE_SET_CONFIRM:
      if (strcmp(buf, newPinBuf) == 0){ savePasscode(newPinBuf); Serial.print(F("[Set PIN] PIN baru tersimpan: ")); Serial.println(passcode); beep(BEEP_OK_MS); }
      else { Serial.println(F("[Set PIN] Tidak cocok. Batal.")); beep(BEEP_ERR_MS); delay(BEEP_GAP_MS); beep(BEEP_ERR_MS); }
      mode = MODE_NORMAL; clearInput(); break;
    default: mode = MODE_NORMAL; break;
  }
}

void onEnterNormal(){
  buf[idx] = '\0';

  if (fireAlarmActive){
    Serial.println(F("[FIRE] Alarm aktif. Gunakan tombol 'D' untuk menonaktifkan & menutup."));
    beep(BEEP_ERR_MS);
    clearInput();
    return;
  }

  if (lockout_until && (long)(millis() - lockout_until) < 0){
    Serial.println(F("[LOCKOUT] Sedang dikunci 10 detik. Tunggu...")); beep(BEEP_ERR_MS); clearInput(); return;
  }

  Serial.print(F("\nPIN entered: ")); Serial.println(buf);
  if (strcmp(buf, passcode) == 0){
    wrongCount = 0; beep(BEEP_OK_MS); setLock(!doorLocked);
  } else {
    wrongCount++;
    for (int i=0;i<3;i++){ ledOn(); beep(BEEP_ERR_MS); ledOff(); delay(BEEP_GAP_MS); }
    if (doorLocked) ledOn(); else ledOff();
    Serial.print(F("WRONG PIN (")); Serial.print(wrongCount); Serial.println(F(" of 3)"));
    if (wrongCount >= MAX_WRONG){
      wrongCount = 0; lockout_until = millis() + LOCKOUT_MS;
      Serial.println(F("[LOCKOUT] Terlalu banyak salah. Terkunci 10 detik."));
      for (int i=0;i<5;i++){ beep(80); delay(80); }
    }
  }
  clearInput();
}

void onEnter(){ if (mode == MODE_NORMAL) onEnterNormal(); else handleSetPinEnter(); }

void onKey(char k){
  Serial.print("[KEY] "); Serial.println(k);

  if (k=='A'){ SERVO_NEUTRAL_US += STEP_NEUTRAL; if (SERVO_NEUTRAL_US>2000) SERVO_NEUTRAL_US=2000; servoStop(); Serial.print(F("NEUTRAL_US = ")); Serial.println(SERVO_NEUTRAL_US); return; }
  if (k=='B'){ SERVO_NEUTRAL_US -= STEP_NEUTRAL; if (SERVO_NEUTRAL_US<1000) SERVO_NEUTRAL_US=1000; servoStop(); Serial.print(F("NEUTRAL_US = ")); Serial.println(SERVO_NEUTRAL_US); return; }

  // Tombol D — prioritas untuk FIRE alarm
  if (k=='D'){
    if (fireAlarmActive){
      stopFireAlarm(true);   // matikan alarm & TUTUP pintu
    } else {
      setLock(!doorLocked);  // toggle manual biasa
    }
    beep(120);
    return;
  }

  if (k=='#'){ onEnter(); return; }

  // '*' ganda: buka wizard saat idle, selain itu dianggap ENTER
  if (k=='*'){
    if (mode == MODE_NORMAL && idx==0){ startSetPinWizard(); return; }
    onEnter(); return;
  }

  if (k=='C'){ clearInput(); return; }

  // DEBUG cepat: '9' saat idle → print DHT (CATATAN: tidak masuk PIN)
  if (k=='9' && mode==MODE_NORMAL && idx==0){
    // klik juga biar terasa
    beep(KEY_CLICK_MS);
    if (!isnan(lastTempC) && !isnan(lastHum)){
      Serial.print(F("[DHT11] T=")); Serial.print(lastTempC);
      Serial.print(F(" °C  H=")); Serial.print(lastHum); Serial.println(F(" %"));
    } else {
      Serial.println(F("[DHT11] Belum ada data valid."));
    }
    return;
  }

  // ==== INPUT DIGIT PIN ====
  // Hanya untuk '0'..'9' → masuk ke buffer + klik buzzer
  if (k >= '0' && k <= '9'){
    if (idx < MAX_LEN){
      buf[idx++] = k;
      buf[idx]   = '\0';
      Serial.print(k);
      // klik pendek
      beep(KEY_CLICK_MS);
    } else {
      onEnter();
    }
    return;
  }

  // Karakter lain yang tak dikenali (harusnya tak ada)
}

void setup(){
  Serial.begin(9600);

  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  if (PIN_BUZZER2 >= 0){ pinMode(PIN_BUZZER2, OUTPUT); digitalWrite(PIN_BUZZER2, LOW); }

  pinMode(PIN_LOCK_LED, OUTPUT); ledOff();

  dht.begin();                // VCC 3.3V → jangan INPUT_PULLUP
  DHT_NEXT = millis() + 2000; // warm-up 2s
  Serial.println(F("- DHT11 on D12 (VCC 3.3V), update every 1s"));
  Serial.print  (F("- Fire threshold: ")); Serial.print(FIRE_TEMP_C); Serial.println(F(" °C"));

  loadPasscode();
  // savePasscode("0000"); // opsional

  servoStop();
  setLock(true);

  Serial.println(F("Smart Lock — CR Servo + LED Status + EEPROM PIN + Lockout + DHT11 + FIRE MODE"));
  Serial.println(F("- A/B: kalibrasi NEUTRAL_US (stop)"));
  Serial.println(F("- PIN + '#': toggle lock/open"));
  Serial.println(F("- '*' (idle): wizard ganti PIN (EEPROM)"));
  Serial.println(F("- '9' (idle): print suhu & kelembapan terakhir (tidak masuk PIN)"));
  Serial.println(F("- 'D': jika FIRE aktif → matikan alarm & tutup ; jika normal → toggle manual"));
  Serial.print  (F("- PIN aktif: ")); Serial.println(passcode);
  Serial.print  (F("- NEUTRAL_US awal = ")); Serial.println(SERVO_NEUTRAL_US);
}

void loop(){
  // Auto-relock (non-blocking) — DIABAIKAN saat FIRE aktif
  if (!fireAlarmActive && !doorLocked && AUTO_RELOCK_ENABLED && t_autoRelock_deadline != 0 &&
      (long)(millis() - t_autoRelock_deadline) >= 0) {
    Serial.println(F("[AutoRelock] 5 detik habis → mengunci pintu"));
    beep(200); setLock(true);
  }

  // DHT11 periodic read (1s) + 1x retry jika gagal
  if (millis() >= DHT_NEXT) {
    DHT_NEXT = millis() + DHT_PERIOD;

    float h = dht.readHumidity();
    float t = dht.readTemperature(); // Celsius
    if (isnan(h) || isnan(t)) { delay(60); h = dht.readHumidity(); t = dht.readTemperature(); }

    if (!isnan(h) && !isnan(t)) {
      lastHum  = h;
      lastTempC = t;

      // Selalu print tiap 1 detik
      Serial.print(F("[DHT11] T=")); Serial.print(t);
      Serial.print(F(" °C  H=")); Serial.print(h); Serial.println(F(" %"));

      // FIRE trigger — tidak auto-clear; harus ditekan 'D'
      if (t >= FIRE_TEMP_C && !fireAlarmActive){
        startFireAlarm();
      }
    } else {
      Serial.println(F("[DHT11] read fail"));
    }
  }

  // Driver FIRE alarm (non-blocking)
  if (fireAlarmActive){
    unsigned long now = millis();

    // LED blink
    if (now >= alarmBlinkNext){
      alarmBlinkNext = now + ALARM_BLINK_MS;
      alarmLedState = !alarmLedState;
      if (alarmLedState) ledOn(); else ledOff();
    }

    // Buzzer beep-beep
    if (now >= alarmBeepNext){
      alarmBeepNext = now + ALARM_BEEP_MS;
      alarmBeepState = !alarmBeepState;
    #if BUZZER_TYPE == BUZZER_TYPE_PASSIVE
      if (alarmBeepState) tone(PIN_BUZZER, BUZZ_TONE_HZ);
      else                noTone(PIN_BUZZER);
    #else
      digitalWrite(PIN_BUZZER, alarmBeepState ? HIGH : LOW);
    #endif
    }
  }

  // Keypad
  char k = keypad.getKey();
  if (k) onKey(k);
}
