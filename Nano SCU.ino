// ==========================================================
//  Yamaha XJ900S Diversion - integrisani sistem (JEDAN FAJL)
//  v1.3
//
//  Sta radi:
//    - menjac: hall senzori up/down + neutral -> 74HC595 (SPI)
//    - migavci: levi/desni (A4/A5)
//    - gorivo: plovak (A6) -> filter -> litri -> 6 grana ka tabli
//    - GPS (SoftwareSerial): cita NMEA, RMC prosledjuje dalje
//    - ESP-01S most (SoftwareSerial TX): STATE + RMC paketi
//
//  v1.3 (u odnosu na v1.2):
//    - neutral (D2, preko optokaplera) je aktivan HIGH; up/down hall ostaju aktivni LOW
//    - migavci: desni = A4, levi = A5 (aktivni LOW)
//    - N u STATE paketu = 1 kad je neutral aktivan (D2 HIGH)
//
//  Sta je promenjeno u odnosu na v1.0:
//    - sve u jednom fajlu (nema tabova, nema deljenih globala)
//    - slanje vise NE blokira petlju: jedan bajt po prolazu
//      (pre: 65-75 ms blokade po paketu -> gubitak GPS bajtova
//      i propusteni impulsi menjaca)
//    - STATE se salje samo kad GPS "cuti" (vremenski prozor
//      izmedju GPS rafala), pa ne kvari prijem RMC-a
//    - NMEA checksum se proverava pre prosledjivanja
//    - GPS se pri startu podesava da salje samo RMC
//    - izbaceno ponovljeno checkGearInputs()/updateIndicators()
//      iz GPS petlje
//    - kod menjaca (debounce, checkGearInputs, 595) NEIZMENJEN
//
//  Redosled: pinovi, konstante, kalibracije -> globalno stanje
//  -> funkcije po celinama -> setup/loop.
// ==========================================================

#include <SPI.h>
#include <SoftwareSerial.h>

// ==========================================================
//  PINOVI
// ==========================================================
// Menjac
const uint8_t PIN_NEUTRAL    = 2;   // neutral preko optokaplera (HIGH = neutral)
const uint8_t PIN_UP         = 3;   // senzor up shift
const uint8_t PIN_DOWN       = 7;   // senzor down shift

// Migavci (LOW = aktivan)
const uint8_t PIN_LEFT_IND   = A5;
const uint8_t PIN_RIGHT_IND  = A4;

// Gorivo
const uint8_t PIN_FUEL_FLOAT = A6;  // analogni ulaz plovka

// 74HC595 (SPI): D10 LATCH, D11 MOSI, D13 SCK
const uint8_t PIN_LATCH      = 10;

// GPS i most ka ESP-01S (SoftwareSerial)
const int GPS_RX = A3;              // Nano RX <- TX GPS modula
const int GPS_TX = A2;              // Nano TX -> RX GPS modula (preko razdelnika)
const int BT_RX  = A0;              // ne koristi se (most ne vraca podatke)
const int BT_TX  = A1;              // Nano TX -> ESP-01S RX (preko razdelnika)

// ==========================================================
//  KOMUNIKACIJA
// ==========================================================
const long GPS_BAUD = 9600;
const long BT_BAUD  = 9600;
const uint8_t GPS_LINE_MAX = 140;               // max duzina NMEA linije

// STATE paket
const unsigned long STATE_HEARTBEAT_MS   = 5000; // STATE najmanje na 5 s
const float         STATE_FUEL_DELTA_L   = 0.5;  // STATE kad se gorivo promeni za ovoliko
const unsigned long STATE_MIN_GAP_MS     = 150;  // min razmak izmedju dva STATE paketa
const unsigned long STATE_ROUTINE_MIN_MS = 1000; // gorivo/heartbeat najvise 1x u sekundi
const unsigned long STATE_TX_MS          = 75;   // trajanje slanja STATE-a @9600 (~67 B)

// Vremenski prozor za slanje (GPS RMC stize jednom u sekundi)
const unsigned long GPS_PERIOD_MS    = 1000;     // period GPS rafala (1 Hz)
const unsigned long GPS_QUIET_MS     = 25;       // GPS bez bajta toliko = nije usred rafala
const unsigned long GPS_BURST_GAP_MS = 150;      // pauza posle koje '$' pocinje novi rafal
const unsigned long GPS_STALE_MS     = 100;      // nedovrsena linija starija od ovoga se baca
const unsigned long GPS_LOST_MS      = 2500;     // bez rafala toliko = ritam se ne koristi
const unsigned long TX_MARGIN_MS     = 50;       // rezerva pred sledeci rafal
const unsigned long TX_GUARD_MS      = 30;       // posle pocetka rafala (prvi bajt tek stize)

// Podesavanje GPS-a (salje samo RMC). Salju se obe varijante naredbi,
// svaki cip ignorise onu koja nije njegova:
//   PUBX,40,...  -> u-blox (NEO-6M/7M)
//   PCAS03,...   -> ATGM336H / AT6558 (cesto na GY-GPS6MV2 plocama, GN prefiks)
const bool          GPS_RMC_ONLY      = true;
const uint8_t       GPS_CFG_MAX_TRIES = 4;       // start + ponovni pokusaji
const unsigned long GPS_CFG_RETRY_MS  = 10000;   // min razmak izmedju pokusaja

// ==========================================================
//  MIGAVCI
// ==========================================================
// Migavac trepce ~1.5 Hz, pa se smatra aktivnim jos ovoliko
// posle poslednje LOW ivice (premoscava fazu "ugaseno")
const unsigned long IND_HOLD_MS = 500;

// ==========================================================
//  MENJAC (neizmenjeno)
// ==========================================================
const uint8_t GEAR_NEUTRAL = 0;
const uint8_t MIN_GEAR = 1;
const uint8_t MAX_GEAR = 5;

int currentGear = GEAR_NEUTRAL;

const unsigned long DEBOUNCE_MS = 35;

// Aktivni nivoi ulaza
const bool NEUTRAL_ACTIVE = HIGH;   // optokapler invertuje: neutral = D2 HIGH
const bool SHIFT_ACTIVE   = LOW;    // hall vuce pin na masu

bool upLastReading = HIGH;
bool downLastReading = HIGH;
bool neutralLastReading = HIGH;

unsigned long upLastChange = 0;
unsigned long downLastChange = 0;
unsigned long neutralLastChange = 0;

bool upPrevStable = HIGH;
bool downPrevStable = HIGH;
bool neutralPrevStable = HIGH;

// ==========================================================
//  GORIVO: KALIBRACIJA PLOVKA
// ==========================================================
struct FuelPoint {
  int adcVal;
  float liters;
};

// ADC opada kako nivo goriva raste
const FuelPoint fuelTable[] = {
  {950,  0.0},
  {880,  1.0},
  {810,  2.0},
  // TODO: izmeriti ADC na 9, 13 i 17 L pa dodati tacke ovde:
  // {???,  9.0},
  // {???, 13.0},
  // {???, 17.0},
  {620,  5.0},
  {150, 18.0}
};

const uint8_t NUM_POINTS =
  sizeof(fuelTable) / sizeof(fuelTable[0]);

// Filter i ocitavanje
const unsigned long FUEL_SAMPLE_MS = 100;   // period uzorkovanja
const float FUEL_FILTER_ALPHA = 0.2;        // KALIBRACIJA: 0.2 (~1.5 s). Posle vrati na 0.01 (~10 s)
const int FUEL_ADC_MIN_OK = 50;             // ispod = kratak spoj plovka
const int FUEL_ADC_MAX_OK = 1000;           // iznad = prekid plovka
const uint8_t FUEL_FAULT_SAMPLES = 5;       // uzastopnih losih uzoraka za kvar

// Serijski ispis za mapiranje goriva (true samo dok kalibrises na stolu)
const bool FUEL_CAL_SERIAL = true;
const unsigned long FUEL_CAL_PRINT_MS = 500;   // period ispisa

// ==========================================================
//  GORIVO: IZLAZI KA TABLI
// ==========================================================
// MOSFET izlazi, aktivno HIGH (HIGH = ukljucen)
const uint8_t NUM_BRANCH = 6;
const uint8_t BRANCH_PIN[NUM_BRANCH] = {4, 5, 6, 8, 9, 12};

// Donji prag svakog stanja u litrima (stanje i = grana i)
const float STATE_MIN_L[NUM_BRANCH] = {0.0, 5.0, 9.0, 13.0, 17.0, 18.0};

const float HYST_L = 0.3;                   // histereza pri padu nivoa
const unsigned long MIN_DWELL_MS = 1000;    // min vreme izmedju promena grane

// ==========================================================
//  GLOBALNO STANJE
// ==========================================================
SoftwareSerial gpsPort(GPS_RX, GPS_TX);
SoftwareSerial btPort(BT_RX, BT_TX);

// GPS prijem
char gpsLine[GPS_LINE_MAX + 1];             // bafer tekuce NMEA linije
uint8_t gpsLen = 0;
unsigned long lastGpsByteMs = 0;            // vreme poslednjeg GPS bajta
unsigned long gpsLineStartMs = 0;           // vreme '$' tekuce linije
unsigned long burstStartMs = 0;             // pocetak poslednjeg GPS rafala
bool burstSynced = false;                   // true kad je bar jedan rafal vidjen
bool gpsOtherSeen = false;                  // stigla ispravna ne-RMC recenica
uint8_t gpsCfgTries = 0;                    // broj zavrsenih podesavanja
unsigned long gpsCfgLastMs = 0;
bool gpsCfgActive = false;                  // podesavanje u toku
uint8_t gpsCfgIdx = 0;                      // sledeca recenica za slanje

// Slanje ka mostu: jedan paket u toku + najnoviji RMC na cekanju
char txBuf[GPS_LINE_MAX + 3];
uint8_t txLen = 0;
uint8_t txPos = 0;
char rmcPend[GPS_LINE_MAX + 3];
uint8_t rmcPendLen = 0;

// Gorivo: citac
float fuelFiltered = -1.0;                  // filtrirani ADC (-1 = nije inicijalizovan)
unsigned long lastFuelSample = 0;
uint8_t fuelBadCount = 0;                   // uzastopni losi uzorci
int fuelLastRawAdc = -1;                    // poslednji sirovi (nefiltriran) uzorak
unsigned long lastFuelCalPrint = 0;

int rawFuelAdc = -1;                        // filtrirani ADC (-1 = nema ocitavanja)
float mappedFuel = -1.0;                    // litri (-1 = nema ocitavanja)
bool fuelFault = true;                      // true dok nema ispravnog ocitavanja

// Gorivo: izlazi
int8_t gState = -1;                         // trenutna grana (-1 = nije postavljeno)
unsigned long gLastChange = 0;              // vreme poslednje promene grane

// Migavci: vreme poslednje LOW ivice
unsigned long leftLastLow = 0;
unsigned long rightLastLow = 0;
bool leftSeen = false;
bool rightSeen = false;

// Poslednje poslato STATE stanje
bool stateSentOnce = false;
unsigned long lastStateMs = 0;
uint8_t lastN = 0, lastL = 0, lastR = 0, lastFault = 0;
int lastGearSent = 0;
float lastFuelSent = 0.0;

// ==========================================================
//  MENJAC: SPI / 74HC595 (neizmenjeno)
// ==========================================================
void write595(uint8_t v) {
  SPI.beginTransaction(
    SPISettings(1000000, MSBFIRST, SPI_MODE0)
  );

  digitalWrite(PIN_LATCH, LOW);
  SPI.transfer(v);
  digitalWrite(PIN_LATCH, HIGH);

  SPI.endTransaction();
}

void updateOutputs() {
  uint8_t out = 0;

  if (currentGear >= MIN_GEAR &&
      currentGear <= MAX_GEAR) {
    out = (1 << currentGear);
  }

  write595(out);
}

// ==========================================================
//  MENJAC: DEBOUNCE (neizmenjeno)
// ==========================================================
bool debounceActiveEdge(
  uint8_t pin,
  bool activeLevel,
  bool &lastReading,
  unsigned long &lastChange,
  bool &prevStable
) {
  bool reading = digitalRead(pin);
  bool triggered = false;

  if (reading != lastReading) {
    lastChange = millis();
  }

  if ((millis() - lastChange) > DEBOUNCE_MS) {
    if (reading != prevStable) {
      prevStable = reading;

      if (prevStable == activeLevel) {
        triggered = true;
      }
    }
  }

  lastReading = reading;
  return triggered;
}

// ==========================================================
//  MENJAC: LOGIKA STEPENA PRENOSA (neizmenjeno)
// ==========================================================
void checkGearInputs() {
  bool neutralPressed = debounceActiveEdge(
    PIN_NEUTRAL,
    NEUTRAL_ACTIVE,
    neutralLastReading,
    neutralLastChange,
    neutralPrevStable
  );

  bool upPressed = debounceActiveEdge(
    PIN_UP,
    SHIFT_ACTIVE,
    upLastReading,
    upLastChange,
    upPrevStable
  );

  bool downPressed = debounceActiveEdge(
    PIN_DOWN,
    SHIFT_ACTIVE,
    downLastReading,
    downLastChange,
    downPrevStable
  );

  if (neutralPressed) {
    currentGear = GEAR_NEUTRAL;
    updateOutputs();
    return;
  }

  if (upPressed) {
    if (currentGear == GEAR_NEUTRAL) {
      currentGear = 2;
    } else if (currentGear < MAX_GEAR) {
      currentGear++;
    }

    updateOutputs();
  }

  if (downPressed) {
    if (currentGear == GEAR_NEUTRAL) {
      currentGear = 1;
    } else if (currentGear > MIN_GEAR) {
      currentGear--;
    }

    updateOutputs();
  }
}

// ==========================================================
//  MIGAVCI: pamti vreme poslednje LOW ivice
// ==========================================================
void updateIndicators() {
  unsigned long now = millis();

  if (digitalRead(PIN_LEFT_IND) == LOW) {
    leftLastLow = now;
    leftSeen = true;
  }

  if (digitalRead(PIN_RIGHT_IND) == LOW) {
    rightLastLow = now;
    rightSeen = true;
  }
}

// Vraca 1 ako je migavac aktivan (LOW u poslednjih IND_HOLD_MS)
uint8_t indicatorActive(bool seen, unsigned long lastLow) {
  return (seen && (millis() - lastLow) < IND_HOLD_MS) ? 1 : 0;
}

// ==========================================================
//  GORIVO: CITAC
//  Uzorak van opsega (kratak spoj ili prekid plovka) se ne
//  ubacuje u filter; posle FUEL_FAULT_SAMPLES uzastopnih
//  postavlja se fuelFault, a poslednja ispravna vrednost
//  se zadrzava.
// ==========================================================
void updateFuelFilter() {
  unsigned long now = millis();

  if (now - lastFuelSample < FUEL_SAMPLE_MS) {
    return;
  }

  lastFuelSample = now;

  int adc = analogRead(PIN_FUEL_FLOAT);
  fuelLastRawAdc = adc;

  if (adc < FUEL_ADC_MIN_OK || adc > FUEL_ADC_MAX_OK) {
    if (fuelBadCount < FUEL_FAULT_SAMPLES) {
      fuelBadCount++;
    }

    if (fuelBadCount >= FUEL_FAULT_SAMPLES) {
      fuelFault = true;
    }

    return;
  }

  fuelBadCount = 0;
  fuelFault = false;

  if (fuelFiltered < 0) {
    fuelFiltered = adc;
  } else {
    fuelFiltered += FUEL_FILTER_ALPHA * (adc - fuelFiltered);
  }
}

// Vraca filtriranu ADC vrednost (-1 = nema ocitavanja)
int getFuelAdc() {
  if (fuelFiltered < 0) {
    return -1;
  }

  return (int)(fuelFiltered + 0.5);
}

// ADC -> litri (linearna interpolacija po fuelTable).
// Vraca -1.0 ako nema ocitavanja.
float mapFuelToLiters(int rawAdc) {
  if (rawAdc < 0) {
    return -1.0;
  }

  // Prazno (iznad prve tacke)
  if (rawAdc >= fuelTable[0].adcVal) {
    return fuelTable[0].liters;
  }

  // Puno (ispod poslednje kalibrisane tacke)
  if (rawAdc <= fuelTable[NUM_POINTS - 1].adcVal) {
    return fuelTable[NUM_POINTS - 1].liters;
  }

  for (uint8_t i = 0; i < NUM_POINTS - 1; i++) {
    int adcHigh = fuelTable[i].adcVal;
    int adcLow  = fuelTable[i + 1].adcVal;

    if (rawAdc <= adcHigh && rawAdc >= adcLow) {
      float litersHigh = fuelTable[i].liters;
      float litersLow  = fuelTable[i + 1].liters;

      float ratio =
        (float)(adcHigh - rawAdc) /
        (float)(adcHigh - adcLow);

      return litersHigh + ratio * (litersLow - litersHigh);
    }
  }

  return 0.0;
}

// Kalibracija: ispis sirovog i filtriranog ADC-a i litara na
// USB Serial. Iskljuceno kad je FUEL_CAL_SERIAL = false.
void fuelCalPrint() {
  if (!FUEL_CAL_SERIAL) {
    return;
  }

  unsigned long now = millis();

  if (now - lastFuelCalPrint < FUEL_CAL_PRINT_MS) {
    return;
  }

  lastFuelCalPrint = now;

  Serial.print(F("RAW:"));
  Serial.print(fuelLastRawAdc);
  Serial.print(F("  FILT:"));
  Serial.print(getFuelAdc());
  Serial.print(F("  L:"));
  Serial.print(mapFuelToLiters(getFuelAdc()), 1);
  Serial.print(F("  FAULT:"));
  Serial.println(fuelFault ? 1 : 0);
}

// ==========================================================
//  GORIVO: IZLAZI KA TABLI
//  Uvek je ukljucena tacno jedna grana (aktivno HIGH).
// ==========================================================
// Iskljuci sve grane, pa ukljuci zadatu (-1 = sve iskljuceno)
void selectBranch(int8_t branch) {
  for (uint8_t i = 0; i < NUM_BRANCH; i++) {
    digitalWrite(BRANCH_PIN[i], LOW);
  }

  if (branch >= 0 && branch < NUM_BRANCH) {
    digitalWrite(BRANCH_PIN[branch], HIGH);
  }
}

// Inicijalizacija pinova (svi izlazi startuju iskljuceni)
void fuelOutInit() {
  for (uint8_t i = 0; i < NUM_BRANCH; i++) {
    digitalWrite(BRANCH_PIN[i], LOW);
    pinMode(BRANCH_PIN[i], OUTPUT);
    digitalWrite(BRANCH_PIN[i], LOW);
  }

  gState = -1;
  gLastChange = millis();
}

// Azuriranje izlaza prema litrima. liters < 0 = nema
// ocitavanja, izlaz ostaje nepromenjen.
void fuelOutUpdate(float liters) {
  if (liters < 0.0) {
    return;
  }

  const int8_t lastState = NUM_BRANCH - 1;

  // Prvo ocitavanje: odmah postavi odgovarajucu granu
  if (gState < 0) {
    gState = 0;

    while (gState < lastState &&
           liters >= STATE_MIN_L[gState + 1]) {
      gState++;
    }

    selectBranch(gState);
    gLastChange = millis();
    return;
  }

  // Minimalno vreme izmedju promena
  if (millis() - gLastChange < MIN_DWELL_MS) {
    return;
  }

  int8_t newState = gState;

  // Nivo raste
  while (newState < lastState &&
         liters >= STATE_MIN_L[newState + 1]) {
    newState++;
  }

  // Nivo pada (sa histerezom)
  while (newState > 0 &&
         liters < (STATE_MIN_L[newState] - HYST_L)) {
    newState--;
  }

  if (newState != gState) {
    gState = newState;
    selectBranch(gState);
    gLastChange = millis();
  }
}

// ==========================================================
//  NMEA: provera checksuma ($...*HH). Vraca true ako je ispravan.
// ==========================================================
int8_t hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool nmeaChecksumOk(const char *s) {
  if (s[0] != '$') {
    return false;
  }

  uint8_t x = 0;
  const char *p = s + 1;

  while (*p && *p != '*') {
    x ^= (uint8_t)*p++;
  }

  if (*p != '*') {
    return false;
  }

  int8_t hi = hexVal(p[1]);
  if (hi < 0) {
    return false;
  }

  int8_t lo = hexVal(p[2]);
  if (lo < 0) {
    return false;
  }

  return x == (uint8_t)((hi << 4) | lo);
}

// ==========================================================
//  GPS: podesavanje modula (samo RMC)
// ==========================================================
// Salje NMEA recenicu ka GPS-u; checksum se racuna ovde
void sendNmeaToGps(const char *body) {
  uint8_t x = 0;

  for (const char *p = body; *p; p++) {
    x ^= (uint8_t)*p;
  }

  char buf[48];
  snprintf(buf, sizeof(buf), "$%s*%02X\r\n", body, x);
  gpsPort.print(buf);
}

// Pokrece podesavanje; recenice se salju po jedna (gpsConfigSendOne)
void gpsConfigStart() {
  gpsCfgActive = true;
  gpsCfgIdx = 0;
}

// Salje JEDNU recenicu (~32 ms), da loop() ne stoji duze od debounce-a
void gpsConfigSendOne() {
  static const char *const MSG[] = {"GGA", "GLL", "GSA", "GSV", "VTG", "ZDA"};
  const uint8_t n = sizeof(MSG) / sizeof(MSG[0]);
  char body[32];

  if (gpsCfgIdx < n) {
    // u-blox: iskljuci recenicu (RMC ostaje)
    snprintf(body, sizeof(body), "PUBX,40,%s,0,0,0,0,0,0", MSG[gpsCfgIdx]);
    sendNmeaToGps(body);
  } else {
    // ATGM336H / AT6558: GGA,GLL,GSA,GSV,RMC,VTG,ZDA,TXT = samo RMC
    sendNmeaToGps("PCAS03,0,0,0,0,1,0,0,0");
  }

  gpsCfgIdx++;

  if (gpsCfgIdx > n) {
    gpsCfgActive = false;
    gpsCfgIdx = 0;
    gpsCfgTries++;
    gpsCfgLastMs = millis();
  }
}

// Poziva se iz loop() kad je slanje slobodno. Ako i dalje stizu druge
// recenice (modul se resetovao ili naredba nije prihvacena), ponavlja
// podesavanje, ali ukupno najvise GPS_CFG_MAX_TRIES puta.
void gpsConfigService() {
  if (gpsCfgActive) {
    gpsConfigSendOne();
    return;
  }

  if (!GPS_RMC_ONLY || !gpsOtherSeen) {
    return;
  }

  gpsOtherSeen = false;

  if (gpsCfgTries >= GPS_CFG_MAX_TRIES) {
    return;
  }

  if (millis() - gpsCfgLastMs < GPS_CFG_RETRY_MS) {
    return;
  }

  gpsConfigStart();
}

// ==========================================================
//  GPS: prijem NMEA linije po liniju
//  Ispravan RMC ide na cekanje za slanje (najnoviji pobedjuje).
//  Neispravan checksum = linija se odbacuje.
// ==========================================================
void handleGpsLine() {
  gpsLine[gpsLen] = '\0';

  if (!nmeaChecksumOk(gpsLine)) {
    return;
  }

  if (strncmp(gpsLine + 3, "RMC", 3) == 0) {
    memcpy(rmcPend, gpsLine, gpsLen);
    rmcPend[gpsLen]     = '\r';
    rmcPend[gpsLen + 1] = '\n';
    rmcPendLen = gpsLen + 2;
  } else {
    gpsOtherSeen = true;
  }
}

void readGps() {
  unsigned long now = millis();

  // Nedovrsena linija koja vise ne raste (prekid prijema) se baca
  if (gpsLen > 0 && now - lastGpsByteMs > GPS_STALE_MS) {
    gpsLen = 0;
  }

  while (gpsPort.available() > 0) {
    char c = gpsPort.read();
    now = millis();

    // '$' posle duze pauze = pocetak novog GPS rafala
    if (c == '$') {
      if (now - lastGpsByteMs > GPS_BURST_GAP_MS) {
        burstStartMs = now;
        burstSynced = true;
      }
      gpsLen = 0;               // '$' uvek resinhronizuje liniju
      gpsLineStartMs = now;
    } else if (gpsLen == 0) {
      lastGpsByteMs = now;
      continue;                 // smece van recenice
    }

    lastGpsByteMs = now;

    if (c == '\n') {
      handleGpsLine();
      gpsLen = 0;
    } else if (c != '\r') {
      if (gpsLen < GPS_LINE_MAX) {
        gpsLine[gpsLen++] = c;
      } else {
        gpsLen = 0;             // linija predugacka - odbaci
      }
    }
  }
}

// ==========================================================
//  SLANJE KA MOSTU (ESP-01S)
//  Jedan paket je u toku u txBuf; txService() salje po JEDAN
//  bajt po prolazu kroz loop() (~1 ms), pa se menjac i ostalo
//  nastavljaju citati. Paket se ne prekida.
// ==========================================================
bool txBusy() {
  return txPos < txLen;
}

void txService() {
  if (txBusy()) {
    btPort.write((uint8_t)txBuf[txPos++]);

    if (txPos >= txLen) {
      txPos = 0;
      txLen = 0;
    }
    return;
  }

  // Slobodno: prvo najnoviji RMC (GPS je u tom trenutku tih)
  if (rmcPendLen > 0) {
    memcpy(txBuf, rmcPend, rmcPendLen);
    txLen = rmcPendLen;
    txPos = 0;
    rmcPendLen = 0;
  }
}

// Prozor u kome STATE sme da krene: GPS ne salje bajt vec
// GPS_QUIET_MS, a do sledeceg rafala (1 Hz od poslednjeg) ostaje
// dovoljno vremena da paket zavrsi. Prvih TX_GUARD_MS posle
// ocekivanog pocetka rafala je zabranjeno, jer prvi bajt tek stize.
// Bez GPS-a nema ogranicenja.
bool txWindowOpen(unsigned long now) {
  if (now - lastGpsByteMs < GPS_QUIET_MS) {
    return false;
  }

  if (!burstSynced || (now - burstStartMs) > GPS_LOST_MS) {
    return true;
  }

  unsigned long phase = (now - burstStartMs) % GPS_PERIOD_MS;
  return phase >= TX_GUARD_MS &&
         phase <= (GPS_PERIOD_MS - STATE_TX_MS - TX_MARGIN_MS);
}

// ==========================================================
//  STATE paket (menjac, neutral, migavci, gorivo)
//  Format: STATE|N:x|GEAR:x|L_IND:x|R_IND:x|FUEL_RAW:x|FUEL_L:x.x|FERR:x
//  Hitno (menjac, neutral, migavci, kvar): odmah cim prozor dozvoli.
//  Rutinski (gorivo, heartbeat): najvise 1x u sekundi.
// ==========================================================
void stateService() {
  if (txBusy() || rmcPendLen > 0) {
    return;
  }

  unsigned long now = millis();

  uint8_t n = (digitalRead(PIN_NEUTRAL) == NEUTRAL_ACTIVE) ? 1 : 0;
  uint8_t l = indicatorActive(leftSeen, leftLastLow);
  uint8_t r = indicatorActive(rightSeen, rightLastLow);
  uint8_t f = fuelFault ? 1 : 0;

  float fuelL = (mappedFuel < 0.0) ? 0.0 : mappedFuel;

  bool urgent =
    !stateSentOnce ||
    n != lastN || l != lastL || r != lastR || f != lastFault ||
    currentGear != lastGearSent;

  bool routine =
    fabs(fuelL - lastFuelSent) >= STATE_FUEL_DELTA_L ||
    (now - lastStateMs) >= STATE_HEARTBEAT_MS;

  if (!urgent && !routine) {
    return;
  }

  if (now - lastStateMs < (urgent ? STATE_MIN_GAP_MS : STATE_ROUTINE_MIN_MS)) {
    return;
  }

  if (!txWindowOpen(now)) {
    return;
  }

  char fuelStr[8];
  dtostrf(fuelL, 1, 1, fuelStr);

  int len = snprintf_P(
    txBuf, sizeof(txBuf),
    PSTR("STATE|N:%d|GEAR:%d|L_IND:%d|R_IND:%d|FUEL_RAW:%d|FUEL_L:%s|FERR:%d\r\n"),
    n, currentGear, l, r, rawFuelAdc, fuelStr, f
  );

  if (len <= 0 || len >= (int)sizeof(txBuf)) {
    return;
  }

  txLen = len;
  txPos = 0;

  stateSentOnce = true;
  lastStateMs = now;
  lastN = n;
  lastL = l;
  lastR = r;
  lastFault = f;
  lastGearSent = currentGear;
  lastFuelSent = fuelL;
}

// ==========================================================
//  SETUP
// ==========================================================
void setup() {
  if (FUEL_CAL_SERIAL) {
    Serial.begin(115200);   // samo za kalibraciju goriva
  }

  pinMode(PIN_NEUTRAL, INPUT_PULLUP);
  pinMode(PIN_UP, INPUT_PULLUP);
  pinMode(PIN_DOWN, INPUT_PULLUP);

  pinMode(PIN_LEFT_IND, INPUT_PULLUP);
  pinMode(PIN_RIGHT_IND, INPUT_PULLUP);

  pinMode(PIN_LATCH, OUTPUT);
  digitalWrite(PIN_LATCH, HIGH);

  SPI.begin();
  updateOutputs();

  gpsPort.begin(GPS_BAUD);
  btPort.begin(BT_BAUD);

  fuelOutInit();



  if (GPS_RMC_ONLY) {
    gpsConfigStart();     // prvi pokusaj ovde (blokirajuce je ok u setup-u)
    while (gpsCfgActive) {
      gpsConfigSendOne(); // ponovni pokusaji po potrebi iz loop()
    }
  }
  gpsPort.listen();
}

// ==========================================================
//  LOOP
// ==========================================================
void loop() {
  checkGearInputs();
  updateIndicators();

  // Gorivo: filter -> kalibracioni ispis -> litri -> izlazi ka tabli
  updateFuelFilter();
  fuelCalPrint();                          // iskljucuje se preko FUEL_CAL_SERIAL
  rawFuelAdc = getFuelAdc();
  mappedFuel = mapFuelToLiters(rawFuelAdc);
  fuelOutUpdate(mappedFuel);

  readGps();
  stateService();
  txService();

  if (!txBusy() && rmcPendLen == 0) {
    gpsConfigService();                    // retko, samo kad GPS salje viska
  }
}
