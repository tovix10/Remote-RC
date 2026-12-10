/*
 * ============================================================================
 * FIRMWARE TRANSMITTER (TX) - V930 RC UNIVERSAL HYBRID (PRO MINI)
 * ============================================================================
 * Mesin Radio    : Driver Register Langsung NRF24L01 + Software SPI
 * Frekuensi      : SWEETSPOT ANTI-WIFI (Bind Ch 98 / 2498MHz | FHSS 4-Ch: 84-99)
 *
 * Spesifikasi Hardware & Kelistrikan (TIDAK ADA PERUBAHAN KABEL):
 * - Mikrokontroler : Arduino Pro Mini (ATmega168P/328P - 3.3V 8MHz)
 * - Tegangan VCC   : 3.3V (Wajib, dari LDO 3.3V stabil)
 * - Potensio Stik  : 3.3V (Pin A0, A1, A2, A3)
 * - Tombol Trim    : 3.3V Resistor Ladder 8 Tombol (Pin A4)
 * - Sensor Baterai : Pin A6 (Baterai TX) & Pin A7 (Status Charger TP4056)
 * - Modul NRF24L01 : 3.3V COB + PA/LNA (CE=D9, CSN=D10, MOSI=D11, MISO=D12, SCK=D13)
 * - Tombol L & R   : Isolasi Jalur, Menggunakan Pull-Up Internal (Pin D4 & D5)
 * - Indikator      : LED Hijau (Pin D3), LED Merah (Pin D2), Buzzer (Pin D8)
 *
 * ============================================================================
 * PANDUAN PENGGUNAAN & FITUR TX:
 * ============================================================================
 * [TOMBOL R] - ARMING / DISARMING (Menghidupkan / Mematikan Motor):
 * - Saat di Darat (Gas Nol) : Tekan 1x untuk Arm/Disarm cepat.
 * - Saat di Udara (Gas Naik): Tolak Arming. Wajib tahan 0.6 detik untuk
 *                             Emergency Disarm.
 *
 * [TOMBOL L] - MENU KOMBINASI DARAT (Harus kondisi Disarmed):
 * - Tahan L + Ketuk Trim Aileron Kanan = Geser Slot Naik (1 -> 10 -> 1, Nada Naik)
 * - Tahan L + Ketuk Trim Aileron Kiri  = Geser Slot Turun (10 -> 1 -> 10, Nada Turun)
 *   (Lepas L untuk mengonfirmasi slot: LCD berkedip & bip sesuai jumlah + nada slot)
 * - Tahan L + Trim Elevator Bawah      = Ganti Tipe Motor (ESC Brushless / MOSFET)
 * - Tahan L + Trim Elevator Atas       = Ganti Mode (1:Normal / 2:Glider / 3:Jet / 4:Mobil)
 * - Tahan L + Tekan R                  = Simpan Pengaturan (Save EEPROM)
 *
 * [TOMBOL L] - RESET TRIM INSTAN:
 * - Saat di Darat (Disarmed): Klik L dengan cepat (< 400ms).
 * - Saat di Udara (Armed)   : Klik L kapan saja, semua trim langsung kembali nol.
 *
 * [TOMBOL TRIM] - NADA PINTAR ZONA NYARING (Aktif di Darat & Udara):
 * - Rudder/Elevator/Aileron : Nada naik 2400-3800Hz saat menjauhi tengah,
 *                             nada 2000Hz (90ms) + jeda 400ms tepat di titik netral (0).
 * - Throttle                : Nada standar 2500Hz.
 *
 * [TOMBOL L + R SAAT POWER ON] - MODE BINDING (10 DETIK DI CH 98):
 * - Tahan L dan R bersamaan saat menyalakan remote untuk menjodohkan RX baru.
 * ============================================================================
 */

#include <Arduino.h>    // Library utama fungsi dasar Arduino
#include <EEPROM.h>     // Library penyimpanan memori permanen di dalam chip
#include "lcd_h8805a.h" // Library khusus untuk mengontrol layar LCD V930

// ============================================================================
// 0. SAKLAR MASTER DEBUGGING SERIAL (1 = NYALA, 0 = MATI TOTAL SAAT FINAL)
// ============================================================================
#define AKTIFKAN_SERIAL 0  // Ubah ke 1 saat debug di meja, ubah ke 0 saat terbang/jalan!
#define AKTIFKAN_TELEMETRI 1

#if AKTIFKAN_SERIAL == 0
  #define Serial if(false)Serial
#endif

// ============================================================================
// 1. DEFINISI PIN HARDWARE ARDUINO PRO MINI (V930)
// ============================================================================
#define PIN_RADIO_CE   9  // PB1 - Chip Enable NRF24L01
#define PIN_RADIO_CSN  10 // PB2 - Chip Select Not NRF24L01
#define PIN_RADIO_MOSI 11 // PB3 - Software SPI MOSI
#define PIN_RADIO_MISO 12 // PB4 - Software SPI MISO
#define PIN_RADIO_SCK  13 // PB5 - Software SPI SCK

#define PIN_LED_HIJAU  3  // Pin output LED Hijau (Indikator ARMED / Mesin Hidup)
#define PIN_LED_MERAH  2  // Pin output LED Merah (Indikator DISARM / Mesin Terkunci)
#define PIN_BTN_L      4  // Pin input Tombol Bahu Kiri (Menu Konfigurasi & Reset Trim)
#define PIN_BTN_R      5  // Pin input Tombol Bahu Kanan (Saklar Arming / Disarm)
#define PIN_BUZZER     8  // Pin output Buzzer untuk alarm dan nada notifikasi

// Kendali Cepat Register Port B (Aman & Atomik terhadap Pin D8/PB0 Buzzer)
#define CE_on    (PORTB |= _BV(1))   // D9  HIGH
#define CE_off   (PORTB &= ~_BV(1))  // D9  LOW
#define CS_on    (PORTB |= _BV(2))   // D10 HIGH
#define CS_off   (PORTB &= ~_BV(2))  // D10 LOW
#define MOSI_on  (PORTB |= _BV(3))   // D11 HIGH
#define MOSI_off (PORTB &= ~_BV(3))  // D11 LOW
#define MISO_on  (PINB  &  _BV(4))   // Baca D12
#define SCK_on   (PORTB |= _BV(5))   // D13 HIGH
#define SCK_off  (PORTB &= ~_BV(5))  // D13 LOW

const uint8_t PIN_THR    = A2; // Stik Gas (Throttle)
const uint8_t PIN_RUD    = A3; // Stik Belok Ekor (Rudder)
const uint8_t PIN_ELE    = A1; // Stik Naik/Turun (Elevator)
const uint8_t PIN_AIL    = A0; // Stik Kemiringan Sayap (Aileron)
const uint8_t PIN_TRIM   = A4; // Rangkaian 8 Tombol Trim (Resistor Ladder)
const uint8_t PIN_BAT_TX = A6; // Pembaca tegangan baterai internal Remote (TX)
const uint8_t PIN_CHRG   = A7; // Sensor IC Charger TP4056 (Wajib resistor pull-up 10k ke 3.3V)

const uint8_t BIND_ADDR[5] = {'B', 'I', 'N', 'D', '0'}; // Alamat darurat statis Binding
const uint8_t BIND_CH      = 98;                        // Channel Binding Sweetspot (2498 MHz)
const uint8_t MAX_MODELS   = 10;                        // Kapasitas maksimal slot EEPROM

// ============================================================================
// 2. DRIVER REGISTER LANGSUNG NRF24L01 + SOFTWARE SPI (MODE TX)
// ============================================================================
#define R_REGISTER         0x00
#define W_REGISTER         0x20
#define ACTIVATE           0x50
#define R_RX_PAYLOAD       0x61
#define W_TX_PAYLOAD       0xA0
#define FLUSH_TX           0xE1
#define FLUSH_RX           0xE2
#define NRF_NOP            0xFF

#define NRF24L01_00_CONFIG     0x00
#define NRF24L01_01_EN_AA      0x01
#define NRF24L01_02_EN_RXADDR  0x02
#define NRF24L01_03_SETUP_AW   0x03
#define NRF24L01_04_SETUP_RETR 0x04
#define NRF24L01_05_RF_CH      0x05
#define NRF24L01_06_RF_SETUP   0x06
#define NRF24L01_07_STATUS     0x07
#define NRF24L01_0A_RX_ADDR_P0 0x0A
#define NRF24L01_10_TX_ADDR    0x10
#define NRF24L01_1C_DYNPD      0x1C
#define NRF24L01_1D_FEATURE    0x1D

#define NRF24L01_00_PRIM_RX    0
#define NRF24L01_00_PWR_UP     1
#define NRF24L01_00_CRCO       2
#define NRF24L01_00_EN_CRC     3
#define NRF24L01_07_MAX_RT     4
#define NRF24L01_07_TX_DS      5
#define NRF24L01_07_RX_DR      6

enum NRF_Bitrate {
  NRF24L01_BR_1M   = 0,
  NRF24L01_BR_2M   = 1,
  NRF24L01_BR_250K = 2
};

enum TX_Power {
  TX_POWER_5mW  = 0, // RF_SETUP=0x01 (-6 dBm aktual pada klon COB Si24R1 -> ideal utk PA+LNA V930)
  TX_POWER_20mW = 1, // RF_SETUP=0x03 ( 0 dBm aktual pada klon COB Si24R1)
  TX_POWER_40mW = 2, // RF_SETUP=0x05 (+3 dBm aktual pada klon COB Si24R1)
  TX_POWER_80mW = 3  // RF_SETUP=0x07 (+7 dBm aktual pada klon COB Si24R1)
};

enum TXRX_State {
  TXRX_OFF,
  TX_EN,
  RX_EN
};

// Khusus papan V930 (COB + PA/LNA eksternal): gunakan TX_POWER_40mW agar PA bersih tanpa overdrive
#define RF_POWER TX_POWER_40mW

static uint8_t rf_setup = 0x0F;

// Transfer 1 byte Software SPI Mode 0 (~350-400 kHz, sangat toleran kabel & klon)
static uint8_t spi_write(uint8_t command) {
  uint8_t result = 0;
  SCK_off;
  for (uint8_t n = 0; n < 8; n++) {
    if (command & 0x80) MOSI_on;
    else MOSI_off;
    command <<= 1;
    delayMicroseconds(1);
    SCK_on;
    result <<= 1;
    if (MISO_on) result |= 0x01;
    delayMicroseconds(1);
    SCK_off;
  }
  MOSI_off;
  return result;
}

static uint8_t spi_read() {
  return spi_write(NRF_NOP);
}

static void spi_write_address(uint8_t address, uint8_t data) {
  spi_write(address);
  spi_write(data);
}

static uint8_t spi_read_address(uint8_t address) {
  spi_write(address);
  return spi_read();
}

static uint8_t NRF24L01_Strobe(uint8_t state) {
  CS_off;
  uint8_t result = spi_write(state);
  CS_on;
  return result;
}

static uint8_t NRF24L01_WriteReg(uint8_t address, uint8_t data) {
  CS_off;
  spi_write_address(address | W_REGISTER, data);
  CS_on;
  return 1;
}

static void NRF24L01_WriteRegisterMulti(uint8_t address, const uint8_t data[], uint8_t len) {
  delayMicroseconds(5);
  CS_off;
  spi_write(address | W_REGISTER);
  for (uint8_t i = 0; i < len; i++) spi_write(data[i]);
  CS_on;
  delayMicroseconds(5);
}

static uint8_t NRF24L01_ReadReg(uint8_t reg) {
  CS_off;
  uint8_t data = spi_read_address(reg);
  CS_on;
  return data;
}

static uint8_t NRF24L01_FlushTx() {
  return NRF24L01_Strobe(FLUSH_TX);
}

static uint8_t NRF24L01_FlushRx() {
  return NRF24L01_Strobe(FLUSH_RX);
}

static uint8_t NRF24L01_Activate(uint8_t code) {
  CS_off;
  spi_write(ACTIVATE);
  spi_write(code);
  CS_on;
  return 1;
}

static uint8_t NRF24L01_WritePayload(const uint8_t *data, uint8_t length) {
  CE_off;
  CS_off;
  spi_write(W_TX_PAYLOAD);
  for (uint8_t i = 0; i < length; i++) spi_write(data[i]);
  CS_on;
  CE_on; // Mulai pancaran
  return 1;
}

static uint8_t NRF24L01_ReadPayload(uint8_t *data, uint8_t length) {
  CS_off;
  spi_write(R_RX_PAYLOAD);
  for (uint8_t i = 0; i < length; i++) data[i] = spi_read();
  CS_on;
  return 1;
}

static void NRF24L01_Initialize() {
  rf_setup = 0x0F;
}

static void NRF24L01_SetTxRxMode(TXRX_State mode) {
  if (mode == TX_EN) {
    CE_off;
    NRF24L01_WriteReg(NRF24L01_07_STATUS, _BV(NRF24L01_07_RX_DR) | _BV(NRF24L01_07_TX_DS) | _BV(NRF24L01_07_MAX_RT));
    NRF24L01_WriteReg(NRF24L01_00_CONFIG, _BV(NRF24L01_00_EN_CRC) | _BV(NRF24L01_00_CRCO) | _BV(NRF24L01_00_PWR_UP));
    delayMicroseconds(130);
    CE_on;
  } else if (mode == RX_EN) {
    CE_off;
    NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
    NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0F);
    delayMicroseconds(130);
    CE_on;
  } else {
    NRF24L01_WriteReg(NRF24L01_00_CONFIG, _BV(NRF24L01_00_EN_CRC)); // PowerDown
    CE_off;
  }
}

static uint8_t NRF24L01_Reset() {
  NRF24L01_FlushTx();
  NRF24L01_FlushRx();
  uint8_t status1 = NRF24L01_Strobe(NRF_NOP);
  uint8_t status2 = NRF24L01_ReadReg(NRF24L01_07_STATUS);
  NRF24L01_SetTxRxMode(TXRX_OFF);
  return (status1 == status2 && (status1 & 0x0F) == 0x0E);
}

static uint8_t NRF24L01_SetPower(TX_Power power) {
  rf_setup = (rf_setup & 0xF9) | ((power & 0x03) << 1);
  return NRF24L01_WriteReg(NRF24L01_06_RF_SETUP, rf_setup);
}

static uint8_t NRF24L01_SetBitrate(uint8_t bitrate) {
  rf_setup = (rf_setup & 0xD7) | ((bitrate & 0x02) << 4) | ((bitrate & 0x01) << 3);
  return NRF24L01_WriteReg(NRF24L01_06_RF_SETUP, rf_setup);
}

// ============================================================================
// 3. STRUKTUR DATA KOMUNIKASI RADIO (7 BYTE - IDENTIK DENGAN RX & MC6C)
// ============================================================================
struct BindPayload {
  byte pipeAddr[5];  // Alamat rahasia 5 byte untuk RX
  uint8_t opChannel; // Angka bibit channel FHSS (20-94)
  uint8_t checkSum;  // Verifikasi XOR agar RX tidak menangkap sinyal nyasar
};

struct ControlData {
  uint8_t throttle;  // Nilai gas + trim (0 s/d 255)
  int8_t  rudder;    // Nilai rudder + trim (-127 s/d 127)
  int8_t  elevator;  // Nilai elevator + trim (-127 s/d 127)
  int8_t  aileron;   // Nilai aileron + trim (-127 s/d 127)
  uint8_t isArmed;   // 0 = Disarmed (Motor Terkunci), 1 = Armed (Siap Jalan/Terbang)
  uint8_t auxFlag;   // Bit 0-3: Mode (1-4) | Bit 4-7: 4-bit counter anti-duplikat jarak jauh
  uint8_t motorType; // Mode Pesawat: 0 = ESC Brushless, 1 = MOSFET PWM
};
ControlData txData;

struct TelemetryData {
  uint8_t batteryStatus;  // 0 = Normal, 1 = Baterai RX Lemah (Low Batt)
  uint8_t failsafeActive; // 0 = Terkendali, 1 = RX sedang Failsafe
};
TelemetryData rxTelem;

// ============================================================================
// 4. KONFIGURASI REGISTER & PENGIRIMAN PAKET (100% KEMBAR DENGAN MC6C)
// ============================================================================
// --- Ganti customConfigureRadio & customRadioWrite di Bagian 4 ---
static void customConfigureRadio(const uint8_t* addr5, uint8_t channel) {
  CE_off;
  NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0E);     // PWR_UP | CRC 16-bit | PRIM_RX=0 (TX)
  NRF24L01_WriteReg(NRF24L01_01_EN_AA, 0x00);      // Matikan Auto-ACK
  NRF24L01_WriteReg(NRF24L01_02_EN_RXADDR, 0x01);  // Pipe 0 aktif untuk dengar telemetri balik
  NRF24L01_WriteReg(NRF24L01_03_SETUP_AW, 0x03);
  NRF24L01_WriteReg(NRF24L01_04_SETUP_RETR, 0x00);
  NRF24L01_WriteReg(NRF24L01_05_RF_CH, channel);
  NRF24L01_SetBitrate(NRF24L01_BR_1M);
  NRF24L01_SetPower(RF_POWER);
  NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
  NRF24L01_WriteReg(NRF24L01_1D_FEATURE, 0x00);
  NRF24L01_WriteReg(NRF24L01_1C_DYNPD, 0x00);
  NRF24L01_WriteReg(0x11 /* RX_PW_P0 */, sizeof(TelemetryData)); // Static 2 byte telemetri

  uint8_t revAddr[5];
  memcpy(revAddr, addr5, 5);
  revAddr[0] ^= 0x55;

  NRF24L01_WriteRegisterMulti(NRF24L01_10_TX_ADDR, addr5, 5);
  NRF24L01_WriteRegisterMulti(NRF24L01_0A_RX_ADDR_P0, revAddr, 5);

  NRF24L01_FlushTx();
  NRF24L01_FlushRx();
  delay(5);
}

static bool customRadioWrite(const uint8_t* payload, uint8_t len, bool listenTelemetry) {
  NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0E);
  NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
  NRF24L01_FlushTx();
  NRF24L01_WritePayload(payload, len);

  unsigned long startUs = micros();
  uint8_t status = 0;
  while (micros() - startUs < 1500UL) {
    status = NRF24L01_ReadReg(NRF24L01_07_STATUS);
    if (status & _BV(NRF24L01_07_TX_DS)) break;
  }
  CE_off;
  bool txOk = (status & _BV(NRF24L01_07_TX_DS)) != 0;
  NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);

  #if AKTIFKAN_TELEMETRI == 1
    if (txOk && listenTelemetry) {
      NRF24L01_FlushRx();
      NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0F); // Pindah sementara ke mode RX
      delayMicroseconds(140);
      CE_on;

      unsigned long rxStart = micros();
      bool gotTelem = false;
      while (micros() - rxStart < 3000UL) {
        uint8_t st = NRF24L01_ReadReg(NRF24L01_07_STATUS);
        uint8_t fifo = NRF24L01_ReadReg(0x17);
        if ((st & _BV(NRF24L01_07_RX_DR)) || ((fifo & 0x01) == 0)) {
          NRF24L01_ReadPayload((uint8_t*)&rxTelem, sizeof(TelemetryData));
          NRF24L01_FlushRx();
          NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
          gotTelem = true;
          break;
        }
      }
      CE_off;
      NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0E); // Kembali ke mode TX
      return gotTelem;
    }
  #else
    (void)listenTelemetry;
  #endif

  return txOk;
}

static bool cekRegisterNRF24(const char* label) {
  uint8_t regConfig  = NRF24L01_ReadReg(NRF24L01_00_CONFIG);
  uint8_t regStatus  = NRF24L01_ReadReg(NRF24L01_07_STATUS);

  #if AKTIFKAN_SERIAL == 1
    Serial.println(F("========================================"));
    Serial.print(F("[NRF CHECK] ")); Serial.println(label);
    Serial.print(F("  CONFIG  : 0x")); Serial.println(regConfig, HEX);
    Serial.print(F("  RF_CH   : "));   Serial.println(NRF24L01_ReadReg(NRF24L01_05_RF_CH));
    Serial.print(F("  RF_SETUP: 0x")); Serial.println(NRF24L01_ReadReg(NRF24L01_06_RF_SETUP), HEX);
    Serial.print(F("  STATUS  : 0x")); Serial.println(regStatus, HEX);
    Serial.print(F("  DYNPD   : 0x")); Serial.println(NRF24L01_ReadReg(NRF24L01_1C_DYNPD), HEX);
    Serial.print(F("  FEATURE : 0x")); Serial.println(NRF24L01_ReadReg(NRF24L01_1D_FEATURE), HEX);
    Serial.println(F("========================================"));
  #else
    (void)label;
  #endif

  return !(regStatus == 0x00 || regStatus == 0xFF || regConfig == 0xFF);
}

// ============================================================================
// 5. DEKLARASI VARIABEL GLOBAL SISTEM & FHSS ANTI-WIFI (CH 84 s/d 99)
// ============================================================================
uint8_t currentSlot     = 1;  // Slot memori aktif (1 sampai 10)
byte activePipe[5];           // Alamat komunikasi slot aktif
uint8_t activeChannel   = 76; // Bibit channel slot aktif
uint8_t activeMode      = 1;  // Mode kendaraan aktif (1-4)
uint8_t activeMotorType = 0;  // Tipe motor aktif (0=ESC, 1=MOSFET)

// --- Sistem Lompatan Frekuensi (FHSS 4-Channel Sweetspot Anti-Wi-Fi: Ch 84-99) ---
const uint8_t FHSS_LEN = 4;
uint8_t fhssChannels[FHSS_LEN];
uint8_t hopIndex = 0;

void generateFHSSChannels(uint8_t seed) {
  for (uint8_t i = 0; i < FHSS_LEN; i++) {
    fhssChannels[i] = 84 + ((seed + (i * 4)) % 16);
  }
  hopIndex = 0;
}

// Memori Geseran Trim (-126 s/d 126, selalu genap agar pasti menyentuh 0)
int throttleTrim = 0;
int rudderTrim   = 0;
int elevatorTrim = 0;
int aileronTrim  = 0;

unsigned long lastTxTime  = 0;
const unsigned long TX_INTERVAL = 30; // 30ms = 33 paket per detik
unsigned long lastAckTime = 0;        // Waktu terakhir RX membalas ACK

bool isArmed = false; // Wajib false (Terkunci) saat remote baru dinyalakan

// --- Manajemen Buzzer Non-Blocking Multi-Nada ---
bool buzzerActive          = false;
uint8_t beepState          = 0; // 0=Diam, 1=Bunyi, 2=Jeda antar bip
uint8_t beepRemaining      = 0; // Sisa hitungan bip
unsigned long beepTimer    = 0;
unsigned int beepOnDur     = 0;
unsigned int beepOffDur    = 0;

// Opsi Hardware & Pengaturan Nada Buzzer (Zona Nyaring 2000-3800 Hz):
const bool PAKE_BUZZER_PASIF = true; // Ubah ke false jika memakai buzzer aktif (DC biasa)
const int FREKUENSI_BUZZER   = 2500; // Nada standar (Arming, Alarm, Throttle Trim)
const int FREK_TRIM_NETRAL   = 2000; // Titik netral (0) Trim (nyaring & kontras)
const int FREK_TRIM_MIN      = 2400; // Nada trim paling dekat tengah (±2)
const int FREK_TRIM_MAX      = 3800; // Nada trim posisi ekstrem (±126)

// Nada bertingkat khusus zona nyaring buzzer (2000 - 3800 Hz, naik +200 Hz per slot)
const int SLOT_NOTES[MAX_MODELS] = {
  2000, 2200, 2400, 2600, 2800, 3000, 3200, 3400, 3600, 3800
};

int activeBeepFreq = FREKUENSI_BUZZER;

// ============================================================================
// 6. FUNGSI KENDALI AUDIO (BUZZER) & VISUAL (LED MERAH/HIJAU)
// ============================================================================
void nyalakanBuzzer(bool nyala) {
  if (nyala) {
    if (PAKE_BUZZER_PASIF) tone(PIN_BUZZER, activeBeepFreq);
    else digitalWrite(PIN_BUZZER, HIGH);
  } else {
    if (PAKE_BUZZER_PASIF) noTone(PIN_BUZZER);
    else digitalWrite(PIN_BUZZER, LOW);
  }
}

void playBeepPattern(uint8_t count, unsigned int onMs, unsigned int offMs, int freq, bool forceOverride = false) {
  if (count == 0) return;
  if (beepState != 0 && !forceOverride) return;

  activeBeepFreq = freq;
  beepRemaining  = count;
  beepOnDur      = onMs;
  beepOffDur     = offMs;
  beepState      = 1;
  beepTimer      = millis();
  buzzerActive   = true;
  nyalakanBuzzer(true);
}

void beep(unsigned int duration) {
  playBeepPattern(1, duration, 0, FREKUENSI_BUZZER, false);
}

void beepTone(unsigned int duration, int freq, bool forceOverride = false) {
  playBeepPattern(1, duration, 0, freq, forceOverride);
}

void beepDouble(bool forceOverride = false) {
  playBeepPattern(2, 100, 80, FREKUENSI_BUZZER, forceOverride);
}

void beepMulti(uint8_t count, int freq, unsigned int onMs = 80, unsigned int offMs = 130) {
  playBeepPattern(count, onMs, offMs, freq, true);
}

void handleAudioVisual() {
  unsigned long m = millis();
  bool isBuzzerOn = (beepState == 1);

  if (beepState == 1) {
    if (m - beepTimer >= beepOnDur) {
      nyalakanBuzzer(false);
      isBuzzerOn = false;
      if (beepRemaining > 1) {
        beepRemaining--;
        beepState = 2;
        beepTimer = m;
      } else {
        beepRemaining = 0;
        beepState     = 0;
        buzzerActive  = false;
      }
    }
  } else if (beepState == 2) {
    if (m - beepTimer >= beepOffDur) {
      beepState  = 1;
      beepTimer  = m;
      nyalakanBuzzer(true);
      isBuzzerOn = true;
    }
  } else {
    buzzerActive = false;
  }

  if (isArmed) {
    digitalWrite(PIN_LED_HIJAU, isBuzzerOn ? LOW : HIGH);
    digitalWrite(PIN_LED_MERAH, isBuzzerOn ? HIGH : LOW);
  } else {
    digitalWrite(PIN_LED_HIJAU, LOW);
    digitalWrite(PIN_LED_MERAH, isBuzzerOn ? LOW : HIGH);
  }
}

void beepBlocking(unsigned int duration, int freq = FREKUENSI_BUZZER) {
  activeBeepFreq = freq;
  nyalakanBuzzer(true);
  digitalWrite(PIN_LED_MERAH, LOW);
  delay(duration);
  nyalakanBuzzer(false);
  digitalWrite(PIN_LED_MERAH, HIGH);
}

// ============================================================================
// 7. FUNGSI MANAJEMEN MEMORI EEPROM (10 SLOT KENDARAAN)
// ============================================================================
int getSlotOffset(uint8_t slot) {
  return 100 + ((slot - 1) * 15); // Slot 1 mulai di alamat 100, lebar 15 byte per slot
}

int sanitizeTrim(int val) {
  val = constrain(val, -126, 126);
  return (val / 2) * 2;
}

void saveConfigToSlot() {
  int offset = getSlotOffset(currentSlot);
  EEPROM.update(offset + 7,  activeMode);
  EEPROM.update(offset + 8,  (uint8_t)(throttleTrim + 128));
  EEPROM.update(offset + 9,  (uint8_t)(rudderTrim + 128));
  EEPROM.update(offset + 10, (uint8_t)(elevatorTrim + 128));
  EEPROM.update(offset + 11, (uint8_t)(aileronTrim + 128));
  EEPROM.update(offset + 12, activeMotorType);

  beepState = 0; beepRemaining = 0; buzzerActive = false;

  beepBlocking(100); delay(150);
  beepBlocking(100); delay(150);
  beepBlocking(300);

  Serial.print(F("[EEPROM] Konfigurasi Berhasil Disimpan ke Slot: "));
  Serial.println(currentSlot);
}

void loadModel(uint8_t slot, bool isStartup = false) {
  int offset = getSlotOffset(slot);

  if (EEPROM.read(offset) != 0xAA) {
    Serial.print(F("[EEPROM] Memformat Slot Baru: "));
    Serial.println(slot);
    EEPROM.update(offset, 0xAA);
    EEPROM.update(offset + 1, random(20, 95));
    for (int i = 0; i < 5; i++) {
      EEPROM.update(offset + 2 + i, 'A' + random(0, 26));
    }
    EEPROM.update(offset + 7,  1);   // Default: Mode 1 (Normal)
    EEPROM.update(offset + 8,  128); // Trim 0
    EEPROM.update(offset + 9,  128);
    EEPROM.update(offset + 10, 128);
    EEPROM.update(offset + 11, 128);
    EEPROM.update(offset + 12, 0);   // Default: ESC Brushless
  }

  activeChannel = EEPROM.read(offset + 1);
  for (int i = 0; i < 5; i++) {
    activePipe[i] = EEPROM.read(offset + 2 + i);
  }
  generateFHSSChannels(activeChannel);

  activeMode      = EEPROM.read(offset + 7);
  throttleTrim    = sanitizeTrim((int)EEPROM.read(offset + 8) - 128);
  rudderTrim      = sanitizeTrim((int)EEPROM.read(offset + 9) - 128);
  elevatorTrim    = sanitizeTrim((int)EEPROM.read(offset + 10) - 128);
  aileronTrim     = sanitizeTrim((int)EEPROM.read(offset + 11) - 128);
  activeMotorType = EEPROM.read(offset + 12);

  EEPROM.update(50, slot);
  currentSlot = slot;

  if (isStartup) {
    int slotFreq = SLOT_NOTES[slot - 1];
    for (int i = 0; i < slot; i++) {
      beepBlocking(80, slotFreq);
      delay(130);
    }
  }

  Serial.print(F("[EEPROM] Load Slot: ")); Serial.print(slot);
  Serial.print(F(" | Seed: ")); Serial.print(activeChannel);
  Serial.print(F(" | FHSS(84-99): "));
  for (uint8_t i = 0; i < FHSS_LEN; i++) {
    Serial.print(fhssChannels[i]); Serial.print(' ');
  }
  Serial.print(F("| Mode: ")); Serial.print(activeMode);
  Serial.print(F(" | Motor: ")); Serial.println(activeMotorType == 0 ? F("ESC") : F("MOSFET"));
}

// ============================================================================
// 8. FUNGSI PROSES BINDING (PANCARAN 10 DETIK AGRESIF 40 PAKET/DETIK DI CH 98)
// ============================================================================
void executeBindingProcess() {
  Serial.println(F("[BIND] Memulai Proses Pancaran Binding 10 Detik (Ch 98 / Anti-WiFi)..."));
  customConfigureRadio(BIND_ADDR, BIND_CH);
  cekRegisterNRF24("Mode Binding V930 (Ch 98)");

  BindPayload bp;
  memcpy(bp.pipeAddr, activePipe, 5);
  bp.opChannel = activeChannel;
  bp.checkSum  = activeChannel ^ bp.pipeAddr[0] ^ bp.pipeAddr[4];

  unsigned long bindStartTime = millis();
  unsigned long lastBindTx    = 0;
  unsigned long lastDiscoTime = 0;
  bool discoState = true;

  activeBeepFreq = FREKUENSI_BUZZER;
  nyalakanBuzzer(true);
  digitalWrite(PIN_LED_MERAH, HIGH);
  digitalWrite(PIN_LED_HIJAU, LOW);

  while (millis() - bindStartTime < 10000UL) {
    unsigned long now = millis();

    // Tembakkan paket binding setiap 25ms (~40 paket/detik) tanpa terhambat delay LED/buzzer
    if (now - lastBindTx >= 25UL) {
      lastBindTx = now;
      customRadioWrite((uint8_t*)&bp, sizeof(BindPayload), false);
    }

    // Efek disko silang Merah-Hijau + Buzzer (40ms nyala / 80ms mati)
    unsigned long discoInterval = discoState ? 40UL : 80UL;
    if (now - lastDiscoTime >= discoInterval) {
      lastDiscoTime = now;
      discoState = !discoState;
      nyalakanBuzzer(discoState);
      digitalWrite(PIN_LED_MERAH, discoState ? HIGH : LOW);
      digitalWrite(PIN_LED_HIJAU, discoState ? LOW : HIGH);
    }
  }

  nyalakanBuzzer(false);
  digitalWrite(PIN_LED_HIJAU, LOW);
  beepBlocking(500);

  // Tunggu tombol L & R dilepas agar tidak langsung memicu Save EEPROM saat masuk loop
  while (digitalRead(PIN_BTN_L) == LOW || digitalRead(PIN_BTN_R) == LOW) {
    delay(10);
  }
  Serial.println(F("[BIND] Selesai! Kembali ke Frekuensi Operasional (Ch 84-99)."));
}

// ============================================================================
// 9. KONVERSI STIK ANALOG KE DIGITAL (-127 s/d +127 DENGAN DEADZONE TENGAH)
// ============================================================================
int mapJoystick(int val, int lower, int middle, int upper) {
  val = constrain(val, lower, upper);
  int output = 0;

  if (val < middle - 15) {
    output = map(val, lower, middle - 15, -127, 0);
  } else if (val > middle + 15) {
    output = map(val, middle + 15, upper, 0, 127);
  }

  return output;
}

// ============================================================================
// 10. FUNGSI UTAMA: SETUP (DIJALANKAN 1x SAAT REMOTE DINYALAKAN)
// ============================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_LED_HIJAU, OUTPUT);
  pinMode(PIN_LED_MERAH, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BTN_L, INPUT_PULLUP);
  pinMode(PIN_BTN_R, INPUT_PULLUP);

  // Inisialisasi Pin Software SPI NRF24L01 (D9-D13)
  pinMode(PIN_RADIO_CE,   OUTPUT);
  pinMode(PIN_RADIO_CSN,  OUTPUT);
  pinMode(PIN_RADIO_MOSI, OUTPUT);
  pinMode(PIN_RADIO_MISO, INPUT);
  pinMode(PIN_RADIO_SCK,  OUTPUT);
  CE_off;
  CS_on;
  MOSI_off;
  SCK_off;

  nyalakanBuzzer(false);
  digitalWrite(PIN_LED_MERAH, HIGH);
  digitalWrite(PIN_LED_HIJAU, LOW);

  delay(50); // Tunggu tegangan pull-up tombol L & R dan modul NRF stabil

  // Cek pemicu Binding L + R di awal booting
  bool wantBind = (digitalRead(PIN_BTN_L) == LOW && digitalRead(PIN_BTN_R) == LOW);

  randomSeed(analogRead(PIN_BAT_TX) + analogRead(PIN_CHRG));

  // Muat slot terakhir dari EEPROM (lewati bip panjang booting jika sedang masuk Binding)
  uint8_t lastSlot = EEPROM.read(50);
  if (lastSlot < 1 || lastSlot > MAX_MODELS) lastSlot = 1;
  loadModel(lastSlot, !wantBind);

  // Inisialisasi & verifikasi kesehatan hardware NRF24L01 lewat Software SPI
  bool nrfResetOk = NRF24L01_Reset();
  NRF24L01_Initialize();
  if (!nrfResetOk || !cekRegisterNRF24("Inisialisasi Awal V930")) {
    Serial.println(F("[FATAL] Modul NRF24L01 Tidak Terdeteksi! Cek Kabel D9-D13 & Power 3.3V!"));
    while (1) {
      digitalWrite(PIN_LED_MERAH, !digitalRead(PIN_LED_MERAH));
      delay(100);
    }
  }

  // Jalankan Binding 10 detik di Ch 98 jika tombol L & R ditahan saat Power ON
  if (wantBind) {
    executeBindingProcess();
  }

  // Konfigurasi penuh seluruh register radio ke slot & channel FHSS pertama (84-99)
  hopIndex = 0;
  customConfigureRadio(activePipe, fhssChannels[hopIndex]);
  cekRegisterNRF24("Operasional FHSS V930 (84-99)");

  isArmed = false;
  lastAckTime = millis();
  beepBlocking(200);
  initLCD();
  Serial.println(F("[SYSTEM] TX V930 Siap Tempur (Anti-WiFi Ch 84-99). Kondisi: DISARMED."));
}

// ============================================================================
// 11. FUNGSI UTAMA: LOOP (EKSEKUSI REAL-TIME)
// ============================================================================
void loop() {
  unsigned long currentMillis = millis();
  handleAudioVisual();

  // --- A. PERINGATAN TELEMETRI BATERAI RX LEMAH ---
  static unsigned long lastAlarmTime = 0;
  if (isArmed && rxTelem.batteryStatus == 1) {
    if (currentMillis - lastAlarmTime > 2500) {
      beep(500);
      lastAlarmTime = currentMillis;
    }
  }

  // --- B. SIKLUS UTAMA KENDALI & PENGIRIMAN RADIO (TIAP 30ms / 33 Hz) ---
  if (currentMillis - lastTxTime >= TX_INTERVAL) {
    lastTxTime = currentMillis;

    // 1. Baca semua potensio stik & tombol trim
    int rawThr  = analogRead(PIN_THR);
    int rawRud  = analogRead(PIN_RUD);
    int rawEle  = analogRead(PIN_ELE);
    int rawAil  = analogRead(PIN_AIL);
    int rawTrim = analogRead(PIN_TRIM);

    bool btnL = (digitalRead(PIN_BTN_L) == LOW);
    bool btnR = (digitalRead(PIN_BTN_R) == LOW);

    // Status pengunci tombol bahu L & R
    static unsigned long btnRPressTime = 0;
    static bool btnRWasPressed         = false;
    static bool disarmHandled          = false;

    static bool btnLWasPressed         = false;
    static unsigned long btnLPressTime = 0;
    static unsigned long lastMenuTime  = 0;
    static bool menuExecuted           = false;
    static bool menuTrimReleased       = true;
    static bool slotPendingLoad        = false;
    static uint8_t pendingSlot         = 1;

    static bool comboLRHandled         = false;
    const unsigned long SHORT_CLICK_MAX = 400;

    // Reset pengunci L+R hanya setelah kedua tombol benar-benar dilepas (Anti Salah-Arm)
    if (!btnL && !btnR && comboLRHandled) {
      comboLRHandled = false;
      btnRWasPressed = false;
      btnLWasPressed = false;
    }

    // --- C0. KOMBINASI TOMBOL L + R (SIMPAN EEPROM KHUSUS SAAT DISARMED) ---
    if (btnL && btnR) {
      if (!comboLRHandled) {
        if (!isArmed && !slotPendingLoad) {
          saveConfigToSlot();
        }
        comboLRHandled = true;
        menuExecuted   = true;
        btnLWasPressed = true;
        btnRWasPressed = true;
        disarmHandled  = true;
      }
    }

    // --- C. LOGIKA TOMBOL R (ARMING / DISARMING / EMERGENCY DISARM) ---
    if (btnR && !btnL && !comboLRHandled) {
      if (!btnRWasPressed) {
        btnRPressTime  = currentMillis;
        btnRWasPressed = true;
        disarmHandled  = false;

        if (!isArmed) {
          if (rawThr > 40) {
            beepBlocking(80); delay(80); beepBlocking(80);
            Serial.println(F("[WARNING] Ditolak! Turunkan Tuas Gas Dulu!"));
          } else {
            isArmed = true;
            beep(600);
            Serial.println(F("[MOTOR] ARMED!"));
          }
          disarmHandled = true;
        } else if (isArmed && rawThr <= 40) {
          isArmed = false;
          beep(200);
          Serial.println(F("[MOTOR] DISARMED (Klik Instan Darat)"));
          disarmHandled = true;
        }
      }

      if (isArmed && !disarmHandled && (currentMillis - btnRPressTime > 600)) {
        isArmed = false;
        beep(400);
        Serial.println(F("[MOTOR] EMERGENCY DISARM! (Tahan 0.6s)"));
        disarmHandled = true;
      }
    } else if (!btnR && !comboLRHandled) {
      btnRWasPressed = false;
    }

    // --- D. LOGIKA TOMBOL L (RESET TRIM & MENU KONFIGURASI DARAT) ---
    if (btnL && !btnR && !comboLRHandled) {
      if (!btnLWasPressed) {
        btnLWasPressed   = true;
        btnLPressTime    = currentMillis;
        menuExecuted     = false;
        menuTrimReleased = (rawTrim >= 900);
        slotPendingLoad  = false;
        pendingSlot      = currentSlot;

        if (isArmed) {
          throttleTrim = 0; rudderTrim = 0; elevatorTrim = 0; aileronTrim = 0;
          beep(400);
          Serial.println(F("[TRIM] Reset Instan saat Armed!"));
          menuExecuted = true;
        }
      }

      // Menu kombinasi darat (Tahan L + Ketuk Tombol Trim berulang kali)
      if (!isArmed) {
        if (rawTrim >= 900) {
          menuTrimReleased = true;
        } else if (menuTrimReleased && (currentMillis - lastMenuTime >= 180)) {
          if (rawTrim > 460 && rawTrim < 530) { // Aileron Kanan -> Geser Slot Naik (1->10->1)
            pendingSlot      = (pendingSlot % MAX_MODELS) + 1;
            slotPendingLoad  = true;
            menuExecuted     = true;
            menuTrimReleased = false;
            lastMenuTime     = currentMillis;
            beepTone(45, SLOT_NOTES[pendingSlot - 1], true);
          } else if (rawTrim > 540 && rawTrim < 610) { // Aileron Kiri -> Geser Slot Turun (10->1->10)
            pendingSlot      = (pendingSlot == 1) ? MAX_MODELS : (pendingSlot - 1);
            slotPendingLoad  = true;
            menuExecuted     = true;
            menuTrimReleased = false;
            lastMenuTime     = currentMillis;
            beepTone(45, SLOT_NOTES[pendingSlot - 1], true);
          } else if (!slotPendingLoad && rawTrim > 380 && rawTrim < 450) { // Elevator Bawah -> ESC/MOSFET
            activeMotorType = (activeMotorType == 0) ? 1 : 0;
            triggerAnimMotor(activeMotorType);
            if (activeMotorType == 0) beepTone(150, FREKUENSI_BUZZER, true);
            else beepDouble(true);
            menuExecuted     = true;
            menuTrimReleased = false;
            lastMenuTime     = currentMillis;
          } else if (!slotPendingLoad && rawTrim > 300 && rawTrim < 360) { // Elevator Atas -> Mode (1-4)
            activeMode = (activeMode % 4) + 1;
            beepMulti(activeMode, FREKUENSI_BUZZER, 100, 140);
            menuExecuted     = true;
            menuTrimReleased = false;
            lastMenuTime     = currentMillis;
          }
        }
      }
    } else if (!btnL && !comboLRHandled) {
      if (btnLWasPressed) {
        if (!isArmed) {
          if (slotPendingLoad) {
            // Tombol L dilepas -> Muat slot, tulis ulang penuh register NRF, & konfirmasi audio-LCD
            loadModel(pendingSlot, false);
            customConfigureRadio(activePipe, fhssChannels[hopIndex]);
            triggerAnimSlot(currentSlot);
            beepMulti(currentSlot, SLOT_NOTES[currentSlot - 1], 80, 130);
            slotPendingLoad = false;
          } else if (!menuExecuted && (currentMillis - btnLPressTime < SHORT_CLICK_MAX)) {
            throttleTrim = 0; rudderTrim = 0; elevatorTrim = 0; aileronTrim = 0;
            beep(400);
            Serial.println(F("[TRIM] Reset (Klik Pendek di Darat)!"));
          }
        }
        btnLWasPressed = false;
      }
    }

    // --- E. PEMBACAAN 8 TOMBOL TRIM (NADA DINAMIS & JEDA NETRAL - DARAT & UDARA) ---
    static unsigned long lastTrimProcess = 0;
    static unsigned long trimHoldDelay   = 150;

    if (rawTrim >= 900) {
      trimHoldDelay = 150;
    }

    if (!btnL && !comboLRHandled && rawTrim < 900 && (currentMillis - lastTrimProcess >= trimHoldDelay)) {
      bool trimChanged  = false;
      bool isAxisTrim   = false;
      int activeAxisVal = 0;

      if (rawTrim < 40) {
        int nextVal = constrain(throttleTrim + 2, -126, 126);
        if (nextVal != throttleTrim) { throttleTrim = nextVal; trimChanged = true; }
      } else if (rawTrim > 80 && rawTrim < 130) {
        int nextVal = constrain(throttleTrim - 2, -126, 126);
        if (nextVal != throttleTrim) { throttleTrim = nextVal; trimChanged = true; }
      } else if (rawTrim > 140 && rawTrim < 200) {
        int nextVal = constrain(rudderTrim - 2, -126, 126);
        if (nextVal != rudderTrim) { rudderTrim = nextVal; trimChanged = true; isAxisTrim = true; activeAxisVal = rudderTrim; }
      } else if (rawTrim > 230 && rawTrim < 290) {
        int nextVal = constrain(rudderTrim + 2, -126, 126);
        if (nextVal != rudderTrim) { rudderTrim = nextVal; trimChanged = true; isAxisTrim = true; activeAxisVal = rudderTrim; }
      } else if (rawTrim > 300 && rawTrim < 360) {
        int nextVal = constrain(elevatorTrim + 2, -126, 126);
        if (nextVal != elevatorTrim) { elevatorTrim = nextVal; trimChanged = true; isAxisTrim = true; activeAxisVal = elevatorTrim; }
      } else if (rawTrim > 380 && rawTrim < 450) {
        int nextVal = constrain(elevatorTrim - 2, -126, 126);
        if (nextVal != elevatorTrim) { elevatorTrim = nextVal; trimChanged = true; isAxisTrim = true; activeAxisVal = elevatorTrim; }
      } else if (rawTrim > 460 && rawTrim < 530) {
        int nextVal = constrain(aileronTrim + 2, -126, 126);
        if (nextVal != aileronTrim) { aileronTrim = nextVal; trimChanged = true; isAxisTrim = true; activeAxisVal = aileronTrim; }
      } else if (rawTrim > 540 && rawTrim < 610) {
        int nextVal = constrain(aileronTrim - 2, -126, 126);
        if (nextVal != aileronTrim) { aileronTrim = nextVal; trimChanged = true; isAxisTrim = true; activeAxisVal = aileronTrim; }
      }

      if (trimChanged) {
        if (isAxisTrim) {
          if (activeAxisVal == 0) {
            beepTone(90, FREK_TRIM_NETRAL, false);
            trimHoldDelay = 400;
          } else {
            int trimFreq = map(abs(activeAxisVal), 2, 126, FREK_TRIM_MIN, FREK_TRIM_MAX);
            beepTone(30, trimFreq, false);
            trimHoldDelay = 150;
          }
        } else {
          beepTone(30, FREKUENSI_BUZZER, false);
          trimHoldDelay = 150;
        }
        lastTrimProcess = currentMillis;
      }
    }

    // --- F. KALKULASI STIK & PENYUSUNAN PAKET DATA (7 BYTE + ANTI-DUPLIKAT) ---
    int thrMurni = map(rawThr, 15, 680, 0, 255);
    if (rawThr <= 20) thrMurni = 0;
    thrMurni = constrain(thrMurni, 0, 255);
    int thrFinal = constrain(thrMurni + throttleTrim, 0, 255);

    int rudMurni = mapJoystick(rawRud, 11, 504, 1000);
int eleMurni = mapJoystick(rawEle, 8,  515, 1000);
int ailMurni = mapJoystick(rawAil, 10, 513, 1012);

int rudFinal = constrain(-rudMurni + rudderTrim, -127, 127);
int eleFinal = constrain( eleMurni + elevatorTrim, -127, 127);
int ailFinal = constrain(-ailMurni + aileronTrim, -127, 127);

    // Putar 4-bit counter di bit 4-7 auxFlag agar CRC selalu unik meski telemetri putus & stik diam
    static uint8_t pktSeq = 0;
    pktSeq = (pktSeq + 1) & 0x0F;

    txData.isArmed   = isArmed ? 1 : 0;
    txData.auxFlag   = (pktSeq << 4) | (activeMode & 0x0F);
    txData.motorType = activeMotorType;

    txData.throttle = (isArmed || activeMode == 4) ? (uint8_t)constrain(thrFinal, 0, 255) : 0;
    txData.rudder   = (int8_t)rudFinal;
    txData.elevator = (int8_t)eleFinal;
    txData.aileron  = (int8_t)ailFinal;

    // --- G. PENGIRIMAN RADIO & LOMPATAN FHSS (CH 84-99) ---

    bool listenTelem = (pktSeq == 0);
bool gotTelem = customRadioWrite((uint8_t*)&txData, sizeof(ControlData), listenTelem);
if (listenTelem && gotTelem) { lastAckTime = currentMillis; }

    hopIndex = (hopIndex + 1) % FHSS_LEN;
    NRF24L01_WriteReg(NRF24L01_05_RF_CH, fhssChannels[hopIndex]);

    bool isRxConnected = (currentMillis - lastAckTime < 1500);
    if (!isRxConnected) {
      rxTelem.batteryStatus = 0;
    }

    // --- PEMANTAUAN BATERAI INTERNAL TX & STATUS CHARGING TP4056 ---
    analogRead(PIN_BAT_TX);
    int rawBatTx = analogRead(PIN_BAT_TX);
    int txBatLevel = 0;

    if (rawBatTx > 600)      txBatLevel = 4;
    else if (rawBatTx > 570) txBatLevel = 3;
    else if (rawBatTx > 540) txBatLevel = 2;
    else if (rawBatTx > 515) txBatLevel = 1;
    else                     txBatLevel = 0;

    static bool alarmBatreNyangkut = false;
    if (txBatLevel == 0 && !buzzerActive) {
      unsigned long critTime = currentMillis % 1000;
      if ((critTime < 100) || (critTime > 200 && critTime < 300)) {
        activeBeepFreq = FREKUENSI_BUZZER;
        nyalakanBuzzer(true);
        alarmBatreNyangkut = true;
      } else {
        nyalakanBuzzer(false);
        alarmBatreNyangkut = false;
      }
    } else if (alarmBatreNyangkut && txBatLevel > 0) {
      nyalakanBuzzer(false);
      alarmBatreNyangkut = false;
    }

    bool isCharging = (analogRead(PIN_CHRG) < 500);

    // Perbarui tampilan layar LCD V930
    updateLCD(isArmed, thrMurni, txBatLevel, isRxConnected,
              activeMode, activeMotorType,
              throttleTrim, rudderTrim, elevatorTrim, aileronTrim,
              rudMurni, eleMurni, ailMurni, isCharging);

    // --- H. SERIAL MONITOR DEBUG STIK (HANYA DI-COMPILE SAAT AKTIFKAN_SERIAL == 1) ---
    #if AKTIFKAN_SERIAL == 1
      static int lastThr = 0, lastRud = 0, lastEle = 0, lastAil = 0, lastTrmVal = 0;
      static bool lastArmStatus = false;
      bool harusCetak = false;

      if (abs(txData.throttle - lastThr) > 2) harusCetak = true;
      if (abs(txData.rudder - lastRud) > 2)   harusCetak = true;
      if (abs(txData.elevator - lastEle) > 2) harusCetak = true;
      if (abs(txData.aileron - lastAil) > 2)  harusCetak = true;
      if (isArmed != lastArmStatus)           harusCetak = true;
      if (rawTrim < 900 && abs(rawTrim - lastTrmVal) > 10) harusCetak = true;

      if (harusCetak) {
        Serial.print(F("Link:")); Serial.print(isRxConnected ? F("OK") : F("NO"));
        Serial.print(F(" | Arm:")); Serial.print(isArmed);
        Serial.print(F(" | Thr:")); Serial.print(txData.throttle);
        Serial.print(F(" Rud:")); Serial.print(txData.rudder);
        Serial.print(F(" Ele:")); Serial.print(txData.elevator);
        Serial.print(F(" Ail:")); Serial.print(txData.aileron);
        Serial.print(F(" | BatRX:")); Serial.println(rxTelem.batteryStatus);

        lastThr = txData.throttle; lastRud = txData.rudder;
        lastEle = txData.elevator; lastAil = txData.aileron;
        lastArmStatus = isArmed;   lastTrmVal = rawTrim;
      }
    #endif
  }
}