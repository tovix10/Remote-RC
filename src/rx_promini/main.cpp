/*
 * ============================================================================
 * FIRMWARE RECEIVER (RX) - RC UNIVERSAL HYBRID (PESAWAT & MOBIL RC PROPO)
 * ============================================================================
 * Mesin Radio    : Driver Register Langsung NRF24L01 + Software SPI
 * Frekuensi      : SWEETSPOT ANTI-WIFI (Bind Ch 98 / 2498MHz | FHSS 4-Ch: 84-99)
 * Standar TX     : Universal (V930 & MC6C -> Kanan/Atas = +, Kiri/Bawah = -)
 *
 * KEMAMPUAN & FLEKSIBILITAS FIRMWARE:
 * 1. Multi-Kendaraan (1 Firmware untuk Semua):
 *    - Mode 1 (Pesawat Normal)      : Motor + Servo Elevator & Aileron
 *    - Mode 2 (Pesawat Diferensial) : Belok pakai beda kecepatan 2 motor (Expo + Anti-Stall)
 *    - Mode 3 (Pesawat V-Tail/Delta): Mixer Elevon otomatis (aktif juga saat gas 0 / gliding)
 *    - Mode 4 (Mobil / Perahu RC)   : Setir EPA, ESC Maju-Mundur, AUX1, AUX2, Lampu Belakang/Rem
 *
 * 2. Kompatibel Berbagai Hardware (Cukup Ubah Panel Konfigurasi di Bagian 0):
 *    - Saklar reverse lengkap untuk semua servo, ESC, sumbu kendali, dan diferensial motor.
 *    - Mendukung ESC Brushless maupun MOSFET PWM (Mode Pesawat).
 *    - Saklar Profil ESC Mobil (MODE_ESC_SG90):
 *        * 2 = Direct IC H-Bridge SG90 (Tanpa IC MCU Servo -> PWM langsung D5 & D6)
 *        * 1 = ESC Modif Bekas Servo SG90 (Dengan MCU -> Kurva Expo + Auto-Detach di D7)
 *        * 0 = ESC Brushed Asli 10A/20A/30A (Linier 1000-2000us di D7)
 *    - Mendukung Pro Mini 3.3V maupun 5V (Kalibrasi sensor baterai cukup ubah 1 angka).
 *    - Mendukung Buzzer Aktif (DC) maupun Pasif (tone) untuk Alarm Low Batt & Finder.
 *
 * 3. Keamanan & Radio:
 *    - FHSS 4-Channel Bebas Wi-Fi (Ch 84-99) + Auto-Binding Ch 98 + Watchdog 250ms.
 *    - Anti-Duplikat Jarak Jauh (4-bit rolling counter pada bit 4-7 auxFlag, tetap 7 byte).
 *    - Auto-Recovery Register NRF24 tiap 250ms (Tahan riak tegangan/brownout dinamo).
 *    - Failsafe Dinamis: 500ms (Pesawat Mode 1-3) & 1000ms (Mobil RC Mode 4).
 *    - Telemetri Baterai 1S + Alarm Low Batt Lokal di Pesawat + Lost Model Finder.
 *
 * ============================================================================
 * PANDUAN INSTALASI HARDWARE & PEMETAAN PIN
 * ============================================================================
 * 1. MODUL RADIO NRF24L01 (Software SPI di Port B):
 *    - VCC  -> 3.3V STABIL (LDO Terpisah! Pasang Elko 10-100uF + Keramik 104 di VCC-GND)
 *    - GND  -> GND Arduino
 *    - CE   -> Pin D9   | CSN -> Pin D10 | MOSI -> Pin D11 | MISO -> Pin D12 | SCK -> Pin D13
 *
 * 2. PIN SISTEM, INDIKATOR & SENSOR:
 *    - Pin D2 (BIND)   -> Jumper ke GND saat dinyalakan untuk Reset & Mode Binding (Ch 98)
 *    - Pin D3 (LED)    -> LED Status Heartbeat (+ Resistor 220-330 Ohm ke GND)
 *    - Pin A0 (VBATT)  -> Sensor Baterai 1S via Pembagi Tegangan 10k / 10k
 *
 * 3. PEMETAAN PIN OUTPUT BERSAMA (PESAWAT vs MOBIL RC):
 *    [Saat MODE_ESC_SG90 == 0 atau 1]:
 *    - Pin D4 (PIN_SERVO_3) : Mode 1-3: Elevator / V-Tail 1 | Mode 4: Servo Setir Kemudi
 *    - Pin D7 (PIN_SERVO_4) : Mode 1-3: Aileron  / V-Tail 2 | Mode 4: ESC Maju-Mundur (1-2ms)
 *    - Pin D5 (PIN_MOTOR_1) : Mode 1-3: Motor Kiri / Utama  | Mode 4: AUX1 (Lampu Depan & Dim)
 *    - Pin D6 (PIN_MOTOR_2) : Mode 1-3: Motor Kanan         | Mode 4: AUX2 (Musik / Klakson)
 *    - Pin D8 (PIN_BUZZER)  : Mode 1-3: Buzzer LowBatt/Find | Mode 4: Lampu Belakang & Rem
 *
 *    [Saat MODE_ESC_SG90 == 2 (Direct IC H-Bridge SG90 tanpa MCU Servo)]:
 *    - Pin D4 (PIN_SERVO_3) : Mode 1-3: Elevator / V-Tail 1 | Mode 4: Servo Setir Kemudi
 *    - Pin D5 (PIN_MOTOR_1) : Mode 1-3: Motor Kiri / Utama  | Mode 4: H-Bridge IN1 (PWM Maju)
 *    - Pin D6 (PIN_MOTOR_2) : Mode 1-3: Motor Kanan         | Mode 4: H-Bridge IN2 (PWM Mundur)
 *    - Pin D7               : Mode 1-3: Aileron  / V-Tail 2 | Mode 4: AUX1 (Lampu Depan & Dim)
 *    - Pin A1               : Mode 1-3: Tidak dipakai       | Mode 4: AUX2 (Musik / Klakson)
 *    - Pin D8 (PIN_BUZZER)  : Mode 1-3: Buzzer LowBatt/Find | Mode 4: Lampu Belakang & Rem
 * ============================================================================
 */

#include <Arduino.h>
#include <Servo.h>     // Pembangkit sinyal PWM presisi (1000-2000us) untuk Servo & ESC
#include <EEPROM.h>    // Penyimpanan permanen data Binding
#include <avr/wdt.h>   // Watchdog Timer (Otomatis restart jika sistem macet total)

// ============================================================================
// 0. PANEL KONFIGURASI MASTER (CUKUP UBAH DI SINI SEBELUM UPLOAD)
// ============================================================================

// --- A. Saklar Debugging Serial (1 = Nyala 115200 bps, 0 = Mati total saat final) ---
#define AKTIFKAN_SERIAL        0     // Ubah ke 0 saat uji final
#define AKTIFKAN_TELEMETRI     1     // 1 = Kirim telemetri saat diminta TX, 0 = Murni 1 arah
#define ALARM_BATT_MOBIL       true  // true = D8 kedip cepat saat batre mobil lemah (matikan jika A0 tidak terpasang)

// --- B. Kalibrasi Sensor Tegangan Baterai 1S & Buzzer Pesawat ---
// 6600 untuk Pro Mini 3.3V (Pesawat) | 10000 untuk Pro Mini 5.0V (Mobil)
#define BATT_MAX_MV          10000
#define LOW_BATT_1S_MV       3520  // Batas alarm baterai lemah (3520 mV = 3.52V)
#define BUZZER_RX_PASIF      false // false = Buzzer Aktif (DC), true = Buzzer Pasif (tone)

// --- C. Setelan Arah Servo & Motor Pesawat (Khusus Mode 1, 2, dan 3) ---
#define ELEV_REVERSE         false // Mode 1 & 3: Balik arah naik/turun Elevator (Pitch)
#define AIL_REVERSE          false // Mode 1 & 3: Balik arah miring kiri/kanan Aileron (Roll)
#define DIFF_REVERSE         true  // Mode 2    : Balik arah belok Diferensial 2 Motor (D5/D6)
#define SERVO3_REVERSE       false // Fisik D4  : Balik putaran Servo 3 (berguna utk Elevon/V-Tail)
#define SERVO4_REVERSE       false // Fisik D7  : Balik putaran Servo 4 (berguna utk Elevon/V-Tail)

// --- D. Setelan AUX & Lampu Belakang/Rem (Khusus Mode 4: Mobil / Perahu RC) ---
#define AUX2_MODE_PULSA        true
#define AUX2_AKTIF_LOW         true
#define AUX2_DURASI_MS         100
#define AUX2_COOLDOWN_MS       250       // Jeda pengaman anti-pemicu ganda saat stik digeser
#define AUX1_KEDIP_MS          120
#define AUX1_HOLD_DIM_MS       350       // Tahan Rudder Kanan >= 350ms -> Dim, sentak < 350ms -> Toggle
#define REM_DURASI_MS          1000
#define LAMPU_BELAKANG_REDUP   20
#define REV_BREATHE_PERIOD_MS  1400      // Periode napas halus redup-nyala LED D8 saat Gigi Mundur (R)

#define GEAR_SHIFT_THRESH      95        // Ambang Elevator (> +95 Maju D, < -95 Mundur R)
#define GEAR_SHIFT_DELAY_US    120000UL  // Jeda netral non-blocking (120.000 us = 120 ms) saat pindah D <-> R
#define THR_MOBIL_DEADZONE     15        // Batas gas dianggap 0 / diam (< 15 dari 0..255)

// --- E. Setelan Setir Mobil RC (Endpoint Adjustment / EPA Mikrodetik) ---
#define STEER_CENTER_US      1500  // Titik lurus roda depan (Sub-trim: 1400 - 1600)
#define STEER_MIN_US         1295  // Batas mentok belok KIRI
#define STEER_MAX_US         1705  // Batas mentok belok KANAN
#define STEER_REVERSE        true  // Ubah ke true jika arah belok kiri/kanan mobil terbalik

// --- F. Profil ESC Maju-Mundur Mobil RC (Cukup Ubah 1 Angka di MODE_ESC_SG90) ---
// 2 = Direct IC H-Bridge SG90 (Tanpa MCU) -> PWM langsung di D5 (IN1) & D6 (IN2), AUX1->D7, AUX2->A1
// 1 = ESC Modif Bekas Servo SG90 (MCU)    -> Kurva Expo & Auto-Detach di D7
// 0 = ESC Brushed Asli (10A/20A/30A)      -> Sinyal linier standar 1000-2000us di D7, tanpa Detach
#define MODE_ESC_SG90        1
#define ESC_DEADZONE         10    // Zona mati tengah stik (-10 s/d +10) agar tidak merayap sendiri
#define ESC_REVERSE          false // Ubah ke true jika arah maju/mundur mobil terbalik

#if MODE_ESC_SG90 == 1
  // Profil Khusus ESC Modif SG90 Utuh (Dengan IC MCU Servo)
  #define ESC_AUTO_DETACH      true
  #define ESC_EXPO_PERSEN      60    // 0 = Linier, 40-85 = Tarikan awal halus, gas atas tetap ngebut
  #define ESC_CENTER_US        1490  // Titik netral / diam dinamo
  #define ESC_MIN_US           1350  // Batas mundur penuh (-110 us dari center)
  #define ESC_MAX_US           1680  // Batas maju penuh   (+110 us dari center)
#elif MODE_ESC_SG90 == 2
  // Profil Direct IC H-Bridge SG90 (Tanpa IC MCU Servo -> PWM Hardware D5 & D6)
  #define ESC_AUTO_DETACH      false
  #define ESC_EXPO_PERSEN      60    // 0 = Linier, 40-85 = Tarikan awal halus, gas atas tetap ngebut
  #define HBRIDGE_MIN_PWM      35    // PWM awal minimum (0-255) agar motor langsung berputar halus
  #define HBRIDGE_MAX_PWM      255   // Batas kecepatan puncak (turunkan ke 180-220 jika terlalu kencang)
  #define HBRIDGE_ACTIVE_BRAKE true  // true = Rem aktif (IN1=HIGH, IN2=HIGH) saat rem/jeda gigi
#else
  // Profil Standar ESC Brushed Pabrikan
  #define ESC_AUTO_DETACH      false
  #define ESC_EXPO_PERSEN      0     // Murni linier (kode Expo tidak ikut di-compile)
  #define ESC_CENTER_US        1500
  #define ESC_MIN_US         1000
  #define ESC_MAX_US         2000
#endif

// --- Pengaman Otomatis Mode Final (Jangan Diubah) ---
#if AKTIFKAN_SERIAL == 0
  #define Serial if(false)Serial
#endif

// ============================================================================
// 1. KONFIGURASI PIN HARDWARE (ARDUINO PRO MINI)
// ============================================================================
#define PIN_BIND          2  // Jumper ke GND saat booting untuk masuk Mode Binding
#define PIN_LED           3  // Indikator Status RX (Heartbeat LED)
#define PIN_SERVO_3       4  // Mode 1-3: Servo Elevator   | Mode 4: Servo Setir Kemudi
#define PIN_MOTOR_1       5  // [PWM] Mode 1-3: Motor Kiri | Mode 4: AUX1 (atau H-Bridge IN1 jika MODE_ESC_SG90==2)
#define PIN_MOTOR_2       6  // [PWM] Mode 1-3: Motor Kanan| Mode 4: AUX2 (atau H-Bridge IN2 jika MODE_ESC_SG90==2)
#define PIN_SERVO_4       7  // Mode 1-3: Servo Aileron    | Mode 4: ESC Maju-Mundur (atau AUX1 jika MODE_ESC_SG90==2)
#define PIN_BUZZER        8  // Mode 1-3: Buzzer Alarm/Find| Mode 4: Lampu Belakang (Redup) & Rem
#define PIN_AUX2_HBRIDGE  A1 // Mode 4 (khusus MODE_ESC_SG90==2): Pengganti AUX2 (Musik/Pulsa)

// Pemetaan Otomatis Pin AUX Mode 4 Berdasarkan Profil ESC
#if MODE_ESC_SG90 == 2
  #define PIN_M4_AUX1     PIN_SERVO_4       // Pin D7
  #define PIN_M4_AUX2     PIN_AUX2_HBRIDGE  // Pin A1
#else
  #define PIN_M4_AUX1     PIN_MOTOR_1       // Pin D5
  #define PIN_M4_AUX2     PIN_MOTOR_2       // Pin D6
#endif

// Pin Software SPI NRF24L01 (Port B: PB1 s/d PB5 -> instruksi SBI/CBI atomik, aman dari D8/PB0)
#define PIN_RADIO_CE   9  // PB1 - NRF24L01 Chip Enable
#define PIN_RADIO_CSN  10 // PB2 - NRF24L01 Chip Select Not
#define PIN_RADIO_MOSI 11 // PB3 - Software SPI MOSI
#define PIN_RADIO_MISO 12 // PB4 - Software SPI MISO
#define PIN_RADIO_SCK  13 // PB5 - Software SPI SCK
#define PIN_VBATT      A0 // Sensor Tegangan Baterai 1S (Voltage Divider 10k/10k)

#define CE_on    (PORTB |= _BV(1))   // D9  HIGH
#define CE_off   (PORTB &= ~_BV(1))  // D9  LOW
#define CS_on    (PORTB |= _BV(2))   // D10 HIGH
#define CS_off   (PORTB &= ~_BV(2))  // D10 LOW
#define MOSI_on  (PORTB |= _BV(3))   // D11 HIGH
#define MOSI_off (PORTB &= ~_BV(3))  // D11 LOW
#define MISO_on  (PINB  &  _BV(4))   // Baca D12
#define SCK_on   (PORTB |= _BV(5))   // D13 HIGH
#define SCK_off  (PORTB &= ~_BV(5))  // D13 LOW

const uint8_t BIND_ADDR[5] = {'B', 'I', 'N', 'D', '0'}; // Alamat darurat statis Binding
const uint8_t BIND_CH      = 98;                        // Channel Binding Sweetspot (2498 MHz)

// ============================================================================
// 2. DRIVER REGISTER LANGSUNG NRF24L01 + SOFTWARE SPI (MODE RX)
// ============================================================================
#define R_REGISTER         0x00
#define W_REGISTER         0x20
#define ACTIVATE           0x50
#define NRF24L01_12_RX_PW_P1    0x12
#define R_RX_PAYLOAD       0x61
#define FLUSH_TX           0xE1
#define FLUSH_RX           0xE2
#define NRF_NOP            0xFF

#define NRF24L01_00_CONFIG      0x00
#define NRF24L01_01_EN_AA       0x01
#define NRF24L01_02_EN_RXADDR   0x02
#define NRF24L01_03_SETUP_AW    0x03
#define NRF24L01_04_SETUP_RETR  0x04
#define NRF24L01_05_RF_CH       0x05
#define NRF24L01_06_RF_SETUP    0x06
#define NRF24L01_07_STATUS      0x07
#define NRF24L01_0B_RX_ADDR_P1  0x0B
#define NRF24L01_1C_DYNPD       0x1C
#define NRF24L01_1D_FEATURE     0x1D

#define NRF24L01_00_EN_CRC      3

enum NRF_Bitrate {
  NRF24L01_BR_1M   = 0,
  NRF24L01_BR_2M   = 1,
  NRF24L01_BR_250K = 2
};

enum TX_Power {
  TX_POWER_5mW  = 0, // -18 dBm
  TX_POWER_20mW = 1, // -12 dBm
  TX_POWER_40mW = 2, //  -6 dBm
  TX_POWER_80mW = 3  //   0 dBm
};

#define RF_POWER TX_POWER_80mW

static uint8_t rf_setup = 0x0F;

// Transfer 1 byte Software SPI Mode 0 (~350-400 kHz, kebal kabel, noise dinamo & klon)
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

static uint8_t NRF24L01_Strobe(uint8_t state) {
  CS_off;
  uint8_t result = spi_write(state);
  CS_on;
  return result;
}

static uint8_t NRF24L01_WriteReg(uint8_t address, uint8_t data) {
  CS_off;
  spi_write(address | W_REGISTER);
  spi_write(data);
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
  spi_write(reg);
  uint8_t data = spi_read();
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

static void NRF24L01_ReadPayload(uint8_t *data, uint8_t length) {
  CS_off;
  spi_write(R_RX_PAYLOAD);
  for (uint8_t i = 0; i < length; i++) data[i] = spi_read();
  CS_on;
}

static void NRF24L01_Initialize() {
  rf_setup = 0x0F;
}

static uint8_t NRF24L01_Reset() {
  NRF24L01_FlushTx();
  NRF24L01_FlushRx();
  uint8_t status1 = NRF24L01_Strobe(NRF_NOP);
  uint8_t status2 = NRF24L01_ReadReg(NRF24L01_07_STATUS);
  NRF24L01_WriteReg(NRF24L01_00_CONFIG, _BV(NRF24L01_00_EN_CRC)); // PowerDown aman
  CE_off;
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
// 3. STRUKTUR DATA RADIO (7 BYTE - WAJIB IDENTIK DENGAN TX V930 & MC6C)
// ============================================================================
struct BindPayload {
  byte pipeAddr[5];  // Alamat rahasia 5 byte dari TX
  uint8_t opChannel; // Channel bibit FHSS dari TX
  uint8_t checkSum;  // Verifikasi XOR anti-sinyal nyasar
};

struct ControlData {
  uint8_t throttle;  // 0 sampai 255
  int8_t  rudder;    // -127 (Kiri) sampai +127 (Kanan)
  int8_t  elevator;  // -127 (Bawah) sampai +127 (Atas)
  int8_t  aileron;   // -127 (Kiri) sampai +127 (Kanan)
  uint8_t isArmed;   // 0 = Disarmed (Motor Terkunci), 1 = Armed (Siap Jalan/Terbang)
  uint8_t auxFlag;   // Bit 0-3: Mode (1-4) | Bit 4-7: 4-bit counter anti-duplikat dari TX
  uint8_t motorType; // Mode Pesawat: 0 = ESC Brushless, 1 = MOSFET PWM
};
ControlData rxData;

struct TelemetryData {
  uint8_t batteryStatus;  // 0 = Normal, 1 = Baterai Lemah (Low Batt)
  uint8_t failsafeActive; // 0 = Sinyal Aman, 1 = Failsafe Aktif
};
TelemetryData txTelem;

// ============================================================================
// 4. KONFIGURASI REGISTER RX, BACA PAKET, TELEMETRI & DIAGNOSTIK
// ============================================================================
static void customConfigureRX(const uint8_t* addr5, uint8_t channel) {
  CE_off;
  NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0F);     // PWR_UP | CRC 16-bit | PRIM_RX=1 (Mode RX)
  NRF24L01_WriteReg(NRF24L01_01_EN_AA, 0x00);      // Matikan Auto-ACK (bebas bug ESB klon)
  NRF24L01_WriteReg(NRF24L01_02_EN_RXADDR, 0x02);  // Hanya Pipe 1 aktif saat dengar paket kendali
  NRF24L01_WriteReg(NRF24L01_03_SETUP_AW, 0x03);   // Alamat 5 byte
  NRF24L01_WriteReg(NRF24L01_04_SETUP_RETR, 0x00); // Tanpa retry hardware
  NRF24L01_WriteReg(NRF24L01_05_RF_CH, channel);
  NRF24L01_SetBitrate(NRF24L01_BR_1M);
  NRF24L01_SetPower(RF_POWER);
  NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
  NRF24L01_WriteReg(NRF24L01_1D_FEATURE, 0x00);   // Static payload penuh
  NRF24L01_WriteReg(NRF24L01_1C_DYNPD, 0x00);

  NRF24L01_WriteRegisterMulti(NRF24L01_0B_RX_ADDR_P1, addr5, 5);
  NRF24L01_WriteReg(NRF24L01_12_RX_PW_P1, sizeof(ControlData)); // Static 7 byte

  NRF24L01_FlushTx();
  NRF24L01_FlushRx();
  delay(2);
  CE_on;
}

static bool customRadioAvailable() {
  uint8_t status = NRF24L01_Strobe(NRF_NOP);
  if (status == 0x00 || status == 0xFF) return false;
  uint8_t fifoStatus = NRF24L01_ReadReg(0x17); // FIFO_STATUS: bit 0 == 0 berarti RX FIFO ada isi
  return ((fifoStatus & 0x01) == 0);
}

static bool customRadioRead(uint8_t* buf, uint8_t expectedLen) {
  NRF24L01_ReadPayload(buf, expectedLen);
  NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
  return true;
}

// Kirim paket telemetri 2 byte satu arah ke alamat balik (byte 0 dibalik ^ 0x55)
static void customSendTelemetryOnce(const uint8_t* addr5, uint8_t channel, const TelemetryData* telem) {
  uint8_t revAddr[5];
  memcpy(revAddr, addr5, 5);
  revAddr[0] ^= 0x55;

  CE_off;
  NRF24L01_WriteReg(NRF24L01_05_RF_CH, channel);
  NRF24L01_WriteRegisterMulti(0x10 /* TX_ADDR */, revAddr, 5);
  NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
  NRF24L01_FlushTx();

  // Pindah ke mode TX (PRIM_RX=0, PWR_UP=1, EN_CRC | CRCO)
  NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0E);
  delayMicroseconds(140);

  CS_off;
  spi_write(0xA0 /* W_TX_PAYLOAD */);
  for (uint8_t i = 0; i < sizeof(TelemetryData); i++) spi_write(((const uint8_t*)telem)[i]);
  CS_on;

  CE_on;
  unsigned long t0 = micros();
  while (micros() - t0 < 1000UL) {
    uint8_t st = NRF24L01_ReadReg(NRF24L01_07_STATUS);
    if (st & 0x30) break; // TX_DS atau MAX_RT
  }
  CE_off;
  NRF24L01_FlushTx();

  // Wajib kembalikan segera ke mode RX Pipe 1
  NRF24L01_WriteReg(NRF24L01_00_CONFIG, 0x0F);
  NRF24L01_WriteReg(NRF24L01_07_STATUS, 0x70);
  delayMicroseconds(140);
  CE_on;
}

static bool cekRegisterNRF24(const char* label) {
  uint8_t regConfig = NRF24L01_ReadReg(NRF24L01_00_CONFIG);
  uint8_t regStatus = NRF24L01_ReadReg(NRF24L01_07_STATUS);

  #if AKTIFKAN_SERIAL == 1
    Serial.println(F("========================================"));
    Serial.print(F("[NRF CHECK] ")); Serial.println(label);
    Serial.print(F("  CONFIG   : 0x")); Serial.println(regConfig, HEX);
    Serial.print(F("  EN_RXADDR: 0x")); Serial.println(NRF24L01_ReadReg(NRF24L01_02_EN_RXADDR), HEX);
    Serial.print(F("  RF_CH    : "));   Serial.println(NRF24L01_ReadReg(NRF24L01_05_RF_CH));
    Serial.print(F("  RF_SETUP : 0x")); Serial.println(NRF24L01_ReadReg(NRF24L01_06_RF_SETUP), HEX);
    Serial.print(F("  STATUS   : 0x")); Serial.println(regStatus, HEX);
    Serial.print(F("  DYNPD    : 0x")); Serial.println(NRF24L01_ReadReg(NRF24L01_1C_DYNPD), HEX);
    Serial.print(F("  FEATURE  : 0x")); Serial.println(NRF24L01_ReadReg(NRF24L01_1D_FEATURE), HEX);
    Serial.println(F("========================================"));
  #else
    (void)label;
  #endif

  return !(regStatus == 0x00 || regStatus == 0xFF || regConfig == 0xFF);
}

// ============================================================================
// 5. OBJEK & VARIABEL GLOBAL SISTEM
// ============================================================================
Servo servo3; // Pin D4 (Elevator / V-Tail 1 / Setir Mobil)
Servo servo4; // Pin D7 (Aileron  / V-Tail 2 / ESC Maju-Mundur Mobil pada MODE_ESC_SG90 0 & 1)
Servo esc1;   // Pin D5 (ESC Brushless 1 di Mode Pesawat)
Servo esc2;   // Pin D6 (ESC Brushless 2 di Mode Pesawat)

byte myPipe[5];                 // Alamat permanen dari EEPROM
uint8_t myChannel;              // Bibit channel permanen dari EEPROM
bool isBound = false;           // Status apakah RX sudah memiliki pasangan TX
unsigned long lastRecvTime = 0; // Waktu terakhir paket valid diterima

// --- Sistem Lompatan Frekuensi (FHSS 4-Channel Sweetspot Anti-Wi-Fi: Ch 84-99) ---
const uint8_t FHSS_LEN = 4;
uint8_t fhssChannels[FHSS_LEN];
uint8_t hopIndex = 0;
unsigned long lastHopTime = 0;

void generateFHSSChannels(uint8_t seed) {
  for (uint8_t i = 0; i < FHSS_LEN; i++) {
    fhssChannels[i] = 84 + ((seed + (i * 4)) % 16);
  }
  hopIndex = 0;
}

void hopToNextChannel(unsigned long currentMillis) {
  hopIndex = (hopIndex + 1) % FHSS_LEN;
  CE_off;
  NRF24L01_WriteReg(NRF24L01_05_RF_CH, fhssChannels[hopIndex]);
  CE_on;
  lastHopTime = currentMillis;
}

// --- Status Keselamatan, Auto-Recovery & Baterai ---
bool failsafeActive = true;
bool escsAttached = false;
int currentThrottle = 0;
unsigned long lowBattTimer = 0;
unsigned long lastHealthCheck = 0;

// --- Status AUX & Lampu Rem (Khusus Mode 4 - Non-Blocking) ---
bool aux1Nyala = false;
bool kunciAux1Toggle = false;
bool kunciAux2 = false;
unsigned long waktuPulsaAux2 = 0;
bool sedangPulsaAux2 = false;
unsigned long waktuKedipAux1 = 0;
bool statusKedipAux1 = false;

bool escSebelumnyaJalan = false;
bool sedangRem = false;
unsigned long waktuMulaiRem = 0;

// --- Status Mode 4 (Perseneling Instan & AUX) ---
bool gigiMundur = false;                // false = Maju (D), true = Mundur (R)
bool sedangJedaGigi = false;            // True selama jeda pengaman perpindahan gigi D <-> R
unsigned long waktuMulaiJedaGigi = 0;   // Timestamp micros() saat gigi baru berpindah
bool kunciAux2Rudder = false;           // Cegah pemicu berulang saat Rudder Kiri ditahan
unsigned long waktuTerakhirAux2 = 0;
bool aux1RTahanAktif = false;           // Status sedang menahan Rudder Kanan
unsigned long waktuMulaiAux1R = 0;
bool aux1DimAktif = false;              // Masuk mode Dim setelah ditahan >= AUX1_HOLD_DIM_MS

void bunyikanBuzzerRX(bool nyala) {
  #if BUZZER_RX_PASIF == true
    if (nyala) tone(PIN_BUZZER, 2500);
    else noTone(PIN_BUZZER);
  #else
    digitalWrite(PIN_BUZZER, nyala ? HIGH : LOW);
  #endif
}

// ============================================================================
// 6. FUNGSI BINDING (PROSES JABAT TANGAN PERTAMA KALI DI CH 98)
// ============================================================================
void enterBindingMode() {
  Serial.println(F("[BIND] Masuk Mode Binding (Ch 98 / Anti-WiFi, Pipe1=BIND0). Menunggu TX..."));
  customConfigureRX(BIND_ADDR, BIND_CH);
  cekRegisterNRF24("Mode Binding RX (Ch 98)");

  unsigned long lastBindHealth = millis();

  while (!isBound) {
    unsigned long now = millis();

    // Auto-Recovery ringan saat mode binding (jaga-jaga jika suplai sempat drop)
    if (now - lastBindHealth >= 500UL) {
      lastBindHealth = now;
      if (NRF24L01_ReadReg(NRF24L01_00_CONFIG) != 0x0F ||
          NRF24L01_ReadReg(NRF24L01_05_RF_CH)  != BIND_CH ||
          NRF24L01_ReadReg(NRF24L01_12_RX_PW_P1) != sizeof(ControlData)) {
        Serial.println(F("[BIND] Register NRF terganggu, mengonfigurasi ulang..."));
        customConfigureRX(BIND_ADDR, BIND_CH);
      }
    }

    if (customRadioAvailable()) {
      BindPayload bp;
      if (customRadioRead((uint8_t*)&bp, sizeof(BindPayload))) {
        Serial.println(F("[BIND] Paket 7-byte diterima, memverifikasi checksum..."));
        uint8_t calcSum = bp.opChannel ^ bp.pipeAddr[0] ^ bp.pipeAddr[4];
        if (bp.checkSum == calcSum) {
          myChannel = bp.opChannel;
          memcpy(myPipe, bp.pipeAddr, 5);

          EEPROM.update(0, 0xBB);
          EEPROM.update(1, myChannel);
          for (int i = 0; i < 5; i++) EEPROM.update(2 + i, myPipe[i]);

          isBound = true;
          Serial.println(F("[BIND] Sukses! Data tersimpan di EEPROM."));
          bunyikanBuzzerRX(true);
          delay(1000);
          bunyikanBuzzerRX(false);
        } else {
          Serial.println(F("[BIND] Checksum tidak cocok, mengabaikan paket..."));
        }
      }
    }
    digitalWrite(PIN_LED, (now % 200) < 100);
  }
}

// ============================================================================
// 7. FUNGSI UTAMA: SETUP (DIJALANKAN SEKALI SAAT RX DINYALAKAN)
// ============================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_MOTOR_1, OUTPUT);
  pinMode(PIN_MOTOR_2, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_MOTOR_1, LOW);
  digitalWrite(PIN_MOTOR_2, LOW);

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

  delay(50); // Tunggu modul NRF24 & LDO 3.3V stabil

  // 1. Inisialisasi & Verifikasi Hardware Radio NRF24L01
  bool nrfResetOk = NRF24L01_Reset();
  NRF24L01_Initialize();
  if (!nrfResetOk || !cekRegisterNRF24("Inisialisasi Awal RX")) {
    Serial.println(F("[FATAL] Radio NRF24 Tidak Merespon SPI! Cek Kabel D9-D13 & Power 3.3V!"));
    while (1) {
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
      delay(100);
    }
  }

  // 2. Cek Memori Binding EEPROM & Tombol Reset Binding (Pin D2)
  pinMode(PIN_BIND, INPUT_PULLUP);
  if (EEPROM.read(0) != 0xBB || digitalRead(PIN_BIND) == LOW) {
    enterBindingMode();
  } else {
    myChannel = EEPROM.read(1);
    for (int i = 0; i < 5; i++) myPipe[i] = EEPROM.read(2 + i);
    isBound = true;
    Serial.println(F("[SYSTEM] Load Data Binding dari EEPROM."));
  }

  // 3. Pembacaan Awal Tegangan Baterai 1S
  analogRead(PIN_VBATT);
  delay(5);
  #if AKTIFKAN_SERIAL == 1
    uint16_t initialMilliVolt = map(analogRead(PIN_VBATT), 0, 1023, 0, BATT_MAX_MV);
    Serial.print(F("[BATT 1S] Tegangan Awal: "));
    Serial.print(initialMilliVolt);
    Serial.print(F(" mV | Batas Alarm: "));
    Serial.print(LOW_BATT_1S_MV);
    Serial.println(F(" mV"));
  #endif

  // 4. Racik & Aktifkan Saluran FHSS Pertama (Sweetspot Anti-Wi-Fi: Ch 84-99)
  generateFHSSChannels(myChannel);
  #if AKTIFKAN_SERIAL == 1
    Serial.print(F("[FHSS] Daftar 4 Channel RX (84-99): "));
    for (uint8_t i = 0; i < FHSS_LEN; i++) {
      Serial.print(fhssChannels[i]);
      Serial.print(F(" "));
    }
    Serial.println();
  #endif

  hopIndex = 0;
  customConfigureRX(myPipe, fhssChannels[hopIndex]);
  cekRegisterNRF24("Operasional FHSS RX (84-99)");

  txTelem.batteryStatus = 0;
  txTelem.failsafeActive = 1;
  lastHopTime = millis();
  lastHealthCheck = millis();

  // 5. Inisialisasi Aman Pin Servo & ESC Saat Booting
  servo3.writeMicroseconds(STEER_CENTER_US);
  servo3.attach(PIN_SERVO_3);

  #if MODE_ESC_SG90 == 2
    pinMode(PIN_M4_AUX1, OUTPUT);
    digitalWrite(PIN_M4_AUX1, LOW);
    pinMode(PIN_M4_AUX2, OUTPUT);
    digitalWrite(PIN_M4_AUX2, AUX2_AKTIF_LOW ? HIGH : LOW);
  #elif ESC_AUTO_DETACH
    pinMode(PIN_SERVO_4, OUTPUT);
    digitalWrite(PIN_SERVO_4, LOW);
  #else
    servo4.writeMicroseconds(ESC_CENTER_US);
    servo4.attach(PIN_SERVO_4);
  #endif

  // 6. Aktifkan Watchdog Timer 250ms
  wdt_enable(WDTO_250MS);
  Serial.print(F("[SYSTEM] RX Siap (Anti-WiFi Ch 84-99 + Auto-Recovery) | ESC Mobil: "));
  #if MODE_ESC_SG90 == 2
    Serial.println(F("DIRECT H-BRIDGE SG90 (PWM D5/D6)"));
  #elif MODE_ESC_SG90 == 1
    Serial.println(F("SG90 MCU + EXPO (D7)"));
  #else
    Serial.println(F("BRUSHED ASLI (D7)"));
  #endif
}

// ============================================================================
// 8. FUNGSI UTAMA: LOOP (EKSEKUSI REAL-TIME)
// ============================================================================
void loop() {
  wdt_reset();
  unsigned long currentMillis = millis();

  // --- A0. AUTO-RECOVERY REGISTER NRF24 (ANTI-BROWNOUT / RESET DIAM-DIAM) ---
  if (currentMillis - lastHealthCheck >= 250UL) {
    lastHealthCheck = currentMillis;
    uint8_t regCfg = NRF24L01_ReadReg(NRF24L01_00_CONFIG);
    uint8_t regCh  = NRF24L01_ReadReg(NRF24L01_05_RF_CH);
    uint8_t regPw1 = NRF24L01_ReadReg(NRF24L01_12_RX_PW_P1);

    if (regCfg != 0x0F || regCh != fhssChannels[hopIndex] || regPw1 != sizeof(ControlData)) {
      Serial.println(F("[AUTO-RECOVERY] Register NRF tereset/glitch! Memulihkan tanpa reboot..."));
      customConfigureRX(myPipe, fhssChannels[hopIndex]);
    }
  }

  // --- A. PENERIMAAN DATA DARI TX ---
  if (customRadioAvailable()) {
    if (customRadioRead((uint8_t*)&rxData, sizeof(ControlData))) {
      // Ambil 4-bit counter (bit 4-7) sebelum dipotong agar hanya menyisakan Mode (bit 0-3)
      uint8_t pktSeq = (rxData.auxFlag >> 4) & 0x0F;
      rxData.auxFlag &= 0x0F;
      lastRecvTime = currentMillis;

      // Pengaman Anti-Hang NRF24 (dan info paket/detik saat Serial Debug aktif)
      static int packetCount = 0;
      static unsigned long lastCountTime = 0;
      packetCount++;

      if (currentMillis - lastCountTime >= 1000) {
        #if AKTIFKAN_SERIAL == 1
          Serial.print(F("[FHSS INFO] Paket/detik: "));
          Serial.print(packetCount);
          Serial.print(F(" | Batt: "));
          Serial.print(map(analogRead(PIN_VBATT), 0, 1023, 0, BATT_MAX_MV));
          Serial.print(F(" mV | Mode: "));
          Serial.print(rxData.auxFlag);
          Serial.print(F(" | Ch: "));
          Serial.println(fhssChannels[hopIndex]);
        #endif

        if (packetCount > 100) {
          Serial.println(F("[FATAL] NRF HANG TERDETEKSI! Memaksa Watchdog Reset..."));
          while (1);
        }
        packetCount = 0;
        lastCountTime = currentMillis;
      }

      if (failsafeActive) {
        failsafeActive = false;
        rxData.isArmed = 0;
        bunyikanBuzzerRX(false);
        Serial.println(F("[RADIO] Link Tersambung Kembali. Motor Terkunci Otomatis."));
      }

      uint16_t currentMilliVolt = map(analogRead(PIN_VBATT), 0, 1023, 0, BATT_MAX_MV);
      if (currentMilliVolt <= LOW_BATT_1S_MV) {
        if (lowBattTimer == 0) lowBattTimer = currentMillis;
        if (currentMillis - lowBattTimer >= 2000) txTelem.batteryStatus = 1;
      } else {
        lowBattTimer = 0;
        txTelem.batteryStatus = 0;
      }

      txTelem.failsafeActive = 0;

      // Kirim telemetri 2 byte hanya pada slot pktSeq == 0 agar jendela dengar TX tertebak
      #if AKTIFKAN_TELEMETRI == 1
        if (pktSeq == 0) {
          delayMicroseconds(450);
          customSendTelemetryOnce(myPipe, fhssChannels[hopIndex], &txTelem);
        }
      #else
        (void)pktSeq;
      #endif

      currentMillis = millis();
      lastRecvTime  = currentMillis;
      hopToNextChannel(currentMillis);
    }
  }

  // --- A2. PENJAGA SINKRONISASI & SWEEP RESCUE FHSS ---
  unsigned long timeSinceLastRecv = currentMillis - lastRecvTime;
  unsigned long timeOnThisChannel = currentMillis - lastHopTime;

  if (timeSinceLastRecv < 150) {
    if (timeOnThisChannel >= 35) hopToNextChannel(currentMillis);
  } else {
    if (timeOnThisChannel >= 9)  hopToNextChannel(currentMillis);
  }

  // --- B. LOGIKA FAILSAFE DINAMIS (500ms PESAWAT, 1000ms MOBIL RC) ---
  unsigned long batasFailsafe = (rxData.auxFlag == 4) ? 1000 : 500;
  if (currentMillis - lastRecvTime > batasFailsafe) {
    if (!failsafeActive) {
      Serial.println(F("[FAILSAFE] Sinyal Hilang! Memicu Failsafe."));
      failsafeActive = true;
      NRF24L01_FlushTx();
      rxData.isArmed = 0;
      rxData.throttle = 0;
      currentThrottle = 0;

      esc1.detach(); esc2.detach();
      escsAttached = false;
      pinMode(PIN_MOTOR_1, OUTPUT);
      pinMode(PIN_MOTOR_2, OUTPUT);

      if (rxData.auxFlag == 4) {
        digitalWrite(PIN_BUZZER, LOW); // Matikan lampu belakang/rem saat failsafe
        sedangPulsaAux2 = false;
        sedangRem = false;
        escSebelumnyaJalan = false;
        gigiMundur = false;
        sedangJedaGigi = false;
        aux1DimAktif = false;
        servo3.writeMicroseconds(STEER_CENTER_US);

        #if MODE_ESC_SG90 == 2
          digitalWrite(PIN_MOTOR_1, LOW);
          digitalWrite(PIN_MOTOR_2, LOW);
          pinMode(PIN_M4_AUX1, OUTPUT);
          pinMode(PIN_M4_AUX2, OUTPUT);
          digitalWrite(PIN_M4_AUX1, LOW);
          digitalWrite(PIN_M4_AUX2, AUX2_AKTIF_LOW ? HIGH : LOW);
        #else
          digitalWrite(PIN_MOTOR_1, LOW);
          digitalWrite(PIN_MOTOR_2, AUX2_AKTIF_LOW ? HIGH : LOW);
          if (ESC_AUTO_DETACH) {
            if (servo4.attached()) {
              servo4.detach();
              pinMode(PIN_SERVO_4, OUTPUT);
              digitalWrite(PIN_SERVO_4, LOW);
            }
          } else {
            if (!servo4.attached()) servo4.attach(PIN_SERVO_4);
            servo4.writeMicroseconds(ESC_CENTER_US);
          }
        #endif
      } else {
        if (!servo4.attached()) servo4.attach(PIN_SERVO_4);
        digitalWrite(PIN_MOTOR_1, LOW);
        digitalWrite(PIN_MOTOR_2, LOW);
        servo3.write(90);
        servo4.write(90);
      }
    }
    txTelem.failsafeActive = 1;

    // Lost Model Finder: Hanya aktif untuk Pesawat (1x bip panjang tiap 2 detik)
    if (rxData.auxFlag != 4) {
      if (currentMillis - lastRecvTime > 15000) {
        bunyikanBuzzerRX((currentMillis % 2000) < 300);
      } else {
        bunyikanBuzzerRX(false);
      }
    }
  }

  // --- C. EKSEKUSI PENGGERAK (HANYA BERJALAN SAAT SINYAL AMAN) ---
  if (!failsafeActive) {

    // ========================================================================
    // JALUR MODE 4: MOBIL / PERAHU RC PROPO, AUX & LAMPU BELAKANG/REM
    // ========================================================================
    if (rxData.auxFlag == 4) {
      if (escsAttached) {
        esc1.detach(); esc2.detach();
        pinMode(PIN_MOTOR_1, OUTPUT);
        pinMode(PIN_MOTOR_2, OUTPUT);
        escsAttached = false;
      }

      #if MODE_ESC_SG90 == 2
        if (servo4.attached()) servo4.detach();
        pinMode(PIN_MOTOR_1, OUTPUT);
        pinMode(PIN_MOTOR_2, OUTPUT);
        pinMode(PIN_M4_AUX1, OUTPUT);
        pinMode(PIN_M4_AUX2, OUTPUT);
      #endif

      // 1. Baca status baterai mobil (jika saklar aktif)
      bool lowBattAktif = false;
      #if ALARM_BATT_MOBIL == true
        uint16_t mvBatt = map(analogRead(PIN_VBATT), 0, 1023, 0, BATT_MAX_MV);
        if (mvBatt <= LOW_BATT_1S_MV) {
          if (lowBattTimer == 0) lowBattTimer = currentMillis;
          if (currentMillis - lowBattTimer >= 2000UL) lowBattAktif = true;
        } else {
          lowBattTimer = 0;
          lowBattAktif = false;
        }
      #endif

      // 2. Perseneling D/R Instan via Elevator (-127..+127) Tanpa Turunkan Throttle
      bool targetMundur = gigiMundur;
      if (rxData.elevator > GEAR_SHIFT_THRESH) {
        targetMundur = false; // Gigi Maju (D)
      } else if (rxData.elevator < -GEAR_SHIFT_THRESH) {
        targetMundur = true;  // Gigi Mundur (R)
      }

      // Picu jeda pengaman non-blocking hanya saat terjadi transisi D -> R atau R -> D
      if (targetMundur != gigiMundur) {
        gigiMundur = targetMundur;
        sedangJedaGigi = true;
        waktuMulaiJedaGigi = micros();
      }

      if (sedangJedaGigi && (micros() - waktuMulaiJedaGigi >= GEAR_SHIFT_DELAY_US)) {
        sedangJedaGigi = false;
      }

      // 3. Setir Kemudi (Aileron -> Pin D4)
      int steerInput = STEER_REVERSE ? -rxData.aileron : rxData.aileron;
      int outS3 = (steerInput < 0)
        ? map(steerInput, -127, 0, STEER_MIN_US, STEER_CENTER_US)
        : map(steerInput, 0, 127, STEER_CENTER_US, STEER_MAX_US);
      outS3 = constrain(outS3, 1000, 2000);

      // 4. Kalkulasi Kurva Gas & Output ESC / Direct H-Bridge
      bool gasDiNol = (rxData.throttle < THR_MOBIL_DEADZONE);
      bool escJalan = false;

      #if MODE_ESC_SG90 == 2
        uint8_t outPwm = 0;
      #else
        int outS4 = ESC_CENTER_US;
      #endif

      if (rxData.isArmed == 1 && !sedangJedaGigi && !gasDiNol) {
        escJalan = true;
        const long maxMag = 255 - THR_MOBIL_DEADZONE;
        long mag = constrain((long)rxData.throttle, (long)THR_MOBIL_DEADZONE, 255L) - THR_MOBIL_DEADZONE;
        long expoMag = mag;

        #if ESC_EXPO_PERSEN > 0
          long cubic = (mag * mag * mag) / (maxMag * maxMag);
          expoMag = ((mag * (100L - ESC_EXPO_PERSEN)) + (cubic * ESC_EXPO_PERSEN)) / 100L;
        #endif

        #if MODE_ESC_SG90 == 2
          outPwm = (uint8_t)constrain(map(expoMag, 0, maxMag, HBRIDGE_MIN_PWM, HBRIDGE_MAX_PWM), 0, 255);
        #else
          int dir = ESC_REVERSE ? -1 : 1;
          if (!gigiMundur) {
            outS4 = (dir > 0)
              ? map(expoMag, 0, maxMag, ESC_CENTER_US, ESC_MAX_US)
              : map(expoMag, 0, maxMag, ESC_CENTER_US, ESC_MIN_US);
          } else {
            outS4 = (dir > 0)
              ? map(expoMag, 0, maxMag, ESC_CENTER_US, ESC_MIN_US)
              : map(expoMag, 0, maxMag, ESC_CENTER_US, ESC_MAX_US);
          }
          outS4 = constrain(outS4, 1000, 2000);
        #endif
      }

      // 5. Deteksi Rem Normal (nyala terang REM_DURASI_MS setelah lepas gas saat bergerak)
      if (escJalan) {
        sedangRem = false;
      } else if (escSebelumnyaJalan && !sedangJedaGigi) {
        sedangRem = true;
        waktuMulaiRem = currentMillis;
      }
      escSebelumnyaJalan = escJalan;
      if (sedangRem && (currentMillis - waktuMulaiRem >= REM_DURASI_MS)) {
        sedangRem = false;
      }

      // 6. Rudder Kiri (< -80): Khusus AUX2 (Musik/Klakson) - tetap aktif saat Disarmed
      static bool aux2SaklarNyala = false;
      if (rxData.rudder < -80) {
        if (!kunciAux2Rudder && (currentMillis - waktuTerakhirAux2 >= AUX2_COOLDOWN_MS)) {
          kunciAux2Rudder = true;
          waktuTerakhirAux2 = currentMillis;
          if (AUX2_MODE_PULSA) {
            sedangPulsaAux2 = true;
            waktuPulsaAux2 = currentMillis;
            digitalWrite(PIN_M4_AUX2, AUX2_AKTIF_LOW ? LOW : HIGH);
          } else {
            aux2SaklarNyala = !aux2SaklarNyala;
            digitalWrite(PIN_M4_AUX2, aux2SaklarNyala ? (AUX2_AKTIF_LOW ? LOW : HIGH)
                                                      : (AUX2_AKTIF_LOW ? HIGH : LOW));
          }
        }
      } else if (rxData.rudder > -30) {
        kunciAux2Rudder = false;
      }

      if (AUX2_MODE_PULSA && sedangPulsaAux2 && (currentMillis - waktuPulsaAux2 >= AUX2_DURASI_MS)) {
        sedangPulsaAux2 = false;
        digitalWrite(PIN_M4_AUX2, AUX2_AKTIF_LOW ? HIGH : LOW);
      }

      // 7. Rudder Kanan (> 80): Toggle Lampu (sentak < 350ms) & Dim (tahan >= 350ms)
      if (rxData.rudder > 80) {
        if (!aux1RTahanAktif) {
          aux1RTahanAktif = true;
          waktuMulaiAux1R = currentMillis;
          aux1DimAktif = false;
        } else if (!aux1DimAktif && (currentMillis - waktuMulaiAux1R >= AUX1_HOLD_DIM_MS)) {
          aux1DimAktif = true;
          waktuKedipAux1 = currentMillis;
          statusKedipAux1 = true;
        }
      } else if (rxData.rudder < 30 && aux1RTahanAktif) {
        if (!aux1DimAktif && (currentMillis - waktuMulaiAux1R < AUX1_HOLD_DIM_MS)) {
          aux1Nyala = !aux1Nyala; // Sentak singkat -> Toggle ON/OFF lampu
        }
        aux1RTahanAktif = false;
        aux1DimAktif = false;
        statusKedipAux1 = false;
      }

      if (aux1DimAktif) {
        if (currentMillis - waktuKedipAux1 >= AUX1_KEDIP_MS) {
          waktuKedipAux1 = currentMillis;
          statusKedipAux1 = !statusKedipAux1;
        }
        digitalWrite(PIN_M4_AUX1, statusKedipAux1 ? HIGH : LOW);
      } else {
        digitalWrite(PIN_M4_AUX1, aux1Nyala ? HIGH : LOW);
      }

      // 8. Lampu Belakang Pin D8 (Prioritas: #1 Low Batt, #2 Jeda Gigi / Rem, #3 Mundur Breathing, #4 Kota Redup)
      if (lowBattAktif) {
        digitalWrite(PIN_BUZZER, ((currentMillis % 200UL) < 100UL) ? HIGH : LOW);
      } else if (sedangJedaGigi || sedangRem) {
        digitalWrite(PIN_BUZZER, HIGH);
      } else if (gigiMundur) {
        uint16_t phase = currentMillis % REV_BREATHE_PERIOD_MS;
        uint16_t half  = REV_BREATHE_PERIOD_MS / 2;
        uint8_t dutyPct = (phase < half)
          ? map(phase, 0, half, 5, 95)
          : map(phase, half, REV_BREATHE_PERIOD_MS, 95, 5);
        const uint16_t onTimeUs = (4096UL * dutyPct) / 100;
        digitalWrite(PIN_BUZZER, ((micros() & 4095) < onTimeUs) ? HIGH : LOW);
      } else if (aux1Nyala) {
        const uint16_t onTimeUs = (4096UL * LAMPU_BELAKANG_REDUP) / 100;
        digitalWrite(PIN_BUZZER, ((micros() & 4095) < onTimeUs) ? HIGH : LOW);
      } else {
        digitalWrite(PIN_BUZZER, LOW);
      }

      // 9. Update Servo Setir & Penggerak Utama (Direct H-Bridge PWM vs Servo Pulse ESC)
      servo3.writeMicroseconds(outS3);

      #if MODE_ESC_SG90 == 2
        if (escJalan) {
          bool majuFisik = ESC_REVERSE ? gigiMundur : !gigiMundur;
          if (majuFisik) {
            digitalWrite(PIN_MOTOR_2, LOW);
            analogWrite(PIN_MOTOR_1, outPwm);
          } else {
            digitalWrite(PIN_MOTOR_1, LOW);
            analogWrite(PIN_MOTOR_2, outPwm);
          }
        } else {
          #if HBRIDGE_ACTIVE_BRAKE == true
            if (sedangJedaGigi || sedangRem) {
              digitalWrite(PIN_MOTOR_1, HIGH);
              digitalWrite(PIN_MOTOR_2, HIGH); // Rem Aktif (kunci terminal motor)
            } else {
              digitalWrite(PIN_MOTOR_1, LOW);
              digitalWrite(PIN_MOTOR_2, LOW);  // Netral / Bebas
            }
          #else
            digitalWrite(PIN_MOTOR_1, LOW);
            digitalWrite(PIN_MOTOR_2, LOW);
          #endif
        }
      #else
        if (escJalan) {
          if (!servo4.attached()) servo4.attach(PIN_SERVO_4);
          servo4.writeMicroseconds(outS4);
        } else {
          if (ESC_AUTO_DETACH) {
            if (servo4.attached()) {
              servo4.detach();
              pinMode(PIN_SERVO_4, OUTPUT);
              digitalWrite(PIN_SERVO_4, LOW);
            }
          } else {
            if (!servo4.attached()) servo4.attach(PIN_SERVO_4);
            servo4.writeMicroseconds(ESC_CENTER_US);
          }
        }
      #endif
    }
    // ========================================================================
    // JALUR MODE 1, 2, DAN 3: PESAWAT RC (UTUH & TERISOLASI)
    // ========================================================================
    else {
      // Alarm Low Battery lokal di pesawat (Pola: bip-bip 2x tiap 2 detik, beda dengan Finder)
      if (txTelem.batteryStatus == 1) {
        unsigned int siklus = currentMillis % 2000;
        bool bunyiLowBatt = (siklus < 120) || (siklus >= 220 && siklus < 340);
        bunyikanBuzzerRX(bunyiLowBatt);
      } else {
        bunyikanBuzzerRX(false);
      }

      // 1. Throttle Slew-Rate Limiter
      int targetThrottle = rxData.isArmed ? rxData.throttle : 0;

      if (targetThrottle > currentThrottle) {
        static unsigned long lastSlewTime = 0;
        const unsigned int SLEW_INTERVAL = 5;
        const int SLEW_STEP = 2;

        if (currentMillis - lastSlewTime >= SLEW_INTERVAL) {
          currentThrottle += SLEW_STEP;
          if (currentThrottle > targetThrottle) currentThrottle = targetThrottle;
          lastSlewTime = currentMillis;
        }
      } else {
        currentThrottle = targetThrottle;
      }

      // 2. Mixer Aerodinamika & Kontrol Reverse Sumbu (Aktif walau gas nol / gliding)
      int elevIn = ELEV_REVERSE ? -rxData.elevator : rxData.elevator;
      int ailIn  = AIL_REVERSE  ? -rxData.aileron  : rxData.aileron;

      int outM1 = 0, outM2 = 0;
      int outS3 = 90, outS4 = 90;

      switch (rxData.auxFlag) {
        case 1: // PESAWAT NORMAL (Elevator + Aileron)
          if (currentThrottle >= 10) {
            outM1 = currentThrottle;
            outM2 = currentThrottle;
          }
          outS3 = map(elevIn, -127, 127, 45, 135);
          outS4 = map(ailIn,  -127, 127, 45, 135);
          break;

        case 2: // DIFERENSIAL PROPORTIONAL (Expo + Kompensasi Gas Penuh + Anti-Stall)
          if (currentThrottle >= 10) {
            long diffInput = DIFF_REVERSE ? -rxData.aileron : rxData.aileron;
            int16_t ailExpo = (diffInput + ((diffInput * abs(diffInput)) / 127)) / 2;
            int16_t maxDiff = ((currentThrottle * 70) / 100) + 15;
            int16_t diff = (ailExpo * maxDiff) / 127;

            outM1 = currentThrottle + diff;
            outM2 = currentThrottle - diff;

            if (outM1 > 255) { outM2 -= (outM1 - 255); outM1 = 255; }
            if (outM2 > 255) { outM1 -= (outM2 - 255); outM2 = 255; }

            if (currentThrottle > 25) {
              if (outM1 < 15) outM1 = 15;
              if (outM2 < 15) outM2 = 15;
            }
          }
          outS3 = 90;
          outS4 = 90;
          break;

        case 3: // V-TAIL / ELEVON (Mixer tetap bekerja saat gas nol untuk cek darat & gliding)
          if (currentThrottle >= 10) {
            outM1 = currentThrottle;
            outM2 = currentThrottle;
          }
          outS3 = map(elevIn + ailIn, -254, 254, 45, 135);
          outS4 = map(elevIn - ailIn, -254, 254, 45, 135);
          break;
      }

      // Pembalik arah putar fisik Servo 3 (D4) & Servo 4 (D7)
      if (SERVO3_REVERSE) outS3 = 180 - outS3;
      if (SERVO4_REVERSE) outS4 = 180 - outS4;

      outM1 = constrain(outM1, 0, 255);
      outM2 = constrain(outM2, 0, 255);

      // 3. Distribusi Output Hybrid (ESC Brushless vs MOSFET PWM)
      if (rxData.motorType == 0) {
        if (!escsAttached) {
          esc1.attach(PIN_MOTOR_1); esc2.attach(PIN_MOTOR_2);
          escsAttached = true;
        }
        if (!rxData.isArmed) {
          esc1.writeMicroseconds(1000); esc2.writeMicroseconds(1000);
        } else {
          esc1.writeMicroseconds(map(outM1, 0, 255, 1000, 2000));
          esc2.writeMicroseconds(map(outM2, 0, 255, 1000, 2000));
        }
      } else {
        if (escsAttached) {
          esc1.detach(); esc2.detach();
          pinMode(PIN_MOTOR_1, OUTPUT); pinMode(PIN_MOTOR_2, OUTPUT);
          escsAttached = false;
        }
        analogWrite(PIN_MOTOR_1, outM1);
        analogWrite(PIN_MOTOR_2, outM2);
      }

      // 4. Update Servo Sayap Pesawat
      if (!servo4.attached()) servo4.attach(PIN_SERVO_4);
      servo3.write(constrain(outS3, 45, 135));
      servo4.write(constrain(outS4, 45, 135));
    }
  }

  // --- D. SMART LED HEARTBEAT (INDIKATOR STATUS REAL-TIME) ---
  int cycle = currentMillis % 1000;
  if (failsafeActive) {
    digitalWrite(PIN_LED, (cycle < 500) ? HIGH : LOW); // Kedip santai (Failsafe)
  } else if (rxData.isArmed) {
    digitalWrite(PIN_LED, (cycle < 50) ? LOW : HIGH);  // Nyala terang, kedut mati (Armed)
  } else {
    digitalWrite(PIN_LED, (cycle < 50) ? HIGH : LOW);  // Mati, kedut nyala (Disarmed)
  }
}