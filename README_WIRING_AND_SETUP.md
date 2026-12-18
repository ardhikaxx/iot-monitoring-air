# Sistem Filter Multimedia Portable Berbasis IoT untuk Pengolahan dan Monitoring Kualitas Air Sungai

Dokumentasi lengkap wiring hardware, pemetaan GPIO **ESP32 ESP-32S DOIT CP2102 Type-C (38 Pin)**, kalibrasi sensor, konfigurasi Firebase Realtime Database, provisioning WiFi, serta panduan pengujian bertahap.

---

## 1. Pemetaan GPIO ESP32 38 Pin (Wajib Konsisten dengan Firmware)

| Komponen | Fungsi | GPIO ESP32 | Tipe / Catatan |
|---|---|---|---|
| **Turbidity INLET** | Analog ADC1 | **GPIO36 (VP)** | Input only, ADC1_CH0 (aman saat WiFi aktif) |
| **pH Meter PH-4502C INLET** | Analog ADC1 | **GPIO39 (VN)** | Input only, ADC1_CH3 (aman saat WiFi aktif) |
| **DS18B20 INLET** | OneWire DATA | **GPIO4** | Bus OneWire bersama, identifikasi via ROM Address |
| **DS18B20 OUTLET** | OneWire DATA bersama | **GPIO4** | Paralel pada jalur yang sama dengan 1x pull-up 4.7 kOhm ke 3.3V |
| **YF-S201 Water Flow INLET** | Pulse / Interrupt | **GPIO27** | Input digital interrupt (falling/rising edge) |
| **Turbidity OUTLET** | Analog ADC1 | **GPIO34** | Input only, ADC1_CH6 (aman saat WiFi aktif) |
| **pH Meter PH-4502C OUTLET** | Analog ADC1 | **GPIO35** | Input only, ADC1_CH7 (aman saat WiFi aktif) |
| **LCD 16x2 I2C** | SDA | **GPIO21** | I2C Data (cek alamat 0x27 atau 0x3F) |
| **LCD 16x2 I2C** | SCL | **GPIO22** | I2C Clock |
| **Relay Channel 1 (IN1)** | Pompa Air INLET | **GPIO25** | Output digital, default OFF saat startup |
| **Relay Channel 2 (IN2)** | Pompa Air OUTLET | **GPIO26** | Output digital, default OFF saat startup |
| **Lampu LED UV DC** | MOSFET Gate Control | **GPIO18** | Output digital ke Gate MOSFET logic-level, default OFF |

> **Peringatan Pin Terlarang:**
> - **GPIO6–GPIO11**: Terhubung ke flash internal ESP32 (JANGAN DIGUNAKAN).
> - **GPIO0, GPIO2, GPIO5, GPIO12, GPIO15**: Pin strapping/boot ESP32 (hindari untuk aktuator).
> - **GPIO34, GPIO35, GPIO36, GPIO39**: Hanya mendukung **INPUT** (tidak bisa dijadikan output).
> - **ADC2**: Jangan digunakan untuk sensor analog karena bentrok dengan WiFi.

---

## 2. Wiring Detail Setiap Komponen & Keselamatan Hardware

### A. Sensor Turbidity INLET (GPIO36) & OUTLET (GPIO34)
Modul sensor turbidity umumnya bekerja pada **VCC = 5V** dan menghasilkan output analog **0V – 4.5V**. **Jangan pernah menghubungkan output >3.3V langsung ke GPIO ESP32!**
- **VCC Sensor** -> `5V` (dari power supply 5V teregulasi)
- **GND Sensor** -> `GND` (Common Ground dengan ESP32)
- **AO (Analog Out)** -> Rangkaian pembagi tegangan (Voltage Divider):
  - `AO` -> Resistor **R1 (1.8 kOhm)** -> Titik tengah -> **GPIO36** (INLET) / **GPIO34** (OUTLET)
  - Titik tengah -> Resistor **R2 (3.3 kOhm)** -> `GND`
  - *Rasio*: $V_{out} = V_{in} \times \frac{3.3}{1.8 + 3.3} \approx 0.647 \times V_{in}$. Pada 4.5V, tegangan ke ESP32 adalah ~2.91V (aman < 3.3V).
- **Wajib**: Ukur tegangan titik tengah dengan multimeter sebelum menghubungkan ke GPIO ESP32.

### B. Sensor pH Meter PH-4502C INLET (GPIO39) & OUTLET (GPIO35)
- **VCC** -> `5V`
- **GND** -> `GND` (Common Ground)
- **Po (Analog pH Output)** -> Jika output Po dapat mencapai >3.3V, gunakan pembagi tegangan yang sama (`R1 = 1.8 kOhm`, `R2 = 3.3 kOhm`) menuju **GPIO39** (INLET) dan **GPIO35** (OUTLET).
- **Elektroda BNC** -> Pasang ke konektor BNC masing-masing modul PH-4502C.

### C. Sensor Suhu DS18B20 Waterproof INLET & OUTLET (GPIO4 Bersama)
Kedua sensor DS18B20 menggunakan **satu jalur OneWire pada GPIO4** dan dibedakan berdasarkan **alamat ROM 64-bit unik** masing-masing sensor.
- **Merah (VCC)** kedua sensor -> `3.3V`
- **Hitam (GND)** kedua sensor -> `GND`
- **Kuning/Putih (DATA)** kedua sensor -> digabung paralel ke **GPIO4**
- **Resistor Pull-up 4.7 kOhm**: Pasang 1 buah resistor `4.7 kOhm` antara **GPIO4 (DATA)** dan **3.3V**.

### D. Sensor Aliran Air YF-S201 INLET (GPIO27)
- **Merah (VCC)** -> `5V`
- **Hitam (GND)** -> `GND`
- **Kuning (Pulse/Signal)** -> Gunakan **Logic Level Shifter (5V to 3.3V)** atau pembagi tegangan (`R1 = 1.8 kOhm` seri, `R2 = 3.3 kOhm` ke GND) menuju **GPIO27**.

### E. LCD 16x2 I2C (GPIO21 SDA, GPIO22 SCL)
- **GND** -> `GND`
- **VCC** -> `5V` (atau `3.3V` jika modul mendukung)
- **SDA** -> **GPIO21** (gunakan I2C Level Shifter bidirectional jika backpack I2C menggunakan pull-up 5V)
- **SCL** -> **GPIO22**
- Alamat I2C default di firmware: `0x27` (dapat diubah di `config_pins.h` ke `0x3F` sesuai hasil I2C scanner).

### F. Modul Relay 2 Channel & Dua Pompa Air DC (GPIO25 & GPIO26)
- **VCC Relay** -> `5V` (disarankan dari supply 5V terpisah dari 3.3V ESP32, dengan GND terhubung)
- **GND Relay** -> `GND`
- **IN1** -> **GPIO25** (Pompa INLET)
- **IN2** -> **GPIO26** (Pompa OUTLET)
- **Kontak Relay Pompa 1 (INLET)**:
  - Terminal `+` Power Supply Pompa -> **COM1**
  - **NO1 (Normally Open)** -> Kabel `+` Pompa INLET
  - Kabel `-` Pompa INLET -> Terminal `-` Power Supply Pompa
- **Kontak Relay Pompa 2 (OUTLET)**:
  - Terminal `+` Power Supply Pompa -> **COM2**
  - **NO2 (Normally Open)** -> Kabel `+` Pompa OUTLET
  - Kabel `-` Pompa OUTLET -> Terminal `-` Power Supply Pompa
- *Catatan*: Tambahkan dioda flyback (misal `1N5819` atau `1N4007` reverse-biased) paralel di terminal pompa DC untuk meredam lonjakan tegangan induktif.

### G. Lampu LED UV DC via MOSFET Logic-Level (GPIO18)
**JANGAN menghubungkan lampu UV langsung ke GPIO18!** Gunakan konfigurasi **Low-Side Switching** dengan MOSFET Logic-Level (misal `IRLZ44N`, `IRLB8721`, atau `AO3400`):
- **GPIO18** -> Resistor Gate **220 Ohm** -> **Gate (G)** MOSFET
- **Gate (G)** MOSFET -> Resistor Pull-Down **10 kOhm** -> **GND** *(wajib agar lampu UV tetap OFF saat ESP32 boot/reset)*
- **Source (S)** MOSFET -> **GND** Power Supply UV (terhubung ke Common GND ESP32)
- **Drain (D)** MOSFET -> Terminal Negatif (**-**) Lampu LED UV DC
- Terminal Positif (**+**) Lampu LED UV DC -> Positif (**+**) Power Supply UV DC

---

## 3. Arsitektur Power Supply
- Gunakan adaptor/PSU utama yang memadai (misal **12V DC 5A** untuk pompa & UV, serta buck converter **12V -> 5V 3A** untuk ESP32 VIN/5V, sensor 5V, relay, dan LCD).
- Pisahkan jalur daya motor pompa dari jalur analog sensor untuk meminimalkan noise ADC.
- Pastikan seluruh **GND** (ESP32, sensor, relay, MOSFET, PSU) terhubung pada satu titik referensi (**Common Ground**).

---

## 4. Kalibrasi Sensor (`config_calibration.h`)
Semua parameter kalibrasi dipisahkan di `config_calibration.h`:
1. **DS18B20**: Jalankan firmware dan lihat Serial Monitor saat startup; firmware akan mencetak alamat ROM semua DS18B20 yang terdeteksi di GPIO4. Salin alamat ROM ke `DS18B20_INLET_ADDR` dan `DS18B20_OUTLET_ADDR`.
2. **pH-4502C (2-Point Calibration)**: Ukur tegangan ADC pada larutan buffer pH `4.01` dan `6.86` (atau `7.00`), lalu isi `PH_INLET_SLOPE`, `PH_INLET_OFFSET`, `PH_OUTLET_SLOPE`, `PH_OUTLET_OFFSET`.
3. **Turbidity**: Isi `TURB_CALIBRATED = true` dan sesuaikan koefisien kurva kalibrasi setelah pengukuran dengan larutan standar NTU. Jika belum dikalibrasi, sistem tetap membaca tegangan/ADC dan menandai status agar tidak menampilkan NTU palsu.
4. **YF-S201**: Default `FLOW_PULSES_PER_LITER = 450.0` (sesuai datasheet YF-S201: `F = 7.5 * Q` L/min -> 450 pulsa/liter).

---

## 5. Pengujian Bertahap
1. **Uji Power & Tegangan**: Pastikan 5V dan 3.3V stabil. Ukur output analog turbidity & pH dengan multimeter (< 3.3V) sebelum colok ke ESP32.
2. **Uji I2C & OneWire**: Upload firmware, buka Serial Monitor (115200 baud), pastikan LCD tampil dan alamat ROM DS18B20 terbaca.
3. **Uji Aktuator**: Pastikan saat boot semua relay dan UV dalam kondisi OFF. Uji toggle dari aplikasi Flutter setelah provisioning.
4. **Uji Provisioning WiFi**: Hubungkan HP ke hotspot `FILTER-AIR-ESP32` (password `12345678`), buka aplikasi Flutter -> halaman WiFi -> scan & kirim kredensial WiFi rumah/lab.
5. **Uji Integrasi Realtime**: Pastikan data sensor INLET/OUTLET muncul di aplikasi Flutter setiap 2–5 detik dan kontrol pompa/UV merespons realtime.
