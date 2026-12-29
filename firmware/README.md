# Panduan Implementasi & Pengujian Hardware (Tahap 2)

Dokumen ini memandu penggunaan *firmware* [pid_motor_tt.ino](file:///z:/tubes-skm/firmware/pid_motor_tt/pid_motor_tt.ino) dan skrip perekam/pengolah data [analisis_hardware_tahap2.py](file:///z:/tubes-skm/tahap2/analisis_hardware_tahap2.py) untuk pengambilan data asli **Bab 3** pada laporan.

---

## 1. Persiapan & Upload Firmware (Arduino IDE)

1. **Pasang kedua baterai 18650** pada *holder* 2S, pastikan *jumper* daya motor pada L293D Shield terpasang dengan benar.
2. Buka [pid_motor_tt.ino](file:///z:/tubes-skm/firmware/pid_motor_tt/pid_motor_tt.ino) di **Arduino IDE**.
3. Pastikan pustaka **`Adafruit Motor Shield library` (`AFMotor.h`)** sudah terpasang (sama seperti di `v0.2 autocar.cpp`).
4. Pilih *Board*: **Arduino Uno**, pilih *Port* COM yang sesuai, lalu klik **Upload**.
5. Buka **Serial Monitor** dengan pengaturan:
   - Baud rate: **`115200`**
   - Line ending: **`Newline`** (atau `Both NL & CR`)

> **Catatan Kanal Motor:** Secara *default*, keempat motor (`M1–M4`) dijalankan bersamaan (`MOTOR 0`), sedangkan sensor *encoder* membaca putaran roda yang terpasang di pin **`D2`**. Jika ingin menguji hanya 1 kanal motor tempat *encoder* terpasang, kirim perintah `MOTOR <1..4>`.

---

## 2. Urutan Pengambilan Data Asli untuk Bab 3

### A. Cek Port COM Arduino
```powershell
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --list-ports
```
*(Catat nama port, misalnya `COM3` — pastikan Serial Monitor Arduino IDE **ditutup** sebelum menjalankan `--record`.)*

### B. Subbab 3.2 — Uji Linearitas *Open-Loop* & *Step Response Open-Loop*
1. **Uji Linearitas Otomatis (10%, 25%, 50%, 75%, 100% PWM):**
   Buka Serial Monitor (`115200 baud`), kirim perintah:
   ```text
   LIN
   ```
   Arduino akan menjalankan motor selama 4 detik untuk setiap level PWM dan mencetak rata-rata RPM kondisi tunak (`# LIN_RESULT,duty_pct,pwm,v_eff_est,avg_rpm`). Salin hasilnya ke Tabel Subbab 3.2.
2. **Rekam *Step Response Open-Loop* (misal PWM 153 $\approx 60\%$ / $3.6\text{ V}$):**
   ```powershell
   python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --record COM3 --cmd "PWM 153" --duration 4 --out z:\tubes-skm\tahap2\data\open_loop.csv
   python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --analyze z:\tubes-skm\tahap2\data\open_loop.csv --plot z:\tubes-skm\tahap2\data\gambar_3_5_open_loop.png
   ```
   *(Dari kurva *step response open-loop* ini kamu juga dapat mengkalibrasi nilai $K$ dan $\tau$ aktual robot untuk mengganti estimasi awal Tahap 1.)*

### C. Subbab 3.3 — Uji 3 Variasi *Tuning* PID
Ubah *gain* dan langsung rekam respons *step* ke *setpoint* $120\text{ RPM}$ dalam satu sesi serial (dipisah `;` agar Arduino Uno tidak ter-reset antar perintah):
```powershell
# Contoh Variasi 1: Hanya P
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --record COM3 --cmd "GAIN 0.20 0 0; PID 120" --duration 4 --out z:\tubes-skm\tahap2\data\var1_p.csv

# Contoh Variasi 2: PID Osilasi (sesuaikan gain osilasi riil alatmu)
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --record COM3 --cmd "GAIN 0.01 1.50 0; PID 120" --duration 4 --out z:\tubes-skm\tahap2\data\var2_osilasi.csv

# Contoh Variasi 3: PID Optimal (mulai dari Kp=0.08, Ki=0.65, Kd=0.001 lalu fine-tuning)
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --record COM3 --cmd "GAIN 0.08 0.65 0.001; PID 120" --duration 4 --out z:\tubes-skm\tahap2\data\var3_optimal.csv
```
Bandingkan Open-Loop + 3 Variasi sekaligus dan buat **Gambar 3.6** + Tabel Subbab 3.3.2:
```powershell
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --compare `
  z:\tubes-skm\tahap2\data\open_loop.csv `
  z:\tubes-skm\tahap2\data\var1_p.csv `
  z:\tubes-skm\tahap2\data\var2_osilasi.csv `
  z:\tubes-skm\tahap2\data\var3_optimal.csv `
  --labels "Open-Loop" "Variasi 1 (Hanya P)" "Variasi 2 (PID Osilasi)" "Variasi 3 (PID Optimal)" `
  --plot z:\tubes-skm\tahap2\data\gambar_3_6_perbandingan_pid.png
```

### D. Subbab 3.4 — Uji Konsistensi (*Repeatability Test* $N \ge 5$)
Rekam 5 kali pengulangan menggunakan *gain* PID Optimal (`rep1.csv` s.d. `rep5.csv`), lalu hitung rata-rata ($\mu$) dan standar deviasi ($\sigma$):
```powershell
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --repeatability `
  z:\tubes-skm\tahap2\data\rep1.csv `
  z:\tubes-skm\tahap2\data\rep2.csv `
  z:\tubes-skm\tahap2\data\rep3.csv `
  z:\tubes-skm\tahap2\data\rep4.csv `
  z:\tubes-skm\tahap2\data\rep5.csv
```

### E. Subbab 3.5 — Uji Ketahanan Gangguan (*Disturbance Rejection*)
Jalankan perekaman berdurasi 8 detik (`PID 120`), biarkan stabil hingga $t \approx 3.0\text{ s}$, lalu berikan gangguan fisik sesaat (misalnya tahan ringan roda/poros selama 1 detik dan lepas):
```powershell
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --record COM3 --cmd "PID 120" --duration 8 --out z:\tubes-skm\tahap2\data\gangguan.csv
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --disturbance z:\tubes-skm\tahap2\data\gangguan.csv --t-dist 3.0 --plot z:\tubes-skm\tahap2\data\gambar_3_7_gangguan.png
```

---

## 3. Debugging & Pengujian via Bluetooth (HC-05 / HC-06)

*Firmware* kini mendukung antarmuka Bluetooth paralel menggunakan **`SoftwareSerial`** sesuai pemetaan pin pada `v0.2 autocar.cpp`:
- **Pin Arduino `A1` (RX)** ← **TX** modul Bluetooth
- **Pin Arduino `A0` (TX)** → **RX** modul Bluetooth
- **Baud rate Bluetooth**: **`9600`**
- **Pemisah perintah (*line ending*)**: mendukung *Newline* (`\n` / `\r`) maupun titik koma (`;`) seperti pada `v0.2 autocar.cpp`.

Perintah tambahan yang tersedia melalui USB maupun Bluetooth:
- **`DBG`** — Menampilkan snapshot diagnostik lengkap berawalan `# DBG` (mode aktif, pulsa/periode/usia pulsa *encoder* meski dalam kondisi `IDLE`, RPM mentah/terfilter, *setpoint*, output tegangan/PWM, nilai integral, *gain* PID, serta status dan jumlah *frame* Bluetooth yang terbuang `bt_drop`).
- **`BT <0|1> [ms]`** — Mengaktifkan (`1`) atau mematikan (`0`) *mirroring* balasan dan *stream* CSV Bluetooth, serta mengatur interval pengiriman CSV Bluetooth (dalam milidetik, *rentang* `60–5000 ms`, *default* `100 ms` / **10 Hz**).
  - Gunakan **`BT 0`** saat merekam data presisi tinggi hanya melalui USB agar `SoftwareSerial` tidak mengganggu waktu *loop* PID 20 ms.
  - Gunakan **`BT 1 200`** untuk memperlambat *stream* Bluetooth ke 5 Hz jika koneksi radio padat.

### Perekaman Data via Port COM Bluetooth (Classic SPP)
```powershell
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --record COMx --baud 9600 --cmd "PID 120" --duration 4 --out z:\tubes-skm\tahap2\data\bt_run.csv
```
*(Ganti `COMx` dengan port serial Bluetooth yang terdeteksi oleh `--list-ports`.)*

### Perekaman Data via Bluetooth Low Energy (BLE)
Jika modul Bluetooth terdeteksi sebagai **BLE** (mis. klon `HC-05` BLE, `HM-10`, atau `JDY-31` yang tidak membuat port `COM`), pastikan aplikasi terminal HP **sudah terputus (*disconnected*)**, lalu pindai dan rekam dengan `bleak`:
```powershell
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --list-ble
python z:\tubes-skm\tahap2\analisis_hardware_tahap2.py --record-ble "HC-05" --cmd "PID 120" --duration 4 --out z:\tubes-skm\tahap2\data\ble_run.csv
```

> **Catatan `SoftwareSerial` (Half-Duplex):** Pada Arduino Uno (AVR), `SoftwareSerial` bekerja secara *half-duplex* sehingga byte masuk dapat bertabrakan ketika Arduino sedang mengirim *stream* CSV via Bluetooth. Jika perintah `STOP` tidak langsung direspons saat *stream* BT aktif, kirim ulang perintah `STOP` (atau kecilkan laju *stream* dengan `BT 1 200`).
