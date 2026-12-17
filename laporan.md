---
title: 'Laporan Tugas Besar SKM 45 Kelompok [Nomor]'
tags: [SKM, Tugas Besar, Laporan]
lang: id
---

:::info
**Cara memakai template ini**
1. Duplikat catatan ini ke akun HackMD kelompok, lalu ganti seluruh teks dalam `[kurung siku]`.
2. **Laporan Tahap 1** (Minggu ke-13): isi Identitas, Pembagian Peran, **Bab 1**, dan **Bab 2**.
3. **Laporan Akhir** (Minggu ke-16): lengkapi **Bab 1 s.d. Bab 5**, Daftar Pustaka, dan Lampiran.
4. Kotak *Petunjuk Pengisian* boleh dihapus setelah bagian terkait selesai diisi.
5. Isian bertanda **Contoh** hanya ilustrasi. Ganti dengan data dan alasan kelompok sendiri. **DILARANG KERAS** membuat data fiktif atau merekayasa grafik hasil pengujian.
:::

# LAPORAN PROYEK TUGAS BESAR SISTEM KENDALI DAN MEKANIKA

## "PERANCANGAN DAN IMPLEMENTASI KENDALI PID PADA MOTOR LISTRIK"

| | |
|---|---|
| **Mata Kuliah** | Sistem Kendali dan Mekanika (ACK3AAB3) |
| **Kelas** | [TK-4X-XX] |
| **Kelompok** | [Isi Nomor Kelompok] |
| **Judul Tugas Besar** | Perancangan dan Implementasi Kendali Kecepatan PID Digital pada Motor DC Gearbox TT (Mobile Robot 4WD) |
| **Objek Kendali** | Kendali Kecepatan Motor DC (Motor DC Gearbox TT 1:48) |
| **Realisasi PID** | Digital (Mikrokontroler Arduino Uno R3) |
| **Dosen Pengampu** | [Nama Dosen Pengampu] |

[TOC]

---

## Pembagian Peran dan Kontribusi Anggota Kelompok

> Peran berikut mengikuti saran pada instruksi dan boleh disesuaikan dengan kebutuhan kelompok.

| No | Nama Mahasiswa & NIM | Peran & Tanggung Jawab Spesifik |
|---|---|---|
| 1 | [Nama Anggota 1] - [NIM] | *Hardware* & *Wiring* (perakitan sirkuit motor DC TT, *driver* L293D *shield*, sensor *optocoupler* LM393, catu daya 2S 18650, & Arduino Uno) |
| 2 | [Nama Anggota 2] - [NIM] | *Firmware* & Algoritma PID (pemrograman C++/Arduino PID diskrit, pengukuran kecepatan *encoder*, PWM, & *anti-windup*) |
| 3 | [Nama Anggota 3] - [NIM] | Pengujian & Data *Logging* (eksperimen *open-loop*, 3 variasi *tuning* PID, *repeatability* $N \ge 5$, & uji gangguan) |
| 4 | [Nama Anggota 4] - [NIM] | Pemodelan & Analisis Data (fungsi transfer *plant*, parameter respons transien, simulasi MATLAB, & *trade-off* desain) |
| 5 | [Nama Anggota 5] - [NIM] *(opsional)* | Dokumentasi & Integrasi (video demo, repositori GitHub, & *editing* laporan) |

---

## BAB 1. PENDAHULUAN

### 1.1 Latar Belakang

Penggunaan aktuator motor arus searah (motor DC) beroda gigi reduksi (*gearbox* TT) merupakan solusi yang umum diterapkan pada wahana bergerak otonom (*mobile robot* 4WD), sistem konveyor mini, maupun perangkat mekatronika berbiaya rendah. Pada sistem *mobile robot* 4WD yang menggunakan *driver* H-Bridge L293D dan sumber daya baterai Li-Ion 18650, kecepatan putar roda secara fisik sangat dipengaruhi oleh variasi tegangan baterai selama pemakaian, rugi-rugi jatuh tegangan pada transistor Darlington *driver* L293D ($\approx 1.4\text{ V}$), perubahan gesekan permukaan lintasan, serta perbedaan karakteristik mekanik antar unit motor dan *gearbox* [1].

Apabila pengendalian motor dilakukan secara *open-loop*—yakni hanya memberikan nilai *duty cycle* *Pulse Width Modulation* (PWM) tetap tanpa memantau kecepatan aktual—sistem tidak memiliki mekanisme koreksi diri (*self-correction*). Ketika tegangan baterai menurun atau roda menerima beban mekanik tambahan (seperti tanjakan atau gesekan lantai yang meningkat), kecepatan aktual motor akan turun secara permanen (*drift*) dan menyebabkan lintasan robot melenceng dari target.

Untuk mengatasi keterbatasan tersebut, diperlukan sistem kendali *closed-loop* berbasis algoritma *Proportional-Integral-Derivative* (PID) digital [2]. Dengan memanfaatkan umpan balik kecepatan putar poros secara *real-time* dari sensor *optocoupler* LM393 dan cakram *encoder* optik, mikrokontroler Arduino Uno dapat menghitung galat (*error*) antara kecepatan target (*setpoint*) dan kecepatan aktual pada setiap periode pencuplikan ($T_a$). Aksi proporsional mempercepat respons awal, aksi integral mengeliminasi *steady-state error* akibat gesekan maupun penurunan tegangan, dan aksi derivatif meredam kecenderungan osilasi transien sehingga performa kecepatan motor tetap presisi dan tangguh terhadap gangguan mekanik.

### 1.2 Tujuan Proyek

Tujuan kuantitatif yang ingin dicapai pada proyek Tugas Besar ini adalah sebagai berikut:

1. Merancang, memodelkan fungsi transfer *plant* motor DC *gearbox* TT, serta mensimulasikan sistem kendali *closed-loop* PID diskrit ($T_a = 0.02\text{ s}$) menggunakan perangkat lunak MATLAB pada *setpoint* nominal $120\text{ RPM}$.
2. Menganalisis korelasi fisik perubahan parameter *gain* ($K_p$, $K_i$, $K_d$) terhadap parameter respons transien ($T_d$, $T_r$, $T_p$, $T_s$, $M_p$, $e_{ss}$) serta merumuskan kompromi (*trade-off*) desain akibat batas saturasi aktuator $6.0\text{ V}$.
3. Mencapai target kinerja kendali PID optimal dengan *settling time* $T_s \le 1.0\text{ detik}$, *maximum overshoot* $M_p \le 10\%$, dan *steady-state error* $e_{ss} \le 2\%$ menggunakan kriteria pita kestabilan $\pm 2\%$.
4. Mengimplementasikan pengendali PID diskrit pada perangkat keras Arduino Uno + *driver* L293D serta memvalidasi keandalan sistem melalui uji repetisi ($N \ge 5$) dan uji ketahanan gangguan mekanik (*disturbance rejection*) pada Tahap 2.

### 1.3 Spesifikasi Desain (Target Kinerja Awal)

Untuk pengujian standar sistem kendali kecepatan, ditetapkan *setpoint* nominal sebesar **$R = 120\text{ RPM}$** (60% dari kecepatan maksimum tanpa beban motor TT 1:48 sebesar $\approx 200\text{ RPM}$ pada tegangan efektif $6.0\text{ V}$). Pemilihan titik kerja 60% menyisakan **40% ruang tegangan (*voltage headroom* sebesar $2.4\text{ V}$)** agar pengendali dapat mempercepat respons awal dan mengompensasi beban gangguan sebelum aktuator mengalami saturasi penuh.

| Parameter Kinerja | Target Spesifikasi Awal | Justifikasi Teknis / Alasan Pemilihan |
|---|---|---|
| *Settling Time* ($T_s$) | $\le 1.0\text{ detik}$ | Berdasarkan estimasi konstanta waktu mekanik motor DC TT ($\tau \approx 0.15\text{ s}$), respons *open-loop* memerlukan waktu sekitar $4\tau \approx 0.60\text{ s}$ untuk mencapai kondisi tunak. Batas $\le 1.0\text{ s}$ memberikan target respons yang cepat dan realistis saat diimplementasikan dengan beban *chassis* 4WD. |
| *Maximum Overshoot* ($M_p$) | $\le 10\%$ ($\le 132\text{ RPM}$) | Mencegah lonjakan arus jangkar mendadak yang dapat memicu batas arus kontinu IC L293D ($0.6\text{ A}/\text{kanal}$) maupun *thermal shutdown*, sekaligus mencegah selip ban karet pada permukaan lantai. |
| *Steady-State Error* ($e_{ss}$) | $\le 2\%$ ($\le \pm 2.4\text{ RPM}$) | Menjamin akurasi kecepatan jelajah roda kiri dan kanan agar *mobile robot* 4WD dapat bergerak lurus stabil tanpa penyimpangan arah yang berarti. |
| Toleransi Kestabilan | $2\%$ ($\pm 2.4\text{ RPM}$) | Digunakan kriteria pita kestabilan ketat $\pm 2\%$ ($[117.6,\ 122.4]\text{ RPM}$) untuk menghitung $T_s$ agar selaras dengan batas toleransi $e_{ss} \le 2\%$. |

---

## BAB 2. DESAIN DAN PEMODELAN SISTEM

### 2.1 Diagram Blok Closed-Loop

Sistem kendali kecepatan motor DC TT dirancang menggunakan arsitektur umpan balik negatif (*negative feedback closed-loop*) sebagaimana ditunjukkan pada **Gambar 2.1**.

![Diagram blok closed-loop sistem kendali kecepatan motor DC TT](simulasi/output/gambar_2_1_diagram_blok.png)
*(Catatan: Apabila dokumen diunggah ke HackMD, pastikan berkas gambar `simulasi/output/gambar_2_1_diagram_blok.png` turut diunggah atau ditautkan ulang.)*

**Gambar 2.1** Diagram blok *closed-loop* sistem kendali kecepatan motor DC *gearbox* TT.

Penjelasan fungsi setiap komponen pada **Gambar 2.1**:
- **Setpoint $R(s)$:** Masukan referensi kecepatan sudut target yang diinginkan ($120\text{ RPM}$).
- **Error $E(s)$:** Sinyal selisih antara *setpoint* dan sinyal umpan balik sensor, $E(s) = R(s) - B(s)$.
- **Kontroler PID Diskrit $G_c(z)$:** Algoritma PID yang dieksekusi oleh mikrokontroler Arduino Uno setiap $T_a = 20\text{ ms}$ untuk menghasilkan sinyal kendali $U(s)$ berupa nilai PWM 8-bit (`0–255`).
- **Aktuator / Driver:** Modul L293D Motor Driver Shield v1 (dikendalikan melalui pustaka `AFMotor` pada 4 kanal `M1–M4`) yang mengonversi sinyal PWM menjadi tegangan jangkar efektif $V_a \in [0,\ 6.0]\text{ V}$ dari paket baterai 2S 18650 ($7.4\text{ V}$ nominal dikurangi jatuh tegangan Darlington $\approx 1.4\text{ V}$).
- **Gangguan Mekanik $D(s)$:** Torsi gangguan eksternal (gesekan lantai, beban tambahan, atau tahanan mekanik pada poros) yang mengurangi kecepatan aktual motor.
- **Plant Motor DC TT $G(s)$:** Motor DC *gearbox* TT 1:48 beserta roda karet diameter $66.10\text{ mm}$ yang menghasilkan keluaran kecepatan sudut aktual $Y(s)$ dalam satuan RPM.
- **Sensor Feedback $H(s)$:** Modul *optocoupler* inframerah LM393 (`MH-Sensor-Series`) pada pin interupsi eksternal `D2` (`RISING`) dan cakram *encoder* optik 20-slot yang mencacah putaran poros menjadi sinyal umpan balik $B(s)$ bagi Arduino Uno.

### 2.2 Pemodelan Matematis PID dan Plant

#### 1. Persamaan PID Kontinu

Persamaan pengendali PID ideal dalam domain waktu kontinu dinyatakan sebagai [1]:

$$
u(t) = K_p\,e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt}
$$

dengan $u(t)$ adalah sinyal kendali keluaran PID, $e(t) = r(t) - y(t)$ adalah galat kecepatan, $K_p$ adalah *gain* proporsional, $K_i$ adalah *gain* integral, dan $K_d$ adalah *gain* derivatif.

#### 2. Persamaan Algoritma PID Diskrit pada Mikrokontroler

Karena kendali direalisasikan secara digital pada Arduino Uno R3 dengan periode pencuplikan tetap $T_a = 0.02\text{ s}$ ($f_s = 50\text{ Hz}$), sinyal kontinu dicuplik pada waktu $t_k = k\,T_a$ ($k = 0, 1, 2, \dots$). Nilai $T_a = 0.02\text{ s}$ dipilih karena rasio $\tau / T_a = 0.15 / 0.02 = 7.5$ cukup rapat untuk merepresentasikan dinamika motor tanpa membebani CPU ATmega328P.

Langkah diskretisasi masing-masing suku PID adalah sebagai berikut:
1. **Suku Proporsional:** $P_k = K_p\,e_k$.
2. **Suku Integral (Metode *Backward Euler* / persegi panjang):** integral kontinu didekati dengan penjumlahan Riemann mundur:
   $$
   \int_0^{kT_a} e(\tau)\,d\tau \approx T_a \sum_{j=0}^{k} e_j \implies I_k = I_{k-1} + K_i\,T_a\,e_k
   $$
3. **Suku Derivatif (Metode *Backward Difference*):** turunan error didekati dengan beda hingga mundur:
   $$
   \left.\frac{de(t)}{dt}\right|_{t = kT_a} \approx \frac{e_k - e_{k-1}}{T_a} \implies D_k = K_d\,\frac{e_k - e_{k-1}}{T_a}
   $$

Menggabungkan ketiga suku menghasilkan persamaan algoritma PID diskrit posisi:

$$
u_k = K_p\,e_k + K_i\,T_a \sum_{j=0}^{k} e_j + K_d\,\frac{e_k - e_{k-1}}{T_a}
$$

dengan $u_k$ = keluaran PID pada sampel ke-$k$ (dalam volt ekivalen sebelum konversi ke PWM $0\text{–}255$), $e_k = R - y_k$ = *error* pada sampel ke-$k$, dan $T_a = 0.02\text{ s}$ = periode *sampling*.

**Catatan Implementasi Numerik (*Derivative Kick* & *Anti-Windup*):**
- Pada implementasi simulasi dan *firmware*, suku derivatif dapat ditulis sebagai turunan pengukuran $D_k = -K_d\frac{y_k - y_{k-1}}{T_a}$. Untuk *setpoint* konstan $R$, nilai tersebut identik dengan $K_d\frac{e_k - e_{k-1}}{T_a}$ untuk seluruh $k \ge 1$, namun mencegah lonjakan sesaat (*derivative kick*) saat perubahan *setpoint* mendadak pada $k = 0$.
- Karena aktuator L293D memiliki batas saturasi tegangan $V_a \in [0,\ 6.0]\text{ V}$, pengendali dilengkapi mekanisme *anti-windup clamping* yang membatasi akumulasi integrator saat keluaran PID mencapai batas saturasi dan arah *error* masih mendorong ke arah saturasi tersebut.

**Analisis Kuantisasi Sensor Encoder 20-Slot:**
Apabila kecepatan diukur dengan menghitung jumlah pulsa per jendela $T_a = 0.02\text{ s}$ pada cakram $N_{\text{slot}} = 20$ celah, maka resolusi minimumnya adalah:

$$
\Delta \text{RPM} = \frac{60}{N_{\text{slot}} \cdot T_a} = \frac{60}{20 \times 0.02} = 150\text{ RPM/pulsa}
$$

Nilai kuantisasi $150\text{ RPM/pulsa}$ terlalu kasar untuk target kendali $120\text{ RPM}$. Oleh karena itu, pembacaan kecepatan pada *firmware* Tahap 2 dirancang menggunakan metode pengukuran selang waktu antar-pulsa (*pulse-period timing* memakai `micros()` pada interupsi eksternal Arduino) atau perata-rataan jendela geser sehingga resolusi umpan balik tetap halus pada laju pembaruan $T_a = 0.02\text{ s}$.

#### 3. Fungsi Transfer *Plant* Motor DC Listrik $G(s)$

Model matematis motor DC magnet permanen diturunkan dari persamaan rangkaian listrik jangkar (Hukum Tegangan Kirchhoff) dan persamaan kesetimbangan torsi poros (Hukum Newton II untuk rotasi) [1]:

$$
V_a(t) = R_a\,i_a(t) + L_a\,\frac{di_a(t)}{dt} + K_e\,\omega(t)
$$

$$
J\,\frac{d\omega(t)}{dt} + B\,\omega(t) = K_t\,i_a(t)
$$

dengan $V_a$ = tegangan masukan jangkar (V), $i_a$ = arus jangkar (A), $R_a$ = resistansi jangkar ($\Omega$), $L_a$ = induktansi jangkar (H), $K_e$ = konstanta gaya gerak listrik balik ($\text{V}\cdot\text{s/rad}$), $K_t$ = konstanta torsi ($\text{N}\cdot\text{m/A}$), $J$ = momen inersia ekuivalen rotor dan beban ($\text{kg}\cdot\text{m}^2$), $B$ = koefisien gesekan viskos ($\text{N}\cdot\text{m}\cdot\text{s/rad}$), dan $\omega$ = kecepatan sudut poros (rad/s).

Transformasi Laplace dengan kondisi awal nol menghasilkan fungsi transfer orde-2:

$$
\frac{\Omega(s)}{V_a(s)} = \frac{K_t}{(L_a s + R_a)(J s + B) + K_e K_t}
$$

Pada motor DC mini dengan *gearbox* TT, konstanta waktu elektrik $\tau_e = L_a / R_a$ (orde milidetik) jauh lebih kecil daripada konstanta waktu mekanik $\tau_m$ ($\tau_e \ll \tau_m$), sehingga dinamika induktansi $L_a$ dapat diabaikan ($L_a \approx 0$). Setelah mengonversi kecepatan sudut $\omega$ (rad/s) ke kecepatan putar $N$ (RPM) melalui faktor $60 / (2\pi)$, diperoleh model pendekatan **orde-1**:

$$
G(s) = \frac{N(s)}{V_a(s)} = \frac{K}{\tau s + 1}
$$

dengan:

$$
K = \frac{60}{2\pi} \cdot \frac{K_t}{R_a B + K_e K_t}, \qquad \tau = \frac{R_a J}{R_a B + K_e K_t}
$$

Untuk desain awal **Tahap 1**, parameter pendekatan dihitung dari spesifikasi komponen yang digunakan:
- Tegangan baterai 2S 18650 nominal $7.4\text{ V}$ dikurangi jatuh tegangan *driver* L293D ($\approx 1.4\text{ V}$) menghasilkan tegangan efektif maksimum $V_{\max} = 6.0\text{ V}$ [3].
- Kecepatan tanpa beban motor DC TT 1:48 pada $6.0\text{ V}$ adalah $N_{\max} \approx 200\text{ RPM}$, sehingga *gain* statis pendekatan:
  $$
  K = \frac{N_{\max}}{V_{\max}} = \frac{200\text{ RPM}}{6.0\text{ V}} \approx 33.33\ \frac{\text{RPM}}{\text{V}}
  $$
- Konstanta waktu mekanik pendekatan dengan beban roda berdiameter $66.10\text{ mm}$ diestimasi sebesar $\tau = 0.15\text{ detik}$.

Dengan demikian, fungsi transfer *plant* untuk simulasi Tahap 1 adalah:

$$
G(s) = \frac{33.33}{0.15\,s + 1} \quad \left[\frac{\text{RPM}}{\text{V}}\right]
$$

> **Catatan Kalibrasi:** Nilai $K = 33.33\text{ RPM/V}$ dan $\tau = 0.15\text{ s}$ merupakan parameter pendekatan awal berbasis *datasheet* untuk analisis dan perancangan simulasi Tahap 1. Pada Tahap 2, nilai $K$ dan $\tau$ aktual akan diidentifikasi dan dikalibrasi ulang langsung dari data eksperimen *open-loop* perangkat keras.

### 2.3 Spesifikasi Perangkat Keras dan Komponen

Perangkat keras yang dirakit pada *chassis* *mobile robot* 4WD dirinci pada tabel berikut:

| Komponen | Tipe/Model yang Digunakan | Spesifikasi Utama |
|---|---|---|
| Motor listrik | 4× Motor DC *Gearbox* Kuning (TT Motor) + Roda Karet $66.10\text{ mm}$ | Tegangan kerja $3\text{–}6\text{ V}$ DC, rasio *gearbox* standar 1:48, kecepatan tanpa beban $\approx 200\text{ RPM}$ @ $6\text{ V}$ |
| *Driver* motor | L293D Motor Driver Shield (v1, dual L293D + 74HC595, pustaka `AFMotor`) | 4 kanal H-Bridge (`M1–M4`), arus kontinu $0.6\text{ A}/\text{kanal}$ (puncak $1.2\text{ A}$), jatuh tegangan Darlington $\approx 1.4\text{ V}$ [3] |
| Catu daya | *Holder* 2× Baterai Li-Ion 18650 (konfigurasi 2S) | Tegangan nominal $7.4\text{ V}$ (penuh $8.4\text{ V}$); tegangan efektif ke motor $\approx 6.0\text{ V}$ setelah rugi L293D |
| Sensor *feedback* | Sensor Kecepatan Optocoupler LM393 (`MH-Sensor-Series`) + Cakram *Encoder* | Deteksi celah inframerah digital (`DO` TTL 5 V) pada pin interupsi eksternal `D2` (`RISING`), cakram *encoder* 20 slot/putaran pada poros motor |
| Mikrokontroler *(PID digital)* | Arduino Uno R3 (ATmega328P) | *Clock* $16\text{ MHz}$, tegangan logika $5\text{ V}$, resolusi PWM 8-bit (`0–255`), pin interupsi eksternal `D2` untuk *encoder* (`A0–A5` & periferal tambahan terpasang) [4] |

### 2.4 Simulasi Respons Transien dan Pengaruh Variasi Gain PID

- **Perangkat lunak simulasi:** MATLAB R2026a (`simulasi/simulasi_pid_tt_motor.m`), diverifikasi silang dengan skrip Python 3.13 (`simulasi/simulasi_pid_tt_motor.py`).
- **Model yang disimulasikan:** *Plant* pendekatan orde-1 $G(s) = \frac{33.33}{0.15\,s + 1}$ dengan saturasi aktuator $V_a \in [0,\ 6.0]\text{ V}$, *setpoint* $R = 120\text{ RPM}$, periode *sampling* PID diskrit $T_a = 0.02\text{ s}$ (*Zero-Order Hold* + *anti-windup clamping*), serta kriteria pita kestabilan $\pm 2\%$ terhadap nilai tunak $y_{ss}$.

Tabel berikut menyajikan hasil terukur langsung dari eksekusi skrip simulasi MATLAB R2026a untuk skenario *open-loop* dan 5 variasi parameter *gain* PID:

| Variasi | $K_p$ | $K_i$ | $K_d$ | $y_{ss}$ (RPM) | $T_d$ (s) | $T_r$ (s) | $T_p$ (s) | $T_s$ $\pm 2\%\,y_{ss}$ (s) | $M_p$ (%) | $e_{ss}$ (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| *Open-Loop* ($V_a = 3.60\text{ V}$) | 0.00 | 0.00 | 0.000 | 120.00 | 0.104 | 0.330 | — | 0.587 | 0.00 | 0.00 |
| Variasi 1 (P Rendah) | 0.04 | 0.00 | 0.000 | 68.57 | 0.041 | 0.128 | — | 0.228* | 0.00 | 42.86 |
| Variasi 2 (P Tinggi) | 0.20 | 0.00 | 0.000 | 104.35 | 0.045 | 0.087 | — | 0.115* | 0.00 | 13.04 |
| Variasi 3 (PI Osilasi) | 0.01 | 1.50 | 0.000 | 120.00 | 0.058 | 0.109 | 0.220 | 0.621 | 17.05 | 0.00 |
| Variasi 4 (PID $K_d$ Berlebih) | 0.01 | 1.50 | 0.003 | 119.99 | 0.064 | 0.115 | 0.240 | 0.991 | 26.38 | 0.01 |
| **Variasi 5 (PID Optimal)** | **0.08** | **0.65** | **0.001** | **120.00** | **0.054** | **0.153** | **0.440** | **0.251** | **0.26** | **0.00** |

*\*Catatan: Pada Variasi 1 dan Variasi 2 (kendali P murni), $T_s$ diukur terhadap nilai tunak masing-masing ($y_{ss}$); sistem tidak pernah mencapai pita toleransi $\pm 2\%$ terhadap setpoint $120\text{ RPM}$ karena memiliki $e_{ss}$ sebesar $42.86\%$ dan $13.04\%$.*

![Grafik simulasi step response dan tegangan aktuator](simulasi/output/matlab_step_response_pid.png)

**Gambar 2.2** Grafik simulasi *step response* (atas) dan sinyal tegangan aktuator $V_a(t)$ (bawah) untuk seluruh variasi $K_p$, $K_i$, $K_d$ pada MATLAB R2026a.

![Perbandingan detail efek P, I, dan D pada plant orde-1](simulasi/output/matlab_detail_pid_optimal.png)

**Gambar 2.3** Perbandingan detail respons transien untuk variasi P Tinggi, PI Osilasi, PID $K_d$ Berlebih, dan PID Optimal.

**Analisis Korelasi Fisik Variasi *Gain* dan *Trade-Off* Desain:**

1. **Pengaruh *Gain* Proporsional ($K_p$) — Variasi 1 vs Variasi 2:**
   Pada *plant* orde-1 $G(s) = \frac{K}{\tau s + 1}$ yang dikendalikan oleh pengendali proporsional murni, nilai tunak *closed-loop* memenuhi $y_{ss} = R \cdot \frac{K K_p}{1 + K K_p}$. Menaikkan $K_p$ dari $0.04$ (Variasi 1) menjadi $0.20$ (Variasi 2) menurunkan galat keadaan tunak dari $42.86\%$ ($y_{ss} = 68.57\text{ RPM}$) menjadi $13.04\%$ ($y_{ss} = 104.35\text{ RPM}$) sekaligus mempercepat *rise time* $T_r$ dari $0.128\text{ s}$ menjadi $0.087\text{ s}$ karena aktuator langsung terdorong ke batas saturasi $6.0\text{ V}$ di awal. Meskipun demikian, kendali P murni secara matematis tidak pernah dapat menghapus $e_{ss}$ menjadi nol (sebab saat $e_k = 0$, sinyal kendali $u_k = K_p \cdot 0 = 0\text{ V}$ akan menghentikan motor).

2. **Pengaruh *Gain* Integral ($K_i$) — Variasi 3 (PI Osilasi):**
   Penambahan suku integral $K_i = 1.50$ dengan $K_p$ kecil ($0.01$) menaikkan tipe sistem dari tipe-0 menjadi tipe-1 sehingga mampu mempertahankan tegangan tunak $3.60\text{ V}$ saat $e_k = 0$ dan menekan $e_{ss}$ hingga **$0.00\%$** ($y_{ss} = 120.00\text{ RPM}$). Namun, dominasi $K_i$ yang terlalu besar dibandingkan $K_p$ membuat rasio redaman sistem *closed-loop* turun di bawah satu ($\zeta < 1$, *underdamped*), menghasilkan lonjakan *overshoot* tinggi $M_p = 17.05\%$ ($T_p = 0.220\text{ s}$) dan osilasi hingga $T_s = 0.621\text{ s}$, yang gagal memenuhi target $M_p \le 10\%$.

3. **Pengaruh Fisik *Gain* Derivatif ($K_d$) pada *Plant* Orde-1 — Variasi 4 vs Variasi 5:**
   Berbeda dengan *plant* posisi orde-2, pada *plant* kecepatan orde-1 $G(s) = \frac{K}{\tau s + 1}$ dengan kontroler PID, persamaan karakteristik *closed-loop*-nya berbentuk:
   $$
   (\tau + K K_d)s^2 + (1 + K K_p)s + K K_i = 0 \implies \zeta = \frac{1 + K K_p}{2\sqrt{(\tau + K K_d)\,K K_i}}
   $$
   Terlihat bahwa suku $K K_d$ menambah koefisien $s^2$ (setara memperbesar inersia efektif $\tau + K K_d$). Akibatnya, pada kondisi *underdamped* dengan $K_p$ rendah dan $K_i$ tinggi, penambahan $K_d = 0.003$ (Variasi 4) justru **menurunkan rasio redaman $\zeta$** dan memperlambat aksi koreksi balik, sehingga *overshoot* membengkak dari $17.05\%$ menjadi **$26.38\%$** dan $T_s$ memanjang menjadi **$0.991\text{ s}$**. Sebaliknya, pada **Variasi 5 (PID Optimal: $K_p = 0.08,\ K_i = 0.65,\ K_d = 0.001$)**, kombinasi $K_p$ yang cukup besar (memperkuat suku redaman $1 + K K_p$), $K_i$ moderat, dan $K_d$ sangat kecil menghasilkan respons paling optimal: **$T_s = 0.251\text{ s}$** (lebih cepat dari *open-loop* $0.587\text{ s}$ dan target $\le 1.0\text{ s}$), **$M_p = 0.26\%$** ($\le 10\%$), serta **$e_{ss} = 0.00\%$** ($\le 2\%$).

4. **Kompromi (*Trade-Off*) Desain pada *Hardware*:**
   - **Kecepatan vs Saturasi Aktuator L293D:** Memperbesar $K_p$ memang mempercepat $T_r$, namun sinyal kendali $V_a(t)$ pada subplot bawah **Gambar 2.2** memperlihatkan bahwa tegangan awal langsung terpotong pada batas fisik $6.0\text{ V}$. Penambahan *gain* melampaui titik ini tidak lagi mempercepat start awal, tetapi memperbesar risiko *overshoot* atau osilasi PWM.
   - **Sensitivitas $K_d$ terhadap *Noise* Encoder:** Pada implementasi fisik dengan cakram *encoder* 20-slot, fluktuasi waktu antar-pulsa akibat getaran mekanik akan diperkuat oleh faktor $K_d / T_a$. Pemilihan $K_d$ yang sangat kecil ($0.001$)—atau menonaktifkannya menjadi PI bila *noise* sensor dominan saat uji lapangan—merupakan kompromi desain yang menjaga sinyal PWM tetap halus dan menghindari pemanasan berlebih pada L293D.

---

## BAB 3. IMPLEMENTASI DAN PENGUJIAN HARDWARE

### 3.1 Realisasi Sistem

:::info
**Petunjuk Pengisian:** Sajikan skema rangkaian/*wiring* dan foto alat yang telah dirakit. Untuk PID digital, sertakan diagram alir program.
:::

> *[Sisipkan gambar: Skema rangkaian]*

**Gambar 3.1** Skema rangkaian/*wiring* sistem.

> *[Sisipkan gambar: Foto realisasi alat]*

**Gambar 3.2** Foto realisasi alat.

> *[Sisipkan gambar: Diagram alir program PID digital]*

**Gambar 3.3** Diagram alir program PID digital.

### 3.2 Karakteristik Open-Loop (Linearitas Plant)

:::info
**Petunjuk Pengisian:** Sajikan tabel dan grafik hubungan antara nilai masukan PWM (tanpa kendali PID) terhadap keluaran nyata (RPM) untuk membuktikan batas linearitas sistem. Sertakan juga grafik *step response open-loop* sebagai pembanding respons sebelum dikontrol.
:::

| *Duty Cycle* / PWM | Sinyal Tegangan (V) | *Output* Terukur (RPM) | Catatan Pengamatan |
|---|---|---|---|
| 10 % | [Isi] | [Isi] | [Isi, mis. *deadzone* / linear / saturasi] |
| 25 % | [Isi] | [Isi] | [Isi] |
| 50 % | [Isi] | [Isi] | [Isi] |
| 75 % | [Isi] | [Isi] | [Isi] |
| 100 % | [Isi] | [Isi] | [Isi] |

> *[Sisipkan gambar: Grafik PWM vs output]*

**Gambar 3.4** Grafik hubungan *duty cycle* PWM terhadap keluaran terukur.

> *[Sisipkan gambar: Grafik step response open-loop]*

**Gambar 3.5** Grafik *step response open-loop* (tanpa PID).

### 3.3 Analisis Perbandingan Step Response (3 Variasi Tuning)

:::info
**Petunjuk Pengisian:** Jelaskan metode *tuning* yang digunakan, lalu ambil data grafik *step response* untuk minimal 3 variasi *gain* PID (misal: Hanya P, PID Osilasi, dan PID Optimal). Ukur seluruh parameter transien dari grafik. Pastikan setiap grafik memiliki judul, label sumbu, satuan, dan skala yang jelas.
:::

#### 3.3.1 Metode Tuning

[Jelaskan metode *tuning* (*continuous cycle*, *reaction curve*, atau lainnya), parameter yang diperoleh dari pengujian (**contoh:** $K_u$ dan $P_u$, atau $L$ dan $T$), serta perhitungan nilai $K_p$, $K_i$, $K_d$.]

#### 3.3.2 Hasil Perbandingan

| Parameter | *Open-Loop* (tanpa PID) | Variasi 1 (Hanya P) | Variasi 2 (PID Osilasi) | Variasi 3 (PID Optimal) |
|---|---|---|---|---|
| $K_p$ | — | [Isi] | [Isi] | [Isi] |
| $K_i$ | — | [Isi] | [Isi] | [Isi] |
| $K_d$ | — | [Isi] | [Isi] | [Isi] |
| *Delay Time* ($T_d$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Rise Time* ($T_r$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Peak Time* ($T_p$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Settling Time* ($T_s$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Maximum Overshoot* ($M_p$) | [Isi] % | [Isi] % | [Isi] % | [Isi] % |
| *Steady-State Error* ($e_{ss}$) | [Isi] % | [Isi] % | [Isi] % | [Isi] % |

> *[Sisipkan gambar: Grafik step response variasi tuning]*

**Gambar 3.6** Grafik *step response* hasil *tuning* pada *hardware* untuk setiap variasi.

### 3.4 Uji Konsistensi (Repeatability Test $N \ge 5$)

:::info
**Petunjuk Pengisian:** Lakukan pengujian *step response* menggunakan parameter PID Optimal sebanyak minimal 5 kali repetisi ($N \ge 5$). Tambahkan baris bila $N > 5$. Hitung rata-rata ($\mu$) dan standar deviasi ($\sigma$), lalu tuliskan rumus yang digunakan.
:::

| Pengujian Ke- | *Settling Time* ($T_s$) [s] | *Overshoot* ($M_p$) [%] | *Steady-State Error* ($e_{ss}$) [%] |
|---|---|---|---|
| Pengujian 1 | [Isi] | [Isi] | [Isi] |
| Pengujian 2 | [Isi] | [Isi] | [Isi] |
| Pengujian 3 | [Isi] | [Isi] | [Isi] |
| Pengujian 4 | [Isi] | [Isi] | [Isi] |
| Pengujian 5 | [Isi] | [Isi] | [Isi] |
| **Rata-rata ($\mu$)** | [Hitung] | [Hitung] | [Hitung] |
| **Standar Deviasi ($\sigma$)** | [Hitung] | [Hitung] | [Hitung] |

[Tuliskan rumus $\mu$ dan $\sigma$ yang digunakan.]

### 3.5 Uji Ketahanan Gangguan (Disturbance Rejection)

:::info
**Petunjuk Pengisian:** Berikan gangguan mekanik/beban mendadak saat sistem dalam kondisi *steady-state*. Catat grafik penurunan performa dan hitung waktu pemulihannya (*Recovery Time*), yaitu waktu sejak gangguan diberikan hingga sistem kembali mencapai *setpoint* (di dalam pita toleransi yang dipilih pada Subbab 1.3).
:::

- **Jenis Gangguan Mekanik:** [**Contoh:** menahan poros motor secara manual selama 2 detik / memberi beban tambahan]
- **Waktu Pemulihan (*Recovery Time*):** [Isi] detik
- **Penyimpangan Maksimum Sinyal:** [Isi] % dari *setpoint*

> *[Sisipkan gambar: Grafik uji gangguan]*

**Gambar 3.7** Grafik respons sistem terhadap gangguan mekanik.

---

## BAB 4. EVALUASI DAN ANALISIS KINERJA

### 4.1 Validasi Spesifikasi (Target vs Hasil Nyata)

:::info
**Petunjuk Pengisian:** Bandingkan spesifikasi target awal dari Subbab 1.3 dengan hasil rata-rata pengujian *hardware* dari Subbab 3.4.
:::

| Parameter Kinerja | Target Awal (Subbab 1.3) | Hasil Rata-rata ($\mu$) | Status Ketercapaian |
|---|---|---|---|
| *Settling Time* ($T_s$) | $\le 1.0\text{ s}$ | [Hasil] s | [Tercapai / Tidak] |
| *Maximum Overshoot* ($M_p$) | $\le 10\%$ | [Hasil] % | [Tercapai / Tidak] |
| *Steady-State Error* ($e_{ss}$) | $\le 2\%$ | [Hasil] % | [Tercapai / Tidak] |

### 4.2 Analisis Kritis Mendalam

:::info
**Petunjuk Pengisian:** Berikan analisis mendalam mengenai korelasi $K_p$, $K_i$, $K_d$, kompromi desain (*trade-off*), dan faktor non-idealitas *hardware*.
:::

[Tuliskan analisis kritis kelompok Anda di sini, yang mencakup 3 aspek utama: 1) pengaruh fisik perubahan *gain* PID, 2) kompromi *trade-off* desain, dan 3) faktor non-ideal *hardware* seperti *backlash gear*, *noise* sensor, atau saturasi *driver*.]

---

## BAB 5. KESIMPULAN DAN SARAN

### 5.1 Kesimpulan

[Tuliskan kesimpulan yang menjawab tujuan proyek Subbab 1.2 berbasis data angka konkret hasil pengujian...]

### 5.2 Saran

[Tuliskan saran perbaikan teknis untuk pengembangan sistem selanjutnya...]

---

## DAFTAR PUSTAKA

[1] K. Ogata, *Modern Control Engineering*, 5th ed. Upper Saddle River, NJ, USA: Prentice Hall, 2010.
[2] K. J. Åström dan R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, 2nd ed. Princeton, NJ, USA: Princeton University Press, 2021.
[3] Texas Instruments, *L293x Quadruple Half-H Drivers Datasheet (SLRS008D)*, Dallas, TX, USA, 2016.
[4] Microchip Technology Inc., *ATmega328P 8-bit AVR Microcontroller with 32K Bytes In-System Programmable Flash Datasheet*, Chandler, AZ, USA, 2018.

---

## LAMPIRAN

**1. Repositori Kode Program** *(PID digital)*: [Tautan GitHub]

**2. Tautan Video Demonstrasi Alat:** [Tautan YouTube / Drive Video Pengujian Luring]

**3. Log Penggunaan Kecerdasan Buatan (Level 3 AI [*Editing*])**

| Tanggal | *Tool* AI | *Prompt* / Instruksi Penggunaan | Bagian Disunting | Verifikasi |
|---|---|---|---|---|
| [Tgl] | [**Contoh:** ChatGPT / Gemini] | [**Contoh:** Tolong perbaiki tata bahasa pada paragraf latar belakang...] | [**Contoh:** Subbab 1.1 Latar Belakang] | [**Contoh:** Diperiksa & valid] |
| [Tgl] | [**Contoh:** Claude / DeepSeek] | [**Contoh:** *Check grammar and flow for section 4.2...*] | [**Contoh:** Subbab 4.2 Analisis Kritis] | [**Contoh:** Sesuai fakta] |

> **Catatan:** Lampirkan juga tangkapan layar hasil eksekusi *prompt* AI di setiap baris pada tabel.
