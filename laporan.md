---
title: 'Laporan Tugas Besar SKM TK-48-02 Kelompok 1'
tags: [SKM, Tugas Besar, Laporan]
lang: id
---

# LAPORAN PROYEK TUGAS BESAR SISTEM KENDALI DAN MEKANIKA

## PERANCANGAN DAN IMPLEMENTASI KENDALI PID PADA MOTOR LISTRIK

| | |
|---|---|
| **Mata Kuliah** | Sistem Kendali dan Mekanika (ACK3AAB3) |
| **Kelas** | TK-48-02 |
| **Kelompok** | 1 |
| **Judul Tugas Besar** | Perancangan dan Implementasi Kendali Kecepatan PID Digital pada Motor DC Gearbox TT (Mobile Robot 4WD) |
| **Objek Kendali** | Kendali Kecepatan Motor DC (Motor DC Gearbox TT 1:48) |
| **Realisasi PID** | Digital (Mikrokontroler Arduino Uno R3) |
| **Dosen Pengampu** | Erwin Susanto, S.T., M.T., Ph.D. |

[TOC]

---

## Pembagian Peran dan Kontribusi Anggota Kelompok

> Peran berikut mengikuti saran pada instruksi dan boleh disesuaikan dengan kebutuhan kelompok.

| No | Nama Mahasiswa & NIM | Peran & Tanggung Jawab Spesifik |
|---|---|---|
| 1 | Muhammad Nadhif Auliya Zaki - 101032400002 | *Hardware* & *Wiring* (perakitan sirkuit motor DC TT, *driver* L293D *shield*, sensor *optocoupler* LM393, catu daya 2S 18650, & Arduino Uno) *Firmware* & Algoritma PID (pemrograman C++/Arduino PID diskrit, pengukuran kecepatan *encoder*, PWM, & *anti-windup*) |
| 2 | Achmad Fachry Romadoni - 101032400032 | Pemodelan & Analisis Data (fungsi transfer *plant*, parameter respons transien, simulasi MATLAB, & *trade-off* desain) |
| 3 | Miftahul Jannah - 101032400063 | Pengujian & Data *Logging* (eksperimen *open-loop*, 3 variasi *tuning* PID, *repeatability* $N \ge 5$, & uji gangguan) |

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
| Catu daya | 2× *Holder* Baterai Li-Ion 18650 (konfigurasi 2S terpisah) | 1 paket 2S ($7.4\text{ V}$ nominal, $8.4\text{ V}$ penuh) khusus rel daya motor L293D (`EXT_PWR`, tegangan efektif $\approx 6.0\text{ V}$ setelah rugi L293D) dan 1 paket 2S terpisah khusus rel logika Arduino Uno (`VIN`/DC *jack*); *jumper* `PWR` *shield* dilepas dengan *common* `GND` untuk mencegah *brown-out reset* |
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

Sistem kendali kecepatan PID digital telah direalisasikan pada wahana *mobile robot* 4WD menggunakan mikrokontroler Arduino Uno R3 (ATmega328P) yang dipasangkan secara bertumpuk (*stacked*) dengan L293D Motor Driver Shield v1 untuk menggerakkan keempat motor DC *gearbox* TT 1:48 (`M1–M4`) beroda karet $\varnothing 66.10\text{ mm}$. Umpan balik kecepatan diperoleh dari modul *optocoupler* inframerah LM393 dan cakram *encoder* optik 20-slot yang terpasang pada poros roda serta dihubungkan ke pin interupsi eksternal `D2` (`RISING`).

Untuk menjamin kestabilan catu daya saat keempat motor menerima lonjakan arus awal (*inrush current*), rel daya sistem dipisahkan menjadi **dua paket baterai 2S Li-Ion 18650 (2×3.7 V) terisolasi** dengan *jumper* `PWR` pada *shield* L293D dilepas serta jalur *common ground* (`GND`) tetap terhubung melalui *header* tumpuk:
- **Baterai 2S #1 (Rel Daya Aktuator):** terhubung khusus ke terminal `EXT_PWR+` / `EXT_PWR−` pada L293D untuk menyuplai tegangan motor ($7.4\text{ V}$ nominal, $8.4\text{ V}$ penuh; tegangan efektif motor $\approx 6.0\text{ V}$ setelah rugi tegangan Darlington L293D $\approx 1.4\text{ V}$).
- **Baterai 2S #2 (Rel Daya Logika):** terhubung terpisah ke `VIN`/DC *jack* Arduino Uno R3 guna mengisolasi logika mikrokontroler, sensor LM393, dan modul komunikasi nirkabel dari *voltage sag* motor.

Skema pengkabelan lengkap beserta pemetaan pin ditunjukkan pada **Gambar 3.1**, sedangkan alur eksekusi *firmware* `pid_motor_tt.ino` disajikan pada **Gambar 3.3**. Algoritma kendali berjalan pada periode pencuplikan tetap $T_a = 20\text{ ms}$ ($50\text{ Hz}$) menggunakan pengukuran selang waktu antar-pulsa (*pulse-period timing* via `micros()`), tapis *Exponential Moving Average* (EMA, $\alpha = 0.35$), suku derivatif berbasis pengukuran (*derivative-on-measurement*) untuk mencegah *derivative kick*, serta pembatas *anti-windup clamping* pada rentang tegangan aktuator $[0,\ 6.0]\text{ V}$. Pengujian karakterisasi utama (*testbench* terangkat / *unloaded* pada *setpoint* $120\text{ RPM}$) direkam melalui antarmuka **USB Serial 115200 baud** pada laju penuh $50\text{ Hz}$ (baterai logika dimatikan saat USB terhubung), sedangkan validasi gerak di lantai (*loaded* pada *setpoint* $90\text{ RPM}$) direkam secara nirkabel melalui modul **BLE HC-05 (`SoftwareSerial` A1/A0, 9600 baud, interval `BT 1 80` / $12.5\text{ Hz}$)** dengan *common* `GND` dan kedua baterai aktif.

![Skema rangkaian dan wiring sistem kendali kecepatan PID](tahap2/plots/gambar_3_1_skema_wiring.png)

**Gambar 3.1** Skema rangkaian/*wiring* sistem kendali kecepatan PID motor DC TT (4WD) dengan rel daya ganda 2× 2S 18650 terpisah.

> *[Sisipkan gambar: Foto realisasi alat fisik mobile robot 4WD dengan rel daya ganda 2× 2S 18650]*

**Gambar 3.2** Foto realisasi alat.

![Diagram alir program PID digital Arduino Uno](tahap2/plots/gambar_3_3_flowchart_pid.png)

**Gambar 3.3** Diagram alir program PID digital pada Arduino Uno ($T_a = 20\text{ ms}$).

### 3.2 Karakteristik Open-Loop (Linearitas Plant)

Pengujian karakteristik statis *open-loop* dilakukan menggunakan perintah `LIN` melalui USB Serial ($50\text{ Hz}$) pada lima tingkat *duty cycle* PWM tanpa kendali PID dengan kondisi wahana terangkat (*unloaded*). Hasil rata-rata kecepatan tunak tiap tingkat dirangkum pada tabel berikut (bersumber langsung dari data eksperimen `linearitas.csv`):

| *Duty Cycle* / PWM | Sinyal Tegangan Est. (V) | *Output* Terukur (RPM) | Catatan Pengamatan |
|---|---:|---:|---|
| 10 % (`PWM 26`) | 0.61 | 0.00 | *Deadzone* (torsi belum mengatasi gesekan statis *gearbox*) |
| 25 % (`PWM 64`) | 1.51 | 0.00 | *Deadzone* (motor belum mulai berputar) |
| 50 % (`PWM 128`) | 3.01 | 154.05 | Zona kerja aktif (linear) |
| 75 % (`PWM 191`) | 4.49 | 179.82 | Zona kerja aktif (linear) |
| 100 % (`PWM 255`) | 6.00 | 193.87 | Zona kerja aktif / batas tegangan efektif $6.0\text{ V}$ |

Pada rentang aktif ($50\text{–}100\%$ PWM), hubungan antara estimasi tegangan efektif jangkar $V_{\text{eff}}$ dan kecepatan putar mengikuti regresi linear:

$$
\text{RPM} = 13.30\,V_{\text{eff}} + 116.04 \qquad (R^2 = 0.9700)
$$

Rasio *gain* statis penuh (*full-scale*) pada $V_{\text{eff}} = 6.00\text{ V}$ adalah $K_{\max} = 193.87 / 6.00 = 32.31\text{ RPM/V}$, hanya berbeda $3.1\%$ dari estimasi awal *datasheet* pada Bab 2 ($33.33\text{ RPM/V}$). Meskipun demikian, terlihat jelas adanya zona mati (*deadzone*) mekanik hingga sekitar $25\%$ PWM ($\le 1.51\text{ V}$) serta kemiringan lokal yang lebih curam saat memasuki zona aktif.

![Grafik karakteristik open-loop PWM vs kecepatan putar](tahap2/plots/gambar_3_4_linearitas.png)

**Gambar 3.4** Grafik hubungan *duty cycle* PWM terhadap keluaran kecepatan putar terukur (RPM).

Sebagai pembanding respons dinamis sebelum kendali *closed-loop*, dilakukan pengujian *step response open-loop* (`open_loop_120.csv`, 231 sampel @ $50\text{ Hz}$) pada **`PWM 96`** ($u = 2.259\text{ V}$). Sistem naik mengikuti kurva orde-1 dengan *delay time* $T_d = 0.220\text{ s}$, *rise time* $T_r = 0.240\text{ s}$, dan mencapai kecepatan tunak $y_{ss} = 117.56\text{ RPM}$ (mendekati *setpoint* nominal $120\text{ RPM}$).

![Grafik step response open-loop tanpa PID](tahap2/plots/gambar_3_5_open_loop.png)

**Gambar 3.5** Grafik *step response open-loop* (tanpa PID) pada `PWM 96` ($u = 2.259\text{ V}$).

### 3.3 Analisis Perbandingan Step Response (3 Variasi Tuning)

#### 3.3.1 Metode Tuning

Identifikasi model *plant* aktual dilakukan dengan metode **kurva reaksi *First-Order Plus Dead Time* (FOPDT)** dua titik Smith langsung dari data *step response open-loop* `open_loop_120.csv` (`PWM 96`, $u = 2.259\text{ V}$, $y_{ss} = 117.56\text{ RPM}$):

- *Gain* statis efektif di sekitar titik kerja $120\text{ RPM}$:
  $$
  K_{\text{eff}} = \frac{y_{ss}}{u} = \frac{117.56\text{ RPM}}{2.259\text{ V}} = 52.04\ \frac{\text{RPM}}{\text{V}}
  $$
- Titik waktu $28.3\%$ dan $63.2\%$ dari nilai tunak masing-masing terukur pada $t_{28.3\%} = 0.180\text{ s}$ dan $t_{63.2\%} = 0.240\text{ s}$, sehingga diperoleh konstanta waktu $T$ dan waktu tunda efektif $L$:
  $$
  T = 1.5\,(t_{63.2\%} - t_{28.3\%}) = 1.5\,(0.240 - 0.180) = 0.090\text{ s}
  $$
  $$
  L = t_{63.2\%} - T = 0.240 - 0.090 = 0.150\text{ s}
  $$

Model FOPDT terkalibrasi di sekitar titik kerja $120\text{ RPM}$ adalah:

$$
G_{\text{aktual}}(s) = \frac{52.04}{0.090\,s + 1}\,e^{-0.150\,s} \quad \left[\frac{\text{RPM}}{\text{V}}\right]
$$

Berdasarkan aturan **Ziegler–Nichols (*Reaction Curve*)**, diperoleh titik awal konservatif:

$$
K_{p,\text{ZN}} = \frac{1.2\,T}{K_{\text{eff}}\,L} = 0.0138, \quad T_{i,\text{ZN}} = 2L = 0.300\text{ s}\ (K_{i,\text{ZN}} = 0.0461), \quad T_{d,\text{ZN}} = 0.5L = 0.075\text{ s}\ (K_{d,\text{ZN}} = 0.00104)
$$

Saat diuji pada perangkat keras, nilai awal simulasi Bab 2 ($K_p = 0.08,\ K_i = 0.65,\ K_d = 0.001$) terbukti terlalu agresif karena $K_{\text{eff}}$ aktual lebih besar ($52.04$ vs $33.33\text{ RPM/V}$) dan terdapat *dead-time* $L = 0.150\text{ s}$, menghasilkan *overshoot* $M_p = 13.20\%$ dan riak di sekitar $120\text{ RPM}$. Sebaliknya, batas bawah Ziegler–Nichols terlalu lambat untuk menembus *deadzone* gesekan statis. Melalui *fine-tuning* terstruktur di antara kedua batas tersebut (4 kandidat eksperimen pada `COM8`), diperoleh kombinasi optimal **$K_p = 0.035,\ K_i = 0.28,\ K_d = 0.001$**.

> **Catatan Kriteria Pengukuran $T_s$:** Pada sinyal perangkat keras riil dengan *encoder* optik 20-slot, *settling time* $T_s$ diukur sebagai waktu pertama saat respons memasuki pita kestabilan ketat $\pm 2\%$ terhadap $y_{ss}$ dan **bertahan secara kontinu minimal $0.50\text{ s}$** (*dwell* 1 putaran penuh poros pada $120\text{ RPM} = 25$ sampel $50\text{ Hz}$ beruntun) guna menghindari bias pembacaan semu akibat riak eksentrisitas celah cakram *encoder*.

#### 3.3.2 Hasil Perbandingan

Seluruh pengujian perbandingan direkam pada *setpoint* $R = 120\text{ RPM}$ (wahana terangkat, USB Serial $50\text{ Hz}$, 231 sampel per skenario) dengan hasil terukur langsung sebagai berikut:

| Parameter | *Open-Loop* (`PWM 96`) | Variasi 1 (Hanya P) | Variasi 2 (PI Osilasi) | Variasi 3 (PID Optimal) |
|---|---:|---:|---:|---:|
| $K_p$ | — | 0.05 | 0.01 | 0.035 |
| $K_i$ | — | 0.00 | 1.50 | 0.28 |
| $K_d$ | — | 0.000 | 0.000 | 0.001 |
| *Delay Time* ($T_d$) | 0.220 detik | 0.140 detik | 0.120 detik | 0.140 detik |
| *Rise Time* ($T_r$) | 0.240 detik | 0.040 detik | 0.080 detik | 0.060 detik |
| *Peak Time* ($T_p$) | 4.340 detik | 0.200 detik | 4.480 detik | 0.280 detik |
| *Settling Time* ($T_s$) | 2.140 detik | 2.400 detik* | 4.620 detik** | **0.660 detik** |
| *Maximum Overshoot* ($M_p$) | 2.36 % | 44.25 % | 36.88 % | **7.50 %** |
| *Steady-State Error* ($e_{ss}$) | 0.00 %*** | 27.12 % | 1.71 % | **0.02 %** |

*\*Pada Variasi 1 (P murni), $T_s$ diukur terhadap nilai tunak aktualnya sendiri ($y_{ss} = 87.45\text{ RPM}$); sistem tidak pernah mencapai pita $\pm 2\%$ terhadap setpoint $120\text{ RPM}$ karena $e_{ss} = 27.12\%$.*
*\*\*Pada Variasi 2 (PI Osilasi), sistem mengalami osilasi kontinu (*limit cycle*) pada rentang $72\text{–}165\text{ RPM}$ dan tidak pernah tunak hingga akhir rekaman ($4.620\text{ s}$).*
*\*\*\*Pada Open-Loop, $e_{ss} = 0.00\%$ dihitung terhadap $y_{ss} = 117.56\text{ RPM}$; terhadap target $120\text{ RPM}$ masih terdapat selisih sebesar $2.03\%$.*

![Grafik perbandingan step response hasil tuning PID pada hardware](tahap2/plots/gambar_3_6_perbandingan_pid.png)

**Gambar 3.6** Grafik *step response* (atas) dan tegangan aktuator $u(t)$ (bawah) hasil *tuning* pada *hardware* untuk *open-loop* dan 3 variasi kendali.

### 3.4 Uji Konsistensi (Repeatability Test $N \ge 5$)

Uji konsistensi dilakukan menggunakan parameter **PID Optimal ($K_p = 0.035,\ K_i = 0.28,\ K_d = 0.001$)** sebanyak $N = 5$ repetisi independen dari kondisi roda berhenti penuh (`rep1.csv` s.d. `rep5.csv`, 231 sampel @ $50\text{ Hz}$ per pengujian):

| Pengujian Ke- | *Settling Time* ($T_s$) [s] | *Overshoot* ($M_p$) [%] | *Steady-State Error* ($e_{ss}$) [%] |
|---|---:|---:|---:|
| Pengujian 1 (`rep1.csv`) | 0.640 | 4.61 | 0.11 |
| Pengujian 2 (`rep2.csv`) | 0.620 | 9.90 | 0.17 |
| Pengujian 3 (`rep3.csv`) | 1.480 | 9.49 | 0.27 |
| Pengujian 4 (`rep4.csv`) | 0.640 | 12.66 | 0.00 |
| Pengujian 5 (`rep5.csv`) | 0.540 | 7.72 | 0.09 |
| **Rata-rata ($\mu$)** | **0.784** | **8.87** | **0.13** |
| **Standar Deviasi ($\sigma$)** | **0.391** | **2.97** | **0.10** |

Perhitungan nilai rata-rata sampel ($\mu$) dan standar deviasi sampel ($\sigma$ dengan faktor koreksi Bessel $N - 1$) menggunakan rumus:

$$
\mu = \frac{1}{N} \sum_{i=1}^{N} x_i, \qquad \sigma = \sqrt{\frac{1}{N - 1} \sum_{i=1}^{N} (x_i - \mu)^2} \qquad (N = 5)
$$

### 3.5 Uji Ketahanan Gangguan (Disturbance Rejection)

#### 3.5.1 Uji Beban Gesekan Berkelanjutan pada *Testbench* ($120\text{ RPM}$)

Pengujian utama dilakukan pada `gangguan_120.csv` (406 sampel @ $50\text{ Hz}$, USB Serial) dengan memberikan gangguan beban gesekan mekanik konstan (*step-load friction*) pada tapak ban roda *encoder* saat kecepatan telah tunak di $120.22\text{ RPM}$ ($u \approx 2.30\text{ V}$, `PWM 98`):

- **Jenis Gangguan Mekanik:** Gesekan mekanik konstan pada tapak roda *encoder* yang diberikan mulai $t = 2.80\text{ s}$, ditahan selama $\approx 3.64\text{ s}$, lalu dilepas kembali pada $t = 6.44\text{ s}$.
- **Waktu Pemulihan (*Recovery Time*):**
  - Saat **beban diberikan** ($t = 2.80\text{ s}$): **`0.58 detik`** (kembali masuk pita $\pm 2\%$ pada $t = 3.38\text{ s}$). Pengendali secara otomatis menaikkan tegangan aktuator dari $2.30\text{ V}$ (`PWM 98`) menjadi rata-rata $3.48\text{ V}$ (`PWM 148`, puncak $3.77\text{ V}$ / `PWM 160`) sehingga kecepatan tetap terjaga pada $120.11\text{ RPM}$ ($\sigma = 2.47\text{ RPM}$) selama beban masih ditahan.
  - Saat **beban dilepas** ($t = 6.44\text{ s}$): **`0.60 detik`** (kembali masuk pita $\pm 2\%$ pada $t = 7.04\text{ s}$) seiring penurunan otomatis tegangan kembali ke $\approx 2.25\text{ V}$.
- **Penyimpangan Maksimum Sinyal:** **`11.10%`** saat beban diberikan (turun ke $106.68\text{ RPM}$ pada $t = 3.02\text{ s}$) dan **`11.27%`** saat beban dilepas (naik sesaat ke $133.52\text{ RPM}$ pada $t = 6.66\text{ s}$).

![Grafik respons uji ketahanan gangguan mekanik 120 RPM](tahap2/plots/gambar_3_7_gangguan.png)

**Gambar 3.7** Grafik respons sistem terhadap gangguan beban gesekan berkelanjutan dan pelepasannya pada *setpoint* $120\text{ RPM}$.

#### 3.5.2 Validasi Lapangan di Lantai ($90\text{ RPM}$ via BLE)

Untuk memvalidasi performa kendali saat memikul beban penuh *chassis* 4WD beserta kedua paket baterai 2S 18650 di permukaan lantai, dilakukan pengujian nirkabel (`loaded_90_gangguan.csv`, 100 sampel @ $12.5\text{ Hz}$ tepat tanpa paket hilang) menggunakan *setpoint* ter-*derate* sebesar **$90\text{ RPM}$** agar aktuator L293D tidak mengalami saturasi penuh seperti pada pengujian lantai $120\text{ RPM}$ sebelumnya (`loaded_floor.csv`: saturasi $86.4\%$ pada `PWM ≥ 254`).

- Selama $t \ge 1.5\text{ s}$, sistem mempertahankan kecepatan rata-rata **`90.17 RPM`** (jelajah stabil $89.87\text{ RPM}$ pada `PWM ≈ 100`) dengan puncak `PWM 174` dan **saturasi `0.0%`**.
- Pada gangguan kontak awal ($t = 2.42\text{ s}$), kecepatan sempat turun ke $64.16\text{ RPM}$ ($-28.71\%$ pada $t = 2.50\text{ s}$), kemudian pengendali menaikkan sinyal kendali ke `PWM 140` ($\approx 3.30\text{ V}$) dan memulihkan kecepatan kembali ke pita $90\text{ RPM}$ pada $t = 3.38\text{ s}$ ($\Delta t = 0.96\text{ s}$).

![Validasi lapangan di lantai 90 RPM via BLE](tahap2/plots/validasi_lantai_90.png)

**Gambar 3.8** Grafik validasi gerak di lantai (*loaded*) pada *setpoint* $90\text{ RPM}$ via BLE (`HC-05`, `BT 1 80`).

---

## BAB 4. EVALUASI DAN ANALISIS KINERJA

### 4.1 Validasi Spesifikasi (Target vs Hasil Nyata)

Perbandingan spesifikasi desain awal (Subbab 1.3) terhadap hasil rata-rata uji konsistensi $N = 5$ pada perangkat keras (Subbab 3.4) disajikan pada tabel berikut:

| Parameter Kinerja | Target Awal (Subbab 1.3) | Hasil Rata-rata ($\mu$) | Status Ketercapaian |
|---|---|---|---|
| *Settling Time* ($T_s$) | $\le 1.0\text{ s}$ | 0.784 s ($\sigma = 0.391\text{ s}$) | **Tercapai** |
| *Maximum Overshoot* ($M_p$) | $\le 10\%$ | 8.87% ($\sigma = 2.97\%$) | **Tercapai** |
| *Steady-State Error* ($e_{ss}$) | $\le 2\%$ | 0.13% ($\sigma = 0.10\%$) | **Tercapai** |

Seluruh parameter kinerja kuantitatif yang ditetapkan pada awal perancangan **berhasil dicapai** pada pengujian perangkat keras nyata dengan akurasi tunak sangat tinggi ($e_{ss} = 0.13\%$, lebih dari $15\times$ di bawah batas toleransi $2\%$).

### 4.2 Analisis Kritis Mendalam

1. **Korelasi Fisik $K_p$, $K_i$, $K_d$ serta Perbandingan *Hardware* vs Simulasi MATLAB Bab 2:**
   - **Pengaruh $K_p$ (Variasi 1):** Pada pengujian perangkat keras, kendali proporsional murni ($K_p = 0.05$) langsung mendorong aktuator ke saturasi $6.0\text{ V}$ di awal ($T_r = 0.040\text{ s}$), tetapi kemudian turun dan tertahan di $y_{ss} = 87.45\text{ RPM}$ dengan galat permanen $e_{ss} = 27.12\%$. Hal ini membuktikan secara eksperimental prediksi Bab 2 bahwa kendali P murni tidak pernah dapat menghapus *steady-state error* pada *plant* kecepatan tipe-0.
   - **Pengaruh $K_i$ (Variasi 2):** Dominasi $K_i = 1.50$ dengan $K_p$ rendah ($0.01$) menekan kesalahan rata-rata menjadi $1.71\%$, namun memicu osilasi kontinu (*limit cycle*) beramplitudo besar ($72\text{–}165\text{ RPM}$, $M_p = 36.88\%$) akibat pergeseran fase integrator yang bergabung dengan *dead-time* mekanik $L = 0.150\text{ s}$, sehingga sinyal PWM berayun penuh $0\text{–}255$ (*bang-bang*).
   - **Pergeseran *Gain* Optimal dari Simulasi ke *Hardware*:** Pada simulasi MATLAB Bab 2 ($G(s) = \frac{33.33}{0.15\,s + 1}$ tanpa *dead-time*), kombinasi optimal adalah $K_p = 0.08,\ K_i = 0.65,\ K_d = 0.001$. Ketika diterapkan langsung ke perangkat keras yang memiliki *gain* lokal jauh lebih tinggi ($K_{\text{eff}} = 52.04\text{ RPM/V}$ akibat karakteristik non-linear pasca-*deadzone* dan suplai daya ganda yang stabil) serta waktu tunda $L = 0.150\text{ s}$, *gain* simulasi tersebut menghasilkan *loop gain* berlebih ($M_p = 13.20\%$ dengan riak $\pm 5\text{–}7\text{ RPM}$). Menurunkan $K_p$ dan $K_i$ secara proporsional ke **$K_p = 0.035,\ K_i = 0.28,\ K_d = 0.001$** sukses mengembalikan margin redaman sehingga $M_p$ turun ke $7.50\%$ dan $T_s$ tercapai dalam $0.660\text{ s}$ pada `var3_optimal.csv`.

2. **Kompromi (*Trade-Off*) Desain:**
   - **Kecepatan vs Saturasi Aktuator L293D pada Beban Lantai:** Pada *setpoint* $120\text{ RPM}$ di atas lantai (`loaded_floor.csv`), berat *chassis* 4WD dan gesekan gulir ban mendorong *driver* L293D bekerja pada `PWM ≥ 254` selama **$86.4\%$** durasi tunak dan hanya mencapai rata-rata $117.89\text{ RPM}$. Dalam kondisi tersaturasi tersebut, pengendali tidak lagi memiliki ruang tegangan (*headroom*) untuk meredam gangguan. Dengan melakukan *derating* titik kerja jelajah lantai menjadi **$90\text{ RPM}$** (`loaded_90_gangguan.csv`), PWM rata-rata turun ke `~100` (**saturasi `0.0%`**), menyisakan ruang kendali hingga `PWM 255` untuk mengompensasi beban maupun gangguan lapangan (terbukti lonjakan hingga `PWM 174` tetap berada jauh di bawah batas saturasi).
   - **Sensitivitas $K_d$ terhadap *Noise* Sensor:** Mempertahankan $K_d = 0.001$ yang sangat kecil menjaga aksi redaman ringan di sekitar *setpoint* tanpa memperkuat fluktuasi selang pulsa dari cakram *encoder* 20-slot menjadi getaran PWM yang memanaskan IC L293D.
   - **Resolusi Telemetri (USB $50\text{ Hz}$ vs BLE $12.5\text{ Hz}$):** Perekaman *testbench* via USB Serial ($115200\text{ baud}$, *full-duplex*) memberikan resolusi penuh $20\text{ ms}$ untuk akurasi parameter transien ($T_d, T_r, T_p, T_s$), sementara pengujian lantai nirkabel via BLE `HC-05` (`SoftwareSerial` *half-duplex*, $9600\text{ baud}$) menggunakan interval `BT 1 80` ($80\text{ ms}$ / $12.5\text{ Hz}$) sebagai titik temu stabil yang menghasilkan nol paket hilang (*jitter* $0\text{ ms}$).

3. **Faktor Non-Idealitas *Hardware*:**
   - ***Deadzone* Mekanik dan Rugi Tegangan L293D:** Data `linearitas.csv` memperlihatkan zona mati penuh hingga $25\%$ PWM ($\le 1.51\text{ V}$) akibat gesekan statis *gearbox* TT, diperparah oleh rugi jatuh tegangan transistor Darlington IC L293D sebesar $\approx 1.4\text{ V}$ yang memangkas tegangan maksimum baterai 2S ($7.4\text{ V}$ nominal) menjadi efektif $\approx 6.0\text{ V}$.
   - **Dampak Arsitektur Catu Daya (*Shared Single-Rail* vs *Separated Dual-Rail*) dan Bukti Kegagalan *Open-Loop*:** Pada konfigurasi awal **rel daya tunggal bersama (*shared single-rail*)**, arus lonjakan keempat motor memicu *voltage sag* dan *brown-out reset* pada ATmega328P serta menurunkan kinerja *open-loop* secara drastis (`PWM 153` hanya mencapai $\approx 55\text{ RPM}$, dan `PWM 255` hanya $\approx 103\text{–}126\text{ RPM}$). Setelah beralih ke **rel daya ganda terpisah (*dual-rail*: 2× 2S 18650 terisolasi dengan *jumper* `PWR` dilepas)** — di samping perbedaan impedansi paket baterai/*holder* — kecepatan *open-loop* melonjak menjadi $\approx 153\text{ RPM}$ pada `PWM 153` dan $193.87\text{ RPM}$ pada `PWM 255`. Perubahan hampir $2.8\times$ pada *duty cycle* PWM yang identik ini menjadi bukti empiris kuat mengapa sistem *open-loop* tidak layak diandalkan di dunia nyata dan menuntut umpan balik PID.
   - ***Backlash Gearbox* dan Kuantisasi *Encoder* 20-Slot:** Sebaran *overshoot* antar-pengulangan pada `rep1.csv` s.d. `rep5.csv` ($M_p = 4.61\text{–}12.66\%$, $\sigma = 2.97\%$) serta perbedaan kecil waktu pulsa pertama ($100\text{ ms}$ vs $120\text{ ms}$) disebabkan oleh sudut berhenti acak cakram *encoder* 20-slot (jarak $18^\circ$ per celah) dan kelonggaran roda gigi plastik (*backlash*). Eksentrisitas fisik cakram juga menghasilkan riak periodik kecil ($\sigma = 1.13\text{–}1.42\text{ RPM}$ di sekitar $120\text{ RPM}$), yang memperjelas mengapa pada `rep3.csv` nilai $T_s$ terukur $1.480\text{ s}$ sementara rata-rata kelima pengulangan tetap memenuhi target ($0.784\text{ s} \le 1.0\text{ s}$).

---

## BAB 5. KESIMPULAN DAN SARAN

### 5.1 Kesimpulan

Berdasarkan seluruh rangkaian pemodelan, simulasi, implementasi perangkat keras, serta pengujian eksperimental yang telah dilakukan, diperoleh kesimpulan yang menjawab tujuan proyek pada Subbab 1.2 sebagai berikut:

1. **Pemodelan dan Kalibrasi *Plant*:** Model fungsi transfer pendekatan awal Tahap 1 $G(s) = \frac{33.33}{0.15\,s + 1}$ telah berhasil disimulasikan di MATLAB R2026a dan dikalibrasi ulang menggunakan data *step response open-loop* aktual (`PWM 96`, $u = 2.259\text{ V}$, $y_{ss} = 117.56\text{ RPM}$) menjadi model FOPDT $G_{\text{aktual}}(s) = \frac{52.04}{0.090\,s + 1}\,e^{-0.150\,s}$, dengan *gain* statis penuh terukur $K_{\max} = 32.31\text{ RPM/V}$ (selisih $3.1\%$ terhadap *datasheet*) dan zona aktif linear pada $50\text{–}100\%$ PWM ($R^2 = 0.9700$).
2. **Korelasi *Gain* dan *Trade-Off* Desain:** Pengujian *hardware* mengonfirmasi teori kendali secara konsisten: kendali P murni ($K_p = 0.05$) meninggalkan $e_{ss} = 27.12\%$, dominasi integral ($K_p = 0.01,\ K_i = 1.50$) memicu *limit cycle* ($M_p = 36.88\%$), dan penyesuaian *gain* ke $K_p = 0.035,\ K_i = 0.28,\ K_d = 0.001$ diperlukan untuk mengompensasi *gain* lokal aktual yang lebih tinggi serta *dead-time* $0.150\text{ s}$ sekaligus menghindari amplifikasi *noise* *encoder*.
3. **Ketercapaian Spesifikasi Kinerja:** Pada uji konsistensi $N = 5$ repetisi pada *setpoint* $120\text{ RPM}$, pengendali PID digital optimal memenuhi seluruh target Subbab 1.3 dengan rata-rata **$T_s = 0.784\text{ s}$** ($\sigma = 0.391\text{ s}$, target $\le 1.0\text{ s}$), **$M_p = 8.87\%$** ($\sigma = 2.97\%$, target $\le 10\%$), dan **$e_{ss} = 0.13\%$** ($\sigma = 0.10\%$, target $\le 2\%$).
4. **Ketahanan Gangguan dan Validasi Lapangan:** Sistem mampu menolak gangguan beban gesekan berkelanjutan pada $120\text{ RPM}$ dengan deviasi maksimum $11.10\%$ dan waktu pemulihan **$0.58\text{ s}$** (saat beban dipasang) serta $11.27\%$ / **$0.60\text{ s}$** (saat beban dilepas) melalui penyesuaian otomatis PWM dari `98` ke `148`. Pada validasi lapangan di lantai (*loaded*), *derating* ke *setpoint* $90\text{ RPM}$ menghilangkan saturasi aktuator ($86.4\%$ menjadi **$0.0\%$**) dan mempertahankan kecepatan rata-rata **`90.17 RPM`** secara nirkabel via BLE `HC-05`.

### 5.2 Saran

Untuk pengembangan sistem pada iterasi berikutnya disarankan beberapa perbaikan teknis berikut:

1. **Mengganti *Driver* Motor L293D dengan H-Bridge MOSFET (TB6612FNG / DRV8833):** Mengeliminasi rugi jatuh tegangan Darlington $\approx 1.4\text{ V}$ sehingga efisiensi daya baterai meningkat, disipasi panas berkurang, dan *headroom* tegangan di beban lantai $120\text{ RPM}$ kembali tersedia.
2. **Meningkatkan Resolusi Sensor *Encoder*:** Menggunakan *encoder* kuadratur atau magnetik (Hall effect) beresolusi tinggi ($\ge 200$ pulsa/putaran) pada kedua sisi roda untuk menurunkan kuantisasi pembacaan, menghilangkan ketidakpastian sudut awal $18^\circ$, dan mendeteksi arah putaran secara akurat.
3. **Menambahkan Sensor Tegangan Baterai (*Feedforward*):** Membaca tegangan rel motor melalui pembagi tegangan pada pin ADC Arduino Uno untuk menormalisasi sinyal kendali terhadap penurunan *state-of-charge* baterai secara *real-time*.
4. **Kendali PID Independen Kiri–Kanan:** Memasang minimal dua *encoder* terpisah agar perbedaan karakteristik mekanik antar-*gearbox* TT dapat dikoreksi oleh masing-masing pengendali PID roda sehingga lintasan robot 4WD tetap lurus tanpa *yaw drift*.

---

## DAFTAR PUSTAKA

[1] K. Ogata, *Modern Control Engineering*, 5th ed. Upper Saddle River, NJ, USA: Prentice Hall, 2010.
[2] K. J. Åström dan R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, 2nd ed. Princeton, NJ, USA: Princeton University Press, 2021.
[3] Texas Instruments, *L293x Quadruple Half-H Drivers Datasheet (SLRS008D)*, Dallas, TX, USA, 2016.
[4] Microchip Technology Inc., *ATmega328P 8-bit AVR Microcontroller with 32K Bytes In-System Programmable Flash Datasheet*, Chandler, AZ, USA, 2018.

---

## LAMPIRAN

**1. Repositori Kode Program** *(PID digital)*: [https://github.com/zakinadhif/the-skm](https://github.com/zakinadhif/the-skm)

**2. Tautan Video Demonstrasi Alat:** [Tautan YouTube / Google Drive Video Pengujian Luring]

**3. Log Penggunaan Kecerdasan Buatan (Level 3 AI [*Editing*])**

| Tanggal | *Tool* AI | *Prompt* / Instruksi Penggunaan | Bagian Disunting | Verifikasi |
|---|---|---|---|---|
| 17/12/2026 | Gemini | Bisa kamu bantu aku menyelesaikan tubes ini? | Ideasi | Sejalan dengan studi kasus yang diambil |
| 30/12/2026 | Antigravity (Gemini) | Perbaiki *parsing* perintah BLE/USB Serial dan hitung metrik transien/*repeatability*/*disturbance* dari CSV hasil uji alat | Skrip `analisis_hardware_tahap2.py` & diagram `gambar_3_1` | Seluruh angka berasal dari CSV rekaman *hardware* asli; diverifikasi dengan `--self-test` |
| 30/12/2026 | Antigravity (Gemini) | Susun dan rapikan bahasa serta struktur Bab 3, Bab 4, dan Bab 5 berdasarkan data pengukuran nyata Tahap 2 | Bab 3, Bab 4, Bab 5 & Lampiran | Sesuai fakta dan konsisten dengan CSV/grafik hasil pengujian |

> **Catatan:** Lampirkan tangkapan layar hasil eksekusi *prompt* AI di setiap baris pada tabel serta dokumentasi foto alat (`gambar_3_2`) sebelum pengumpulan PDF akhir.
