---
title: 'Laporan Tugas Besar SKM 45 Kelompok [Nomor]'
tags: [SKM, Tugas Besar, Laporan]

---

---
title: Laporan Tugas Besar SKM 45 Kelompok [Nomor]
tags: SKM, Tugas Besar, Laporan
lang: id
---

:::info
**Cara memakai template ini**
1. Duplikat catatan ini ke akun HackMD kelompok, lalu ganti seluruh teks dalam `[kurung siku]`.
2. **Laporan Tahap 1** (Minggu ke-13): isi Identitas, Pembagian Peran, **Bab 1**, dan **Bab 2**.
3. **Laporan Akhir** (Minggu ke-16): lengkapi **Bab 1 s.d. Bab 5**, Daftar Pustaka, dan Lampiran.
4. Kotak 6363 *Petunjuk Pengisian* boleh dihapus setelah bagian terkait selesai diisi.
5. Isian bertanda **Contoh** hanya ilustrasi. Ganti dengan data dan alasan kelompok sendiri. **DILARANG KERAS** membuat data fiktif atau merekayasa grafik hasil pengujian.
:::

# LAPORAN PROYEK TUGAS BESAR SISTEM KENDALI DAN MEKANIKA

## "PERANCANGAN DAN IMPLEMENTASI KENDALI PID PADA MOTOR LISTRIK"

| | |
|---|---|
| **Mata Kuliah** | Sistem Kendali dan Mekanika (ACK3AAB3) |
| **Kelas** | [TK-4X-XX] |
| **Kelompok** | [Isi Nomor Kelompok] |
| **Judul Tugas Besar** | [Isi judul] |
| **Objek Kendali** | [Kendali Kecepatan Motor DC / Kendali Posisi Motor Servo/Stepper] |
| **Realisasi PID** | [Digital (mikrokontroler) / Analog (rangkaian Op-Amp)] |
| **Dosen Pengampu** | [Nama Dosen Pengampu] |

[TOC]

---

## Pembagian Peran dan Kontribusi Anggota Kelompok

> Peran berikut mengikuti saran pada instruksi dan boleh disesuaikan dengan kebutuhan kelompok.

| No | Nama Mahasiswa & NIM | Peran & Tanggung Jawab Spesifik |
|---|---|---|
| 1 | [Nama Anggota 1] - [NIM] | *Hardware* & *Wiring* (perakitan sirkuit motor, *driver*, sensor, & mikrokontroler) |
| 2 | [Nama Anggota 2] - [NIM] | *Firmware* & Algoritma PID (pemrograman C++/Arduino PID diskrit & PWM, atau perancangan rangkaian PID analog Op-Amp) |
| 3 | [Nama Anggota 3] - [NIM] | Pengujian & Data *Logging* (eksperimen *open-loop*, 3 *tuning* PID, *repeatability*, & uji gangguan) |
| 4 | [Nama Anggota 4] - [NIM] | Pemodelan & Analisis Data (fungsi transfer *plant*, parameter transien, & *trade-off*) |
| 5 | [Nama Anggota 5] - [NIM] *(opsional)* | Dokumentasi & Integrasi (video demo, repositori GitHub, & *editing* laporan) |

---

## BAB 1. PENDAHULUAN

### 1.1 Latar Belakang

:::info
6363 **Petunjuk Pengisian:** Uraikan permasalahan fisik atau latar belakang rekayasa yang mendasari penggunaan sistem kendali otomatis pada motor listrik kelompok Anda. Jelaskan mengapa kendali *open-loop* tidak memadai dan mengapa algoritma *closed-loop* PID dibutuhkan untuk mencapai kinerja presisi pada aplikasi robotika/industri terkait.
:::

[Tuliskan latar belakang masalah secara rinci dan komprehensif di sini...]

### 1.2 Tujuan Proyek

:::info
6363 **Petunjuk Pengisian:** Tuliskan minimal 3 tujuan kuantitatif dan terukur yang ingin dicapai melalui proyek ini. Gunakan angka target pada Subbab 1.3 agar tujuan dapat diukur.
:::

**Contoh** (sesuaikan dan lengkapi dengan angka target kelompok):
1. Merancang dan memodelkan sistem kendali *closed-loop* PID untuk kecepatan/posisi motor listrik secara simulasi dan *hardware*.
2. Menganalisis korelasi perubahan parameter *gain* ($K_p$, $K_i$, $K_d$) terhadap parameter respons transien ($T_d$, $T_r$, $T_p$, $T_s$, $M_p$, $e_{ss}$).
3. Menguji tingkat konsistensi ($N \geq 5$) dan ketahanan sistem terhadap gangguan mekanik (*disturbance rejection*).

[Tuliskan tujuan proyek kelompok Anda di sini...]

### 1.3 Spesifikasi Desain (Target Kinerja Awal)

:::info
6363 **Petunjuk Pengisian:** Tetapkan angka target kuantitatif awal yang disepakati **sebelum pengujian** dilakukan. Sertakan alasan teknis yang mendasari pemilihan angka target tersebut.
:::

| Parameter Kinerja | Target Spesifikasi Awal | Justifikasi Teknis / Alasan Pemilihan |
|---|---|---|
| *Settling Time* ($T_s$) | 243 [Isi, misal: 2.0] detik | [Isi. **Contoh:** agar motor mencapai kondisi konstan dengan cepat tanpa *lag* berlebih.] |
| *Maximum Overshoot* ($M_p$) | 243 [Isi, misal: 10] % | [Isi. **Contoh:** mencegah lonjakan beban/arus berlebih pada *driver* motor.] |
| *Steady-State Error* ($e_{ss}$) | 243 [Isi, misal: 2] % | [Isi. **Contoh:** memastikan akurasi posisi/kecepatan akhir memenuhi batas toleransi.] |
| Toleransi Kestabilan | [2% / 5%] | Digunakan sebagai toleransi batas pita kestabilan *settling time*. |

---

## BAB 2. DESAIN DAN PEMODELAN SISTEM

### 2.1 Diagram Blok Closed-Loop

:::info
6363 **Petunjuk Pengisian:** Gambarkan diagram blok *closed-loop* lengkap yang mengidentifikasi komponen *Setpoint* $R(s)$, *Error* $E(s)$, Kontroler PID $U(s)$, *Actuator/Driver*, *Plant* Motor $G(s)$, Sensor *Feedback* $H(s)$, dan Sinyal Gangguan $D(s)$.
:::

> 636363 *[Sisipkan gambar: Diagram blok closed-loop]*

**Gambar 2.1** Diagram blok *closed-loop* sistem kendali [kecepatan/posisi] motor [jenis motor].

### 2.2 Pemodelan Matematis PID dan Plant

:::info
6363 **Petunjuk Pengisian:** Tuliskan persamaan PID kontinu, lalu turunkan bentuk yang diimplementasikan: **bentuk diskrit** (PID digital pada mikrokontroler) **atau persamaan rangkaian Op-Amp** (PID analog). Turunkan juga fungsi transfer pendekatan *plant* motor listrik kelompok Anda. Definisikan setiap simbol dan sebutkan sumber nilai parameternya.
:::

**1. Persamaan PID kontinu**

$$
u(t) = K_p\,e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt}
$$

**2a. Persamaan algoritma PID diskrit pada mikrokontroler** *(isi jika PID digital)*

$$
u_k = K_p\,e_k + K_i\,T_a \sum_{j=0}^{k} e_j + K_d\,\frac{e_k - e_{k-1}}{T_a}
$$

dengan $u_k$ = keluaran PID pada sampel ke-$k$, $e_k$ = *error* pada sampel ke-$k$, dan $T_a$ = periode *sampling*.

[Tuliskan langkah penurunan dari bentuk kontinu ke bentuk diskrit, serta nilai $T_a$ yang digunakan.]

**2b. Persamaan rangkaian PID analog Op-Amp** *(isi jika PID analog)*

$$
G_c(s) = \frac{U(s)}{E(s)} = K_p + \frac{K_i}{s} + K_d\,s
$$

[Tuliskan hubungan nilai resistor dan kapasitor terhadap $K_p$, $K_i$, dan $K_d$ sesuai topologi rangkaian yang digunakan. **Contoh** untuk topologi paralel: $K_p = R_2/R_1$, $K_i = 1/(R_i C_i)$, $K_d = R_d C_d$.]

**3. Fungsi transfer *plant* motor listrik $G(s)$**

Model kecepatan (orde 1):

$$
G(s) = \frac{K}{\tau s + 1}
$$

Model posisi (untuk objek kendali posisi):

$$
G(s) = \frac{K}{s\,(\tau s + 1)}
$$

[Tuliskan penurunan model yang digunakan, nilai $K$ dan $\tau$, serta sumbernya (*datasheet*, pengukuran, atau identifikasi eksperimen).]

### 2.3 Spesifikasi Perangkat Keras dan Komponen

:::info
6363 **Petunjuk Pengisian:** Rincikan komponen fisik yang digunakan beserta spesifikasi teknis utamanya.
:::

| Komponen | Tipe/Model yang Digunakan | Spesifikasi Utama |
|---|---|---|
| Motor listrik | [**Contoh:** Motor DC JGB37-520] | [**Contoh:** rasio *gearbox* 1:30] |
| *Driver* motor | [**Contoh:** BTS7960 *High Power Driver* 43A / Modul L298N *Dual H-Bridge*] | [Isi] |
| Sensor *feedback* | [**Contoh:** *Rotary Encoder Hall Effect Magnetic*] | [**Contoh:** 11 PPR / 330 PPR setelah *gearbox*] |
| Mikrokontroler *(PID digital)* | [**Contoh:** ESP32 DevKit V1 / Arduino Uno R3] | [Isi] |
| Rangkaian PID analog *(PID analog)* | [Jenis Op-Amp] | [Nilai R dan C] |

### 2.4 Simulasi Respons Transien dan Pengaruh Variasi Gain PID

:::info
6363 **Petunjuk Pengisian:** Lakukan simulasi respons transien untuk mengamati pengaruh variasi parameter *gain* ($K_p$, $K_i$, $K_d$) terhadap kurva *step response*. Sebutkan perangkat lunak dan model yang disimulasikan, sajikan grafik dan tabel hasil, lalu analisis korelasi fisik variasi *gain* terhadap kurva transien serta *trade-off* desainnya. Bagian ini dinilai pada Aspek 2 rubrik Tahap 1 (60 poin).
:::

- **Perangkat lunak simulasi:** [**Contoh:** Scilab/Matlab, TinkerCAD]
- **Model yang disimulasikan:** [*Plant* $G(s)$ dari Subbab 2.2 dan pengendali PID yang digunakan]

| Variasi | $K_p$ | $K_i$ | $K_d$ | $T_d$ (s) | $T_r$ (s) | $T_p$ (s) | $T_s$ (s) | $M_p$ (%) | $e_{ss}$ (%) |
|---|---|---|---|---|---|---|---|---|---|
| Variasi 1 | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] |
| Variasi 2 | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] |
| Variasi 3 | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] |
| [Tambahkan baris bila perlu] | | | | | | | | | |

> 636363 *[Sisipkan gambar: Grafik simulasi step response]*

**Gambar 2.2** Grafik simulasi *step response* untuk variasi $K_p$, $K_i$, $K_d$.

[Tuliskan analisis simulasi: pengaruh fisik setiap perubahan *gain* terhadap $T_d$, $T_r$, $T_p$, $M_p$, $T_s$, serta *trade-off* desain yang muncul.]

---

## BAB 3. IMPLEMENTASI DAN PENGUJIAN HARDWARE

### 3.1 Realisasi Sistem

:::info
6363 **Petunjuk Pengisian:** Sajikan skema rangkaian/*wiring* dan foto alat yang telah dirakit. Untuk PID digital, sertakan diagram alir program. Untuk PID analog, sertakan skema rangkaian Op-Amp beserta nilai komponennya.
:::

> 636363 *[Sisipkan gambar: Skema rangkaian]*

**Gambar 3.1** Skema rangkaian/*wiring* sistem.

> 636363 *[Sisipkan gambar: Foto realisasi alat]*

**Gambar 3.2** Foto realisasi alat.

> 636363 *[Sisipkan gambar: Diagram alir program atau rangkaian PID analog]*

**Gambar 3.3** [Diagram alir program PID digital / Skema rangkaian PID analog Op-Amp].

### 3.2 Karakteristik Open-Loop (Linearitas Plant)

:::info
6363 **Petunjuk Pengisian:** Sajikan tabel dan grafik hubungan antara nilai masukan PWM (tanpa kendali PID) terhadap keluaran nyata (RPM/sudut) untuk membuktikan batas linearitas sistem. Untuk objek kendali posisi, keluaran dapat dinyatakan sebagai kecepatan sudut poros (posisi merupakan integral dari kecepatan). Sertakan juga grafik *step response open-loop* sebagai pembanding respons sebelum dikontrol.
:::

| *Duty Cycle* / PWM | Sinyal Tegangan (V) | *Output* Terukur (RPM / 248) | Catatan Pengamatan |
|---|---|---|---|
| 10 % | [Isi] | [Isi] | [Isi, mis. *deadzone* / linear / saturasi] |
| 25 % | [Isi] | [Isi] | [Isi] |
| 50 % | [Isi] | [Isi] | [Isi] |
| 75 % | [Isi] | [Isi] | [Isi] |
| 100 % | [Isi] | [Isi] | [Isi] |

> 636363 *[Sisipkan gambar: Grafik PWM vs output]*

**Gambar 3.4** Grafik hubungan *duty cycle* PWM terhadap keluaran terukur.

> 636363 *[Sisipkan gambar: Grafik step response open-loop]*

**Gambar 3.5** Grafik *step response open-loop* (tanpa PID).

### 3.3 Analisis Perbandingan Step Response (3 Variasi Tuning)

:::info
6363 **Petunjuk Pengisian:** Jelaskan metode *tuning* yang digunakan, lalu ambil data grafik *step response* untuk minimal 3 variasi *gain* PID (misal: Hanya P, PID Osilasi, dan PID Optimal). Ukur seluruh parameter transien dari grafik. Pastikan setiap grafik memiliki judul, label sumbu, satuan, dan skala yang jelas.
:::

#### 3.3.1 Metode Tuning

[Jelaskan metode *tuning* (*continuous cycle*, *reaction curve*, atau lainnya), parameter yang diperoleh dari pengujian (**contoh:** $K_u$ dan $P_u$, atau $L$ dan $T$), serta perhitungan nilai $K_p$, $K_i$, $K_d$.]

#### 3.3.2 Hasil Perbandingan

| Parameter | *Open-Loop* (tanpa PID) | Variasi 1 (Hanya P) | Variasi 2 (PID Osilasi) | Variasi 3 (PID Optimal) |
|---|---|---|---|---|
| $K_p$ | 45 | [Isi] | [Isi] | [Isi] |
| $K_i$ | 45 | [Isi] | [Isi] | [Isi] |
| $K_d$ | 45 | [Isi] | [Isi] | [Isi] |
| *Delay Time* ($T_d$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Rise Time* ($T_r$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Peak Time* ($T_p$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Settling Time* ($T_s$) | [Isi] detik | [Isi] detik | [Isi] detik | [Isi] detik |
| *Maximum Overshoot* ($M_p$) | [Isi] % | [Isi] % | [Isi] % | [Isi] % |
| *Steady-State Error* ($e_{ss}$) | [Isi] % | [Isi] % | [Isi] % | [Isi] % |

> 636363 *[Sisipkan gambar: Grafik step response variasi tuning]*

**Gambar 3.6** Grafik *step response* hasil *tuning* pada *hardware* untuk setiap variasi.

### 3.4 Uji Konsistensi (Repeatability Test 45 N 242 5)

:::info
6363 **Petunjuk Pengisian:** Lakukan pengujian *step response* menggunakan parameter PID Optimal sebanyak minimal 5 kali repetisi ($N \geq 5$). Tambahkan baris bila $N > 5$. Hitung rata-rata ($\mu$) dan standar deviasi ($\sigma$), lalu tuliskan rumus yang digunakan.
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
6363 **Petunjuk Pengisian:** Berikan gangguan mekanik/beban mendadak saat sistem dalam kondisi *steady-state*. Catat grafik penurunan performa dan hitung waktu pemulihannya (*Recovery Time*), yaitu waktu sejak gangguan diberikan hingga sistem kembali mencapai *setpoint* (di dalam pita toleransi yang dipilih pada Subbab 1.3).
:::

- **Jenis Gangguan Mekanik:** [**Contoh:** menahan poros motor secara manual selama 2 detik / memberi beban tambahan]
- **Waktu Pemulihan (*Recovery Time*):** [Isi] detik
- **Penyimpangan Maksimum Sinyal:** [Isi] % dari *setpoint*

> 636363 *[Sisipkan gambar: Grafik uji gangguan]*

**Gambar 3.7** Grafik respons sistem terhadap gangguan mekanik.

---

## BAB 4. EVALUASI DAN ANALISIS KINERJA

### 4.1 Validasi Spesifikasi (Target vs Hasil Nyata)

:::info
6363 **Petunjuk Pengisian:** Bandingkan spesifikasi target awal dari Subbab 1.3 dengan hasil rata-rata pengujian *hardware* dari Subbab 3.4.
:::

| Parameter Kinerja | Target Awal (Subbab 1.3) | Hasil Rata-rata ($\mu$) | Status Ketercapaian |
|---|---|---|---|
| *Settling Time* ($T_s$) | 243 [Target] s | [Hasil] s | [Tercapai / Tidak] |
| *Maximum Overshoot* ($M_p$) | 243 [Target] % | [Hasil] % | [Tercapai / Tidak] |
| *Steady-State Error* ($e_{ss}$) | 243 [Target] % | [Hasil] % | [Tercapai / Tidak] |

### 4.2 Analisis Kritis Mendalam

:::info
6363 **Petunjuk Pengisian:** Berikan analisis mendalam mengenai korelasi $K_p$, $K_i$, $K_d$, kompromi desain (*trade-off*), dan faktor non-idealitas *hardware*.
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

:::info
6363 **Petunjuk Pengisian:** Cantumkan seluruh sumber yang dirujuk dalam laporan (buku, artikel jurnal, *datasheet*). Gunakan satu gaya sitasi secara konsisten (**contoh:** IEEE).
:::

[1] [Penulis, *Judul*, Penerbit/Jurnal, Tahun.]
[2] [...]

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

