---
title: 'Laporan Tugas Besar SKM — Kelompok [Nomor]'
tags: [SKM, Tugas Besar, Laporan]

---

---
title: Laporan Tugas Besar SKM — Kelompok [9]
tags: SKM, Tugas Besar, Laporan
lang: id
---

:::info
**Cara memakai template ini**
1. Duplikat catatan ini ke akun HackMD kelompok, lalu ganti seluruh teks dalam `[kurung siku]`.
2. **Laporan Tahap 1** (Minggu ke-13): isi Identitas, Pembagian Peran, **Bab 1**, dan **Bab 2**.
3. **Laporan Akhir** (Minggu ke-16): lengkapi **Bab 1 s.d. Bab 5**, Daftar Pustaka, dan Lampiran.
4. Kotak 💡 *Petunjuk Pengisian* boleh dihapus setelah bagian terkait selesai diisi.
5. Isian bertanda **Contoh** hanya ilustrasi. Ganti dengan data dan alasan kelompok sendiri. **DILARANG KERAS** membuat data fiktif atau merekayasa grafik hasil pengujian.
:::

# LAPORAN PROYEK TUGAS BESAR SISTEM KENDALI DAN MEKANIKA

## "BALL AND BEAM BALANCER"

| | |
|---|---|
| **Mata Kuliah** | Sistem Kendali dan Mekanika (ACK3AAB3) |
| **Kelas** | [TK-48-06] |
| **Kelompok** | [9] |
| **Judul Tugas Besar** | [Ball and Beam Balancer] |
| **Objek Kendali** | [Motor Servo (Posisi)] |
| **Realisasi PID** | [Digital Mikrokontroler (Arduino)] |
| **Dosen Pengampu** | [Faisal Candrasyah Hasibuan] |

[TOC]

---

## Pembagian Peran dan Kontribusi Anggota Kelompok

> Peran berikut mengikuti saran pada instruksi dan boleh disesuaikan dengan kebutuhan kelompok.

| No | Nama Mahasiswa & NIM | Peran & Tanggung Jawab Spesifik |
|---|---|---|
| 1 | [Aksama Widi Nugraha] - [NIM] | *Hardware* & *Wiring* (perakitan sirkuit motor, *driver*, sensor, & mikrokontroler) |
| 2 | [Muhamad Rizkia Gumilang] - [NIM] | *Firmware* & Algoritma PID (pemrograman C++/Arduino PID diskrit & PWM, atau perancangan rangkaian PID analog Op-Amp) |
| 3 | [Bagus Suryansyah Dharmawinata] - [101032400046] | Pengujian & Data *Logging* (eksperimen *open-loop*, 3 *tuning* PID, *repeatability*, & uji gangguan) |
| 4 | [Danu Yoda Lingga Ramadhan] - [101032400078] | fungsi transfer *plant*, parameter transien, & *trade-off*) |
| 5 | [Nama Anggota 5] - [NIM] *(opsional)* | Dokumentasi & Integrasi (video demo, repositori GitHub, & *editing* laporan) |

---

## BAB 1. PENDAHULUAN

### 1.1 Latar Belakang

:::info
💡 **Petunjuk Pengisian:** Uraikan permasalahan fisik atau latar belakang rekayasa yang mendasari penggunaan sistem kendali otomatis pada motor listrik kelompok Anda. Jelaskan mengapa kendali *open-loop* tidak memadai dan mengapa algoritma *closed-loop* PID dibutuhkan untuk mencapai kinerja presisi pada aplikasi robotika/industri terkait.
:::

[Sistem *ball and beam* merupakan salah satu alat yang kerap digunakan dalam sistem kendali. Sebuah bola diletakkan di beam yang kemiringannya diatur oleh motor, dan tugas dari sistem kendali ini adalah mencoba untuk menahan bola pada posisi tengah pada sepanjang lintasan beam tersebut. Meskipun konstruksinya sederhana, sistem ini memiliki sifat yang sama dengan persoalan keteknikan yang nyata, seperti robot penyeimbang, dan lain-lain.]

[Sifat fisik utama yang membuat alat ini menantang adalah ketidakstabilan alaminya. Begitu lintasan miring sedikit saja, gaya gravitasi menyebabkan bola berjalan ke arah dengan area yang lebih rendah. Posisi bola merupakan hasil integral ganda dari sudut lintasan, sehingga *plant* bersifat integrator ganda (dua kutub di $s = 0$). Akibatnya, kesalahan sudut yang sangat kecil, misalnya disebabkan oleh pemasangan beam yang tidak benar-benar datar, gesekan bergulir, atau sentuhan dari luar menyebabkan bola menjadi jatuh dari lintasan. ]

[Kendali *open loop*, tidak cocok pada alat ini karena dibutuhkan feedback dari sensor ultrasonik HC-SR04. untuk membaca posisi bola. Selain itu, setiap gangguan atau ketidakpastian parameter (panjang lengan servo, massa dan jenis bola, offset pemasangan) akan langsung menggeser bola tanpa ada koreksi.]

[Oleh karena itu, dibutukan sistem kendali *closed loop*, posisi bola diukur oleh sensor ultrasonik HC-SR04, dihaluskan dengan filter median untuk meredan *noise* pantulan, lalu dibandingkan dengan *setpoint* oleh mikrokontroler Arduino Uno R3. Kontroler PID menghitung sudut servo yang dibutukhan: 

- komponen proporsional ($K_p$) memberi gaya pemulih sebanding dengan *error*;
- komponen derivatif ($K_d$) sangat penting pada *plant* integrator ganda, karena tanpa redaman dari $K_d$ sistem hanya akan berosilasi atau bahkan tidak stabil, dan komponen ini berperan sebagai "rem" saat bola mendekati *setpoint*;
- komponen integral ($K_i$) menghilangkan *steady state error* akibat gangguan konstan, misalnya *beam* yang tidak terpasan datar sempurna (analog dengan *gravity problem* pada kontrol proporsional)

Dengan kombinasi ketiganya, sistem diharapkan mampu menempatkan bola secara presisi, cepat, dan tahan terhadap gangguan.

### 1.2 Tujuan Proyek

1. Merancang dan mengimplementasikan kendali PID diskrit pada Arduino Uno R3 yang mampu menahan bola pada *setpoint* dengan *setting time* $T_s\leq 5$, *maximum overshoot* $M_p \leq 20\%$, dan *steady-state error* $e_{ss} \leq 1$ cm untuk perubahan *setpoint* (*step*) sebesar 10 cm.
2. Memodelkan *plant* (servo SG90 dan mekanisme *ball and beam*) dalam bentuk fungsi transfer, mengidentifikasi parameter $K_b$ dan $\tau$ dari pengukuran, lalu membandingkan respons simulasi dengan respons *hardware*.
3. Menganalisis pengaruh perubahan *gain* $K_p$, $K_i$, dan $K_d$ terhadap parameter respons transien ($T_d$, $T_r$, $T_p$, $T_s$, $M_p$, $e_{ss}$) melalui minimal 3 set *tuning* PID, baik pada simulasi maupun pada *hardware*.
4. Menguji konsistensi sistem (*repeatability*, $N \geq 5$ pengulangan) dan ketahanan terhadap gangguan mekanik (*disturbance rejection*): bola harus kembali ke pita dengan ±1 cm dari *setpoint* dalam waktu $\leq 5$ s setelah diberi dorongan 


### 1.3 Spesifikasi Desain (Target Kinerja Awal)

| Parameter Kinerja | Target Spesifikasi Awal | Justifikasi Teknis / Alasan Pemilihan |
|---|---|---|
| *Settling Time* ($T_s$) | ≤ 5 detik | [*Plant* tidak stabil secara alami dan kecepatan respons dibatasi oleh kecepatan servo SG90 (rentang jarak 0,1 sampai dengan 60 derajat), periode *sampling* HC-SR04, serta tunda dari filter median, Target yang jauh lebih cepat menuntut *gain* besar yang memperkuat *noise* sensor dan mendorong servo ke saturasi. Untuk kriteria 2%, $T_s \approx 4/ (\zeta\omega_n) \leq 5$ s berarti $\zeta\omega_n \geq 0{,}8$ rad/s]. |
| *Maximum Overshoot* ($M_p$) | ≤ 20 %  | [Lintasa bola hanya 24 cm, sehingga *overshoot* yang benar beresiko membuat bola menabrak ujung lintasan atau jatuh. Untuk *step* 10 cm, $M_p = 20\%$ berarti simpangan maksimum 2 cm. Pada sistem orde dua, $M_p \leq 20\%%$ setara dengan $\zeta \geq 0{,}456$, masih di dalam rentang redaman yang disarankan $0{,}4 < \zeta < 0{,}8$]. |
| *Steady-State Error* ($e_{ss}$) | ≤ 1 cm (≈ 10% dari *step* 10cm)  | Resolusi HC-SR04 sekitar 0.3cm, dan permukaan bola yang melengkung serta lebar berkas ultrasonik (±15°) menambah sebaran pembacaan. Batas 1 cm (sekitar tiga kali resolusi sensor) realistis untuk dicapai dan masih cukup presisi untuk aplikasi penempatan posisi. |
| Toleransi Kestabilan | [±1 cm dari *setpoint* (≈ 10% untuk *step* 10 cm); $T_s$ dengan kriteria 2% juga dilaporkan sebagai pembanding] | Disamakan dengan batas $e_{ss}$ dan formulir pengajuan judul kelompok. Pita yang lebih sempit dari resolusi efektif sensor tidak bermakna secara fisik. |

---

## BAB 2. DESAIN DAN PEMODELAN SISTEM

### 2.1 Diagram Blok Closed-Loop

:::info
💡 **Petunjuk Pengisian:** Gambarkan diagram blok *closed-loop* lengkap yang mengidentifikasi komponen *Setpoint* $R(s)$, *Error* $E(s)$, Kontroler PID $U(s)$, *Actuator/Driver*, *Plant* Motor $G(s)$, Sensor *Feedback* $H(s)$, dan Sinyal Gangguan $D(s)$.
:::

> ![Diagram.drawio (1)](https://hackmd.io/_uploads/SkcJp9tl7l.png)



**Gambar 2.1** Diagram blok *closed-loop* sistem kendali [kecepatan/posisi] motor [jenis motor].

### 2.2 Pemodelan Matematis PID dan Plant

**1. Persamaan PID kontinu**

$$
u(t) = K_p\,e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt}
$$

dengan $u(t)$ = perintah sudut servo (°), $e(t)$ = *error* posisi bola (cm), $K_p$ (°/cm), $K_i$ (°/(cm·s)), dan $K_d$ (°·s/cm).

**2a. Persamaan algoritma PID diskrit pada mikrokontroler** 

Penurunan dari bentuk kontinu ke bentuk diskrit dengan segala periode *sampling* $T_a$ dan waktu $t = kT_a$:

- Suku integral didekati dengan jumlah persegi panjang (*rectangular / backward Euler*):
$\displaystyle \int_0^{kT_a} e(\tau)\,d\tau \approx T_a \sum_{j=0}^{k} e_j$

-Suku derivatif didekati dengan selisih mundur(*backward difference*):
$\displaystyle \left.\frac{de}{dt}\right|_{t=kT_a} \approx \frac{e_k - e_{k-1}}{T-a}$

Substitusi ke persamaan kontinu menghasilkan:

$$
u_k = K_p\,e_k + K_i\,T_a \sum_{j=0}^{k} e_j + K_d\,\frac{e_k - e_{k-1}}{T_a}
$$

dengan $u_k$ = keluaran PID pada sampel ke-$k$, $e_k$ = *error* pada sampel ke-$k$, dan $T_a$ = periode *sampling*.

Rencana implementasi pada *firmware*:

- $T_a = 50$ ms (20 Hz) [**rencana awal, dikonfirmasi oleh Anggota 2**]. Untuk jarak *beam* < 50 cm, gema HC-SR04 kembali dalam waktu < 3 ms, sehingga 50 ms cukup untuk satu pengukuran ditambah perhitungan PID. Bila dipakai siklus 60 ms sesuai saran *datasheet* HC-SR04, simulasi Subbab 2.4 perlu dijalankan ulang.
- Filter median 5 sampel terakhir [**asumsi jumlah sampel, dikonfirmasi oleh Anggota 2**]. Filter ini membuang lonjakan pembacaan, tetapi menimbulkan tunda efektif sekitar $2T_a = 100$ ms pada sinyal yang berubah.
- Keluaran $u_k$ dibatasi (saturasi) pada ±30° dari posisi datar, dan suku integral memakai *anti-windup* (*clamping*): penjumlahan *error* dihentikan selama keluaran tersaturasi. 
- Sudut $\theta = 90° + u_k$ dikirim ke servo melalui pustaka 'Servo.h' (PWM 50 Hz)


**2b. Persamaan rangkaian PID analog Op-Amp** 

Tidak digunakan, karena PID direalisasikan secara digital pada Arduino Uno R3.

**3. Fungsi transfer *plant* motor listrik $G(s)$**

Berbeda dengan motor DC biasa, servo SG90 sudah memiliki kendali posisi internal. Karena itu bentuk $K/(s(\tau s+1))$ pada template tidak dipakai langsung untuk motornya, dan *plant* disusun dari dua bagian: servo dan mekanisme bola-*beam*.

*a) Aktuator servo SG90.* Respons sudut aktual $\theta$ terhadap perintah $\theta_{ref}$ didekati orde satu:

$$
G_{servo}{s} = \frac{\Theta(s)}{\Theta_{ref}{s}} = \frac{1}{\tau s + 1}
$$

*b) Dinamika bola diatas beam.* Dengan persamaan Lagrange untuk bola bermassa $m$, jari-jari $R$, dan momen inersia $3$ yang menggelinding tanpa slip di atas *beam* bersudut $\alpha$:

$$
\left(\frac{J}{R^2} + m\right)\ddot{x} + m g \sin\alpha - m x\,\dot(\alpha)^2 = 0
$$

Untuk sudut kecil ($\sin\alpha \approx \alpha$) dan $\dot{\alpha}^2 \approx 0$, dan dengan arah positif $x$ dipilih searah turunnya bola:

$$
\ddot{x} = \frac{m g}{J/R^2 + m}\,\alpha = c\,g\,\alpha, \qquad c = \frac{1}{1 + J/(mR^2)}
$$

dengan $c = 5/7$ untuk bola pejal dan $c = 3/5$ untuk bola berongga berdinding tipis (bola pingpong). Sudut *beam* dihubungkan ke sudut servo melalui *horn* servo sepanjang $d$ dan kawat penghubung yang dikaitkan ke ujung bawah lengan tuas karton di bawah *beam*, berjarak $\ell$ dari poros *pivot*. Untuk sudut kecil, perpindahan ujung *horn* $d\,\theta$ sama dengan perpindahan ujung tuas $\ell\,\alpha$, sehingga $\alpha \approx (d/\ell)\,\theta$. Transformasi Laplace dengan kondisi awal nol menghasilkan:

$$
G_{bb}(s) = \frac{X(s)}{\Theta(s)} = \frac{c\,g\,d/\ell}{s^2} = \frac{K_b}{s^2}
$$

*c) Plant total* (servo + bola-*beam*):

$$
G(s) = \frac{x(s)}{\Theta_{ref}(s)} = \frac{K_b}{s^2\,(\tau s + 1)}
$$

*Plant* memiliki dua kutub di $5 = 0$ (integrator ganda), sehingga sistem tidak stabil asimptotik. Komponen derivatif diperlukan untuk memberi redaman.

*Nilai parameter yang dipakai (ESTIMASI, wajib diganti dengan hasil pengukuran)*

| Parameter | Nilai estimasi | Sumber / status |
|---|---|---|
| Panjang lengan tuas $\ell$ (poros *pivot* ke titik kait kawat pada tuas karton) | 0,08 m | **Diukur** pada alat |
| Panjang lintasan bola $L$ (dari pembatas dekat sensor ke ujung lain) | 0,24 m | **Diukur** pada alat; menentukan rentang gerak bola, tidak masuk ke $G(s)$ | 
| Panjang lengan (*horn*) servo $d$ | 0,25 m | **Asumsi** (belum diukur), ukur jarak poros servo ke lubang *horn* yang dipakai |
| Jenis bola, $c$ | bola pingpong, $c = 3/5$ | **Sesuai alat** (terlihat pada video); diameter standar 40 mm, massa ±2,7 g |
| $g$ | 9,81 m/s² | Konstanta |
| $K_b = c\,g\,d/\ell$ | 1,84 m/s²/rad = **3,21 cm/s² per derajat servo** | Dihitung dari nilai di atas (bergantung pada $d$ yang masih asumsi) |
| Konstanta waktu servo $\tau$ | 0,10 s | **Estimasi** dari *datasheet* SG90 (±0,1 s/60° pada 4,8 V, tanpa beban). Identifikasi dari rekaman respons *step* servo |
| Laju maksimum servo | 600 °/s | Dari *datasheet* (0,1 s/60°) | 
| *Offset* sudut *beam* $\Theta_0$ (gangguan $D$) | −2° | **Asumsi** untuk simulasi uji gangguan konstan |

Rencana identifikasi parameter dari eksperimen (oleh Anggota 3 dan 4): 
(1) $\tau$ diperoleh dari rekaman repons servo terhadap perintah *step* kecil, yaitu waktu mencapai 63,2% nilai akhir ;
(2) $K_b$ diperoleh dengan memiringkan *beam* pada sudut servo tetap $\Theta$, merekam posisi bola terhadap waktu, lalu mencocokan $x(t) = \tfrac{1}{2} K_b \theta\, t^2$.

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

| Komponen | Tipe/Model yang Digunakan | Spesifikasi Utama |
|---|---|---|
| Motor listrik (aktuator) | Motor servo SG90 | Tegangan 4,8-6 V; torsi ±1,8 kg·cm (4,8 V); kecepatan ±0,1 s/60° (4,8 V); rentang ±180°; sinyal PWM 50 Hz, lebar pulsa ±0,5–2,4 ms |
| *Driver* motor | Tidak ada *driver* eksternal (*driver* dan kendali posisi internal servo SG90) | Sinyal PWM langsung dari pin digital Arduino; catu daya servo 5 V [isi: dari pin 5V Arduino atau catu daya eksternal] |
| Sensor *feedback* | Sensor ultrasonik HC-SR04 + filter median | Tegangan 5 V, ±15 mA; frekuensi 40 kHz; jangkauan 2–400 cm; resolusi ±0,3 cm; sudut efektif ±15°; pulsa *trigger* 10 µs |
| Mikrokontroler *(PID digital)* | Arduino Uno R3 | ATmega328P 16 MHz; *flash* 32 KB; SRAM 2 KB; 14 pin I/O digital (6 PWM); 6 input analog; pustaka 'Servo.h' |
| Mekanik *ball and beam* | *Beam* kanal-U dari *styrofoam*, ditumpu penyangga tusuk kayu pada dua penyangga samping styrofoam bola pingpong | Panjang lintasan bola $L$ = 24 cm; lengan tuas $\ell$ = 8 cm; panjang *horn* $d$ = [isi] (simulasi sementara memakai 2,5 cm); rasio $\alpha/\theta = d/\ell \approx 0{,}31$, sehingga ±30° servo ≈ ±9,4° kemiringan *beam* |
| Rangkaian PID analog *(PID analog)* | Tidak digunakan | - |

**Deskripsi alat yang dirakit** (berdasarkan cuplikan video dan foto mekanisme alat):

- *Beam* berupa kanal berbentuk V dari *styrofoam*, sehingga bola pingpong bergulir di antara dua dinding samping dan tidak mudah jatuh ke samping.
- Sensor HC-SR04 dipasang di salah satu ujung *beam*, menghadap sepanjang kanal. Karena sensor ikut miring bersama *beam*, yang terukur langsung adalah jarak bola sepanjang lintasan ($x$), bukan jarak horizontal.
- *Beam* berputar pada poros berupa batang kecil yang menembus bagian atas dua penyangga samping *styrofoam* (titik *pivot*).
- Di bawah *beam*, tepat di sekitar *pivot*, terdapat lengan tuas dari karton yang menggantung di bawah. Servo SG90 dipasang rendah di atas alas, dan ujung *horn*-nya dihubungkan dengan kawat ke ujung bawah lengan tuas tersebut. Saat *horn* berputar, kawat menarik atau mendorong ujung tuas ke samping sehingga *beam* miring.
- Seluruh rangka berdiri di atas alas karton, dengan kabel servo dan sensor menuju Arduino.

Implikasi untuk perancangan:
- Jarak minimum HC-SR04 adalah 2 cm, dan bola tidak boleh terlalu dekat dengan sensor. *Setpoint* sebaiknya dipilih di daerah tengah *beam*, misalnya 6-18 cm dari pembatas dekat sensor. Uji *step* 10 cm masih muat di dalam lintasan 24 cm ini.
- Dinding kanal dapat memantulkan gelombang ultrasonik dan membuat pembacaan melonjak sesekali. Hal ini menjadi alasan penggunaan filter median.
- *Styrofoam* ringan sehingga beban servo kecil, tetapi kawat penghubung yang lentur dan lubang kait yang longgar dapat menimbulkan *backlash* (zona mati sudut). Efek ini belum di modelkan.

### 2.4 Simulasi Respons Transien dan Pengaruh Variasi Gain PID

:::info
💡 **Petunjuk Pengisian:** Lakukan simulasi respons transien untuk mengamati pengaruh variasi parameter *gain* ($K_p$, $K_i$, $K_d$) terhadap kurva *step response*. Sebutkan perangkat lunak dan model yang disimulasikan, sajikan grafik dan tabel hasil, lalu analisis korelasi fisik variasi *gain* terhadap kurva transien serta *trade-off* desainnya. Bagian ini dinilai pada Aspek 2 rubrik Tahap 1 (60 poin).
:::

- **Perangkat lunak simulasi:** [**Contoh:** Scilab/Matlab, TinkerCAD]
- **Model yang disimulasikan:** [*Plant* $G(s)$ dari Subbab 2.2 dan pengendali PID yang digunakan]

| Variasi | $K_p$ | $K_i$ | $K_d$ | $T_d$ (s) | $T_r$ (s) | $T_p$ (s) | $T_s$ (s) | $M_p$ (%) | $e_{ss}$ (%) |
|---|---|---|---|---|---|---|---|---|---|
| Variasi 1 | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] |
| Variasi 2 | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] |
| Variasi 3 | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] | [Isi] |
| [Tambahkan baris bila perlu] | | | | | | | | | |

> 🖼️ *[Sisipkan gambar: Grafik simulasi step response]*

**Gambar 2.2** Grafik simulasi *step response* untuk variasi $K_p$, $K_i$, $K_d$.

[Tuliskan analisis simulasi: pengaruh fisik setiap perubahan *gain* terhadap $T_d$, $T_r$, $T_p$, $M_p$, $T_s$, serta *trade-off* desain yang muncul.]

---

## BAB 3. IMPLEMENTASI DAN PENGUJIAN HARDWARE

### 3.1 Realisasi Sistem

:::info
💡 **Petunjuk Pengisian:** Sajikan skema rangkaian/*wiring* dan foto alat yang telah dirakit. Untuk PID digital, sertakan diagram alir program. Untuk PID analog, sertakan skema rangkaian Op-Amp beserta nilai komponennya.
:::

> 🖼️ *[Sisipkan gambar: Skema rangkaian]*

**Gambar 3.1** Skema rangkaian/*wiring* sistem.

> 🖼️ *[Sisipkan gambar: Foto realisasi alat]*

**Gambar 3.2** Foto realisasi alat.

> 🖼️ *[Sisipkan gambar: Diagram alir program atau rangkaian PID analog]*

**Gambar 3.3** [Diagram alir program PID digital / Skema rangkaian PID analog Op-Amp].

### 3.2 Karakteristik Open-Loop (Linearitas Plant)

:::info
💡 **Petunjuk Pengisian:** Sajikan tabel dan grafik hubungan antara nilai masukan PWM (tanpa kendali PID) terhadap keluaran nyata (RPM/sudut) untuk membuktikan batas linearitas sistem. Untuk objek kendali posisi, keluaran dapat dinyatakan sebagai kecepatan sudut poros (posisi merupakan integral dari kecepatan). Sertakan juga grafik *step response open-loop* sebagai pembanding respons sebelum dikontrol.
:::

| *Duty Cycle* / PWM | Sinyal Tegangan (V) | *Output* Terukur (RPM / °) | Catatan Pengamatan |
|---|---|---|---|
| 10 % | [Isi] | [Isi] | [Isi, mis. *deadzone* / linear / saturasi] |
| 25 % | [Isi] | [Isi] | [Isi] |
| 50 % | [Isi] | [Isi] | [Isi] |
| 75 % | [Isi] | [Isi] | [Isi] |
| 100 % | [Isi] | [Isi] | [Isi] |

> 🖼️ *[Sisipkan gambar: Grafik PWM vs output]*

**Gambar 3.4** Grafik hubungan *duty cycle* PWM terhadap keluaran terukur.

> 🖼️ *[Sisipkan gambar: Grafik step response open-loop]*

**Gambar 3.5** Grafik *step response open-loop* (tanpa PID).

### 3.3 Analisis Perbandingan Step Response (3 Variasi Tuning)

:::info
💡 **Petunjuk Pengisian:** Jelaskan metode *tuning* yang digunakan, lalu ambil data grafik *step response* untuk minimal 3 variasi *gain* PID (misal: Hanya P, PID Osilasi, dan PID Optimal). Ukur seluruh parameter transien dari grafik. Pastikan setiap grafik memiliki judul, label sumbu, satuan, dan skala yang jelas.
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

> 🖼️ *[Sisipkan gambar: Grafik step response variasi tuning]*

**Gambar 3.6** Grafik *step response* hasil *tuning* pada *hardware* untuk setiap variasi.

### 3.4 Uji Konsistensi (Repeatability Test — N ≥ 5)

:::info
💡 **Petunjuk Pengisian:** Lakukan pengujian *step response* menggunakan parameter PID Optimal sebanyak minimal 5 kali repetisi ($N \geq 5$). Tambahkan baris bila $N > 5$. Hitung rata-rata ($\mu$) dan standar deviasi ($\sigma$), lalu tuliskan rumus yang digunakan.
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
💡 **Petunjuk Pengisian:** Berikan gangguan mekanik/beban mendadak saat sistem dalam kondisi *steady-state*. Catat grafik penurunan performa dan hitung waktu pemulihannya (*Recovery Time*), yaitu waktu sejak gangguan diberikan hingga sistem kembali mencapai *setpoint* (di dalam pita toleransi yang dipilih pada Subbab 1.3).
:::

- **Jenis Gangguan Mekanik:** [**Contoh:** menahan poros motor secara manual selama 2 detik / memberi beban tambahan]
- **Waktu Pemulihan (*Recovery Time*):** [Isi] detik
- **Penyimpangan Maksimum Sinyal:** [Isi] % dari *setpoint*

> 🖼️ *[Sisipkan gambar: Grafik uji gangguan]*

**Gambar 3.7** Grafik respons sistem terhadap gangguan mekanik.

---

## BAB 4. EVALUASI DAN ANALISIS KINERJA

### 4.1 Validasi Spesifikasi (Target vs Hasil Nyata)

:::info
💡 **Petunjuk Pengisian:** Bandingkan spesifikasi target awal dari Subbab 1.3 dengan hasil rata-rata pengujian *hardware* dari Subbab 3.4.
:::

| Parameter Kinerja | Target Awal (Subbab 1.3) | Hasil Rata-rata ($\mu$) | Status Ketercapaian |
|---|---|---|---|
| *Settling Time* ($T_s$) | ≤ [Target] s | [Hasil] s | [Tercapai / Tidak] |
| *Maximum Overshoot* ($M_p$) | ≤ [Target] % | [Hasil] % | [Tercapai / Tidak] |
| *Steady-State Error* ($e_{ss}$) | ≤ [Target] % | [Hasil] % | [Tercapai / Tidak] |

### 4.2 Analisis Kritis Mendalam

:::info
💡 **Petunjuk Pengisian:** Berikan analisis mendalam mengenai korelasi $K_p$, $K_i$, $K_d$, kompromi desain (*trade-off*), dan faktor non-idealitas *hardware*.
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
💡 **Petunjuk Pengisian:** Cantumkan seluruh sumber yang dirujuk dalam laporan (buku, artikel jurnal, *datasheet*). Gunakan satu gaya sitasi secara konsisten (**contoh:** IEEE).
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
