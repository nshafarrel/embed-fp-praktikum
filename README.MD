# SELF-BALANCING ROBOT

## 1. Judul dan Identitas Kelompok

**Judul Proyek:** Self-Balancing Robot  
**Nomor Kelompok:** 6

### Anggota Kelompok

| No. | Nama Lengkap | NRP |
|:---:|---|:---:|
| 1. | Hans Jovan | 5024241005 |
| 2. | Alya Hasna Fadilah | 5024241044 |
| 3. | Nayaka Shafarrel Razaan Nalaprassya | 5024241057 |

---

## 2. Latar Belakang dan Tujuan

### 2.1 Latar Belakang

Self-Balancing Robot merupakan robot beroda dua yang dirancang untuk menjaga keseimbangan tubuhnya agar tetap tegak tanpa terjatuh. Sistem ini memiliki prinsip kerja seperti *inverted pendulum* atau pendulum terbalik, yaitu sistem yang secara alami tidak stabil ketika berada pada posisi tegak.

Oleh karena itu, robot membutuhkan sistem kontrol yang mampu mendeteksi perubahan kemiringan dan mengatur kecepatan serta arah putaran motor secara otomatis untuk mempertahankan keseimbangannya. Pada proyek ini, sensor MPU6050 digunakan untuk membaca percepatan dan kecepatan sudut robot, sedangkan ESP32-S3 bertugas memproses data sensor dan menghasilkan sinyal kendali untuk motor DC melalui driver L9110.

Permasalahan utama dalam pengembangan robot ini adalah menjaga posisi tubuh agar tetap stabil ketika mengalami gangguan, seperti perubahan kemiringan atau pergerakan robot. Sistem harus mampu memberikan respons yang cepat dan akurat agar robot tidak kehilangan keseimbangan. Selain itu, robot diharapkan dapat bergerak maju dengan kecepatan tertentu tanpa mengorbankan kestabilannya.

### 2.2 Tujuan

Proyek Self-Balancing Robot bertujuan untuk:

1. Merancang dan membangun robot beroda dua yang mampu mempertahankan keseimbangan secara otomatis.
2. Mengimplementasikan sistem kontrol untuk menjaga posisi robot tetap tegak berdasarkan data sensor kemiringan.
3. Mengatur kecepatan dan arah putaran motor agar robot dapat bergerak maju tanpa terjatuh.
4. Menguji kemampuan robot dalam mempertahankan keseimbangan selama bergerak.
5. Mengevaluasi performa robot berdasarkan jarak tempuh dan kecepatan maksimum saat berjalan maju tanpa kehilangan keseimbangan.

### 2.3 Target Performa

Target performa proyek ini adalah menghasilkan robot yang mampu:

- Mempertahankan posisi tubuh tetap tegak secara mandiri.
- Bergerak maju dengan stabil tanpa terjatuh.
- Menempuh jarak tertentu secara konsisten.
- Mencapai kecepatan berjalan maju yang optimal dengan tetap mempertahankan keseimbangan.

Parameter pengujian performa meliputi:

| No. | Parameter | Satuan |
|:---:|---|:---:|
| 1. | Jarak tempuh maksimum tanpa terjatuh | Meter (m) |
| 2. | Kecepatan maksimum saat bergerak maju | m/s |
| 3. | Kemampuan mempertahankan keseimbangan | Detik (s) |

---

## 3. Spesifikasi Hardware dan Bill of Materials (BOM)

### 3.1 Spesifikasi Hardware

Self-Balancing Robot menggunakan ESP32-S3 sebagai mikrokontroler utama yang bertugas memproses data sensor dan mengendalikan pergerakan motor. MPU6050 digunakan sebagai sensor IMU untuk mendeteksi perubahan orientasi dan kemiringan robot melalui pengukuran percepatan serta kecepatan sudut.

Sistem penggerak menggunakan dua buah motor DC kuning yang dikendalikan oleh driver motor L9110. Sementara itu, sumber daya berasal dari dua baterai Lithium-Ion (Li-Ion) 3,7 V yang dirangkai secara seri menggunakan battery holder 2S. Tegangan baterai kemudian diturunkan menggunakan modul LM2596 untuk menyediakan tegangan suplai yang sesuai dengan kebutuhan rangkaian elektronik.

Rangka robot menggunakan komponen hasil pencetakan 3D (*3D printing*) yang dirakit menggunakan baut M3.

### 3.2 Daftar Spesifikasi Komponen

| No. | Komponen | Spesifikasi | Fungsi |
|:---:|---|---|---|
| 1. | ESP32-S3 | Dual-core Xtensa LX7, hingga 240 MHz | Mikrokontroler utama untuk pemrosesan data dan pengendalian robot. |
| 2. | MPU6050 | 3-axis Accelerometer dan 3-axis Gyroscope | Mendeteksi percepatan dan kecepatan sudut untuk memperkirakan kemiringan robot. |
| 3. | L9110 | Dual-channel DC Motor Driver | Mengatur arah dan kecepatan putaran kedua motor DC. |
| 4. | Motor DC Kuning | 2 buah motor DC gearbox | Menghasilkan gerakan roda untuk menjaga keseimbangan dan menggerakkan robot. |
| 5. | Battery Holder 2S | Konfigurasi dua baterai seri | Menghubungkan dua baterai Li-Ion secara seri. |
| 6. | Baterai Li-Ion | 3,7 V per baterai | Sumber energi utama robot. |
| 7. | LM2596 | Adjustable DC-DC Step-Down Converter | Menurunkan tegangan baterai menjadi tegangan suplai elektronik. |
| 8. | Kabel | Kabel penghubung dan jumper | Menghubungkan komponen elektronik dan distribusi daya. |
| 9. | 3D Printed Parts | Material hasil 3D printing | Membentuk rangka, dudukan, dan struktur mekanik robot. |
| 10. | Baut M3 | Diameter ulir 3 mm | Mengencangkan dan menyatukan bagian mekanik robot. |

### 3.3 Bill of Materials (BOM)

Berikut merupakan daftar kebutuhan komponen aktual yang digunakan dalam pembuatan Self-Balancing Robot.

| No. | Nama Komponen | Jumlah | Harga Satuan (Rp) | Subtotal (Rp) |
|:---:|---|:---:|---:|---:|
| 1. | ESP32-S3 | 1 unit | 125.000 | 125.000 |
| 2. | MPU6050 | 1 unit | 30.000 | 30.000 |
| 3. | L9110 | 1 unit | 15.000 | 15.000 |
| 4. | Motor DC Kuning | 2 unit | 13.000 | 26.000 |
| 5. | Battery Holder 2S | 1 unit | 8.000 | 8.000 |
| 6. | Baterai Li-Ion 3,7 V | 2 unit | 13.000 | 26.000 |
| 7. | LM2596 | 1 unit | 15.000 | 15.000 |
| 8. | Kabel | Secukupnya | - | - |
| 9. | Komponen 3D Print | 1 set | - | - |
| 10. | Baut M3 | Secukupnya | - | - |
| | **TOTAL BIAYA** | | | **± Rp 245.000 ** |

*Catatan: Harga komponen dan total biaya diisi berdasarkan pengeluaran riil selama proses pengadaan dan pembuatan robot.*

---

## 4. Arsitektur Sistem dan Wiring Diagram

### 4.1 Blok Diagram Sistem

Blok diagram berikut menunjukkan hubungan antara sistem pemrosesan, sensor, penggerak motor, dan catu daya pada Self-Balancing Robot.

![Block Diagram Self-Balancing Robot](assets/Block-Diagram/Block-Diagram.png)

Secara umum, sistem terdiri dari beberapa bagian utama:

1. **Sensor IMU (MPU6050)**

   MPU6050 berfungsi membaca percepatan dan kecepatan sudut pada robot. Data tersebut digunakan untuk mengetahui perubahan sudut kemiringan robot terhadap posisi tegak.

2. **Mikrokontroler (ESP32-S3)**

   ESP32-S3 menerima data dari MPU6050 melalui komunikasi I2C. Data sensor kemudian diproses menggunakan algoritma kontrol untuk menentukan arah dan kecepatan putaran motor.

3. **Motor Driver (L9110)**

   Driver L9110 menerima sinyal kendali dari ESP32-S3 dan mengatur arah serta kecepatan putaran kedua motor DC berdasarkan sinyal PWM yang diberikan.

4. **Motor DC**

   Dua motor DC berfungsi menghasilkan gerakan pada roda kiri dan kanan. Perubahan arah dan kecepatan putaran motor digunakan untuk mengoreksi kemiringan robot sekaligus menghasilkan pergerakan maju atau mundur.

5. **Power Management**

   Sistem menggunakan dua baterai Li-Ion 3,7 V yang disusun secara seri sebagai sumber daya utama. Tegangan keluaran baterai kemudian dikelola menggunakan modul LM2596 untuk menyediakan suplai yang sesuai dengan kebutuhan sistem elektronik.

### 4.2 Skematik Rangkaian / Wiring Diagram

Skematik rangkaian menunjukkan hubungan kelistrikan antara ESP32-S3, MPU6050, driver motor L9110, motor DC, serta sistem catu daya.

![Schematics Self-Balancing Robot](assets/Schematics/Schematics.png)

### 4.3 Tabel Pinout

Berikut merupakan tabel koneksi antarkomponen yang digunakan dalam sistem.

| No. | Komponen | Pin Komponen | Pin ESP32-S3 / Koneksi |
|:---:|---|---|---|
| 1. | MPU6050 | SDA | GPIO 17 |
| 2. | MPU6050 | SCL | GPIO 18 |
| 3. | MPU6050 | VCC | 3.3 V |
| 4. | MPU6050 | GND | GND |
| 5. | L9110 | A-IA | GPIO 4 |
| 6. | L9110 | A-IB | GPIO 5 |
| 7. | L9110 | B-IA | GPIO 6 |
| 8. | L9110 | B-IB | GPIO 7 |
| 9. | L9110 | VCC | 5 V|
| 10. | L9110 | GND | GND bersama |
| 11. | Motor DC Kiri | Terminal motor | L9110 Motor A |
| 12. | Motor DC Kanan | Terminal motor | L9110 Motor B |


### 4.4 Power Management

Sistem catu daya menggunakan konfigurasi baterai 2S dengan dua baterai Li-Ion bertegangan nominal 3,7 V yang dihubungkan secara seri.

| Parameter | Spesifikasi |
|---|---|
| Jenis baterai | Lithium-Ion (Li-Ion) |
| Jumlah baterai | 2 buah |
| Tegangan nominal per baterai | 3,7 V |
| Tegangan nominal total | 7,4 V |
| Tegangan maksimum saat penuh | 8,4 V |
| Modul regulator | LM2596 |
| Tegangan keluaran regulator | 5 V |

Pembagian suplai daya dirancang sebagai berikut:

- **Daya Logika:** Tegangan 5 V dari LM2596 digunakan untuk menyuplai ESP32-S3 melalui pin 5V/VIN sesuai spesifikasi board. Sensor MPU6050 memperoleh suplai 3,3 V dari ESP32-S3.
- **Daya Motor:** Motor DC memperoleh suplai dari jalur baterai melalui driver L9110, dengan tetap memperhatikan batas tegangan dan arus maksimum driver.
- **Ground:** Seluruh rangkaian harus memiliki referensi GND yang terhubung bersama agar sinyal kendali dari ESP32-S3 dapat diterima dengan baik oleh driver motor.

Pemisahan jalur suplai logika dan motor bertujuan mengurangi gangguan tegangan akibat perubahan arus motor yang dapat memengaruhi kestabilan mikrokontroler dan pembacaan sensor.

---
