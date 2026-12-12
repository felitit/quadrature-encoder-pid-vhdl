# Teknik Şartname (SPEC)

Sürüm 1.0. Bu belge projenin teknik şartnamesidir: modüller arası arayüzler, sayı biçimi,
zamanlama ve kabul kriterleri burada tanımlanır.

Kilitli kararlar (değişmez): 50 MHz tek saat; quadrature A/B x4, 1024 PPR → 4096 count/tur; Q16.16 =
`signed(31 downto 0)`; VHDL-2008 + `numeric_std`; senkron aktif-yüksek `rst`; asenkron girişe 2-FF;
tek generic `pid` entity'si × 3 örnek; `mode` = "00" kapalı, "01" konum, "10" hız, "11" ivme;
testbench'te VHDL `real` DC motor modeli; araç NVC 1.23.

Gösterim: `raw` = Q16.16 sayının tamsayı karşılığı (değer = raw / 65536). `u` = birimsiz motor komutu
(±1.0 = ±12 V). `Ts` = 100 µs. "tur" = rev.

---

## 1. Zamanlama

### 1.1 Saat ve stroblar
| Sembol | Değer | Kaynak |
|---|---|---|
| `clk` | 50 MHz (20 ns) | tek saat, tüm RTL |
| `ce_ctrl` | 10 kHz, **1 clk genişliğinde** strob | `top` içindeki bölücü sayaç |
| `Ts` | 100 µs = `C_CTRL_DIV` = 5000 clk | — |
| Kestirim örnekleme | `ce_ctrl` ile aynı (10 kHz) | — |
| PID örnekleme | `ce_ctrl` ile aynı (10 kHz), `meas_valid` ile tetiklenir | — |
| Plant integrasyon adımı | `G_DT` = 1 µs (yalnız TB) | `dc_motor` |

**`ce_ctrl` üreteci (top içinde, ayrı entity değil):** `ctr` 0…`G_CTRL_DIV`−1 sayar; `ctr = G_CTRL_DIV−1`
olduğu clk'da `ce_ctrl='1'` ve `ctr←0`. `rst='1'` → `ctr←0`, `ce_ctrl='0'`. Reset bırakıldıktan sonra
ilk `ce_ctrl`, `G_CTRL_DIV`'inci yükselen kenarda gelir (100 µs).

### 1.2 Bir kontrol periyodundaki sıra (el sıkışma = valid strobu)
Tüm bloklar **valid-strob el sıkışması** kullanır. Sabit gecikmeye güvenilmez; yalnız üst sınır garanti edilir.

| Adım | Olay | Gecikme (clk, `ce_ctrl` kenarından) |
|---|---|---|
| 0 | `ce_ctrl='1'`: estimator `pos_cnt`'yi örnekler; top `mode_s`'i `mode_act`'e kilitler | 0 |
| 1 | estimator `valid` (= top `meas_valid`) 1 clk darbe; `pos/vel/acc` güncel | 1 … `C_EST_LAT_MAX`=8 |
| 2 | 3 PID'in `en` girişi = `meas_valid` (üçü aynı clk'da); `ref/meas/gains` o clk'da kilitlenir | aynı clk |
| 3 | PID `valid` 1 clk darbe; `u` güncel | +1 … `C_PID_LAT_MAX`=8 |
| 4 | top `u_cmd` kaydı güncellenir, `u_valid` 1 clk darbe | +1 |
| | **Toplam** | ≤ 17 clk = 340 ns ≪ Ts |

Plant `u_cmd`'yi sıfırıncı derece tutucu (ZOH) gibi görür; 340 ns gecikme kontrol açısından ihmal edilir.

### 1.3 Çok çevrimli blok kuralı
- Bir blok pipeline veya FSM olabilir; şartlar: (a) tetik (`ce`/`en`) gelen clk'da tüm girişleri kendi
  içine kilitler, (b) her tetik için **tam bir** `valid` darbesi üretir, gecikme ≤ ilgili `*_LAT_MAX`,
  (c) çıkışlar iki `valid` arasında sabit kalır, (d) `rst` tüm durumu ve `valid`'i sıfırlar.
- Tetikler arası mesafe ≥ `LAT_MAX`+1 clk garanti edilir (sistemde 5000 clk). Birim TB'ler daha sık
  tetik verebilir (ör. 20 clk) ama `LAT_MAX`+1'in altına inmez. Bu kural ihlal edilirse davranış tanımsızdır.
- Encoder tetiksizdir: her clk çalışır, `pos_cnt` her clk güncellenebilir.

### 1.4 Senkron olmayan / yarı-statik girişler
- `enc_a`, `enc_b`: asenkron → encoder içinde 2-FF + glitch filtresi (§7.1).
- `mode`: top içinde 2-FF (`mode_s`), sonra `ce_ctrl`'de `mode_act`'e kilitlenir.
- `pos_ref`, `vel_ref`, `acc_ref`, `gains_*`: yarı-statik kabul edilir, senkronizer **yok**. TB bunları
  `clk` ile senkron sürer (yükselen kenardan sonra, ör. düşen kenarda). PID onları `en` clk'ında kilitler.

---

## 2. Birimler ve sayı formatları

### 2.1 Birim seçimi ve gerekçe
Fiziksel birimler: konum **tur (rev)**, hız **tur/s**, ivme **tur/s²**, hepsi Q16.16. Q16.16 aralığı
±32767.99998, LSB = 2⁻¹⁶ = 1.526e-5.
- count/s seçilseydi 4096 count/turda 8 tur/s'de taşardı. tur/s ile sınır 32767 tur/s; plant'ın yüksüz
  azami hızı **54.13 tur/s** (§8) → ~600× pay.
- İvme: plant'ta mutlak üst sınır ≈ 1065 tur/s² (tam hızda ters gerilim, §8.3) → 30× pay.
- Konum: 32767 tur sınırı; senaryolar ≤ 25 tur (§10) → 1300× pay.

### 2.2 count → tur dönüşümü
`pos_q16 = cnt_to_q16(pos_cnt) = sat_q16(pos_cnt × 2^C_CNT_SHIFT)`, `C_CNT_SHIFT` = 4 (65536/4096 = 16).
- **Tam (yuvarlamasız):** 1 count = 1/4096 tur = 16 raw.
- Doygunluk: |pos_cnt| ≥ 2²⁷ = 134 217 728 count (≥ 32768 tur) → `C_Q16_MAX` / `C_Q16_MIN`. 54 tur/s'de
  bu sınıra ulaşmak 600 s'den uzun sürer.
- Konum referansı `pos_ref`: Q16.16, birim tur (1 count = 16 raw; ref count'tan daha ince olabilir).

### 2.3 Sinyal tablosu
| Sinyal | Tip | Birim | LSB | Max \|değer\| (tipik / tasarım) | Taşma davranışı |
|---|---|---|---|---|---|
| `enc_a`, `enc_b` | std_logic | — | — | — | asenkron, 2-FF |
| `pos_cnt` | `pos_cnt_t` = signed(31:0) | count | 1 count | 2³¹−1 | **mod 2³² sarar** (iki tümleyen sayaç) |
| `pos_meas` (estimator `pos`) | `q16_t` | tur | 2⁻¹⁶ tur (1 count = 16 LSB) | 25 / 32767 | `sat_q16` doygun |
| `vel_meas` (`vel`) | `q16_t` | tur/s | 2⁻¹⁶ tur/s (bilgi çözünürlüğü 0.1526 tur/s, §3) | 54.13 / 32767 | doygun |
| `acc_meas` (`acc`) | `q16_t` | tur/s² | 2⁻¹⁶ tur/s² | 1065 / 32767 | doygun |
| `pos_ref` | `q16_t` | tur | 2⁻¹⁶ tur | 32767 | TB sorumluluğu |
| `vel_ref` | `q16_t` | tur/s | 2⁻¹⁶ | 54 anlamlı | TB sorumluluğu |
| `acc_ref` | `q16_t` | tur/s² | 2⁻¹⁶ | ~500 anlamlı | TB sorumluluğu |
| PID `e` (iç) | `q16_t` | ref birimi | 2⁻¹⁶ | 65534 olası | `q16_sub` doygun |
| `gains.kp` | `q16_t` | u / birim hata | 2⁻¹⁶ | ≥ 0 | — (negatif kazanç desteklenmez) |
| `gains.ki_ts` | `q16_t` | Ki·Ts·2^G_KI_SHIFT | 2⁻¹⁶ | ≥ 0 | — |
| `gains.kd_fs` | `q16_t` | Kd/Ts | 2⁻¹⁶ | ≥ 0 | — |
| PID `u`, `u_pos/u_vel/u_acc`, `u_cmd` | `q16_t` | u (±1.0 = ±12 V) | 2⁻¹⁶ (0.18 mV) | 1.0 | `clamp_q16(·, G_OUT_MAX)` |
| `mode`, `mode_act` | `mode_t` | — | — | — | — |
| `dc_motor` `theta/omega/i_arm/v_arm` | real | rad, rad/s, A, V | — | 160 rad, 340 rad/s, 24 A, 12 V | yok (TB) |

### 2.4 Komut → motor gerilimi
`v_arm = G_V_SUPPLY × clamp(u_raw / 65536.0, −1.0, +1.0)`, `G_V_SUPPLY` = 12.0 V.
u = +1.0 (raw 65536) → +12 V; u = −1.0 → −12 V. PID çıkışı zaten ±`C_U_MAX` (= ±1.0) ile sınırlı;
plant ayrıca kırpar (savunma amaçlı).

---

## 3. Hız / ivme kestirimi

### 3.1 Yöntem ve gerekçe
**Kayan pencere farkı + çarpansız birinci derece IIR**, her `ce_ctrl`'de bir örnek.
- Periyot ölçümü (kenarlar arası süre) düşük hızda daha hassastır ama değişken örnekleme, bölme ve sıfır
  hız zaman aşımı gerektirir. Pencere farkı sabit 10 kHz'de bölmesiz çalışır, kontrol örnekleri ile hizalıdır.
- 10 kHz'de tek örnek farkı 1 count = 2.44 tur/s çözünürlük verir (10 tur/s ≈ 4 count/örnek, çok kaba).
  16 örneklik pencere bunu **0.1526 tur/s**'ye indirir.
- Pencere uzunluğu `C_VEL_WIN`=16 ve 4096 count/tur seçimi ölçeği **tam tamsayı** yapar:
  `v_raw = Δ × Fs × 65536 / (16 × 4096) = Δ × 10000`.
- İvme, filtreli hızın 16 örneklik pencere farkıdır: `a_raw = Δv × Fs / 16 = Δv × 625` (tam).

### 3.2 Tam algoritma (k = `ce` sırası)
Durum: `hist_p` (son `G_VEL_WIN` konum), `hist_v` (son `G_ACC_WIN` filtreli hız), `acc_v`, `acc_a`, `first`.

```
p      = pos_cnt                                     -- ce clk'ında kilitlenir
if first: hist_p(tümü) := p ; first := 0             -- ön doldurma: k<0 için p[k] = p[0]
p_old  = p[k − G_VEL_WIN]                            -- hist_p'nin en eskisi
delta  = p − p_old                    signed(31:0), mod 2^32 (sarma doğru fark verir)
v_raw  = sat_q16(delta × G_VEL_SCALE)                64-bit çarpım → 32-bit doygun
acc_v  = acc_v + v_raw − (acc_v >>> G_VEL_SHIFT)     signed(32+G_VEL_SHIFT downto 0)
v_f    = acc_v_yeni >>> G_VEL_SHIFT                  32 bite sığar (konveks ortalama)
v_old  = v_f[k − G_ACC_WIN]                          -- hist_v'nin en eskisi; k<0 için 0
dv     = v_f − v_old                                 33 bit
a_raw  = sat_q16(dv × G_ACC_SCALE)                   65-bit çarpım → 32-bit doygun
acc_a  = acc_a + a_raw − (acc_a >>> G_ACC_SHIFT)     signed(32+G_ACC_SHIFT downto 0)
a_f    = acc_a_yeni >>> G_ACC_SHIFT
hist_p ← p ; hist_v ← v_f                            -- kaydır
çıkış: pos = cnt_to_q16(p), vel = v_f, acc = a_f, valid = 1 clk darbe
```
- `>>>` = `shift_right` (signed, aritmetik; taban/floor). Kaymadan sonra bias ≤ 1 LSB (1.5e-5), ihmal edilir.
- `G_*_SHIFT = 0` → filtre yok (`acc = x`).
- `rst`: `first←1`, `hist_p/hist_v/acc_v/acc_a ← 0`, çıkışlar 0, `valid←0`.
- İlk örnek çıktısı: `pos = cnt_to_q16(p[0])`, `vel = 0`, `acc = 0`.
- IIR denklemi `y[k] = (1−α)·y[k−1] + α·x[k]`, α = 2^−S ile eşdeğerdir; `acc` formu kayıpsızdır (kesir
  bitleri `acc` içinde saklanır).

### 3.3 Sabitler ve ara genişlikler
| Büyüklük | Değer | Genişlik |
|---|---|---|
| `C_VEL_WIN` | 16 örnek (1.6 ms) | `hist_p`: 16 × 32 bit |
| `C_VEL_SCALE` | 10000 = Fs·65536/(16·4096) | çarpım 32×32 → 64 |
| `C_VEL_SHIFT` | 2 (α = 1/4) | `acc_v`: 35 bit (33+S) |
| `C_ACC_WIN` | 16 örnek (1.6 ms) | `hist_v`: 16 × 32 bit |
| `C_ACC_SCALE` | 625 = Fs/16 | çarpım 33×32 → 65 |
| `C_ACC_SHIFT` | 3 (α = 1/8) | `acc_a`: 36 bit (33+S) |

Genel kural (generic değişirse): `G_VEL_SCALE = Fs·65536/(G_VEL_WIN·4096)` ve `G_ACC_SCALE = Fs/G_ACC_WIN`
tam sayı olmalıdır (`tb_pme_pkg` bunu varsayılanlar için doğrular).

### 3.4 Gecikme (grup gecikmesi)
| Aşama | Gecikme |
|---|---|
| Hız penceresi (16 örnek) | 8 örnek = 0.8 ms |
| Hız IIR (α=1/4) | (1−α)/α = 3 örnek = 0.3 ms |
| **Hız toplam** | **≈ 1.1 ms** |
| İvme penceresi (16 örnek) | 0.8 ms |
| İvme IIR (α=1/8) | 7 örnek = 0.7 ms |
| **İvme toplam** (hız gecikmesi dahil) | **≈ 2.6 ms** |
| Donanım gecikmesi (`ce`→`valid`) | ≤ 8 clk = 160 ns |

### 3.5 Kuantalama ve gürültü (sayısal)
| Durum | Ham çözünürlük | Ölçülen (referans modeli*) |
|---|---|---|
| Hız, herhangi hız | 1 count/pencere = 0.1526 tur/s | — |
| Hız, 0.2 tur/s (Δ 0/1 arasında gezinir) | %76 göreli | `vel` tepe-tepe 0.10 tur/s |
| Hız, 1 tur/s (Δ ≈ 6.55) | %15 göreli | tepe-tepe 0.09 tur/s |
| Hız, 20 tur/s (kapalı çevrim) | %0.76 | tepe-tepe 0.047 tur/s |
| Hız, 54 tur/s (Δ ≈ 355) | %0.28 | — |
| En küçük sıfır-olmayan ham hız | 0.1526 tur/s | — |
| İvme, ham | 1 hız-adımı / 1.6 ms = 95.4 tur/s² | — |
| İvme, sabit hızda (1 tur/s ve 0.2 tur/s) | — | std 7.4–7.9 tur/s² |
| İvme, ivme kontrolünde (150 tur/s² ref) | — | std 11 tur/s² (= %7) |

\* Referans modeli: plant (§8) + bu bölümün tamsayı algoritması + §4 PID'i `real` ile modelleyen bir
kapalı çevrim modeli (NVC'de koşuldu; depoda yer almaz). İvme gürültüsü (σ ≈ 11 tur/s²)
ivme PID'inin integratör ağırlıklı kazancıyla (Kp = 0.0002 → 0.002 u gürültü) kullanılabilir düzeydedir (§4.6).

---

## 4. Generic PID

### 4.1 Form
Ayrık paralel form, türev **ölçüm** üzerinden, ileri-Euler integratör, koşullu integrasyon + integratör
sınırı (clamping anti-windup), çıkış doygunluğu, `en` strobu ile tetik, `clr` ile senkron temizleme.

Sürekli kazançlar: Kp [u/birim], Ki [u/(birim·s)], Kd [u·s/birim]. Port değerleri (Ts ve kaydırma **dahil**):
- `kp    = round(Kp · 2^16)`
- `ki_ts = round(Ki · Ts · 2^(16 + G_KI_SHIFT))`  → Ki·Ts kazanca **dahildir**
- `kd_fs = round(Kd / Ts · 2^16)`                  → 1/Ts kazanca **dahildir**

### 4.2 Fark denklemi (k = `en` sırası, `clr`/`rst` sonrası ilk örnek k = 0)
```
e[k]     = sat(r[k] − y[k])
P[k]     = Kp · e[k]
Draw[k]  = −(Kd/Ts) · (y[k] − y[k−1]) ,   Draw[0] = 0          (türev tekmesi yok)
D[k]     = D[k−1] + 2^−F · (Draw[k] − D[k−1]) , D[−1] = 0,  F = G_DFILT_SHIFT (F=0 → D = Draw)
upre[k]  = P[k] + I[k−1] + D[k] ,          I[−1] = 0
u[k]     = clamp(upre[k], ±OUT_MAX)
hi = upre > OUT_MAX ; lo = upre < −OUT_MAX
w[k]     = 0 eğer (hi ve Ki·e>0) veya (lo ve Ki·e<0), aksi halde 1
I[k]     = clamp(I[k−1] + w[k] · Ki·Ts · e[k], ±I_MAX)
```

### 4.3 Bit düzeyinde uygulama (bağlayıcı)
Girişler `en` clk'ında kilitlenir: `r=ref`, `y=meas`, `g=gains`.

| # | İşlem | Format / genişlik |
|---|---|---|
| 1 | `e = q16_sub(r, y)` | Q16.16, 32 b, doygun (r−y 33 bitte hesaplanır → taşma yok) |
| 2 | `dy = first ? 0 : q16_sub(y, y_prev)` | Q16.16, 32 b |
| 3 | `p = g.kp * e` | Q32.32, 64 b (tam) |
| 4 | `d_raw = −resize(g.kd_fs * dy, 66)` | Q34.32, 66 b (`C_PID_D_W`) |
| 5 | `d_f = (F=0) ? d_raw : d_f + shift_right(d_raw − d_f, F)` | Q34.32, 66 b; fark 67 b'de |
| 6 | `inc = shift_left(resize(g.ki_ts * e, 80), 16 − G_KI_SHIFT)` | Q32.48, 80 b (`C_PID_I_W`), **tam** |
| 7 | `u_pre = (p << 16) + i_acc + (d_f << 16)` | Q34.48, 82 b (`C_PID_SUM_W`) |
| 8 | `u_r = round_shift(u_pre, 32)` | Q16.16 değer, 51 b |
| 9 | `hi = u_r > G_OUT_MAX ; lo = u_r < −G_OUT_MAX` | — |
| 10 | `u = clamp_q16(u_r, G_OUT_MAX)` ; `sat = hi or lo` | Q16.16, 32 b |
| 11 | `w=0` eğer `(hi and inc>0) or (lo and inc<0)`; değilse `i_acc = clamp(i_acc + inc, ±G_I_MAX·2^32)` | toplama 81 b, sonuç 80 b |
| 12 | `y_prev ← y ; first ← 0 ; valid ← 1 (1 clk)` | — |

Taşma kanıtı: |p| ≤ 2⁶², |d_f| ≤ 2⁶² (konveks), |inc| ≤ 2⁶²·2¹⁶ = 2⁷⁸ (Q32.48 için 80 b `C_PID_I_W`), |i_acc| ≤ (2³¹−1)·2³² < 2⁶³ →
`i_acc+inc` < 2⁶³ + 2⁷⁸ < 2⁷⁹ < 2⁸⁰ (81 b toplama sarmaz; kırpılmış `i_acc` 80 b ortak Q32.48 biçiminde saklanır); |u_pre| ≤ 2⁷⁸ + 2⁶³ + 2⁷⁸ < 2⁸⁰ (82 b yeter). Hiçbir ara değer sarmaz.

Yuvarlama yalnız 8. adımda (`round_shift`, yarımda +∞'a, §6.4), doygunluk 1, 2, 10 ve 11. adımlarda.
Integratör ve D durumu ara yuvarlama yapmaz → küçük hatalar da birikir (ölü bölge yok).

### 4.4 `clr`, `rst`, ilk örnek
- `clr='1'` (senkron, `en`'e göre öncelikli): `i_acc←0`, `d_f←0`, `first←1`, `u←0`, `sat←0`, `valid←0`;
  `clr='1'` iken `en` yok sayılır (hesap yok, `valid` yok). `rst` aynı etkiyi yapar.
- `clr`/`rst` sonrası ilk `en`: `dy=0` → D=0 (türev tekmesi yok), `upre = P + 0`.

### 4.5 Küçük Ki·Ts'nin sıfıra yuvarlanmaması
Q16.16'da Ki·Ts doğrudan temsil edilseydi (`G_KI_SHIFT`=0), 10 kHz'de en küçük Ki = 2⁻¹⁶/Ts = 0.153 1/s olurdu
ve ivme döngüsünün Ki=0.5'i 3.28 → 3 raw'a (%8.5 hata) yuvarlanırdı. Çözüm iki parçalı:
1. **`G_KI_SHIFT`**: `ki_ts` portu Ki·Ts·2^S taşır; PID çarpımı 2^S'ye böler ama sonucu Q32.48'de tutar
   (6. adım sola kaydırma `16−S` ≥ 0 → kayıpsız). En küçük Ki = 2^−(16+S)/Ts.
2. **Tam hassasiyetli integratör**: `ki_ts·e` çarpımı yuvarlanmadan biriktirilir. Örnek: `e` = 1 LSB,
   `ki_ts` = 1, S = 0 → her örnek 2⁻³² eklenir; 32768 örnekten sonra `u` = 1 LSB olur (`tb_pid` P4 bunu doğrular).

| Döngü | Ki (1/s) | Ki·Ts | S=0'da raw | `G_KI_SHIFT` | `ki_ts` raw | Kuantalama hatası |
|---|---|---|---|---|---|---|
| Konum | 0 (varsayılan); örn. 1.0 | 1e-4 | 6.55 | 4 | 0 (1.0 için 105) | — (%0.16) |
| Hız | 5.0 | 5e-4 | 32.77 | 4 | 524 | %0.055 |
| İvme | 0.5 | 5e-5 | 3.28 | 8 | 839 | %0.016 |

### 4.6 Varsayılan kazançlar ve gerekçe
Plant (§8) yaklaşık modeli: `v(s)/u(s) = K/(τm s + 1)`, K = 54.13 tur/s, τm = 0.1012 s
(elektriksel τe = 0.5 ms ihmal). `a(s)/u(s) = 534.8 s /(s + 9.88)`.

| Örnek | Kp (raw) | Ki 1/s (ki_ts raw, S) | Kd s (kd_fs raw) | `G_DFILT_SHIFT` | Gerekçe |
|---|---|---|---|---|---|
| Konum | 2.0 (131072) | 0 (0, S=4) | 0.09 (900.0 → 58982400) | 3 | PD: τm s² + (1+K·Kd)s + K·Kp = 0 → ωn = 32.7 rad/s, ζ = 0.89, lineer oturma ≈ 0.14 s. Plant'ta Coulomb sürtünme ve varsayılan yük yok → kalıcı hata zaten 0; model Ki=2'de %5 aşma ve 0.35 s'de 192 count hata kuyruğu gösterdi → Ki=0. |
| Hız | 0.187 (12255) | 5.0 (524, S=4) | 0 | 0 | PI: kesim ωc ≈ K·Kp/τm = 100 rad/s; 1.1 ms ölçüm gecikmesi → 6° faz kaybı. Kalıcı hata 0. |
| İvme | 0.0002 (13) | 0.5 (839, S=8) | 0 | 0 | I ağırlıklı: L(s) ≈ 534.8·Ki/(s+9.88) → ωc ≈ 267 rad/s; 2.6 ms gecikme → faz payı ≈ 50°. Ki=1.0'da modelde salınım başlar (std 21), Ki=1.5 kararsız → kazanç payı ≈ 2.5. |

D gürültüsü (konum): 1 count adımı → `Draw` = 900/4096 = 0.22 u; F=3 filtre ilk örnekte 0.027 u (0.33 V)
verir ve sönümlenir. Filtre gecikmesi 0.7 ms (32.7 rad/s'de 1.3°).

İvme döngüsünün yapısal sınırı: sabit ivme için `u` rampa yapmalı (artan karşı-EMK). I-kontrol bunu sabit
bir hatayla yapar: göreli kalıcı hata = 1/(K·Ki) = 1/(54.13·0.5) = **%3.7** (model: 150 ref → 144.7). Kabul
kriterleri bu yapısal hatayı içerir (§10.6).

**Ayar yeri:** kazançlar **top portudur** (`gains_pos/vel/acc : pid_gains_t`, varsayılan değerler
`C_GAINS_*`), TB çalışma anında değiştirebilir. `G_KI_SHIFT` ve `G_DFILT_SHIFT` PID generic'idir; top bunları
pkg sabitleri `C_*_KI_SHIFT`, `C_*_DFILT_SHIFT` ile bağlar (değişiklik = pkg değişikliği).

### 4.7 PID portları ve davranış özeti
`en`: 1 clk strob. `valid`: her kabul edilen `en` için tek darbe, gecikme ≤ `C_PID_LAT_MAX`. `u` ve `sat`
`valid` ile güncellenir, arada sabit. `G_OUT_MAX`, `G_I_MAX` raw Q16.16 (varsayılan 65536 = 1.0).

---

## 5. Mode davranışı

| `mode_act` | Sabit | `u_cmd` | Konum PID | Hız PID | İvme PID |
|---|---|---|---|---|---|
| "00" | `C_MODE_OFF` | 0 | clr | clr | clr |
| "01" | `C_MODE_POS` | `u_pos` | çalışır | clr | clr |
| "10" | `C_MODE_VEL` | `u_vel` | clr | çalışır | clr |
| "11" | `C_MODE_ACC` | `u_acc` | clr | clr | çalışır |
| diğer (X/U…) | — | 0 | clr | clr | clr |

- **Seçili olmayan PID'ler çalışmaz:** `clr='1'` sürekli tutulur → integratör 0, D durumu 0, çıkış 0.
  (Açık çevrimde koşan integratörler doyardı; tutmak bunu önler.)
- **Geçiş = reset (bumpless değil).** `mode` 2-FF'ten geçer, `ce_ctrl` clk'ında `mode_act`'e kilitlenir.
  Aynı kenardan itibaren eski PID'in `clr`'si 1 olur (çıkışı bir sonraki clk'da 0), yeni PID'in `clr`'si 0 olur.
  Yeni PID aynı periyodun `meas_valid`'inde ilk örneğini hesaplar: I = 0, D = 0, u = sat(Kp·e).
  Arada en fazla `C_EST_LAT_MAX + C_PID_LAT_MAX + 1` = 17 clk (340 ns) `u_cmd` = 0 olur; ihmal edilir.
- "00" iken `u_cmd` = 0 (plant'a 0 V: motor uçları kısa devre gibi davranır, karşı-EMK ile frenlenir).
- `u_cmd` kaydı her clk günceller: `u_cmd ← (mode_act'e göre) u_pos | u_vel | u_acc | 0`.
  `u_valid ← seçili PID'in valid'i` (1 clk gecikmeli; "00"da darbe yok).
- `rst`: `mode_act ← C_MODE_OFF`.

---

## 6. `pme_pkg` içeriği

`rtl/pkg/pme_pkg.vhd` aşağıdaki **paket bildirimini birebir** içerir ve aşağıdaki semantikle paket gövdesini
ekler. Başka ad eklenmez (gövde içi yerel yardımcılar serbest). Paket `real` ve `time` içermez (sentezlenebilir);
plant sabitleri `dc_motor` generic varsayılanlarıdır (§7.5).

### 6.1 Paket bildirimi (dondurulmuş)
```vhdl
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package pme_pkg is

  ---------------------------------------------------------------------------
  -- Saat ve örnekleme
  ---------------------------------------------------------------------------
  constant C_CLK_HZ          : positive := 50_000_000;
  constant C_CTRL_HZ         : positive := 10_000;
  constant C_CTRL_DIV        : positive := C_CLK_HZ / C_CTRL_HZ;        -- 5000

  ---------------------------------------------------------------------------
  -- Encoder
  ---------------------------------------------------------------------------
  constant C_ENC_PPR         : positive := 1024;
  constant C_COUNTS_PER_REV  : positive := 4 * C_ENC_PPR;               -- 4096
  constant C_ENC_FILT_LEN    : positive := 8;
  constant C_ENC_INIT_CYCLES : positive := C_ENC_FILT_LEN + 3;          -- 11

  ---------------------------------------------------------------------------
  -- Sabit nokta Q16.16
  ---------------------------------------------------------------------------
  constant C_Q_WIDTH         : positive := 32;
  constant C_Q_FRAC          : natural  := 16;
  constant C_Q_ONE_RAW       : positive := 2**C_Q_FRAC;                 -- 65536
  constant C_Q16_MAX_RAW     : natural  := 2147483647;                  -- 2**31-1
  constant C_CNT_SHIFT       : natural  := 4;  -- log2(C_Q_ONE_RAW / C_COUNTS_PER_REV)

  subtype q16_t     is signed(C_Q_WIDTH - 1 downto 0);
  subtype pos_cnt_t is signed(31 downto 0);
  subtype mode_t    is std_logic_vector(1 downto 0);

  constant C_Q16_ZERO : q16_t := (others => '0');
  constant C_Q16_ONE  : q16_t := to_signed(C_Q_ONE_RAW, C_Q_WIDTH);
  constant C_Q16_MAX  : q16_t := to_signed(C_Q16_MAX_RAW, C_Q_WIDTH);
  constant C_Q16_MIN  : q16_t := to_signed(-C_Q16_MAX_RAW, C_Q_WIDTH);

  ---------------------------------------------------------------------------
  -- Mod kodları
  ---------------------------------------------------------------------------
  constant C_MODE_OFF : mode_t := "00";
  constant C_MODE_POS : mode_t := "01";
  constant C_MODE_VEL : mode_t := "10";
  constant C_MODE_ACC : mode_t := "11";

  ---------------------------------------------------------------------------
  -- Kestirim (hız / ivme)
  ---------------------------------------------------------------------------
  constant C_VEL_WIN     : positive := 16;
  constant C_VEL_SCALE   : positive :=
    (C_CTRL_HZ * C_Q_ONE_RAW) / (C_VEL_WIN * C_COUNTS_PER_REV);         -- 10000
  constant C_VEL_SHIFT   : natural  := 2;
  constant C_ACC_WIN     : positive := 16;
  constant C_ACC_SCALE   : positive := C_CTRL_HZ / C_ACC_WIN;           -- 625
  constant C_ACC_SHIFT   : natural  := 3;
  constant C_EST_LAT_MAX : positive := 8;

  ---------------------------------------------------------------------------
  -- PID
  ---------------------------------------------------------------------------
  constant C_PID_LAT_MAX : positive := 8;
  constant C_U_MAX       : positive := C_Q_ONE_RAW;   -- 1.0  (= 12 V)
  constant C_I_MAX       : positive := C_Q_ONE_RAW;   -- 1.0
  constant C_PID_I_FRAC  : natural  := 48;            -- integratör Q32.48
  constant C_PID_I_W     : positive := 80;
  constant C_PID_D_W     : positive := 66;            -- D durumu Q34.32
  constant C_PID_SUM_W   : positive := 82;            -- toplam Q34.48

  type pid_gains_t is record
    kp    : q16_t;   -- Kp                     [u / birim hata]
    ki_ts : q16_t;   -- Ki*Ts*2**G_KI_SHIFT    [u / (birim hata * örnek)]
    kd_fs : q16_t;   -- Kd/Ts                  [u / (birim ölçüm farkı)]
  end record;

  constant C_GAINS_ZERO : pid_gains_t :=
    (kp => C_Q16_ZERO, ki_ts => C_Q16_ZERO, kd_fs => C_Q16_ZERO);

  -- Konum: Kp=2.0, Ki=0, Kd=0.09 s
  constant C_GAINS_POS : pid_gains_t :=
    (kp => to_signed(131072, 32), ki_ts => to_signed(0, 32), kd_fs => to_signed(58982400, 32));
  constant C_POS_KI_SHIFT    : natural := 4;
  constant C_POS_DFILT_SHIFT : natural := 3;

  -- Hız: Kp=0.187, Ki=5.0 1/s, Kd=0
  constant C_GAINS_VEL : pid_gains_t :=
    (kp => to_signed(12255, 32), ki_ts => to_signed(524, 32), kd_fs => to_signed(0, 32));
  constant C_VEL_KI_SHIFT    : natural := 4;
  constant C_VEL_DFILT_SHIFT : natural := 0;

  -- İvme: Kp=0.0002, Ki=0.5 1/s, Kd=0
  constant C_GAINS_ACC : pid_gains_t :=
    (kp => to_signed(13, 32), ki_ts => to_signed(839, 32), kd_fs => to_signed(0, 32));
  constant C_ACC_KI_SHIFT    : natural := 8;
  constant C_ACC_DFILT_SHIFT : natural := 0;

  ---------------------------------------------------------------------------
  -- Fonksiyonlar (gövde: rtl/pkg/pme_pkg.vhd package body)
  ---------------------------------------------------------------------------
  function ceil_log2    (n : positive) return natural;
  function sat_q16      (x : signed) return q16_t;
  function clamp_q16    (x : signed; lim : natural) return q16_t;
  function round_shift  (x : signed; n : natural) return signed;
  function q16_mul      (a, b : q16_t) return q16_t;
  function q16_add      (a, b : q16_t) return q16_t;
  function q16_sub      (a, b : q16_t) return q16_t;
  function q16_from_int (n : integer) return q16_t;
  function cnt_to_q16   (c : pos_cnt_t) return q16_t;

end package pme_pkg;
```

### 6.2 Sabitler — özet
| Ad | Değer | Anlam |
|---|---|---|
| `C_CLK_HZ`, `C_CTRL_HZ`, `C_CTRL_DIV` | 50e6, 1e4, 5000 | saat, kontrol hızı, bölücü |
| `C_ENC_PPR`, `C_COUNTS_PER_REV` | 1024, 4096 | encoder |
| `C_ENC_FILT_LEN`, `C_ENC_INIT_CYCLES` | 8, 11 | glitch filtresi, varsayılan `G_FILT_LEN`=8 için reset sonrası kör süre (genel: `G_FILT_LEN`+3) |
| `C_Q_WIDTH`, `C_Q_FRAC`, `C_Q_ONE_RAW`, `C_Q16_MAX_RAW` | 32, 16, 65536, 2³¹−1 | Q16.16 |
| `C_CNT_SHIFT` | 4 | count→tur |
| `C_Q16_ZERO/ONE/MAX/MIN` | 0, 1.0, +2³¹−1, **−(2³¹−1)** | simetrik doygunluk sınırları |
| `C_MODE_*` | §5 | mod kodları |
| `C_VEL_*`, `C_ACC_*`, `C_EST_LAT_MAX` | §3.3, 8 | kestirim |
| `C_PID_LAT_MAX`, `C_U_MAX`, `C_I_MAX` | 8, 65536, 65536 | PID |
| `C_PID_I_FRAC/I_W/D_W/SUM_W` | 48, 80, 66, 82 | PID iç genişlikleri (§4.3) |
| `C_GAINS_*`, `C_*_KI_SHIFT`, `C_*_DFILT_SHIFT` | §4.6 | varsayılan kazançlar |

Adlandırma: tüm sabitler `C_` önekli, tipler `_t` sonekli, generic'ler `G_` önekli; VHDL ayrılmış kelimesi ve
büyük/küçük harf duyarsız çakışma yoktur. Top içinde örnek etiketleri `i_` önekli olmalı (ör. `i_pid_pos`;
`u_pos` sinyaliyle çakışmasın).

### 6.3 Fonksiyon semantiği (gövde bunu birebir uygular)
"Simetrik doygunluk": tüm doygun fonksiyonlar sonucu [−(2³¹−1), +(2³¹−1)] aralığına kırpar; −2³¹ asla üretilmez
(böylece `-x` her zaman güvenlidir). Girişte −2³¹ gelirse de doğru işlenir.

| Fonksiyon | Semantik |
|---|---|
| `ceil_log2(n)` | ⌈log₂ n⌉; `ceil_log2(1)=0`, `(16)=4`, `(17)=5` |
| `clamp_q16(x, lim)` | x herhangi uzunlukta (1…128 bit) signed tamsayı (LSB = Q16.16 raw); sonuç = min(max(x, −lim), +lim) 32 bite. Karşılaştırma ≥ max(x'length,33)+1 bitte yapılır |
| `sat_q16(x)` | `clamp_q16(x, C_Q16_MAX_RAW)` |
| `round_shift(x, n)` | ⌊(x + 2^(n−1)) / 2^n⌋, sonuç uzunluğu **x'length − n + 1** (taşmasız). n = 0 → `resize(x, x'length+1)`. Ön koşul n < x'length |
| `q16_mul(a, b)` | `sat_q16(round_shift(a*b, 16))` |
| `q16_add(a, b)` / `q16_sub(a, b)` | 33 bitte topla/çıkar, `sat_q16` |
| `q16_from_int(n)` | n·2¹⁶ doygun (ör. `q16_from_int(20)` = 20.0) |
| `cnt_to_q16(c)` | `sat_q16(c · 2^C_CNT_SHIFT)` (§2.2) |

### 6.4 Yuvarlama kuralı: yarımda +∞ yönüne ("add half, floor")
| Giriş (çıkış LSB cinsinden) | round_shift sonucu |
|---|---|
| +0.49998 (0x7FFF / 2¹⁶) | 0 |
| +0.5 | 1 |
| +1.5 | 2 |
| +2.5 | 3 |
| −0.5 | 0 |
| −0.50002 | −1 |
| −1.5 | −1 |
| −2.5 | −2 |
| −2.6 | −3 |

`q16_mul` örnekleri (raw): 1.5×2.0 → 0x00030000; −1.5×2.0 → −0x00030000; 1 LSB × 0.5 (0x8000) → 1;
−1 LSB × 0.5 → 0; −1 LSB × 0.75 (0xC000) → −1; 200.0×200.0 → 0x7FFFFFFF; −200.0×200.0 → −0x7FFFFFFF.
Diğer: `q16_add(0x7FFF0000, 0x00020000)` = 0x7FFFFFFF; `q16_sub(C_Q16_MIN, 1)` = C_Q16_MIN;
`q16_sub(32767.0, −32767.0)` = 0x7FFFFFFF; `cnt_to_q16(4096)` = 0x00010000; `cnt_to_q16(−4096)` = −0x00010000;
`cnt_to_q16(134217727)` = 0x7FFFFFF0; `cnt_to_q16(2²⁷)` = 0x7FFFFFFF; `cnt_to_q16(−2²⁷)` = −0x7FFFFFFF;
`q16_from_int(−40000)` = −0x7FFFFFFF; `clamp_q16(70000, 65536)` = 65536.
(Bu tablo bir referans gövdeyle NVC'de doğrulanmıştır; `tb_pme_pkg` aynen kullanır.)

---

## 7. Dondurulmuş entity bildirimleri

Dosya adı = entity adı. Her blok tek başına (pkg ile birlikte) `nvc --std=2008 -a` ile analiz edilir
(doğrulandı). Port/generic değişikliği bu belgede de güncellenmelidir.

### 7.1 `encoder` — `rtl/encoder/encoder.vhd`
```vhdl
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity encoder is
  generic (
    G_FILT_LEN : positive := C_ENC_FILT_LEN
  );
  port (
    clk     : in  std_logic;
    rst     : in  std_logic;
    a_in    : in  std_logic;
    b_in    : in  std_logic;
    pos_cnt : out pos_cnt_t;
    err     : out std_logic
  );
end entity encoder;
```
Davranış (bağlayıcı):
1. **Senkronizer:** kanal başına 2 FF (`a_s1←a_in`, `a_s2←a_s1`; B aynı). Reset değeri '0'.
2. **Glitch filtresi** (kanal başına): `a_f` (kabul edilmiş seviye) ve sayaç `fc` (0…G_FILT_LEN−1).
   `a_s2 = a_f` → `fc←0`; değilse `fc = G_FILT_LEN−1` ise `a_f←a_s2, fc←0`, aksi halde `fc←fc+1`.
   Yani yeni seviye **G_FILT_LEN ardışık clk** boyunca görülmelidir. ≤ G_FILT_LEN−1 clk'lık darbeler kesin
   reddedilir; ≥ G_FILT_LEN+1 clk'lık darbeler kesin geçer. Reset: `a_f←'0'`, `fc←0`.
3. **x4 çözücü:** `prev` = önceki `(a_f, b_f)`. Faz tablosu (§8.4 ile ortak), ileri yön (+1):
   `00→10→11→01→00`; geri (−1): ters. Aynı → 0. `00↔11`, `10↔01` = **geçersiz**: sayım değişmez,
   `err` 1 clk darbe. Her clk `prev←(a_f,b_f)`.
4. **Konum sayacı:** `pos_cnt` signed 32, mod 2³² sarar, `rst` → 0.
5. **Reset sonrası kör süre:** `rst` bırakıldıktan sonraki **`G_FILT_LEN + 3`** clk boyunca
   `prev←(a_f,b_f)` izlenir, sayım ve `err` yapılmaz (reset anında girişler '1' ise sahte geçersiz geçiş olmasın).
   (`C_ENC_INIT_CYCLES` = 11 yalnızca `G_FILT_LEN = C_ENC_FILT_LEN` varsayılanındaki değerdir; genel kural `G_FILT_LEN + 3` clk'tır.)
6. **Gecikme:** giriş değişimi → `pos_cnt` değişimi ≤ G_FILT_LEN + 3 clk (8 → 11 clk = 220 ns).
7. En büyük çözülebilir kenar hızı: kenarlar ≥ G_FILT_LEN+1 clk aralıklı → 5.55 Mcount/s ≈ 1356 tur/s.

### 7.2 `estimator` — `rtl/estimator/estimator.vhd`
```vhdl
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity estimator is
  generic (
    G_VEL_WIN   : positive := C_VEL_WIN;
    G_VEL_SCALE : positive := C_VEL_SCALE;
    G_VEL_SHIFT : natural  := C_VEL_SHIFT;
    G_ACC_WIN   : positive := C_ACC_WIN;
    G_ACC_SCALE : positive := C_ACC_SCALE;
    G_ACC_SHIFT : natural  := C_ACC_SHIFT
  );
  port (
    clk     : in  std_logic;
    rst     : in  std_logic;
    ce      : in  std_logic;
    pos_cnt : in  pos_cnt_t;
    pos     : out q16_t;
    vel     : out q16_t;
    acc     : out q16_t;
    valid   : out std_logic
  );
end entity estimator;
```
Davranış: §3.2. `valid` ≤ `C_EST_LAT_MAX` clk sonra, `ce` başına tek darbe.

### 7.3 `pid` — `rtl/pid/pid.vhd`
```vhdl
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity pid is
  generic (
    G_KI_SHIFT    : natural range 0 to 16 := 0;
    G_DFILT_SHIFT : natural range 0 to 8  := 0;
    G_OUT_MAX     : positive              := C_U_MAX;
    G_I_MAX       : positive              := C_I_MAX
  );
  port (
    clk   : in  std_logic;
    rst   : in  std_logic;
    en    : in  std_logic;
    clr   : in  std_logic;
    ref   : in  q16_t;
    meas  : in  q16_t;
    gains : in  pid_gains_t;
    u     : out q16_t;
    valid : out std_logic;
    sat   : out std_logic
  );
end entity pid;
```
Davranış: §4.2–4.4, §4.7.

### 7.4 `top` — `rtl/top/top.vhd`
```vhdl
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity top is
  generic (
    G_CTRL_DIV : positive := C_CTRL_DIV;
    G_FILT_LEN : positive := C_ENC_FILT_LEN
  );
  port (
    clk        : in  std_logic;
    rst        : in  std_logic;
    enc_a      : in  std_logic;
    enc_b      : in  std_logic;
    mode       : in  mode_t;
    pos_ref    : in  q16_t;
    vel_ref    : in  q16_t;
    acc_ref    : in  q16_t;
    gains_pos  : in  pid_gains_t := C_GAINS_POS;
    gains_vel  : in  pid_gains_t := C_GAINS_VEL;
    gains_acc  : in  pid_gains_t := C_GAINS_ACC;
    u_cmd      : out q16_t;
    u_valid    : out std_logic;
    ce_ctrl    : out std_logic;
    mode_act   : out mode_t;
    pos_cnt    : out pos_cnt_t;
    pos_meas   : out q16_t;
    vel_meas   : out q16_t;
    acc_meas   : out q16_t;
    meas_valid : out std_logic;
    u_pos      : out q16_t;
    u_vel      : out q16_t;
    u_acc      : out q16_t;
    pid_sat    : out std_logic_vector(2 downto 0);
    enc_err    : out std_logic;
    all_on     : in  std_logic := '0';  -- §12: üç PID birlikte
    all_act    : out std_logic          -- §12: kilitlenmiş birlikte çalışma durumu
  );
end entity top;
```
`pid_sat(0)` = konum, `(1)` = hız, `(2)` = ivme PID `sat`. `G_CTRL_DIV` yalnız test kolaylığı içindir;
kazançlar Ts = 100 µs varsayar, kapalı çevrim TB'si varsayılanı kullanır.

**İç bağlantı şeması:**
```
 enc_a ─┐   ┌──────────┐ pos_cnt  ┌────────────┐ pos ──────────► pos_meas ─► i_pid_pos.meas
 enc_b ─┴──►│ i_enc    ├────┬────►│ i_est      │ vel ──────────► vel_meas ─► i_pid_vel.meas
            │ encoder  │    │     │ estimator  │ acc ──────────► acc_meas ─► i_pid_acc.meas
            └────┬─────┘    │     │        ce◄─┼── ce_ctrl      valid ─► meas_valid ─► en (3 PID)
              err│          └────►│ pos_cnt çıkışı
                 ▼                └────────────┘
              enc_err
 ┌────────────────────┐ ce_ctrl
 │ ce üreteci (sayaç) ├────────► estimator.ce, mode_act kilidi, ce_ctrl portu
 └────────────────────┘
 mode ─► 2-FF ─► mode_s ─(ce_ctrl'de)─► mode_act ─┬─► clr_pos = (mode_act /= C_MODE_POS)
                                                   ├─► clr_vel = (mode_act /= C_MODE_VEL)
                                                   └─► clr_acc = (mode_act /= C_MODE_ACC)
 pos_ref,gains_pos ─► i_pid_pos (G_KI_SHIFT=C_POS_KI_SHIFT, G_DFILT_SHIFT=C_POS_DFILT_SHIFT) ─► u_pos
 vel_ref,gains_vel ─► i_pid_vel (C_VEL_KI_SHIFT, C_VEL_DFILT_SHIFT)                         ─► u_vel
 acc_ref,gains_acc ─► i_pid_acc (C_ACC_KI_SHIFT, C_ACC_DFILT_SHIFT)                         ─► u_acc
 u_pos/u_vel/u_acc/0 ─► mux(mode_act) ─► reg ─► u_cmd ;  seçili valid ─► reg ─► u_valid
```
Tüm PID'ler: `G_OUT_MAX = C_U_MAX`, `G_I_MAX = C_I_MAX`, `rst` ortak. `top.G_FILT_LEN` generic'i `i_enc` (`encoder.G_FILT_LEN`) örneğine iletilir; böylece reset sonrası encoder kör süresi `G_FILT_LEN + 3` clk olur (`C_ENC_INIT_CYCLES` = 11 yalnızca `G_FILT_LEN = C_ENC_FILT_LEN` varsayılanı içindir).

### 7.5 `dc_motor` — `tb/plant/dc_motor.vhd` (yalnız TB, sentezlenmez)
```vhdl
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity dc_motor is
  generic (
    G_J        : real := 1.25e-4;   -- kg*m^2
    G_B        : real := 1.0e-5;    -- N*m*s/rad
    G_KT       : real := 0.035;     -- N*m/A
    G_KE       : real := 0.035;     -- V*s/rad
    G_R        : real := 1.0;       -- ohm
    G_L        : real := 0.5e-3;    -- H
    G_V_SUPPLY : real := 12.0;      -- V  (u = +/-1.0 -> +/-12 V)
    G_DT       : time := 1 us       -- integrasyon adımı
  );
  port (
    rst    : in  std_logic;
    u_cmd  : in  q16_t;
    t_load : in  real := 0.0;       -- N*m, J*dw/dt = Kt*i - b*w - t_load
    theta  : out real;              -- rad
    omega  : out real;              -- rad/s
    i_arm  : out real;              -- A
    v_arm  : out real               -- V
  );
end entity dc_motor;
```
Davranış: §8.

### 7.6 `encoder_gen` — `tb/plant/encoder_gen.vhd` (yalnız TB)
```vhdl
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pme_pkg.all;

entity encoder_gen is
  generic (
    G_CPR : positive := C_COUNTS_PER_REV
  );
  port (
    theta : in  real;               -- rad
    a     : out std_logic;
    b     : out std_logic;
    cnt   : out integer;            -- referans sayım = floor(theta*G_CPR/(2*pi))
    rst   : in  std_logic := '0'
  );
end entity encoder_gen;
```
Davranış: §8.4.

---

## 8. Plant

### 8.1 Parametreler (`dc_motor` generic varsayılanları)
| Parametre | Değer | Birim |
|---|---|---|
| J (rotor + yük ataleti) | 1.25e-4 | kg·m² |
| b (viskoz sürtünme) | 1.0e-5 | N·m·s/rad |
| Kt (tork sabiti) | 0.035 | N·m/A |
| Ke (karşı-EMK sabiti) | 0.035 | V·s/rad |
| R | 1.0 | Ω |
| L | 0.5e-3 | H |
| V_supply | 12.0 | V |
| dt (`G_DT`) | 1 µs | s |
| Yük torku | `t_load` portu, varsayılan 0.0 | N·m |

### 8.2 Denklemler ve integrasyon
```
v   = G_V_SUPPLY * clamp(real(to_integer(u_cmd)) / 65536.0, -1.0, 1.0)
L di/dt = v − R·i − Ke·ω
J dω/dt = Kt·i − b·ω − t_load
dθ/dt   = ω
```
Yarı-örtük (semi-implicit) Euler, adım `dt = G_DT` (saniye = `real(G_DT / 1 ps) * 1.0e-12`), sırayla:
`i += dt·(v − R·i − Ke·ω)/L` ; `ω += dt·(Kt·i − b·ω − t_load)/J` ; `θ += dt·ω`.
Süreç: sonsuz döngü, her turda `wait for G_DT`; `rst='1'` → i = ω = θ = 0 (v_arm hesaplanır); değilse bir adım.
Her adım sonunda `theta/omega/i_arm/v_arm` sürülür. Başlangıç değerleri 0.0. `u_cmd` her adımda okunur (ZOH).
Kararlılık: dt·R/L = 0.002 ≪ 1; dt = τe/500 (τe = L/R = 0.5 ms).

### 8.3 Türetilmiş büyüklükler ve aralık kanıtı
| Büyüklük | Formül | Değer |
|---|---|---|
| Kt·Ke + R·b | — | 1.235e-3 |
| Yüksüz azami hız | Kt·V/(R·b + Kt·Ke) | 340.08 rad/s = **54.13 tur/s** (3248 rpm) |
| Kazanç K | 54.13 tur/s per u | — |
| Mekanik zaman sabiti τm | J·R/(R·b + Kt·Ke) | **0.1012 s** |
| Elektriksel zaman sabiti τe | L/R | 0.5 ms |
| Kilitli rotor akımı / torku | V/R, Kt·V/R | 12 A, 0.42 N·m |
| Duruştan azami ivme | Kt·V/(R·J) | 3360 rad/s² = 534.8 tur/s² |
| Tam hızda ters gerilim ivmesi | (−V − Ke·ω_nl)·Kt/(R·J) | −6693 rad/s² = **−1065 tur/s²** |
| 0.5 s'de azami konum | — | < 27 tur |

§2 aralıkları: hız 54.13 ≪ 32767, ivme 1065 ≪ 32767, konum < 27 ≪ 32767 tur. τm = 0.1 s seçimi: senaryolar
≤ 0.45 s içinde oturur ve ivme döngüsünün yapısal hatası 1/(K·Ki) küçük kalır (τm küçüldükçe ivme kontrolü zorlaşır).

Referans açık çevrim değerleri (model, `tb_dc_motor` kabulünde kullanılır):
| u | i(1 ms) | hız(0.1012 s) | hız(0.5 s) | θ(0.5 s) |
|---|---|---|---|---|
| 0.5 | 5.17 A | 17.11 tur/s | 26.87 tur/s | 10.81 tur |
| 1.0 | 10.35 A | 34.21 tur/s | 53.75 tur/s | 21.62 tur |

### 8.4 A/B üretimi ve faz yönü (encoder ile ORTAK tablo)
`encoder_gen`, `theta` ve `rst`'ye duyarlı olay güdümlü bir süreçtir (`clk` yoktur): `c = integer(floor(theta * real(G_CPR) / MATH_2_PI))`,
`ph = c mod 4` (VHDL `mod`, daima 0…3):

| `ph` | A | B |
|---|---|---|
| 0 | 0 | 0 |
| 1 | 1 | 0 |
| 2 | 1 | 1 |
| 3 | 0 | 1 |

- **Pozitif hız → θ artar → count artar → AB: 00→10→11→01→00 (A, B'den 90° önde).** Pozitif `u` → pozitif
  gerilim → pozitif ω. Böylece kapalı çevrim işareti negatif geri beslemedir.
- `cnt ← c` (ve `a`, `b` her zaman `theta`'dan hesaplanır). `rst = '1'` olduğu sürece her `theta` (ve `rst`)
  güncellemesinde `prev_c` (önceki sayım) assert'siz mevcut `c`'ye eşitlenir (`prev_c ← c`), `|Δc| > 1`
  kontrolü yapılmaz. `rst` bırakıldıktan (`rst = '0'`) sonraki ilk güncellemeden itibaren kontrol yeniden etkindir:
  ardışık iki güncelleme arasında |Δc| > 1 ise `assert ... severity failure` ("encoder_gen: count skip").
  dt = 1 µs'de |Δc| ≤ 1 koşulu |hız| < 1/(4096·dt) = 244 tur/s demektir; azami hız 54.13 tur/s.
- θ = 0 → AB = 00, cnt = 0 (reset sonrası encoder'ın başlangıcıyla uyumlu).

### 8.5 Kenar aralığı ↔ glitch filtresi uyumu
- 54.13 tur/s × 4096 = 221 700 count/s → kenarlar arası 4.51 µs (dt ızgarası nedeniyle 4 veya 5 µs) = **≥ 200 clk**.
- Filtre `C_ENC_FILT_LEN` = 8 clk (160 ns), toplam gecikme ≤ 11 clk (220 ns) → 18× pay; filtre ≤ 7 clk'lık
  glitch'leri yutar. A ve B aynı anda değişmez (en yakın iki kenar ≥ 200 clk).
- TB saat kuralı: `clk` '0' ile başlar, 10 ns'de bir terslenir → yükselen kenarlar 10, 30, 50… ns'de. Plant
  adımları 1 µs katlarında (düşen kenarlara denk gelir) → A/B değişimi hiçbir zaman yükselen kenarla çakışmaz.

---

## 9. Dosya yerleşimi ve derleme sırası

| Modül | Dosyalar |
|---|---|
| arch | `docs/SPEC.md`, `rtl/pkg/pme_pkg.vhd`, `tb/arch/tb_pme_pkg.vhd`, `sim/arch.f` |
| encoder | `rtl/encoder/encoder.vhd`, `tb/encoder/tb_encoder.vhd`, `sim/encoder.f` |
| estimator | `rtl/estimator/estimator.vhd`, `tb/estimator/tb_estimator.vhd`, `sim/estimator.f` |
| pid | `rtl/pid/pid.vhd`, `tb/pid/tb_pid.vhd`, `sim/pid.f` |
| plant | `tb/plant/dc_motor.vhd`, `tb/plant/encoder_gen.vhd`, `tb/plant/tb_dc_motor.vhd`, `sim/plant.f` |
| top | `rtl/top/top.vhd`, `tb/top/tb_top.vhd`, `tb/top/tb_top_all.vhd` (§12), `sim/top.f`, `sim/top_all.f` |
| report | `tools/plot_results.py`, `docs/report.docx`, `docs/assets/*` |

`sim/*.f` içerikleri (satır başına bir dosya, PME köküne göre):
```
# sim/arch.f
rtl/pkg/pme_pkg.vhd
tb/arch/tb_pme_pkg.vhd

# sim/encoder.f
rtl/pkg/pme_pkg.vhd
rtl/encoder/encoder.vhd
tb/encoder/tb_encoder.vhd

# sim/estimator.f
rtl/pkg/pme_pkg.vhd
rtl/estimator/estimator.vhd
tb/estimator/tb_estimator.vhd

# sim/pid.f
rtl/pkg/pme_pkg.vhd
rtl/pid/pid.vhd
tb/pid/tb_pid.vhd

# sim/plant.f
rtl/pkg/pme_pkg.vhd
tb/plant/dc_motor.vhd
tb/plant/encoder_gen.vhd
tb/plant/tb_dc_motor.vhd

# sim/top.f
rtl/pkg/pme_pkg.vhd
rtl/encoder/encoder.vhd
rtl/estimator/estimator.vhd
rtl/pid/pid.vhd
rtl/top/top.vhd
tb/plant/dc_motor.vhd
tb/plant/encoder_gen.vhd
tb/top/tb_top.vhd
```
TB entity adları: `tb_pme_pkg`, `tb_encoder`, `tb_estimator`, `tb_pid`, `tb_dc_motor`, `tb_top`.
Çalıştırma: `bash tools/sim.sh <modül> <tb_entity> sim/<modül>.f`.

---

## 10. Test senaryoları ve sayısal kabul kriterleri

Genel: her TB `assert ... severity failure` ile kendini denetler, sonunda `report "PASS: <tb>"` ve
`std.env.finish`. TB saati §8.5 kuralı. Simülasyon bütçesi: senaryo başına ≤ 0.5 s simüle süre.
"raw" eşitlikleri **tam** eşitliktir.

### 10.1 arch — `tb_pme_pkg`
| # | Senaryo | Geçme |
|---|---|---|
| A1 | Sabitler | `C_CTRL_DIV`=5000, `C_VEL_SCALE`=10000, `C_ACC_SCALE`=625; `C_VEL_SCALE·C_VEL_WIN·C_COUNTS_PER_REV = C_CTRL_HZ·65536`; `2^C_CNT_SHIFT·4096 = 65536` |
| A2 | `round_shift` | §6.4 tablosunun 9 satırı tam; `round_shift(x40, 16)'length` = 25 |
| A3 | `q16_mul`, `q16_add`, `q16_sub` | §6.4 örneklerinin hepsi tam |
| A4 | `cnt_to_q16`, `q16_from_int`, `clamp_q16`, `sat_q16` | §6.4 örnekleri tam; `clamp_q16(-4 (3 bit), 2)` = −2 |
| A5 | `ceil_log2` | (1)=0, (16)=4, (17)=5 |
| A6 | Simetri | Hiçbir doygun fonksiyon −2³¹ döndürmez (sat-negatif örneklerinin hepsi −0x7FFFFFFF) |

### 10.2 encoder — `tb_encoder` (G_FILT_LEN = 8; girişler clk'tan bağımsız anlarda, ör. kenar+3 ns, değişir)
| # | Senaryo | Geçme |
|---|---|---|
| E1 | Reset | `pos_cnt`=0, `err`=0 |
| E2 | 1000 ileri adım (durum başına 20 clk), sonra 1000 geri | +1000 tam, sonra 0 tam; `err` hiç 1 olmaz |
| E3 | Azami hız: 4096 ileri adım, durum başına G_FILT_LEN+3 = 11 clk | `pos_cnt` = 4096 tam |
| E4 | Glitch: AB sabitken A'da (sonra B'de) genişliği 1…7 clk darbeler, aralarında ≥ 16 clk | `pos_cnt` değişmez, `err`=0 |
| E5 | 9 clk'lık tek darbe A'da | `pos_cnt` +1 sonra eski değer (net 0), `err`=0 |
| E6 | Geçersiz: AB 00→11 aynı anda, 50 clk tut | `err` tam 1 kez, 1 clk genişlikte; `pos_cnt` değişmez |
| E7 | Gecikme: tek ileri adım | giriş değişiminden `pos_cnt` değişimine ≤ G_FILT_LEN+3 = 11 clk |
| E8 | Reset anında AB=11, `rst` bırak | ilk 11 clk ve sonrasında AB sabitken `pos_cnt`=0, `err`=0 |
| E9 | Sarma: `pos_cnt` ≈ 2³¹−2'den 4 ileri adım (sayacı hızlı getirmek için adım tekrarı yerine reset sonrası 2³¹−2 ileri adım gerekmez; bu test **E9 isteğe bağlı değil**: 0'dan 3 geri adım) | 0 → −3 tam (negatif sayım) |

### 10.3 estimator — `tb_estimator` (`pos_cnt` doğrudan sürülür, `ce` her 20 clk'da bir)
| # | Senaryo | Geçme |
|---|---|---|
| S1 | Sabit konum 1234 | her örnekte `vel`=0, `acc`=0, `pos` = 1234·16 raw |
| S2 | Rampa +4 count/örnek, 300 örnek | k ≥ 200: `vel` = 640000 raw (9.765625 tur/s) tam, `acc` = 0 tam |
| S3 | Rampa −4 count/örnek | k ≥ 200: `vel` = −640000 tam, `acc` = 0 tam |
| S4 | Parabol p[k] = floor(k²/8), k = 0…299 | k ∈ [200, 299] ortalama `acc` = 4.0e8 raw (6103.5 tur/s²) ± %1 |
| S5 | Doygunluk: tek örnekte +250000 count sıçrama | sonraki örnekte `vel` > 0, `vel` hiç negatif olmaz, `vel` ≤ `C_Q16_MAX` |
| S6 | Sarma: p[0] = 2³¹−400, +4/örnek, 300 örnek (2³¹−1'i aşar) | k ≥ 200: `vel` = 640000 tam (sarmaya rağmen); `pos` = `C_Q16_MAX` (pozitif bölge) / `C_Q16_MIN` (sarma sonrası) |
| S7 | İlk örnek (reset sonrası `pos_cnt` = 5000) | ilk `valid`'de `vel`=0, `acc`=0 (ön doldurma) |
| S8 | El sıkışma | her `ce` için tam 1 `valid`, gecikme 1…8 clk; `valid` olmayan clk'larda çıkışlar sabit |

### 10.4 pid — `tb_pid` (`en` her 20 clk'da bir; aksi belirtilmedikçe S=0, F=0, OUT_MAX=I_MAX=65536)
| # | Senaryo | Geçme (raw) |
|---|---|---|
| P1 | P: kp=0.5 (32768), r=1.0, y=0.25 | u = 24576, sat=0 |
| P2 | P doygunluk: kp=1.5, aynı r,y | u = 65536, sat=1 |
| P3 | Yuvarlama: kp=1 (raw), e=+0x8000 / −0x8000 | u = 1 / 0 |
| P4 | Ölü bölge yok: kp=0, ki_ts=1, e=1 raw | 32767. örnekte u=0, 32768. örnekte (k=32768) u=1 |
| P5 | I rampa: kp=0, ki_ts=655, e=1.0 | u[k] = 655·k (k = 0…100); k ≥ 101 u = 65536; I asla 65536'yı aşmaz (e→−1.0'da ilk örnek u=65536, sonraki 64881) |
| P6 | G_KI_SHIFT=4, ki_ts=655, e=1.0 | u[16] = 655, u[32] = 1310 (kesir birikimi tam) |
| P7 | Anti-windup: kp=0.5, ki_ts=6554, r=2.0, y=0 (50 örnek), sonra r=y=0 | ilk faz u=65536; ikinci faz ilk örnek u = 13108 (I yalnız k=0'da birikti) |
| P8 | Türev ölçümden: kd_fs=10.0 (655360), kp=ki=0; `clr` sonrası y=0.5 (ilk örnek), sonra y=0.5, sonra y=0.5+3277 raw | u = 0, 0, −32770; r'deki adım u'yu değiştirmez |
| P9 | D filtresi G_DFILT_SHIFT=2, P8'in son adımı | ilk örnek u = −8192 |
| P10 | e taşması: r=+32767.0, y=−32767.0, kp=1.0 | e doygun, u = +65536 (işaret dönmez), sat=1 |
| P11 | `clr` | `clr` sonrası clk'da u=0, sat=0; `clr`=1 iken `en` → `valid` yok; ardından kp=0, ki_ts=0, e=0 ile u=0 (I sıfırlandı) |
| P12 | El sıkışma | her `en` için tam 1 `valid`, gecikme 1…8 clk |

### 10.5 plant — `tb_dc_motor` (saatsiz; `encoder_gen` + TB içi davranışsal x4 sayaç; `dc_motor.rst` ile `encoder_gen.rst` aynı `rst`'ye bağlanır)
| # | Senaryo | Geçme |
|---|---|---|
| L1 | `rst`='1' | θ = ω = i = 0, A=B='0', cnt=0 |
| L2 | u=0.5 (32768), 0.5 s | i(1 ms) = 5.17 A ± %3; hız(0.1012 s) = 17.11 tur/s ± %2; hız(0.5 s) = 26.87 ± %1; θ(0.5 s) = 10.81 tur ± %1 |
| L3 | u=1.0, 0.5 s | hız(0.5 s) = 53.75 ± %1 |
| L4 | Yön: L2 boyunca | her A yükselen kenarında B='0' (A önde); cnt monoton artar; TB x4 sayacı = cnt (her an) |
| L5 | u=−0.5, 0.2 s | ω < 0, cnt monoton azalır, her B yükselen kenarında A='0' (B önde) |
| L6 | Gerilim kırpma: u=2.0 (131072) | v_arm = 12.0 (tam) |
| L7 | Yük: u=0.5, t_load=0.05 N·m, 0.5 s | hız(0.5 s) = 20.47 tur/s ± %2 (kalıcı 20.62) |
| L8 | count-skip assert'i | 0.5 s boyunca tetiklenmez |

### 10.6 top — `tb_top` (kapalı çevrim: `top` + `dc_motor` + `encoder_gen`)
Bağlantı: `top.u_cmd → dc_motor.u_cmd`, `dc_motor.theta → encoder_gen.theta`, `encoder_gen.a/b → top.enc_a/enc_b`;
kazançlar `C_GAINS_*` (port varsayılanı). Generic `G_SCENARIO : natural range 0 to 4 := 0` (0 = dördü sırayla).
Her senaryo başında `top.rst`, `dc_motor.rst` ve `encoder_gen.rst` (`dc_motor.rst` ile `encoder_gen.rst` aynı reset'e bağlanır) 100 clk (2 µs) '1'; **t = 0 reset bırakma anıdır**.
Tüm senaryolarda `enc_err` hiç '1' olmaz. "Plant hızı" = ω/2π.

| # | Senaryo (süre) | Geçme kriteri | Model sonucu |
|---|---|---|---|
| T1 | Konum adımı: mode="01", pos_ref = 0 (t<10 ms), 1.0 tur (t≥10 ms); 0.35 s | aşma (max(pos_cnt)−4096)/4096 < **%10**; ±%2 bandına (±82 count) girip kalma ≤ **0.25 s** (adımdan itibaren); t=0.35 s'de \|pos_cnt−4096\| ≤ **3 count** | %0.1; 0.149 s; 0 count |
| T2 | Hız adımı: mode="10", vel_ref = 0 → 20 tur/s (t=10 ms); 0.30 s | plant hızı aşma ≤ %10; ±%5 bandına (19–21) girip kalma ≤ **0.12 s**; [0.2, 0.3) s'de ortalama `vel_meas` 20 ± **0.2**, ortalama plant hızı 20 ± **0.3**; `vel_meas` tepe-tepe ≤ **0.5** tur/s | %0; 0.054 s; 19.999; 19.999; 0.047 |
| T3 | İvme: mode="11", acc_ref = 0 (t<10 ms), +150 (10–210 ms), −150 (210–410 ms), 0 (sonra); 0.45 s | plant ortalama ivmesi [60, 210) ms: (hız(210)−hız(60))/0.15 = 150 ± **%10**; [260, 410) ms: −150 ± %10; [60, 210) ms'de ortalama `acc_meas` 150 ± %10 ve std ≤ **30** tur/s²; max\|u_cmd\| < 1.0 (doygunluk yok); \|hız(0.45 s)\| ≤ 3 tur/s | 144.7; −144.7; 144.6, std 11; 0.80; 0.02 |
| T4 | Mod geçişi: pos_ref = 2.0 tur, vel_ref = 10 tur/s; mode "10" (0–100 ms), "01" (100–400 ms), "00" (400–450 ms) | geçişten sonra konum ≤ 2.0+0.1 tur (≤ 8602 count); t=0.4 s'de \|pos_cnt−8192\| ≤ 3; `mode_act` değişiminden ≤ 2 clk sonra eski PID çıkışı 0; mode="00" yapıldıktan ≤ 200 µs sonra `u_cmd`=0 ve senaryo sonuna dek 0; "00"da u_pos=u_vel=u_acc=0 | 2.0012 tur; 1 count |

Ulaşılabilirlik: model sonuçları plant (§8), kestirim tamsayı algoritması (§3) ve kuantalanmış kazançlarla
(§4.6) hesaplandı; her kriterde ≥ 2× pay vardır. RTL'nin modelden farkı (≤ 340 ns gecikme, Q.48 yuvarlama,
encoder 220 ns gecikmesi) bu payların çok altındadır. Bütçe: T1+T2+T3+T4 = 1.55 s simüle = 77.5 M clk;
senaryolar `G_SCENARIO` ile ayrı ayrı koşturulabilir (her biri ≤ 0.45 s).

---

## 11. Varsayımlar ve tasarım kararları

Varsayımlar: plant doğrusaldır (Coulomb sürtünme, ölü bölge, PWM yok; gerilim doğrudan uygulanır); encoder
ideal (faz hatası/titreşim yok, glitch'ler yalnız birim TB'de enjekte edilir); referans ve kazanç portları
TB tarafından senkron sürülür.

**Tasarım kararları:**
1. Birimler: konum tur, hız tur/s, ivme tur/s² (Q16.16); count→tur tam kaydırma (×16).
2. Plant: J = 1.25e-4 kg·m² → τm = 0.1012 s, yüksüz 54.13 tur/s (ivme kontrolü ve 0.5 s bütçesi için seçildi).
3. Kestirim: 16 örnek pencere farkı + IIR (α = 1/4 hız, 1/8 ivme), toplam gecikme 1.1 ms / 2.6 ms.
4. `ki_ts` portu Q16.16 kalır ama anlamı Ki·Ts·2^G_KI_SHIFT'tir (generic kaydırma, örnek başına sabit); "kazançlar Q16.16"
   kararı bu anlamda uygulanır.
5. Konum PID varsayılan Ki = 0 (PD); integratör donanımda mevcut, çalışma anında açılabilir.
6. İvme kontrolünde yapısal kalıcı hata ≈ %3.7 kabul edilir; kriter ±%10.
7. Mod geçişi = reset (bumpless değil); seçili olmayan PID'ler `clr`'de tutulur, çıkışları 0.
8. Doygunluk simetrik: [−(2³¹−1), 2³¹−1]; yuvarlama yarımda +∞'a.
9. `pos_cnt` mod 2³² sarar; tur'a dönüşüm ±32767 turda doyar.
10. Kazançlar top portu (record, varsayılanlı); kaydırma generic'leri pkg sabiti.
11. Plant sabitleri pkg'de değil `dc_motor` generic varsayılanlarında (pkg'de `real` yok).
12. `mode` 2-FF + `ce_ctrl`'de kilit; ref/kazanç portlarına senkronizer konmaz.

---

## 12. Birlikte çalışma modu (üç PID aynı anda)

`all_on='0'` iken §5 davranışı **bit düzeyinde aynen** geçerlidir.

### 12.1 Davranış
- `all_on` 2-FF'ten geçer, `ce_ctrl`'de `mode` ile aynı kenarda `all_act`'e kilitlenir. `rst` → `all_act='0'`.
- **Birlikte çalışma** = `all_act='1'` ve `mode_act /= "00"`. Bu durumda `mode_act`'in hangi değerde olduğu fark etmez:
  üç PID'in de `clr`'si '0'dır, üçü aynı `meas_valid`'de kendi referansı, ölçümü ve kazancıyla hesap yapar.
- `u_cmd ← clamp_q16(u_pos + u_vel + u_acc, C_U_MAX)`; toplam 34 bitte yapılır (sarma yok). `u_valid` = üç PID'in ortak
  `valid`'i (boru hatları özdeş), 1 clk gecikmeli. `mode_act="00"` → kapalı (u_cmd=0, hepsi `clr`); X/U → kapalı.
- `all_act` değiştiğinde üç PID'e 1 clk `clr` uygulanır (geçiş = reset, §5 ile tutarlı).
- Kazançlar yine `gains_*` portlarından gelir; birlikte çalışmada `C_GAINS_ALL_*` sürülmelidir. Yalnız konum farklıdır
  (Kp=4, Kd=0): ölçümden alınan konum türevi hareket profilini frenler; sönümü hız ve ivme PID'leri verir.
- **Sınır:** tek eyleyici, üç bağımsız hedefi ancak hedefler birbirinin türevi ise (uyumlu profil) birlikte izleyebilir. Uyumsuz
  referansta toplam bir uzlaşma noktasına gider. Her PID'in anti-windup'ı yalnız kendi doygunluğunu görür, toplamınkini görmez.

### 12.2 Referans profili (TB üretir, yamuk hız)
`t0`=10 ms; A=150 tur/s²; 0.1 s hızlanma, 0.1 s sabit hız (15 tur/s), 0.1 s yavaşlama; toplam 3.0 tur. x = t − t0:
| x | acc_ref | vel_ref | pos_ref |
|---|---|---|---|
| <0 | 0 | 0 | 0 |
| [0, 0.1) | 150 | 150x | 75x² |
| [0.1, 0.2) | 0 | 15 | 0.75+15(x−0.1) |
| [0.2, 0.3) | −150 | 150(0.3−x) | 3 − 75(0.3−x)² |
| ≥0.3 | 0 | 0 | 3 |

Üç referans, `ce_ctrl` görüldükten sonraki ilk düşen kenarda birlikte güncellenir (PID'ler en az 4 clk sonra kilitler).

### 12.3 Test — `tb_top_all` (`tb/top/tb_top_all.vhd`, `sim/top_all.f`)
`top`+`dc_motor`+`encoder_gen`; `gains_*` ← `C_GAINS_ALL_*`; `all_on='1'`, `mode="01"`. Her senaryo başında §10.6'daki reset; `t`=0 reset bırakma.
Her senaryoda: `enc_err` hiç '1' olmaz; her `u_valid`'de `u_cmd` = clamp(u_pos+u_vel+u_acc) **tam**. T5 ve T6'da ayrıca max|u_cmd| < 1.0; T7'de üç PID hareketin ortasında, sıfır durumdan devreye girdiği için ±1.0 kırpmasına ulaşmak beklenen davranıştır.

| # | Senaryo | Geçme | Model |
|---|---|---|---|
| T5 | Profil, yüksüz, 0.45 s | max\|pos_ref−plant konum\| ≤ 0.05 tur; max\|vel_ref−plant hız\| ≤ 0.6 tur/s; plant ivmesi [40,110) ms 150±%10, [240,310) ms −150±%10; [150,200) ms ortalama plant hızı 15±0.3; t=0.45 s \|pos_cnt−12288\| ≤ 20; max\|u_pos\|, max\|u_vel\|, max\|u_acc\| her biri ≥ 0.01 | 0.018; 0.22; 149.2; −149.1; 15; −8 |
| T6 | Aynı profil + [150,250) ms `t_load`=0.05 N·m | max konum hatası ≤ 0.06 tur; t=0.45 s \|pos_cnt−12288\| ≤ 30 | 0.025; −11 |
| T7 | T5 profilinin ilk 60 ms'si; t=60 ms `all_on←'0'` (mode="01"); t=80 ms `all_on←'1'`; t=90 ms mode="00"; t=95 ms son | `all_act` her değişimi ≤ 200 µs; `all_act`='0' olduktan ≤ 2 clk sonra u_vel=u_acc=0 ve 80 ms'ye dek 0 kalır, u_cmd u_pos'u 1 clk gecikmeyle izler; `all_act` yeniden '1' iken u_vel ve u_acc yeniden ≠0 olur; mode="00"dan ≤ 200 µs sonra u_cmd=u_pos=u_vel=u_acc=0 ve sona dek 0 | — |

Regresyon: `tb_top` (T1–T4) değişmeden geçmelidir.
