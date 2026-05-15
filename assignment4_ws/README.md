# AIN 453 – Assignment 4
## Path Planning with A\* and Local Obstacle Avoidance (DWA + ToF)

---

## İçindekiler
1. [Genel Bakış](#genel-bakış)
2. [Proje Yapısı](#proje-yapısı)
3. [Kurulum ve Çalıştırma](#kurulum-ve-çalıştırma)
4. [Parametreler](#parametreler)
5. [Algoritmalar](#algoritmalar)
   - [A\* Global Planner](#a-global-planner)
   - [DWA Local Planner](#dwa-local-planner)
   - [Obstacle Inflation](#obstacle-inflation)
   - [ToF Obstacle Detection (Bonus)](#tof-obstacle-detection-bonus)
6. [RViz Visualization](#rviz-visualization)
7. [ROS Topics](#ros-topics)
8. [Lab Günü Checklist](#lab-günü-checklist)
9. [Sık Karşılaşılan Hatalar](#sık-karşılaşılan-hatalar)

---

## Genel Bakış

Robot, **A\*** ile başlangıç noktası A'dan hedef B'ye global bir yol üretir. Ardından bu yolu takip ederken **DWA (Dynamic Window Approach)** local planner ile anlık engel kaçınması yapar.

**Zorunlu bonus (Task 5):** Engelin konumu önceden bilinmez. Robot, ön kamerasındaki **ToF (Time-of-Flight)** mesafe sensörü ile engeli çalışma zamanında tespit eder, local map'e ekler ve aynı DWA ile kaçınır.

---

## Proje Yapısı

```
assignment4_ws/
├── Dockerfile                          # DTS container tanımı
├── dt-project.yaml                     # DTS proje metadata
├── requirements.txt                    # Python bağımlılıkları (numpy)
├── launchers/
│   └── default.sh                      # Container başlangıç scripti
└── packages/
    └── path_planner/
        ├── config/
        │   └── params.yaml             # ← TÜM PARAMETRELER BURАДА
        ├── launch/
        │   └── path_planner.launch     # ROS launch dosyası
        ├── nodes/
        │   └── path_planner_node.py    # Ana ROS node (kontrol döngüsü)
        └── src/path_planner/
            ├── a_star.py               # A* implementasyonu
            └── dwa_planner.py          # DWA implementasyonu
```

---

## Kurulum ve Çalıştırma

### 1. Build

```bash
cd assignment4_ws
dts devel build -f
```

> `-f` flag'i cache'i temizler. İlk build ~5 dk sürebilir.

### 2. Çalıştır

```bash
dts devel run
```

Container başlar, ROS launch dosyası çalışır, robot harekete geçer.

### 3. Lab günü parametre değişikliği

Hoca A, B ve (Task 3 için) obstacle koordinatlarını verince:

```bash
# params.yaml'ı aç, şu satırları güncelle:
start_x: <Ax>
start_y: <Ay>
goal_x:  <Bx>
goal_y:  <By>

# Task 3 ise:
use_known_obstacle: true
obstacle_x: <xo>
obstacle_y: <yo>

# Bonus (Task 5) ise:
use_known_obstacle: false   # zaten bu değerde
```

Sonra tekrar `dts devel build -f && dts devel run`.

---

## Parametreler

Tüm parametreler `packages/path_planner/config/params.yaml` içindedir.  
**Kod hiç değişmez**, sadece bu dosya güncellenir.

### Harita

| Parametre | Varsayılan | Açıklama |
|-----------|-----------|----------|
| `map_width` | 1.5 | Harita genişliği (m) |
| `map_height` | 1.5 | Harita yüksekliği (m) |
| `map_resolution` | 0.05 | Hücre boyutu (m/hücre) → 30×30 grid |

> **Not:** Harita boyutları kodda hardcode değildir. Grid boyutu çalışma zamanında `map_height / map_resolution × map_width / map_resolution` formülüyle hesaplanır. Bu üç değeri YAML'dan değiştirmek yeterlidir, kodda hiçbir şey değişmez.

### Start / Goal

| Parametre | Açıklama |
|-----------|----------|
| `start_x`, `start_y` | A noktası (robot başlangıç konumu esas alınır) |
| `goal_x`, `goal_y` | B noktası |

> **Önemli:** Robot fiziksel olarak mat'in sol-alt köşesine (0,0) denk gelecek şekilde konumlandırılmalıdır. Tüm koordinatlar bu noktaya göre (metre cinsinden) girilir.

### Obstacle Modu

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| `use_known_obstacle` | `false` | **Bonus mod** – ToF ile tespit |
| `use_known_obstacle` | `true` | Task 3 – YAML'dan konum |
| `obstacle_x`, `obstacle_y` | - | Yalnızca `true` modunda kullanılır |
| `obstacle_radius` | 0.08 | Engelin fiziksel yarıçapı (m) |

### Robot Geometrisi

| Parametre | Varsayılan | Açıklama |
|-----------|-----------|----------|
| `robot_radius` | 0.10 | Duckiebot yarıçapı (m) |
| `safety_margin` | 0.05 | Ekstra güvenlik payı (m) |
| `wheel_baseline` | 0.102 | Tekerlekler arası mesafe (m) |
| `max_wheel_speed` | 0.40 | wheel_cmd=1.0 → bu hız (m/s) |

### DWA Parametreleri

| Parametre | Varsayılan | Açıklama |
|-----------|-----------|----------|
| `dwa_max_speed` | 0.30 | Maksimum lineer hız (m/s) |
| `dwa_max_omega` | 2.00 | Maksimum açısal hız (rad/s) |
| `dwa_max_accel` | 0.50 | Maksimum ivme (m/s²) |
| `dwa_dt` | 0.10 | Simülasyon adımı (s) |
| `dwa_horizon` | 2.00 | Öngörü ufku (s) |
| `dwa_v_samples` | 10 | Hız örnekleme sayısı |
| `dwa_omega_samples` | 20 | Açısal hız örnekleme sayısı |
| `dwa_dist_to_goal_gain` | 2.0 | Hedefe uzaklık ağırlığı |
| `dwa_path_dist_gain` | 1.5 | Global path'e uzaklık ağırlığı |
| `dwa_obstacle_gain` | 3.0 | Obstacle ceza ağırlığı |
| `dwa_speed_cost_gain` | 0.5 | İleri hız ödül ağırlığı |

### ToF Sensör

| Parametre | Varsayılan | Açıklama |
|-----------|-----------|----------|
| `tof_detection_range` | 0.50 | Bu mesafeye gelen okuma → obstacle var (m) |
| `tof_min_valid_range` | 0.05 | Daha yakın okumalar noise kabul edilir (m) |
| `detected_obstacle_radius` | 0.10 | Tespit edilen obstacle'a atanan yarıçap (m) |
| `tof_merge_dist` | 0.15 | Bu mesafeden yakın iki okuma = aynı obstacle (m) |

---

## Algoritmalar

### A\* Global Planner

**Dosya:** `src/path_planner/a_star.py`

Başlangıçta **engelsiz** bir occupancy grid üzerinde A\* çalışır (ödeve göre: "grid does not contain any obstacles at this stage"). Engel sadece local planner için devreye girer.

- **Grid:** `map_width / resolution × map_height / resolution` → 30×30 hücre
- **Komşuluk:** 8-connected (yatay, dikey ve köşegen hareket)
- **Heuristik:** Octile distance (köşegen hareketler için optimal)

```
octile(a, b) = max(|dx|, |dy|) + (√2 − 1) × min(|dx|, |dy|)
```

- **Maliyet:** Düz hareket = 1.0, köşegen = √2
- **Çıktı:** Dünya koordinatlarında waypoint listesi

### DWA Local Planner

**Dosya:** `src/path_planner/dwa_planner.py`

Her kontrol döngüsünde (10 Hz):

1. **Dynamic Window** hesapla — robot'un mevcut hızından ulaşabileceği `(v, ω)` aralığını belirle:
   ```
   v ∈ [v_current − a_max·dt,  v_current + a_max·dt]  ∩  [v_min, v_max]
   ω ∈ [ω_current − dω_max·dt, ω_current + dω_max·dt] ∩ [−ω_max, ω_max]
   ```

2. **Örnekleme** — `nv × nω = 10 × 20 = 200` aday `(v, ω)` çifti üret

3. **Rollout** — Her çift için unicycle modeli ile `horizon/dt = 20` adım simüle et:
   ```
   x += (v/ω)(sin(θ + ω·dt) − sin(θ))
   y += (v/ω)(cos(θ) − cos(θ + ω·dt))
   θ += ω·dt
   ```

4. **Collision check** — Trajektori inflate edilmiş obstacle içine giriyorsa **elenir**

5. **Scoring** — Kalan trajektoriyi puanla:
   ```
   score = −w_goal · dist(son_nokta, hedef)
           + w_speed · v
           −w_path · min_dist(son_nokta, global_path)
           − Σ w_obs / clearance(trajektori, obstacle)
   ```

6. **En iyi** `(v, ω)` çiftini seç → wheel command'e çevir

### Obstacle Inflation

Obstacle'ın "tehlike bölgesi":
```
inflated_radius = obstacle_radius + robot_radius + safety_margin
                = 0.08 + 0.10 + 0.05 = 0.23 m  (varsayılan)
```

Bu alana giren tüm trajektori örnekleri **reddedilir** (score hesaplanmaz). Ayrıca score fonksiyonundaki clearance terimi bu alanın dışında da yumuşak bir ceza uygular.

### ToF Obstacle Detection (Bonus)

**İlgili bölüm:** `path_planner_node.py → _cb_tof()`

`use_known_obstacle: false` modunda aktif olur.

```
/VEHICLE/front_center_tof_driver_node/range  →  sensor_msgs/Range
```

Her ToF okumada:
1. `tof_min_valid_range < range < tof_detection_range` → obstacle tespit
2. Robot'un anlık pozisyonundan dünya koordinatına çevir:
   ```
   ox = robot_x + range · cos(robot_θ)
   oy = robot_y + range · sin(robot_θ)
   ```
3. Bilinen obstacle'larla `tof_merge_dist` içinde mi? → zaten biliniyor, atla
4. `detected_obstacles` listesine ekle
5. Aynı DWA bu obstacle'ı da hesaba katar

---

## RViz Visualization

Robot ile aynı ağa bağlı bir laptoptan RViz açabilirsin:

```bash
export ROS_MASTER_URI=http://<robot_ip>:11311
export ROS_IP=<laptop_ip>
rviz
```

**Fixed Frame:** `map`

Eklenecek display'ler:

| Topic | Tip | Ne gösterir |
|-------|-----|-------------|
| `/path_planner/global_path` | Path | A\* global yolu (mavi) |
| `/path_planner/map` | Map | Occupancy grid |
| `/path_planner/markers` | MarkerArray | Aşağıdaki tüm görseller |

**MarkerArray içeriği:**

| Namespace | Renk | Açıklama |
|-----------|------|----------|
| `robot` | Beyaz | Robot pozisyonu |
| `sensing` | Sarı şeffaf | ToF algılama alanı |
| `candidates` | Gri / kırmızı | DWA aday trajektori örnekleri |
| `best_traj` | Yeşil | Seçilen en iyi trajektori |
| `obs_body` | Kırmızı / mor | Obstacle gövdesi (kırmızı=bilinen, mor=tespit) |
| `obs_inflate` | Turuncu şeffaf | Inflate edilmiş tehlike bölgesi |
| `goal` | Mavi | Hedef B noktası |

---

## ROS Topics

### Subscribe

| Topic | Tip | Açıklama |
|-------|-----|----------|
| `/{veh}/deadreckoning_node/pose` | `Pose2DStamped` | Robot odometri pozisyonu |
| `/{veh}/front_center_tof_driver_node/range` | `Range` | ToF mesafe ölçümü |

### Publish

| Topic | Tip | Açıklama |
|-------|-----|----------|
| `/{veh}/wheels_driver_node/wheels_cmd` | `WheelsCmdStamped` | Sol/sağ tekerlek komutları |
| `/path_planner/markers` | `MarkerArray` | RViz görselleştirme |
| `/path_planner/global_path` | `Path` | A\* global yolu |
| `/path_planner/map` | `OccupancyGrid` | Harita |

---

## Lab Günü Checklist

**Gitmeden önce:**
- [ ] `params.yaml`'da `start_x/y` ve `goal_x/y` doğru girildi
- [ ] Bonus mod için: `use_known_obstacle: false` (zaten varsayılan)
- [ ] Task 3 için: `use_known_obstacle: true` + `obstacle_x/y` girildi
- [ ] `dts devel build -f` hatasız tamamlandı

**Labda:**
- [ ] Robot mat'in sol-alt köşesine (0,0) konumlandırıldı, robotu açtıktan sonra düz/sabit tutuldu (deadreckoning sıfırlanana kadar)
- [ ] `dts devel run` çalıştırıldı
- [ ] RViz'de global path göründü
- [ ] Robot hedefe ulaştı
- [ ] ToF modunda: robot engele yaklaşırken mor obstacle marker belirdi ve robot kaçındı

---

## Sık Karşılaşılan Hatalar

### `A* failed to find a path!`
Start veya goal hücresi grid sınırlarının dışında. `start_x/y` ve `goal_x/y` değerlerinin `[0, map_width]` ve `[0, map_height]` içinde olduğunu kontrol et.

### Robot hareket etmiyor
`deadreckoning_node/pose` topic'i gelmiyor olabilir. `rostopic echo /{veh}/deadreckoning_node/pose` ile kontrol et. Node ilk pose'u almadan hareket etmez.

### Robot obstacle'dan kaçmıyor (bonus mod)
ToF topic ismini kontrol et: `rostopic list | grep tof`. Robot'un ToF sensörü yüzü tam önüne dönük olmalı — duvara veya zemine bakıyorsa okuma yapmaz.

### `dts devel build` çok uzun sürüyor
Normal, ilk build ~5 dk. Sonraki build'ler cache sayesinde daha hızlı.

### DWA hiç feasible traj bulamazsa
Robot durur (v=0, ω=0). Bu durumda `dwa_obstacle_gain` değerini düşür veya `safety_margin` değerini azalt.
