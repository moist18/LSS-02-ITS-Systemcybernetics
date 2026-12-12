# Panduan Tes LiDAR (Livox MID-360) — LSS-02

Panduan end-to-end: cek koneksi LiDAR → install/jalankan driver → jalankan node `sensor livox` → verifikasi backend & frontend.

> Catatan: `ros2 run sensor livox` **bukan** driver LiDAR. Node itu mengubah `/livox/lidar` (`PointCloud2`) menjadi `/robot/lidar` (`Bool`). Sumber data LiDAR adalah `livox_ros_driver2` (di-build terpisah di workspace lain).

---

## 0. Prasyarat

- Semua dijalankan di **Orin** (backend memakai rclpy native, bukan rosbridge).
- ROS 2 Humble terpasang di `/opt/ros/humble`.
- Setiap terminal baru:

```bash
source /opt/ros/humble/setup.bash
cd ~/<path>/LSS_02/main && source install/setup.bash
echo "DOMAIN=$ROS_DOMAIN_ID"    # backend default 0 — samakan di semua terminal
```

---

## 1. Cek LiDAR terhubung (network)

```bash
ip -br link
ip -br addr
ip neigh | grep -E '192\.168|10\.'
sudo dmesg | grep -iE 'eth|link up' | tail
```

Cari IP LiDAR (dari label perangkat / `MID360_config.json` / ARP), lalu:

```bash
ping -c 3 <LIDAR_IP>
ip -s link show <iface_lidar>      # RX packets harus naik
```

Jika belum ada IP: set interface host ke subnet LiDAR (lihat langkah 3).

---

## 2. Install Livox-SDK2 (dependency driver)

```bash
sudo apt update && sudo apt install -y cmake build-essential git
cd ~ && git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir -p build && cd build
cmake .. && make -j$(nproc)
sudo make install && sudo ldconfig
```

Cek:

```bash
ls /usr/local/lib/liblivox_sdk_shared.so
```

---

## 3. Build `livox_ros_driver2` (ROS 2 Humble)

```bash
mkdir -p ~/ws_livox/src && cd ~/ws_livox/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2
source /opt/ros/humble/setup.bash
./build.sh humble
source ~/ws_livox/install/setup.bash
```

Jika error `liblivox_sdk_shared.so`:

```bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib
```

Cek:

```bash
ros2 pkg list | grep livox      # → livox_ros_driver2
```

---

## 4. Set IP host (NIC ke LiDAR)

```bash
ip -br addr                       # cari NIC ke LiDAR, mis. enp3s0
sudo nmcli con add type ethernet ifname enp3s0 con-name livox ip4 192.168.1.50/24
sudo nmcli con up livox
ping -c 3 192.168.1.100           # sesuaikan IP LiDAR
```

MID-360 memakai UDP `56100–56501`. Jika firewall aktif:

```bash
sudo ufw allow 56100:56501/udp
```

---

## 5. Contoh `MID360_config.json`

Edit file bawaan `~/ws_livox/src/livox_ros_driver2/config/MID360_config.json`
(pertahankan struktur file; cukup sesuaikan `host_ip` dan `lidar_configs[].ip`):

```json
{
  "lidar_summary_info": { "lidar_type": 8 },
  "MID360": {
    "lidar_net_info": {
      "cmd_data_port": 56100,
      "push_msg_port": 56200,
      "point_data_port": 56300,
      "imu_data_port": 56400,
      "log_data_port": 56500
    },
    "host_net_info": {
      "cmd_data_ip": "192.168.1.50",
      "cmd_data_port": 56101,
      "push_msg_ip": "192.168.1.50",
      "push_msg_port": 56201,
      "point_data_ip": "192.168.1.50",
      "point_data_port": 56301,
      "imu_data_ip": "192.168.1.50",
      "imu_data_port": 56401,
      "log_data_ip": "",
      "log_data_port": 56501
    }
  },
  "lidar_configs": [
    {
      "ip": "192.168.1.101",
      "pcl_data_type": 1,
      "pattern_mode": 0,
      "extrinsic_parameter": { "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "x": 0, "y": 0, "z": 0 }
    }
  ]
}
```

> **Ganti `192.168.1.50` = IP NIC Orin yang tersambung ke LiDAR** (cek `ip -br addr`),
> dan `192.168.1.101` = IP asli LiDAR (cek `nmap -sn 192.168.1.0/24` / Livox Viewer).
> Bentuk struktur di atas mengikuti driver di `~/ws_livox` (pakai `cmd_data_ip`, bukan `host_ip`).

> **Penting (install vs src):** driver membaca config dari folder **install**, bukan `src`:
> ```bash
> ~/ws_livox/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json
> ```
> Setelah mengedit `src`, sinkronkan (atau rebuild):
> ```bash
> cp ~/ws_livox/src/livox_ros_driver2/config/MID360_config.json \
>    ~/ws_livox/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json
> ```

---

## 6. Jalankan driver → PointCloud2

Gunakan `rviz_MID360_launch.py` (publish `sensor_msgs/PointCloud2`), **bukan** `msg_MID360_launch.py` (custom msg).

> Catatan: di driver ini parameter (`xfer_format`, `publish_freq`, `user_config_path`, dll.)
> **di-hardcode di dalam launch file** dan **bukan** launch argument. Jadi `xfer_format:=0`
> atau `user_config_path:=...` yang ditambahkan ke `ros2 launch` akan **diabaikan**.

**Opsi A — launch bawaan** (membuka RViz, memakai config di folder **install**):

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
```

**Opsi B — tanpa RViz + config dari `src`** (paling fleksibel, `user_config_path` benar-benar dipakai):

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p xfer_format:=0 -p publish_freq:=10.0 -p multi_topic:=0 -p data_src:=0 \
  -p user_config_path:=$HOME/ws_livox/src/livox_ros_driver2/config/MID360_config.json
```

**Prasyarat wajib** sebelum jalan (kalau tidak → `bind failed`):

```bash
# 1) IP NIC yang tersambung ke LiDAR harus sama dengan cmd_data_ip di config
ip -br addr

# 2) LiDAR harus terlihat di subnet
ping -c 3 192.168.1.101
nmap -sn 192.168.1.0/24 2>/dev/null | grep -i livox   # atau arp-scan

# 3) Tidak ada instance driver lain yang menahan port
pgrep -af livox_ros_driver2_node
ss -lunp | grep -E ':(5610[0-9]|5620[0-9]|5630[0-9]|5640[0-9]|5650[0-9])'
```

Verifikasi cloud:

```bash
ros2 topic list | grep livox
ros2 topic info -v /livox/lidar          # type harus sensor_msgs/msg/PointCloud2
ros2 topic hz /livox/lidar               # ~10 Hz
ros2 topic echo /livox/lidar --once --field width
```

### 6.1 Tes point cloud — apakah LiDAR benar-benar berfungsi?

Langkah ini memastikan data mentah LiDAR mengalir **sebelum** menyentuh node konverter/backend.

**1) Cek topik & tipe data**

```bash
ros2 topic list | grep livox
ros2 topic info -v /livox/lidar
```

Yang harus benar:

- `Type: sensor_msgs/msg/PointCloud2`
- `Publisher count: 1` (dari driver)
- `Reliability:` catat nilainya (`RELIABLE` / `BEST_EFFORT`)

Jika tipe `livox_ros_driver2/msg/CustomMsg`, berarti driver publish custom msg —
pakai `rviz_MID360_launch.py` (driver ini sudah `xfer_format=0` = PointCloud2).

**2) Cek aliran data (rate & bandwidth)**

```bash
ros2 topic hz /livox/lidar          # MID-360 ~10 Hz
ros2 topic bw /livox/lidar          # harus > 0 (ratusan KB/s .. MB/s)
```

**3) Cek struktur frame & jumlah titik**

```bash
ros2 topic echo /livox/lidar --once --field header
ros2 topic echo /livox/lidar --once --field fields
ros2 topic echo /livox/lidar --once --field width
ros2 topic echo /livox/lidar --once --field height
ros2 topic echo /livox/lidar --once --field point_step
```

`width × height` = jumlah titik per frame (harus > 0, umumnya ribuan–puluhan ribu).

**4) Baca sampel titik (x/y/z + jarak) via Python**

```bash
python3 - <<'PY'
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

rclpy.init()
node = Node('lidar_probe')
got = {}

def cb(msg):
    if 'msg' in got:
        return
    got['msg'] = msg
    pts = list(pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True))
    arr = np.array(pts, dtype=np.float32) if pts else np.zeros((0, 3), np.float32)
    print(f"frame_id={msg.header.frame_id}  width={msg.width}  height={msg.height}  point_step={msg.point_step}")
    print(f"points={len(arr)}")
    if len(arr):
        rng = np.sqrt(arr[:, 0] ** 2 + arr[:, 1] ** 2)
        print("first5:\n", arr[:5])
        print(f"range min/max = {rng.min():.2f} / {rng.max():.2f} m")
    rclpy.shutdown()

sub = node.create_subscription(PointCloud2, '/livox/lidar', cb, qos_profile_sensor_data)
start = time.time()
while rclpy.ok() and 'msg' not in got and time.time() - start < 5:
    rclpy.spin_once(node, timeout_sec=0.5)
if 'msg' not in got:
    print("Tidak ada data /livox/lidar dalam 5 detik")
    rclpy.shutdown()
PY
```

Harapan: muncul `points > 0`, `first5` berisi koordinat wajar, dan `range min/max` masuk akal (mis. 0.2–40 m).

**5) Cek visual dengan RViz2**

Cara cepat (launch driver dengan RViz):

```bash
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
```

Atau manual:

```bash
ros2 run rviz2 rviz2
```

Lalu:

- `Fixed Frame` → `livox_frame` (atau frame dari `header.frame_id`)
- `Add` → `PointCloud2` → `Topic` → `/livox/lidar`

Harapan: tampak awan titik 360° di sekitar sensor; objek di depan terlihat.

**6) Interpretasi hasil**

| Hasil | Arti | Tindakan |
| --- | --- | --- |
| Topik tidak ada | Driver belum publish / belum connect | Cek log driver, IP/subnet, firewall |
| Topik ada, `hz` = 0 | Driver jalan tapi tak menerima data | Cek `host_ip`, `lidar_configs.ip`, kabel/switch |
| `hz` ~10 tapi `width` = 0 | Frame kosong | Cek `xfer_format`/`pcl_data_type`, coba `pcl_data_type:=1` |
| Titik semua NaN / nol | Format data salah | Pastikan `xfer_format:=0`, `pcl_data_type:=1` |
| RViz kosong tapi `hz` jalan | Fixed Frame/QoS salah | Set `livox_frame`, coba QoS Best Effort |

---

## 7. Jalankan node konverter Bool

```bash
source /opt/ros/humble/setup.bash
cd ~/<path>/LSS_02/main && source install/setup.bash
ros2 run sensor livox
```

Override parameter bila perlu:

```bash
ros2 run sensor livox --ros-args \
  -p livox.min_range:=0.5 -p livox.max_range:=5.0 -p livox.min_point:=10 \
  -p livox.min_angle:=345.0 -p livox.max_angle:=15.0 \
  -p livox.min_height:=-0.5 -p livox.max_height:=0.5
```

Di terminal lain:

```bash
ros2 topic echo /robot/lidar
ros2 topic hz /robot/lidar
```

Halangi sensor di depan → nilai berubah `true`. Nama node: `livox_node`.

---

## 8. Verifikasi backend

```bash
cd ~/<path>/LSS_02/web-control-lss-ITS/backend
./start_backend.sh
```

Log harus menampilkan `ROS 2 Node 'usv_web_gateway' initialized` (bukan `SIMULATION`).

```bash
curl -s localhost:8000/api/telemetry/lidar | python3 -m json.tool
curl -s localhost:8000/api/telemetry/topics | python3 -m json.tool
curl -s -o /tmp/lidar.mjpeg --max-time 3 localhost:8000/api/telemetry/lidar/stream
ls -l /tmp/lidar.mjpeg && file /tmp/lidar.mjpeg
```

Harapan:

- `stream_active: true`
- `fps` ≈ 10
- `point_count > 0`
- `/tmp/lidar.mjpeg` berisi data JPEG

---

## 9. Verifikasi frontend

```bash
cd ~/<path>/LSS_02/web-control-lss-ITS
npm run dev
```

Buka `http://<IP-Orin>:3000` → tab **LiDAR 3D** → tampil bird's-eye view + `PTS / MIN / MAX`.

---

## 10. Troubleshooting

| Gejala | Kemungkinan penyebab | Solusi |
| --- | --- | --- |
| Log driver: `bind failed` lalu `Init lds lidar fail!` | `cmd_data_ip`/`host_ip` di config **tidak ada di NIC mana pun**, atau port sudah dipakai instance lain | Isi IP dengan IP NIC yang tersambung ke LiDAR (`ip -br addr`), sinkronkan config **install**, matikan driver lain (`pkill -f livox_ros_driver2_node`) |
| `/livox/lidar` 0 Hz | IP/subnet host salah, firewall UDP, config tidak cocok | Cek `host_ip` & `lidar_configs.ip`, ping LiDAR, buka UDP 56100–56501 |
| Ada cloud, `/robot/lidar` tak pernah `true` | QoS mismatch (driver best-effort vs node reliable) atau filter terlalu ketat | Cek `ros2 topic info -v /livox/lidar`; longgarkan `min_range/max_range/min_angle/min_height` |
| `telemetry.lidar` nol semua | Backend di mesin/`ROS_DOMAIN_ID` berbeda, atau mode simulasi | Jalankan backend di Orin, samakan `ROS_DOMAIN_ID` (default 0) |
| Stream 0 byte | Belum ada frame ter-render | Cek `ros2 topic hz /livox/lidar` dan log backend |
| `liblivox_sdk_shared.so` tidak ditemukan | `LD_LIBRARY_PATH` belum diset | `export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib` |

---

## 11. Ringkasan command (4 terminal)

```bash
# Terminal 1 — driver LiDAR (config dari src, tanpa RViz)
source /opt/ros/humble/setup.bash && source ~/ws_livox/install/setup.bash
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p xfer_format:=0 -p publish_freq:=10.0 -p multi_topic:=0 -p data_src:=0 \
  -p user_config_path:=$HOME/ws_livox/src/livox_ros_driver2/config/MID360_config.json

# Terminal 2 — konverter Bool
source /opt/ros/humble/setup.bash
cd ~/<path>/LSS_02/main && source install/setup.bash
ros2 run sensor livox

# Terminal 3 — backend
cd ~/<path>/LSS_02/web-control-lss-ITS/backend && ./start_backend.sh

# Terminal 4 — frontend
cd ~/<path>/LSS_02/web-control-lss-ITS && npm run dev
```
