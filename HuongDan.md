# Tài Liệu Hướng Dẫn Cấu Trúc Workspace & Quy Trình Phát Triển (ROS 2 Jazzy + Gazebo Harmonic)

Tài liệu này mô tả chi tiết chức năng của từng thư mục, từng file cấu hình và luồng dữ liệu trong workspace **`~/Son_Data/Workspace/Formation_Control_ws`**, giúp bạn xác định chính xác vị trí cần chỉnh sửa khi phát triển luật điều khiển đội hình, thay đổi thông số phần cứng ảo hoặc thu thập số liệu thực nghiệm.

---

## 1. Tổng Quan Kiến Trúc Workspace

Workspace được tổ chức theo mô hình 3 gói tiêu chuẩn của ROS 2 (**Control – Simulation – Bringup**), tách biệt hoàn toàn giữa **lõi thuật toán điều khiển** và **môi trường mô phỏng vật lý**:

```text
~/Son_Data/Workspace/Formation_Control_ws/
├── data/                                       # Lưu file ghi dữ liệu (ros2 bag), CSV & đồ thị báo cáo
└── src/
    ├── amr_formation_control/                  # [GÓI 1] Thuật toán điều khiển & Bộ quan sát hình học
    │   ├── amr_formation_control/
    │   │   ├── __init__.py
    │   │   ├── formation_node.py               # File chính để viết luật điều khiển đội hình
    │   │   └── formation_observer.py           # Tính toán 4 cạnh, 2 đường chéo, xuất Marker & TF
    │   ├── package.xml
    │   └── setup.py
    │
    ├── amr_formation_sim/                      # [GÓI 2] Môi trường vật lý Gazebo Harmonic
    │   ├── config/
    │   │   └── gz_bridge.yaml                  # Cầu nối ánh xạ topic giữa Gazebo và ROS 2
    │   ├── launch/
    │   │   └── spawn_sim.launch.py             # Khởi chạy Gazebo, spawn 4 xe & bật cầu nối
    │   ├── models/
    │   │   └── amr_bot.sdf                     # Mô hình vật lý & cảm biến của 1 robot vi sai
    │   ├── worlds/
    │   │   └── empty_arena.sdf                 # Môi trường sa bàn, vật lý & engine đồ họa
    │   ├── package.xml
    │   └── setup.py
    │
    └── amr_formation_bringup/                  # [GÓI 3] Khởi chạy tổng hợp & Cấu hình giao diện
        ├── config/
        │   └── plotjuggler_layout.xml          # Bố cục đồ thị 4 cạnh & 2 đường chéo trên PlotJuggler
        ├── launch/
        │   └── sim_bringup.launch.py           # Lệnh khởi chạy toàn bộ hệ thống (Gazebo + Observer + RViz2)
        ├── rviz/
        │   └── formation_view.rviz             # Cấu hình khung nhìn & các lớp hiển thị trên RViz2
        ├── package.xml
        └── setup.py
```

---

## 2. Chi Tiết Chức Năng Từng Gói & File Quan Trọng

### Gói 1: `amr_formation_control` (Nơi viết code thuật toán)
Gói này hoàn toàn độc lập với Gazebo. Sau này khi chuyển sang chạy trên 4 xe vật lý thật, bạn có thể dùng lại nguyên vẹn gói này.

* **`amr_formation_control/formation_node.py`** *(File bạn sẽ chỉnh sửa thường xuyên nhất)*
  * **Chức năng:** Node trung tâm thực thi luật điều khiển đội hình (Leader-Follower, Virtual Structure, Consensus,...).
  * **Đầu vào có sẵn:** Tự động nhận tọa độ toàn cục $(x, y, \theta)$ của 4 xe từ `/robot1/odom` đến `/robot4/odom` và lưu vào dictionary `self.poses['robotX']`.
  * **Đầu ra có sẵn:** Xuất lệnh vận tốc tuyến tính $v$ (`linear.x`) và vận tốc góc $\omega$ (`angular.z`) qua `self.cmd_pubs['robotX']` lên topic `/robotX/cmd_vel` ở tần số $20\text{ Hz}$ (`0.05s`).
  * **Khi nào vào sửa:** Khi bạn viết công thức bộ điều khiển, thêm bộ lọc nhiễu, thêm thuật toán tránh vật cản từ `/robotX/scan` hoặc giới hạn bão hòa vận tốc $(v_{\max}, \omega_{\max})$.

* **`amr_formation_control/formation_observer.py`** *(Bộ đo lường & trực quan hóa)*
  * **Chức năng:** Đóng vai trò như thước đo khách quan bên ngoài (không can thiệp vào điều khiển):
    1. Phát cây tọa độ `TF` (`world` $\rightarrow$ `robotX/base_link` $\rightarrow$ `robotX/lidar_link/lidar`) để RViz2 hiển thị đồng bộ tia quét LiDAR của cả 4 xe.
    2. Tính độ dài **4 cạnh bao** và **2 đường chéo** của tứ giác tạo bởi 4 xe, xuất ra topic `/formation/geometry_metrics`.
    3. Xuất khối hình học trực quan (vòng thân xe, mũi tên hướng, cạnh xanh lá, đường chéo cam, tâm đỏ) lên topic `/formation/markers`.
  * **Khi nào vào sửa:** Khi bạn muốn vẽ thêm **vị trí mục tiêu ảo (Desired Slots)** hoặc **vector sai số** của từng xe lên RViz2 để dễ quan sát quá trình hội tụ.

* **`setup.py`**
  * **Chức năng:** Khai báo tên lệnh chạy (`console_scripts`) cho các node Python.
  * **Khi nào vào sửa:** Khi bạn tạo thêm một file thuật toán mới (ví dụ `virtual_structure_node.py`) và muốn chạy được bằng lệnh `ros2 run amr_formation_control ...`. *(Lưu ý: Sau khi sửa `setup.py` bắt buộc phải chạy lại `colcon build --symlink-install`)*.

---

### Gói 2: `amr_formation_sim` (Cấu hình phần cứng ảo & Sa bàn)
Gói này đóng vai trò mô phỏng phần cứng robot và môi trường vật lý.

* **`models/amr_bot.sdf`**
  * **Chức năng:** Định nghĩa kích thước cơ khí, khối lượng, quán tính, cảm biến và plugin truyền động của 1 robot:
    * Thân xe đường kính $110\text{ mm}$, trục 2 bánh $92.5\text{ mm}$, đường kính bánh $46.1\text{ mm}$.
    * Cụm LiDAR đồng tâm kích thước $60\text{ mm} \times 17.5\text{ mm}$, góc quét $360^\circ$, tần số $10\text{ Hz}$.
    * Plugin `DiffDrive` nhận `/cmd_vel` và xuất odometry bánh xe riêng sang `wheel_odom`.
    * Plugin `OdometryPublisher` xuất tọa độ chuẩn toàn cục `world` sang `odometry`.
  * **Khi nào vào sửa:** Khi muốn thêm nhiễu cảm biến (Gaussian noise) vào LiDAR/Odometry, giới hạn gia tốc tối đa của động cơ, hoặc thay đổi thông số vật lý của xe.

* **`worlds/empty_arena.sdf`**
  * **Chức năng:** Định nghĩa mặt phẳng sàn, ánh sáng, bước thời gian vật lý (`1ms`) và nạp plugin đồ họa `ogre2` cho GPU RTX 3050.
  * **Khi nào vào sửa:** Khi bạn muốn dựng thêm tường bao sa bàn (ví dụ khung $1.12 \times 1.12\text{ m}$) hoặc đặt thêm các trụ vật cản tĩnh/động để thử nghiệm thuật toán tránh va chạm.

* **`config/gz_bridge.yaml`**
  * **Chức năng:** Bảng ánh xạ tên topic và kiểu dữ liệu giữa Gazebo (`gz.msgs.*`) và ROS 2 (`geometry_msgs`, `nav_msgs`, `sensor_msgs`).
  * **Khi nào vào sửa:** Khi bạn gắn thêm cảm biến mới (ví dụ IMU hoặc Camera) vào file `amr_bot.sdf` và muốn đưa dữ liệu đó sang ROS 2, hoặc khi tăng số lượng robot lên 5–6 xe.

* **`launch/spawn_sim.launch.py`**
  * **Chức năng:** Khởi động Gazebo Harmonic, thả tuần tự 4 xe cách nhau $0.2\text{ s}$ theo tọa độ khởi tạo ban đầu và bật cầu nối `ros_gz_bridge`.
  * **Khi nào vào sửa:** Khi bạn muốn thay đổi **tọa độ xuất phát ban đầu** hoặc **góc hướng ban đầu (`-Y`)** của 4 xe trên sa bàn.

---

### Gói 3: `amr_formation_bringup` (Khởi chạy tổng hợp & Giao diện)

* **`launch/sim_bringup.launch.py`**
  * **Chức năng:** File khởi chạy tổng hợp giúp mở đồng thời Gazebo, node `formation_observer` và cửa sổ `RViz2` chỉ bằng 1 lệnh duy nhất. Hỗ trợ tham số `gui:=false` để chạy ngầm Gazebo.
* **`rviz/formation_view.rviz`**
  * **Chức năng:** Lưu sẵn cấu hình giao diện RViz2 (góc nhìn từ trên xuống, màu sắc tia LiDAR của 4 xe, hiển thị khung hình học). Nếu bạn chỉnh lại góc nhìn hoặc thêm lớp hiển thị trên RViz2 và nhấn `Ctrl + S`, cấu hình sẽ lưu thẳng vào file nguồn này (nhờ cơ chế `--symlink-install`).
* **`config/plotjuggler_layout.xml`**
  * **Chức năng:** Lưu sẵn 2 khung đồ thị chia đôi màn hình (trên: **4 cạnh bao**, dưới: **2 đường chéo**) cho phần mềm PlotJuggler.

---

## 3. Bảng Tra Cứu Nhanh: Muốn Sửa Gì Thì Mở File Nào?

| Mục đích công việc | File cần mở để chỉnh sửa | Có cần `colcon build` lại không? |
| :--- | :--- | :--- |
| Viết / sửa luật điều khiển đội hình | `amr_formation_control/amr_formation_control/formation_node.py` | **Không** (chạy lại node là nhận code mới) |
| Thêm node thuật toán mới | Tạo file `.py` mới + khai báo trong `amr_formation_control/setup.py` | **Có** (`colcon build --symlink-install`) |
| Đổi tọa độ / hình dạng đội hình lúc mới spawn | `amr_formation_sim/launch/spawn_sim.launch.py` | **Không** |
| Thêm vật cản / tường bao vào sa bàn | `amr_formation_sim/worlds/empty_arena.sdf` | **Không** |
| Sửa thông số LiDAR, gia tốc xe, nhiễu cảm biến | `amr_formation_sim/models/amr_bot.sdf` | **Không** |
| Vẽ thêm vector sai số / điểm mục tiêu trên RViz2 | `amr_formation_control/amr_formation_control/formation_observer.py` | **Không** |

---

## 4. Sơ Đồ Luồng Dữ Liệu Hệ Thống (ROS 2 Topics)

```text
[Gazebo Harmonic] 
   ├── /robot1..4/odom  ──(Odometry)──► [formation_node.py] ──► /robot1..4/cmd_vel (Twist) ──► [Gazebo]
   │         │
   │         └────────────────────────► [formation_observer.py] ──► /tf & /formation/markers ──► [RViz2]
   │                                           │
   │                                           └──────────────────► /formation/geometry_metrics ──► [PlotJuggler / Rosbag]
   └── /robot1..4/scan ──(LaserScan)──► [RViz2] & [formation_node.py]
```

---

## 5. Quy Trình Các Lệnh Vận Hành Hàng Ngày

Luôn nạp biến môi trường của workspace ở mỗi cửa sổ Terminal mới (hoặc thêm dòng `source ~/Son_Data/Workspace/Formation_Control_ws/install/setup.bash` vào cuối file `~/.bashrc` để tự động nạp):

1. **Khởi chạy môi trường mô phỏng + trực quan hóa RViz2:**
   * Chế độ đầy đủ (hiện cả cửa sổ 3D Gazebo và RViz2):
     ```bash
     ros2 launch amr_formation_bringup sim_bringup.launch.py
     ```
   * Chế độ nhẹ tối ưu hiệu năng (chạy Gazebo ngầm dưới nền, chỉ mở RViz2):
     ```bash
     ros2 launch amr_formation_bringup sim_bringup.launch.py gui:=false
     ```

2. **Chạy node thuật toán điều khiển đội hình của bạn:**
   ```bash
   ros2 run amr_formation_control formation_node
   ```

3. **Lái thử nghiệm xe dẫn đầu (`robot1`) bằng bàn phím (khi test Leader-Follower):**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/robot1/cmd_vel
   ```

4. **Ghi dữ liệu thực nghiệm & Phân tích đồ thị định lượng:**
   * Ghi dữ liệu vào thư mục `data/`:
     ```bash
     cd ~/Son_Data/Workspace/Formation_Control_ws/data
     ros2 bag record -o lan_chay_1 /formation/geometry_metrics /robot1/odom /robot2/odom /robot3/odom /robot4/odom
     ```
   * Mở PlotJuggler để xem đồ thị trực tiếp hoặc mở lại file bag đã ghi:
     ```bash
     ros2 run plotjuggler plotjuggler
     ```
     *(Trong PlotJuggler, chọn **File $\rightarrow$ Load Layout** và trỏ tới `~/Son_Data/Workspace/Formation_Control_ws/src/amr_formation_bringup/config/plotjuggler_layout.xml` để nạp ngay khung đồ thị 4 cạnh và 2 đường chéo).*