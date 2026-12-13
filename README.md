# Thiết kế drone S500 và mô phỏng bay bám quỹ đạo trong MuJoCo

> **English summary** — Quadrotor (S500) modelling and trajectory-tracking flight
> simulation in MuJoCo. The whole control stack — attitude estimation, cascaded
> position/attitude PID, motor mixer and trajectory generator — is written in **C**
> against the MuJoCo C API; Python is only used to pull the `mujoco`/`glfw`
> libraries. Sensor noise (gyro, accelerometer, GPS, magnetometer) is injected in
> the C layer with a fixed seed, so every run is reproducible. Result: 3D helix
> tracking (R = 1 m) with **43.5 mm RMSE** under noisy sensors and 3.4 mm final
> error.
> *Group project (3 students): the whole software part — MuJoCo model, cascaded
> PID in C, trajectory generation and result analysis — was implemented by the
> author; the other members wrote the report.*

Đồ án: thiết kế mô hình quadrotor S500, xây dựng bộ điều khiển PID tầng
(cascade) bằng **C** và mô phỏng bay bám quỹ đạo trong **MuJoCo**.

## 1. Giới thiệu

- **Mục tiêu:** dựng mô hình drone 4 cánh trong MuJoCo, thiết kế bộ điều khiển
  phân tầng (vòng trong giữ tư thế, vòng ngoài bám vị trí) và cho drone bay
  bám theo quỹ đạo xoắn ốc 3D.
- **Công cụ:** MuJoCo (động lực học), ngôn ngữ C (toàn bộ thuật toán điều khiển),
  GLFW (cửa sổ 3D tương tác). Python chỉ dùng để lấy thư viện `mujoco` và `glfw`,
  không có mã Python nào tham gia điều khiển.
- **Kết quả:** drone cất cánh, bám quỹ đạo xoắn ốc bán kính 1 m với sai số bám
  trung bình **43,5 mm** (4,35 % bán kính) khi cảm biến có nhiễu; sai số cuối
  quỹ đạo còn **3,4 mm**.

## 2. Yêu cầu hệ thống

| Thành phần | Phiên bản |
|---|---|
| Hệ điều hành | macOS (Apple Silicon) hoặc Linux |
| Trình biên dịch | `cc` / `gcc` |
| Python | 3.13 (chỉ để lấy thư viện) |
| MuJoCo | 3.14.0 |
| GLFW | cài kèm qua `pip install glfw` |

## 3. Cài đặt môi trường

```bash
cd drone
python3 -m venv venv
source venv/bin/activate
pip install mujoco glfw
```

`build.sh` tự tìm header và thư viện trong venv đang kích hoạt, không cần đặt
`MUJOCO_PATH` hay `mjkey.txt`.

## 4. Cấu trúc project

```
drone/
├── models/
│   ├── S500_test.xml        ← mô hình drone dùng để mô phỏng (ρ = 1,225)
│   ├── S500_test_nodrag.xml ← biến thể ρ = 0 dùng cho phép đối chứng lực cản
│   └── S500/                ← mesh 3D (.obj) của thân và 4 cánh
├── src/template/
│   ├── main.c               ← toàn bộ chương trình: đọc cảm biến + nhiễu,
│   │                          ước lượng tư thế, PID tầng, mixer, sinh quỹ đạo
│   ├── build.sh             ← biên dịch main.c + thư viện
│   ├── run.sh               ← build rồi chạy
│   ├── include/             ← header GLFW
│   └── lib/                 ← thư viện MuJoCo/GLFW
├── docs/                    ← tài liệu, checklist, báo cáo
├── data/
│   ├── flight_log.csv       ← log chế độ bám quỹ đạo (có nhiễu)
│   ├── flight_log1.csv      ← log chế độ lái tay + hạ cánh
│   ├── flight_log_ref.csv   ← bản chuẩn của phép đối chứng công thức roll
│   ├── flight_log_buggy.csv ← bản công thức roll không căn
│   ├── flight_log_nodrag.csv← bản mô hình không lực cản
│   ├── flight_log_impulse.csv ← thí nghiệm xung mô-men (kèm vị trí thật)
│   └── figure/              ← hình chương 4 (H4_2…H4_12: png/pdf/fig)
│       ├── untitled.m       ← vẽ H4_2…H4_8
│       ├── untitled2.m      ← vẽ H4_12 (lái tay)
│       └── untitled3.m      ← vẽ H4_9, H4_10, H4_11
├── out/                     ← kết quả tạm
├── venv/                    ← môi trường ảo (không đưa lên Git)
└── README.md
```

## 5. Cách build và chạy

```bash
cd src/template
./run.sh                                   # main.c + models/S500_test.xml
./run.sh ../../models/S500_test.xml        # chỉ định model khác
```

Cửa sổ 3D hiện ra và mô phỏng chạy ngay.

**Điều khiển trong cửa sổ mô phỏng:**

| Phím | Tác dụng |
|---|---|
| `H` | bắt đầu chế độ bám quỹ đạo xoắn ốc, ghi `flight_log.csv` (40 s) |
| `J` | chuyển sang chế độ lái tay, ghi `flight_log1.csv` |
| `W` / `S` | (lái tay) bay lên / hạ xuống |
| `A` / `D` | (lái tay) sang trái / sang phải |
| giữ `S` khi điểm đặt chạm 0,30 m | hạ cánh tự động (0,15 m/s) rồi tắt động cơ |
| `W` sau khi tiếp đất | khởi động lại động cơ, cất cánh |
| `Backspace` | đặt lại mô phỏng (về chế độ chờ) |
| `ESC` | thoát chương trình |

## 6. Quỹ đạo

| Quỹ đạo | Trạng thái |
|---|---|
| Xoắn ốc 3D (helix) | đã cài đặt, dùng trong báo cáo |
| Đường tròn, hình số 8 | có thể thêm bằng cách thay hàm sinh quỹ đạo |

Tham số quỹ đạo (trong `main.c`): bán kính `R = 1.0 m`, tốc độ góc
`w = 1.0 rad/s`, độ cao đầu `h0 = 1.0 m`, tốc độ lên `vz = 0.2 m/s`,
thời lượng `T = 30 s`. Sau khi hết thời lượng, drone tự dừng và giữ vị trí.

## 7. Nhiễu cảm biến

Mô phỏng phun nhiễu Gauss vào **lớp C** (hàm `Sensor_read()` trong `main.c`,
`NOISE_ON = 1`), không dùng thuộc tính `noise=` của XML. Seed cố định
(`88172645`) nên mọi lần chạy cho kết quả lặp lại được.

| Kênh | Độ lệch chuẩn | Ghi chú |
|---|---|---|
| Con quay hồi chuyển | σ = 0,0014 rad/s (≈ 0,08 °/s) | cộng độ trôi tĩnh 0,02–0,03 °/s mỗi trục |
| Gia tốc kế | σ = 0,022 m/s² | |
| Vị trí (GPS/mocap) | σ = 2 mm | |
| Vận tốc | σ = 5 mm/s | |
| Từ kế (yaw) | σ = 0,026° | bộ lọc bù từ kế τ = 15 s |

Đặt `NOISE_ON 0` trong `main.c` để chạy lại với cảm biến lý tưởng.

## 8. Kết quả

| Nội dung | Kết quả (cảm biến có nhiễu) |
|---|---|
| Đáp ứng bước độ cao | vọt lố 2,35 % (24 mm), xác lập 1,98 s, e_xl 9,6 mm |
| Bám xoắn ốc (12–33 s) | **RMSE 3D 43,5 mm**, cực đại 50,3 mm |
| RMSE theo trục x / y / z | 30,4 / 30,8 / 4,6 mm |
| Sai số cuối quỹ đạo | 3,4 mm |
| Sai số ước lượng roll/pitch (bay tròn) | 2,91° rms, cực đại 4,10° |
| Sai số ước lượng yaw | 1,79° rms, cực đại 2,49° |
| Phanh hãm | cực đại 345 mm (t ≈ 33,53 s), độ vượt độ cao 37 mm |
| Kháng xung mô-men 0,15 N·m / 0,1 s | lệch ≈ 0,3° so với nền, dịch ngang 2,4 mm |
| Hạ cánh tự động | tiếp đất ở 0,250 m, ngắt động cơ |

## 9. Dữ liệu và hình ảnh

- Log: `data/flight_log.csv`, `data/flight_log1.csv` và 4 log đối chứng
  (`flight_log_ref/buggy/nodrag/impulse.csv`).
- Hình chương 4: `data/figure/` (H4_2…H4_12, mỗi hình có `.png`, `.pdf`, `.fig`).
- Script vẽ (cùng thư mục `data/figure/`): `untitled.m` (H4_2…H4_8), `untitled2.m` (H4_12),
  `untitled3.m` (H4_9–H4_11). Chạy `cd data/figure` rồi mở script trong MATLAB — script đọc log ở
  thư mục cha (`../flight_log*.csv`) và ghi hình ngay trong thư mục hiện tại.

## 10. Tài liệu tham khảo

- Luukkonen, T. (2011). *Modelling and Control of Quadcopter*. Independent research
  project, Aalto University. — mô hình động lực học và cấu trúc PID tầng.
  (Không phát hành lại file PDF trong repo; xem bản gốc theo tên tài liệu trên.)
- MuJoCo documentation — https://mujoco.readthedocs.io

## 11. Ghi chú về repo

- Không đưa lên repo: `venv/` (620 MB), sản phẩm build (`main`, `MUJOCO_LOG.TXT`),
  file backup (`*.bak`, `main_landing_backup.c`).
- Hình chương 4 và toàn bộ log mô phỏng **được đưa lên repo** để kiểm chứng kết quả.
- Mesh 3D trong `models/S500/` (~38 MB) được giữ lại vì cần để mô phỏng chạy được.

## 12. Tác giả

Đồ án nhóm 3 người. **Toàn bộ phần mềm** — mô hình MuJoCo, bộ điều khiển PID tầng
viết bằng C, sinh quỹ đạo, thu thập và phân tích dữ liệu — do một thành viên thực hiện:

| Thành viên | Phụ trách |
|---|---|
| **Trần Huy Nam** — MSV 2023601587 | phần mềm, mô phỏng, phân tích kết quả |
| 2 thành viên còn lại | nội dung báo cáo |

Giảng viên hướng dẫn: TS. Phạm Tiến Hùng

## 13. Giấy phép

MIT — xem [LICENSE](LICENSE).
