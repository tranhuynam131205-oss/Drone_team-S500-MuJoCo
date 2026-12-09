# Thiết kế drone S500 và mô phỏng bay bám quỹ đạo trong MuJoCo

> **English summary** — Quadrotor (S500) modelling and trajectory-tracking flight
> simulation in MuJoCo. The whole control stack — attitude estimation, cascaded
> position/attitude PID, motor mixer and trajectory generator — is written in **C**
> against the MuJoCo C API; Python is only used to pull the `mujoco`/`glfw`
> libraries. Result: stable 3D helix tracking (R = 1 m) with **39 mm RMSE** and
> 4.5 mm final error.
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
- **Kết quả:** drone cất cánh, bám quỹ đạo xoắn ốc bán kính 1 m, sai số bám
  trung bình khoảng **39 mm** (3.9 % bán kính).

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
│   ├── S500_test.xml        ← mô hình drone dùng để mô phỏng
│   └── S500/                ← mesh 3D (.obj) của thân và 4 cánh
├── src/template/
│   ├── main.c               ← toàn bộ chương trình: đọc cảm biến, ước lượng
│   │                          tư thế, PID tầng, mixer, sinh quỹ đạo
│   ├── build.sh             ← biên dịch main.c + thư viện
│   ├── run.sh               ← build rồi chạy
│   ├── include/             ← header GLFW
│   └── lib/                 ← thư viện MuJoCo/GLFW
├── docs/                    ← tài liệu, checklist, báo cáo
├── data/                    ← dữ liệu vào
├── out/                     ← kết quả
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
| `W` / `S` | bay lên / hạ xuống |
| `A` / `D` | sang trái / sang phải |
| `Backspace` | đặt lại mô phỏng |

## 6. Quỹ đạo

| Quỹ đạo | Trạng thái |
|---|---|
| Xoắn ốc 3D (helix) | đã cài đặt, dùng trong báo cáo |
| Đường tròn, hình số 8 | có thể thêm bằng cách thay hàm sinh quỹ đạo |

Tham số quỹ đạo (trong `main.c`): bán kính `R = 1.0 m`, tốc độ góc
`w = 1.0 rad/s`, độ cao đầu `h0 = 1.0 m`, tốc độ lên `vz = 0.2 m/s`,
thời lượng `T = 30 s`. Sau khi hết thời lượng, drone tự dừng và giữ vị trí.

## 7. Kết quả

| Nội dung | Kết quả |
|---|---|
| Sai số ước lượng góc | < 0.6° |
| Đáp ứng bước độ cao | vọt lố 2.0 %, xác lập 1.19 s |
| Bám xoắn ốc (bay ổn định) | RMSE 39 mm, max 41 mm |
| Sai số cuối quỹ đạo | 4.5 mm |

Dữ liệu và đồ thị: `data/` (`flight_log.csv`, `flight_log1.csv`,
`Real_Helix_3D.png`, `Real_Helix_Error.png`).

## 8. Tài liệu tham khảo

- Luukkonen, T. (2011). *Modelling and Control of Quadcopter*. Independent research
  project, Aalto University. — mô hình động lực học và cấu trúc PID tầng.
  (Không phát hành lại file PDF trong repo; xem bản gốc theo tên tài liệu trên.)
- MuJoCo documentation — https://mujoco.readthedocs.io

## 9. Ghi chú về repo

- Không đưa lên repo: `venv/` (620 MB), sản phẩm build (`main`, `MUJOCO_LOG.TXT`),
  file backup (`*.bak`, `main_landing_backup.c`), hình của báo cáo (`data/fig_chuong4/`).
- Mesh 3D trong `models/S500/` (~38 MB) được giữ lại vì cần để mô phỏng chạy được.

## 10. Tác giả

Đồ án nhóm 3 người. **Toàn bộ phần mềm** — mô hình MuJoCo, bộ điều khiển PID tầng
viết bằng C, sinh quỹ đạo, thu thập và phân tích dữ liệu — do một thành viên thực hiện:

| Thành viên | Phụ trách |
|---|---|
| **Trần Huy Nam** — MSV 2023601587 | phần mềm, mô phỏng, phân tích kết quả |
| 2 thành viên còn lại | nội dung báo cáo |

Giảng viên hướng dẫn: ThS. Phạm Tiến Hùng

## 11. Giấy phép

MIT — xem [LICENSE](LICENSE).
