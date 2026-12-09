# CHECKLIST ĐỒ ÁN — THIẾT KẾ & MÔ PHỎNG DRONE S500 BÁM QUỸ ĐẠO (MuJoCo)

**Cập nhật lần cuối:** 23/10/2025
**File làm việc thực tế:** `src/template/main.c`
> ⚠️ Ghi chú: checklist gốc ghi `main_7.c` nhưng file thực tế đang dùng là **`main.c`** (505 dòng).

---

## TỔNG QUAN TIẾN ĐỘ

| Giai đoạn | Nội dung | Trạng thái |
|---|---|---|
| **1** | Mô hình vật lý & hệ thống cảm biến | ✅ **100%** |
| **2** | Bộ điều khiển bay phân tầng (Cascaded PID) | ✅ **100%** |
| **3** | Tay cầm điều khiển từ xa | ✅ **100%** |
| **4** | Bám quỹ đạo (mục tiêu chính) | ⬜ **0%** |
| **5** | Xuất dữ liệu & đánh giá kết quả | ⬜ **0%** |

**Tổng tiến độ ước tính: ~60%**

---

## GIAI ĐOẠN 1 — Mô hình vật lý & Hệ thống cảm biến ✅ 100%

- [x] Khởi tạo mô hình MuJoCo: nạp `S500_test.xml`, ánh xạ ID khung thân `Drone` và 4 cánh quạt `Canh_1 → Canh_4`.
- [x] Đọc cảm biến thời gian thực:
  - [x] Vị trí & vận tốc dài từ GPS (`gps_pos`, `gps_vel`).
  - [x] Vận tốc góc & gia tốc từ IMU 6 trục (`imu_gyro`, `imu_accel`).
- [x] Mô hình hóa lực & mô-men 4 cánh quạt:
  - [x] Lực nâng `F_i = Kf·ω_i²` với `Kf = 2.2e-5`.
  - [x] Mô-men cản khí động `M_i = -dir·Km·F_i` với `Km = 1.5e-2`.
- [x] Sửa đúng chiều quay cặp cánh chéo: `Canh_1,2` cùng chiều; `Canh_3,4` ngược chiều (`dir = (i<2) ? -1 : +1`).
- [x] Chuyển lực/mô-men từ **Body Frame → World Frame** qua `R_drone_in_world` (`mju_mulMatVec3`) và nạp vào `d->xfrc_applied`.
- [x] Ước lượng góc tư thế 3D (Roll, Pitch, Yaw) bằng động học Euler 3D chuẩn (`d_roll`, `d_pitch`, `d_yaw`) → triệt tiêu lỗi trôi/lệch pha khi vừa nghiêng vừa xoay mũi.

---

## GIAI ĐOẠN 2 — Bộ điều khiển bay phân tầng (Cascaded PID) ✅ 100%

- [x] **Điều khiển độ cao (trục Z):**
  - [x] Khử Derivative Kick bằng cách tách `-Kd_z·vz_now` ra khỏi PID vị trí (`Kd_z = 3.0`).
  - [x] Bù hao hụt lực nâng khi nghiêng:
    `F_thrust = ((m_body + 4·m_prop)·g + u_z) / (4·cos(Roll_cf)·cos(Pitch_cf))`
- [x] **Vòng trong (ổn định góc Roll, Pitch, Yaw):**
  - [x] PD bám góc mục tiêu (`Roll_set`, `Pitch_set`, `Yaw_target_rad`).
  - [x] Kẹp `u_yaw ∈ [-1.0, 1.0]` tránh bão hòa lực nâng gây rơi khi xoay nhanh.
- [x] **Vòng ngoài (giữ vị trí X, Y):**
  - [x] Tính lực kéo về `(x_target, y_target)` trên hệ Mặt đất (`fx_world`, `fy_world`).
  - [x] Chiếu lực Mặt đất → Thân theo `Yaw_cf`:
    `f_forward = fx·cos(Yaw) + fy·sin(Yaw)`
    `f_left = -fx·sin(Yaw) + fy·cos(Yaw)`
  - [x] Tinh chỉnh hệ số: `Kp_roll = 4.0`, `Kd_roll = 0.8`, `Kd_xy = 0.6` → drone xoay tròn đứng im không lắc.

---

## GIAI ĐOẠN 3 — Tay cầm điều khiển từ xa ✅ 100% (đã gỡ khỏi dự án)

> Đã xoá `controller.html`, `bridge_server.py`, toàn bộ mã UDP/RC trong `main.c` và `run.sh`.
> Điều khiển tay hiện dùng phím **W/A/S/D** ngay trong cửa sổ mô phỏng.

- [x] **Giao diện Web Joystick (`controller.html`):** 2 cần Mode 2 + cần camera + telemetry (ALT, VZ, VH).
- [x] **Server cầu nối (`bridge_server.py`):** WebSocket (9000) ↔ UDP MuJoCo (9001, 9002).
- [x] **Cần Trái — Độ cao (`rc_throttle`) & Xoay mũi (`rc_yaw`):**
  - [x] Tăng/giảm độ cao mượt theo vận tốc climb.
  - [x] Cộng/trừ bước nhỏ vào `Yaw_target`, nhả tay phanh góc ngay.
- [x] **Cần Giữa — Camera (`rc_camX`, `rc_camY`):** bám tâm drone (`cam.lookat`) + xoay góc nhìn.
- [x] **Cần Phải — Tiến/Lùi/Trái/Phải (`rc_pitch`, `rc_roll`):** *(đã code xong — cần test thực tế)*
  - [x] Cộng bước nhỏ vào `(x_target, y_target)` chiếu theo `Yaw_cf`.
  - [x] **Đã sửa lỗi hướng trục:** mũi drone S500 thực tế là **-Y** (không phải +X) → `gạt lên = tiến (-Y)`, `gạt phải = +X`.
  - [x] Kiểm tra độ mượt khi bay ngang & phanh đứng im khi nhả cần phải *(test bằng mô phỏng headless).*
    - **Kết quả test:** bước `0.003` (dịch 1.5 m/s) → drone trễ 1.15 m, phanh 3.3 s (chậm). **Đã hạ bước về `0.001`** (dịch 0.5 m/s) → trễ 0.31 m, phanh 1.0 s, không dao động (mượt).

---

## GIAI ĐOẠN 4 — Mô phỏng bay bám quỹ đạo ⬜ 0% (MỤC TIÊU CHÍNH)

- [ ] Thiết kế hàm phát quỹ đạo mẫu theo thời gian `t`:
  - [ ] **Quỹ đạo 1 — Đường tròn:** `x=R·cos(ωt)`, `y=R·sin(ωt)`, `z=h₀`.
  - [ ] **Quỹ đạo 2 — Hình số 8 (Lemniscate):** `x=R·sin(ωt)`, `y=R·sin(ωt)·cos(ωt)`, `z=h₀`.
  - [ ] **Quỹ đạo 3 — Xoắn ốc 3D (Helix):** vòng tròn + `z=h₀+v_z·t`.
- [ ] Cơ chế chuyển chế độ bay:
  - [ ] Phím chọn **Manual RC ↔ Auto Trajectory**.
- [ ] Hiển thị trực quan quỹ đạo 3D trên MuJoCo:
  - [ ] Vẽ marker điểm đích di động.
  - [ ] Vẽ đường quỹ đạo lý thuyết/thực tế trong không gian 3D (để quay video báo cáo).

---

## GIAI ĐOẠN 5 — Xuất dữ liệu & Đánh giá kết quả ⬜ 0%

- [ ] Ghi dữ liệu bay ra `flight_log.csv`: `t, x_target, x_now, y_target, y_now, z_target, z_now, yaw_target, yaw_now`.
- [ ] Vẽ đồ thị phục vụ báo cáo/slide:
  - [ ] Quỹ đạo 3D và 2D (X-Y) so sánh đường đặt vs đường thực tế.
  - [ ] Đáp ứng thời gian `x(t), y(t), z(t), ψ(t)`.
  - [ ] Sai số bám `e_x(t), e_y(t), e_z(t)`.

---

## GHI CHÚ THÔNG SỐ THỰC TẾ TRONG CODE

| Thông số | Giá trị trong `main.c` |
|---|---|
| `Kf` | `2.2e-5` |
| `Km` | `1.5e-2` |
| Khối lượng | `1.416 + 4×0.011 = 1.46 kg` |
| `Kd_z` | `3.0` |
| `pid_z` | Kp=4, Ki=0.5 |
| `Kp_roll / Kd_roll` | `4.0 / 0.8` |
| `Kp_pitch / Kd_pitch` | `4.0 / 0.8` |
| `Kp_yaw / Kd_yaw` | `3.0 / 1.2` |
| `Kd_xy` | `0.6` |
| `pid_x / pid_y` | Kp=0.8, Ki=0, Kd=0 *(checklist ghi Kp_xy=0.25 — code hiện 0.8)* |
| `max_tilt` | `0.25 rad` |
| `u_yaw` clamp | `±1.0` |
| Bước cần phải | `0.001`/bước vật lý (≈0.5 m/s) |
| Cổng | WebSocket 9000, UDP 9001/9002 |

---

## VIỆC TIẾP THEO (đề xuất)

1. **Test cần phải** (GĐ3): gạt lên → tiến, gạt phải → sang phải, nhả → đứng im.
2. **GĐ4**: thêm hàm quỹ đạo + phím chuyển mode + vẽ marker/đường quỹ đạo.
3. **GĐ5**: ghi CSV + script Python vẽ đồ thị (matplotlib).
