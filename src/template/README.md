> **Ghi chú cho dự án này:** tài liệu dưới đây là hướng dẫn dựng template MuJoCo + C + GLFW.
> Dự án Drone S500 dùng `run.sh` với model mặc định `../../models/S500_test.xml`, còn `main.c`
> đã chứa toàn bộ bộ điều khiển (bộ lọc bù, PID tầng, mixer, sinh quỹ đạo, nhiễu cảm biến).
> Xem README chính ở thư mục `drone/` để biết kết quả và cấu trúc dữ liệu.

# Template MuJoCo + C + GLFW — tự mở cửa sổ 3D, không cần Python

Hướng dẫn dựng lại một project **C** tối giản chạy **MuJoCo** và **tự mở cửa sổ 3D**
bằng GLFW. Toàn bộ logic điều khiển nằm trong C; Python chỉ dùng để **lấy thư viện**,
không phải viết code Python.

---

## Yêu cầu

| Thứ | Ghi chú |
|---|---|
| Trình biên dịch C | `cc` (macOS) hoặc `gcc` (Linux) |
| Python 3 + gói `mujoco` | `pip install mujoco` — để lấy header + thư viện C |
| Gói `glfw` cho Python | thường cài kèm `mujoco`; nếu thiếu thì `pip install glfw` |
| Hệ điều hành | macOS / Linux — script tự nhận diện |

> Nên tạo virtualenv rồi cài trong đó, và **kích hoạt venv trước khi build**:
>
> ```bash
> python3 -m venv venv
> source venv/bin/activate          # Windows: venv\Scripts\activate
> pip install mujoco glfw
> ```

Kiểm tra nhanh đã sẵn sàng chưa:

```bash
cc --version
python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
python3 -c "import glfw,  os; print(os.path.dirname(glfw.__file__))"
```

Hai lệnh cuối phải in ra **đường dẫn thư mục**. Mỗi máy một khác — đó chính là lý do
script bên dưới **tự dò** chứ không ghi cứng đường dẫn.

---

## Cấu trúc thư mục

```
project/
├── main.c                    # code C chính
├── build.sh                  # biên dịch
├── run.sh                    # biên dịch + chạy
├── model.xml                 # model MuJoCo của bạn
└── include/GLFW/glfw3.h      # header GLFW (tải 1 lần)
```

Thư mục `lib/` sẽ được `build.sh` tự tạo khi chạy (chỉ cần trên macOS).

---

## Bước 1 — Tạo thư mục và tải header GLFW

```bash
mkdir -p include/GLFW
curl -L -o include/GLFW/glfw3.h \
  https://raw.githubusercontent.com/glfw/glfw/3.4/include/GLFW/glfw3.h
```

Kiểm tra: `wc -l include/GLFW/glfw3.h` → khoảng **6500** dòng.

> **Vì sao phải tải header?** Gói `glfw` của Python có sẵn **thư viện** (`.dylib`/`.so`)
> nhưng **không kèm file khai báo** `glfw3.h` mà trình biên dịch C cần.

---

## Bước 2 — Tạo `main.c`

> Đây là **khung gốc**: cửa sổ 3D mở được, nhưng chưa có logic điều khiển.
> Muốn vật thể chuyển động thì thêm code vào chỗ `TODO` trong vòng lặp.

```c
/* main.c - MuJoCo + GLFW template (C)
   Mo cua so 3D cua chinh chuong trinh, khong can Python.
   Build: xem build.sh / run.sh */
#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* MuJoCo data structures */
mjModel*   m = NULL;
mjData*    d = NULL;
mjvCamera  cam;
mjvOption  opt;
mjvScene   scn;
mjrContext con;

/* mouse interaction */
int    button_left = 0, button_middle = 0, button_right = 0;
double lastx = 0, lasty = 0;

/* keyboard callback */
void keyboard(GLFWwindow* window, int key, int scancode, int act, int mods) {
  /* backspace: reset simulation */
  if (act == GLFW_PRESS && key == GLFW_KEY_BACKSPACE) {
    mj_resetData(m, d);
    mj_forward(m, d);
  }
}

/* mouse button callback */
void mouse_button(GLFWwindow* window, int button, int act, int mods) {
  button_left   = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT)   == GLFW_PRESS);
  button_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
  button_right  = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT)  == GLFW_PRESS);
  glfwGetCursorPos(window, &lastx, &lasty);
}

/* mouse move callback */
void mouse_move(GLFWwindow* window, double xpos, double ypos) {
  if (!button_left && !button_middle && !button_right) return;

  double dx = xpos - lastx;
  double dy = ypos - lasty;
  lastx = xpos;
  lasty = ypos;

  int width, height;
  glfwGetWindowSize(window, &width, &height);
  if (height <= 0) return;

  int shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT)  == GLFW_PRESS ||
               glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

  mjtMouse action;
  if (button_right)      action = shift ? mjMOUSE_MOVE_H   : mjMOUSE_MOVE_V;
  else if (button_left)  action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  else                   action = mjMOUSE_ZOOM;

  /* MuJoCo 3.x: KHONG con tham so &scn nhu ban 2.x */
  mjv_moveCamera(m, action, dx / height, dy / height, &cam);
}

/* scroll callback */
void scroll(GLFWwindow* window, double xoffset, double yoffset) {
  mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &cam);
}

/* main function */
int main(int argc, const char** argv) {
  char filename[] = "model.xml";
  char error[1000] = "Could not load model";

  /* load and compile model */
  if (argc >= 2)
    m = mj_loadXML(argv[1], NULL, error, 1000);
  else
    m = mj_loadXML(filename, NULL, error, 1000);
  if (!m) { printf("Load model error: %s\n", error); return 1; }

  d = mj_makeData(m);

  /* init GLFW */
  if (!glfwInit()) { printf("Could not initialize GLFW\n"); return 1; }

  /* create window, make OpenGL context current, request v-sync */
  GLFWwindow* window = glfwCreateWindow(1244, 700, "MuJoCo C", NULL, NULL);
  if (!window) { glfwTerminate(); return 1; }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  /* initialize visualization data structures */
  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultScene(&scn);
  mjr_defaultContext(&con);

  /* create scene and context */
  mjv_makeScene(m, &scn, 2000);
  mjr_makeContext(m, &con, mjFONTSCALE_150);

  /* install GLFW callbacks */
  glfwSetKeyCallback(window, keyboard);
  glfwSetCursorPosCallback(window, mouse_move);
  glfwSetMouseButtonCallback(window, mouse_button);
  glfwSetScrollCallback(window, scroll);

  /* main loop */
  while (!glfwWindowShouldClose(window)) {
    /* advance interactive simulation for 1/60 sec */
    mjtNum simstart = d->time;
    while (d->time - simstart < 1.0 / 60.0) {

      /* ==========================================================
         TODO: dat luc / mo-men / bo dieu khien vao day
         vi du:  d->ctrl[0] = 10.0;
         ========================================================== */

      mj_step(m, d);
    }

    /* get framebuffer viewport */
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

    /* update scene and render */
    mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);
    mjr_render(viewport, &scn, &con);

    glfwSwapBuffers(window);
    glfwPollEvents();
  }

  /* free everything */
  mjv_freeScene(&scn);
  mjr_freeContext(&con);
  mj_deleteData(d);
  mj_deleteModel(m);

#if defined(__APPLE__) || defined(_WIN32)
  glfwTerminate();
#endif
  return 0;
}
```

---

## Bước 3 — Tạo `build.sh`

### `build.sh` là gì?

Là **một file văn bản chứa sẵn nhiều lệnh**. Khi bạn gõ `./build.sh`, máy sẽ chạy lần
lượt các lệnh trong đó — thay vì mỗi lần build bạn phải gõ tay một lệnh `cc` dài ngoằng.

Nó thay thế cho file `makefile` của khóa học gốc (khóa đó dùng MuJoCo 2.0 + `makefile`;
ta dùng MuJoCo 3.x + `build.sh`).

### Nó làm 3 việc

| # | Việc | Vì sao cần |
|---|---|---|
| 1 | **Hỏi Python** xem `mujoco` và `glfw` nằm ở thư mục nào | Để file này chạy được trên **mọi máy**, không phải sửa đường dẫn |
| 2 | **Tạo symlink** (chỉ macOS) | macOS đi tìm thư viện theo cấu trúc `mujoco.framework/...`, nên phải tạo sẵn cấu trúc đó |
| 3 | **Gọi trình biên dịch** | Đọc file nguồn, nối 2 thư viện → tạo ra file chạy |

### Muốn đổi file nguồn? — chỉ cần truyền tham số

`build.sh` **nhận tên file nguồn làm tham số**, không phải sửa gì trong script:

| Lệnh | Kết quả |
|---|---|
| `./build.sh` | biên dịch `main.c` → file chạy `main` |
| `./build.sh test.c` | biên dịch `test.c` → file chạy `test` |
| `./build.sh sensor.cpp` | biên dịch C++ `sensor.cpp` → file chạy `sensor` |

> Tên file chạy = tên nguồn **bỏ đuôi**. `main.c` → `main`, `test.cpp` → `test`.

### Cách tạo file — chọn 1 trong 2

**Cách A — dán 1 khối lệnh (nhanh nhất)**

Copy **cả khối** dưới đây, dán vào Terminal rồi nhấn `Enter`. Cú pháp hơi lạ, giải thích ngay sau:

- `cat > build.sh` = "tạo file tên `build.sh`, và ghi những gì tôi sắp đưa vào"
- `<<'SH'` ở dòng đầu và `SH` ở dòng cuối = **hai cột mốc đánh dấu**: nội dung của file là phần nằm **giữa** hai dòng đó
- Hai dòng `SH` **không phải lệnh** — bạn không gõ riêng chúng

```bash
cat > build.sh <<'SH'
#!/bin/bash
# ============================================================
#  build.sh — biên dịch MỘT file nguồn bất kỳ
#  Dùng:  ./build.sh [nguon.c]        (mặc định: main.c)
#    ./build.sh            -> main.c   -> file chạy "main"
#    ./build.sh test.c     -> test.c   -> file chạy "test"
# ============================================================
set -e
cd "$(dirname "$0")"

SRC="${1:-main.c}"        # file nguồn (mặc định main.c)
OUT="${SRC%.*}"           # bỏ đuôi: main.c -> main, test.cpp -> test

# chọn trình biên dịch theo đuôi file
case "$SRC" in
  *.cpp|*.cc) CC="c++"; STD="-std=c++17" ;;
  *)          CC="cc";  STD="-std=gnu11" ;;
esac

# --- 0) Tìm python ĐÃ CÀI mujoco ----------------------------------
#     Thử lần lượt: biến môi trường PYTHON, python3, python, rồi các venv hay gặp.
#     (Không cần kích hoạt venv — script tự tìm.)
PY=""
for c in "${PYTHON:-}" python3 python ${VIRTUAL_ENV:+"$VIRTUAL_ENV/bin/python"} \
         ./venv/bin/python ../venv/bin/python ../../venv/bin/python ; do
  [ -n "$c" ] || continue
  if "$c" -c "import mujoco" >/dev/null 2>&1; then PY="$c"; break; fi
done

if [ -z "$PY" ]; then
  echo "LỖI: không tìm thấy python nào đã cài mujoco."
  echo "Sửa bằng 1 trong 2 cách:"
  echo "    source venv/bin/activate          # kích hoạt venv rồi build lại"
  echo "    PYTHON=/duong/dan/python ./build.sh"
  exit 1
fi
echo "Python : $PY"

MJPKG=$("$PY" -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
GLFWDIR=$("$PY" -c "import glfw,  os; print(os.path.dirname(glfw.__file__))")
echo "MuJoCo : $MJPKG"
echo "GLFW   : $GLFWDIR"

# --- 2) Tuỳ hệ điều hành mà chọn tên thư viện ---------------------
OS=$(uname -s)

if [ "$OS" = "Darwin" ]; then
  MUJOCO_LIB=$(ls "$MJPKG"/libmujoco.*.dylib | head -1)
  GLFW_LIB=$(ls "$GLFWDIR"/libglfw.*.dylib | head -1)
  mkdir -p lib/mujoco.framework/Versions/A
  ln -sf "$MUJOCO_LIB" lib/mujoco.framework/Versions/A/
  RPATH_LIB="$PWD/lib"
elif [ "$OS" = "Linux" ]; then
  MUJOCO_LIB=$(ls "$MJPKG"/libmujoco.so* | head -1)
  GLFW_LIB=$(ls "$GLFWDIR"/libglfw.so* | head -1)
  RPATH_LIB="$MJPKG"
else
  echo "Hệ điều hành chưa hỗ trợ: $OS"; exit 1
fi

# --- 3) Biên dịch -------------------------------------------------
"$CC" $STD -O2 -Wall "$SRC" -o "$OUT" \
   -I"$MJPKG/include" -Iinclude \
   "$MUJOCO_LIB" "$GLFW_LIB" \
   -Wl,-rpath,"$RPATH_LIB" -Wl,-rpath,"$GLFWDIR"

echo "Build OK -> $OUT"
SH
```

**Cách B — dùng nano (nếu muốn nhìn thấy file trước khi lưu)**

```bash
nano build.sh
```

Rồi dán **phần nội dung giữa** thôi — từ dòng `#!/bin/bash` cho tới dòng
`echo "Build OK -> $OUT"`. Lưu bằng `Ctrl+O` → `Enter`, thoát bằng `Ctrl+X`.

> ⚠️ Khi dùng Cách B, **đừng** dán hai dòng `cat > build.sh <<'SH'` và `SH` — chúng chỉ
> dành cho Cách A.

### Giải thích lệnh biên dịch (dòng cuối cùng)

| Phần | Nghĩa |
|---|---|
| `"$CC"` | Trình biên dịch: `cc` cho C, `c++` cho C++ |
| `$STD` | Chuẩn ngôn ngữ: `-std=gnu11` (C) hoặc `-std=c++17` (C++) |
| `-O2` | Biên dịch tối ưu (chạy nhanh hơn) |
| `-Wall` | Bật cảnh báo để phát hiện lỗi sớm |
| `"$SRC"` | File nguồn cần biên dịch |
| `-o "$OUT"` | Xuất ra file chạy, tên = nguồn bỏ đuôi |
| `-I"$MJPKG/include"` | Chỗ tìm header `mujoco/mujoco.h` |
| `-Iinclude` | Chỗ tìm header `GLFW/glfw3.h` |
| `"$MUJOCO_LIB"` | File thư viện MuJoCo, nối vào chương trình |
| `"$GLFW_LIB"` | File thư viện GLFW, nối vào chương trình |
| `-Wl,-rpath,...` | Ghi nhớ đường dẫn thư viện để **lúc chạy** chương trình tìm thấy chúng |

> Dấu `\` ở cuối mỗi dòng trong lệnh biên dịch nghĩa là **nối dòng** — cả 4 dòng đó vẫn
> là **một lệnh duy nhất**, chỉ xuống dòng cho dễ đọc.

---

## Bước 4 — Tạo `run.sh`

### `run.sh` là gì?

Là script **gọi `build.sh` rồi chạy** chương trình vừa build — gộp 2 bước thành 1 lệnh.

### Nó tự nhận biết tham số theo đuôi file

| Đuôi file | Được hiểu là |
|---|---|
| `*.c`, `*.cpp`, `*.cc` | file **nguồn** (code) |
| `*.xml`, `*.mjb` | file **model** (MuJoCo) |

Nhờ vậy **đổi model hay đổi file nguồn đều chỉ là thêm 1 tham số**, không phải sửa script:

| Lệnh | Chạy cái gì |
|---|---|
| `./run.sh` | `main.c` + `model.xml` |
| `./run.sh ../../models/S500_test.xml` | `main.c` + model S500 |
| `./run.sh test.c` | `test.c` + `model.xml` |
| `./run.sh test.c ../../models/S500.xml` | `test.c` + model S500 |

> Muốn đổi **mặc định** (khi không truyền tham số) thì sửa 2 dòng `SRC="main.c"` và
> `MODEL="model.xml"` ở đầu file.

### Tạo file

```bash
cat > run.sh <<'SH'
#!/bin/bash
# ============================================================
#  run.sh — build rồi chạy
#  Tự nhận tham số theo ĐUÔI FILE:
#     *.c / *.cpp   -> file nguồn
#     *.xml / *.mjb -> file model
#  Dùng:
#     ./run.sh                                 (main.c + model.xml)
#     ./run.sh ../../models/S500_test.xml      (đổi model)
#     ./run.sh test.c                          (đổi nguồn)
#     ./run.sh test.c ../../models/S500.xml    (đổi cả hai)
# ============================================================
set -e
cd "$(dirname "$0")"

SRC="main.c"          # nguồn mặc định
MODEL="model.xml"     # model mặc định (sửa dòng này nếu muốn)

for arg in "$@"; do
  case "$arg" in
    *.c|*.cpp|*.cc)   SRC="$arg" ;;
    *.xml|*.mjb)      MODEL="$arg" ;;
    *) echo "Không hiểu tham số: $arg"; exit 1 ;;
  esac
done

./build.sh "$SRC"
"./${SRC%.*}" "$MODEL"
SH

chmod +x build.sh run.sh
```

---

## Bước 5 — Chạy

```bash
./run.sh model.xml
```

**Kết quả mong đợi:** Terminal in ra đường dẫn MuJoCo/GLFW, dòng `Build OK`, rồi
**một cửa sổ 3D mới bật lên** hiển thị model của bạn.

Điều khiển: chuột trái = xoay, chuột phải = dịch, lăn = zoom, `Backspace` = đặt lại.
Đóng: nút X của cửa sổ, hoặc `Ctrl + C` ở Terminal.

---

## Tạo project MỚI từ template này

```bash
cp -R project project_moi      # copy nguyen thu muc + doi ten
cd project_moi
./run.sh model_moi.xml         # dung model khac
```

Đó là tất cả — project mới độc lập hoàn toàn với project cũ.

---

## Lỗi thường gặp

| Lỗi | Nguyên nhân / cách sửa |
|---|---|
| `mujoco/mujoco.h file not found` | Chưa cài `mujoco` hoặc chưa kích hoạt venv |
| `Load model error: ...` | Sai đường dẫn file XML, hoặc XML sai cú pháp (đọc kỹ dòng báo lỗi) |
| `dyld: Library not loaded: @rpath/mujoco.framework/...` | Chưa tạo symlink — chạy lại `./build.sh` |
| `dyld: Library not loaded: @rpath/libglfw.3.dylib` | Thiếu `-Wl,-rpath,"$GLFWDIR"` trong `build.sh` |
| `No such file or directory: main.c` | Chưa `cd` vào đúng thư mục chứa `main.c` |
| Cửa sổ mở rồi tắt ngay | Đọc dòng in ra ở Terminal để biết lý do |

---

## Ghi chú kỹ thuật (vì sao có mấy chỗ "lạ")

1. **`-Wl,-rpath`** — nhúng đường dẫn thư viện vào file chạy để lúc chạy macOS/Linux
   tìm thấy `libmujoco` và `libglfw`. Nếu đổi tên/di chuyển thư mục project thì
   phải build lại.

2. **Cây `lib/mujoco.framework/Versions/A/` (chỉ macOS)** — `libmujoco.*.dylib`
   trong gói pip khai báo tên của nó là `@rpath/mujoco.framework/Versions/A/libmujoco.*.dylib`.
   Trình nạp thư viện của macOS đi tìm **đúng cấu trúc thư mục** đó, nên phải tạo
   symlink. Trên Linux không cần.

3. **Không có `mj_activate()` / `mjkey.txt`** — template MuJoCo 2.0 cũ có 2 thứ này.
   Từ MuJoCo 2.1 trở đi phần mềm **miễn phí hoàn toàn**, 2 hàm đó **đã bị xóa**.

4. **`mjv_moveCamera(m, action, dx, dy, &cam)`** — bản MuJoCo 2.x có thêm tham số
   `&scn` ở giữa; bản 3.x đã bỏ. Code copy từ tutorial cũ sẽ lỗi biên dịch chỗ này.

5. **`#include <mujoco/mujoco.h>`** — đường dẫn có tiền tố `mujoco/`. Code cũ hay
   viết `#include "mujoco.h"` (vì header nằm cùng thư mục), sẽ không tìm thấy.

6. **`d->ctrl[i]` là lực/mô-men, không phải tốc độ.** Muốn điều khiển **tốc độ** thì
   phải tự viết vòng điều khiển, ví dụ:

   ```c
   double torque = KV * (w_mong_muon - d->qvel[dof[i]]);
   ```

   hoặc đổi actuator trong XML sang `<velocity .../>`.

---

## Giấy phép / nguồn

- Khung code dựa trên [`mujoco/sample/basic.cc`](https://github.com/google-deepmind/mujoco/blob/main/sample/basic.cc)
  (DeepMind, Apache-2.0).
- Cách tổ chức `build.sh` / `run.sh` lấy cảm hứng từ khóa
  [MuJoCo Bootcamp – Pranav Bhounsule](https://pab47.github.io/mujoco.html)
  (bản gốc dùng MuJoCo 2.0 + `makefile` + `run_unix`).
