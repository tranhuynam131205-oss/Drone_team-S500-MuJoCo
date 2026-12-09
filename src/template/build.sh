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
"$CC" $STD -O2 -Wall "$SRC" src/*.c -o "$OUT" \
   -I"$MJPKG/include" -Iinclude \
   "$MUJOCO_LIB" "$GLFW_LIB" \
   -Wl,-rpath,"$RPATH_LIB" -Wl,-rpath,"$GLFWDIR"

echo "Build OK -> $OUT"
