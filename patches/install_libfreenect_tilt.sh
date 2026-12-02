#!/usr/bin/env bash
# Make the tilt motor of a model 1473 Kinect / Kinect for Windows work with kinect_ros2.
# Idempotent: run it on the robot, then rebuild kinect_ros2 (colcon build --packages-select kinect_ros2).
#
# 1. libfreenect >= 0.5.5 from source in ~/libfreenect (the distro's 0.5.3 cannot tilt these models),
#    with patches/libfreenect-1473-keepalive.patch applied, installed to /usr/local.
# 2. audios.bin (the Kinect audio firmware that carries the motor control) in
#    /usr/local/share/libfreenect, extracted with libfreenect's fwfetcher.py from Microsoft's
#    Xbox 360 system update and checked against its known SHA-256.
set -euo pipefail

SRC="${LIBFREENECT_SRC:-$HOME/libfreenect}"
COMMIT="${LIBFREENECT_COMMIT:-09a1f09}"
PATCH="$(cd "$(dirname "$0")" && pwd)/libfreenect-1473-keepalive.patch"
FW_DIR=/usr/local/share/libfreenect
FW_SHA256=3c7eaea16a4eb0c4b8afe3a82c01fb33c78fb6376e3dbd4fe34da6a0a7dfb3d8

if [ ! -d "$SRC/.git" ]; then
  git clone https://github.com/OpenKinect/libfreenect.git "$SRC"
  git -C "$SRC" checkout "$COMMIT"
fi

if grep -q "audio_interfaces" "$SRC/src/usb_libusb10.c"; then
  echo "libfreenect: keep-alive patch already applied"
else
  patch -d "$SRC" -p1 < "$PATCH"
  echo "libfreenect: keep-alive patch applied"
fi

mkdir -p "$SRC/build"
cd "$SRC/build"
[ -f CMakeCache.txt ] || cmake .. -DBUILD_EXAMPLES=ON -DCMAKE_BUILD_TYPE=Release
make -j"$(nproc)"
sudo make install
sudo ldconfig

if [ -f "$FW_DIR/audios.bin" ] && echo "$FW_SHA256  $FW_DIR/audios.bin" | sha256sum -c --status; then
  echo "firmware: $FW_DIR/audios.bin present"
else
  work="$(mktemp -d)"
  (cd "$work" && python3 -I "$SRC/src/fwfetcher.py")
  echo "$FW_SHA256  $work/audios.bin" | sha256sum -c
  sudo install -D -m 0644 "$work/audios.bin" "$FW_DIR/audios.bin"
  rm -rf "$work"
  echo "firmware: installed $FW_DIR/audios.bin"
fi

if ldconfig -p | grep "/usr/local/lib/libfreenect.so.0" > /dev/null; then
  echo "libfreenect: /usr/local/lib/libfreenect.so.0 in the loader cache"
else
  echo "libfreenect: /usr/local/lib/libfreenect.so.0 missing from the loader cache" >&2
  exit 1
fi
