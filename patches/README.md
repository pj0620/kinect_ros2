# Tilt on a model 1473 Kinect or a Kinect for Windows

The original Kinect (model 1414, motor USB id `045e:02b0`) moves its tilt motor through the motor
device. The later model 1473 and the Kinect for Windows (motor device `045e:02c2`, camera
`bcdDevice` other than 1.0b) do not: their motor answers through the **audio device**
(`045e:02ad`), and only once that device runs Microsoft's audio firmware. With neither in place,
`tilt_deg` is accepted, the driver logs `tilt -> 27 deg`, `freenect_set_tilt_degs` returns 0 and
nothing moves.

What it takes, all done by `install_libfreenect_tilt.sh` on the robot:

1. **libfreenect 0.5.5 or later.** Ubuntu's `libfreenect0.5` (0.5.3) predates motor control
   through the audio device. Build it from source into `/usr/local`; `CMakeLists.txt` links the
   library next to `libfreenectConfig.cmake` so the distro copy is not picked up instead.
2. **`libfreenect-1473-keepalive.patch`.** Before opening a 1473, libfreenect USB-resets the
   audio device "in case a previous session did not close it". While that device is still in its
   bootloader (one interface, firmware not uploaded yet), the reset times out on the Jetson's
   tegra-xusb host and drops the device off the bus, so the open fails with
   `LIBUSB_ERROR_NO_DEVICE`. The patch skips the reset in that state, where there is no earlier
   session to recover from anyway.
3. **`audios.bin`** in `/usr/local/share/libfreenect`. libfreenect uploads it into the audio device
   on the first open after power-up; the device re-enumerates once (libfreenect waits for it) and
   from then on the motor and the accelerometer answer. The file comes out of Microsoft's Xbox 360
   system update (`https://www.xbox.com/system-update-usb`, 116 MB) through libfreenect's
   `src/fwfetcher.py`; SHA-256 `3c7eaea16a4eb0c4b8afe3a82c01fb33c78fb6376e3dbd4fe34da6a0a7dfb3d8`,
   474,624 bytes, firmware version 01.02.810.00.

Measured on GPTPet (model 1473, 2026-12-01), from a cold start: commanded 10 / 15 / 20 / 27 / −10
degrees reached 10 / 16 / 19 / 26 / −9 by the accelerometer within about 2 s, and level again
within about 1 s. `tilt_state` publishes that accelerometer reading.
