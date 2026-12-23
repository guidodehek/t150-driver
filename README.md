# hid-t150: Thrustmaster T150 / TMX force feedback driver

A rewrite of [scarburato/t150_driver](https://github.com/scarburato/t150_driver)
for current kernels. GPL-2.0. The protocol was reverse engineered by Dario Pagani.

**Status:** builds against Ubuntu 6.8 and 7.0 kernel headers, and the packet
encoders pass userspace tests. **It has not been loaded or run on a wheel.**

## Install

Remove the old driver first (`sudo dkms remove t150/1.0 --all` if you used its
installer). Then, with `dkms` and your kernel headers installed, in this folder:

    sudo dkms add .
    sudo dkms install t150/2.2
    sudo modprobe hid-t150

To try it without installing: `make && sudo insmod hid-t150.ko`.

T150: set the switch to **PS3** before plugging in. The kernel's
`hid-thrustmaster` module switches it to its full mode.
TMX: you still need an external mode switcher, such as tmdrv.

## Settings

Attributes of the HID device, under `/sys/bus/hid/drivers/hid-t150/*/`:

| Attribute           | Values                     | Default |
|---------------------|----------------------------|---------|
| `range`             | 270 to 1080 (TMX: 900)     | maximum |
| `gain`              | 0 to 65535                 | 49150   |
| `autocenter`        | 0 to 65535                 | 32767   |
| `enable_autocenter` | y / n                      | n       |
| `firmware_version`  | read only                  |         |

Names and units match the old driver.

## Pedals

The wheel reports a released pedal as 1023. If a game shows a pedal as held
down, invert that axis. The value is a sum: 1 = ABS_Y, 2 = ABS_RZ,
4 = ABS_THROTTLE. The default, 0, leaves the pedals as the wheel sends them.

    echo 2 | sudo tee /sys/module/hid_t150/parameters/invert_axes

To keep it after a reboot, put `options hid-t150 invert_axes=2` (with your
value) in `/etc/modprobe.d/t150.conf`.

## What changed

* **Gain fixed.** Old version 1.0 sent a 16 bit value where the wheel reads one
  byte (0 to 128). The USB captures show `43 60` for 75%.
* Force feedback callbacks no longer allocate with `GFP_KERNEL` in atomic
  context. A worker sends the latest state of each effect.
* Uses the HID core for transport, `input_configured` for setup and
  `dev_groups` for sysfs.
* Periodic phase, fade length, out-of-range spring values and uninitialised
  packet bytes fixed.
* Effects limited to 8, because the one byte packet keys overflow beyond that.
* Added `FF_AUTOCENTER` and restore after a USB reset-resume.
* Malformed sysfs writes now return an error.

## Check on hardware

Start with `gain` low and your hands clear of the spokes.

1. `dmesg` shows "wheel ready" and a firmware version.
2. `evtest`: all axes and buttons respond.
3. `fftest /dev/input/by-id/<wheel>-event-joystick`: each effect starts and
   stops. Try constant force in both directions.
4. Gain at 16000, 32000 and 65535 gets steadily stronger.
5. Unplug, and `rmmod`, while an effect is playing: no errors in `dmesg`.

## Unverified assumptions

* Effect delay is sent as 16 bit milliseconds. The old code sent only the high
  byte. No capture has a non-zero delay. If delayed effects start very late,
  this is why.
* Attack and fade *levels* keep the old scaling, which its author marked as wrong.
  Captures suggest the wheel expects a larger range.
