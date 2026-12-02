# ESP32 attitude controller

Quadrotor attitude controller for the classic ESP32, in C++17 on ESP-IDF v5.

I wanted a small flight stack where I'd written every piece myself (estimator, controller, mixer, failsafes, IMU driver) and could test all of the flight logic on a PC before touching hardware. So the logic lives in `components/attitude_core`, which has no ESP-IDF dependencies and is built twice: once into the firmware, once into host unit tests and a closed-loop sim.

**Status: not yet flown on hardware.** It builds for `esp32` with ESP-IDF v5.4.2, but every result below is from host tests and simulation. Take the props off before powering ESCs from it.

## What's in it

- `components/attitude_core/`: quaternion maths, Mahony filter with gyro-bias estimation (and an Euler complementary filter as a baseline), quaternion-error P outer loop, rate PID inner loop, Quad X mixer, boot gyro calibration, arming state machine and failsafes, telemetry encoding. `FlightCore::step()` runs one cycle of all of it and takes its timestamps from the caller.
- `main/`: FreeRTOS tasks, MPU-6050 and ICM-42688-P drivers over I2C, LEDC ESC output (PWM 400 Hz or OneShot125), UART telemetry and commands, Kconfig.
- `host/`: unit tests (own small harness, no dependencies) and the closed-loop sim. Both run under ctest.
- `tools/`: `plot.py` for the sim plots, `ground_station.py` for bench work over serial.

On the target, a 1 kHz `esp_timer` wakes the IMU task (core 1), which reads the sensor and overwrites a depth-1 queue. The control task (core 1, one priority lower) runs `FlightCore::step()` on each sample and writes the ESCs. Telemetry and command parsing run at 50 Hz on core 0.

## How it works

Frames are FRD body and NED earth, `q` rotates body to earth, Euler angles are ZYX. The accelerometer reads specific force, so a level vehicle at rest reads (0, 0, -g).

- Attitude loop: `q_err = q^-1 * q_sp`, taken with w >= 0, then the log map gives a body-frame rotation vector. The rate setpoint is `K .* log(q_err)` plus yaw-rate feedforward, clamped per axis. Doing this on SO(3) avoids Euler singularities and yaw always turns the short way.
- Rate loop: PID per axis, D on measurement through a 40 Hz PT1. The integrator freezes when either the PID output or the mixer (flags from the previous cycle) is saturated in the direction of the error, and it has a hard clamp as well.
- Mixer: roll/pitch first, then collective, then yaw. If the roll/pitch differential doesn't fit in [0, 1] it's scaled down as a whole, collective is shifted until all motors fit (air-mode), and yaw gets what's left. Below 5 % throttle the torque is zeroed and the integrators are held.
- Estimator: Mahony explicit complementary filter, integrated with the exponential map. The bias integrator only runs when the innovation is under about 10 deg, so a bad initial attitude doesn't wind it up. The complementary filter is there for comparison; it has no bias estimate and is singular at 90 deg pitch.

Arming needs a rising edge on the arm command with the kill switch released, throttle under 5 %, tilt under 25 deg, a fresh IMU sample, gyro cal finished and a live command link. Refusal reasons go out in telemetry as bits.

| Condition | Response |
|---|---|
| Kill switch | Motors cut, latched until disarm. Open circuit = kill. |
| No IMU sample for 20 ms | Motors cut, latched |
| Tilt over 60 deg | Motors cut, latched |
| No command for 500 ms | Level, ramp throttle to 0 over 2 s, then cut. Stays latched if the link comes back. |

## Sim results

The plant is a rigid body (about 1 kg, 250 mm class, J = diag(4.5, 4.5, 8) g m^2, 8 N max per motor) on a 3-axis gimbal pivoting at the CG, with 20 ms motor lag, gyro noise (0.17 deg/s) and bias (about 1 deg/s), accel noise, 1 kHz control and 4x physics substeps. It runs the same `FlightCore` as the firmware, including the 1 s boot gyro calibration.

```
$ scripts/run_host_tests.sh
1/2 Test #1: core_tests .......................   Passed
2/2 Test #2: closed_loop_sim ..................   Passed

core_tests: 43 test cases, 43 passed, 0 failed | 3582 checks, 0 failed
```

The unit tests also pass with ASan and UBSan (`-DATTCORE_SANITIZE=ON`).

| Metric | Result | Limit |
|---|---|---|
| Roll 20 deg step, rise time 10-90 % | 0.132 s | < 0.30 s |
| Roll 20 deg step, overshoot | 1.3 % | < 10 % |
| Roll 20 deg step, settling to 1 deg | 0.48 s | < 0.8 s |
| Roll 20 deg step, steady-state error | 0.017 deg | < 0.3 deg |
| Pitch -15 deg step, rise / overshoot / SS error | 0.132 s / 1.3 % / 0.006 deg | |
| Yaw 90 deg/s for 1 s, error 1 s later | 0.08 deg | < 2 deg |
| 0.25 N m roll disturbance for 50 ms, peak | 3.9 deg | < 10 deg |
| Same, error 0.8 s later | 0.10 deg | < 0.5 deg |
| 35 deg step at 85 % throttle (mixer saturating), error at 1 s | 0.12 deg | < 1 deg |
| Mahony, 36 deg initial error + 1.5 deg/s bias, max tilt error in last 1 s | 0.12 deg | < 0.5 deg |
| Complementary filter, same case | 0.90 deg | < 3 deg |
| 60 deg step with a weak actuator, overshoot with / without anti-windup | 0.0 % / 9.9 % | |

The complementary filter's 0.9 deg is about what bias x tau predicts for a filter with no bias estimate.

![Step responses](docs/img/step_response.png)
![Roll step, both loops](docs/img/roll_step_zoom.png)
![Motor outputs](docs/img/motors.png)
![Estimator convergence](docs/img/mahony_convergence.png)
![Anti-windup](docs/img/antiwindup.png)

The sim is optimistic. Thrust is linear, and there's no rotor drag, flapping, prop wash, frame flex, vibration, I2C jitter or ESC non-linearity. Because the rig pivots at the CG the accelerometer only ever sees gravity, which flatters the estimator. It's good for catching sign errors and checking the saturation logic, not for predicting how the thing will fly.

## Wiring

Reference board is an ESP32-DevKitC (WROOM-32). All pins can be changed under `menuconfig -> Attitude controller -> Pins`.

```
     M3 (CW)    M1 (CCW)        +roll  = right side down -> M2, M3 up
          \    /                +pitch = nose up         -> M1, M3 up
           [FC]   -> nose       +yaw   = nose right      -> M1, M2 (CCW) up
          /    \
     M2 (CCW)   M4 (CW)
```

| Function | GPIO | Notes |
|---|---|---|
| I2C SDA / SCL | 21 / 22 | 400 kHz. Fit 2.2-4.7k pull-ups to 3.3 V, the internal ones are too weak. |
| IMU address | | 0x68 (MPU-6050 with AD0 low) |
| ESC M1 front-right | 25 | PWM 1000-2000 us at 400 Hz, or OneShot125 |
| ESC M2 rear-left | 26 | |
| ESC M3 front-left | 27 | |
| ESC M4 rear-right | 33 | Tie the ESC signal grounds to GND. Don't feed BEC 5 V into 3V3. |
| Kill switch | 32 | To GND, internal pull-up. Must be closed to arm, so a broken wire kills. |
| Status LED | 2 | Solid armed, slow blink ready, fast blink calibrating or failsafe. GPIO2 is a strapping pin but is only driven after boot. |
| UART0 TX / RX | 1 / 3 | 115200 8N1, shared with the boot log. Move to UART2 for a clean binary link. |

The IMU is assumed to be mounted X arrow forward, chip face up. 90/180/270 deg yaw mountings are a menuconfig option.

## Build and flash

Host tests and sim, on Linux or WSL with g++ 9+ and CMake 3.16+:

```bash
scripts/run_host_tests.sh    # build, ctest, redraw docs/img if matplotlib is installed
```

Firmware, ESP-IDF v5.4.2:

```bash
git clone -b v5.4.2 --recursive https://github.com/espressif/esp-idf.git ~/esp/esp-idf
~/esp/esp-idf/install.sh esp32
. ~/esp/esp-idf/export.sh

idf.py set-target esp32
idf.py menuconfig              # pins, IMU, ESC protocol, gains
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor    # props off
```

`scripts/build_esp32.sh` does the export and build in one go. With the default config the app image is 259 KB, leaving about 75 % of the 1 MB app partition free. A second config (ICM-42688-P, OneShot125, binary telemetry, complementary filter, 90 deg board rotation, inverted kill, no LED) also builds without warnings.

## Bench use

```bash
python3 tools/ground_station.py --port /dev/ttyUSB0 --log bench.csv   # heartbeat only
python3 tools/ground_station.py --port /dev/ttyUSB0 --sp 0 0 0 0      # level, zero throttle
```

Commands are ASCII lines on the telemetry UART: `ARM`, `DISARM`, `HB`, and `SP <roll deg> <pitch deg> <yaw rate deg/s> <throttle 0..1>`. Any valid line resets the link timeout. Telemetry is CSV with a header at startup, or binary frames `A5 5A len id payload crc16`. The payload layout is in `components/attitude_core/include/attitude_core/telemetry.hpp`, and `ground_station.py --binary` decodes it.

## Tuning

The default gains come from the sim plant, in normalised units (a roll command of 1.0 moves every motor by 100 %). A real airframe will need retuning. Kconfig has no floats, so gains are scaled integers: `ATT_RATE_RP_KP_X10000 = 500` is Kp = 0.05.

1. Check signs first. Tilt the frame right: roll and `p` go positive, and above ground idle the left motors (M2, M3) speed up. Same for pitch and yaw. Get one of these wrong and it flips on takeoff.
2. Rate loop. Turn the angle P down, raise rate Kp until it oscillates and back off 30-50 %. Add Kd for overshoot, keeping the D LPF at or below about a tenth of the loop rate. Ki last, just enough to stop drift.
3. Angle loop. Rise time is roughly 2.2 / K. Keep it 3-5x slower than the rate loop (default 8 /s against about 30 rad/s inner).
4. Yaw has roughly a tenth of the authority of roll/pitch and is the first thing the mixer gives up, so expect lower bandwidth.
5. Mahony Kp of 0.5-2 trades accel trust against gyro drift. Ki of 0.02-0.1 is enough after boot calibration.
6. Watch `sat` and `loop_max_us` in telemetry. Frequent saturation in hover means the gains or throttle headroom are too aggressive.

## Not done yet

- Hardware bring-up: IMU axis signs, ESC calibration, loop timing on target, I2C error rate, then a tethered hover.
- IMU on SPI with the data-ready interrupt instead of a timer (less jitter, 4-8 kHz on the ICM-42688).
- DShot over RMT, and a real RC input (SBUS/CRSF) instead of UART commands.
- Throttle tilt compensation, a gyro notch for motor noise, a task watchdog on the control task.

## License

MIT, see [LICENSE](LICENSE).
