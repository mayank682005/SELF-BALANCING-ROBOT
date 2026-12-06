# Self-Balancing Robot (STM32 BlackPill)

A two-wheeled self-balancing robot built on an **STM32 BlackPill (F401/F411)**. An **MPU6050** IMU measures tilt, a **complementary filter** fuses accelerometer and gyro data, and a **PID controller** running at 200 Hz drives two DC motors through a **custom discrete H-bridge** to keep the robot upright.

Firmware is written in C with STM32 HAL (generated with STM32CubeMX / STM32CubeIDE).

![Robot](images/robot-front.jpg)

---

## Table of contents
- [Photos](#photos)
- [How it works](#how-it-works)
- [Hardware](#hardware)
- [Motor driver circuit](#motor-driver-circuit)
- [Firmware](#firmware)
- [Build and flash](#build-and-flash)
- [Usage](#usage)
- [PID tuning](#pid-tuning)
- [Project structure](#project-structure)
- [Known limitations / TODO](#known-limitations--todo)
- [Lessons learned](#lessons-learned)

---

## Photos

| Robot (side) | Robot (top) |
|:---:|:---:|
| ![Side view](images/robot-side.jpg) | ![Top view](images/robot-top.jpg) |

| Motor driver (PCB / perfboard) | Wiring |
|:---:|:---:|
| ![Driver board](images/driver-board.jpg) | ![Wiring](images/wiring.jpg) |

> Put your photos in an `images/` folder in the repo and rename them to match, or edit the file names above.

---

## How it works

```
MPU6050 --I2C--> Complementary filter --> PID (setpoint = 0 deg) --> PWM + direction --> H-bridge --> Motors
   ^                                                                                                  |
   +--------------------------- robot tilts, sensor sees it ------------------------------------------+
```

1. **TIM2** fires an interrupt every **5 ms** (200 Hz).
2. In the ISR, the MPU6050 is read over I2C (14 bytes: accel, temp, gyro).
3. The gyro offset (measured at startup) is subtracted, then pitch is estimated with a complementary filter:
   `angle = 0.98 * (angle + gyro_rate * dt) + 0.02 * accel_angle`
4. The PID controller drives the pitch error toward 0 deg.
5. The output (-999 ... +999) is converted into PWM duty and direction pins for the motor driver.
6. If tilt exceeds **+-40 deg**, or an I2C read fails, the motors are cut and the PID state is reset.

---

## Hardware

| Part | Details |
|------|---------|
| MCU | STM32 BlackPill (F401 / F411) |
| IMU | MPU6050 on I2C1, address `0x68` |
| Motor driver | Custom discrete H-bridge: DMP3056L (P-MOS), AO3400 (N-MOS), BC548 (BJT) |
| Motors | 2x DC gear motors |
| Debug | `printf` over SWO/ITM (SWV console in STM32CubeIDE) |

### Pin usage (check your `.ioc` for the exact mapping)
| Function | Pins |
|----------|------|
| H-bridge enable / direction | `PA8, PA9, PA10, PA11` |
| Motor PWM | `TIM3 CH1 - CH4` |
| IMU | `I2C1` SCL / SDA |

---

## Motor driver circuit

The motors are driven by a hand-built discrete H-bridge instead of a driver IC.

![Driver schematic](images/driver-schematic.png)

- **P-MOS:** DMP3056L (high side)
- **N-MOS:** AO3400 (low side)
- **BJT:** BC548 (drives/level-shifts the P-MOS gate)

**Important: ~10 kOhm pull-down resistors on the BJT bases are required.** Without them the base floats, the P-MOS conducts partially during switching, and it overheats (shoot-through). This was the cause of the overheating on the first build.

### Control logic (from firmware)

| Direction | PA8, PA9 | PA10, PA11 | PWM channels |
|-----------|----------|------------|--------------|
| Forward (`speed > 0`) | LOW | HIGH | CH3, CH4 |
| Reverse (`speed < 0`) | HIGH | LOW | CH1, CH2 |
| Stop (`speed == 0`) | LOW | LOW | all 0 |

To avoid shoot-through, `motor_control()` always:
1. sets **all** PWM channels to 0,
2. sets the direction pins,
3. only then applies PWM.

---

## Firmware

| Item | Value |
|------|-------|
| System clock | 84 MHz (HSI -> PLL) |
| Control loop | TIM2: 84 MHz / 84 / 5000 = **200 Hz** (`dt = 0.005 s`) |
| Motor PWM | TIM3: 84 MHz / 4 / 1000 = about **21 kHz**, duty 0 - 999 |
| I2C | 100 kHz |
| Gyro range | +-500 deg/s (65.5 LSB per deg/s) |
| Accel range | +-4 g (8192 LSB per g) |
| MPU6050 DLPF | config value 5 (about 10 Hz) |

### Code structure (`main.c`)
| Function | Purpose |
|----------|---------|
| `imu_read()` | Reads the MPU6050, returns raw rates and accel angles (returns 0 on I2C error) |
| `imu_filter()` | Subtracts gyro offset, then runs the complementary filter |
| `PID_Compute()` | PID with derivative on measurement and I-term clamp |
| `motor_control()` | Converts the PID output to PWM and direction |
| `stop()` | All PWM to 0, all direction pins LOW |
| `HAL_TIM_PeriodElapsedCallback()` | 200 Hz control loop (read, filter, safety check, PID, motors) |

### Startup sequence
1. Initialise peripherals and configure the MPU6050.
2. **Gyro calibration:** average 2000 samples (about 2 s) with the robot still.
3. Seed the filter with the accelerometer angle.
4. Start PWM, make sure the motors are off, then start the TIM2 interrupt.

---

## Build and flash

1. Install **STM32CubeIDE**.
2. Clone this repo and open it (`File -> Open Projects from File System`).
3. Build with `Ctrl+B`.
4. Flash with an ST-Link.
5. Optional: open the **SWV ITM Data Console** (enable port 0) to see calibration messages.

> In CubeMX, make sure the **SysTick interrupt priority is higher (lower number) than TIM2**. The I2C read runs inside the TIM2 interrupt and its timeout depends on SysTick.

---

## Usage

1. Power on with the robot **held upright and still**. Do not move it for about 2 seconds.
2. Wait for `calibration complete` on the SWV console.
3. Release the robot near its balance point.
4. If it tilts past 40 deg the motors stop. Bring it back upright and control resumes automatically.

---

## PID tuning

Default gains (starting values only, **retune for your robot**):

```c
Kp = 20.0   Ki = 80.0   Kd = 0.8
I-term limit = 500 (output units)   Output limit = +-999
```

1. Set `Ki = 0` and `Kd = 0`. Raise `Kp` until the robot oscillates around upright.
2. Add `Kd` to damp the oscillation.
3. Add `Ki` slowly to remove steady drift.
4. If the robot falls *faster* when it leans, the sign is wrong. Swap the motor direction logic or flip the sign of the pitch angle.

---

## Project structure

```
Core/
  Inc/main.h
  Src/main.c       # IMU driver, filter, PID, motor control, control loop
images/            # photos and schematic used in this README
*.ioc              # CubeMX configuration
README.md
```

---

## Known limitations / TODO

- The I2C read is blocking and runs inside the interrupt. Moving to 400 kHz or DMA would free CPU time.
- No wheel encoders yet, so the robot balances but cannot hold position or speed.
- Planned: Bluetooth / remote control, encoders, camera interfacing.

---

## Lessons learned

- Floating BJT bases cause P-MOS overheating. Always add pull-downs.
- Never call `HAL_Delay()` inside a timer interrupt callback.
- Calibrate the gyro **before** it feeds the filter, and make sure the calibrated value is the one that is used. Uncalibrated bias saturates the PID output quickly.
- The integral clamp must be sized to the I **term**, not the raw integral, or it does nothing.

---

## License

Add your license here (for example MIT).

## Author

Mayank
