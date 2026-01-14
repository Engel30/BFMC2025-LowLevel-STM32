# BFMC 2025 - Low-Level Control Firmware

**STM32 firmware for low-level control of an autonomous scale vehicle** developed for the **Bosch Future Mobility Challenge 2025**.

This firmware handles real-time motion control, sensor fusion, and communication with the high-level ROS 2 stack running on a Raspberry Pi.

---

## System Architecture

```mermaid
flowchart TB
    subgraph RPI["Raspberry Pi (ROS 2)"]
        direction TB
        A1[Path Planning]
        A2[Motion Control Node]
        A3[Serial Communication]
    end

    subgraph STM["STM32F401RET"]
        direction TB
        B1[UART RX Handler]
        B2[Main Control Loop<br/>100 Hz]
        B3[Telemetry TX]

        subgraph CTRL["Control Subsystem"]
            C1[Traction PID]
            C2[Steering PID]
        end
    end

    subgraph ACTUATORS["Actuators"]
        D1[DC Motor<br/>+ H-Bridge]
        D2[Servo Motor]
        D3[Headlights]
    end

    subgraph SENSORS["Sensors"]
        E1[Quadrature<br/>Encoder]
        E2[BNO055 IMU<br/>Primary]
        E3[BNO055 IMU<br/>Backup]
        E4[BH1750<br/>Light Sensor]
    end

    RPI <-->|UART 921600 baud| STM
    B2 --> CTRL
    C1 --> D1
    C2 --> D2
    B2 --> D3
    E1 --> C1
    E2 --> C2
    E3 -.->|Failover| C2
    E4 --> B2
```

---

## Key Features

- **Dual PID Controllers** - Independent closed-loop control for traction (speed) and steering (yaw rate)
- **Kalman Filtering** - Noise reduction on encoder readings for smooth velocity estimation
- **IMU Redundancy** - Automatic failover between two BNO055 sensors
- **Anti-Windup** - Back-calculation mechanism to prevent integral saturation
- **DMA-based UART** - Non-blocking serial communication with the Raspberry Pi
- **Real-time Operation** - Deterministic 10ms control loop using hardware timers

---

## Hardware

### Microcontroller
| Specification | Value |
|---------------|-------|
| MCU | STM32F401RET |
| Core | ARM Cortex-M4 |
| Clock | 84 MHz |
| Board | Nucleo-64 |

### Sensors

| Sensor | Interface | I2C Address | Purpose |
|--------|-----------|-------------|---------|
| BNO055 #1 | I2C1 | 0x29 | Primary IMU (9-DOF) |
| BNO055 #2 | I2C1 | 0x28 | Backup IMU (redundancy) |
| BH1750 | I2C3 | 0x23 | Ambient light sensor |
| Encoder | TIM2 | - | Motor speed feedback |

### Actuators

| Actuator | Timer | Channel | Function |
|----------|-------|---------|----------|
| DC Motor | TIM10 | CH1 | Traction drive (14 kHz PWM) |
| Servo | TIM1 | CH2 | Steering (50 Hz PWM) |
| Headlights | TIM3 | CH1 | Automatic lighting |

---

## Control System

### Traction Control Loop

```mermaid
flowchart LR
    subgraph INPUT
        REF[/"Speed Reference<br/>[m/s]"/]
    end

    subgraph PID["Traction PID"]
        SUM(("+<br/>-"))
        CTRL["PID Controller<br/>Kp=1.0 | Ki=2.3 | Kd=0"]
    end

    subgraph PLANT["Vehicle"]
        MOTOR["Motor<br/>Driver"]
        VEHICLE["Vehicle<br/>Dynamics"]
        ENC["Encoder<br/>+ Kalman"]
    end

    subgraph OUTPUT
        SPEED[/"Actual Speed<br/>[m/s]"/]
    end

    REF --> SUM
    SUM --> CTRL
    CTRL -->|PWM| MOTOR
    MOTOR --> VEHICLE
    VEHICLE --> ENC
    ENC --> SPEED
    SPEED --> SUM
```

**Speed Conversion Formula:**
```
v [m/s] = RPM × (τ_trans × τ_diff × 2π × R_wheel) / 60

Where:
├── τ_trans = 28/60 = 0.4667  (transmission ratio)
├── τ_diff  = 10/34 = 0.294   (differential ratio)
└── R_wheel = 0.033 m         (wheel radius)
```

### Steering Control Loop

```mermaid
flowchart LR
    subgraph INPUT
        CURV[/"Curvature Radius<br/>[m]"/]
        VEL[/"Linear Velocity<br/>[m/s]"/]
    end

    subgraph CALC["Reference Calculator"]
        YAWREF["ω_ref = v / R"]
    end

    subgraph PID["Steering PID"]
        SUM(("+<br/>-"))
        CTRL["PID Controller<br/>Kp=60 | Ki=90 | Kb=150"]
    end

    subgraph PLANT["Vehicle"]
        SERVO["Servo<br/>Motor"]
        VEHICLE["Vehicle<br/>Dynamics"]
        IMU["BNO055<br/>Gyroscope"]
    end

    subgraph OUTPUT
        YAW[/"Yaw Rate<br/>[rad/s]"/]
    end

    CURV --> CALC
    VEL --> CALC
    CALC --> SUM
    SUM --> CTRL
    CTRL -->|Angle| SERVO
    SERVO --> VEHICLE
    VEHICLE --> IMU
    IMU --> YAW
    YAW --> SUM
```

**Yaw Rate Reference Calculation:**
```
If |R_curvature| ≥ 10m:
    ω_ref = 0                    (straight line)
Else:
    ω_ref = v_linear / R_curvature   [rad/s]
```

---

## PID Controller with Anti-Windup

The firmware implements a PID controller with **back-calculation anti-windup** to prevent integral term saturation:

```mermaid
flowchart LR
    subgraph INPUTS
        R[/"r(t)<br/>Reference"/]
        Y[/"y(t)<br/>Measurement"/]
    end

    subgraph ERROR
        SUM1(("+<br/>-"))
        E[/"e(t)"/]
    end

    subgraph PID_TERMS
        P["P = Kp × e"]
        I["I += Ki × Tc × e"]
        D["D = Kd/Tc × Δe"]
    end

    subgraph SATURATION
        SUM2((Σ))
        SAT{{"Saturate<br/>[u_min, u_max]"}}
    end

    subgraph ANTI_WINDUP["Anti-Windup"]
        DIFF((−))
        KB["× Kb × Tc"]
        CORR[/"I_correction"/]
    end

    subgraph OUTPUT
        U[/"u(t)<br/>Control Signal"/]
    end

    R --> SUM1
    Y --> SUM1
    SUM1 --> E
    E --> P
    E --> I
    E --> D
    P --> SUM2
    I --> SUM2
    D --> SUM2
    SUM2 -->|u_unsat| SAT
    SAT --> U
    SUM2 --> DIFF
    U --> DIFF
    DIFF --> KB
    KB --> CORR
    CORR -.->|Feedback| I
```

---

## State Machine

```mermaid
stateDiagram-v2
    [*] --> BOOT

    BOOT: Initialize Hardware
    BOOT: Configure Timers & GPIO
    BOOT: Setup UART DMA

    CALIBRATION: Wait for IMU Calibration
    CALIBRATION: LED Blinking

    IDLE: Motor = 0, Servo = Neutral
    IDLE: PID Reset
    IDLE: Transmit Telemetry

    RUNNING: Control Loop Active (100 Hz)
    RUNNING: Read Sensors
    RUNNING: Compute PID
    RUNNING: Update Actuators
    RUNNING: Transmit Telemetry

    BOOT --> CALIBRATION: Init Complete
    CALIBRATION --> IDLE: IMU Calibrated
    IDLE --> RUNNING: Button Press AND enable=1
    RUNNING --> IDLE: Button Press OR enable=0
```

---

## Communication Protocol

### Received Data (RX) - From Raspberry Pi

| Field | Type | Unit | Description |
|-------|------|------|-------------|
| `enable` | int | - | 0=stop, 1=active |
| `speed_ref` | float | m/s | Target linear velocity (max ±0.6) |
| `curvature_ref` | float | m | Curvature radius (+right, -left) |

**Format:** `"enable,speed_ref,curvature_ref\n"`
**Example:** `"1,0.25,2.5\n"`

### Transmitted Data (TX) - To Raspberry Pi

| Field | Unit | Description |
|-------|------|-------------|
| `gyro_z` | deg/s | Angular velocity (Z-axis) |
| `speed` | m/s | Current linear velocity |
| `servo_angle` | deg | Current steering angle |
| `quat_x/y/z/w` | - | Orientation quaternion |

**Format:** `"gyro_z,speed,servo_angle,quat_x,quat_y,quat_z,quat_w\n"`

---

## Kalman Filter

A 1D Kalman filter is applied to encoder readings for noise reduction:

```mermaid
flowchart LR
    subgraph PREDICTION
        X_PRED["x̂_pred = x̂_prev"]
        P_PRED["P_pred = P_prev + Q"]
    end

    subgraph UPDATE
        K["K = P_pred / (P_pred + R)"]
        X_EST["x̂_est = x̂_pred + K(z - x̂_pred)"]
        P_EST["P_est = (1-K) × P_pred"]
    end

    subgraph PARAMS["Parameters"]
        Q["Q = 0.1<br/>Process Noise"]
        R["R = 100<br/>Measurement Noise"]
    end

    X_PRED --> K
    P_PRED --> K
    K --> X_EST
    K --> P_EST
```

**Cutoff:** If |RPM_raw| ≤ 25 → RPM_filtered = 0 (dead zone)

---

## IMU Redundancy

```mermaid
flowchart LR
    subgraph PRIMARY["Primary IMU"]
        IMU1["BNO055 #1<br/>Address: 0x29"]
    end

    subgraph BACKUP["Backup IMU"]
        IMU2["BNO055 #2<br/>Address: 0x28"]
    end

    subgraph LOGIC["Failover Logic"]
        CHECK{{"I2C OK?"}}
        SWITCH["Switch Source"]
    end

    subgraph OUTPUT
        DATA[/"Gyro + Quaternion<br/>Data"/]
    end

    IMU1 --> CHECK
    CHECK -->|Yes| DATA
    CHECK -->|No| SWITCH
    SWITCH --> IMU2
    IMU2 --> DATA
```

---

## Configuration Parameters

### Vehicle Parameters (`vehicleConfig.h`)

| Parameter | Value | Description |
|-----------|-------|-------------|
| `WHEEL_RADIUS` | 0.033 m | Wheel radius |
| `TRANSMISSION_RATIO` | 0.4667 | Gear ratio (28/60) |
| `DIFFERENTIAL_RATIO` | 0.294 | Differential ratio (10/34) |
| `ENCODER_PPR` | 16 | Pulses per revolution |
| `GEARBOX_RATIO` | 5.2 | Motor gearbox ratio |

### Traction PID

| Parameter | Value |
|-----------|-------|
| Kp | 1.0 |
| Ki | 2.3 |
| Kd | 0 |
| Sampling Time | 10 ms |
| Output Range | [-999, +999] |

### Steering PID

| Parameter | Value |
|-----------|-------|
| Kp | 60 |
| Ki | 90 |
| Kd | 0 |
| Kb (anti-windup) | 150 |
| Sampling Time | 10 ms |
| Output Range | [-43°, +43°] |

---

## Project Structure

```
BFMC2025/
├── Core/
│   ├── Inc/
│   │   ├── main.h              # Pin definitions, GPIO mapping
│   │   ├── vehicleConfig.h     # Vehicle & PID parameters
│   │   ├── PID.h               # PID controller structure
│   │   ├── bno055.h            # BNO055 IMU driver
│   │   ├── bh1750.h            # Light sensor driver
│   │   └── utils.h             # Utility functions
│   │
│   ├── Src/
│   │   ├── main.c              # Main logic, control loop
│   │   ├── PID.c               # PID implementation
│   │   ├── bno055.c            # BNO055 driver
│   │   ├── bh1750.c            # BH1750 driver
│   │   └── utils.c             # CSV parser, utilities
│   │
│   └── Startup/
│       └── startup_stm32f401retx.s
│
├── Drivers/                    # STM32F4xx HAL
├── Debug/                      # Build artifacts
├── BFMC2025.ioc               # STM32CubeMX configuration
└── STM32F401RETX_FLASH.ld     # Linker script
```

---

## Build & Flash

### Requirements
- STM32CubeIDE 1.13+
- STM32CubeMX (for `.ioc` modifications)
- ST-LINK/V2 (or integrated on Nucleo board)

### Build
```bash
# From STM32CubeIDE
Project → Build Project (Ctrl+B)
```

### Flash
```bash
# From STM32CubeIDE
Run → Run As → STM32 C/C++ Application

# Or using ST-LINK CLI
st-flash write Debug/BFMC2025.elf 0x8000000
```

---

## Debug Configuration

### UART Debug Output
Connect a USB-Serial adapter to PA2/PA3 (USART2) at 921600 baud to view debug messages.

### Feature Flags (`main.c`)
```c
bool useRPI  = true;   // Enable RPI communication
bool useIMU1 = true;   // Enable primary IMU
bool useIMU2 = false;  // Enable backup IMU
bool useLUX  = false;  // Enable light sensor
```

---

## Technical Highlights

| Aspect | Implementation |
|--------|----------------|
| **Control Rate** | 100 Hz (10ms loop via TIM11) |
| **UART** | DMA-based RX for non-blocking operation |
| **Anti-Windup** | Back-calculation with Kb gain |
| **Safety** | Immediate stop on enable=0 or HW disable |
| **Sensor Fusion** | Kalman-filtered encoder + IMU gyroscope |

---

## Author

**Angjelo Libofsha** - Firmware Development
Developed for the **Bosch Future Mobility Challenge 2025**

---

## License

This project was developed for the BFMC 2025 competition.

