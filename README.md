# Control systems: magnetic levitation and a Towercopter

Two control projects from *Análisis de Sistemas de Control*, Universidad de los Andes, 2026:

1. **[Maglev](#1-maglev-vibration-isolation-for-a-cnc-table)**: modelling, linearisation and
   PID control of an inherently unstable magnetic-levitation table, in MATLAB and Simulink.
2. **[Towercopter](#2-towercopter-height-control-on-real-hardware)**: system identification and
   PID height control of a propeller on a vertical rail, running on an ESP32.

---

## 1. Maglev: vibration isolation for a CNC table

*Team of two: Luis Felipe Solano and Camilo Perea.*

The idea is to float the rotary table of a high-precision CNC machine on an electromagnet, so
that machining vibrations don't reach the part. The brief asked for a real SISO system of at
least third order, a realistic nonlinear model in Simulink, a linear model from first
principles, a comparison of the two, and a controller.

### Model

The parameters are based on real equipment. The table mass (30.6 kg) is the average of
commercial CNC rotary tables, and the electromagnet's resistance and inductance are typical of
industrial coils. The nonlinear model couples:

- the **mechanics** of the table: gravity, viscous damping and the magnetic force
  `F = C·i²/z²`;
- the **electrical** dynamics of the coil, whose inductance depends on the gap:
  `L(z) = L₀ + L₁/z`.

Linearising around the operating point (z₀ = 50 mm, i₀ and V₀ from the force balance) gives a
**third-order transfer function** with one pole in the right half-plane at **+19.8 rad/s**.
Without feedback the table either falls or slams into the magnet.

<p align="center">
  <img src="maglev/media/open-loop.png" width="45%" alt="Open-loop behaviour of the maglev: the position diverges">
  <img src="maglev/media/poles.png" width="45%" alt="Open-loop and closed-loop poles">
</p>

### Controller

A PID acting on the coil voltage around V₀ (Kp = 30 V/m, Ki = 20 V/(m·s), Kd = 10 V·s/m), with
a filter on the derivative term (τ = 5 ms) to keep sensor noise out of the coil, and integral
anti-windup. It was validated on the **nonlinear** model, not just the linear one:

| Test | Result |
|---|---|
| Step 45 → 50 mm: overshoot | 3.58 % |
| Settling time (±2 %) | 0.175 s |
| Steady-state error | 0.002 mm |
| Reference tracking, worst transient | ±0.05 mm, settles in < 0.3 s per step |
| Machining vibration (3 N at 50 Hz + 1.5 N at 100 Hz): peak error in steady state | ≈ 1.1 µm |

<p align="center">
  <img src="maglev/media/step-response.png" width="32%" alt="Step response 45 to 50 mm: nonlinear plant vs linear model">
  <img src="maglev/media/reference-tracking.png" width="32%" alt="Tracking a variable reference">
  <img src="maglev/media/disturbance-rejection.png" width="32%" alt="Position error under 50 + 100 Hz disturbance, in micrometres">
</p>

A simple PID gives little attenuation right at the machining frequencies (2–3 dB). For more
rejection in specific bands, the next step would be robust H∞ control.

**Files:** [`maglev/maglev_pid.m`](maglev/maglev_pid.m) (model, linearisation, PID, every test
and figure) and [`maglev/maglev_simulink.slx`](maglev/maglev_simulink.slx) (Simulink model).

---

## 2. Towercopter: height control on real hardware

A brushless motor and propeller slide on a vertical rail. An ultrasonic sensor (HC-SR04)
measures the height, and an ESP32 drives the motor's ESC.

1. **Identification:** a second-order model of height versus throttle, fitted from open-loop
   step data.
2. **Design:** P, PI and PID controllers, with the PID tuned by **Internal Model Control (IMC)**,
   compared in simulation.
3. **Implementation:** the controller is built in Simulink and **code-generated straight onto
   the ESP32**. It was then run on the rig, and the measured response compared with the
   simulation.

<p align="center">
  <img src="towercopter/media/pid-kick-experiment.png" width="49%" alt="Measured height and control signal with the IMC-tuned PID on the rig">
  <img src="towercopter/media/sensor.png" width="40%" alt="Ultrasonic height sensor readings">
</p>

**Files:**
- [`towercopter/towercopter_design.mlx`](towercopter/towercopter_design.mlx): identification,
  IMC tuning and the experiment-versus-simulation plots.
- [`towercopter/towercopter_pid_kick_esp32.slx`](towercopter/towercopter_pid_kick_esp32.slx):
  the Simulink controller deployed to the ESP32.
- [`towercopter/firmware/`](towercopter/firmware/): PlatformIO bench test for the sensor and the
  ESC arming sequence.

The code comments are in Spanish (the course language).
