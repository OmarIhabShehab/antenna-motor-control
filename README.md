# Antenna and Motor Control

Two control systems, designed from the model up. One is a PI speed controller that runs a real DC motor from an Arduino. The other is a lag-lead compensator that points an antenna, in MATLAB and Simulink.

<p align="center"><img src="docs/bench.jpg" width="804" alt="The test bench: a geared DC motor with an encoder, a breadboard, an Arduino UNO, a red L298N motor driver and a bench power supply set to 12 V."></p>

**[Tune both controllers in your browser](https://omarihabshehab.github.io/antenna-motor-control/)** &nbsp;·&nbsp; **[Motor report, 18 pages](reports/Motor_Report.pdf)** &nbsp;·&nbsp; **[Antenna report, 49 pages](reports/Antenna_Report.pdf)**

## Motor speed

The motor turns at up to 113 rpm and needs 0.160 s to settle without a controller. The task was to settle in 80% of that time, 0.128 s, at 70% of the full speed.

<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/motor-step-dark.svg"><img src="docs/motor-step-light.svg" width="804" alt="Measured motor speed after a step. The plain PI controller overshoots to about 87 rpm and comes back slowly. The final controller rises to the requested 79 rpm with little overshoot."></picture></p>

<p align="center"><sub>Measured on the motor. Thin lines are the three steps of each recording, thick lines are their averages.</sub></p>

The plain PI controller was designed by pole-zero cancellation on the identified model, $G(s) = 0.4439/(0.0401s + 1)$ rpm per PWM count. It overshot by 10%, and the reason is in this curve:

<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/speed-curve-dark.svg"><img src="docs/speed-curve-light.svg" width="804" alt="Steady speed against PWM. The measured curve starts at PWM 50, rises steeply and flattens. The linear model is a straight line far below it."></picture></p>

The linear model expects the motor to need PWM 179 to hold 79 rpm. The motor needs 100, so the integrator collects too much during the rise. Slowing down has its own problem. With PWM on the enable pin the bridge switches off instead of braking, and the motor coasts.

The final controller keeps the same gains, $K_p = 2.816$ and $K_i = 70.3$, and adds three things:

1. **Braking.** A negative output drives the motor in reverse.
2. **Feedforward.** The output starts from the PWM that holds the requested speed, read from the measured curve.
3. **Conditional integration.** The integrator runs only when the error is below 10%.

| Speed | Controller | Settling time of each step | Average overshoot |
|---|---|---|---|
| 70% | Plain PI | 0.23, 0.24, 0.22 s | 10.3% |
| 70% | With braking | 0.23, 0.22, 0.23 s | 8.1% |
| 70% | **Final** | 0.21, 0.10, 0.13 s | 3.5% |
| 50% | Plain PI | 0.19, 0.20, 0.18 s | 12.4% |
| 50% | **Final** | 0.09, 0.11, 0.09 s | 2.5% |
| 90% | Plain PI | 0.32, 0.26, 0.26 s | 5.4% |
| 90% | **Final** | 0.12, 0.13, 0.11 s | 2.2% |

Six of the nine steps with the final controller settle within 0.128 s, and two more take 0.13 s. The samples are 0.01 s apart. Settled means that the speed stays within one encoder count, 3.08 rpm, of its final value. A target of 0.048 s was out of reach, because the motor cannot accelerate faster than it does at full PWM.

The report gives 0.116 s for the final controller at 70%. That is the average of the second and third steps: its script leaves out the first step when a recording ends on a rising edge. The table above counts every step, with [`each_step.m`](motor/matlab/each_step.m).

## Antenna position

A potentiometer sets the direction, and a motor turns the antenna through gears. The model of the loop is

```math
G(s) = \frac{76.39\,K}{s\,(s+1.48)(s+150)}
```

and it is stable for gains up to 440. The antenna had to meet three requirements together, and no single gain can:

| | Requirement | Gain only, K = 6.404 | Designed by hand | Final |
|---|---|---|---|---|
| Overshoot | 25% or less | 25.0% | 26.9% | **22.7%** |
| Settling time | 2 s or less | 4.66 s | 2.31 s | **1.77 s** |
| Velocity constant | 20 s⁻¹ or more | 2.20 | 20.00 | **20.05** |

The first compensator was worked out by hand on the root locus. It was then tuned in `sisotool` to

```math
G_c(s) = 42\,\frac{(s+1.48)(s+0.05)}{(s+4.2)(s+0.0127)}
```

<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/antenna-step-dark.svg"><img src="docs/antenna-step-light.svg" width="804" alt="Simulated antenna angle after a step. With a gain only it peaks after 1.9 seconds and settles after 4.7. With the lag-lead compensator it peaks after 0.8 seconds and settles before 2."></picture></p>

This part is a simulation with linear parts. A step of 1 rad asks for 134 V at the compensator output. A real amplifier would reach its limit first, and the antenna would turn more slowly.

## Checks

`tests/check_results.m` runs the whole project and compares it with the reports. It does not need the motor: the motor analysis starts again from the recorded runs.

| Part | Compared with | Numbers |
|---|---|---|
| Antenna design in MATLAB | Antenna report, and the Simulink model of the same loop | 13 |
| Motor model and nine recorded runs | Motor report and the table above | 23 |
| JavaScript version on the web page | Both reports and the table above | 59 |
| Antenna design in Python | `tests/independent_check.py`, written without the MATLAB code | read side by side |

The Simulink and MATLAB versions of the antenna differ by less than 0.000002 rad.

```matlab
addpath('tests')
check_results            % about two minutes
```

## Run it

You need MATLAB R2025a or newer with the Control System Toolbox. Simulink is needed for the models only. With the System Identification Toolbox, the motor script also prints a second fit of the model.

```matlab
cd antenna/matlab
Main                     % every antenna result and figure, and the Simulink models

cd ../../motor/matlab
Replay_Recorded          % every motor result, from the recorded runs
```

To run the motor itself:

1. Connect ENA to pin 9, IN1 to pin 8, IN2 to pin 7 and the encoder to pins 2 and 3. Join the grounds of the Arduino, the L298N and the 12 V supply.
2. Upload [`speed_lab.ino`](motor/arduino/speed_lab/speed_lab.ino) and close the Serial Monitor. The sketch runs the controller every 0.01 s and stops the motor if the encoder stops counting.
3. Set the port in `bonus_params.m` and run `Main_Bonus`. It takes about four minutes of motor time.

`Lab4_OpenLoop_HW.slx` and `Lab4_PI_HW.slx` run the motor from Simulink instead, with the Simulink Support Package for Arduino Hardware. They need a sample time of 0.2 s, which is too slow for this target.

## Files

| Path | Contents |
|---|---|
| `motor/arduino/` | The sketch for every experiment, and a wiring test for the encoder |
| `motor/matlab/` | One script for each step, from the first direction test to the final controller |
| `motor/data/` | The recorded runs, sampled every 0.01 s |
| `motor/simulink/`, `antenna/simulink/` | Simulink models, and the scripts that build them |
| `antenna/matlab/` | One script for each question, from the model to the final design |
| `antenna/results/`, `motor/results/` | Figures, logs and results |
| `site/` | The web page |
| `tests/`, `tools/` | The checks, and the scripts that made the charts here and the data for the page |

The reports use the original folder names, for example `02_MATLAB` for `antenna/matlab` and `06_Bonus_Speed_Control` for `motor`.

## Team

Control Systems (CIE 318), Zewail City, Fall 2026.

[Mohamed Tamer](https://github.com/MohamedO6), Omar Ihab, Mazen Adel and Omar Elsayed.
