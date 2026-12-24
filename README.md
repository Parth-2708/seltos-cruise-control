# Cruise control for a Kia Seltos

A simulated cruise controller for a Kia Seltos, built in MATLAB and Simulink. The controller is a PI controller with a power-limited engine and anti-windup, written as code that runs every 0.02 s.

**Main result:** when the set speed jumps from 60 to 100 km/h, anti-windup cuts the overshoot from 10.2 km/h to 0.9 km/h, and the settling time from 19.4 s to 6.3 s.

![Speed with anti-windup off and on](figures/fig1_antiwindup.png)

## Results

The set speed changes from 60 to 100 km/h at 10 s. A 5% hill starts at 80 s.

| Test | Peak (km/h) | Time to 98 km/h (s) | Settles within ±2 km/h (s) | Peak acceleration (m/s²) | Lowest on hill (km/h) |
| --- | --- | --- | --- | --- | --- |
| No anti-windup | 110.2 | 5.4 | 19.4 | 2.85 | 97.8 |
| **Anti-windup** | **100.9** | 6.4 | **6.3** | 2.85 | 97.8 |
| Anti-windup + 1.5 m/s² ramp | 103.5 | 8.1 | 16.8 | 1.68 | 97.8 |
| Car 20% heavier | 101.1 | 7.5 | 7.5 | 2.36 | 97.5 |
| Air drag 20% higher | 100.7 | 6.5 | 6.5 | 2.83 | 97.9 |
| Air drag 20% lower | 101.0 | 6.2 | 6.2 | 2.87 | 97.8 |

- Anti-windup has a small cost: the car reaches 98 km/h about 1 s later.
- The same gains still work when the car's mass or drag is 20% different from the design values.
- Ramping the set speed cuts peak acceleration by 41%, but overshoot rises to 3.5 km/h.

![Same controller on different cars](figures/fig3_robustness.png)

## How it works

**1. Car model**

`m dv/dt = F - 0.5 rho Cd A v^2 - Crr m g cos(theta) - m g sin(theta)`

**2. Drag values.** `Cd` and `Crr` are fitted to official EPA road-load data in `fit_roadload.m`.

**3. Controller gains.** Air drag is linearized at 90 km/h. The gains are then calculated for a damping ratio of 1 and a natural frequency of 0.3 rad/s, which gives Kp = 870 and Ki = 135.

**4. Controller.** Every 0.02 s it:
- finds the speed error
- calculates the force it wants (PI)
- limits that force to what the engine can give (power ÷ speed)
- stops adding to the integral while the force is stuck at a limit (anti-windup)

## Run it

You need MATLAB, Simulink and Control System Toolbox. Open MATLAB in this folder and type:

```matlab
run_tests
```

It runs all six tests and saves the table and figures in `figures/`.

| File | What it does |
| --- | --- |
| `seltos_params.m` | Car, test and controller settings |
| `fit_roadload.m` | Fits `Cd` and `Crr` to the EPA data |
| `design_pi.m` | Calculates Kp and Ki |
| `run_tests.m` | Runs all tests and draws the figures |
| `models/seltos_cruise_v2.slx` | The Simulink model |
| `learning/` | Earlier practice models |

## Where the numbers come from

| Value | Source |
| --- | --- |
| Cd = 0.412, Crr = 0.0098 | Fitted to EPA data for the 2021 US Seltos 2.0L. These are effective values, because the data gives only the total drag |
| Mass = 1,500 kg | Estimated: car plus two people |
| Frontal area = 2.45 m² | Estimated |
| Power at the wheels = 76 kW | 115 PS engine, assuming about 10% drivetrain loss |

Drag data: [EPA 2021 test car list](https://www.epa.gov/system/files/documents/2022-04/21-tstcar-2022-04-15.xlsx)

## Limits

- This is a simulation only. It hasn't been tested on a real car.
- The drag data is for an older US model with a 2.0L engine. The simulated car has a 1.5L engine.
- The engine force changes instantly. Engine and gearbox delays aren't modelled.
- The controller can't brake.

## Next step

Run the same controller on an Arduino with a DC motor and an encoder.

---

Parth Sehgal, B.Tech Mechanical Engineering (3rd year), IIT Jammu. Built with guidance from an AI assistant (Claude).
