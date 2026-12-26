# Two-Tank Level Control: Simulink, PLC and AI

An end-to-end control and automation project built around one nonlinear plant, a two-tank liquid level system. The same system is modeled and controlled in Simulink, implemented on a Siemens PLC, connected through industrial communication to SCADA/HMI, and extended with machine-learning-based anomaly detection.

**Control objective:** regulate the water level in Tank 2 by manipulating the pump that feeds Tank 1.

## Highlights

- Nonlinear plant built from first principles (mass balance and Bernoulli outflow), not a fitted transfer function.
- Linearized at an operating point; the resulting model is checked against hand calculation.
- PID designed against explicit specs using root locus, then verified with stability margins and on the nonlinear model with a saturating, lagged pump.
- Open-loop settling is about 790 s. The PID meets 0% overshoot and 275 s settling on the linear model.
- Actuator saturation (integrator windup, fixed with clamping anti-windup) and a 25% extra-outflow disturbance are tested on the nonlinear model.
- The plant is re-implemented in SCL on a simulated S7-1500 and validated against hand calculations before any controller is added.
- Simulink PID gains are converted to Siemens `PID_Compact` (unit change to percent, ISA form) and the step responses are measured with CPU traces and compared with Simulink.
- Model-based design is compared with `PID_Compact` automatic tuning on a plant with asymmetric valves: 119 s against 192 to 217 s settling, with very different pump and Tank 1 behavior.

| Phase | Folder | Status |
|---|---|---|
| 1. Modeling and control design (MATLAB/Simulink) | `01-simulink-modeling/` | Complete |
| 2. PLC implementation (TIA Portal + PLCSIM) | `02-plc-tia-portal/` | Complete |
| 3. SCADA/HMI and communication (Modbus, OPC-UA, MQTT) | `03-scada-communication/` | Planned |
| 4. AI layer (anomaly detection, system identification) | `04-ai-anomaly-detection/` | Planned |
| 5. Integrated final project | `05-final-project/` | Planned |

Dated history lives in [`docs/progress-log.md`](docs/progress-log.md). Open work is tracked in the repository's Issues.

## Repository structure

```
two-tank-control-plc-ai/
├── 01-simulink-modeling/
│   ├── TankModel.slx          nonlinear plant + closed-loop PID model
│   ├── params.m               physical parameters, operating point, PID values
│   ├── linearize_tanks.m      linearization at the operating point
│   ├── design_controller.m    P, PI and PID design on the linear plant
│   ├── design_controller_asym.m  PID design for the asymmetric-valve plant
│   ├── stability.m            margins, gain sweep, pump-lag sensitivity
│   ├── sys_lin.mat            saved linearized model
│   └── figures/
├── 02-plc-tia-portal/
│   ├── TwoTank_PLC_*.zap19    TIA Portal project archive (latest milestone)
│   ├── FB_TwoTank.scl         plant model (exported source)
│   ├── CycInt_100ms.scl       OB30: plant, start-up sequence, controllers, selector
│   ├── Process_DB.db          process data block (exported source)
│   └── figures/               traces, measurements, watch table, start-up video
├── 03-scada-communication/
├── 04-ai-anomaly-detection/
├── 05-final-project/
├── docs/
│   └── progress-log.md
└── README.md
```

## Getting started

### Phase 1: Simulink

Requires MATLAB, Simulink and Simulink Control Design.

1. Open MATLAB in `01-simulink-modeling/`.
2. Run `params.m` to load parameters.
3. Open `TankModel.slx` to simulate the nonlinear plant and closed loop.
4. Run `linearize_tanks.m` to regenerate `sys_lin.mat`, then `design_controller.m` and `stability.m` for the control analysis. `design_controller_asym.m` repeats the design for the asymmetric-valve plant of Phase 2 (set `a2 = 0.75*a1` in `params.m`).

### Phase 2: TIA Portal

Requires TIA Portal V19 and PLCSIM (PLCSIM Advanced V6.0 for time scaling).

1. Retrieve the project archive in `02-plc-tia-portal/` (**Project > Retrieve**). Set your own protection password when TIA Portal asks.
2. Compile `PLC_1`, start the simulator and download with **Start all**. In PLCSIM Advanced create an instance, set online access to PLCSIM and download to it.
3. The start-up sequence in OB30 releases the loop to automatic after 10 s. Add `WT_Tank` to the online view, then change `"Process_DB".setpoint` to run a step and `"Process_DB".ctrl_sel` to select a controller.

---

## The system

```
Pump -> Qin -> [Tank 1, h1] -> Q1 (valve 1) -> [Tank 2, h2] -> Q2 (valve 2) -> drain
                                                  ^
                                            level sensor (h2)
```

Cascade configuration: Tank 1 drains one-way into Tank 2, which drains to atmosphere. Tank 2's level does not affect Tank 1.

# Phase 1: Modeling and control design

### Plant model

Mass balance:

```
A1 * dh1/dt = Qin - Q1
A2 * dh2/dt = Q1 - Q2
```

Bernoulli outflow, the source of the nonlinearity:

```
Q1 = k1 * sqrt(h1),   k1 = Cd1 * a1 * sqrt(2g)
Q2 = k2 * sqrt(h2),   k2 = Cd2 * a2 * sqrt(2g)
```

Each tank is a Simulink subsystem (Sum, 1/A gain, Integrator, Sqrt, Gain, with the outflow fed back to the Sum). Tank 1's outflow is Tank 2's inflow. All constants come from `params.m`.

**Actuator path.** The controller produces a flow command. It is divided by `k_pump` to give a voltage, limited to 0 to 10 V (as a PLC analog output would be), multiplied by `k_pump` to give flow, and passed through a first-order pump lag (tau = 2 s) into Tank 1. The model uses a maximum solver step of 1 s, because the fast pump lag and the slow tanks otherwise produce numerical ripples.

| Parameter | Symbol | Value |
|---|---|---|
| Tank cross-section | A1, A2 | 0.02 m^2 |
| Valve orifice area | a1, a2 | 0.5e-4 m^2 |
| Discharge coefficient | Cd1, Cd2 | 0.6 |
| Lumped outflow coefficient | k1, k2 | 1.3288e-4 |
| Pump max flow | Qmax | 9e-5 m^3/s |
| Pump voltage range | Vmax | 10 V |
| Pump time constant | tau_pump | 2 s |

The model was validated by checking steady states against hand-calculated values: with unit constants, and with the realistic parameters, where both tanks settle at 0.2 m in about 1200 s.

### Operating point

| Quantity | Value |
|---|---|
| Tank 2 level (target) | 0.20 m |
| Tank 1 level | 0.20 m (equal because k1 = k2) |
| Pump flow Qin* | 5.94e-5 m^3/s |
| Equivalent pump voltage | 6.60 V (0 to 10 V range) |

### Linearization

Linearized at the operating point with `linio` and `linearize`. States are deviations `[dh1; dh2]`, the input is the deviation in pump flow, the output is `dh2`.

```
A = [ -0.007428        0
       0.007428  -0.007428 ]
B = [ 50; 0 ]    C = [ 0  1 ]    D = 0
```

- Each nonzero A entry is `k / (2*sqrt(h*) * A)`, the slope of the sqrt curve at the operating point divided by the tank area.
- A(1,2) = 0 reflects the one-way cascade. B(1) = 1/A1.
- Resulting transfer function: `G(s) = 0.3714 / (s + 0.007428)^2`. It is two identical first-order lags (about 135 s each) with DC gain 6731, and no integrator.
- Poles and DC gain match hand calculation.
- The model is valid for small deviations around 0.2 m and degrades far from it, for example near empty where the sqrt curve is much steeper.

### Controller design

**Specification (Tank 2 level)**

| Spec | Target |
|---|---|
| Steady-state error | 0 |
| Overshoot | <= 10% |
| Settling time (2%) | <= 400 s |
| Pump command | within 0 to Qmax |

**Results on the linear plant (unit step)**

| Controller | Overshoot | Settling time | Final value |
|---|---|---|---|
| P (K = 2.8e-4) | 10.0% | n/a | 0.651 (35% steady-state error) |
| PI (Kp = 0.000186, Ki = 0.005 * Kp) | 6.0% | 636 s | 1.000 |
| PID (K = 0.03) | 0% | 275 s | 1.000 |

![P, PI and PID step responses on the linear plant](01-simulink-modeling/figures/p_pi_pid_step.png)

*Unit step on the linear plant. P settles at the wrong value, PI removes the error but is slow, PID is fastest with no overshoot.*

**Why each step was needed**

- On the root locus the double plant pole splits vertically, so its real part stays at -0.0074 for any gain. A P controller can therefore never be faster than the plant, and since the plant has no integrator it always leaves steady-state error.
- PI removes the steady-state error but stays limited to roughly open-loop speed.
- PID places its two zeros on the plant's double pole (pole-zero cancellation) and adds a derivative filter at 0.05 rad/s. Closed-loop poles land at -0.0168 and -0.0333, both real, which meets all three specs.
- Equivalent standard-form gains: Kp = 4.13e-4, Ki = 1.66e-6, Kd = 2.17e-2, so Ti is about 249 s and Td about 53 s. These are in flow-per-metre units and must be rescaled for the PLC.

### Stability margins

For the PID at K = 0.03 with an ideal pump: phase margin 77.7 deg at 0.0109 rad/s, gain margin infinite (`stability.m`). The loop is then an integrator plus one lag, whose phase never reaches -180 deg.

![Bode plot with margins, ideal pump](01-simulink-modeling/figures/pid_bode_margins.png)

*Open loop, ideal pump: phase margin 77.7 deg, gain margin infinite.*

With the 2 s pump lag included: phase margin 76.5 deg, gain margin 49.4 (about 34 dB) at 0.158 rad/s. The lag is about 70 times faster than the tanks, so it barely costs phase margin, but it makes the gain margin finite. The large phase margin explains the 0% overshoot on the linear model (the nonlinear model shows a small overshoot, see below).

![Bode plot with margins, 2 s pump lag](01-simulink-modeling/figures/bode_margins_pid_with_pump_lag.png)

*Open loop with the 2 s pump lag: phase margin 76.5 deg, gain margin 49.4 at 0.158 rad/s.*

Raising the gain shrinks the phase margin and overshoot appears (linear model):

| K | Phase margin | Overshoot |
|---|---|---|
| 0.03 | 77.7 deg | 0% |
| 0.1 | 57.8 deg | 10.7% |
| 1 | 20.8 deg | 55.5% |

Sensitivity to pump lag (PID at K = 0.03):

| Pump time constant | Phase margin | Gain margin |
|---|---|---|
| none | 77.7 deg | infinite |
| 2 s | 76.5 deg | 49.4 |
| 20 s | 65.9 deg | 8.97 |

A slower actuator costs little phase margin (measured at the loop crossover, 0.011 rad/s) but a lot of gain margin, because it pulls the phase crossover down to lower frequencies where the loop gain is higher. The design remains well inside the usual limits (gain margin > 2, phase margin > 45 deg) even with a pump 10 times slower than assumed.

### Validation on the nonlinear model

The PID (Simulink PID block: parallel form, filtered derivative, output limits matching the pump range, clamping anti-windup) is closed around `TankModel.slx`. The operating-flow offset `Qin_ss` is added to the controller output, and the flow command passes through the actuator path described above.

| Setpoint step | Behavior |
|---|---|
| 0.20 to 0.22 m (2 cm) | Settles in about 246 s after the step (2% band), close to the 275 s predicted by the linear design. The pump stays inside its limit. |
| 0.20 to 0.25 m (5 cm) | The pump saturates at 10 V for about 35 s, then settles near 7.4 V (hand calculation: 7.38 V). With clamping anti-windup the level settles about 375 s after the step. Measured overshoot is 2.4% (peak 0.2512 m, run with a slower 20 s pump lag). Without anti-windup (earlier Transfer Fcn controller) the same step took about 650 s and overshot by 6%. |

![2 cm setpoint step on the nonlinear model](01-simulink-modeling/figures/nonlinear_pid_step_to_0.22m.png)

*0.20 to 0.22 m step at t = 100 s. Time in seconds, level in metres.*

| Without anti-windup | With clamping anti-windup |
|---|---|
| ![5 cm step, no anti-windup](01-simulink-modeling/figures/nonlinear_pid_step_to_0.25m.png) | ![5 cm step, clamping](01-simulink-modeling/figures/nonlinear_pid_step_to_0.25m_with_anti_windup.png) |

*5 cm step at t = 100 s. Without anti-windup the pump saturates and the integrator winds up (6% overshoot, about 650 s). With clamping the response settles in about 375 s.*

![Pump flow command versus flow with pump lag, 5 cm step](01-simulink-modeling/figures/pump_flow_command_vs_lag_5cm_step.png)

*Pump flow command (saturated at 9e-5 m^3/s) and delivered flow through the 2 s pump lag.*

The small overshoot on the large step arises because the pole-zero cancellation is exact only at the 0.2 m operating point, and the plant is slightly slower near 0.25 m. It stays inside the 10% spec.

**Disturbance rejection** (run with the ideal pump, before the pump chain and lag were added). An extra outflow valve on Tank 2 (25% of valve 2's coefficient, `kd_extra` in `params.m`) opens at t = 600 s while the setpoint is held at 0.2 m. Tank 2 dips by 31 mm (to 0.1687 m) and returns to the 2% band after about 496 s. The integrator raises the pump flow to 7.43e-5 m^3/s, matching the hand-calculated sum of both outflows, and Tank 1 settles near 0.31 m (calculated 0.3125 m; a linearized model would predict 0.300 m). The pump does not saturate. Recovery is slower than setpoint tracking (about 246 s) because the disturbance enters downstream of the pole-zero cancellation, so the plant's slow pole (135 s time constant) appears in the response. The plant poles moved to about -0.0059 and -0.0093 at the new operating point, yet the controller still recovered, consistent with the large phase margin.

![Tank levels during the disturbance test](01-simulink-modeling/figures/Tank_levels_at_disturbance.png)

![Pump flow during the disturbance test](01-simulink-modeling/figures/pump_flow_at_disturbance.png)

*Extra outflow valve opens at t = 600 s. Tank 2 dips by 31 mm and recovers, Tank 1 rises to about 0.31 m, and the pump flow settles at 7.43e-5 m^3/s.*

## Phase 1 assumptions and known limitations

- Ideal level sensor (no noise or delay). The pump is modeled as a first-order lag (tau = 2 s) with no dead zone or nonlinearity.
- Identical tanks and valves in this phase. Asymmetric valves split the two poles (see Phase 2).
- Physical level limits (empty and overflow) are not enforced in the integrators.
- The PID relies on pole-zero cancellation at the 0.2 m operating point. Large setpoint steps leave a small overshoot (2.4% for 5 cm), and behavior at operating points far from 0.2 m has not been tested.
- Disturbance recovery (about 496 s) is slower than setpoint tracking because the PID cancels the plant's slow poles, which a disturbance at Tank 2 bypasses. A design that does not rely on cancellation would recover faster.
- The disturbance test was run with an ideal pump and has not been repeated with the pump lag.

# Phase 2: PLC implementation (TIA Portal + PLCSIM)

The plant and the controller become two separate pieces of PLC code, as in a virtual-commissioning setup. The tank, pump and level sensor run as a function block, and a Siemens `PID_Compact` technology object controls them with the same scaling a real rig would use (percent of pump range out, level in metres in). Everything runs on a simulated S7-1500.

### Setup

| Item | Value |
|---|---|
| Engineering software | TIA Portal V19 |
| CPU | S7-1500 CPU 1511-1 PN, firmware V2.9 (simulated) |
| Simulators | PLCSIM for the plant validation and the 2 cm step; PLCSIM Advanced V6.0 with 5x virtual time scaling for the 5 cm steps |
| Plant model | `FB_TwoTank` (SCL), instance data block `FB_TwoTank_DB` |
| Controllers | `PID_Compact` technology objects |
| Execution | `CycInt_100ms` (OB30), cyclic interrupt every 100 ms, calls the plant and the controllers |
| Process data | `Process_DB`: setpoint, level, controller outputs, start-up and selector variables |
| Observation | Watch table `WT_Tank` and CPU traces |

TIA Portal V19 does not compile a CPU project until the protection password for confidential configuration data and the certificate manager settings are configured. Use your own password and keep it out of the repository.

### Plant model in SCL

The plant is the Phase 1 model written as one Euler step per call:

```
#q_pump := #q_pump + (#dt / #tau_pump) * (#u_volt * #k_pump - #q_pump);
#q1 := #k1 * SQRT(MAX(IN1 := #h1, IN2 := 0.0));
#q2 := #k2 * SQRT(MAX(IN1 := #h2, IN2 := 0.0));
#h1 := #h1 + #dt * (#q_pump - #q1) / #A_tank;
#h2 := #h2 + #dt * (#q1 - #q2) / #A_tank;
```

- Input `u_volt` (pump voltage, 0 to 10 V). Outputs `h1`, `h2`. `q_pump` (pump flow after the 2 s lag) is static memory.
- `dt = 0.1 s` is written into the block, so the block must run in a fixed-rate OB. It is called from OB30, which fires every 100 ms regardless of the main-cycle time. With `dt/tau_pump = 0.05` the integration error is negligible.
- `MAX(h, 0)` protects `SQRT` against a slightly negative level.
- Levels and pump flow start at the operating point, so the model starts parked (no artificial dip at start-up).
- Constants are the Phase 1 values: A = 0.02 m^2, k_pump = 9e-6 (m^3/s)/V, tau_pump = 2 s, k1 = 1.3288e-4. The valve 2 coefficient is covered under asymmetric valves below.

**Validation (symmetric valves, before any controller)**

| Check | Result | Reference |
|---|---|---|
| Parked at 6.603 V | Levels flat at 0.2 m (drift about 2 um from the rounded start value) | Operating point from Phase 1 |
| Open-loop step to 7.0 V | Both levels settle at 0.22477 and 0.22476 m, pump flow 6.2999e-5 m^3/s | Hand calculation (6.3e-5 / 1.3288e-4)^2 = 0.2248 m |
| Return from 7.0 V to 6.603 V | h2 within 1 mm of 0.2 m after about 10 to 12 min (stopwatch) | About 11 min expected from two 135 s time constants |

![Open-loop 7 V step in PLCSIM](02-plc-tia-portal/figures/plcsim_open_loop_7V_step_watchtable.png)

*Watch table after the 7.0 V open-loop step: both levels at the hand-calculated 0.2248 m.*

Calling the block from OB1 instead of OB30 made the plant run far faster than real time (levels moved in 10 to 20 s instead of minutes), because OB1 runs every few milliseconds while the block assumes 100 ms per call.

### Controller on the PLC

`PID_Compact` outputs the total pump command in percent and uses the ISA form, so the Phase 1 gains (flow units, parallel form) were converted:

| Quantity | Phase 1 (Simulink PID block) | PID_Compact |
|---|---|---|
| Proportional gain | Kp = 4.13e-4 (m^3/s)/m | 459 %/m (Kp / Qmax x 100) |
| Integral action time | Ki = 1.66e-6 | Ti = Kp/Ki = 249 s |
| Derivative action time | Kd = 2.17e-2 | Td = Kd/Kp = 53 s |
| Derivative filter | pole at 0.05 rad/s (20 s) | delay coefficient 0.38 (20 s / Td) |
| Weightings | none | proportional 1.0, derivative 1.0 |
| Output limits | -Qin_ss to Qmax - Qin_ss | 0 to 100 % (0 to 10 V) |

Process value limits are 0 to 0.5 m with warning limits at 0.05 and 0.4 m. Signal path in OB30: `level_h2` is copied from the tank model (the place where a scaled analog input would go on a real rig), and the PID output in percent is multiplied by 0.1 to give the pump voltage.

**No `Qin_ss` on the PLC.** In Simulink the PID produced a deviation and the operating flow `Qin_ss` was added afterwards. `PID_Compact` produces the full output, so the baseline is carried by its integrator.

**Start-up sequence.** An empty integrator would start the output near 0 % and drain the tank. OB30 therefore holds the controller in manual mode at the operating-point output for 10 s of PLC time, pulses `ErrorAck` for one cycle at 9 s to clear the latched sampling-time error (`ErrorBits` 16#0800) that appears after a download, and then releases the loop to automatic. `PID_Compact` transfers bumplessly, so the output continues from the manual value. No operator action is needed after a CPU start. The start-up variables are non-retentive, so the sequence runs again after every restart.

```
IF NOT "Process_DB".auto_released THEN
    "Process_DB".manual_enable := TRUE;
    "Process_DB".startup_ticks := "Process_DB".startup_ticks + 1;
    "Process_DB".pid_ack := ("Process_DB".startup_ticks = 90);
    IF "Process_DB".startup_ticks >= 100 THEN
        "Process_DB".manual_enable := FALSE;
        "Process_DB".auto_released := TRUE;
    END_IF;
END_IF;
```

Recording of the sequence: [watchtable_automatic_startup_sequence.mp4](02-plc-tia-portal/figures/watchtable_automatic_startup_sequence.mp4) (`PID_Level.State` goes from 4, manual, to 3, automatic).

### Setpoint steps on the symmetric plant

The Phase 1 design (459 %/m, 249 s, 53 s) was run on the symmetric plant and measured with CPU traces. Settling uses a 2 % band of the step size (0.4 mm for 2 cm, 1 mm for 5 cm), counted from the setpoint change. Times are PLC time.

| Step | PLC | Simulink (Phase 1) |
|---|---|---|
| 0.20 to 0.22 m (2 cm) | Settling 243 s, overshoot 0.55 %, pump output peak about 99.6 %, final output 69.25 % (hand calculation 69.25 %) | Settling 246 s |
| 0.20 to 0.25 m (5 cm) | Pump saturated for 27 s, settling 300 s, overshoot 1.36 % | Settling 375 s with a 2 s pump lag; overshoot 2.4 % was measured with a 20 s lag, so the two overshoot values are not like-for-like |

Both steps meet the specification (overshoot at most 10 %, settling at most 400 s, pump within range). The 2 cm result agrees with Simulink within about 1 %. In the 5 cm step the saturated pump is handled by the built-in anti-windup of `PID_Compact`, with no large overshoot.

![2 cm step, PID Commissioning window](02-plc-tia-portal/figures/plc_pid_2cm_step_commissioning.png)

*2 cm step in the PID Commissioning window: the output jumps to about 99.6 % at the step and settles at 69.25 %.*

| 2 cm step, CPU trace | 2 cm step, cursor measurement |
|---|---|
| ![2 cm step trace](02-plc-tia-portal/figures/plc_pid_2cm_step_trace.png) | ![2 cm step measurement](02-plc-tia-portal/figures/plc_pid_2cm_step_trace_measurement.png) |

| 5 cm step, CPU trace | 5 cm step, cursor measurement |
|---|---|
| ![5 cm step trace](02-plc-tia-portal/figures/plc_pid_5cm_step_trace.png) | ![5 cm step measurement](02-plc-tia-portal/figures/plc_pid_5cm_step_trace_measurement.png) |

### Asymmetric valves

To test whether the design method is general, valve 2 was made smaller: `a2 = 0.75 * a1`, so `k2 = 0.75 * k1 = 9.966e-5` (the coefficient is proportional to the orifice area). Setting `a2 = a1` in `params.m` recovers the Phase 1 plant.

| Quantity | Value |
|---|---|
| Tank 2 level (target) | 0.20 m |
| Tank 1 level | 0.1125 m |
| Pump flow Qin* | 4.457e-5 m^3/s |
| Pump voltage | 4.95 V (49.5 % of range) |
| Linearized plant | G(s) = 0.4952 / (s^2 + 0.01548 s + 5.518e-5), DC gain 8975 |
| Plant poles | -0.0056 and -0.0099 rad/s (time constants about 180 s and 101 s) |

The linearization was repeated with `linio(..., 'openinput')` at the pump flow input so that the loop is cut at the point where the perturbation is injected. The poles are now different, so the pole-zero cancellation places one PID zero on each pole (`design_controller_asym.m`), with the derivative filter pole at 0.05 rad/s and K = 0.03. On the linear model this gives overshoot 0.07 %, settling 179 s and phase margin 74.1 deg, with infinite gain margin.

| Quantity | Simulink units | PID_Compact |
|---|---|---|
| Kp | 4.312e-4 (m^3/s)/m | 479.1 %/m |
| Ki / Ti | 1.655e-6 | 260.5 s |
| Kd / Td | 2.138e-2 | 49.6 s |
| Derivative delay coefficient | 20 s / Td | 0.40 |

At 0.25 m the plant poles move to about -0.0050 and -0.0089 rad/s, so the cancellation is only approximate there.

### Controller comparison on the asymmetric plant

Three `PID_Compact` instances share the same plant and setpoint. The Int `ctrl_sel` chooses which one drives the pump. The two unselected instances are held in manual mode with `ManualValue` equal to the pump command, so they always track the output and switching is bumpless (the same idea as a hot-standby controller).

| `ctrl_sel` | Instance | Gains |
|---|---|---|
| 0 | `PID_Level` | Phase 1 gains for the symmetric plant, kept as a reference |
| 1 | `PID_Level_A` | Model-based gains for the asymmetric plant (A = asymmetric) |
| 2 | `PID_Level_AB` | Gains found by `PID_Compact` fine tuning on the asymmetric plant (B = auto-tuned) |

```
CASE "Process_DB".ctrl_sel OF
    0: "Process_DB".pid_out_pct := "Process_DB".out_orig;
    1: "Process_DB".pid_out_pct := "Process_DB".out_A;
    2: "Process_DB".pid_out_pct := "Process_DB".out_AB;
END_CASE;
```

Each instance is called with `ManualEnable := start-up running OR ctrl_sel <> its own number`, which is what holds the unselected ones in manual.

The fine-tuning relay test (`PID_Compact` Commissioning > Tuning mode > Fine tuning) chose Kp = 17094.6 %/m, Ti = 36.1 s, Td = 9.17 s, derivative delay coefficient 0.1, proportional weighting 0.25, derivative weighting 0 and an algorithm sampling time of about 0.7 s.

![Parameters found by fine tuning](02-plc-tia-portal/figures/PID_tuning.png)

*PID parameters calculated by the block during fine tuning.*

**5 cm step (0.20 to 0.25 m), asymmetric plant, 1 mm band, PLC time**

| Design | Settling | Overshoot |
|---|---|---|
| Linear model, model-based | 179 s | 0.07 % |
| Simulink (nonlinear, 2 s pump lag), model-based | 193 s | 1.05 % |
| PLC, model-based, weightings b = 1, c = 1 | 217 s | 0.79 % |
| PLC, model-based, weightings b = 1, c = 0 | 192 s | 1.28 % |
| PLC, auto-tuned (fine tuning) | 119 s | 1.67 % |

| Model-based (b = 1, c = 1): trace | Model-based: cursor measurement |
|---|---|
| ![Controller A trace](02-plc-tia-portal/figures/plc_pid_5cm_step_asym_A_trace.png) | ![Controller A measurement](02-plc-tia-portal/figures/plc_pid_5cm_step_asym_A_trace_measurement.png) |

| Auto-tuned: trace | Auto-tuned: cursor measurement |
|---|---|
| ![Auto-tuned trace](02-plc-tia-portal/figures/plc_pid_5cm_step_asym_B_tuned_trace.png) | ![Auto-tuned measurement](02-plc-tia-portal/figures/plc_pid_5cm_step_asym_B_tuned_trace_measurement.png) |

*5 cm step on the asymmetric plant. The auto-tuned trace also shows the pump output and Tank 1 level.*

- **Method is general.** The pole-zero design carried over to a plant with two different poles. The PLC is within about 12 % of the Simulink settling time, and all variants meet the specification. The cause of the remaining difference was not isolated; candidates are the derivative filter and anti-windup structure of `PID_Compact`.
- **Derivative weighting.** Setting the derivative weighting to 0 stops the derivative acting on the setpoint jump. Settling improved from 217 s to 192 s and overshoot rose from 0.79 % to 1.28 %.
- **Auto-tuned loop.** It settles about 40 % faster than the model-based loop with 1.67 % overshoot, but it works the actuator hard. The pump output goes to 100 % after the step and to 0 % later in the transient, and Tank 1 peaks at 0.226 m against a final value of about 0.14 m. With Kp = 17094.6 %/m a sensor error of 1 mm would move the output by about 17 % through the proportional term. The simulated sensor is ideal, so this test cannot show noise problems. The model-based design is gentler on the pump and on Tank 1.

### PLCSIM Advanced and virtual time scaling

The tanks have time constants of 100 to 180 s, so real-time tests are slow. PLCSIM Advanced V6.0 (instance `TwoTank`, online access set to PLCSIM) was used with Virtual Time Scaling to shorten the 5 cm steps. OB30 still fires every 100 ms of PLC time, so `dt = 0.1` in the model and the PID sample time stay valid, and trace time axes are in PLC time.

- The scale was checked with a call counter in `FB_TwoTank`: about 1000 counts in 10 s of wall time at 10x.
- At 10x the CPU stopped after 1 to 2 minutes. The diagnostic buffer showed "Maximum program cycle time exceeded (150 ms)" followed by a time error with no OB80 present, so the CPU went to STOP. The PC could not keep up with the empty main cycle at that speed. The tests ran at 5x.
- After a program change that moves data blocks, an installed trace can become inconsistent with the one in the CPU (transfer error 1621:000014). Delete the trace from the device and install it again.

![PLCSIM Advanced Control Panel](02-plc-tia-portal/figures/using_advanced_simulator.png)

*PLCSIM Advanced Control Panel with the virtual time scaling slider.*

## Phase 2 assumptions and known limitations

- The plant is simulated inside the PLC. There is no real I/O, so the level is copied from the tank model and no analog scaling (4 to 20 mA, `NORM_X` / `SCALE_X`) is exercised.
- Ideal level sensor (no noise or delay), so the noise sensitivity of the auto-tuned gains was not tested. The pump is a first-order lag (tau = 2 s) with no dead zone.
- The step tests were run at 5x virtual time in PLCSIM Advanced (the 2 cm step at normal speed in PLCSIM). The PC is not a real-time system, so timing may differ from a physical CPU.
- A latched sampling-time error (`ErrorBits` 16#0800) is flagged after each download. The start-up sequence acknowledges it, but its cause was not investigated further.
- The PID design relies on pole-zero cancellation at 0.2 m. Only the 2 cm and 5 cm steps were tested; other operating points are untested. Each controller was measured with a single run per step.
- The 5 cm overshoot in Simulink for the symmetric plant (2.4 %) was measured with a 20 s pump lag, so it is not directly comparable with the PLC value (2 s lag). The symmetric 5 cm case has not been re-run in Simulink with the 2 s lag.
- The disturbance test of Phase 1 has not been repeated on the PLC.
- No OB80 (time-error OB) is configured, so a cycle-time overrun stops the CPU.
- Physical level limits (empty, overflow) are not enforced in the tank model.

## Tools

MATLAB / Simulink and Simulink Control Design (Phase 1). Siemens TIA Portal V19, PLCSIM and PLCSIM Advanced V6.0 (Phase 2). Python is planned for later phases.
