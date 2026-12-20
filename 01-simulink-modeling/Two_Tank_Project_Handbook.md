# Two-Tank Control Project: Handbook


**Written:** 19 Dec 2026, at the end of the Phase 1 session.

**Contents**
1. The project in one page
2. Key numbers
3. Step-by-step: what I did and how
4. How I used each tool (root locus, margins, linearization, ...)
5. Interview preparation (answers to the prepared questions + a 60-second summary)
6. Known limitations and open items
7. Where I am on the roadmap and what comes next
8. How I like to work with Claude (response style and step rules)
9. Repository and Git conventions

---

## 1. The project in one page

**Goal:** control the water level in Tank 2 by manipulating the pump that feeds Tank 1.

```
Pump -> Qin -> [Tank 1, h1] -> Q1 (valve 1) -> [Tank 2, h2] -> Q2 (valve 2) -> drain
                                                  ^
                                            level sensor (h2)
```

It is a **cascade**: Tank 1 drains one-way into Tank 2. I control Tank 1's inflow but care about Tank 2's level, and the two are connected by a valve whose flow follows a square-root law (Bernoulli), which is what makes the plant nonlinear.

**What was done (in order):**
1. Built the nonlinear plant in Simulink from first principles (mass balance + Bernoulli outflow).
2. Validated it against hand-calculated steady states.
3. Picked an operating point (h2 = 0.2 m) and linearized the model there.
4. Designed controllers on the linear model: P (steady-state error), PI (fixes error, still slow), PID with derivative action and pole-zero cancellation (meets all specs).
5. Checked stability margins with `margin()` and linked margin size to overshoot.
6. Put the PID on the nonlinear model with a saturating pump. A big step caused integrator windup; fixed it with clamping anti-windup.
7. Tested disturbance rejection (an extra outflow valve opening on Tank 2).

---

## 2. Key numbers

**Plant parameters** (`params.m`)

| Parameter | Value |
|---|---|
| Tank areas A1 = A2 | 0.02 m^2 |
| Valve orifice areas a1 = a2 | 0.5e-4 m^2 |
| Discharge coefficients Cd1 = Cd2 | 0.6 |
| Lumped coefficients k1 = k2 = Cd*a*sqrt(2g) | 1.3288e-4 |
| Pump max flow Qmax | 9e-5 m^3/s |
| Pump gain k_pump = Qmax/10 | 9e-6 (m^3/s)/V |

**Operating point:** h1 = h2 = 0.2 m, Qin* = Q1* = 5.94e-5 m^3/s, equivalent pump voltage 6.603 V (66% of range).

**Linearized model** (states are deviations [dh1; dh2], input is deviation in pump flow, output is dh2):

```
A = [ -0.007428        0        B = [ 50     C = [ 0  1 ]    D = 0
       0.007428  -0.007428 ]          0 ]

G(s) = 0.3714 / (s + 0.007428)^2        poles: -0.007428 (double), DC gain 6731
```

**Controller results (linear plant, unit step):**

| Controller | Overshoot | Settling time | Final value |
|---|---|---|---|
| P (K = 2.8e-4) | 10.0% | not meaningful | 0.651 (35% steady-state error) |
| PI (zero at 0.005 rad/s) | 6.0% | 636 s | 1.000 |
| PID (K = 0.03, z = 0.007428, N = 0.05) | 0% | 275 s | 1.000 |

Open-loop settling is about 790 s. **Spec:** zero steady-state error, overshoot <= 10%, settling (2%) <= 400 s, pump command inside its range.

**PID in standard form:** Kp = 4.13e-4, Ki = 1.66e-6, Kd = 2.17e-2, derivative filter pole 0.05 rad/s (time constant 20 s). So Ti = Kp/Ki is about 249 s and Td = Kd/Kp is about 53 s.

**Margins (PID, K = 0.03):** phase margin 77.7 deg at 0.0109 rad/s, gain margin infinite.

| K | Phase margin | Overshoot |
|---|---|---|
| 0.03 | 77.7 deg | 0% |
| 0.1 | 57.8 deg | 10.7% |
| 1 | 20.8 deg | 55.5% |

**Nonlinear validation (2% band, time measured after the step):**

| Test | Result |
|---|---|
| 2 cm setpoint step (0.20 to 0.22 m) | settles in about 246 s, pump inside its limit |
| 5 cm step (0.20 to 0.25 m), Transfer Fcn controller | pump saturates, windup: about 650 s and 6% overshoot |
| 5 cm step, PID block with clamping anti-windup | about 375 s, about 0% overshoot |
| Disturbance (extra valve, 25% of valve 2, opens at t = 600 s) | h2 dips 31 mm to 0.1687 m, back in band after about 496 s, pump settles at 7.43e-5 m^3/s, h1 rises to about 0.31 m (hand calculation 0.3125 m) |

---

## 3. Step-by-step: what I did and how

### Step 1: Build the single tank (the idea behind every block)

A tank's level is the accumulation of (inflow minus outflow). In Simulink:

```
Step (Qin) -> Sum(+-) -> Gain(1/A) -> Integrator -> h
                 ^                        |
                 |                        +-> Sqrt -> Gain(k) -> Qout
                 +-------- (Qout) <--------------------+
```

- **Integrator output = water level.** Its input is the net flow divided by area. This is the mass balance `A*dh/dt = Qin - Qout`, and the integrator is where the state lives.
- **Sqrt then Gain = Bernoulli outflow** `Q = k*sqrt(h)`. The sqrt is the nonlinearity. The gain is the valve-specific constant, kept separate so a different valve is one number change.
- The tank is self-regulating: a higher level pushes out more water, which slows the rise. That is why the step response bends over.
- **Sanity check I used:** with toy values k = 1 and Qin = 1, steady state requires `1 = 1*sqrt(h)`, so h = 1. The scope settled at exactly 1. Always predict the answer by hand first.

### Step 2: Two tanks in cascade

Copy the tank's four blocks (Sum, Integrator, Sqrt, Gain), and feed Tank 1's outflow `Q1` into Tank 2's Sum as its inflow (no Step block for Tank 2). Both settled at 1 with toy values. Tank 2 lags Tank 1.

Then each tank was wrapped into a **Subsystem** (`Tank1`, `Tank2`) and the constants were replaced by workspace variables (`k1`, `k2`, `1/A1`, `1/A2`), so the model reads from `params.m`.

**Lessons from the bugs I hit:**
- Switching from toy values to real parameters while the Step still said `1` meant pumping 1 m^3/s, a firehose. Fix: Step = `Qin_ss` (5.94e-5) and add the missing `1/A` gain.
- When I put Step = `u_ss` (6.6, a voltage) into a block that expects flow, Tank 1 ramped. The model input is **flow**, not volts. This is a deliberate simplification (see limitations).

### Step 3: Parameters in one script

`params.m` holds every number: areas, orifices, `Cd`, `g`, `k1 = Cd1*a1*sqrt(2*g)`, `Qmax`, `k_pump`, the operating point, and (later) the PID values. The model and every script read from it, so retuning is a one-line change.

### Step 4: Operating point

At steady state every flow equals the pump flow, so `Qin = k1*sqrt(h1) = k2*sqrt(h2)`. With identical valves that forces `h1 = h2`. To get different levels, make the valves different sizes (extension idea).

```matlab
h2_ss = 0.2;  h1_ss = h2_ss;
Q1_ss = k1*sqrt(h1_ss);
Qin_ss = Q1_ss;
u_ss = Qin_ss / k_pump;         % 6.603 V
```

**Parking the model at the operating point:** set the Step to `Qin_ss` (initial and final value) and the integrators' initial conditions to `h1_ss`, `h2_ss`. The scope must show flat lines at 0.2 (that is `dx/dt = 0`). If anything ramps, something is mis-scaled.

### Step 5: Linearization

**Idea:** replace each curve with its tangent line at the operating point. With two states and one input you get a table of slopes: the A, B, C, D matrices. The slope of `k*sqrt(h)` at 0.2 is `k/(2*sqrt(0.2))`; divide by the area and you get 0.007428, the entry in A.

`linearize_tanks.m`:

```matlab
run('params.m');
load_system('TankModel');
io(1) = linio('TankModel/Step',  1, 'input');    % pump flow in
io(2) = linio('TankModel/Tank2', 1, 'output');   % Tank 2 level out
sys_lin = linearize('TankModel', io);
save('sys_lin.mat', 'sys_lin');
```

- `linio` marks where the signal goes in and comes out. The path names must match the model exactly.
- `linearize` uses the model's initial conditions as the operating point. That is why we parked the model there first.
- Needs the Simulink Control Design toolbox. (The line `set_param(..., 'LinearizationIO', 'on')` is not needed.)

**Reading the matrices:** A(1,1) and A(2,2) are each tank's self-regulation; A(2,1) is the cascade coupling; **A(1,2) = 0 because Tank 2 does not affect Tank 1**; B(1) = 1/A1 = 50 (the pump only touches Tank 1); C = [0 1] (we measure h2).

**What it costs:** the model is only valid for small deviations near 0.2 m. Near empty the sqrt curve is much steeper.

**Hand-check I did:** `pole(sys_lin)` gave -0.0074 twice (triangular A, so the diagonal is the poles), `dcgain(sys_lin)` gave 6731 (hand calculation: `2*sqrt(h2)/k2`), and `tf(sys_lin)` gave `0.3714/(s^2 + 0.01486 s + 5.518e-5)`, which is `0.3714/(s+0.007428)^2`. **Key fact: the plant has no integrator.**

### Step 6: Choose the spec before tuning

Zero steady-state error, overshoot <= 10%, settling <= 400 s, pump within range. Tank 2 overshoot is not just cosmetic: in a real tank it could mean overflow.

### Step 7: P control with the root locus

```matlab
P = tf(sys_lin);
rlocus(P)                          % click a branch, slide until overshoot is about 10%, note the Gain
K = 2.8e-4;
T = feedback(K*P, 1);
step(T); stepinfo(T); dcgain(T)
```

- `rlocus(P)` shows where the closed-loop poles go as gain K goes from 0 to infinity.
- The double pole at -0.0074 **splits vertically**: the real part never moves, only the imaginary part grows. So P control creates oscillation but can never speed the response beyond roughly `4/0.0074 = 540 s`.
- `dcgain(T) = 0.651`, a 35% steady-state error. With no integrator in the plant, `T(0) = K*G0 / (1 + K*G0)`, which only reaches 1 for infinite K.
- "Reach 1" means: with a setpoint step of 1, the output should end at 1.

### Step 8: PI control

```matlab
s = tf('s');
z = 0.005;
C0 = (s + z)/s;                    % PI shape; gain Kp chosen on the locus
rlocus(C0*P)
C = Kp*C0;  T = feedback(C*P, 1);
```

The integrator keeps adding the error until it is exactly zero, so `dcgain = 1`. Result: 6% overshoot, 636 s settling. **Speed limit:** the closed-loop poles of this structure add up to a fixed number, so PI cannot be much faster than the plant. Intuition: you can only push water into Tank 1, so Tank 2 cannot be forced faster by gain alone.

### Step 9: PID with pole-zero cancellation

Derivative action adds two zeros, which breaks the speed limit. I put both zeros exactly on the plant's two slow poles and added a derivative filter:

```matlab
z = 0.007428;                          % plant pole location
N = 0.05;                              % derivative filter pole (rad/s)
K = 0.03;
C0 = (s + z)^2 / (s*(s/N + 1));        % two zeros on the plant poles, integrator, filter
C_PID = K*C0;
T_PID = feedback(C_PID*P, 1);
```

- After cancellation, the loop is just `0.3714*K*N / (s(s+N))`, an integrator plus one lag. Closed-loop poles are the roots of `s^2 + N s + 0.3714 K N = 0`, which for K = 0.03 are -0.0168 and -0.0333 (both real, so no overshoot). They stay real as long as `K <= N/(4*0.3714) = 0.034`; that is the breakaway point on the root locus.
- **Why the filter:** a pure derivative amplifies sensor noise without limit. Every real PID has a filter.
- Result: 0% overshoot, 275 s settling, zero steady-state error.
- **Standard-form gains** (what the PID block and the PLC need), from expanding the design: `Ki = K*z^2`, `Kp = 2*K*z - Ki/N`, `Kd = K - Kp/N`.
- **Fragility:** the design relies on cancellation exact at the linearization point. The plant is nonlinear, so its poles move when the operating point moves.

### Step 10: Stability margins

```matlab
L = C_PID*P;                       % open loop: controller in series with plant
margin(L)                          % Bode plot with margins marked
[Gm, Pm, Wcg, Wcp] = margin(L)     % the numbers
```

Result: `Pm = 77.7`, `Gm = Inf`, `Wcp = 0.0109 rad/s`. Details in section 4. The gain sweep connecting margin to overshoot:

```matlab
for K = [0.03 0.1 1]
    L = K*C0*P;
    [~, Pm] = margin(L);
    info = stepinfo(feedback(L, 1));
    fprintf('K=%.2f  PM=%.1f deg  Overshoot=%.1f %%\n', K, Pm, info.Overshoot);
end
```

### Step 11: Close the loop on the nonlinear model

Simulink structure:

```
Setpoint(0.2 -> 0.22 at t=100) -> Sum(+-) -> PID -> Sum(++) -> Saturation(0..Qmax) -> Tank1 -> Tank2 -> h2
                                    ^(-)               ^ Qin_ss                                        |
                                    +--------------------------------------------------------------------+
```

- **Why add `Qin_ss`:** the controller was designed on deviations from the operating point, so its output means "change from the normal flow", not total flow. At zero error it outputs 0, and sending 0 to the pump would mean no water. So `pump flow = Qin_ss + controller output`. (Cruise-control analogy: baseline throttle holds the speed, the controller only adds or removes.)
- First version used a Transfer Fcn block with `C_num = K*N*[1 2*z z^2]` and `C_den = [1 N 0]`.
- 2 cm step: settles in about 246 s (2% band is +-0.4 mm: 0.2196 to 0.2204).

### Step 12: Saturation and windup

A 5 cm step asks for more flow than the pump has headroom for (about 3.1e-5 m^3/s above the operating flow). The pump runs flat out, the error stays large, and the integrator keeps accumulating (**windup**). When the level finally approaches the target the integrator is overloaded, so the level overshoots and settles slowly: about 650 s and 6% overshoot.

### Step 13: Anti-windup with the PID block

Replace the Transfer Fcn by Simulink's **PID Controller** block. Gains in `params.m`:

```matlab
Ki = K*z^2;   Kp = 2*K*z - Ki/N;   Kd = K - Kp/N;   Nf = N;
u_min = -Qin_ss;          % pump fully off, expressed as a CHANGE from Qin_ss
u_max = Qmax - Qin_ss;    % pump fully on, as a change
```

Block settings: Parallel form, continuous time, P = `Kp`, I = `Ki`, D = `Kd`, filtered derivative with N = `Nf`, Output Saturation tab: limits `u_max` / `u_min`, anti-windup method **clamping**. Clamping freezes the integrator whenever the output is stuck at a limit and the error is still pushing the same way. Result: about 375 s, about 0% overshoot.

The limits are expressed as changes from `Qin_ss` because the PID block only produces the deviation. Using 0 and `Qmax` would put the limit in the wrong place.

### Step 14: Disturbance test

Inside `Tank2`, add a Step `0 -> kd_extra` at t = 600 s, multiply it by the Sqrt output, and subtract the product in the Tank 2 Sum (signs `+--`). That is a second outflow `Qd = kd*sqrt(h2)`. `kd_extra = 0.25*k2` was chosen so the pump can still cover it. Setpoint held at 0.2.

Predictions that held: h2 dips and recovers (integrator), the pump flow settles at the sum of both outflows (7.43e-5), and Tank 1 rises (it must push more water down). Tank 1's level scales with the **square** of the flow: `0.2 * 1.25^2 = 0.3125 m`, while the linearized model would predict only 0.300 m. That is the cost of linearizing, seen in numbers.

Recovery takes about 496 s versus 246 s for a setpoint step. The PID cancels the plant's slow poles for setpoint tracking, but a disturbance at Tank 2 enters after that cancellation, so the slow pole (135 s time constant) shows up. With the leak open the plant poles moved to about -0.0059 and -0.0093 (cancellation no longer exact), yet the controller recovered cleanly, thanks to the large phase margin.

---

## 4. How I used each tool

**`rlocus(P)` (root locus).** Plots every possible position of the closed-loop poles as a single gain K grows. Used as a design tool: click on a branch, read the data tip (Gain, Pole, Damping, Overshoot), slide until overshoot is about 10%, copy the Gain. What to look at: does the real part move (speed) or only the imaginary part (oscillation)? For the PI design the plant is multiplied by the controller shape first (`rlocus(C0*P)`), and the gain you read is Kp.

**`feedback(L, 1)`.** Closes the loop with unity negative feedback. `L` is the open loop (controller times plant). The result is the closed-loop transfer function from setpoint to Tank 2 level.

**`step`, `stepinfo`, `dcgain`.** `step` plots the response to a setpoint step of 1. `stepinfo` prints rise time, settling time (2% by default), overshoot, peak. `dcgain` is the final value: it must be 1, otherwise there is steady-state error. For a response that does not start at 0 or end at 1 (the scope data), give `stepinfo(y, t, final, initial, 'SettlingTimeThreshold', 0.02)`.

**`margin(L)` (stability margins).** `L = C*P` is the open loop. `margin(L)` draws the Bode plot and marks the margins; `[Gm, Pm, Wcg, Wcp] = margin(L)` returns them.
- **Phase margin (Pm):** at the crossover frequency (where the loop gain equals 1, `Wcp`), how much more phase lag the loop could take before it would start sustaining oscillation. Swing analogy: a big margin is a smooth landing, a thin one bounces.
- **Gain margin (Gm):** by what factor the gain could be multiplied before the loop goes unstable. Infinite means it never does in this model.
- **Rule of thumb:** above 60 deg is smooth, around 45 deg is acceptable with a little overshoot, below 30 deg is oscillatory. My sweep: 78 deg gave 0%, 58 deg gave 10.7%, 21 deg gave 55.5% overshoot.
- **`Wcp` also tells you the loop speed:** 0.0109 rad/s is about 92 s, consistent with the 275 s settling.
- Margins are defined on the **open loop** `L`, not the closed loop.

**`linio` + `linearize`.** See Step 5. Mark input and output points with `linio`, then `linearize` measures the slopes numerically around the model's initial conditions.

**`pole`, `dcgain`, `tf` on `sys_lin`.** Quick checks that the linear model matches hand calculation: poles are the diagonal of the triangular A matrix, DC gain is `2*sqrt(h2)/k2`.

**Scope measurements.** Peak Finder (Tools > Measurements) gives the peak value for overshoot: `(peak - final)/step size * 100`. Bilevel Measurements gives overshoot and settling time with an adjustable tolerance. Always use the same 2% band (for a 2 cm step: +-0.4 mm) and measure time **after** the step (axis time minus the step time).

**Scope logging to the workspace.** A Scope with two inputs cannot log in "Array" format. Use "Structure with time", then:

```matlab
t  = ScopeData.time;
h2 = ScopeData.signals(2).values;      % use the index of the port h2 is wired to
info = stepinfo(h2, t, 0.25, 0.2, 'SettlingTimeThreshold', 0.02)
```

**Simulink blocks to remember:** Integrator (state), Sqrt, Gain, Sum (set signs), Step, Product, Saturation, Subsystem (wrap and reuse), PID Controller (anti-windup, output limits, filtered derivative), Transfer Fcn.

---

## 5. Interview preparation

### The 60-second summary

> I modeled a two-tank level system from first principles: mass balance plus Bernoulli outflow, so it is genuinely nonlinear. I linearized it at 0.2 m to get a transfer function of two identical lags, then designed the controller with root locus against a spec of zero steady-state error, under 10% overshoot, and settling under 400 seconds. P alone left a 35% error because the plant has no integrator. PI fixed the error but stayed close to open-loop speed, around 636 seconds. Adding derivative action with a filter let me place two zeros on the plant's slow poles and brought settling to 275 seconds, with a 78-degree phase margin. On the nonlinear model, a large setpoint step saturated the pump and caused integrator windup, with 6% overshoot and 650 seconds settling. Clamping anti-windup brought that to 375 seconds with no overshoot. A disturbance test, with an extra drain opening, recovered cleanly, though slower than setpoint tracking because the disturbance bypasses the cancellation. Next I am implementing it on a Siemens PLC.

Structure to keep: problem, tools, numbers, a failure I found, the fix, what is next. Say only what I actually used: root locus for design, Bode and `margin()` for checking (not Nyquist).

### Q1. Why is the gain margin infinite? Would that hold on a real rig?

After the pole-zero cancellation the open loop is `0.3714*K*N / (s(s+N))`: one integrator and one first-order lag. The phase is `-90 deg - atan(w/N)`. It approaches -180 deg as frequency grows but **never reaches it**, so there is no finite frequency where the phase crosses -180 deg, and the gain can be raised without limit before instability. That is a property of the **model**, not of the process.

On a real rig it would not hold: the pump has its own dynamics, the level sensor has a filter and delay, valves have lag, and the PLC adds sample delay. Every extra lag or delay adds phase at high frequency, so the phase does cross -180 deg at a finite frequency and the gain margin becomes finite. Also the cancellation is never exact. I would add pump lag and sensor delay to the model to see the real margin (it is on my open-items list).

### Q2. What changes when the operating point moves far from 0.2 m?

The tangent slope of the sqrt curve changes, so the linear model changes. The plant poles are at `-k/(2*sqrt(h*)*A)`, so they scale with `1/sqrt(h*)`:

| h* | Poles |
|---|---|
| 0.05 m | about -0.0149 (2x faster) |
| 0.2 m | -0.0074 |
| 0.4 m | about -0.0053 (slower) |

The DC gain scales with `sqrt(h*)`, so the plant gain is lower at low levels and higher at high levels. A PID tuned for 0.2 m no longer has its zeros on the poles (cancellation breaks), the effective loop gain and the phase margin change, and the loop may be too aggressive near empty and too sluggish near full. I saw a mild case in the disturbance test: Tank 1 moved to 0.31 m, the poles moved to about -0.0059 and -0.0093, and the controller still recovered cleanly because the phase margin was large. Remedies: gain scheduling (several tunings by level), or a controller that does not depend on cancellation.

### Q3. How would you put this PID on a PLC?

1. **Use the PID block the PLC provides** (Siemens `PID_Compact` in TIA Portal) and convert my gains to its parameters. It is a full-value controller, not a deviation controller.
2. **Time constants carry over:** `Ti = Kp/Ki`, about 249 s, and `Td = Kd/Kp`, about 53 s. The derivative filter has a time constant of 20 s (pole at 0.05 rad/s); in `PID_Compact` that is set through its derivative delay coefficient (T1 = a * Td, so a is about 0.38). Check the exact parameter names in the TIA Portal help.
3. **Rescale the gain.** My Kp (4.13e-4) is in (m^3/s) per metre. If the process value is in metres and the controller output is 0 to 100%, with 100% = Qmax = 9e-5 m^3/s, then `Kp_plc = Kp / Qmax * 100`, about 459 %/m.
4. **Scale the signals:** the level sensor arrives as a 4-20 mA analog input (raw 0 to 27648 counts), scaled to metres (`NORM_X` / `SCALE_X`); the output goes to the pump as 0 to 10 V or 0 to 100%.
5. **The operating-point offset:** the PLC controller has no `Qin_ss` added. At steady state its integrator has to carry about 66% output (5.94e-5 / 9e-5), so start-up should use manual mode or a bumpless transfer, or the level will take time to approach.
6. **Anti-windup, filtering and output limits are built into `PID_Compact`.**
7. **Sample time:** the plant has time constants around 135 s, so a cyclic interrupt of 100 ms to 1 s is far more than enough.
8. **Test** in PLCSIM against the tank model (the plant can be coded as a function block in the PLC or co-simulated later through OPC UA or Modbus).

### Other questions to be ready for

- **Why linearize?** The root locus, Bode, and `margin()` tools only work on a linear model. The model is valid near the operating point only, and what it cannot capture showed up in the disturbance test (h1 of 0.31 m vs 0.30 m predicted).
- **Why do you need an integrator?** The plant has none, so with P only a steady-state error is unavoidable: a pump command needs a non-zero error. The integrator keeps accumulating the error until it is zero.
- **Why derivative action, and what is the filter for?** It provides the two zeros that allow the closed-loop poles to move further left than PI allows. The filter stops the derivative from amplifying sensor noise.
- **What is integrator windup?** When the actuator is saturated the error stays large and the integrator keeps accumulating, so when the process recovers the stored value forces overshoot. Clamping stops the integrator while the output is stuck at a limit and the error pushes the same way.
- **Why is disturbance recovery slower than setpoint tracking?** The PID is built around cancelling the plant's slow poles, which helps setpoint tracking. A disturbance at Tank 2 enters downstream of that cancellation, so the slow pole (135 s time constant) shows up in the recovery. A design that does not rely on cancellation would do better.
- **What would you do differently?** Model the pump and sensor dynamics, test other operating points, and consider a two-degree-of-freedom or gain-scheduled design.

---

## 6. Known limitations and open items

**Limitations (also in the README):**
- The model input is pump **flow**, not voltage. A voltage-to-flow gain block is not in the model yet.
- Ideal actuator (no pump lag), ideal sensor (no noise or delay).
- Identical tanks and valves (poles are a double pole).
- Physical level limits (empty, overflow) are not enforced in the integrators.
- The PID depends on pole-zero cancellation at 0.2 m; behavior at distant operating points is not tested.
- Disturbance recovery is slower than setpoint tracking (see Step 14).

**Open items (GitHub Issues):**
- Add the pump voltage-to-flow gain block, so the controller output is in volts (needed for the PLC phase).
- Optional extensions: pump lag, sensor noise, asymmetric valves (a2 different from a1).
- README housekeeping: fill in the PI `Kp` value (not recorded in my notes) and re-check the progress-log dates.

---

## 7. Where I am on the roadmap and what comes next

**Roadmap (6 months):**
- Months 1-2: practical control engineering (MATLAB/Simulink) and PLC fundamentals (Siemens TIA Portal + PLCSIM)
- Months 3-4: instrumentation/sensors, industrial communication (Modbus/OPC-UA/MQTT), SCADA/HMI
- Month 5: applied AI/ML for automation (anomaly detection, predictive maintenance, system identification)
- Month 6: one serious end-to-end project (control + PLC + AI), documented on GitHub

**Status when this file was written:**
- TIA Portal and PLCSIM installed (faculty license). Coursera "Siemens PLC and TIA Portal Essentials": Modules 1-4 done at the start of this work; check for later progress.
- **Simulink control work (Phase 1): essentially complete**, all six session goals reached: nonlinear model, linearization, PID design with root locus, margins, disturbance test, interview-ready explanation.

**Suggested next steps, in order:**
1. Close Phase 1 loose ends (an hour or two): add the pump voltage gain block, optionally pump lag and sensor noise; fill the README placeholder.
2. **Phase 2, PLC:** build the tank model as a function block in TIA Portal (SCL) running in PLCSIM, put `PID_Compact` around it with the converted gains (see Q3), and compare against the Simulink results. Commit under `02-plc-tia-portal/`.
3. Then Phase 3 (OPC-UA / Modbus + HMI) and Phase 4 (anomaly detection on the same plant, for example leak detection through flow/level residuals).

**Career link:** this project shows modeling, controller design with justified specs, robustness thinking (saturation, anti-windup, disturbance), and a path to a PLC implementation. That combination is what Sri Lankan system integrators and Gulf-region automation employers (Siemens-based integrators, ABB, Yokogawa, Honeywell partners) look for from a junior engineer. In interviews lead with the numbers and with the failures I found and fixed.

---

## 8. How I like to work with Claude

These rules produced the best sessions. Follow them.

**Teaching style**
- **One small step per response.** Never dump the whole lesson. Give a single step, wait for me to confirm ("done", "okay") before the next one.
- **Big picture first,** in plain language, before any block, code, or number. Simple wording beats rigorous wording. If I say "make it simpler", cut jargon and use everyday analogies (bucket with a hole, cruise control, swing, running behind a friend).
- **Apply theory to what is on screen.** I know the theory (PID, root locus, Bode, state-space, nonlinear systems) from coursework but lack the intuition. Do not re-lecture from scratch and do not assume I need nothing. Connect each concept to the model or plot in front of me.
- **Predict before run.** Ask me to predict the result (final value, direction, shape) before I run something, then compare. Hand-checkable numbers are preferred.
- **Explain every code block** line by line, in plain words, every time. Say what each command does and what to look for in its output.
- **Be honest and correct yourself.** If an earlier explanation was wrong, say so. Check my claims against the numbers (for example, whether a settling time was measured after the step, with the right band).
- **Explain the "why" well enough that I could defend it in an interview.** Do not just hand me a finished answer.
- **Tell me exactly where to click** in MATLAB/Simulink (block names, library search terms, parameter fields) since I am still building Simulink fluency.
- Ask at most one question at a time. When I answer a quick choice, accept it and move on.

**Milestone routine (every milestone, every time)**
- Give **one single commit message** (conventional style such as `feat(control): ...`, `docs: ...`), covering all files committed together. Add `Closes #N` when it closes a GitHub issue.
- Give the **exact README text** to add or change, in the right section, as timeless project documentation (no "so far", no "next steps" checklists in the README).
- Give the **row to add to `docs/progress-log.md`**.
- Flag when a result is worth a screenshot in `figures/`.
- Flag skills or results that matter for Sri Lankan and Gulf/UAE job applications or for interviews.

**Format**
- Short paragraphs, a table when comparing, code blocks for code. No heavy formatting for simple answers.
- Never present a result as confirmed without checking it against the numbers I report.

---

## 9. Repository and Git conventions

```
two-tank-control-plc-ai/
├── 01-simulink-modeling/
│   ├── TankModel.slx          nonlinear plant + closed-loop PID model
│   ├── params.m               parameters, operating point, PID values
│   ├── linearize_tanks.m      linearization
│   ├── design_controller.m    P, PI, PID design on the linear plant
│   ├── stability.m            margins and gain sweep
│   ├── sys_lin.mat            saved linearized model
│   └── figures/
├── 02-plc-tia-portal/
├── 03-scada-communication/
├── 04-ai-anomaly-detection/
├── 05-final-project/
├── docs/
│   └── progress-log.md
└── README.md
```

- **README = what the project is** (timeless). **`docs/progress-log.md` = dated history.** **GitHub Issues = the to-do list.**
- Each script defines everything it uses (load `sys_lin.mat`, rebuild `P`, `s`, `C0`), so it runs after a `clear`.
- Parameters live in `params.m` only; the model reads variable names, never hard-coded numbers.
- Test reproducibility by typing `clear` and running the script.
