# Progress log

Dated history of the project, newest entries at the bottom. The README describes the project as it stands; this file records how it got there.

| Date | Phase | Entry |
|---|---|---|
| 2026-12-09 | 1 | Built and validated single-tank and two-tank nonlinear Simulink models. Parameterized with `params.m`. Linearized at h2* = 0.2 m. |
| 2026-12-14 | 1 | Verified linearization (poles, DC gain). Set design spec. Designed P (35% steady-state error) and PI (0% error, 6% overshoot, 636 s settling). Speed limited by plant poles. |
| 2026-12-14 | 1 | PID designed by pole-zero cancellation: 0% overshoot, 275 s settling, 0 steady-state error. Flagged pump saturation risk for realistic steps. |
| 2026-12-14 | 1 | PID margins: PM 77.7 deg, GM infinite. Gain sweep shows overshoot growing as phase margin shrinks (`stability.m`). |
| 2026-12-14 | 1 | PID closed on nonlinear model: 2 cm setpoint step settles in about 275 s, matching linear prediction. |
| 2026-12-14 | 1 | 5 cm step on nonlinear model: pump saturation and integrator windup cause overshoot and slower settling. Anti-windup needed. |
| 2026-12-18 | 1 | Measured 5 cm step on nonlinear model: 6% overshoot, about 650 s settling (vs 275 s linear prediction). Created GitHub issues for anti-windup, disturbance test, pump gain block and extensions. |
| 2026-12-18 | 1 | Replaced Transfer Fcn with PID block (clamping anti-windup, output limits). 5 cm step: about 375 s settling (was 650 s, 6%). Overshoot first judged by eye as 0%, later measured with Peak Finder as 2.4%. Re-measured 2 cm step with 2% band: 246 s. |
| 2026-12-18 | 1 | Disturbance test on nonlinear model: extra valve on Tank 2 at t = 600 s. h2 dips 31 mm, recovers in about 496 s, pump settles at 7.43e-5 (matches hand calculation). h1 rises to about 0.31 m. |
| 2026-12-20 | 1 | Added pump voltage chain (0-10 V limit) and first-order pump lag (2 s). Response unchanged (about 375 s) after setting solver max step to 1 s to remove numerical ripples. Margins with lag: PM 76.5 deg, GM 49.4 at 0.158 rad/s. |
| 2026-12-22 | 2 | `FB_TwoTank` plant model in SCL, called from OB30 (100 ms) on an S7-1511 (FW V2.9) in PLCSIM. Verified: 7.0 V step settles at 0.2248 m (hand calculation 0.2248 m); return to 0.2 m in about 10-12 min by stopwatch (about 135 s per tank). |
| 2026-12-24 | 2 | PID_Compact (PID_Level) added in OB30 with Simulink gains converted to percent and ISA form; manual start at 66.03 %, bumpless switch to automatic. 2 cm step in PLCSIM: settling 243 s (Simulink 246 s), overshoot 0.55 %, pump peak about 99.6 %, final output 69.25 % (matches hand calculation). |
| 2026-12-25 | 2 | 5 cm step on PID_Level in PLCSIM Advanced (time scaling 5x after 10x tripped the cycle-time watchdog): settling 300 s, overshoot 1.36 %, pump saturated 27 s. Simulink gave 375 s (2 s lag); its 2.4 % overshoot was measured with a 20 s lag, so the overshoot is not directly comparable. |
| 2026-12-25 | 2 | Automatic start-up sequence in OB30: manual hold at 66.03 % for 10 s, then automatic; ErrorAck pulse at 9 s clears the latched sampling-time error (ErrorBits 16#0800 to 0). Verified in PLCSIM Advanced. |
| 2026-12-26 | 2 | Valves made asymmetric (a2 = 0.75 a1). New plant poles -0.0056 and -0.0099; PID redesigned by pole-zero cancellation (PM 74.1 deg linear). 5 cm step: PLC 217 s / 0.79 %, Simulink 193 s / 1.05 %. |
| 2026-12-26 | 2 | Fine tuning of second PID_Compact instance (switch use_A with tracking). Tuned gains 17094.6 %/m, 36.1 s, 9.17 s, b 0.25, c 0. 5 cm step: settling 119 s, overshoot 1.67 % (model-based: 217 s, 0.79 %). Pump swings 100 % to 0 %; Tank 1 reaches about 0.226 m. |
| 2026-12-26 | 2 | Phase 2 complete: second and third PID_Compact instances (fine tuning, model-based) with Int selector ctrl_sel and bumpless tracking. 5 cm step on the asymmetric plant: auto-tuned 119 s / 1.67 %, model-based 192 s / 1.28 % (derivative weight 0) and 217 s / 0.79 % (weight 1). README restructured with the full Phase 2 documentation. |