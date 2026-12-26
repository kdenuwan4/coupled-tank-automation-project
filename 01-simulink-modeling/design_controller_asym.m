%% design_controller_asym.m  -- design on the asymmetric plant + 5 cm step check
clear; clc;
run('params.m');
load('sys_lin.mat');
P = tf(sys_lin);
s = tf('s');

%% 1. Design (pole-zero cancellation, one zero per plant pole)
p  = -pole(sys_lin);  z1 = p(1);  z2 = p(2);
N  = 0.05;   K = 0.03;
C0 = (s+z1)*(s+z2)/(s*(s/N+1));
L  = K*C0*P;
T  = feedback(L,1);
info = stepinfo(T);
[Gm, Pm, Wcg, Wcp] = margin(L);
fprintf('LINEAR: overshoot %.2f %%, settling %.0f s, PM %.1f deg\n', info.Overshoot, info.SettlingTime, Pm);

%% 2. Gains for the Simulink PID block (overrides the old values from params.m)
Ki = K*z1*z2;
Kp = K*(z1+z2) - Ki/N;
Kd = K - Kp/N;
Nf = N;
Ti = Kp/Ki;  Td = Kd/Kp;
fprintf('Kp=%.3e Ki=%.3e Kd=%.3e | Kp_pct=%.1f Ti=%.1f Td=%.1f a=%.2f\n', ...
        Kp, Ki, Kd, Kp/Qmax*100, Ti, Td, (1/N)/Td);

%% 3. Where do the plant poles move at 0.25 m? (hand formula, no simulation)
h2b = 0.25;
Qb  = k2*sqrt(h2b);            % flow needed to hold 0.25 m
h1b = (Qb/k1)^2;               % tank 1 level for that flow
pb1 = k1/(2*A1*sqrt(h1b));     % tank 1 pole
pb2 = k2/(2*A2*sqrt(h2b));     % tank 2 pole
fprintf('Poles at 0.20 m: %.4f, %.4f | at 0.25 m: %.4f, %.4f\n', min(p), max(p), min(pb1,pb2), max(pb1,pb2));

%% 4. Nonlinear 5 cm step in Simulink
mdl       = 'TankModel';
stepBlock = [mdl '/Setpoint'];   % CHECK: must match your setpoint Step block name
t_step    = 100;                 % step time in the model
h_start   = 0.20;  h_final = 0.25;
idx_h2    = 2;                   % scope port that h2 is wired to (as in handbook)

load_system(mdl);
set_param(stepBlock, 'Time', num2str(t_step), 'Before', num2str(h_start), 'After', num2str(h_final));
set_param(mdl, 'StopTime', '1800');
out = sim(mdl);

try    SD = out.get('ScopeData');          % logged inside the sim output
catch, SD = evalin('base','ScopeData');    % or in the base workspace
end
t  = SD.time;
h2 = SD.signals(idx_h2).values;

%% 5. Measurements (same rules as Phase 1: 2 % of the step, time after the step)
stepSize = h_final - h_start;
band     = 0.02*stepSize;                         % 1 mm for 5 cm
iOut     = find(abs(h2 - h_final) > band, 1, 'last');
ts       = t(min(iOut+1, numel(t))) - t_step;     % last time outside the band
peak     = max(h2);
os       = max(0, (peak - h_final)/stepSize*100);
fprintf('SIMULINK 5 cm: settling %.0f s, overshoot %.2f %%, peak %.5f m\n', ts, os, peak);

figure; plot(t - t_step, h2); hold on; grid on;
yline(h_final); yline(h_final+band,'--'); yline(h_final-band,'--');
xlabel('time after step (s)'); ylabel('h2 (m)');
title('5 cm step, asymmetric plant, controller A');