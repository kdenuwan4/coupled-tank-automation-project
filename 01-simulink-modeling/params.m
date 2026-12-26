% Physical parameters - lab-scale two-tank system
A1 = 0.02;      % Tank 1 cross-sectional area (m^2)
A2 = 0.02;      % Tank 2 cross-sectional area (m^2)
Cd1 = 0.6;      % Discharge coefficient, valve 1
Cd2 = 0.6;      % Discharge coefficient, valve 2
a1 = 0.5e-4;    % Valve 1 orifice area (m^2)
a2 = 0.75 * a1;    % Valve 2 orifice area (m^2)
g = 9.81;       % gravity (m/s^2)

k1 = Cd1*a1*sqrt(2*g);   % lumped outflow coefficient, tank 1
k2 = Cd2*a2*sqrt(2*g);   % lumped outflow coefficient, tank 2

Vmax = 10;                  % pump command range (V)
Qmax = 9e-5;                % pump max flow (m^3/s)
k_pump = Qmax/Vmax;         % pump gain (m^3/s per volt)


% Target operating point
h2_ss = 0.2;                   % desired Tank 2 level
Q2_ss  = k2*sqrt(h2_ss);      % flow that Tank 2 drains at 0.2 m
Qin_ss = Q2_ss;               % at steady state every flow is equal
h1_ss  = (Qin_ss/k1)^2;       % Tank 1 level that pushes this flow through valve 1
Q1_ss = k1*sqrt(h1_ss);       % flow out of Tank 1

u_ss = Qin_ss / k_pump;              % pump voltage needed for that flow


disp([h1_ss Q1_ss u_ss])

% PID controller (designed in design_controller.m)
z = 0.007428;  N = 0.05;  K = 0.03;

% PID in standard form, derived from the design (z, N, K above)
Ki = K*z^2;                 % integral gain
Kp = 2*K*z - Ki/N;          % proportional gain
Kd = K - Kp/N;              % derivative gain
Nf = N;                     % derivative filter coefficient (rad/s)

% Limits on the PID output (it outputs a CHANGE from Qin_ss)
u_min = -Qin_ss;            % pump fully off
u_max = Qmax - Qin_ss;      % pump fully on

% Display PID controller parameters
disp('--- PID Controller Parameters ---');
disp(['Ki   = ', num2str(Ki)]);
disp(['Kp   = ', num2str(Kp)]);
disp(['Kd   = ', num2str(Kd)]);
disp(['Nf   = ', num2str(Nf), ' rad/s']);

kd_extra = 0.25*k2;        % extra valve: 25% of valve 2's outflow coefficient


%Build the pumlp lag
tau_pump = 2;               % pump response time constant (s)