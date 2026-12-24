% ---- Car: Kia Seltos 2026, 1.5 NA petrol + IVT ----
m       = 1500;            % kg: ~1350 kerb (assumed, use RC value) + 150 kg people
rho     = 1.2;             
% air density [kg/m^3] 
Cd      = 0.412;           % effective value, fitted to EPA road-load data
A       = 2.45;            % frontal area [m^2], about 2.54
Crr     = 0.0098;          % effective value, fitted to EPA road-load data
g       = 9.81;            % [m/s^2]
P_wheel = 76e3;            % max power at wheels [W]: 115 PS x ~0.9
F_cap   = 5000;            % max drive force at low speed [N] (grip/gearing)

% ---- Default test scenario ----
v_start    = 60/3.6;       % cruising speed at t = 0 [m/s]
v_target   = 100/3.6;      % new set speed [m/s]
t_set      = 10;           % time of set-speed change [s]
theta_hill = atan(0.05);   % 5% hill [rad]
t_hill     = 80;           % time the hill starts [s]
t_end      = 150;          % simulation length [s]
rate_lim   = 1.5;            % set-speed ramp limit [m/s^2] (1e6 = off)
dt_ctrl    = 0.02;         % controller time step [s] (50 Hz)
aw = 1;   % anti-windup: 1 = on, 0 = off