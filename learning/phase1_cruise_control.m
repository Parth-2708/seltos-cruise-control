%% PHASE 1: Cruise control - model a car and control its speed
% Run this one section at a time (Ctrl+Enter in each %% block)
% and look at each plot before moving on.
%
% Needs: Control System Toolbox (comes with the college MATLAB licence)

clear; clc; close all;

%% 1. Car parameters
m     = 1000;   % car mass [kg]
b     = 50;     % drag + friction coefficient [N.s/m]  (simplified, linear)
v_ref = 10;     % set speed [m/s]  (= 36 km/h)
g     = 9.81;   % [m/s^2]

%% 2. The model
% Newton's 2nd law:   m*dv/dt = u - b*v - d
%   u = engine force (what the controller decides)
%   b*v = drag/friction (opposes motion)
%   d = disturbance force (a hill)
%
% Laplace transform (zero initial speed):   m*s*V(s) + b*V(s) = U(s)
% Transfer function:                        V(s)/U(s) = 1/(m*s + b)

s = tf('s');
P = 1/(m*s + b);          % the "plant" (the car)

%% 3. Open loop: no controller, just push with a constant force
u0 = 500;                  % constant force [N]
figure('Name','Open loop');
step(u0*P, 150); grid on
title('Open loop: constant 500 N force'); ylabel('Speed (m/s)');

% What to notice:
%   final speed  = u0/b  = 10 m/s
%   time constant = m/b  = 20 s  -> takes ~100 s to settle. Too slow.
%   And if a hill comes, the speed drops and nothing corrects it.

%% 4. P control: force = Kp * (speed error)
t = 0:0.01:60;
figure('Name','P control'); hold on; grid on
for Kp = [100 500 2000]
    C = pid(Kp);                       % P controller
    T = feedback(C*P, 1);              % closed loop: set speed -> speed
    y = step(v_ref*T, t);
    plot(t, y, 'DisplayName', sprintf('Kp = %d', Kp));
    fprintf('P control, Kp = %4d -> final speed = %.2f m/s\n', Kp, y(end));
end
yline(v_ref, '--k', 'Set speed');
legend('Location','southeast'); xlabel('Time (s)'); ylabel('Speed (m/s)');
title('P control: faster, but never reaches the set speed');

% What to notice:
%   final speed = v_ref * Kp/(Kp + b)  -> always a bit below 10 m/s
%   bigger Kp = smaller error, but needs a huge engine force.
%   This leftover error is called STEADY-STATE ERROR.

%% 5. PI control: add an integral term to remove the error
Kp = 500;
Ki = 25;                    % Ki/Kp = b/m  -> a neat choice (see note below)
C_PI = pid(Kp, Ki);
T_PI = feedback(C_PI*P, 1);

figure('Name','PI control');
step(v_ref*T_PI, t); grid on
yline(v_ref, '--k', 'Set speed');
title('PI control: reaches the set speed exactly'); ylabel('Speed (m/s)');

info = stepinfo(v_ref*T_PI);
fprintf('\nPI control (Kp=%d, Ki=%d):\n', Kp, Ki);
fprintf('  Rise time      = %.2f s\n', info.RiseTime);
fprintf('  Settling time  = %.2f s\n', info.SettlingTime);
fprintf('  Overshoot      = %.2f %%\n', info.Overshoot);

% Note: with Ki/Kp = b/m, the PI zero cancels the car's pole, so the
% closed loop becomes a simple first-order system with time constant m/Kp.
% Try other Ki values in section 7 and see what changes.

%% 6. The real test: car hits a hill at t = 30 s
grade  = 0.05;                     % 5% slope
d_hill = m*g*grade;                % extra force pulling the car back [N]
t = 0:0.01:150;                    % longer time window for this test
r = v_ref*ones(size(t));           % set speed signal
d = d_hill*(t >= 30);              % hill starts at t = 30 s

% Closed-loop transfer functions (derive these yourself as practice):
%   speed:  V = T*R - P/(1+C*P)*D
%   force:  U = C/(1+C*P)*R + C*P/(1+C*P)*D
Cs = {pid(500), C_PI};
names = {'P only (Kp=500)', 'PI (Kp=500, Ki=25)'};

figure('Name','Hill test');
for k = 1:2
    C   = Cs{k};
    T   = feedback(C*P, 1);
    Tdv = -feedback(P, C);         % hill -> speed
    Tru = feedback(C, P);          % set speed -> force
    v   = lsim(T, r, t) + lsim(Tdv, d, t);
    u   = lsim(Tru, r, t) + lsim(T, d, t);

    subplot(2,1,1); hold on; grid on
    plot(t, v, 'DisplayName', names{k});
    subplot(2,1,2); hold on; grid on
    plot(t, u, 'DisplayName', names{k});
end
subplot(2,1,1); yline(v_ref,'--k','HandleVisibility','off'); xline(30,':','Hill');
ylabel('Speed (m/s)'); legend('Location','southeast');
title(sprintf('Hill test: %.0f%% slope at t = 30 s (%.0f N extra load)', grade*100, d_hill));
subplot(2,1,2); xline(30,':','Hill');
ylabel('Engine force (N)'); xlabel('Time (s)'); legend;

% What to notice:
%   P only: speed drops on the hill and STAYS lower.
%   PI: speed dips (~0.76 m/s), then recovers to 10 m/s. The integral
%       term keeps adding force until the error is zero (force rises
%       by ~490 N).
%   But the recovery is SLOW (~20 s time constant). Why? With
%   Ki/Kp = b/m the PI zero cancels the car's slow pole for set-speed
%   changes, but that slow pole still shows up for disturbances.
%   Exercise 2 below: a bigger Ki fixes this, at the cost of overshoot.
%   Look at the force at t = 0: ~5000 N. A real engine can't always
%   give that -> this is "saturation", which we handle in Phase 2.

%% 7. YOUR EXERCISES (do these before Phase 2)
% 1. Change m to 1500 (loaded car). How do P and PI results change?
% 2. Keep Kp = 500, try Ki = 5, 25, 100. What happens to overshoot?
% 3. Find Kp, Ki so the car reaches 10 m/s in < 5 s with < 10% overshoot.
% 4. Make the hill 10%. How big is the speed dip with PI?
% 5. On paper: derive V(s)/R(s) = C*P/(1+C*P) for the PI case.
%    Where are the closed-loop poles?  (check with pole(T_PI))
