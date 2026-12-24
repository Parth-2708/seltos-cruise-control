% design_pi.m - PI gains from the linearized Seltos model
seltos_params;

v0    = 90/3.6;              % operating point [m/s]
k_lin = rho*Cd*A*v0;         % slope of air drag at v0 [N/(m/s)]
s = tf('s');
G = 1/(m*s + k_lin);         % linearized car: force -> speed

zeta = 1.0;                  % damping ratio
wn   = 0.3;                  % natural frequency [rad/s]

Ki = m*wn^2;
Kp = 2*zeta*wn*m - k_lin;
fprintf('Designed: Kp = %.0f, Ki = %.1f\n', Kp, Ki);

C = pid(Kp, Ki);
L = C*G;                     % open loop
T = feedback(L, 1);          % closed loop
[~, Pm] = margin(L);
info = stepinfo(T);
fprintf('Phase margin %.0f deg | linear: rise %.1f s, settle %.1f s, overshoot %.1f %%\n', ...
        Pm, info.RiseTime, info.SettlingTime, info.Overshoot);

C_auto = pidtune(G, 'PI');   % MATLAB's automatic tuner, for comparison
fprintf('pidtune:  Kp = %.0f, Ki = %.1f\n', C_auto.Kp, C_auto.Ki);

figure; step(T, 40); grid on; title('Linear closed loop: 1 m/s set-speed step');
saveas(gcf, fullfile('figures', 'design_step.png'));
figure; margin(L); grid on;
saveas(gcf, fullfile('figures', 'design_bode.png'));