% fit_roadload.m - fit Cd and Crr to official EPA road-load data
% Source: EPA 2021 test car list, Kia Seltos 2.0L, "Target Coef" A, B, C
A_lb = 34.717;  B_lb = -0.02225;  C_lb = 0.027496;
m_test = 3500*0.45359;        % test weight [kg]
rho = 1.2;  A = 2.45;  g = 9.81;

v_kmh = (20:115)';
v_mph = v_kmh/1.609344;
F = 4.4482*(A_lb + B_lb*v_mph + C_lb*v_mph.^2);     % official drag force [N]

% fit F = p(1) + p(2)*v^2   (tyres + air)
v = v_kmh/3.6;
p = [ones(size(v)), v.^2] \ F;
Crr_fit = p(1)/(m_test*g);
Cd_fit  = 2*p(2)/(rho*A);
fprintf('Cd = %.3f, Crr = %.4f\n', Cd_fit, Crr_fit);

if ~exist('figures', 'dir'), mkdir('figures'); end
figure; hold on; grid on
plot(v_kmh, F, 'o', 'DisplayName', 'EPA data');
plot(v_kmh, p(1) + p(2)*v.^2, 'LineWidth', 1.5, 'DisplayName', 'Fit');
xlabel('Speed (km/h)'); ylabel('Drag force (N)');
legend('Location', 'northwest');
exportgraphics(gcf, fullfile('figures', 'roadload_fit.png'), 'Resolution', 200);
