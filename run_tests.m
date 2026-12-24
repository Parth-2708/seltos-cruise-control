% run_tests.m - runs the Seltos model 6 times and compares the results
% Needs in this folder: seltos_params.m, design_pi.m
% Needs in models/    : seltos_cruise_v2.slx (controller with the aw switch)

clear; close all; clc
addpath('models');
model = 'seltos_cruise_v2';
if ~exist('figures', 'dir'), mkdir('figures'); end

design_pi;                 % loads the car, calculates Kp and Ki
close all
m_normal  = m;             % remember the normal car
Cd_normal = Cd;

% ---------- the 6 tests ----------
%         name                     aw  rate_lim  mass x  Cd x
tests = {'No anti-windup',         0,  1e6,      1.0,    1.0
         'Anti-windup',            1,  1e6,      1.0,    1.0
         'Anti-windup + ramp',     1,  1.5,      1.0,    1.0
         'Car 20% heavier',        1,  1e6,      1.2,    1.0
         'Air drag 20% higher',    1,  1e6,      1.0,    1.2
         'Air drag 20% lower',     1,  1e6,      1.0,    0.8};

n = size(tests, 1);
T_all = cell(n, 1);  V_all = cell(n, 1);
numbers = zeros(n, 6);

for k = 1:n
    aw       = tests{k, 2};
    rate_lim = tests{k, 3};
    m        = m_normal  * tests{k, 4};   % only the CAR changes here,
    Cd       = Cd_normal * tests{k, 5};   % Kp and Ki stay the same

    out = sim(model);                     % press "Run"

    t = out.v_log.Time;
    v = squeeze(out.v_log.Data);          % speed [m/s]
    u = squeeze(out.u_log.Data);          % force [N]
    kmh = v*3.6;
    a = gradient(v, t);                   % acceleration [m/s^2]

    climb = t >= t_set & t < t_hill;      % after the speed change, before the hill
    hill  = t >= t_hill;

    peak   = max(kmh(climb));
    t98    = t(find(climb & kmh >= 98, 1)) - t_set;
    last   = find(climb & abs(kmh - 100) > 2, 1, 'last');
    settle = t(last) - t_set;             % after this it stays within 2 km/h

    numbers(k, :) = [peak, t98, settle, max(a(climb)), max(u), min(kmh(hill))];
    T_all{k} = t;  V_all{k} = kmh;
    fprintf('Finished test %d of %d: %s\n', k, n, tests{k, 1});
end

% ---------- results table ----------
results = array2table(round(numbers, 2), 'VariableNames', ...
    {'Peak_kmh', 'TimeTo98_s', 'Settle_s', 'PeakAccel_ms2', 'MaxForce_N', 'HillLow_kmh'});
results = [table(string(tests(:, 1)), 'VariableNames', {'Test'}), results];
disp(results)
writetable(results, fullfile('figures', 'results.csv'));

% ---------- figures ----------
draw(T_all, V_all, tests, [1 2],     'Anti-windup off and on',        'fig1_antiwindup.png');
draw(T_all, V_all, tests, [2 3],     'Sudden change and gentle ramp', 'fig2_ramp.png');
draw(T_all, V_all, tests, [2 4 5 6], 'Same controller, different cars', 'fig3_robustness.png');

seltos_params;             % put the normal car back

function draw(T_all, V_all, tests, which_ones, heading, file)
    figure; theme(gcf, 'light'); hold on; grid on
    for k = which_ones
        plot(T_all{k}, V_all{k}, 'LineWidth', 1.5, 'DisplayName', tests{k, 1});
    end
    yline(100, '--k', 'HandleVisibility', 'off');
    xlabel('Time (s)'); ylabel('Speed (km/h)');
    title(heading); legend('Location', 'southeast');
    exportgraphics(gcf, fullfile('figures', file), 'Resolution', 200);
end