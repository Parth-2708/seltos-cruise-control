setup_params;                    % m and b

o1 = sim('car_PI_control');      % PI, I = 100, no limit
o2 = sim('car_PI_saturation');   % engine limit, no anti-windup
o3 = sim('car_PI_antiwindup');   % engine limit + anti-windup

figure; hold on; grid on
plot(o1.v.Time, o1.v.Data, 'LineWidth', 1.5)
plot(o2.v.Time, o2.v.Data, 'LineWidth', 1.5)
plot(o3.v.Time, o3.v.Data, 'LineWidth', 1.5)
yline(10, '--k', 'Set speed');
legend('No limit', 'Limit, no anti-windup', 'Limit + anti-windup', 'Location', 'southeast')
xlabel('Time (s)'); ylabel('Speed (m/s)')
title('Engine limit and anti-windup (PI: Kp = 500, Ki = 100)')

saveas(gcf, 'phase2_comparison.png');   