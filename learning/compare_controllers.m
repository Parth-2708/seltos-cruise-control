setup_params;

o1 = sim('car_open_loop');    % no controller
o2 = sim('car_P_control');    % P
o3 = sim('car_PI_control');   % PI

figure; hold on; grid on
plot(o1.v.Time, o1.v.Data, 'LineWidth', 1.5)
plot(o2.v.Time, o2.v.Data, 'LineWidth', 1.5)
plot(o3.v.Time, o3.v.Data, 'LineWidth', 1.5)
yline(10, '--k', 'Set speed');
xline(100, ':', 'Hill');
legend('Open loop', 'P control', 'PI control', 'Location', 'southwest')
xlabel('Time (s)'); ylabel('Speed (m/s)')
title('Open loop vs P vs PI: response to a 5% hill at t = 100 s')

saveas(gcf, 'phase2_controllers.png');