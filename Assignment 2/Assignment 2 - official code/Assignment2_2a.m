clear; close all; clc;

set(0, 'DefaultFigureVisible', 'off');
if ~exist('Images', 'dir'), mkdir('Images'); end

Ts = 0.01;          % Sample time [s] (10 ms = 100 Hz)
PM = 80;            % Target phase margin [deg]
APL = 15;           % Additional phase lag [deg]
phi_target = -180 + PM + APL; % -85 deg

% 1. Rebuild discrete plant & PI controllers
Hz_A = tf(0.6424, [1 -0.6734 0], Ts);
Hz_B = tf(0.5828, [1 -0.7034 0], Ts);
s = tf('s');

phase_eq_A = @(w) rad2deg(angle(freqresp(Hz_A, w)));
w_c_A = fzero(@(w) phase_eq_A(w) - phi_target, 50);
Ti_A = tand(90 - APL) / w_c_A;
Dz_unscaled_A = c2d((Ti_A * s + 1) / (Ti_A * s), Ts, 'ZOH');
K_A_gain = 1 / abs(squeeze(freqresp(Dz_unscaled_A * Hz_A, w_c_A)));
Dz_A = K_A_gain * Dz_unscaled_A;

phase_eq_B = @(w) rad2deg(angle(freqresp(Hz_B, w)));
w_c_B = fzero(@(w) phase_eq_B(w) - phi_target, 50);
Ti_B = tand(90 - APL) / w_c_B;
Dz_unscaled_B = c2d((Ti_B * s + 1) / (Ti_B * s), Ts, 'ZOH');
K_B_gain = 1 / abs(squeeze(freqresp(Dz_unscaled_B * Hz_B, w_c_B)));
Dz_B = K_B_gain * Dz_unscaled_B;

% 2. Load experimental data
data = readmatrix('data_2a.csv');
raw_time  = data(:, 1);
ref_meas  = data(:, 2);
speed_A   = data(:, 3);
speed_B   = data(:, 4);
voltage_A = data(:, 5);
voltage_B = data(:, 6);

step_ms = 228860; % Start of step [ms]
t_meas = (raw_time - step_ms) / 1000;
t_sim  = (0:length(raw_time)-1)' * Ts;

% 3. Simulate closed-loop responses
T_closed_A = feedback(Dz_A * Hz_A, 1);
T_control_A = feedback(Dz_A, Hz_A);
y_sim_A = lsim(T_closed_A, ref_meas, t_sim);
u_sim_A = lsim(T_control_A, ref_meas, t_sim);
u_sat_A = max(min(u_sim_A, 12), -12);

T_closed_B = feedback(Dz_B * Hz_B, 1);
T_control_B = feedback(Dz_B, Hz_B);
y_sim_B = lsim(T_closed_B, ref_meas, t_sim);
u_sim_B = lsim(T_control_B, ref_meas, t_sim);
u_sat_B = max(min(u_sim_B, 12), -12);

% 4. Step metrics
idx_step = (t_meas >= 0) & (t_meas <= 1.5);
t_step = t_meas(idx_step);
y_target = 7;

S_sim_A  = stepinfo(y_sim_A(idx_step), t_step, y_target);
S_meas_A = stepinfo(speed_A(idx_step), t_step, y_target);
S_sim_B  = stepinfo(y_sim_B(idx_step), t_step, y_target);
S_meas_B = stepinfo(speed_B(idx_step), t_step, y_target);

fprintf('=== STEP RESPONSE METRICS ===\n');
fprintf('Motor A - Simulated: Rise Time = %.3f s, Settling Time = %.3f s, Overshoot = %.2f %%\n', S_sim_A.RiseTime, S_sim_A.SettlingTime, S_sim_A.Overshoot);
fprintf('Motor A - Measured:  Rise Time = %.3f s, Settling Time = %.3f s, Overshoot = %.2f %%\n', S_meas_A.RiseTime, S_meas_A.SettlingTime, S_meas_A.Overshoot);
fprintf('Motor B - Simulated: Rise Time = %.3f s, Settling Time = %.3f s, Overshoot = %.2f %%\n', S_sim_B.RiseTime, S_sim_B.SettlingTime, S_sim_B.Overshoot);
fprintf('Motor B - Measured:  Rise Time = %.3f s, Settling Time = %.3f s, Overshoot = %.2f %%\n\n', S_meas_B.RiseTime, S_meas_B.SettlingTime, S_meas_B.Overshoot);

% 5. Individual figures
fig1 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_A, 'k-', 'LineWidth', 1.2);
plot(t_meas, speed_A, 'k:', 'LineWidth', 1.0);
grid on; xlim([-0.25 0.75]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_A [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor A)', 'FontSize', 10);
exportgraphics(fig1, 'Images/stepresponse_A.png', 'Resolution', 600);

fig2 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_B, 'k-', 'LineWidth', 1.2);
plot(t_meas, speed_B, 'k:', 'LineWidth', 1.0);
grid on; xlim([-0.25 0.75]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_B [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor B)', 'FontSize', 10);
exportgraphics(fig2, 'Images/stepresponse_B.png', 'Resolution', 600);

fig3 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
e_meas_A = ref_meas - speed_A;
e_sim_A  = ref_meas - y_sim_A;
plot(t_meas, e_meas_A, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_A, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.25 0.75]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_A [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor A)', 'FontSize', 10);
exportgraphics(fig3, 'Images/trackingerror_A.png', 'Resolution', 600);

fig4 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
e_meas_B = ref_meas - speed_B;
e_sim_B  = ref_meas - y_sim_B;
plot(t_meas, e_meas_B, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_B, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.25 0.75]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_B [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor B)', 'FontSize', 10);
exportgraphics(fig4, 'Images/trackingerror_B.png', 'Resolution', 600);

fig5 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, u_sat_A, 'k-', 'LineWidth', 1.2); hold on;
plot(t_meas, voltage_A, 'k:', 'LineWidth', 1.0);
yline(12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-0.25 0.75]); ylim([-4 14]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('u_A [V]', 'FontSize', 10);
legend('Simulated', 'Measured', 'Saturation', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'on');
title('Motor input voltage (Motor A)', 'FontSize', 10);
exportgraphics(fig5, 'Images/controlsignal_A.png', 'Resolution', 600);

fig6 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, u_sat_B, 'k-', 'LineWidth', 1.2); hold on;
plot(t_meas, voltage_B, 'k:', 'LineWidth', 1.0);
yline(12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-0.25 0.75]); ylim([-4 14]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('u_B [V]', 'FontSize', 10);
legend('Simulated', 'Measured', 'Saturation', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'on');
title('Motor input voltage (Motor B)', 'FontSize', 10);
exportgraphics(fig6, 'Images/controlsignal_B.png', 'Resolution', 600);

% 6. Composite summary figure
set(0, 'DefaultFigureVisible', 'on');

figure('Units', 'centimeters', 'Position', [2 2 20 22]);
sgtitle('Assignment 2.2(a): Closed-Loop Validation Summary', 'FontSize', 14, 'FontWeight', 'bold');

subplot(3, 2, 1);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_A, 'k-', 'LineWidth', 1.2);
plot(t_meas, speed_A, 'k:', 'LineWidth', 1.0);
grid on; xlim([-0.1 0.6]); title('Step Response (Motor A)');
xlabel('Time [s]'); ylabel('\omega_A [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

subplot(3, 2, 2);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_B, 'k-', 'LineWidth', 1.2);
plot(t_meas, speed_B, 'k:', 'LineWidth', 1.0);
grid on; xlim([-0.1 0.6]); title('Step Response (Motor B)');
xlabel('Time [s]'); ylabel('\omega_B [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

subplot(3, 2, 3);
plot(t_meas, e_meas_A, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_A, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.1 0.6]); title('Tracking Error (Motor A)');
xlabel('Time [s]'); ylabel('e_A [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

subplot(3, 2, 4);
plot(t_meas, e_meas_B, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_B, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.1 0.6]); title('Tracking Error (Motor B)');
xlabel('Time [s]'); ylabel('e_B [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

subplot(3, 2, 5);
plot(t_meas, u_sat_A, 'k-', 'LineWidth', 1.2); hold on;
plot(t_meas, voltage_A, 'k:', 'LineWidth', 1.0);
yline(12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-0.1 0.6]); ylim([-4 14]); title('Control Signal (Motor A)');
xlabel('Time [s]'); ylabel('u_A [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');

subplot(3, 2, 6);
plot(t_meas, u_sat_B, 'k-', 'LineWidth', 1.2); hold on;
plot(t_meas, voltage_B, 'k:', 'LineWidth', 1.0);
yline(12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-0.1 0.6]); ylim([-4 14]); title('Control Signal (Motor B)');
xlabel('Time [s]'); ylabel('u_B [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');