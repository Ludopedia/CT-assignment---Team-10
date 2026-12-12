clear all; close all; clc;

% Suppress intermediate figure pop-ups
set(0, 'DefaultFigureVisible', 'off');

Ts = 0.01;     % Sample time of the Arduino (10 ms = 100 Hz)
PM = 80;       % Target phase margin (deg)
APL = 15;      % Additional Phase Lag (deg)
phi_target = -180 + PM + APL; % -110°

%% 1. PARAMETERS FROM ASSIGNMENT 1
% -------------------------------------------------------------------------
% Motor A
a1_A = -0.6734;
b1_A = 0.6424;
Hz_A = tf(b1_A, [1 a1_A 0], Ts); % H_z(z) = b1 / (z * (z + a1))

% Motor B
a1_B = -0.7034;
b1_B = 0.5828;
Hz_B = tf(b1_B, [1 a1_B 0], Ts);

%% 2. DISCRETE CONTROLLER DESIGN IN THE Z-DOMAIN
% -------------------------------------------------------------------------
s = tf('s');

% Design motor A 
phase_eq_A = @(w) rad2deg(angle(freqresp(Hz_A, w)));
w_c_A = fzero(@(w) phase_eq_A(w) - phi_target, 50);
Ti_A = tand(90 - APL) / w_c_A;
Ds_cont_A = (Ti_A * s + 1) / (Ti_A * s);
Dz_unscaled_A = c2d(Ds_cont_A, Ts, 'ZOH'); % Discrete PI via ZOH
mag_at_wc_A = abs(squeeze(freqresp(Dz_unscaled_A * Hz_A, w_c_A)));
K_A_gain = 1 / mag_at_wc_A;
Dz_A = K_A_gain * Dz_unscaled_A;
L_z_A = Dz_A * Hz_A;

% Design motor B 
phase_eq_B = @(w) rad2deg(angle(freqresp(Hz_B, w)));
w_c_B = fzero(@(w) phase_eq_B(w) - phi_target, 50);
Ti_B = tand(90 - APL) / w_c_B;
Ds_cont_B = (Ti_B * s + 1) / (Ti_B * s);
Dz_unscaled_B = c2d(Ds_cont_B, Ts, 'ZOH');
mag_at_wc_B = abs(squeeze(freqresp(Dz_unscaled_B * Hz_B, w_c_B)));
K_B_gain = 1 / mag_at_wc_B;
Dz_B = K_B_gain * Dz_unscaled_B;
L_z_B = Dz_B * Hz_B;

% Print results to command window
fprintf('=== DISCRETE CONTROLLER DESIGN (Z-DOMAIN, Ts = 0.01s) ===\n');
fprintf('Motor A -> w_c = %.4f rad/s, Ti = %.4f s, Kp = %.4f\n', w_c_A, Ti_A, K_A_gain);
fprintf('Motor B -> w_c = %.4f rad/s, Ti = %.4f s, Kp = %.4f\n\n', w_c_B, Ti_B, K_B_gain);

%% 3. QUESTION 2(b): SIMULATION BASED ON EXPERIMENTAL DATA
% -------------------------------------------------------------------------
data = readmatrix('data_2b.csv'); 

% Read the data
raw_time = data(:, 1);
ref_meas = data(:, 2);
speed_A  = data(:, 3);
speed_B  = data(:, 4);
voltage_A = data(:, 5);
voltage_B = data(:, 6);

step_ms = 308070; % start of step in ms

% Time vector shifted so the step occurs at t = 0 s
t_meas = (raw_time - step_ms) / 1000;
t_sim = (0:length(raw_time)-1)' * Ts;

% Simulation of the closed-loop system (Motor A)
T_closed_A = feedback(Dz_A * Hz_A, 1);
T_control_A = feedback(Dz_A, Hz_A);
[y_sim_A, ~] = lsim(T_closed_A, ref_meas, t_sim);
[u_sim_A, ~] = lsim(T_control_A, ref_meas, t_sim);
u_sat_A = max(min(u_sim_A, 12), -12);

% Simulation of the closed-loop system (Motor B)
T_closed_B = feedback(Dz_B * Hz_B, 1);
T_control_B = feedback(Dz_B, Hz_B);
[y_sim_B, ~] = lsim(T_closed_B, ref_meas, t_sim);
[u_sim_B, ~] = lsim(T_control_B, ref_meas, t_sim);
u_sat_B = max(min(u_sim_B, 12), -12);

% Calculate tracking errors
e_meas_A = ref_meas - speed_A; 
e_sim_A = ref_meas - y_sim_A;
e_meas_B = ref_meas - speed_B; 
e_sim_B = ref_meas - y_sim_B;

%% 4. GENERATE INDIVIDUAL FIGURES FOR 2(b)
% --- Fig 1: Step response Motor A ---
fig1 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_A, 'k-', 'LineWidth', 1.2);
plot(t_meas, speed_A, 'k:', 'LineWidth', 1.0); 
grid on; xlim([-0.25 0.75]); ylim([-1 11]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_A [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor A)', 'FontSize', 10);
exportgraphics(fig1, 'Images/stepresponse_A_b.png', 'Resolution', 600);

% --- Fig 2: Step response Motor B ---
fig2 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_B, 'k-', 'LineWidth', 1.2);
plot(t_meas, speed_B, 'k:', 'LineWidth', 1.0); 
grid on; xlim([-0.25 0.75]); ylim([-1 11]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_B [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor B)', 'FontSize', 10);
exportgraphics(fig2, 'Images/stepresponse_B_b.png', 'Resolution', 600);

% --- Fig 3: Tracking Error Motor A ---
fig3 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, e_meas_A, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_A, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.25 0.75]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_A [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor A)', 'FontSize', 10);
exportgraphics(fig3, 'Images/trackingerror_A_b.png', 'Resolution', 600);

% --- Fig 4: Tracking Error Motor B ---
fig4 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, e_meas_B, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_B, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.25 0.75]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_B [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor B)', 'FontSize', 10);
exportgraphics(fig4, 'Images/trackingerror_B_b.png', 'Resolution', 600);

% --- Fig 5: Control Signal Motor A ---
fig5 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, u_sat_A, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_meas, voltage_A, 'k:', 'LineWidth', 1.0); 
yline(12, 'k-.', 'LineWidth', 1.0); 
grid on; xlim([-0.25 0.75]); ylim([-4 14]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('u_A [V]', 'FontSize', 10);
legend('Simulated', 'Measured', 'Saturation', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'on');
title('Motor input voltage (Motor A)', 'FontSize', 10);
exportgraphics(fig5, 'Images/controlsignal_A_b.png', 'Resolution', 600);

% --- Fig 6: Control Signal Motor B ---
fig6 = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_meas, u_sat_B, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_meas, voltage_B, 'k:', 'LineWidth', 1.0); 
yline(12, 'k-.', 'LineWidth', 1.0); 
grid on; xlim([-0.25 0.75]); ylim([-4 14]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('u_B [V]', 'FontSize', 10);
legend('Simulated', 'Measured', 'Saturation', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'on');
title('Motor input voltage (Motor B)', 'FontSize', 10);
exportgraphics(fig6, 'Images/controlsignal_B_b.png', 'Resolution', 600);


%% 5. QUESTION 2(c): GENERATE INDIVIDUAL FIGURES (Truncated before step down)
% -------------------------------------------------------------------------
% Find the index where the reference drops back to zero (the step down)
step_down_idx = find(t_meas > 1 & ref_meas < 1, 1);
if isempty(step_down_idx)
    idx_2c = 1:length(t_meas); % Fallback if no step down is found
else
    idx_2c = 1:(step_down_idx - 1); % Truncate right before the drop
end

% Create truncated variables for plotting 2(c)
t_2c = t_meas(idx_2c);
ref_2c = ref_meas(idx_2c);
y_sim_A_2c = y_sim_A(idx_2c); y_sim_B_2c = y_sim_B(idx_2c);
speed_A_2c = speed_A(idx_2c); speed_B_2c = speed_B(idx_2c);
e_meas_A_2c = e_meas_A(idx_2c); e_sim_A_2c = e_sim_A(idx_2c);
e_meas_B_2c = e_meas_B(idx_2c); e_sim_B_2c = e_sim_B(idx_2c);
u_sat_A_2c = u_sat_A(idx_2c); voltage_A_2c = voltage_A(idx_2c);
u_sat_B_2c = u_sat_B(idx_2c); voltage_B_2c = voltage_B(idx_2c);

% --- Fig 1: Step response Motor A ---
fig1_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_A_2c, 'k-', 'LineWidth', 1.2);
plot(t_2c, speed_A_2c, 'k:', 'LineWidth', 1.0); 
grid on; xlim([-1 7]); ylim([-1 9]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_A [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor A)', 'FontSize', 10);
exportgraphics(fig1_c, 'Images/stepresponse_A_c2.png', 'Resolution', 600);

% --- Fig 2: Step response Motor B ---
fig2_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_B_2c, 'k-', 'LineWidth', 1.2);
plot(t_2c, speed_B_2c, 'k:', 'LineWidth', 1.0); 
grid on; xlim([-1 7]); ylim([-1 9]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_B [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor B)', 'FontSize', 10);
exportgraphics(fig2_c, 'Images/stepresponse_B_c2.png', 'Resolution', 600);

% --- Fig 3: Tracking Error Motor A ---
fig3_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, e_meas_A_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_A_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_A [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor A)', 'FontSize', 10);
exportgraphics(fig3_c, 'Images/trackingerror_A_c2.png', 'Resolution', 600);

% --- Fig 4: Tracking Error Motor B ---
fig4_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, e_meas_B_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_B_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_B [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor B)', 'FontSize', 10);
exportgraphics(fig4_c, 'Images/trackingerror_B_c2.png', 'Resolution', 600);

% --- Fig 5: Control Signal Motor A ---
fig5_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, u_sat_A_2c, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_2c, voltage_A_2c, 'k:', 'LineWidth', 1.0); 
yline(12, 'k-.', 'LineWidth', 1.0); 
yline(-12, 'k-.', 'LineWidth', 1.0); 
grid on; xlim([-1 7]); ylim([-4 14]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('u_A [V]', 'FontSize', 10);
legend('Simulated', 'Measured', 'Saturation', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'on');
title('Motor input voltage (Motor A)', 'FontSize', 10);
exportgraphics(fig5_c, 'Images/controlsignal_A_c2.png', 'Resolution', 600);

% --- Fig 6: Control Signal Motor B ---
fig6_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, u_sat_B_2c, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_2c, voltage_B_2c, 'k:', 'LineWidth', 1.0); 
yline(12, 'k-.', 'LineWidth', 1.0); 
yline(-12, 'k-.', 'LineWidth', 1.0); 
grid on; xlim([-1 7]); ylim([-4 14]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('u_B [V]', 'FontSize', 10);
legend('Simulated', 'Measured', 'Saturation', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'on');
title('Motor input voltage (Motor B)', 'FontSize', 10);
exportgraphics(fig6_c, 'Images/controlsignal_B_c2.png', 'Resolution', 600);


%% 6. POP-UP SUMMARY FIGURES
% -------------------------------------------------------------------------
% Enable visibility for the two final summary figures
set(0, 'DefaultFigureVisible', 'on');

% --- SUMMARY 2(b) ---
fig_summary_b = figure('Units', 'centimeters', 'Position', [2 2 20 22]);
sgtitle('Assignment 2.2(b): Constant Force Disturbance (Summary)', 'FontSize', 14, 'FontWeight', 'bold');

subplot(3, 2, 1); plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_A, 'k-', 'LineWidth', 1.2); plot(t_meas, speed_A, 'k:', 'LineWidth', 1.0);
grid on; xlim([-0.1 0.6]); ylim([-1 11]); title('Step Response (Motor A)'); xlabel('Time [s]'); ylabel('\omega_A [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

subplot(3, 2, 2); plot(t_meas, ref_meas, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, y_sim_B, 'k-', 'LineWidth', 1.2); plot(t_meas, speed_B, 'k:', 'LineWidth', 1.0);
grid on; xlim([-0.1 0.6]); ylim([-1 11]); title('Step Response (Motor B)'); xlabel('Time [s]'); ylabel('\omega_B [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

subplot(3, 2, 3); plot(t_meas, e_meas_A, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_A, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.1 0.6]); title('Tracking Error (Motor A)'); xlabel('Time [s]'); ylabel('e_A [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

subplot(3, 2, 4); plot(t_meas, e_meas_B, 'k--', 'LineWidth', 1.2); hold on;
plot(t_meas, e_sim_B, 'k-', 'LineWidth', 1.2);
grid on; xlim([-0.1 0.6]); title('Tracking Error (Motor B)'); xlabel('Time [s]'); ylabel('e_B [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

subplot(3, 2, 5); plot(t_meas, u_sat_A, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_meas, voltage_A, 'k:', 'LineWidth', 1.0); yline(12, 'k-.', 'LineWidth', 1.0); 
grid on; xlim([-0.1 0.6]); ylim([-4 14]); title('Control Signal (Motor A)'); xlabel('Time [s]'); ylabel('u_A [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');

subplot(3, 2, 6); plot(t_meas, u_sat_B, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_meas, voltage_B, 'k:', 'LineWidth', 1.0); yline(12, 'k-.', 'LineWidth', 1.0); 
grid on; xlim([-0.1 0.6]); ylim([-4 14]); title('Control Signal (Motor B)'); xlabel('Time [s]'); ylabel('u_B [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');


% --- SUMMARY 2(c) ---
fig_summary_c = figure('Units', 'centimeters', 'Position', [4 4 20 22]);
sgtitle('Assignment 2.2(c): Controller with 0.5 Hz Crossover (Summary)', 'FontSize', 14, 'FontWeight', 'bold');

subplot(3, 2, 1); plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_A_2c, 'k-', 'LineWidth', 1.2); plot(t_2c, speed_A_2c, 'k:', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-1 9]); title('Step Response (Motor A)'); xlabel('Time [s]'); ylabel('\omega_A [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

subplot(3, 2, 2); plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_B_2c, 'k-', 'LineWidth', 1.2); plot(t_2c, speed_B_2c, 'k:', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-1 9]); title('Step Response (Motor B)'); xlabel('Time [s]'); ylabel('\omega_B [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

subplot(3, 2, 3); plot(t_2c, e_meas_A_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_A_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); title('Tracking Error (Motor A)'); xlabel('Time [s]'); ylabel('e_A [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

subplot(3, 2, 4); plot(t_2c, e_meas_B_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_B_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); title('Tracking Error (Motor B)'); xlabel('Time [s]'); ylabel('e_B [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

subplot(3, 2, 5); plot(t_2c, u_sat_A_2c, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_2c, voltage_A_2c, 'k:', 'LineWidth', 1.0); yline(12, 'k-.', 'LineWidth', 1.0); yline(-12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-4 14]); title('Control Signal (Motor A)'); xlabel('Time [s]'); ylabel('u_A [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');

subplot(3, 2, 6); plot(t_2c, u_sat_B_2c, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_2c, voltage_B_2c, 'k:', 'LineWidth', 1.0); yline(12, 'k-.', 'LineWidth', 1.0); yline(-12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-4 14]); title('Control Signal (Motor B)'); xlabel('Time [s]'); ylabel('u_B [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');