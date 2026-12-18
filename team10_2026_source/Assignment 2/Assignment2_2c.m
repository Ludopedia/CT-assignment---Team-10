clear all; close all; clc;

% Suppress intermediate figure pop-ups
set(0, 'DefaultFigureVisible', 'off');

Ts = 0.01;     % Sample time of the Arduino (10 ms = 100 Hz)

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

%% 2. DISCRETE CONTROLLER DESIGN IN Z-DOMAIN (Adjusted for 2c)
% -------------------------------------------------------------------------
s = tf('s');

% Design motor A (Fixed values for Assignment 2c, fc = 0.5 Hz = 3.14 rad/s)
w_c_A = 0.5;       % Target crossover frequency in Hz
Ti_A = 1.1879;
K_A_gain = 0.4926;

Ds_cont_A = (Ti_A * s + 1) / (Ti_A * s);
Dz_unscaled_A = c2d(Ds_cont_A, Ts, 'ZOH'); % Discrete PI via ZOH
Dz_A = K_A_gain * Dz_unscaled_A;
L_z_A = Dz_A * Hz_A;

% Design motor B (Fixed values for Assignment 2c)
w_c_B = 0.5;       % Target crossover frequency in Hz
Ti_B = 1.1879;
K_B_gain = 0.4936;

Ds_cont_B = (Ti_B * s + 1) / (Ti_B * s);
Dz_unscaled_B = c2d(Ds_cont_B, Ts, 'ZOH');
Dz_B = K_B_gain * Dz_unscaled_B;
L_z_B = Dz_B * Hz_B;

% Print results to command window
fprintf('=== DISCRETE CONTROLLER DESIGN 2C (Z-DOMAIN, Ts = 0.01s) ===\n');
fprintf('Motor A -> f_c = %.1f Hz (%.2f rad/s), Ti = %.4f s, K_gain = %.4f\n', w_c_A, w_c_A*2*pi, Ti_A, K_A_gain);
fprintf('Motor B -> f_c = %.1f Hz (%.2f rad/s), Ti = %.4f s, K_gain = %.4f\n\n', w_c_B, w_c_B*2*pi, Ti_B, K_B_gain);

%% 3. QUESTION 2(c): SIMULATION BASED ON EXPERIMENTAL DATA
% -------------------------------------------------------------------------
data = readmatrix('data_2c_bis.csv'); 

% Read the data. 
% NOTE: The columns shifted because we added Error A and B in the Arduino code.
raw_time = data(:, 1);
ref_meas = data(:, 2);
speed_A  = data(:, 3);
speed_B  = data(:, 4);
voltage_A = data(:, 5);
voltage_B = data(:, 6);
% error_A   = data(:, 7); % Not currently used for plotting
% error_B   = data(:, 8); % Not currently used for plotting
u_p_A     = data(:, 9);  % Shifted from 7 to 9
u_i_A     = data(:, 10); % Shifted from 8 to 10
u_p_B     = data(:, 11); % Shifted from 9 to 11
u_i_B     = data(:, 12); % Shifted from 10 to 12

step_ms = 57040; % Start of step in ms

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

%% 4. DATA TRUNCATION AND ANALYSIS
% -------------------------------------------------------------------------
% Find the index where the reference drops back to zero (step down)
step_down_idx = find(t_meas > 1 & ref_meas < 1, 1);
if isempty(step_down_idx)
    idx_2c = 1:length(t_meas); % Fallback if no step down is found
else
    idx_2c = 1:(step_down_idx - 1); % Truncate right before the drop
end

% Create truncated variables for plotting
t_2c = t_meas(idx_2c);
ref_2c = ref_meas(idx_2c);
y_sim_A_2c = y_sim_A(idx_2c); y_sim_B_2c = y_sim_B(idx_2c);
speed_A_2c = speed_A(idx_2c); speed_B_2c = speed_B(idx_2c);
e_meas_A_2c = e_meas_A(idx_2c); e_sim_A_2c = e_sim_A(idx_2c);
e_meas_B_2c = e_meas_B(idx_2c); e_sim_B_2c = e_sim_B(idx_2c);
u_sat_A_2c = u_sat_A(idx_2c); voltage_A_2c = voltage_A(idx_2c);
u_sat_B_2c = u_sat_B(idx_2c); voltage_B_2c = voltage_B(idx_2c);

% Truncate P and I contributions
u_p_A_2c = u_p_A(idx_2c); u_i_A_2c = u_i_A(idx_2c);
u_p_B_2c = u_p_B(idx_2c); u_i_B_2c = u_i_B(idx_2c);

% --- Rise Time Calculations ---
info_theo_A = stepinfo(T_closed_A);
info_theo_B = stepinfo(T_closed_B);

y_target = max(ref_meas); 
info_sim_A = stepinfo(y_sim_A_2c, t_2c, y_target);
info_meas_A = stepinfo(speed_A_2c, t_2c, y_target);
info_sim_B = stepinfo(y_sim_B_2c, t_2c, y_target);
info_meas_B = stepinfo(speed_B_2c, t_2c, y_target);

fprintf('=== RISE TIME ANALYSIS (2C) ===\n');
fprintf('Motor A -> Theoretical: %.3f s | Simulated: %.3f s | Measured: %.3f s\n', info_theo_A.RiseTime, info_sim_A.RiseTime, info_meas_A.RiseTime);
fprintf('Motor B -> Theoretical: %.3f s | Simulated: %.3f s | Measured: %.3f s\n\n', info_theo_B.RiseTime, info_sim_B.RiseTime, info_meas_B.RiseTime);

% --- Controller Effort Contribution at Steady State ---
ss_idx = find(t_2c >= 6, 1); % Find time index near 6 seconds

if ~isempty(ss_idx)
    fprintf('=== CONTROLLER CONTRIBUTION AT STEADY STATE (t=6s) ===\n');
    
    % Motor A
    P_contrib_A = abs(u_p_A_2c(ss_idx));
    I_contrib_A = abs(u_i_A_2c(ss_idx));
    Total_A = P_contrib_A + I_contrib_A;
    fprintf('Motor A -> P-term: %.3f V (%.1f%%) | I-term: %.3f V (%.1f%%) | Total: %.3f V\n', ...
        P_contrib_A, (P_contrib_A/Total_A)*100, I_contrib_A, (I_contrib_A/Total_A)*100, Total_A);
        
    % Motor B
    P_contrib_B = abs(u_p_B_2c(ss_idx));
    I_contrib_B = abs(u_i_B_2c(ss_idx));
    Total_B = P_contrib_B + I_contrib_B;
    fprintf('Motor B -> P-term: %.3f V (%.1f%%) | I-term: %.3f V (%.1f%%) | Total: %.3f V\n\n', ...
        P_contrib_B, (P_contrib_B/Total_B)*100, I_contrib_B, (I_contrib_B/Total_B)*100, Total_B);
end

%% 5. GENERATE INDIVIDUAL FIGURES FOR 2(c)
% (These are saved to the Images folder but hidden from pop-up)

% --- Fig 1: Step response Motor A ---
fig1_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_A_2c, 'k-', 'LineWidth', 1.2);
plot(t_2c, speed_A_2c, 'k:', 'LineWidth', 1.0); 
grid on; xlim([-1 7]); ylim([-1 9]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_A [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor A)', 'FontSize', 10);
exportgraphics(fig1_c, 'Images/stepresponse_A_c1.png', 'Resolution', 600);

% --- Fig 2: Step response Motor B ---
fig2_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_B_2c, 'k-', 'LineWidth', 1.2);
plot(t_2c, speed_B_2c, 'k:', 'LineWidth', 1.0); 
grid on; xlim([-1 7]); ylim([-1 9]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('\omega_B [rad/s]', 'FontSize', 10);
legend('Reference', 'Simulated', 'Measured', 'Location', 'Southeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop velocity step response (Motor B)', 'FontSize', 10);
exportgraphics(fig2_c, 'Images/stepresponse_B_c1.png', 'Resolution', 600);

% --- Fig 3: Tracking Error Motor A ---
fig3_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, e_meas_A_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_A_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_A [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor A)', 'FontSize', 10);
exportgraphics(fig3_c, 'Images/trackingerror_A_c1.png', 'Resolution', 600);

% --- Fig 4: Tracking Error Motor B ---
fig4_c = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
plot(t_2c, e_meas_B_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_B_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); set(gca, 'FontSize', 9);
xlabel('Time [s]', 'FontSize', 10); ylabel('e_B [rad/s]', 'FontSize', 10);
legend('Measured', 'Simulated', 'Location', 'Northeast', 'FontSize', 8, 'Box', 'off');
title('Closed-loop tracking error (Motor B)', 'FontSize', 10);
exportgraphics(fig4_c, 'Images/trackingerror_B_c1.png', 'Resolution', 600);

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
exportgraphics(fig5_c, 'Images/controlsignal_A_c1.png', 'Resolution', 600);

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
exportgraphics(fig6_c, 'Images/controlsignal_B_c1.png', 'Resolution', 600);

% --- Fig 7: Controller Contributions (Motor A) ---
fig_contrib_A = figure('Units', 'centimeters', 'Position', [5 5 12 8]);
plot(t_2c, voltage_A_2c, 'k-', 'LineWidth', 1.5); hold on;
plot(t_2c, u_p_A_2c, 'k--', 'LineWidth', 1.5);
plot(t_2c, u_i_A_2c, 'k:', 'LineWidth', 1.5);
grid on; xlim([-1 7]); ylim([-1 8]); set(gca, 'FontSize', 10);
xlabel('Time [s]', 'FontSize', 12); ylabel('Voltage [V]', 'FontSize', 12);
legend('Total u_A', 'P-contribution (u_p)', 'I-contribution (u_i)', 'Location', 'Northeast', 'FontSize', 10, 'Box', 'on');
title('PI Controller Contributions (Motor A, Low Bandwidth)', 'FontSize', 12);
exportgraphics(fig_contrib_A, 'Images/contributions_A_c1.png', 'Resolution', 600);

% --- Fig 8: Controller Contributions (Motor B) ---
fig_contrib_B = figure('Units', 'centimeters', 'Position', [5 5 12 8]);
plot(t_2c, voltage_B_2c, 'k-', 'LineWidth', 1.5); hold on;
plot(t_2c, u_p_B_2c, 'k--', 'LineWidth', 1.5);
plot(t_2c, u_i_B_2c, 'k:', 'LineWidth', 1.5);
grid on; xlim([-1 7]); ylim([-1 8]); set(gca, 'FontSize', 10);
xlabel('Time [s]', 'FontSize', 12); ylabel('Voltage [V]', 'FontSize', 12);
legend('Total u_B', 'P-contribution (u_p)', 'I-contribution (u_i)', 'Location', 'Northeast', 'FontSize', 10, 'Box', 'on');
title('PI Controller Contributions (Motor B, Low Bandwidth)', 'FontSize', 12);
exportgraphics(fig_contrib_B, 'Images/contributions_B_c1.png', 'Resolution', 600);


%% 6. SINGLE COMPOSITE FIGURE FOR POP-UP (Summary of 2c)
set(0, 'DefaultFigureVisible', 'on');
fig_summary_c = figure('Units', 'centimeters', 'Position', [2 2 22 28]); % Made figure taller to fit 4 rows
sgtitle('Assignment 2.2(c): Controller with 0.5 Hz Crossover (Summary)', 'FontSize', 14, 'FontWeight', 'bold');

% Row 1: Step Responses
subplot(4, 2, 1); plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_A_2c, 'k-', 'LineWidth', 1.2); plot(t_2c, speed_A_2c, 'k:', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-1 9]); title('Step Response (Motor A)'); xlabel('Time [s]'); ylabel('\omega_A [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

subplot(4, 2, 2); plot(t_2c, ref_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, y_sim_B_2c, 'k-', 'LineWidth', 1.2); plot(t_2c, speed_B_2c, 'k:', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-1 9]); title('Step Response (Motor B)'); xlabel('Time [s]'); ylabel('\omega_B [rad/s]');
legend('Ref', 'Sim', 'Meas', 'Location', 'Southeast');

% Row 2: Tracking Errors
subplot(4, 2, 3); plot(t_2c, e_meas_A_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_A_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); title('Tracking Error (Motor A)'); xlabel('Time [s]'); ylabel('e_A [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

subplot(4, 2, 4); plot(t_2c, e_meas_B_2c, 'k--', 'LineWidth', 1.2); hold on;
plot(t_2c, e_sim_B_2c, 'k-', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-4 8]); title('Tracking Error (Motor B)'); xlabel('Time [s]'); ylabel('e_B [rad/s]');
legend('Meas', 'Sim', 'Location', 'Northeast');

% Row 3: Control Signals
subplot(4, 2, 5); plot(t_2c, u_sat_A_2c, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_2c, voltage_A_2c, 'k:', 'LineWidth', 1.0); yline(12, 'k-.', 'LineWidth', 1.0); yline(-12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-4 14]); title('Control Signal (Motor A)'); xlabel('Time [s]'); ylabel('u_A [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');

subplot(4, 2, 6); plot(t_2c, u_sat_B_2c, 'k-', 'LineWidth', 1.2); hold on; 
plot(t_2c, voltage_B_2c, 'k:', 'LineWidth', 1.0); yline(12, 'k-.', 'LineWidth', 1.0); yline(-12, 'k-.', 'LineWidth', 1.0);
grid on; xlim([-1 7]); ylim([-4 14]); title('Control Signal (Motor B)'); xlabel('Time [s]'); ylabel('u_B [V]');
legend('Sim', 'Meas', 'Sat', 'Location', 'Southeast');

% Row 4: P and I Contributions
subplot(4, 2, 7); plot(t_2c, voltage_A_2c, 'k-', 'LineWidth', 1.2); hold on;
plot(t_2c, u_p_A_2c, 'k--', 'LineWidth', 1.2); plot(t_2c, u_i_A_2c, 'k:', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-1 8]); title('Controller Contributions (Motor A)'); xlabel('Time [s]'); ylabel('Voltage [V]');
legend('Total', 'P-term', 'I-term', 'Location', 'Northeast');

subplot(4, 2, 8); plot(t_2c, voltage_B_2c, 'k-', 'LineWidth', 1.2); hold on;
plot(t_2c, u_p_B_2c, 'k--', 'LineWidth', 1.2); plot(t_2c, u_i_B_2c, 'k:', 'LineWidth', 1.2);
grid on; xlim([-1 7]); ylim([-1 8]); title('Controller Contributions (Motor B)'); xlabel('Time [s]'); ylabel('Voltage [V]');
legend('Total', 'P-term', 'I-term', 'Location', 'East');