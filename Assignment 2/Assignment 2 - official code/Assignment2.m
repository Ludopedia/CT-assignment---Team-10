clear all; close all; clc;

Ts = 0.01;     % Sampletijd van de Arduino (10 ms = 100 Hz)
PM = 55;       % Doel faserand (deg)
APL = 15;      % Additional Phase Lag (deg)
phi_target = -180 + PM + APL; % -120°

%% 1. PARAMETERS UIT ASSIGNMENT 1
% -------------------------------------------------------------------------
% Motor A
a1_A = -0.6734;
b1_A = 0.6424;
Hz_A = tf([0 b1_A], [1 a1_A 0], Ts); % H_z(z) = b1 / (z * (z + a1))

% Motor B
a1_B = -0.7034;
b1_B = 0.5828;
Hz_B = tf([0 b1_B], [1 a1_B 0], Ts);

%% 2. DISCREET REGELAAR ONTWERP IN HET Z-DOMEIN
% -------------------------------------------------------------------------
s = tf('s');

% Ontwerp motor A 
phase_eq_A = @(w) rad2deg(angle(freqresp(Hz_A, w)));
w_c_A = fzero(@(w) phase_eq_A(w) - phi_target, 50);

Ti_A = tand(90 - APL) / w_c_A;
Ds_cont_A = (Ti_A * s + 1) / (Ti_A * s);
Dz_unscaled_A = c2d(Ds_cont_A, Ts, 'ZOH'); % Discrete PI via ZOH

mag_at_wc_A = abs(squeeze(freqresp(Dz_unscaled_A * Hz_A, w_c_A)));
K_A_gain = 1 / mag_at_wc_A;
Dz_A = K_A_gain * Dz_unscaled_A;
L_z_A = Dz_A * Hz_A;

% Ontwerp motor B 
phase_eq_B = @(w) rad2deg(angle(freqresp(Hz_B, w)));
w_c_B = fzero(@(w) phase_eq_B(w) - phi_target, 50);

Ti_B = tand(90 - APL) / w_c_B;
Ds_cont_B = (Ti_B * s + 1) / (Ti_B * s);
Dz_unscaled_B = c2d(Ds_cont_B, Ts, 'ZOH');

mag_at_wc_B = abs(squeeze(freqresp(Dz_unscaled_B * Hz_B, w_c_B)));
K_B_gain = 1 / mag_at_wc_B;
Dz_B = K_B_gain * Dz_unscaled_B;
L_z_B = Dz_B * Hz_B;

% Print resultaten in de command window
fprintf('=== DISCREET REGELAAR ONTWERP (Z-DOMAIN, Ts = 0.01s) ===\n');
fprintf('Motor A -> w_c = %.4f rad/s, Ti = %.4f s, Kp = %.4f\n', w_c_A, Ti_A, K_A_gain);
fprintf('Motor B -> w_c = %.4f rad/s, Ti = %.4f s, Kp = %.4f\n\n', w_c_B, Ti_B, K_B_gain);

%% 3. BODE PLOTS GENEREREN (Motor A & B)
% -------------------------------------------------------------------------
[Gm_A, Pm_A, Wcp_A, Wcg_A] = margin(L_z_A);
[Gm_B, Pm_B, Wcp_B, Wcg_B] = margin(L_z_B);

% Omrekenen van Gain Margin naar dB voor de titel
Gm_dB_A = 20*log10(Gm_A);
Gm_dB_B = 20*log10(Gm_B);

% --- Discrete bode plot motor A ---
figure('Units', 'centimeters', 'Position', [5 5 16 12]);
margin(L_z_A);

h_lines_A = findall(gcf, 'Type', 'line');
set(h_lines_A, 'Color', 'k', 'LineWidth', 1.5);

raw_ax = findall(gcf, 'Type', 'axes');
plot_ax_A = [];
for i = 1:length(raw_ax)
    pos = get(raw_ax(i), 'Position');
    if length(pos) == 4
        plot_ax_A(end+1) = raw_ax(i);
    end
end

% Sorteer de assen op verticale positie zonder dot-notatie
pos_y_A = zeros(length(plot_ax_A), 1);
for i = 1:length(plot_ax_A)
    p = get(plot_ax_A(i), 'Position');
    pos_y_A(i) = p(2);
end
[~, idx] = sort(pos_y_A, 'descend');
plot_ax_A = plot_ax_A(idx);

for i = 1:length(plot_ax_A)
    axes(plot_ax_A(i)); hold on;
    xlim([1 pi/Ts]);
    xline(Wcg_A, 'k--', 'LineWidth', 1.5);
    hold off;
    grid on;
    set(plot_ax_A(i), 'FontSize', 11);
end

ylabel(plot_ax_A(1), 'Magnitude', 'FontSize', 40, 'Color', 'k');
ylabel(plot_ax_A(2), 'Phase [^\circ]', 'FontSize', 40, 'Color', 'k');
xlabel(plot_ax_A(1), 'Frequency', 'FontSize', 40, 'Color', 'k');

title_str_A = sprintf('Bode diagram (Motor A) (PM = %.1f^\\circ, GM = %.1f dB, \\omega_c = %.1f rad/s)', Pm_A, Gm_dB_A, Wcg_A);
title(plot_ax_A(1), title_str_A, 'FontSize', 40, 'FontWeight', 'bold');


% --- Discrete bode plot motor B ---
figure('Units', 'centimeters', 'Position', [5 5 16 12]);
margin(L_z_B);

h_lines_B = findall(gcf, 'Type', 'line');
set(h_lines_B, 'Color', 'k', 'LineWidth', 1.5);

raw_ax = findall(gcf, 'Type', 'axes');
plot_ax_B = [];
for i = 1:length(raw_ax)
    pos = get(raw_ax(i), 'Position');
    if length(pos) == 4
        plot_ax_B(end+1) = raw_ax(i);
    end
end

pos_y_B = zeros(length(plot_ax_B), 1);
for i = 1:length(plot_ax_B)
    p = get(plot_ax_B(i), 'Position');
    pos_y_B(i) = p(2);
end
[~, idx] = sort(pos_y_B, 'descend');
plot_ax_B = plot_ax_B(idx);

for i = 1:length(plot_ax_B)
    axes(plot_ax_B(i)); hold on;
    xlim([1 pi/Ts]);
    xline(Wcg_B, 'k--', 'LineWidth', 1.5);
    hold off;
    grid on;
    set(plot_ax_B(i), 'FontSize', 11);
end

ylabel(plot_ax_B(1), 'Magnitude', 'FontSize', 40, 'Color', 'k');
ylabel(plot_ax_B(2), 'Phase [^\circ]', 'FontSize', 40, 'Color', 'k');
xlabel(plot_ax_B(1), 'Frequency', 'FontSize', 40, 'Color', 'k');

title_str_B = sprintf('Bode diagram (Motor B) (PM = %.1f^\\circ, GM = %.1f dB, \\omega_c = %.1f rad/s)', Pm_B, Gm_dB_B, Wcg_B);
title(plot_ax_B(1), title_str_B, 'FontSize', 40, 'FontWeight', 'bold');

%% 4. QUESTION 2(a): SIMULATIE OP BASIS VAN EXPERIMENTELE DATA
% -------------------------------------------------------------------------
data = readmatrix('data_2a.csv'); 

% Lees de data in
raw_time = data(:, 1);
ref_meas = data(:, 2);
speed_A  = data(:, 3);
speed_B  = data(:, 4);
voltage_A = data(:, 5);
voltage_B = data(:, 6);


% GEFIXTE TIJDVECTOR: Maak een perfect zuivere tijdvector aan 
% die exact even lang duurt als jullie experiment, met vaste stap Ts = 0.01s
N_samples = length(raw_time);
t_meas = (0:N_samples-1)' * Ts; 

% Simulatie van het gesloten-loop systeem (Motor A)
T_closed_A = feedback(Dz_A * Hz_A, 1);
T_control_A = feedback(Dz_A, Hz_A);

[y_sim_A, ~] = lsim(T_closed_A, ref_meas, t_meas);
[u_sim_A, ~] = lsim(T_control_A, ref_meas, t_meas);
u_sat_A = max(min(u_sim_A, 12), -12);

% Simulatie van het gesloten-loop systeem (Motor B)
T_closed_B = feedback(Dz_B * Hz_B, 1);
T_control_B = feedback(Dz_B, Hz_B);

[y_sim_B, ~] = lsim(T_closed_B, ref_meas, t_meas);
[u_sim_B, ~] = lsim(T_control_B, ref_meas, t_meas);
u_sat_B = max(min(u_sim_B, 12), -12);

%% 5. FIGUREN GENEREREN VOOR HET VERSLAG (Simulatie + Echte Data)

% --- Figuur 1: Stapresponsie (Simulatie vs Echte Meting) MOTOR A ---
figure('Units', 'centimeters', 'Position', [5 5 16 10]);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 2.5); hold on;
plot(t_meas, y_sim_A, 'k-', 'LineWidth', 3.0);
plot(t_meas, speed_A, 'k:', 'LineWidth', 1.0); % Echte meetdata Motor A
grid on;
xlabel('Time [s]', 'FontSize', 50);
ylabel('\omega_A [rad/s]', 'FontSize', 50);
legend('Reference', 'Simulated response', 'Measured response', 'Location', 'Northeast', 'FontSize', 40);
title('Closed-loop velocity step response (Motor A)', 'FontSize', 60);

% --- Figuur 2: Stapresponsie (Simulatie vs Echte Meting) MOTOR B ---
figure('Units', 'centimeters', 'Position', [5 5 16 10]);
plot(t_meas, ref_meas, 'k--', 'LineWidth', 2.5); hold on;
plot(t_meas, y_sim_B, 'k-', 'LineWidth', 3.0);
plot(t_meas, speed_B, 'k:', 'LineWidth', 1.0); % Echte meetdata Motor B
grid on;
xlabel('Time [s]', 'FontSize', 50);
ylabel('\omega_B [rad/s]', 'FontSize', 50);
legend('Reference', 'Simulated response', 'Measured response', 'Location', 'Southwest', 'FontSize', 40);
title('Closed-loop velocity step response (Motor B)', 'FontSize', 60);

% --- Figuur 3: Tracking Error MOTOR A ---
figure('Units', 'centimeters', 'Position', [5 5 16 8]);
e_meas_A = ref_meas - speed_A; % Experimentele tracking error
e_sim_A = ref_meas - y_sim_A;
plot(t_meas, e_meas_A, 'k--', 'LineWidth', 1.5);
hold on;
plot(t_meas, e_sim_A, 'k', 'LineWidth', 2);
grid on;
xlabel('Time [s]', 'FontSize', 50);
ylabel('e_A [rad/s]', 'FontSize', 50);
legend('Measured', 'Simulated', 'Location', 'Southwest', 'FontSize', 50);
title('Closed-loop tracking error (Motor A)', 'FontSize', 60);

% --- Figuur 4: Tracking Error MOTOR B ---
figure('Units', 'centimeters', 'Position', [5 5 16 8]);
e_meas_B = ref_meas - speed_B; % Experimentele tracking error
e_sim_B = ref_meas - y_sim_B;
plot(t_meas, e_meas_B, 'k--', 'LineWidth', 1.5);
hold on;
plot(t_meas, e_sim_B, 'k', 'LineWidth', 2);
grid on;
xlabel('Time [s]', 'FontSize', 50);
ylabel('e_B [rad/s]', 'FontSize', 50);
legend('Measured', 'Simulated', 'Location', 'Southwest', 'FontSize', 50);
title('Closed-loop tracking error (Motor B)', 'FontSize', 60);

% --- Figuur 5: Control Signal & Saturation MOTOR A ---
figure('Units', 'centimeters', 'Position', [5 5 16 9]);
plot(t_meas, u_sat_A, 'k-', 'LineWidth', 2.0); hold on; % De berekende stuurspanning (onder de limiet)
plot(t_meas, voltage_A, 'k:', 'LineWidth', 1.0); % De werkelijke gemeten spanning door de Arduino
yline(12, 'k-.', 'LineWidth', 1.5); % Bovengrens (+12V)
yline(-12, 'k-.', 'LineWidth', 1.5); % Ondergrens (-12V)
grid on;
xlabel('Time [s]', 'FontSize', 50);
ylabel('u_A [V]', 'FontSize', 50);
legend('Simulated control signal', 'Measured control signal', 'Saturation limits', 'Location', 'Southeast', 'FontSize', 40);
title('Motor input voltage (Motor A)', 'FontSize', 60);

% --- Figuur 6: Control Signal & Saturation MOTOR B ---
figure('Units', 'centimeters', 'Position', [5 5 16 9]);
plot(t_meas, u_sat_B, 'k-', 'LineWidth', 2.0); hold on; % De berekende stuurspanning (onder de limiet)
plot(t_meas, voltage_B, 'k:', 'LineWidth', 1.0); % De werkelijke gemeten spanning door de Arduino
yline(12, 'k-.', 'LineWidth', 1.5); % Bovengrens (+12V)
yline(-12, 'k-.', 'LineWidth', 1.5); % Ondergrens (-12V)
grid on;
xlabel('Time [s]', 'FontSize', 50);
ylabel('u_B [V]', 'FontSize', 50);
legend('Simulated control signal', 'Measured control signal', 'Saturation limits', 'Location', 'Southeast', 'FontSize', 40);
title('Motor input voltage (Motor B)', 'FontSize', 60);

%% 6. VOLLEDIGE PRESTATIE-INFO & PM-SWEEP (ASSIGNMENT 2)
bw_A = bandwidth(T_closed_A);
bw_B = bandwidth(T_closed_B);

info_sim_A = stepinfo(T_closed_A);
info_sim_B = stepinfo(T_closed_B);

% Zoek de eerste opgaande stap in ref_meas
idx_step_start = find(diff(ref_meas) > 0.5, 1, 'first') + 1;
idx_step_end   = find(diff(ref_meas(idx_step_start:end)) < -0.5, 1, 'first');
if isempty(idx_step_end)
    idx_step_end = length(ref_meas);
else
    idx_step_end = idx_step_start + idx_step_end - 1;
end

t_step = t_meas(idx_step_start:idx_step_end) - t_meas(idx_step_start);
y_ref_step = ref_meas(idx_step_end);

info_meas_A = stepinfo(speed_A(idx_step_start:idx_step_end), t_step, y_ref_step, ref_meas(idx_step_start-1));
info_meas_B = stepinfo(speed_B(idx_step_start:idx_step_end), t_step, y_ref_step, ref_meas(idx_step_start-1));

fprintf('\n=== GESLOTEN-LUS PRESTATIES (PM = %d deg, APL = %d deg) ===\n', PM, APL);
fprintf('Motor A (sim)  -> PM = %.2f deg | GM = %.2f dB | wc = %.2f rad/s | BW = %.2f rad/s (%.2f Hz) | OS = %.2f %% | Tr = %.4f s | Ts(2%%) = %.4f s\n', ...
    Pm_A, Gm_dB_A, Wcg_A, bw_A, bw_A/(2*pi), info_sim_A.Overshoot, info_sim_A.RiseTime, info_sim_A.SettlingTime);
fprintf('Motor B (sim)  -> PM = %.2f deg | GM = %.2f dB | wc = %.2f rad/s | BW = %.2f rad/s (%.2f Hz) | OS = %.2f %% | Tr = %.4f s | Ts(2%%) = %.4f s\n', ...
    Pm_B, Gm_dB_B, Wcg_B, bw_B, bw_B/(2*pi), info_sim_B.Overshoot, info_sim_B.RiseTime, info_sim_B.SettlingTime);
fprintf('Motor A (meas) -> OS = %.2f %% | Tr = %.4f s | Ts(2%%) = %.4f s\n', ...
    info_meas_A.Overshoot, info_meas_A.RiseTime, info_meas_A.SettlingTime);
fprintf('Motor B (meas) -> OS = %.2f %% | Tr = %.4f s | Ts(2%%) = %.4f s\n', ...
    info_meas_B.Overshoot, info_meas_B.RiseTime, info_meas_B.SettlingTime);

PM_list = [45, 50, 55, 60, 65];
motors_hz = {Hz_A, Hz_B};
motor_names = {'Motor A', 'Motor B'};

for m = 1:2
    fprintf('\n=== PM-SWEEP %s (APL = %d deg) ===\n', motor_names{m}, APL);
    for k = 1:length(PM_list)
        pm_des = PM_list(k);
        phi_tgt = -180 + pm_des + APL;

        wc_tmp = fzero(@(w) rad2deg(angle(freqresp(motors_hz{m}, w))) - phi_tgt, 50);
        Ti_tmp = tand(90 - APL) / wc_tmp;
        Dz0_tmp = c2d((Ti_tmp*s + 1)/(Ti_tmp*s), Ts, 'ZOH');
        Kp_tmp = 1 / abs(squeeze(freqresp(Dz0_tmp * motors_hz{m}, wc_tmp)));
        Lz_tmp = Kp_tmp * Dz0_tmp * motors_hz{m};
        Tc_tmp = feedback(Lz_tmp, 1);

        [gm_tmp, pm_real, ~, wc_real] = margin(Lz_tmp);
        bw_tmp = bandwidth(Tc_tmp);
        st_tmp = stepinfo(Tc_tmp);

        fprintf('PM_des = %2d deg -> wc = %5.2f rad/s | PM = %5.2f deg | GM = %4.2f dB | BW = %6.2f rad/s (%5.2f Hz) | OS = %5.2f %% | Tr = %.4f s | Ts(2%%) = %.4f s\n', ...
            pm_des, wc_real, pm_real, 20*log10(gm_tmp), bw_tmp, bw_tmp/(2*pi), st_tmp.Overshoot, st_tmp.RiseTime, st_tmp.SettlingTime);
    end
end

%% 


figure;
plot(t_step, speed_A(idx_step_start:idx_step_end), 'k-'); hold on;
plot(t_step, ref_meas(idx_step_start:idx_step_end), 'k--');
yline(y_ref_step * 1.02, 'k:');
yline(y_ref_step * 0.98, 'k:');
grid on;
xlabel('Time in step window [s]');
ylabel('\omega_A [rad/s]');
title('Check step window & 2% settling band');