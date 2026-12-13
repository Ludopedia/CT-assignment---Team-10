clear; close all; clc;

set(0, 'DefaultFigureVisible', 'off');

Ts = 0.01;          % Sample time [s] (10 ms = 100 Hz)
PM = 80;            % Target phase margin [deg]
APL = 15;           % Additional phase lag [deg]
phi_target = -180 + PM + APL; % -85 deg

% Motor A & B discrete plant models
Hz_A = tf(0.6424, [1 -0.6734 0], Ts);
Hz_B = tf(0.5828, [1 -0.7034 0], Ts);

s = tf('s');

% --- Motor A ---
phase_eq_A = @(w) rad2deg(angle(freqresp(Hz_A, w)));
w_c_A = fzero(@(w) phase_eq_A(w) - phi_target, 50);

Ti_A = tand(90 - APL) / w_c_A;
Ds_cont_A = (Ti_A * s + 1) / (Ti_A * s);
Dz_unscaled_A = c2d(Ds_cont_A, Ts, 'ZOH');
K_A_gain = 1 / abs(squeeze(freqresp(Dz_unscaled_A * Hz_A, w_c_A)));
Dz_A = K_A_gain * Dz_unscaled_A;
L_z_A = Dz_A * Hz_A;
w_BW_A = bandwidth(feedback(L_z_A, 1));

% --- Motor B ---
phase_eq_B = @(w) rad2deg(angle(freqresp(Hz_B, w)));
w_c_B = fzero(@(w) phase_eq_B(w) - phi_target, 50);

Ti_B = tand(90 - APL) / w_c_B;
Ds_cont_B = (Ti_B * s + 1) / (Ti_B * s);
Dz_unscaled_B = c2d(Ds_cont_B, Ts, 'ZOH');
K_B_gain = 1 / abs(squeeze(freqresp(Dz_unscaled_B * Hz_B, w_c_B)));
Dz_B = K_B_gain * Dz_unscaled_B;
L_z_B = Dz_B * Hz_B;
w_BW_B = bandwidth(feedback(L_z_B, 1));

[Gm_A, Pm_A, ~, Wcg_A] = margin(L_z_A);
[Gm_B, Pm_B, ~, Wcg_B] = margin(L_z_B);
Gm_dB_A = 20*log10(Gm_A);
Gm_dB_B = 20*log10(Gm_B);

fprintf('=== DISCRETE CONTROLLER DESIGN (PM = %d deg, Ts = %.2f s) ===\n', PM, Ts);
fprintf('Motor A -> w_c = %.4f rad/s, Ti = %.4f s, Kp = %.4f, PM = %.2f deg, GM = %.2f dB, w_BW = %.2f\n', ...
    w_c_A, Ti_A, K_A_gain, Pm_A, Gm_dB_A, w_BW_A);
fprintf('Motor B -> w_c = %.4f rad/s, Ti = %.4f s, Kp = %.4f, PM = %.2f deg, GM = %.2f dB, w_BW = %.2f\n',...
    w_c_B, Ti_B, K_B_gain, Pm_B, Gm_dB_B, w_BW_B);

% --- Bode plot Motor A ---
fig = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
margin(L_z_A); 
set(findall(fig, 'Type', 'line'), 'Color', 'k', 'LineWidth', 1.5);
raw_ax = findall(gcf, 'Type', 'axes');
plot_ax_A = raw_ax(arrayfun(@(h) numel(get(h, 'Position')) == 4, raw_ax));
[~, idx] = sort(arrayfun(@(h) get(h, 'Position')*[0;1;0;0], plot_ax_A), 'descend');
plot_ax_A = plot_ax_A(idx);
for i = 1:numel(plot_ax_A)
    axes(plot_ax_A(i)); hold on;
    xlim([1 pi/Ts]);
    xline(Wcg_A, 'k--', 'LineWidth', 1.5);
    hold off; grid on; set(plot_ax_A(i), 'FontSize', 30);
end
title(plot_ax_A(1), sprintf('Bode diagram (Motor A) (PM = %.1f^\\circ, GM = %.1f dB, \\omega_c = %.1f rad/s)', ...
    Pm_A, Gm_dB_A, Wcg_A), 'FontSize', 40, 'FontWeight', 'bold');

ylabel(plot_ax_A(1), 'Magnitude', 'FontSize', 40, 'Color', 'k');
ylabel(plot_ax_A(2), 'Phase [^\circ]', 'FontSize', 40, 'Color', 'k');
xlabel(plot_ax_A(1), 'Frequency', 'FontSize', 40, 'Color', 'k');

% --- Bode plot Motor B ---
figure('Units', 'centimeters', 'Position', [5 5 8 6]);
margin(L_z_B);
set(findall(gcf, 'Type', 'line'), 'Color', 'k', 'LineWidth', 1.5);
raw_ax = findall(gcf, 'Type', 'axes');
plot_ax_B = raw_ax(arrayfun(@(h) numel(get(h, 'Position')) == 4, raw_ax));
[~, idx] = sort(arrayfun(@(h) get(h, 'Position')*[0;1;0;0], plot_ax_B), 'descend');
plot_ax_B = plot_ax_B(idx);
for i = 1:numel(plot_ax_B)
    axes(plot_ax_B(i)); hold on;
    xlim([1 pi/Ts]);
    xline(Wcg_B, 'k--', 'LineWidth', 1.5);
    hold off; grid on; set(plot_ax_B(i), 'FontSize', 30);
end
title(plot_ax_B(1), sprintf('Bode diagram (Motor B) (PM = %.1f^\\circ, GM = %.1f dB, \\omega_c = %.1f rad/s)', ...
    Pm_B, Gm_dB_B, Wcg_B), 'FontSize', 40, 'FontWeight', 'bold');


ylabel(plot_ax_B(1), 'Magnitude', 'FontSize', 40, 'Color', 'k');
ylabel(plot_ax_B(2), 'Phase [^\circ]', 'FontSize', 40, 'Color', 'k');
xlabel(plot_ax_B(1), 'Frequency', 'FontSize', 40, 'Color', 'k');



