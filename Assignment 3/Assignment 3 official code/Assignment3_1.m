%% Assignment 3 - Question 1: State Feedback & State Estimator Design
clear; clc; close all;

if ~exist('Images', 'dir'), mkdir('Images'); end

%% 1. System Definition (Question 1a & 1b)
Ts = 0.01;          % Sampling period [s]
A = 1;              % Discrete state matrix [-]
B = Ts;             % Discrete input matrix [s]
C = -1;             % Measurement matrix (sensor measures -x > 0) [-]
D = 0;              % Direct feedthrough matrix [s]

%% 2. Controller & Estimator Design via Pole Placement (Question 1c & 1d)
% Selected controller pole and gain K
p_c_design = 0.95;                      % Desired closed-loop controller pole [-]
K_design = place(A, B, p_c_design);     % K = (1 - p_c) / Ts = 5.0 [1/s]

% Selected estimator pole (6x faster in continuous time) and gain L
p_c_cont = log(p_c_design) / Ts;        % Equivalent continuous pole (~ -5.13) [1/s]
p_e_cont = 6 * p_c_cont;                % 6x faster estimator pole (~ -30.78) [1/s]
p_e_design = exp(p_e_cont * Ts);        % Discrete estimator pole (~ 0.74) [-]
L_design = place(A', C', p_e_design)';  % Prediction estimator gain L = p_e - 1 (~ -0.26) [-]

fprintf('=== ASSIGNMENT 3 - QUESTION 1 DESIGN RESULTS ===\n');
fprintf('Controller pole p_c : %.4f [-]  --> Gain K = %.4f [1/s]\n', p_c_design, K_design);
fprintf('Estimator pole p_e  : %.4f [-]  --> Gain L = %.4f [-]\n\n', p_e_design, L_design);

%% 3. Pole-Zero Map & Step Response for Varying K (Question 1c)
K_vals = [2, 5, 10, 20, 100, 150];
markers = {'o', 'p', 's', '^', 'd', 'x'};

% --- Figure 1: Pole-Zero Map in z-plane (exact op schaal voor 0.42\textwidth = ~7.5 cm) ---
fig1 = figure('Units', 'centimeters', 'Position', [5 5 7.5 7.5]);
hold on; grid on; box on;

theta = linspace(0, 2*pi, 300);
plot(cos(theta), sin(theta), 'k:', 'LineWidth', 1.2, 'DisplayName', 'Unit circle');
xline(0, 'k-', 'LineWidth', 0.5, 'HandleVisibility', 'off');
yline(0, 'k-', 'LineWidth', 0.5, 'HandleVisibility', 'off');

for i = 1:length(K_vals)
    Ki = K_vals(i);
    pi_val = 1 - Ts * Ki;
    lbl = sprintf('K=%g (p_c=%.2f)', Ki, pi_val);
    ms = 7; lw = 1.3;
    if Ki == 5, ms = 9; lw = 1.8; end
    plot(pi_val, 0, 'Color', 'k', 'LineStyle', 'none', 'Marker', markers{i}, ...
         'MarkerSize', ms, 'LineWidth', lw, 'DisplayName', lbl);
end

% Pijl netjes binnen de eenheidscirkel
quiver(0.85, 0.25, -1.4, 0, 0, 'k', 'LineWidth', 1.1, 'MaxHeadSize', 0.15, 'HandleVisibility', 'off');
text(0.15, 0.36, 'Increasing K', 'FontSize', 10, 'HorizontalAlignment', 'center');

axis equal; xlim([-1.15 1.15]); ylim([-1.15 1.15]);
set(gca, 'FontSize', 10);
xlabel('Real axis (Re)', 'FontSize', 15);
ylabel('Imaginary axis (Im)', 'FontSize', 15);
title('Closed-loop pole migration', 'FontSize', 20, 'FontWeight', 'bold');
legend('Location', 'Southwest', 'FontSize', 10);

exportgraphics(fig1, 'Images/pzmap_K.png', 'Resolution', 600);

% --- Figure 2: Closed-Loop Step Responses (exact op schaal voor 0.56\textwidth = ~10.0 cm) ---
t = 0:Ts:2.5;
x0 = -0.25;
y_ref = 0.15 * ones(size(t));
x_ref = -y_ref;

line_styles = {'-', '--', ':', '-.', '-', '-'};
line_widths = [1.1, 1.9, 1.3, 1.3, 1.0, 1.0];
markers_s   = {'none', 'none', 'none', 'none', 'o', 'x'};
marker_step = [1, 1, 1, 1, 15, 12];

fig2 = figure('Units', 'centimeters', 'Position', [5 5 10.0 7.5]);
ax_main = axes;
hold(ax_main, 'on'); grid(ax_main, 'on'); box(ax_main, 'on');

plot(ax_main, t, y_ref, 'k:', 'LineWidth', 1.4, 'DisplayName', 'Ref y_{ref} [m]');

for i = 1:length(K_vals)
    Ki = K_vals(i);
    pi_val = 1 - Ts * Ki;
    sys_cl = ss(A - B*Ki, B*Ki, C, D, Ts);
    [y_sim, ~] = lsim(sys_cl, x_ref, t, x0);
    lbl = sprintf('K=%g s^{-1} (p_c=%.2f)', Ki, pi_val);

    if strcmp(markers_s{i}, 'none')
        plot(ax_main, t, y_sim, 'Color', 'k', 'LineStyle', line_styles{i}, ...
             'LineWidth', line_widths(i), 'DisplayName', lbl);
    else
        plot(ax_main, t, y_sim, 'Color', 'k', 'LineStyle', line_styles{i}, ...
             'LineWidth', line_widths(i), 'Marker', markers_s{i}, ...
             'MarkerSize', 5, 'MarkerIndices', 1:marker_step(i):length(t), ...
             'DisplayName', lbl);
    end
end

xlim(ax_main, [0 2.5]); ylim(ax_main, [0.08 0.27]);
set(ax_main, 'FontSize', 10);
xlabel(ax_main, 'Time [s]', 'FontSize', 15);
ylabel(ax_main, 'Simulated distance y[k] [m]', 'FontSize', 15);
title(ax_main, 'Closed-loop step response for varying K', 'FontSize', 20, 'FontWeight', 'bold');
legend(ax_main, 'Location', 'Southeast', 'FontSize', 10);

% Zoomed inset
ax_inset = axes('Position', [0.53 0.61 0.34 0.26]);
hold(ax_inset, 'on'); grid(ax_inset, 'on'); box(ax_inset, 'on');
plot(ax_inset, t, y_ref, 'k:', 'LineWidth', 1.1);

inset_idx = [2, 3, 4, 5, 6];
for idx_pos = 1:length(inset_idx)
    i = inset_idx(idx_pos);
    Ki = K_vals(i);
    sys_cl = ss(A - B*Ki, B*Ki, C, D, Ts);
    [y_sim, ~] = lsim(sys_cl, x_ref, t, x0);
    if strcmp(markers_s{i}, 'none')
        plot(ax_inset, t, y_sim, 'Color', 'k', 'LineStyle', line_styles{i}, 'LineWidth', line_widths(i));
    else
        plot(ax_inset, t, y_sim, 'Color', 'k', 'LineStyle', line_styles{i}, ...
             'LineWidth', line_widths(i), 'Marker', markers_s{i}, 'MarkerSize', 4);
    end
end
xlim(ax_inset, [0 0.15]); ylim(ax_inset, [0.09 0.26]);
set(ax_inset, 'FontSize', 10);
title(ax_inset, 'Zoom: t \in [0, 0.15] s', 'FontSize', 15);

exportgraphics(fig2, 'Images/step_K.png', 'Resolution', 600);