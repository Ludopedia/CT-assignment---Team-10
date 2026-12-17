%% QUESTION 4(b) - Stap 1: Bereken LQR gains voor robot.cpp (gecorrigeerd volgens les C10)
clear; clc; close all;

Ts = 0.01; l = 0.135; g = 9.81;
Ac = [0 0 0; 0 0 1/l; 0 -g 0];
Bc = [1; -1/l; 0];
sys_d = c2d(ss(Ac, Bc, eye(3), zeros(3,1)), Ts, 'zoh');
Ad = sys_d.A; Bd = sys_d.B;

% Geregelde uitgang z_k = a_k = x_k + l*theta_k (toestanden [x; theta; theta_dot])
Cz = [1, l, 0];

% Varieer rho met vaste R = 1 (zoals in les C10, slide 7)
rho_list = [1, 10, 50, 100];
R_lqr = 1;

K_all = zeros(length(rho_list), 3);
labels = cell(1, length(rho_list));

fprintf('=== Vul deze waarden live in QRoboticsCenter (kanalen 1, 2, 3) ===\n');
for i = 1:length(rho_list)
    Q_lqr = rho_list(i) * (Cz.' * Cz);
    [K, ~, ~] = dlqr(Ad, Bd, Q_lqr, R_lqr);
    K_all(i, :) = K;
    
    fprintf('Design %d (rho = %3g) -> K1 = %.4f | K2 = %.4f | K3 = %.4f | Kff = %.4f\n', ...
            i, rho_list(i), K(1), K(2), K(3), K(1));
            
    % Automatisch labels opbouwen voor Stap 2 (geen manueel overtypen nodig!)
    labels{i} = sprintf('Design %d (\\rho=%g, K_{fb}=[%.4f, %.4f, %.4f])', ...
                        i, rho_list(i), K(1), K(2), K(3));
end
fprintf('===================================================================\n\n');


%% QUESTION 4(b) - Stap 2: Plot gemeten stapresponsies en stuursignaal uit CSV
files = { ...
    'q4b - rho1.csv',   ...
    'q4b - rho10.csv',  ...
    'q4b - rho50.csv',  ...
    'q4b - rho100.csv'  ...
};

rho_list  = [1, 10, 50, 100];
lijnstijl = {'-', '--', ':', '-.'};

% Vaste, niet-botsende labelposities in fig_v: [x_text, y_text]
label_offsets = [ ...
    1.25, 0.035; ... % rho = 1
    0.35, 0.115; ... % rho = 10
    0.35, 0.205; ... % rho = 50
    0.35, 0.285  ... % rho = 100
];

fig_z = figure('Color', 'w'); hold on; grid on; box on;
fig_v = figure('Color', 'w'); hold on; grid on; box on;

h_z = gobjects(1, numel(files));
h_v = gobjects(1, numel(files));

for i = 1:numel(files)
    if ~isfile(files{i})
        warning('Bestand %s niet gevonden — wordt overgeslagen.', files{i});
        continue;
    end

    % Lees de CSV met regel 2 als variabele-namen en sla regel 1 (QGPIORecord) over
    opts = detectImportOptions(files{i}, 'FileType', 'text', 'NumHeaderLines', 1);
    opts.VariableNamesLine = 2;
    opts.DataLines = [3, Inf];
    tbl = readtable(files{i}, opts);

    t_abs = (tbl.Time - tbl.Time(1)) / 1000; % Tijd vanaf begin opname [s]

    x_meas     = tbl.y1;
    theta_meas = tbl.y2;
    v_cmd      = tbl.v;
    z_meas     = x_meas + l * theta_meas;

    % Lijn uit op het eerste moment dat v_cmd duidelijk van 0 afwijkt (stapmoment = 0 s)
    idx_step = find(abs(v_cmd - v_cmd(1)) > 0.01, 1, 'first');
    if isempty(idx_step)
        t_plot = t_abs;
    else
        t_plot = t_abs - t_abs(idx_step);
    end
    
    % Verwijder kleine start-offset (gemiddelde waarde vóór t = 0)
    pre_step = t_plot < 0;
    if any(pre_step)
        z_meas = z_meas - mean(z_meas(pre_step));
    end

    % --- Figuur 1: Staprespons z(t) ---
    figure(fig_z);
    h_z(i) = plot(t_plot, z_meas, 'k', 'LineStyle', lijnstijl{i}, 'LineWidth', 2.5, ...
                  'DisplayName', labels{i});

    % --- Figuur 2: Stuursignaal v(t) ---
    figure(fig_v);
    h_v(i) = plot(t_plot, v_cmd, 'k', 'LineStyle', lijnstijl{i}, 'LineWidth', 2.5, ...
                  'DisplayName', labels{i});

    % Zoek max v en zet er een zwart bolletje + korte wijzerlijn + label bij
    [v_max, idx_max] = max(v_cmd);
    t_max = t_plot(idx_max);
    plot(t_max, v_max, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 8, ...
         'HandleVisibility', 'off');

    xt = label_offsets(i, 1);
    yt = label_offsets(i, 2);
    if i == 1
        plot([t_max, xt - 0.05], [v_max, yt], '-', 'Color', [0.4 0.4 0.4], ...
             'LineWidth', 1.0, 'HandleVisibility', 'off');
    else
        plot([t_max, xt - 0.03], [v_max, v_max], '-', 'Color', [0.4 0.4 0.4], ...
             'LineWidth', 1.0, 'HandleVisibility', 'off');
        yt = v_max;
    end
    text(xt, yt, sprintf('%.3f m/s (\\rho=%d)', v_max, rho_list(i)), ...
         'FontSize', 20, 'Color', 'k', 'VerticalAlignment', 'middle', ...
         'BackgroundColor', 'w', 'EdgeColor', 'none', 'Margin', 1);
end

% --- Opmaak Figuur 1: z(t) ---
figure(fig_z);
t_ref = linspace(-1, 8, 100);
h_ref = plot(t_ref, 0.03 * ones(size(t_ref)), '--', 'Color', [0.45 0.45 0.45], ...
             'LineWidth', 2, 'DisplayName', 'Reference (0.03 m)');

xlabel('Time t [s]', 'FontSize', 30);
ylabel('Pendulum mass position z [m]', 'FontSize', 30);
title('Measured step response for LQR Q = \rho C_z^T C_z, R = 1', 'FontSize', 30);
legend([h_z, h_ref], [labels, {'Reference (0.03 m)'}], 'Location', 'best', 'FontSize', 30);
xlim([-1 5]);
set(gca, 'FontSize', 30);

% --- Opmaak Figuur 2: v(t) ---
figure(fig_v);
xlabel('Time t [s]', 'FontSize', 30);
ylabel('Requested velocity v [m/s]', 'FontSize', 30);
title('Requested actuator velocity command', 'FontSize', 30);
legend(h_v, labels, 'Location', 'northeast');
xlim([-1 3.5]);
ylim([-0.05 0.32]);
set(gca, 'FontSize', 30);