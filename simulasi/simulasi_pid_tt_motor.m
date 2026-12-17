%% Simulasi Kendali Kecepatan Motor DC TT (4WD Mobile Robot) - PID Diskrit
% Tugas Besar Sistem Kendali dan Mekanika (ACK3AAB3) - Tahap 1
% Catatan: Skrip ini tidak memerlukan Control System Toolbox (pure MATLAB/Octave).

clear; clc; close all;

%% 1. Parameter Plant & Simulasi
K_plant   = 33.3333;   % Gain statis plant [RPM/V] (~200 RPM @ 6.0 V)
tau_plant = 0.15;      % Konstanta waktu pendekatan [s]
V_min     = 0.0;       % Batas bawah tegangan [V]
V_max     = 6.0;       % Batas atas efektif (2S 18650 7.4V - drop L293D ~1.4V) [V]

R_sp      = 120.0;     % Setpoint kecepatan [RPM]
Ta        = 0.02;      % Periode sampling PID diskrit [s] (50 Hz)
T_end     = 2.5;       % Durasi simulasi [s]
substeps  = 40;        % Sub-langkah kontinu per Ta

%% 2. Skenario Pengujian (Nama, Kp, Ki, Kd, Mode)
scenarios = {
    'Open-Loop (Tanpa PID)',     0.00, 0.00, 0.000, 'open';
    'Variasi 1 (P Rendah)',      0.04, 0.00, 0.000, 'pid';
    'Variasi 2 (P Tinggi)',      0.20, 0.00, 0.000, 'pid';
    'Variasi 3 (PI Osilasi)',    0.01, 1.50, 0.000, 'pid';
    'Variasi 4 (PID Kd Berlebih)',0.01, 1.50, 0.003, 'pid';
    'Variasi 5 (PID Optimal)',   0.08, 0.65, 0.001, 'pid';
};

dt       = Ta / substeps;
n_steps  = round(T_end / Ta);
decay    = exp(-dt / tau_plant);
gain_st  = K_plant * (1.0 - decay);

n_scen = size(scenarios, 1);
t_all  = cell(n_scen, 1);
y_all  = cell(n_scen, 1);
u_all  = cell(n_scen, 1);

fprintf('\n=== HASIL SIMULASI RESPONS TRANSIEN (Setpoint = %.0f RPM, Pita +-2%%) ===\n', R_sp);
fprintf('%-24s | %5s | %5s | %6s | %7s | %6s | %6s | %6s | %7s | %6s | %6s\n', ...
    'Variasi', 'Kp', 'Ki', 'Kd', 'y_ss', 'Td(s)', 'Tr(s)', 'Tp(s)', 'Ts(s)', 'Mp(%)', 'ess(%)');
fprintf('%s\n', repmat('-', 1, 108));

for idx = 1:n_scen
    sname = scenarios{idx, 1};
    kp    = scenarios{idx, 2};
    ki    = scenarios{idx, 3};
    kd    = scenarios{idx, 4};
    mode  = scenarios{idx, 5};

    t_vec = zeros(1, n_steps * substeps + 1);
    y_vec = zeros(1, n_steps * substeps + 1);
    u_vec = zeros(1, n_steps * substeps + 1);

    y = 0.0;
    y_prev = 0.0;
    integral_sum = 0.0;
    ptr = 1;

    for k = 0:(n_steps - 1)
        if strcmp(mode, 'open')
            u_k = min(max(R_sp / K_plant, V_min), V_max);
        else
            e_k    = R_sp - y;
            p_term = kp * e_k;
            i_cand = integral_sum + ki * Ta * e_k;
            d_term = -kd * (y - y_prev) / Ta;
            u_unsat = p_term + i_cand + d_term;

            if (u_unsat > V_max && e_k > 0)
                integral_sum = min(i_cand, max(integral_sum, V_max - p_term - d_term));
            elseif (u_unsat < V_min && e_k < 0)
                integral_sum = max(i_cand, min(integral_sum, V_min - p_term - d_term));
            else
                integral_sum = i_cand;
            end
            u_k = min(max(u_unsat, V_min), V_max);
        end

        if k == 0
            u_vec(1) = u_k;
        end
        y_prev = y;

        for s = 1:substeps
            y = y * decay + u_k * gain_st;
            ptr = ptr + 1;
            t_vec(ptr) = (k * substeps + s) * dt;
            y_vec(ptr) = y;
            u_vec(ptr) = u_k;
        end
    end

    t_all{idx} = t_vec;
    y_all{idx} = y_vec;
    u_all{idx} = u_vec;

    % Hitung metrik transien
    tail_idx = round(0.9 * length(y_vec)):length(y_vec);
    y_ss  = mean(y_vec(tail_idx));
    [y_max, imax] = max(y_vec);

    i50 = find(y_vec >= 0.50 * y_ss, 1, 'first');
    i10 = find(y_vec >= 0.10 * y_ss, 1, 'first');
    i90 = find(y_vec >= 0.90 * y_ss, 1, 'first');
    td  = t_vec(i50);
    tr  = t_vec(i90) - t_vec(i10);

    mp  = max(0.0, (y_max - y_ss) / y_ss * 100.0);
    if mp >= 0.1
        tp_str = sprintf('%.3f', t_vec(imax));
    else
        tp_str = '  -  ';
    end

    out_band = find(y_vec < 0.98 * y_ss | y_vec > 1.02 * y_ss);
    if isempty(out_band)
        ts = 0.0;
    elseif out_band(end) + 1 <= length(t_vec)
        ts = t_vec(out_band(end) + 1);
    else
        ts = t_vec(end);
    end

    ess = abs(R_sp - y_ss) / R_sp * 100.0;

    fprintf('%-24s | %5.2f | %5.2f | %6.3f | %7.2f | %6.3f | %6.3f | %6s | %7.3f | %6.2f | %6.2f\n', ...
        sname, kp, ki, kd, y_ss, td, tr, tp_str, ts, mp, ess);
end

%% 3. Plot Grafik Step Response & Sinyal Kendali
script_dir = fileparts(mfilename('fullpath'));
out_dir    = fullfile(script_dir, 'output');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

cols = {[0.39 0.45 0.55], [0.96 0.62 0.04], [0.92 0.35 0.05], ...
        [0.86 0.15 0.15], [0.49 0.23 0.93], [0.02 0.59 0.41]};
lstyles = {':', '--', '-.', '-', '-', '-'};
lwidths = [1.8, 1.9, 1.9, 2.0, 2.1, 2.5];

% --- Grafik 1: Step Response Seluruh Variasi + Sinyal Kendali ---
fig1 = figure('Color', 'w', 'Position', [100 100 1100 780], 'Visible', 'off');
try, fig1.Theme = 'light'; catch, end

ax1 = subplot(2, 1, 1); hold on; grid on;
set(ax1, 'Color', 'w', 'XColor', [0.1 0.1 0.1], 'YColor', [0.1 0.1 0.1]);
fill([0 T_end T_end 0], [0.98*R_sp 0.98*R_sp 1.02*R_sp 1.02*R_sp], ...
    [0.85 0.97 0.90], 'EdgeColor', 'none', 'DisplayName', 'Pita Kestabilan \pm2% (117.6-122.4 RPM)');
yline(R_sp, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Setpoint (120 RPM)');

for idx = 1:n_scen
    if strcmp(scenarios{idx, 5}, 'open')
        lbl = sprintf('%s (Va = 3.60 V)', scenarios{idx, 1});
    else
        lbl = sprintf('%s (Kp=%.2f, Ki=%.2f, Kd=%.3f)', ...
            scenarios{idx, 1}, scenarios{idx, 2}, scenarios{idx, 3}, scenarios{idx, 4});
    end
    plot(t_all{idx}, y_all{idx}, 'Color', cols{idx}, 'LineStyle', lstyles{idx}, ...
        'LineWidth', lwidths(idx), 'DisplayName', lbl);
end
title('Simulasi Step Response Kendali Kecepatan Motor DC TT (MATLAB, Setpoint = 120 RPM)', ...
    'FontSize', 12, 'FontWeight', 'bold', 'Color', 'k');
ylabel('Kecepatan Putar N(t) [RPM]', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
ylim([-5 165]); xlim([0 T_end]);
legend('Location', 'southeast', 'FontSize', 8, 'Color', 'w', 'TextColor', 'k');

ax2 = subplot(2, 1, 2); hold on; grid on;
set(ax2, 'Color', 'w', 'XColor', [0.1 0.1 0.1], 'YColor', [0.1 0.1 0.1]);
yline(V_max, 'r--', 'LineWidth', 1.2, 'DisplayName', 'Batas Saturasi L293D (6.0 V)');
for idx = 1:n_scen
    stairs(t_all{idx}, u_all{idx}, 'Color', cols{idx}, 'LineStyle', lstyles{idx}, ...
        'LineWidth', lwidths(idx) - 0.2, 'DisplayName', scenarios{idx, 1});
end
ylabel('Tegangan Aktuator V_a(t) [V]', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
xlabel('Waktu t [detik]', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
ylim([-0.3 6.7]); xlim([0 T_end]);
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8, 'Color', 'w', 'TextColor', 'k');

exportgraphics(fig1, fullfile(out_dir, 'matlab_step_response_pid.png'), 'Resolution', 300, 'BackgroundColor', 'white');
close(fig1);

% --- Grafik 2: Detail Perbandingan Transien (Efek P, I, D) ---
fig2 = figure('Color', 'w', 'Position', [100 100 1050 540], 'Visible', 'off');
try, fig2.Theme = 'light'; catch, end
hold on; grid on;
set(gca, 'Color', 'w', 'XColor', [0.1 0.1 0.1], 'YColor', [0.1 0.1 0.1]);
fill([0 2.0 2.0 0], [0.98*R_sp 0.98*R_sp 1.02*R_sp 1.02*R_sp], ...
    [0.85 0.97 0.90], 'EdgeColor', 'none', 'DisplayName', 'Pita Kestabilan \pm2% (117.6-122.4 RPM)');
yline(R_sp, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Setpoint (120 RPM)');

focus_idx = [3, 4, 5, 6];
for idx = focus_idx
    lbl = sprintf('%s (Kp=%.2f, Ki=%.2f, Kd=%.3f)', ...
        scenarios{idx, 1}, scenarios{idx, 2}, scenarios{idx, 3}, scenarios{idx, 4});
    plot(t_all{idx}, y_all{idx}, 'Color', cols{idx}, 'LineStyle', lstyles{idx}, ...
        'LineWidth', lwidths(idx), 'DisplayName', lbl);
end
title('Perbandingan Detail Respons Transien (MATLAB): Efek P, I, dan D pada Plant Orde-1', ...
    'FontSize', 11.5, 'FontWeight', 'bold', 'Color', 'k');
xlabel('Waktu t [detik]', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
ylabel('Kecepatan Putar N(t) [RPM]', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
xlim([0 2.0]); ylim([0 170]);
legend('Location', 'southeast', 'FontSize', 8.5, 'Color', 'w', 'TextColor', 'k');

exportgraphics(fig2, fullfile(out_dir, 'matlab_detail_pid_optimal.png'), 'Resolution', 300, 'BackgroundColor', 'white');
close(fig2);

fprintf('\nGrafik MATLAB berhasil disimpan ke: %s\n', out_dir);
