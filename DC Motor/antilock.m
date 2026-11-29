%% ========================================================================
%  LAB 2.1 DC MOTOR: RESUME LOCKED ANTI-PHASE & MERGE ALL 18 RUNS
%  (รันต่อเฉพาะโหมด Locked Anti-Phase 9 รอบ + รวมกับข้อมูล Sign-Magnitude เดิมอัตโนมัติ)
%  ========================================================================
clear; clc; close all;

%% 1. ค้นหาโฟลเดอร์การทดลองล่าสุดที่มีข้อมูล Sign-Magnitude อยู่แล้ว
d_list = dir(fullfile(pwd, 'Lab2_1_NoLoad_*'));
d_list = d_list([d_list.isdir]);
if isempty(d_list)
    error('ไม่พบโฟลเดอร์ Lab2_1_NoLoad_* ใน Current Folder กรุณาเช็ก Path ด้านซ้ายของ MATLAB');
end
[~, newest_idx] = max([d_list.datenum]);
base_dir     = fullfile(pwd, d_list(newest_idx).name);
raw_runs_dir = fullfile(base_dir, '01_Individual_Runs');
final_dir    = fullfile(base_dir, '02_FINAL_REPORT_RESULTS');

fprintf('พบโฟลเดอร์เดิม: %s\n', base_dir);

%% 2. ตั้งค่าพารามิเตอร์สำหรับรันโหมด Locked Anti-Phase
exp_tag         = 'NoLoad';
drive_mode      = 'Locked-Anti-Phase';
mode_short      = 'LockedAntiPhase';
pwm_rest        = 32768;                % 50% Duty Cycle คือจุดหยุดนิ่งของ Locked Anti-Phase
freq_list       = [500, 2000, 10000];
num_repeats     = 3;
duty_list       = 0:10:100;
V_supply        = 12.0;

t_run           = 15;
t_stop          = 5;
settle          = 5;
fft_duty_target = 70;
fc_cutoff       = 5.0;

mdl       = 'MotorXploer';
duty_blk  = 'MotorXploer/PWM Range';
freq_blk  = 'MotorXploer/Motor Frequency';
sig_names = {'ang_vel', 'curr_raw', 'curr_scaled'};
out_vars  = {'simout2', 'raw_data', 'simout'};

load_system(mdl);
set_param(mdl, 'StopTime', 'inf');
cleanupObj = onCleanup(@() safe_stop_motor(mdl, duty_blk, pwm_rest));

%% 3. เริ่มรันเก็บข้อมูล Locked Anti-Phase (9 รอบ)
runs_per_mode = numel(freq_list) * num_repeats;
n_steps       = numel(duty_list);
est_run_sec   = n_steps * (t_run + t_stop) + 3;
mode_run_idx  = 0;

fprintf('=========================================================================\n');
fprintf(' เริ่มรันต่อโหมด Locked Anti-Phase (9 รอบ) | ใช้เวลาประมาณ %.1f นาที\n', (runs_per_mode * est_run_sec)/60);
fprintf('=========================================================================\n');

for f_idx = 1:numel(freq_list)
    pwm_freq = freq_list(f_idx);

    for rep = 1:num_repeats
        mode_run_idx = mode_run_idx + 1;
        run_name     = sprintf('%s_%s_F%dHz_Rep%d', exp_tag, mode_short, pwm_freq, rep);
        run_dir      = fullfile(raw_runs_dir, run_name);
        if ~exist(run_dir, 'dir'), mkdir(run_dir); end

        fprintf('\n--- [Locked Anti-Phase %d/%d] %s ---\n', mode_run_idx, runs_per_mode, run_name);

        evalin('base', 'clear out');
        set_param(freq_blk, 'Value', num2str(pwm_freq));
        set_param(duty_blk, 'Value', num2str(pwm_rest));
        set_param(mdl, 'SimulationCommand', 'start');

        t_init_wait = tic;
        while ~strcmp(get_param(mdl, 'SimulationStatus'), 'running') || double(get_param(mdl, 'SimulationTime')) <= 0
            pause(0.1);
            if toc(t_init_wait) > 30
                error('Simulink ไม่สามารถเริ่มทำงานได้ กรุณาเช็กการเชื่อมต่อ COM Port');
            end
        end

        t_on     = zeros(n_steps, 1);
        t_off    = zeros(n_steps, 1);
        pwm_sent = zeros(n_steps, 1);
        run_tic  = tic;

        for i = 1:n_steps
            d = duty_list(i);
            pwm_val = round((d / 100) * 65535);
            pwm_sent(i) = pwm_val;

            rem_steps_cur = (n_steps - i + 1) * (t_run + t_stop) + 3;
            rem_runs_sec  = (runs_per_mode - mode_run_idx) * est_run_sec;
            rem_total_sec = rem_steps_cur + rem_runs_sec;
            pct_mode      = (((mode_run_idx - 1) * n_steps + (i - 1)) / (runs_per_mode * n_steps)) * 100;
            eta_str       = char(datetime('now') + seconds(rem_total_sec), 'HH:mm');

            el_run = toc(run_tic);
            fprintf('  [%2d/%2d] Duty %3d%% | รอบนี้ %02d:%02d/%02d:%02d | ความคืบหน้า %4.1f%% (เหลือ ~%.1f นาที, เสร็จ %s น.)\n', ...
                i, n_steps, d, floor(el_run/60), round(mod(el_run,60)), ...
                floor(est_run_sec/60), round(mod(est_run_sec,60)), ...
                pct_mode, rem_total_sec/60, eta_str);

            set_param(duty_blk, 'Value', num2str(pwm_val));
            t_on(i) = double(get_param(mdl, 'SimulationTime'));
            pause(t_run);

            set_param(duty_blk, 'Value', num2str(pwm_rest));
            t_off(i) = double(get_param(mdl, 'SimulationTime'));
            pause(t_stop);
        end

        set_param(mdl, 'SimulationCommand', 'stop');
        fprintf('  กำลังบันทึกข้อมูลรอบที่ %d/%d ...', mode_run_idx, runs_per_mode);
        t_stop_wait = tic;
        while ~evalin('base', 'exist(''out'', ''var'')') || ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
            pause(0.2);
            if toc(t_stop_wait) > 60
                error('หมดเวลารออัปโหลดข้อมูลจาก Simulink');
            end
        end
        fprintf(' สำเร็จ! (ใช้เวลา %.1f s)\n', toc(run_tic));

        out_obj = evalin('base', 'out');
        ts_list = cell(1, numel(sig_names));
        lens    = zeros(1, numel(sig_names));
        for k = 1:numel(sig_names)
            ts_list{k} = out_obj.(out_vars{k});
            lens(k)    = min(numel(ts_list{k}.Time), numel(ts_list{k}.Data));
        end
        min_len = min(lens);
        t       = ts_list{1}.Time(1:min_len);
        t       = t(:);
        Ts      = median(diff(t));
        Fs      = 1 / Ts;

        duty_cmd = nan(size(t));
        for i = 1:n_steps
            duty_cmd(t >= t_on(i) & t < t_off(i)) = duty_list(i);
        end

        raw = table(t, duty_cmd);
        for k = 1:numel(sig_names)
            d_vec = squeeze(ts_list{k}.Data);
            d_vec = d_vec(1:min_len);
            raw.(sig_names{k}) = d_vec(:);
        end

        D_frac = duty_list(:) / 100;
        V_avg  = (2 .* D_frac - 1) .* V_supply;

        summary = table(repmat(string(drive_mode), n_steps, 1), repmat(pwm_freq, n_steps, 1), repmat(rep, n_steps, 1), ...
            duty_list(:), pwm_sent, V_avg, ...
            'VariableNames', {'Mode', 'PWM_Freq_Hz', 'Repeat', 'Duty_pct', 'PWM_Command', 'V_avg_V'});

        for k = 1:numel(sig_names)
            mu = zeros(n_steps, 1); sd = zeros(n_steps, 1); pp = zeros(n_steps, 1);
            for i = 1:n_steps
                idx = raw.t >= (t_on(i) + settle) & raw.t < t_off(i);
                seg = raw.(sig_names{k})(idx);
                mu(i) = mean(seg, 'omitnan');
                sd(i) = std(seg, 'omitnan');
                pp(i) = max(seg) - min(seg);
            end
            summary.([sig_names{k} '_mean']) = mu;
            summary.([sig_names{k} '_std'])  = sd;
            summary.([sig_names{k} '_pp'])   = pp;
        end

        summary.ang_vel_rpm_mean = summary.ang_vel_mean * (60 / (2 * pi));
        summary.ang_vel_rpm_std  = summary.ang_vel_std  * (60 / (2 * pi));
        summary.direction        = sign(round(summary.ang_vel_rpm_mean, 1));
        summary.P_in_W           = abs(summary.V_avg_V .* summary.curr_scaled_mean);

        save(fullfile(run_dir, [run_name '_data.mat']), ...
            'raw', 'summary', 't_on', 't_off', 'duty_list', 'pwm_freq', 'drive_mode', 'rep', 'Ts', 'Fs', 'run_name');
        writetable(raw,     fullfile(run_dir, [run_name '_raw.csv']));
        writetable(summary, fullfile(run_dir, [run_name '_summary.xlsx']));
        pause(2);
    end
end

%% 4. โหลดข้อมูลทั้ง 18 รอบ (Sign-Magnitude + Locked Anti-Phase) มารวมผลสร้างรายงาน
fprintf('\n=========================================================================\n');
fprintf(' กำลังรวมข้อมูลทั้ง 18 รอบและสร้างตาราง/กราฟสำหรับรายงาน...\n');
fprintf('=========================================================================\n');

mat_files = dir(fullfile(raw_runs_dir, '*', '*_data.mat'));
all_summaries = table();
for m = 1:numel(mat_files)
    tmp = load(fullfile(mat_files(m).folder, mat_files(m).name), 'summary');
    all_summaries = [all_summaries; tmp.summary]; %#ok<AGROW>
end

set(0, 'DefaultAxesFontName', 'Arial');
set(0, 'DefaultAxesFontSize', 11);
set(0, 'DefaultTextFontName', 'Arial');

[G, grp_tbl] = findgroups(all_summaries(:, {'Mode', 'PWM_Freq_Hz', 'Duty_pct', 'V_avg_V'}));
grp_tbl.Speed_RPM_Mean   = splitapply(@mean, all_summaries.ang_vel_rpm_mean, G);
grp_tbl.Speed_RPM_SD     = splitapply(@std,  all_summaries.ang_vel_rpm_mean, G);
grp_tbl.Speed_Rad_Mean   = splitapply(@mean, all_summaries.ang_vel_mean, G);
grp_tbl.Current_A_Mean   = splitapply(@mean, all_summaries.curr_scaled_mean, G);
grp_tbl.Current_A_SD     = splitapply(@std,  all_summaries.curr_scaled_mean, G);
grp_tbl.Ripple_A_Mean    = splitapply(@mean, all_summaries.curr_scaled_pp, G);
grp_tbl.Ripple_A_SD      = splitapply(@std,  all_summaries.curr_scaled_pp, G);
grp_tbl.Pin_W_Mean       = splitapply(@mean, all_summaries.P_in_W, G);
grp_tbl.Pin_W_SD         = splitapply(@std,  all_summaries.P_in_W, G);

writetable(all_summaries, fullfile(final_dir, 'All_18_Runs_Raw_Summary.xlsx'));
writetable(grp_tbl,       fullfile(final_dir, 'Exp1_Exp2_Aggregated_Mean_SD.xlsx'));

modes_to_run = {'Sign-Magnitude', 'Locked-Anti-Phase'};
colors = lines(numel(freq_list));
line_styles = {'-o', '--s'};

fig_exp2 = figure('Name', 'Exp 2: PWM Frequency & H-Bridge Mode Comparison', 'Color', 'w', 'Position', [50, 50, 1250, 820]);
tlo_e2 = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo_e2, 'Exp 2: Effect of PWM Frequency & H-Bridge Mode (Mean \pm 1 SD, n = 3)', 'FontSize', 14, 'FontWeight', 'bold');

metrics = {'Speed_RPM_Mean', 'Current_A_Mean', 'Ripple_A_Mean', 'Pin_W_Mean'};
stds    = {'Speed_RPM_SD',   'Current_A_SD',   'Ripple_A_SD',   'Pin_W_SD'};
ylabels = {'Speed (RPM)', 'Average Current (A)', 'Current Ripple \DeltaI (A)', 'Electrical Input Power P_{in} (W)'};
titles  = {'(a) Motor Speed vs. Duty Cycle', '(b) Average Current vs. Duty Cycle', ...
           '(c) Current Ripple (P-P) vs. Duty Cycle', '(d) Input Power vs. Duty Cycle'};

for p = 1:4
    ax = nexttile; hold on; grid on; box on;
    for m_idx = 1:numel(modes_to_run)
        m_name = modes_to_run{m_idx};
        for f_idx = 1:numel(freq_list)
            f_val = freq_list(f_idx);
            sub = grp_tbl(grp_tbl.Mode == m_name & grp_tbl.PWM_Freq_Hz == f_val, :);
            if isempty(sub), continue; end
            errorbar(sub.Duty_pct, sub.(metrics{p}), sub.(stds{p}), line_styles{m_idx}, ...
                'Color', colors(f_idx, :), 'MarkerFaceColor', colors(f_idx, :), 'MarkerSize', 5, ...
                'LineWidth', 1.4, 'CapSize', 4, ...
                'DisplayName', sprintf('%s (%d Hz)', m_name, f_val));
        end
    end
    yline(0, 'k:', 'HandleVisibility', 'off');
    xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold');
    ylabel(ylabels{p}, 'FontWeight', 'bold');
    title(titles{p}, 'FontSize', 12);
    xlim([-5 105]); xticks(0:10:100);
    if p == 1, legend('Location', 'northwest', 'FontSize', 8.5, 'NumColumns', 2); end
    set(ax, 'GridAlpha', 0.3);
end
exportgraphics(fig_exp2, fullfile(final_dir, 'Fig_Exp2_Mode_Frequency_Comparison.png'), 'Resolution', 300);

% FFT & Filter (Exp 3)
fig_fft = figure('Name', 'Exp 3: FFT Spectrum Across PWM Frequencies', 'Color', 'w', 'Position', [80, 80, 1150, 460]);
tlo_fft = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo_fft, sprintf('Exp 3: Speed FFT Spectrum & Filter Comparison (Duty = %d%%, f_c = %.1f Hz)', fft_duty_target, fc_cutoff), ...
    'FontSize', 13, 'FontWeight', 'bold');

ax_f1 = nexttile; hold on; grid on; box on;
exp3_stats = table();
ref_t = []; ref_raw = []; ref_y1 = []; ref_y2 = []; ref_Fs = 100;

for f_idx = 1:numel(freq_list)
    f_val = freq_list(f_idx);
    mat_file = fullfile(raw_runs_dir, sprintf('%s_SignMagnitude_F%dHz_Rep1', exp_tag, f_val), ...
                        sprintf('%s_SignMagnitude_F%dHz_Rep1_data.mat', exp_tag, f_val));
    if ~exist(mat_file, 'file'), continue; end
    D = load(mat_file);

    d_idx = find(D.duty_list == fft_duty_target, 1);
    idx_ss = D.raw.t >= (D.t_on(d_idx) + settle) & D.raw.t < D.t_off(d_idx);
    t_seg  = D.raw.t(idx_ss) - D.raw.t(find(idx_ss, 1));
    w_seg  = D.raw.ang_vel(idx_ss);
    Fs_cur = D.Fs;
    Ts_cur = D.Ts;

    w_ac = w_seg - mean(w_seg);
    L    = numel(w_ac);
    Y    = fft(w_ac);
    P2   = abs(Y / L);
    P1   = P2(1:floor(L/2)+1);
    P1(2:end-1) = 2 * P1(2:end-1);
    f_axis = Fs_cur * (0:floor(L/2)) / L;

    plot(f_axis, P1, 'Color', colors(f_idx, :), 'LineWidth', 1.2, ...
        'DisplayName', sprintf('f_{PWM} = %d Hz (f_s = %.1f Hz)', f_val, Fs_cur));

    alpha = exp(-2 * pi * fc_cutoff * Ts_cur);
    y_1st = zeros(size(w_seg));
    y_1st(1) = w_seg(1);
    for k = 2:L
        y_1st(k) = alpha * y_1st(k-1) + (1 - alpha) * w_seg(k);
    end

    wc = 2 * pi * fc_cutoff;
    K  = tan(wc * Ts_cur / 2);
    norm_b = 1 / (1 + sqrt(2)*K + K^2);
    b0 = K^2 * norm_b; b1 = 2 * b0; b2 = b0;
    a1 = 2 * (K^2 - 1) * norm_b;
    a2 = (1 - sqrt(2)*K + K^2) * norm_b;
    y_2nd = filter([b0, b1, b2], [1, a1, a2], w_seg - w_seg(1)) + w_seg(1);

    [~, pk_i] = max(P1(2:end));
    f_dom = f_axis(pk_i + 1);
    tau_delay_ms = (1 / (2 * pi * fc_cutoff)) * 1000;

    row_e3 = table(f_val, Fs_cur, f_dom, std(w_seg), std(y_1st), std(y_2nd), tau_delay_ms, ...
        'VariableNames', {'PWM_Freq_Hz', 'Fs_Hz', 'Dominant_Noise_Hz', 'SD_Raw_rads', 'SD_LPF1_rads', 'SD_Butter2_rads', 'Time_Constant_ms'});
    exp3_stats = [exp3_stats; row_e3]; %#ok<AGROW>

    if f_idx == 2 || isempty(ref_t)
        ref_t = t_seg; ref_raw = w_seg; ref_y1 = y_1st; ref_y2 = y_2nd; ref_Fs = Fs_cur;
    end
end

xline(fc_cutoff, 'r--', 'LineWidth', 1.4, 'DisplayName', sprintf('Cut-off f_c = %.1f Hz', fc_cutoff));
xlabel('Frequency (Hz)', 'FontWeight', 'bold');
ylabel('Single-Sided Amplitude |W(f)| (rad/s)', 'FontWeight', 'bold');
title('(a) Single-Sided FFT Spectrum of Speed', 'FontSize', 12);
legend('Location', 'northeast', 'Box', 'on');
set(ax_f1, 'GridAlpha', 0.3);

ax_f2 = nexttile; hold on; grid on; box on;
if ~isempty(ref_t)
    plot(ref_t, ref_raw, 'Color', [0.7 0.7 0.7], 'LineWidth', 0.9, 'DisplayName', sprintf('Raw (SD=%.3f)', std(ref_raw)));
    plot(ref_t, ref_y1,  'b-', 'LineWidth', 1.5, 'DisplayName', sprintf('1st-Order LPF (SD=%.3f)', std(ref_y1)));
    plot(ref_t, ref_y2,  'r--', 'LineWidth', 1.5, 'DisplayName', sprintf('2nd-Order Butterworth (SD=%.3f)', std(ref_y2)));
end
xlabel('Time in Steady-State (s)', 'FontWeight', 'bold');
ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
title('(b) Time-Domain Filtering Comparison', 'FontSize', 12);
legend('Location', 'best', 'Box', 'on');
set(ax_f2, 'GridAlpha', 0.3);

exportgraphics(fig_fft, fullfile(final_dir, 'Fig_Exp3_FFT_and_Filtered_TimeDomain.png'), 'Resolution', 300);
writetable(exp3_stats, fullfile(final_dir, 'Exp3_FFT_Filter_Statistics.xlsx'));

% Bode Plot
f_bode = logspace(-1, log10(ref_Fs/2), 500);
w_bode = 2 * pi * f_bode;
wc_rad = 2 * pi * fc_cutoff;

H1 = 1 ./ (1 + 1j * (w_bode / wc_rad));
H2 = 1 ./ (1 + sqrt(2) * 1j * (w_bode / wc_rad) + (1j * (w_bode / wc_rad)).^2);

fig_bode = figure('Name', 'Exp 3: Bode Plot of Designed Low-Pass Filters', 'Color', 'w', 'Position', [120, 120, 900, 620]);
tlo_b = tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo_b, sprintf('Exp 3: Bode Diagram of Designed Low-Pass Filters (f_c = %.1f Hz)', fc_cutoff), ...
    'FontSize', 13, 'FontWeight', 'bold');

ax_b1 = nexttile; semilogx(f_bode, 20*log10(abs(H1)), 'b-', 'LineWidth', 1.8, 'DisplayName', '1st-Order LPF (-20 dB/dec)');
hold on; grid on; box on;
semilogx(f_bode, 20*log10(abs(H2)), 'r--', 'LineWidth', 1.8, 'DisplayName', '2nd-Order Butterworth (-40 dB/dec)');
xline(fc_cutoff, 'k:', 'LineWidth', 1.2, 'DisplayName', sprintf('f_c = %.1f Hz (-3 dB)', fc_cutoff));
yline(-3, 'k--', 'HandleVisibility', 'off');
ylabel('Magnitude (dB)', 'FontWeight', 'bold');
title('Magnitude Response', 'FontSize', 11);
legend('Location', 'southwest', 'Box', 'on');

ax_b2 = nexttile; semilogx(f_bode, rad2deg(angle(H1)), 'b-', 'LineWidth', 1.8, 'DisplayName', '1st-Order LPF (0^\circ to -90^\circ)');
hold on; grid on; box on;
semilogx(f_bode, rad2deg(angle(H2)), 'r--', 'LineWidth', 1.8, 'DisplayName', '2nd-Order Butterworth (0^\circ to -180^\circ)');
xline(fc_cutoff, 'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlabel('Frequency (Hz)', 'FontWeight', 'bold');
ylabel('Phase (deg)', 'FontWeight', 'bold');
title('Phase Response (Phase Lag)', 'FontSize', 11);
yticks(-180:45:0); ylim([-190 10]);
legend('Location', 'southwest', 'Box', 'on');

linkaxes([ax_b1, ax_b2], 'x');
exportgraphics(fig_bode, fullfile(final_dir, 'Fig_Exp3_Bode_Plot.png'), 'Resolution', 300);

fprintf('\n=========================================================================\n');
fprintf(' เสร็จสมบูรณ์ 100%% (เวลา %s น.)! ไฟล์ทั้งหมดพร้อมลงรายงานอยู่ที่:\n %s\n', ...
    char(datetime('now', 'Format', 'HH:mm:ss')), final_dir);
fprintf('=========================================================================\n');

function safe_stop_motor(mdl_name, blk_path, rest_val)
    try
        set_param(blk_path, 'Value', num2str(rest_val));
        if strcmp(get_param(mdl_name, 'SimulationStatus'), 'running')
            set_param(mdl_name, 'SimulationCommand', 'stop');
        end
    catch
    end
end