%% ========================================================================
%  LAB 2.1 EXP 1: WITH-LOAD (LOCKED-ROTOR PWM SWEEP) - ALL-IN-ONE FIXED
%  Fixes every issue automatically in a single script (no Simulink/HW edits):
%   1. Fixes SimulationTime NaN bug (get_param returns double, not string)
%   2. Auto-fixes Gain/Gain1 DataType -> double in memory + MaxDataPoints='inf'
%   3. Auto-traces MotorXploer wiring & reads ALL ToWorkspace signals
%      (raw_data, simout, simout2, etc.) with automatic fallback to raw_data
%      using WCS1700 @ 3.3V sensitivity (0.0218 V/A) if simout is flat/zero
%   4. Uses robust trimmed mean over steady-state plateau (immune to spikes)
%      + automatic zero-offset calibration & polarity correction
%   5. Fits Kt on active torque points (handles 20% PWM friction deadzone)
%      + guards against division-by-zero & generates multi-PWM curves
%   6. Auto-saves Excel (4 sheets), CSVs, ScaleBackup, .mat, and 300 DPI
%      report graphs (4-Panel Characteristics + Signal Conditioning Check)
%  ========================================================================
clear; clc; close all force;

%% 1. พารามิเตอร์ชุดทดลอง (ตั้งตรงตามคู่มือ Lab 2.1 และ MotorXploer.slx แล้ว)
base_dir      = 'D:\work\RMXLAB2_Actuator\AI\DCmotor';
exp_tag       = 'Exp1_WithLoad_12V';

V_supply      = 12.0;                   % แรงดันแหล่งจ่าย DC Motor (V)
pwm_freq      = 2000;                   % ความถี่ PWM (Hz)
L_cm          = 11.5;                   % ระยะแขนวัดแรงบิด (cm)
L_m           = L_cm / 100.0;           % ระยะแขนวัดแรงบิด (m)
dir_sign      = 1;                      % ทิศทางบวก (+65535) กดลงตาชั่ง
g_acc         = 9.80665;                % ความเร่งโน้มถ่วง (m/s^2)
duty_steps    = [20, 40, 60, 80, 100];  % ระดับ PWM ทดสอบ (%)
pulse_sec     = 2.0;                    % เวลายิงไฟต่อขั้น (s)
settle_sec    = 0.5;                    % เวลาตัดช่วง Transient ต้นพัลส์ (s)
cooldown_sec  = 0.4;                    % เวลาพักหลังตัดไฟให้กระแสกลับฐาน 0 A (s)

% ค่าเซนเซอร์ WCS1700 @ 3.3V (ตรงกับ Gain=3.3/4095 และ Gain1=-1/0.0218)
adc_vref      = 3.3;
adc_max_cnt   = 4095.0;
S_wcs1700_def = 0.0218;                 % ความไว WCS1700 ที่ไฟเลี้ยง 3.3V (V/A)

mdl           = 'MotorXploer';
duty_blk      = 'MotorXploer/PWM Range';
freq_blk      = 'MotorXploer/Motor Frequency';

% สร้างโฟลเดอร์เก็บผลลัพธ์ตามวันเวลาเหมือนตอนทำ No-Load
if ~exist(base_dir, 'dir'), mkdir(base_dir); end
stamp    = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
run_name = sprintf('%s_%s', stamp, exp_tag);
save_dir = fullfile(base_dir, run_name);
mkdir(save_dir);

%% 2. โหลดและตรวจสอบโครงสร้าง Simulink + แก้ Data Type อัตโนมัติในหน่วยความจำ
load_system(mdl);
if getSimulinkBlockHandle(duty_blk) == -1 || getSimulinkBlockHandle(freq_blk) == -1
    error('ไม่พบบล็อก "%s" หรือ "%s" ในโมเดล %s', duty_blk, freq_blk, mdl);
end

% หยุด Simulink หากเปิดรันค้างไว้จากรอบก่อน
if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    try
        set_param(duty_blk, 'Value', '0');
        set_param(mdl, 'SimulationCommand', 'update');
        set_param(mdl, 'SimulationCommand', 'stop');
    catch
    end
    t_rst = tic;
    while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
        pause(0.1);
        if toc(t_rst) > 15
            error('ไม่สามารถหยุด Simulink รอบเก่าได้ กรุณากด Stop ในหน้าต่าง Simulink');
        end
    end
end

set_param(mdl, 'StopTime', 'inf');

% ตรวจสอบสายสัญญาณทั้งหมดในโมเดลแบบอัตโนมัติ
tws_blks = find_system(mdl, 'LookUnderMasks', 'all', 'BlockType', 'ToWorkspace');
tws_info = struct('block', {}, 'var', {}, 'src', {}, 'rx_port', {});
for b = 1:numel(tws_blks)
    blk = tws_blks{b};
    vname = strtrim(get_param(blk, 'VariableName'));
    src_name = 'unconnected';
    try
        pc = get_param(blk, 'PortConnectivity');
        if ~isempty(pc) && ~isempty(pc(1).SrcBlock) && pc(1).SrcBlock(1) ~= -1
            src_name = getfullname(pc(1).SrcBlock(1));
        end
    catch
    end
    [rx_p, ~] = trace_to_serial_rx(blk);
    tws_info(b).block   = blk;
    tws_info(b).var     = vname;
    tws_info(b).src     = src_name;
    tws_info(b).rx_port = rx_p;

    % ปิดการจำกัดจุดข้อมูลของ To Workspace ทุกตัว
    try set_param(blk, 'MaxDataPoints', 'inf'); catch, end
    try set_param(blk, 'LimitDataPoints', 'off'); catch, end
end

% อ่านค่าความไวจาก Gain1 ในโมเดลจริง (ถ้าอ่านได้) และแก้ DataType เป็น double ในหน่วยความจำ
gns = find_system(mdl, 'LookUnderMasks', 'all', 'BlockType', 'Gain');
orig_gain_dt = struct('blk', {}, 'outDT', {}, 'paramDT', {});
S_wcs1700 = S_wcs1700_def;

for g = 1:numel(gns)
    gb = gns{g};
    orig_gain_dt(g).blk     = gb;
    orig_gain_dt(g).outDT   = get_param(gb, 'OutDataTypeStr');
    orig_gain_dt(g).paramDT = get_param(gb, 'ParamDataTypeStr');

    % ดึงค่าความไวจาก Gain1 อัตโนมัติ (เช่น -1/0.0218 -> 0.0218)
    if endsWith(gb, '/Gain1')
        try
            g1_val = abs(eval(get_param(gb, 'Gain')));
            if isfinite(g1_val) && g1_val > 1 && g1_val < 500
                S_wcs1700 = 1.0 / g1_val;
            end
        catch
        end
    end

    % บังคับคำนวณเป็น double ป้องกัน uint16 ปัดทศนิยมทิ้งเป็น 0
    try
        set_param(gb, 'ParamDataTypeStr', 'double');
        set_param(gb, 'OutDataTypeStr', 'double');
    catch
    end
end

% หาชื่อตัวแปรจาก Gain1 และชื่อตัวแปร raw ที่อยู่ขา Serial เดียวกัน
simout_var_name = '';
raw_var_name    = '';
curr_rx_port    = NaN;
for b = 1:numel(tws_info)
    if contains(lower(tws_info(b).src), 'gain1')
        simout_var_name = tws_info(b).var;
        curr_rx_port    = tws_info(b).rx_port;
    end
end
for b = 1:numel(tws_info)
    if ~strcmp(tws_info(b).var, simout_var_name) && contains(lower(tws_info(b).src), 'serial')
        if ~isnan(curr_rx_port) && tws_info(b).rx_port == curr_rx_port
            raw_var_name = tws_info(b).var;
        elseif isempty(raw_var_name) && strcmpi(tws_info(b).var, 'raw_data')
            raw_var_name = tws_info(b).var;
        end
    end
end

fprintf('=== ตรวจสอบโครงสร้าง %s อัตโนมัติ ===\n', mdl);
for b = 1:numel(tws_info)
    fprintf('  [ToWS] %-10s <- %-30s (Serial Port: %g)\n', ...
        tws_info(b).var, tws_info(b).src, tws_info(b).rx_port);
end
fprintf('  -> Sensitivity WCS1700 ที่ใช้ = %.4f V/A | Gain1 Var = "%s" | Raw Var = "%s"\n', ...
    S_wcs1700, simout_var_name, raw_var_name);

cleanupObj = onCleanup(@() safe_cleanup(mdl, duty_blk, freq_blk, orig_gain_dt));

%% 3. สั่ง Start Simulink (ถ้า double ชนชนิดข้อมูลบล็อกอื่น จะกู้ค่าเดิมแล้วรันต่ออัตโนมัติ)
evalin('base', 'clear out tout raw_data simout simout1 simout2');
set_param(freq_blk, 'Value', num2str(pwm_freq));
set_param(duty_blk, 'Value', '0');

fprintf('\nกำลังเชื่อมต่อบอร์ดผ่าน Host Serial และเริ่มทำงาน Simulink...\n');
try
    set_param(mdl, 'SimulationCommand', 'start');
    pause(0.5);
    if strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
        error('Simulink หยุดหลังปรับ DataType');
    end
catch
    fprintf('  ! คืนค่า DataType เดิมของ Gain และเริ่มรันใหม่ (จะคำนวณกระแสจาก raw_data อัตโนมัติ)\n');
    restore_gain_dt(orig_gain_dt);
    set_param(mdl, 'SimulationCommand', 'start');
end

t_wait = tic;
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'running') || ~(get_sim_time(mdl) > 0)
    pause(0.1);
    if toc(t_wait) > 30
        error('Simulink ไม่สามารถเริ่มทำงานได้ กรุณาเช็กสาย USB, COM Port และกดปุ่ม Reset บน STM32');
    end
end

t_wall_zero = tic;
t_sim_zero  = get_sim_time(mdl);
pause(1.5); % เก็บช่วงฐานกระแส 0 A ให้นิ่งก่อนเริ่มยิงไฟ
t_base_end  = get_sim_time(mdl);
fprintf('เชื่อมต่อสำเร็จ! เวลา Simulink เดินปกติ (เก็บฐาน 0 A ถึง t = %.2f s)\n', t_base_end);

%% 4. รับค่าตั้งต้นใน Command Window
fprintf('\n====================================================================\n');
fprintf(' การทดลองที่ 1 (With Load): ล็อกเพลาคงที่ | L = %.1f cm | V = %.1f V\n', L_cm, V_supply);
fprintf(' บันทึกไฟล์อัตโนมัติที่: %s\n', save_dir);
fprintf('====================================================================\n');

drawnow; pause(0.05); commandwindow;
rest_in = strtrim(input('1) เลขตาชั่งตอนยังไม่จ่ายไฟ (g) [กด Enter หรือ y = 0]: ', 's'));
if isempty(rest_in) || strcmpi(rest_in, 'y')
    m_rest = 0.0;
else
    m_rest = str2double(rest_in);
    if isnan(m_rest), m_rest = 0.0; end
end
fprintf('   -> บันทึกค่าฐานตอนหยุดนิ่ง = %.2f g\n', m_rest);

drawnow; pause(0.05); commandwindow;
noload_in = strtrim(input('2) ความเร็ว No-Load ที่ 12V จากรอบก่อน (RPM) [กด Enter หรือ y = คำนวณอัตโนมัติ]: ', 's'));
if isempty(noload_in) || strcmpi(noload_in, 'y') || strcmpi(noload_in, 'n')
    noload_rpm_in = NaN;
else
    noload_rpm_in = str2double(noload_in);
end

drawnow; pause(0.05); commandwindow;
inoload_in = strtrim(input('3) กระแส No-Load ที่ 12V จากรอบก่อน (A) [กด Enter หรือ y = ประมาณจากกราฟ]: ', 's'));
if isempty(inoload_in) || strcmpi(inoload_in, 'y') || strcmpi(inoload_in, 'n')
    I_noload_in = NaN;
else
    I_noload_in = str2double(inoload_in);
end

%% 5. ลูปยิงไฟทีละขั้น (20% -> 40% -> 60% -> 80% -> 100%)
n_steps   = numel(duty_steps);
rec_duty  = zeros(n_steps, 1);
rec_mass  = zeros(n_steps, 1);
rec_ton   = zeros(n_steps, 1);
rec_t1    = zeros(n_steps, 1);
rec_t2    = zeros(n_steps, 1);
rec_wt1   = zeros(n_steps, 1);
rec_wt2   = zeros(n_steps, 1);

k = 1;
while k <= n_steps
    d_pct   = duty_steps(k);
    v_step  = V_supply * (d_pct / 100.0);
    pwm_val = round(dir_sign * (d_pct / 100.0) * 65535);

    fprintf('\n--------------------------------------------------------------------\n');
    fprintf('[จุดที่ %d/%d] เตรียมยิงไฟ PWM = %d%% (%.1f V) นาน %.1f วินาที\n', ...
        k, n_steps, d_pct, v_step, pulse_sec);

    while true
        drawnow; pause(0.05); commandwindow;
        trig_in = strtrim(input('   -> จ้องตาชั่งไว้ แล้วพิมพ์ y (ตามด้วย Enter) เพื่อยิงไฟ: ', 's'));
        if strcmpi(trig_in, 'y')
            break;
        end
        fprintf('   ! กรุณาพิมพ์ตัว y เพื่อเริ่มยิงไฟ\n');
    end

    % จ่ายไฟ
    t_on = get_sim_time(mdl);
    set_param(duty_blk, 'Value', num2str(pwm_val));
    set_param(mdl, 'SimulationCommand', 'update');
    drawnow;

    pause(settle_sec);                  % รอข้ามช่วง Transient ต้นพัลส์
    t1  = get_sim_time(mdl);
    wt1 = toc(t_wall_zero) + t_sim_zero;

    pause(max(0.5, pulse_sec - settle_sec));
    t2  = get_sim_time(mdl);
    wt2 = toc(t_wall_zero) + t_sim_zero;

    % ตัดไฟเป็น 0 ทันที
    set_param(duty_blk, 'Value', '0');
    set_param(mdl, 'SimulationCommand', 'update');
    drawnow;
    pause(cooldown_sec);                % พักให้กระแสลงสู่ 0 A ชัดเจน

    fprintf('   >>> ตัดไฟเรียบร้อย! (ช่วง Steady-State: %.2f - %.2f s)\n', t1, t2);

    % รับค่าน้ำหนักที่อ่านได้
    drawnow; pause(0.05); commandwindow;
    ans_str = strtrim(input('   -> พิมพ์เลขนิ่งสูงสุดบนตาชั่ง (g) [หรือพิมพ์ r เพื่อยิงซ้ำ]: ', 's'));
    if strcmpi(ans_str, 'r')
        fprintf('   ! ยิงไฟจุดที่ %d ซ้ำอีกครั้ง...\n', k);
        continue;
    end

    m_val = str2double(ans_str);
    if isnan(m_val)
        fprintf('   ! กรุณาพิมพ์ตัวเลขน้ำหนัก (เช่น 56) หรือพิมพ์ r เพื่อยิงซ้ำ\n');
        continue;
    end

    rec_duty(k) = d_pct;
    rec_mass(k) = m_val;
    rec_ton(k)  = t_on;
    rec_t1(k)   = t1;
    rec_t2(k)   = t2;
    rec_wt1(k)  = wt1;
    rec_wt2(k)  = wt2;

    fprintf('   [บันทึกแล้ว] PWM %d%% | ตาชั่ง = %.1f g | โหลดสุทธิ = %.1f g\n', ...
        d_pct, m_val, abs(m_val - m_rest));
    k = k + 1;
end

% สำรองค่าน้ำหนักตาชั่งทันทีก่อนหยุด Simulink
backup_tbl = table((1:n_steps)', rec_duty, rec_mass, rec_ton, rec_t1, rec_t2, ...
    'VariableNames', {'Step', 'PWM_Duty_pct', 'Scale_Reading_g', 't_on_s', 't1_s', 't2_s'});
writetable(backup_tbl, fullfile(save_dir, [run_name '_ScaleBackup.csv']));

%% 6. หยุด Simulink และดึงข้อมูลทุกสัญญาณมาวิเคราะห์อัตโนมัติ
set_param(mdl, 'SimulationCommand', 'stop');
fprintf('\nกำลังหยุด Simulink และตรวจสอบสัญญาณทุกตัวใน Workspace...\n');
t_stop_wait = tic;
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    pause(0.2);
    if toc(t_stop_wait) > 60
        error('หมดเวลารอข้อมูลจาก Simulink (ค่าน้ำหนักสำรองไว้แล้วที่ %s)', save_dir);
    end
end
pause(0.6);

% รวบรวมสัญญาณทั้งหมดจาก out และ Base Workspace
all_sigs = collect_all_sim_signals(tws_info);
if isempty(all_sigs)
    error('ไม่พบตัวแปรข้อมูลใดๆ จาก Simulink (ค่าน้ำหนักสำรองไว้แล้วที่ %s)', save_dir);
end

% หากเวลาของสัญญาณไม่ตรงกับ rec_t1 (กรณี fallback) ให้สลับใช้เวลา wall-clock
if any(~isfinite(rec_t1)) || any(~isfinite(rec_t2))
    rec_t1 = rec_wt1;
    rec_t2 = rec_wt2;
end

% วิเคราะห์การตอบสนองของทุกสัญญาณเทียบกับช่วงยิงไฟ 5 ขั้น
n_sigs = numel(all_sigs);
diag_name  = cell(n_sigs, 1);
diag_N     = zeros(n_sigs, 1);
diag_min   = zeros(n_sigs, 1);
diag_max   = zeros(n_sigs, 1);
diag_std   = zeros(n_sigs, 1);
diag_base  = zeros(n_sigs, 1);
diag_d100  = zeros(n_sigs, 1);
diag_amp100 = zeros(n_sigs, 1);
diag_mode  = cell(n_sigs, 1);

fprintf('\n=== ผลการตรวจสอบสัญญาณทั้งหมดจาก Simulink ===\n');
for s = 1:n_sigs
    ts = all_sigs(s).t;
    ys = all_sigs(s).y;
    diag_name{s} = all_sigs(s).name;
    diag_N(s)    = numel(ys);
    diag_min(s)  = min(ys);
    diag_max(s)  = max(ys);
    diag_std(s)  = std(ys);

    % หาค่าฐานช่วงก่อนยิงไฟครั้งแรก
    b_mask = ts <= max(ts(1) + 0.5, rec_ton(1) - 0.25);
    if ~any(b_mask), b_mask = 1:min(100, numel(ys)); end
    base_v = median(ys(b_mask), 'omitnan');
    diag_base(s) = base_v;

    % หาการเปลี่ยนแปลงที่ขั้น PWM 100% (ขั้นสุดท้าย)
    m_100 = (ts >= rec_t1(end)) & (ts <= rec_t2(end));
    if any(m_100)
        d100 = abs(robust_trim_mean(ys(m_100), 10) - base_v);
    else
        d100 = 0;
    end
    diag_d100(s) = d100;

    % จำแนกว่าเป็นสัญญาณแอมป์แล้ว (simout) หรือค่าดิบ ADC/Volt (raw_data)
    if strcmpi(all_sigs(s).name, simout_var_name)
        diag_mode{s}   = 'Amp_from_Gain1';
        diag_amp100(s) = d100;
    elseif abs(base_v) > 50 && max(abs(ys)) <= 4500
        diag_mode{s}   = 'Raw_ADC_12bit';
        diag_amp100(s) = d100 * (adc_vref / adc_max_cnt) / S_wcs1700;
    elseif abs(base_v) > 0.5 && abs(base_v) < 5.5
        diag_mode{s}   = 'Raw_Volt';
        diag_amp100(s) = d100 / S_wcs1700;
    else
        diag_mode{s}   = 'Other';
        diag_amp100(s) = d100;
    end

    fprintf('  %-10s | N=%7d | base=%9.3f | delta@100%%=%8.4f | est_I@100%%=%6.3f A | %s\n', ...
        diag_name{s}, diag_N(s), diag_base(s), diag_d100(s), diag_amp100(s), diag_mode{s});
end

diag_tbl = table(diag_name, diag_N, diag_min, diag_max, diag_std, diag_base, diag_d100, diag_amp100, diag_mode, ...
    'VariableNames', {'Signal', 'Samples', 'Min', 'Max', 'Std', 'Zero_Baseline', 'Delta_at_100pct', 'Est_Current_100pct_A', 'Detected_Type'});

%% 7. เลือกและแปลงสัญญาณกระแสอัตโนมัติ (simout -> Fallback raw_data -> Best Active)
idx_simout = find(strcmpi({all_sigs.name}, simout_var_name), 1);
idx_raw    = find(strcmpi({all_sigs.name}, raw_var_name), 1);
if isempty(idx_raw)
    idx_raw = find(strcmpi({all_sigs.name}, 'raw_data'), 1);
end

chosen_idx    = NaN;
chosen_source = '';

% ลำดับที่ 1: ใช้ simout (หลัง Gain1) ถ้ามีสัญญาณตอบสนองชัดเจน
if ~isempty(idx_simout) && diag_amp100(idx_simout) > 0.015
    chosen_idx    = idx_simout;
    chosen_source = sprintf('%s (Gain1 Output, Auto-Calibrated)', all_sigs(idx_simout).name);
    % ตรวจเทียบกับ raw_data ถ้ารับค่าได้ทั้งคู่
    if ~isempty(idx_raw) && diag_amp100(idx_raw) > 0.015
        ratio_chk = diag_amp100(idx_simout) / diag_amp100(idx_raw);
        fprintf('  [Cross-Check] อัตราส่วน simout / raw_data(A) = %.3f\n', ratio_chk);
        if ratio_chk < 0.2 || ratio_chk > 5.0
            fprintf('  ! พบความต่างสเกลระหว่าง simout กับ raw_data -> สลับใช้ raw_data แปลงตรงตาม WCS1700 (%.4f V/A)\n', S_wcs1700);
            chosen_idx    = idx_raw;
            chosen_source = sprintf('%s (Direct WCS1700 Conversion @ %.4f V/A)', all_sigs(idx_raw).name, S_wcs1700);
        end
    end
% ลำดับที่ 2: ถ้า simout เป็น 0/นิ่ง ให้ใช้ raw_data แปลงเป็นแอมป์โดยตรง
elseif ~isempty(idx_raw) && diag_amp100(idx_raw) > 0.015
    chosen_idx    = idx_raw;
    chosen_source = sprintf('%s (Fallback Direct WCS1700 @ %.4f V/A)', all_sigs(idx_raw).name, S_wcs1700);
% ลำดับที่ 3: หาสัญญาณใดก็ได้ที่ตอบสนองต่อพัลส์ PWM แรงที่สุด
else
    [best_a, best_i] = max(diag_amp100);
    if best_a > 1e-4
        chosen_idx    = best_i;
        chosen_source = sprintf('%s (Auto-Detected Active Signal)', all_sigs(best_i).name);
    else
        chosen_idx    = 1;
        chosen_source = sprintf('%s (WARNING: NO CURRENT RESPONSE)', all_sigs(1).name);
    end
end

fprintf('>>> เลือกใช้สัญญาณกระแสจาก: %s\n', chosen_source);

t_sig      = all_sigs(chosen_idx).t;
y_selected = all_sigs(chosen_idx).y;
base_val   = diag_base(chosen_idx);

% แปลงเป็นหน่วยแอมป์ (A) ตามชนิดสัญญาณที่ตรวจพบ
if strcmp(diag_mode{chosen_idx}, 'Raw_ADC_12bit')
    y_amp_raw = (y_selected - base_val) * (adc_vref / adc_max_cnt) / S_wcs1700;
elseif strcmp(diag_mode{chosen_idx}, 'Raw_Volt')
    y_amp_raw = (y_selected - base_val) / S_wcs1700;
else
    y_amp_raw = (y_selected - base_val);
end

% ตรวจและกลับทิศเครื่องหมายอัตโนมัติ (ให้กระแสตอนยิงไฟ 100% เป็นค่าบวก)
m_100_pol = (t_sig >= rec_t1(end)) & (t_sig <= rec_t2(end));
if any(m_100_pol) && median(y_amp_raw(m_100_pol), 'omitnan') < 0
    y_amp_raw = -y_amp_raw;
end

% กรองสัญญาณรบกวนแบบ Moving Average (~50 ms) สำหรับพล็อตให้เรียบสวย
dt_est = median(diff(t_sig), 'omitnan');
if isfinite(dt_est) && dt_est > 0
    win_n = max(1, round(0.05 / dt_est));
else
    win_n = 1;
end
y_amp_smooth = movmean(y_amp_raw, win_n);

% ดึงค่ากระแสแต่ละขั้น PWM (ใช้ Trimmed Mean ช่วง Steady-State ตัด Noise Spike)
curr_steady = zeros(n_steps, 1);
curr_median = zeros(n_steps, 1);
curr_p95    = zeros(n_steps, 1);
raw_step    = zeros(n_steps, 1);

for j = 1:n_steps
    m_ss = (t_sig >= rec_t1(j)) & (t_sig <= rec_t2(j));
    if ~any(m_ss)
        m_ss = (t_sig >= rec_ton(j)) & (t_sig <= rec_t2(j) + 0.1);
    end
    if any(m_ss)
        seg = y_amp_raw(m_ss);
        curr_steady(j) = robust_trim_mean(seg, 10);
        curr_median(j) = median(seg, 'omitnan');
        curr_p95(j)    = simple_percentile(seg, 95);
        raw_step(j)    = median(y_selected(m_ss), 'omitnan');
    else
        [~, ni] = min(abs(t_sig - mean([rec_t1(j), rec_t2(j)])));
        curr_steady(j) = y_amp_raw(ni);
        curr_median(j) = y_amp_raw(ni);
        curr_p95(j)    = y_amp_raw(ni);
        raw_step(j)    = y_selected(ni);
    end
end

curr_amp = max(0, curr_steady); % กระแสหลักที่ใช้คำนวณค่าคงที่มอเตอร์

%% 8. คำนวณแรงบิด ค่าคงที่มอเตอร์ (Kt, Ke, Ra) และเส้นโค้งสมรรถนะที่ 12V
V_eff      = V_supply .* (rec_duty / 100.0);
net_mass_g = abs(rec_mass - m_rest);
force_N    = (net_mass_g / 1000.0) * g_acc;
torque_Nm  = force_N * L_m;
torque_mNm = torque_Nm * 1000.0;

has_valid_current = (max(curr_amp) > 1e-3) && (std(curr_amp) > 1e-4);

if ~has_valid_current
    warning(['ไม่พบการเปลี่ยนแปลงของกระแสในสัญญาณใดเลย! ' ...
             'กรุณาเช็กว่าสายมอเตอร์ร้อยผ่านรู WCS1700 เพียงเส้นเดียวและต่อขา AOUT เข้า PA1']);
    Kt_est = NaN; R2_kt = NaN; Ke_est = NaN; Ra_slope = NaN; Ra_stall = NaN;
    tau_stall = max(torque_Nm); I_stall = 0; rpm_0 = noload_rpm_in;
    I_noload = NaN; max_pout = NaN; max_eff = NaN;
    tau_max_eff = NaN; rpm_max_eff = NaN; cur_max_eff = NaN;
    p_kt = [0, 0];
    tau_curve = linspace(0, max(tau_stall, 1e-3), 100)';
    rpm_curve = nan(size(tau_curve));
    I_curve   = nan(size(tau_curve));
    Pin_curve = nan(size(tau_curve));
    Pout_curve = nan(size(tau_curve));
    eff_curve = nan(size(tau_curve));
else
    % ฟิต Kt เฉพาะจุดที่ออกแรงบิดจริง (ตัดช่วง Deadzone แรงเสียดทานสถิตที่ 20% PWM)
    active_kt = (torque_Nm > 1e-5) & (curr_amp > 1e-3);
    if sum(active_kt) >= 2
        x_kt = curr_amp(active_kt);
        y_kt = torque_Nm(active_kt);
    else
        x_kt = curr_amp;
        y_kt = torque_Nm;
    end

    p_kt   = polyfit(x_kt, y_kt, 1);
    Kt_est = p_kt(1);
    if Kt_est <= 0 || ~isfinite(Kt_est)
        Kt_est = sum(x_kt .* y_kt) / max(sum(x_kt .^ 2), eps);
        p_kt   = [Kt_est, 0];
    end
    ss_res = sum((y_kt - polyval(p_kt, x_kt)).^2);
    ss_tot = max(sum((y_kt - mean(y_kt)).^2), eps);
    R2_kt  = 1 - ss_res / ss_tot;

    % คำนวณความต้านทานขดลวด Ra (ทั้งแบบความชัน dV/dI และแบบ V_stall/I_stall)
    valid_ra = curr_amp > 1e-3;
    if sum(valid_ra) >= 2
        p_ra     = polyfit(curr_amp(valid_ra), V_eff(valid_ra), 1);
        Ra_slope = p_ra(1);
    else
        Ra_slope = NaN;
    end

    idx_100 = find(rec_duty == 100, 1, 'last');
    if ~isempty(idx_100)
        tau_stall = torque_Nm(idx_100);
        I_stall   = curr_amp(idx_100);
    else
        tau_stall = max(torque_Nm);
        I_stall   = max(curr_amp);
    end
    Ra_stall = V_supply / max(I_stall, eps);
    if ~isfinite(Ra_slope) || Ra_slope <= 0
        Ra_slope = Ra_stall;
    end

    % ประมาณกระแส No-Load (จากค่าที่กรอก หรือจากจุดตัดแกน X ของเส้นตรง Torque-Current)
    if ~isnan(I_noload_in) && I_noload_in >= 0 && I_noload_in < I_stall
        I_noload = I_noload_in;
    else
        I0_intercept = -p_kt(2) / max(Kt_est, eps);
        if isfinite(I0_intercept) && I0_intercept > 0.01 * I_stall && I0_intercept < 0.45 * I_stall
            I_noload = I0_intercept;
        else
            I_noload = max(0.01, 0.10 * I_stall);
        end
    end

    % คำนวณ No-Load Speed และ Ke (ใช้ค่า No-Load RPM จริงถ้ากรอกมา มิฉะนั้นคำนวณจาก Ke = Kt)
    if ~isnan(noload_rpm_in) && noload_rpm_in > 1
        rpm_0   = noload_rpm_in;
        omega_0 = rpm_0 * (2 * pi / 60);
        Ke_est  = max(1e-4, (V_supply - I_noload * Ra_slope) / omega_0);
    else
        Ke_est  = Kt_est; % ในหน่วย SI: Ke (V.s/rad) = Kt (N.m/A)
        omega_0 = max(0, (V_supply - I_noload * Ra_slope) / max(Ke_est, 1e-4));
        rpm_0   = omega_0 * (60 / (2 * pi));
    end

    % สร้าง Motor Characteristic Curves ที่ 12V
    tau_curve   = linspace(0, tau_stall, 200)';
    omega_curve = omega_0 * (1 - tau_curve ./ max(tau_stall, eps));
    rpm_curve   = omega_curve * (60 / (2 * pi));
    I_curve     = I_noload + (I_stall - I_noload) .* (tau_curve ./ max(tau_stall, eps));
    Pin_curve   = V_supply .* I_curve;
    Pout_curve  = tau_curve .* omega_curve;
    eff_curve   = (Pout_curve ./ max(Pin_curve, eps)) * 100.0;
    eff_curve(Pin_curve <= 0 | Pout_curve < 0) = 0;

    [max_eff, idx_eff] = max(eff_curve);
    tau_max_eff = tau_curve(idx_eff);
    rpm_max_eff = rpm_curve(idx_eff);
    cur_max_eff = I_curve(idx_eff);
    max_pout    = max(Pout_curve);
end

%% 9. บันทึกไฟล์ทั้งหมดลงเครื่อง (เหมือนตอนทำ No-Load)
meas_tbl = table((1:n_steps)', rec_duty, V_eff, rec_mass, net_mass_g, force_N, ...
    torque_Nm, torque_mNm, raw_step, curr_amp, curr_median, curr_p95, ...
    'VariableNames', {'Step', 'PWM_Duty_pct', 'V_eff_V', 'Scale_Reading_g', ...
    'Net_Load_g', 'Force_N', 'Torque_Nm', 'Torque_mNm', 'Raw_Signal_Median', ...
    'Current_Steady_A', 'Current_Median_A', 'Current_P95_A'});

const_tbl = table({chosen_source}, L_m, V_supply, m_rest, S_wcs1700, base_val, ...
    Kt_est, R2_kt, Ke_est, Ra_slope, Ra_stall, tau_stall, I_stall, I_noload, ...
    rpm_0, max_pout, max_eff, tau_max_eff, rpm_max_eff, cur_max_eff, ...
    'VariableNames', {'Current_Source', 'Arm_Length_m', 'V_Supply_V', ...
    'Rest_Baseline_g', 'WCS1700_Sens_V_per_A', 'Zero_Baseline_Raw', ...
    'Kt_Nm_per_A', 'R2_Kt', 'Ke_V_per_rads', 'Ra_Slope_Ohm', 'Ra_Stall_Ohm', ...
    'Stall_Torque_Nm', 'Stall_Current_A', 'NoLoad_Current_A', 'NoLoad_RPM', ...
    'Max_Pout_W', 'Max_Efficiency_pct', 'Torque_at_MaxEff_Nm', ...
    'Speed_at_MaxEff_RPM', 'Current_at_MaxEff_A'});

curve_tbl = table(tau_curve, rpm_curve, I_curve, Pin_curve, Pout_curve, eff_curve, ...
    'VariableNames', {'Torque_Nm', 'Speed_RPM', 'Current_A', 'Pin_W', 'Pout_W', 'Efficiency_pct'});

% สร้างตารางข้อมูลดิบ (รวมทุกสัญญาณที่ยาวเท่ากับ t_sig)
raw_tbl = table(t_sig, y_selected, y_amp_raw, y_amp_smooth, ...
    'VariableNames', {'Time_s', 'Selected_Raw_Signal', 'Current_Calibrated_A', 'Current_Smoothed_A'});
for s = 1:n_sigs
    if numel(all_sigs(s).y) == numel(t_sig)
        col_name = matlab.lang.makeValidName(['Sig_' all_sigs(s).name]);
        if ~ismember(col_name, raw_tbl.Properties.VariableNames)
            raw_tbl.(col_name) = all_sigs(s).y;
        end
    end
end

xlsx_file = fullfile(save_dir, [run_name '_Summary.xlsx']);
writetable(meas_tbl,  xlsx_file, 'Sheet', 'Measured_LockedRotor');
writetable(const_tbl, xlsx_file, 'Sheet', 'Motor_Constants');
writetable(curve_tbl, xlsx_file, 'Sheet', 'Characteristic_Curve');
writetable(diag_tbl,  xlsx_file, 'Sheet', 'Signal_Diagnostics');
writetable(meas_tbl,  fullfile(save_dir, [run_name '_Summary.csv']));
writetable(raw_tbl,   fullfile(save_dir, [run_name '_RawSimulink.csv']));

if evalin('base', 'exist(''out'', ''var'')')
    sim_out = evalin('base', 'out');
else
    sim_out = [];
end
save(fullfile(save_dir, [run_name '_Workspace.mat']), ...
    'meas_tbl', 'const_tbl', 'curve_tbl', 'diag_tbl', 'raw_tbl', ...
    'all_sigs', 'sim_out', 'rec_duty', 'rec_mass', 'rec_ton', 'rec_t1', 'rec_t2', ...
    'S_wcs1700', 'chosen_source');

%% 10. พล็อตและบันทึกกราฟความละเอียดสูง (300 DPI PNG + .fig)
set(0, 'DefaultAxesFontName', 'Arial', 'DefaultAxesFontSize', 11);

% --- กราฟที่ 1: Motor Characteristic 4 ช่องสำหรับใส่รายงาน ---
if has_valid_current
    fig1 = figure('Name', 'Exp 1: DC Motor Characteristics at 12V', 'Color', 'w', 'Position', [50, 50, 1260, 820]);
    tlo1 = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tlo1, sprintf('Exp 1: DC Motor Characteristics at 12V (K_t = %.4f N\\cdotm/A, R^2 = %.4f, \\tau_{stall} = %.4f N\\cdotm, \\eta_{max} = %.1f%%)', ...
        Kt_est, R2_kt, tau_stall, max_eff), 'FontSize', 13, 'FontWeight', 'bold');

    % (a) Speed vs Torque ที่ 12V และระดับ PWM ต่างๆ
    nexttile; hold on; grid on; box on;
    plot(tau_curve, rpm_curve, 'b-', 'LineWidth', 2.2, 'DisplayName', '100% PWM (12.0 V)');
    for d_sub = [80, 60, 40]
        frac = d_sub / 100.0;
        plot([0, tau_stall*frac], [rpm_0*frac, 0], '--', 'LineWidth', 1.2, ...
            'DisplayName', sprintf('%d%% PWM (%.1f V)', d_sub, V_supply*frac));
    end
    plot([0, tau_stall], [rpm_0, 0], 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 6, 'HandleVisibility', 'off');
    xlabel('Torque \tau (N\cdotm)', 'FontWeight', 'bold');
    ylabel('Speed (RPM)', 'FontWeight', 'bold');
    title('(a) Speed vs. Torque at Different PWM Voltages', 'FontSize', 12);
    legend('Location', 'northeast', 'Box', 'on');

    % (b) Torque vs Current (Kt Extraction)
    nexttile; hold on; grid on; box on;
    plot(curr_amp, torque_Nm, 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 8, 'DisplayName', 'Measured Data');
    i_fit = linspace(0, max(curr_amp)*1.08, 100);
    plot(i_fit, max(0, polyval(p_kt, i_fit)), 'k--', 'LineWidth', 1.6, ...
        'DisplayName', sprintf('Fit: K_t = %.4f N\\cdotm/A (R^2 = %.4f)', Kt_est, R2_kt));
    xlabel('Armature Current I (A)', 'FontWeight', 'bold');
    ylabel('Torque \tau (N\cdotm)', 'FontWeight', 'bold');
    title('(b) Torque vs. Current (K_t Extraction)', 'FontSize', 12);
    legend('Location', 'northwest', 'Box', 'on');

    % (c) Input & Output Power vs Torque (12V)
    nexttile; hold on; grid on; box on;
    plot(tau_curve, Pin_curve,  'm--', 'LineWidth', 1.8, 'DisplayName', 'Input Power P_{in} (W)');
    plot(tau_curve, Pout_curve, 'g-',  'LineWidth', 2.2, 'DisplayName', 'Output Power P_{out} (W)');
    xlabel('Torque \tau (N\cdotm)', 'FontWeight', 'bold');
    ylabel('Power (W)', 'FontWeight', 'bold');
    title('(c) Input & Mechanical Output Power (12V)', 'FontSize', 12);
    legend('Location', 'northwest', 'Box', 'on');

    % (d) Efficiency vs Torque (12V)
    nexttile; hold on; grid on; box on;
    plot(tau_curve, eff_curve, '-', 'LineWidth', 2.2, 'Color', [0 0.5 0.7], 'DisplayName', 'Efficiency \eta (%)');
    plot(tau_max_eff, max_eff, 'rp', 'MarkerSize', 13, 'MarkerFaceColor', 'r', ...
        'DisplayName', sprintf('Max \\eta = %.1f%% @ %.4f N\\cdotm (%.1f RPM)', max_eff, tau_max_eff, rpm_max_eff));
    xlabel('Torque \tau (N\cdotm)', 'FontWeight', 'bold');
    ylabel('Efficiency \eta (%)', 'FontWeight', 'bold');
    title('(d) Motor Efficiency vs. Torque (12V)', 'FontSize', 12);
    legend('Location', 'best', 'Box', 'on');

    exportgraphics(fig1, fullfile(save_dir, [run_name '_Graphs_4Panel.png']), 'Resolution', 300);
    savefig(fig1,        fullfile(save_dir, [run_name '_Graphs_4Panel.fig']));
end

% --- กราฟที่ 2: Signal Conditioning Verification (Raw Signal vs Calibrated Current) ---
fig2 = figure('Name', 'Signal Conditioning & Current Pulse Check', 'Color', 'w', 'Position', [90, 90, 1100, 620]);
tlo2 = tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo2, sprintf('Current Signal Conditioning Verification (%s)', chosen_source), ...
    'FontSize', 12, 'FontWeight', 'bold', 'Interpreter', 'none');

nexttile; hold on; grid on; box on;
if ~isempty(idx_raw)
    plot(all_sigs(idx_raw).t, all_sigs(idx_raw).y, 'Color', [0.3 0.3 0.3], 'LineWidth', 1.0);
    ylabel(sprintf('Raw Signal (%s)', all_sigs(idx_raw).name), 'FontWeight', 'bold', 'Interpreter', 'none');
else
    plot(t_sig, y_selected, 'Color', [0.3 0.3 0.3], 'LineWidth', 1.0);
    ylabel('Selected Signal (Raw)', 'FontWeight', 'bold');
end
yl_raw = ylim;
for j = 1:n_steps
    patch([rec_t1(j) rec_t2(j) rec_t2(j) rec_t1(j)], [yl_raw(1) yl_raw(1) yl_raw(2) yl_raw(2)], ...
        'r', 'FaceAlpha', 0.12, 'EdgeColor', 'none');
end
xlabel('Time (s)', 'FontWeight', 'bold');
title('(a) Raw Sensor Signal from STM32 (Host Serial Rx)', 'FontSize', 11);

nexttile; hold on; grid on; box on;
plot(t_sig, y_amp_raw,    'Color', [0.75 0.85 1.0], 'LineWidth', 0.8, 'DisplayName', 'Calibrated Current (Raw)');
plot(t_sig, y_amp_smooth, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Smoothed Current (50 ms MA)');
yl_amp = ylim;
for j = 1:n_steps
    patch([rec_t1(j) rec_t2(j) rec_t2(j) rec_t1(j)], [yl_amp(1) yl_amp(1) yl_amp(2) yl_amp(2)], ...
        'r', 'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    text(mean([rec_t1(j) rec_t2(j)]), curr_amp(j), sprintf('%d%%\n%.3f A', rec_duty(j), curr_amp(j)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 9, 'FontWeight', 'bold');
end
xlabel('Time (s)', 'FontWeight', 'bold');
ylabel('Current I (A)', 'FontWeight', 'bold');
title('(b) Conditioned & Zero-Calibrated Current Pulses (Steady-State Trimmed Mean)', 'FontSize', 11);
legend('Location', 'northwest', 'Box', 'on');

exportgraphics(fig2, fullfile(save_dir, [run_name '_SignalConditioning_Check.png']), 'Resolution', 300);
savefig(fig2,        fullfile(save_dir, [run_name '_SignalConditioning_Check.fig']));

%% 11. แสดงผลตารางและเปิดโฟลเดอร์ผลลัพธ์
disp('=== ตารางข้อมูลที่วัดได้จริง (With Load) ===');
disp(meas_tbl);
disp('=== ค่าคงที่มอเตอร์และจุดประสิทธิภาพสูงสุดที่ 12 V ===');
disp(const_tbl);
fprintf('\nบันทึกไฟล์ทั้งหมดลงเครื่องเรียบร้อยแล้วที่:\n%s\n', save_dir);

try
    winopen(save_dir);
catch
end

%% ========================================================================
%  LOCAL HELPER FUNCTIONS (PURE MATLAB - NO EXTRA TOOLBOXES REQUIRED)
%  ========================================================================
function t_now = get_sim_time(mdl_name)
    val = get_param(mdl_name, 'SimulationTime');
    if isnumeric(val)
        t_now = double(val);
    else
        t_now = str2double(val);
    end
end

function [rx_port, path_blks] = trace_to_serial_rx(start_blk)
    rx_port   = NaN;
    path_blks = {};
    curr_blk  = start_blk;
    for hop = 1:10 %#ok<FXUP>
        path_blks{end+1} = curr_blk; %#ok<AGROW>
        try
            pc = get_param(curr_blk, 'PortConnectivity');
        catch
            break;
        end
        if isempty(pc), break; end
        src_h = -1;
        src_p = -1;
        for p = 1:numel(pc)
            if isfield(pc(p), 'SrcBlock') && ~isempty(pc(p).SrcBlock) && pc(p).SrcBlock(1) ~= -1
                cand_h = pc(p).SrcBlock(1);
                try
                    btype = get_param(cand_h, 'BlockType');
                catch
                    btype = '';
                end
                if ~strcmpi(btype, 'Constant')
                    src_h = cand_h;
                    src_p = pc(p).SrcPort(1);
                    break;
                end
            end
        end
        if src_h == -1, break; end
        src_name = getfullname(src_h);
        if contains(lower(src_name), 'serial')
            rx_port = double(src_p) + 1;
            break;
        end
        curr_blk = src_name;
    end
end

function sigs = collect_all_sim_signals(tws_info)
    sigs = struct('name', {}, 't', {}, 'y', {});
    t_default = [];
    has_out   = evalin('base', 'exist(''out'', ''var'')') == 1;

    if has_out
        out_obj = evalin('base', 'out');
        try
            if isprop(out_obj, 'tout') || isfield(out_obj, 'tout')
                t_default = double(out_obj.tout(:));
            end
        catch
        end
        fn = out_obj.who;
        for i = 1:numel(fn)
            nm = fn{i};
            if strcmp(nm, 'tout') || strcmp(nm, 'SimulationMetadata') || strcmp(nm, 'ErrorMessage')
                continue;
            end
            try
                [ts, ys] = unpack_signal_obj(out_obj.(nm), t_default);
                if ~isempty(ys)
                    sigs(end+1) = struct('name', nm, 't', ts, 'y', ys); %#ok<AGROW>
                end
            catch
            end
        end
    end

    % ตรวจสอบตัวแปรใน Base Workspace ด้วย (กรณีไม่ได้ใช้ SingleSimulationOutput)
    if isempty(t_default) && evalin('base', 'exist(''tout'', ''var'')') == 1
        t_default = double(evalin('base', 'tout(:)'));
    end
    for b = 1:numel(tws_info)
        nm = tws_info(b).var;
        if ~isempty(sigs) && any(strcmp({sigs.name}, nm)), continue; end
        if evalin('base', sprintf('exist(''%s'', ''var'')', nm)) == 1
            try
                obj = evalin('base', nm);
                [ts, ys] = unpack_signal_obj(obj, t_default);
                if ~isempty(ys)
                    sigs(end+1) = struct('name', nm, 't', ts, 'y', ys); %#ok<AGROW>
                end
            catch
            end
        end
    end
end

function [t_out, y_out] = unpack_signal_obj(obj, t_default)
    t_out = [];
    y_out = [];
    if isa(obj, 'timeseries')
        t_out = double(obj.Time(:));
        d     = double(squeeze(obj.Data));
        y_out = d(:, 1);
    elseif isa(obj, 'timetable')
        t_out = seconds(obj.Properties.RowTimes(:));
        d     = double(obj{:, 1});
        y_out = d(:);
    elseif isstruct(obj) && isfield(obj, 'signals')
        d     = double(squeeze(obj.signals.values));
        y_out = d(:, 1);
        if isfield(obj, 'time') && ~isempty(obj.time)
            t_out = double(obj.time(:));
        elseif numel(t_default) == numel(y_out)
            t_out = t_default;
        else
            t_out = (0:numel(y_out)-1)';
        end
    elseif isnumeric(obj) && ~isscalar(obj)
        d     = double(squeeze(obj));
        y_out = d(:, 1);
        if numel(t_default) == numel(y_out)
            t_out = t_default;
        else
            t_out = (0:numel(y_out)-1)';
        end
    end
    n_min = min(numel(t_out), numel(y_out));
    t_out = t_out(1:n_min);
    y_out = y_out(1:n_min);
end

function val = robust_trim_mean(x, trim_pct)
    x = x(isfinite(x));
    if isempty(x), val = NaN; return; end
    x = sort(x(:));
    n = numel(x);
    k = floor(n * (trim_pct / 100.0));
    if 2 * k >= n
        val = median(x);
    else
        val = mean(x(k+1 : n-k));
    end
end

function val = simple_percentile(x, p)
    x = x(isfinite(x));
    if isempty(x), val = NaN; return; end
    x = sort(x(:));
    idx = 1 + (numel(x) - 1) * (p / 100.0);
    lo  = floor(idx);
    hi  = ceil(idx);
    if lo == hi
        val = x(lo);
    else
        val = x(lo) + (idx - lo) * (x(hi) - x(lo));
    end
end

function restore_gain_dt(orig_gain_dt)
    for g = 1:numel(orig_gain_dt)
        try
            set_param(orig_gain_dt(g).blk, 'ParamDataTypeStr', orig_gain_dt(g).paramDT);
            set_param(orig_gain_dt(g).blk, 'OutDataTypeStr', orig_gain_dt(g).outDT);
        catch
        end
    end
end

function safe_cleanup(mdl_name, duty_path, freq_path, orig_gain_dt)
    try
        set_param(duty_path, 'Value', '0');
        set_param(freq_path, 'Value', '2000');
        if strcmp(get_param(mdl_name, 'SimulationStatus'), 'running')
            set_param(mdl_name, 'SimulationCommand', 'update');
            set_param(mdl_name, 'SimulationCommand', 'stop');
        end
    catch
    end
    restore_gain_dt(orig_gain_dt);
end