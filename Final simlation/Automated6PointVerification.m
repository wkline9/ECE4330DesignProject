%% ECE 4330 - Automated 6-Point Buck Converter Verification (R1-R3 & R5 Raw Data)
% Save this file as: Automated6PointVerification.m
clear; clc;

% 1. Verify jsonrpc is on path and connect to PLECS Standalone RPC server
assert(exist('jsonrpc', 'file') == 2, ...
    'Plexim jsonrpc.m not found on MATLAB path. Add Plexim RPC folder first.');
proxy = jsonrpc('http://localhost:1080', 'Timeout', 1200);

% Use unambiguous absolute path to avoid loading duplicate .plecs filenames
modelDir = fileparts(mfilename('fullpath'));
modelName = 'Final E-Bike Buck Converter';
modelPath = fullfile(modelDir, [modelName, '.plecs']);
assert(isfile(modelPath), 'PLECS model file not found at: %s', modelPath);

proxy.plecs.load(modelPath);

% 2. Operating Points & Component Constants
Vbat_vec  = [21.0, 24.0, 29.4];
Rload_vec = [72.0, 9.0]; % 72 Ohm = Light (0.25 A), 9 Ohm = Full (2.0 A)
fs = 200e3;
Ts = 1 / fs;
t_dead = 50e-9;          % 50 ns turn-on delay per leg

% Thermal & Loss Parameters (from Verified BOM & Handoff)
Ta = 50.0;               % Ambient temperature (°C)
Rth_JA_fet = 125.0;      % CSD18537NQ5A min-pad RthJA (K/W)
Rth_L      = 31.81;      % CSBX2212-101M inferred thermal resistance (K/W)
Rds_25     = 13e-3;      % CSD18537NQ5A max RDS(on) at 25°C (Ohm)
Rdc_elec_plecs = 45.54e-3; % Matches R4 in the selected final model
Rdc_25_max = 40.8e-3;    % CSBX2212-101M max DCR at 25°C (Ohm)
alpha_cu   = 0.0038;     % Copper temp coefficient (1/K)
tr_fet     = 4.0e-9;     % Typical rise time (s)
tf_fet     = 3.2e-9;     % Typical fall time (s)
P_gates    = 2 * 14e-9 * 10 * fs; % 56 mW for both gates (MCU & driver Iq excluded)

% Lookup tables from CSD18537NQ5A XML
T_kR_vec   = [25, 50, 75, 100, 125, 150];
kR_vec     = [1.00, 1.17, 1.37, 1.57, 1.77, 1.97];

I_body_vec = [0, 0.001, 0.01, 0.1, 0.25, 0.5, 1, 2, 3, 4, 5];
Vb_25_vec  = [0, 0.56, 0.62, 0.68, 0.71, 0.72, 0.74, 0.77, 0.78, 0.79, 0.80];
Vb_125_vec = [0, 0.33, 0.41, 0.49, 0.52, 0.55, 0.58, 0.61, 0.62, 0.64, 0.65];

% CODACA CSBX2212-101M AC loss curve at 200 kHz, 50°C
diL_codaca = [0.13, 0.23, 0.35, 0.44];
Pac_codaca = [0.52e-3, 1.66e-3, 3.90e-3, 6.20e-3]; % Watts

results = [];

idx = 1;

for v_idx = 1:length(Vbat_vec)
    for r_idx = 1:length(Rload_vec)
        Vbat_val  = Vbat_vec(v_idx);
        Rload_val = Rload_vec(r_idx);

        fprintf('Running point %d/6: Vbat = %.1f V, Rload = %.1f Ohm...\n', idx, Vbat_val, Rload_val);
        drawnow;

        % Exact window boundaries: two adjacent 20-period windows at end of 50 ms run
        t_end = 0.05;
        t_b1  = t_end - 40 * Ts; % Start of Window 1 (49.80 ms)
        t_b2  = t_end - 20 * Ts; % Boundary between Window 1 & Window 2 (49.90 ms)

        % Replace opts.SolverOpts.OutputTimes with MaxStep:
        opts.SolverOpts.TimeSpan   = t_end;
        opts.SolverOpts.MaxStep    = Ts / 50; % 100 ns max step for dense waveform
        opts.ModelVars.Vbat        = Vbat_val;
        opts.ModelVars.Rload       = Rload_val;
        opts.ModelVars.StepEnable  = 0;

        out = proxy.plecs.simulate(modelName, opts);
        save(fullfile(modelDir, 'raw', sprintf('Raw_SixPoint_%02d.mat', idx)), 'out', 'opts', '-v7.3');

        % Matrix Dimension Check
        t = out.Time(:);
        Y = out.Values;
       % Replace the old 7-column check with:
if size(Y, 2) == numel(t) && size(Y, 1) >= 15
    Y = Y.';
end
assert(size(Y, 1) == numel(t) && size(Y, 2) >= 15, ...
    'Expected at least 15 PLECS signals; got [%d x %d].', size(Y,1), size(Y,2));

        % Build exact-boundary Window 1 [t_b1, t_b2] and Window 2 [t_b2, t_end]
        % by inserting interpolated boundary points into the variable-step grid
        idx_prev = (t > t_b1) & (t < t_b2);
        t_prev   = [t_b1; t(idx_prev); t_b2];
        Y_prev   = [interp1(t, Y, t_b1); Y(idx_prev, :); interp1(t, Y, t_b2)];

        idx_curr = (t > t_b2) & (t < t_end);
        t_ss     = [t_b2; t(idx_curr); t_end];
        Y_ss     = [interp1(t, Y, t_b2); Y(idx_curr, :); interp1(t, Y, t_end)];

        dt_prev = t_prev(end) - t_prev(1);
        dt_win  = t_ss(end)   - t_ss(1);

        Vo_prev = Y_prev(:, 1);
        Vo_ss   = Y_ss(:, 1);
        iL_ss   = Y_ss(:, 2);
        Vin_ss  = Y_ss(:, 3);
        Iin_ss  = Y_ss(:, 4);
        Io_ss   = Y_ss(:, 5);

        % Extract capacitor currents over the settled 20-period window
        I_Cin_ss  = Y_ss(:, 12);
        I_Cout_ss = Y_ss(:, 13);
        
        I_Cin_rms  = sqrt(trapz(t_ss, I_Cin_ss.^2)  / dt_win);
        I_Cout_rms = sqrt(trapz(t_ss, I_Cout_ss.^2) / dt_win);
        
        pass_Cap_Irms = (I_Cin_rms <= 1.40) && (I_Cout_rms <= 3.70);

% Add these fields when storing results(idx):
results(idx).I_Cin_rms_A   = I_Cin_rms;
results(idx).I_Cout_rms_A  = I_Cout_rms;
results(idx).Pass_Cap_Irms = pass_Cap_Irms;

        % Compare two adjacent 20-period windows to verify steady-state settling
        Vo_avg_prev = trapz(t_prev, Vo_prev) / dt_prev;
        Vo_avg      = trapz(t_ss, Vo_ss)     / dt_win;
        settle_diff_mV = abs(Vo_avg - Vo_avg_prev) * 1e3;
        assert(settle_diff_mV < 1.0, ...
            'Output not settled at Vbat=%.1f V, Rload=%.1f Ohm (drift = %.3f mV).', ...
            Vbat_val, Rload_val, settle_diff_mV);

        % 4. Electrical Metrics (R1 - R3)
        Vo_vpp  = max(Vo_ss) - min(Vo_ss);
        iL_avg  = trapz(t_ss, iL_ss) / dt_win;
        iL_min  = min(iL_ss);
        iL_max  = max(iL_ss);
        iL_vpp  = iL_max - iL_min;
        iL_rms  = sqrt(trapz(t_ss, iL_ss.^2) / dt_win);

        % Conduction mode classification (distinguishing positive CCM vs synchronous reversal/DCM)
        zero_dwell_frac = sum(abs(iL_ss) < 1e-4) / numel(iL_ss);
        if iL_min > 0
            mode = "CCM (positive)";
        elseif zero_dwell_frac > 0.02
            mode = "DCM";
        else
            mode = "CCM (sync reversal)";
        end

        % 5. Power-Balance Boundaries (R5)
        Vin_avg  = trapz(t_ss, Vin_ss) / dt_win;
        Iin_avg  = trapz(t_ss, Iin_ss) / dt_win;
        Pout_avg = trapz(t_ss, Vo_ss .* Io_ss) / dt_win;

        % Boundary A: Converter bus (downstream of 50 mOhm battery resistor)
        Pin_bus_W   = trapz(t_ss, Vin_ss .* Iin_ss) / dt_win;
        Eff_bus_raw = (Pout_avg / Pin_bus_W) * 100;

        % Boundary B: Battery terminals (upstream of 50 mOhm battery resistor)
        Pin_bat_W   = Vbat_val * Iin_avg;
        Eff_bat_raw = (Pout_avg / Pin_bat_W) * 100;

        % Boundary C: Corrected Battery-Side Efficiency (replacing overlapping 16 mOhm FET
        % electrical loss with iterative thermal FET losses + 56 mW gates + CODACA AC loss)
        D_cmd   = 18.0 / Vin_avg;
        D_HS    = max(0, D_cmd - t_dead * fs);
        D_LS    = max(0, (1 - D_cmd) - t_dead * fs);
        Irms_HS = iL_rms * sqrt(D_HS);
        Irms_LS = iL_rms * sqrt(D_LS);

        % High-Side MOSFET iterative thermal loss
        P_sw_HS = 0.5 * Vin_avg * fs * (iL_min * tr_fet + iL_max * tf_fet);
        Tj_HS = Ta;
        for iter = 1:50
            kR = interp1(T_kR_vec, kR_vec, Tj_HS, 'linear', 'extrap');
            P_cond_HS = (Irms_HS^2) * (Rds_25 * kR);
            Tj_HS_new = Ta + (P_cond_HS + P_sw_HS) * Rth_JA_fet;
            if abs(Tj_HS_new - Tj_HS) < 0.01, Tj_HS = Tj_HS_new; break; end
            Tj_HS = Tj_HS_new;
        end
        P_tot_HS = P_cond_HS + P_sw_HS;

        % Low-Side MOSFET iterative thermal loss (channel + dead-time body diode)
        Tj_LS = Ta;
        for iter = 1:50
            kR = interp1(T_kR_vec, kR_vec, Tj_LS, 'linear', 'extrap');
            P_cond_LS = (Irms_LS^2) * (Rds_25 * kR);
            Vb25  = interp1(I_body_vec, Vb_25_vec,  abs(iL_avg), 'linear', 'extrap');
            Vb125 = interp1(I_body_vec, Vb_125_vec, abs(iL_avg), 'linear', 'extrap');
            Vb_T  = Vb25 + (Vb125 - Vb25) * ((Tj_LS - 25) / 100);
            P_dt_LS = Vb_T * abs(iL_avg) * (2 * t_dead * fs);
            Tj_LS_new = Ta + (P_cond_LS + P_dt_LS) * Rth_JA_fet;
            if abs(Tj_LS_new - Tj_LS) < 0.01, Tj_LS = Tj_LS_new; break; end
            Tj_LS = Tj_LS_new;
        end
        P_tot_LS = P_cond_LS + P_dt_LS;

        % Inductor thermal & AC loss (adjusting 45.54 mOhm PLECS DCR to hot datasheet DCR + Pac)
        P_ac_L = interp1(diL_codaca, Pac_codaca, iL_vpp, 'linear', 'extrap');
        T_L = Ta;
        for iter = 1:50
            Rdc_T = Rdc_25_max * (1 + alpha_cu * (T_L - 25));
            P_cu_L = (iL_rms^2) * Rdc_T;
            T_L_new = Ta + (P_cu_L + P_ac_L) * Rth_L;
            if abs(T_L_new - T_L) < 0.01, T_L = T_L_new; break; end
            T_L = T_L_new;
        end

        % Non-overlapping incremental losses added to battery-side PLECS power balance:
        % (1) Thermal FET losses minus electrical 16 mOhm FET conduction already in PLECS
        P_fet_elec_plecs = (Irms_HS^2 + Irms_LS^2) * 0.016;
        dP_fet = (P_tot_HS + P_tot_LS) - P_fet_elec_plecs;
        % (2) Hot inductor loss minus 45.54 mOhm DCR already in PLECS
        dP_ind = (P_cu_L + P_ac_L) - (iL_rms^2 * Rdc_elec_plecs);
        % (3) 56 mW gate drive charge (MCU & driver internal Iq excluded per scope)
        Pin_bat_corr_W = Pin_bat_W + dP_fet + dP_ind + P_gates;
        Eff_bat_corr   = (Pout_avg / Pin_bat_corr_W) * 100;

        % Pass/Fail checks against R1-R3
        pass_R1 = (Vo_avg >= 17.10) && (Vo_avg <= 18.90);
        pass_R2 = (Vo_vpp * 1e3) <= 180.0;
        pass_R3 = iL_vpp <= 0.60;

        % Store results
        results(idx).Rdc_elec_Ohm    = Rdc_elec_plecs;
        results(idx).AvgPeriods      = 20;
        results(idx).AvgStart_s      = t_b2;
        results(idx).AvgEnd_s        = t_end;
        results(idx).P_HS_channel_W  = P_cond_HS;
        results(idx).P_HS_overlap_W  = P_sw_HS;
        results(idx).P_LS_channel_W  = P_cond_LS;
        results(idx).P_LS_deadtime_W = P_dt_LS;
        results(idx).P_L_copper_W    = P_cu_L;
        results(idx).P_L_AC_W        = P_ac_L;
        results(idx).P_FET_e_W       = P_fet_elec_plecs;
        results(idx).P_FET_delta_W   = dP_fet;
        results(idx).P_L_delta_W     = dP_ind;
        results(idx).P_gate_W        = P_gates;
        results(idx).Pin_bat_corr_W  = Pin_bat_corr_W;
        results(idx).P_Cin_ESR_W     = I_Cin_rms^2 * 0.030;
        results(idx).P_Cout_ESR_W    = I_Cout_rms^2 * 0.013;
        results(idx).Vbat_V         = Vbat_val;
        results(idx).Rload_Ohm      = Rload_val;
        results(idx).Vo_avg_V       = Vo_avg;
        results(idx).SettleDrift_mV = settle_diff_mV;
        results(idx).Vo_vpp_mV      = Vo_vpp * 1e3;
        results(idx).iL_avg_A       = iL_avg;
        results(idx).iL_min_A       = iL_min;
        results(idx).iL_max_A       = iL_max;
        results(idx).iL_vpp_A       = iL_vpp;
        results(idx).iL_rms_A       = iL_rms;
        results(idx).Mode           = mode;
        results(idx).Pout_W         = Pout_avg;
        results(idx).Pin_bus_W      = Pin_bus_W;
        results(idx).Eff_bus_raw_pct= Eff_bus_raw;
        results(idx).Pin_bat_W      = Pin_bat_W;
        results(idx).Eff_bat_raw_pct= Eff_bat_raw;
        results(idx).Eff_bat_corr_pct= Eff_bat_corr;
        results(idx).Tj_HS_calc_C   = Tj_HS;
        results(idx).Tj_LS_calc_C   = Tj_LS;
        results(idx).T_L_calc_C     = T_L;
        results(idx).Pass_R1_R3     = pass_R1 && pass_R2 && pass_R3;

        % Save 29.4 V / 9 Ohm steady-state waveforms (last 5 cycles = 25 us) for Figs. 5 & 6
        if abs(Vbat_val - 29.4) < 1e-3 && abs(Rload_val - 9.0) < 1e-3
            m5 = (t_ss >= (t_ss(end) - 5 * Ts));
            plt29.t_us   = (t_ss(m5) - t_ss(find(m5, 1, 'first'))) * 1e6;
            plt29.Vo     = Vo_ss(m5);
            plt29.iL     = iL_ss(m5);
            plt29.Vo_vpp = Vo_vpp * 1e3; % mVpp
            plt29.iL_vpp = iL_vpp;       % App
            plt29.iL_pk  = iL_max;       % A
        end

        % Save 24.0 V / 9 Ohm loss components (in mW) for Loss Breakdown bar chart
        if abs(Vbat_val - 24.0) < 1e-3 && abs(Rload_val - 9.0) < 1e-3
            P_bat_mW = (Pin_bat_W - Pin_bus_W) * 1e3;
            P_cap_mW = ((Pin_bus_W - Pout_avg) - P_fet_elec_plecs - (iL_rms^2 * Rdc_elec_plecs)) * 1e3;
            loss24_mW = [P_tot_HS*1e3, P_tot_LS*1e3, (P_cu_L + P_ac_L)*1e3, ...
                         P_bat_mW, P_cap_mW, P_gates*1e3];
            eff24_full = Eff_bat_corr;
        end

        idx = idx + 1;
    end
end

T_results = struct2table(results);
disp(T_results);

% 6. Print Acceptance Limits Summary & Export CSV for Repository
fprintf('\n=== ACCEPTANCE LIMITS SUMMARY (R1 - R3) ===\n');
fprintf('R1 Output Voltage [17.10 - 18.90 V]: Measured %.3f V to %.3f V\n', ...
    min(T_results.Vo_avg_V), max(T_results.Vo_avg_V));
fprintf('R2 Output Ripple  [<= 180.0 mVpp]  : Max measured = %.3f mVpp\n', ...
    max(T_results.Vo_vpp_mV));
fprintf('R3 Inductor Ripple[<= 0.600 App]   : Max measured = %.4f App\n', ...
    max(T_results.iL_vpp_A));

csvFile = fullfile(modelDir, 'SixPointVerification_Results.csv');
writetable(T_results, csvFile);

% 7. Export Steady-State Ripple Plot (29.4 V, 9 Ohm - replaces PLECS Figs. 5 & 6)
figSS = figure('Units', 'inches', 'Position', [1, 1, 7.2, 5.2], 'Color', 'w');
tl = tiledlayout(figSS, 2, 1, 'Padding', 'loose', 'TileSpacing', 'compact');

% Panel 1: Output Voltage Ripple
nexttile(tl);
plot(plt29.t_us, plt29.Vo, 'b', 'LineWidth', 1.4);
ylabel('Output Voltage v_o (V)', 'FontSize', 11);
title(sprintf('Steady-State Output Ripple at 29.4 V, 9 \\Omega (\\Deltav_o = %.2f mV_{pp})', ...
      plt29.Vo_vpp), 'FontSize', 11);
grid on;
xlim([0 25]);
ylim([min(plt29.Vo) - 0.0004, max(plt29.Vo) + 0.0004]); % Slight vertical headroom
set(gca, 'FontSize', 10);

% Panel 2: Inductor Current Ripple
nexttile(tl);
plot(plt29.t_us, plt29.iL, 'Color', [0, 0.5, 0], 'LineWidth', 1.4);
xlabel('Time (\mus)', 'FontSize', 11);
ylabel('Inductor Current i_L (A)', 'FontSize', 11);
title(sprintf('Steady-State Inductor Current (\\Deltai_L = %.3f A_{pp}, I_{pk} = %.2f A)', ...
      plt29.iL_vpp, plt29.iL_pk), 'FontSize', 11);
grid on;
xlim([0 25]);
set(gca, 'FontSize', 10);

% Export exact canvas size (prevents exportgraphics auto-cropping)
set(figSS, 'PaperUnits', 'inches', 'PaperSize', [7.2, 5.2], 'PaperPosition', [0, 0, 7.2, 5.2]);
print(figSS, fullfile(modelDir, 'Fig5_6_SteadyState_29V4_9Ohm.pdf'), '-dpdf', '-vector');

% 8. Export Loss Breakdown Bar Chart (24.0 V, 9 Ohm)
figLoss = figure('Units', 'inches', 'Position', [1, 1, 7.0, 4.6], 'Color', 'w');
ax = axes(figLoss, 'Units', 'normalized', 'Position', [0.12, 0.24, 0.83, 0.65]);

loss_cats = categorical({'HS FET', 'LS FET', 'Inductor', 'Battery 50 m\Omega', 'Cap ESR + residual', 'Gate Charge'});
loss_cats = reordercats(loss_cats, {'HS FET', 'LS FET', 'Inductor', 'Battery 50 m\Omega', 'Cap ESR + residual', 'Gate Charge'});

b = bar(ax, loss_cats, loss24_mW, 0.55, 'FaceColor', [0.15, 0.45, 0.72]);
ylabel(ax, 'Power Loss (mW)', 'FontSize', 11);
title(ax, sprintf('Component Loss Breakdown at 24.0 V, 9 \\Omega (Total = %.1f mW, \\eta = %.2f%%)', ...
      sum(loss24_mW), eff24_full), 'FontSize', 11);
grid(ax, 'on');
ylim(ax, [0, max(loss24_mW) * 1.18]);
xtickangle(ax, 30); % Slightly shallower angle keeps labels compact
set(ax, 'FontSize', 10);

% Add numeric labels above each bar
xtips = b.XEndPoints;
ytips = b.YEndPoints;
labels = string(round(loss24_mW, 1));
text(ax, xtips, ytips, labels, 'HorizontalAlignment', 'center', ...
     'VerticalAlignment', 'bottom', 'FontSize', 10);

% Export exact canvas size
set(figLoss, 'PaperUnits', 'inches', 'PaperSize', [7.0, 4.6], 'PaperPosition', [0, 0, 7.0, 4.6]);
print(figLoss, fullfile(modelDir, 'Fig2_LossBreakdown_24V_9Ohm.pdf'), '-dpdf', '-vector');
fprintf('Saved steady-state ripple and loss breakdown PDFs to: %s\n', modelDir);
fprintf('Saved verification CSV to: %s\n', csvFile);