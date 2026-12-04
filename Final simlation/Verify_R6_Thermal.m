%% ECE 4330 - R6 Verification: PLECS Periodic Steady-State Thermal Analysis
% Save as: Verify_R6_Thermal.m
clear; clc;

% 1. Connect to PLECS Standalone RPC Server
assert(exist('jsonrpc', 'file') == 2, 'Plexim jsonrpc.m not found on MATLAB path.');
proxy = jsonrpc('http://localhost:1080', 'Timeout', 1200);

modelDir = fileparts(mfilename('fullpath'));
modelName = 'Final E-Bike Buck Converter';
modelPath = fullfile(modelDir, [modelName, '.plecs']);
assert(isfile(modelPath), 'PLECS model file not found at: %s', modelPath);

proxy.plecs.load(modelPath);

% 2. Run Steady-State Analysis at 21.0 V (HS worst) and 29.4 V (LS worst), 9 Ohm
Vbat_cases = [21.0, 29.4];
Tj_limit   = 125.0; % 150 °C datasheet Tj,max minus 25 °C project margin

th_results = [];

t_traces  = cell(1, 2);
hs_traces = cell(1, 2);
ls_traces = cell(1, 2);

for k = 1:length(Vbat_cases)
    Vbat_val = Vbat_cases(k);
    fprintf('Running PLECS thermal check (%d/2): Vbat = %.1f V, Rload = 9.0 Ohm...\n', k, Vbat_val);
    drawnow;

    opts = struct();
    opts.SolverOpts.TimeSpan    = 0.18;                    % 7.2 * tau (99.925% settled)
    opts.SolverOpts.OutputTimes = linspace(0, 0.18, 361);  % 361 points only (no RAM crash)
    opts.ModelVars.Vbat         = Vbat_val;
    opts.ModelVars.Rload        = 9.0;
    opts.ModelVars.StepEnable   = 0;
    opts.ModelVars.Cth_val      = 0.2e-3;                  % 1000x faster settling; same steady-state Tj

    out = proxy.plecs.simulate(modelName, opts);
    save(fullfile(modelDir, 'raw', sprintf('Raw_R6_Thermal_%02d.mat', k)), 'out', 'opts', '-v7.3');

    % Matrix Dimension Check
    t = out.Time(:);
    Y = out.Values;

   % Replace the old 7-column check with:
    if size(Y, 2) == numel(t) && size(Y, 1) >= 16
        Y = Y.';
    end
    assert(size(Y, 1) == numel(t) && size(Y, 2) >= 16, ...
        'Expected at least 16 PLECS signals; got [%d x %d].', size(Y,1), size(Y,2));

    tailIdx = t >= 0.15;
    th_results(k).TailDelta_HS_C = max(Y(tailIdx,6)) - min(Y(tailIdx,6));
    th_results(k).TailDelta_LS_C = max(Y(tailIdx,7)) - min(Y(tailIdx,7));
    th_results(k).TailDelta_L_C  = max(Y(tailIdx,16)) - min(Y(tailIdx,16));
    Tj_HS_sim = Y(end, 6); % Port 6: ThmGHS
    Tj_LS_sim = Y(end, 7); % Port 7: ThmGLS

    T_Cin_sim  = Y(end, 14); % Port 14: Input cap core temp (expected ~51.43 C at 29.4 V / 9 Ohm)
    T_Cout_sim = Y(end, 15); % Port 15: Output cap core temp (expected ~50.01 C at 29.4 V)

    T_L_sim = Y(end, 16); % Port 16: Inductor winding/core temp (expected ~55.5-55.6 C)

    th_results(k).T_L_sim_C   = T_L_sim;
    th_results(k).Margin_L_C  = 125.0 - T_L_sim;
    th_results(k).Pass_L_125C = (T_L_sim <= 125.0);
    
    th_results(k).T_Cin_sim_C     = T_Cin_sim;
    th_results(k).Margin_Cin_C    = 125.0 - T_Cin_sim;
    th_results(k).T_Cout_sim_C    = T_Cout_sim;
    th_results(k).Margin_Cout_C   = 125.0 - T_Cout_sim;
    th_results(k).Pass_Caps_125C  = (T_Cin_sim <= 125.0) && (T_Cout_sim <= 125.0);

    t_traces{k}  = t * 1000; % Equivalent time in seconds at Cth = 0.2 J/K (1000x scaling)
    hs_traces{k} = Y(:, 6);
    ls_traces{k} = Y(:, 7);

    th_results(k).Vbat_V       = Vbat_val;
    th_results(k).Rload_Ohm    = 9.0;
    th_results(k).Method       = "PLECS Thermal Transient (Cth scaled 1000x)";
    th_results(k).Tj_HS_sim_C  = Tj_HS_sim;
    th_results(k).Margin_HS_C  = Tj_limit - Tj_HS_sim;
    th_results(k).Tj_LS_sim_C  = Tj_LS_sim;
    th_results(k).Margin_LS_C  = Tj_limit - Tj_LS_sim;
    th_results(k).Pass_R6_125C = (Tj_HS_sim <= Tj_limit) && (Tj_LS_sim <= Tj_limit);
end

T_R6 = struct2table(th_results);
disp(T_R6);

csvFile = fullfile(modelDir, 'R6_Thermal_Results.csv');
writetable(T_R6, csvFile);

% 3. Export Thermal Evolution Figure (replaces PLECS Fig. 3)
figTh = figure('Units', 'inches', 'Position', [1, 1, 7.2, 5.2], 'Color', 'w');

% Top panel: High-Side MOSFET
ax1 = axes(figTh, 'Units', 'normalized', 'Position', [0.11, 0.57, 0.84, 0.34]);
plot(ax1, t_traces{1}, hs_traces{1}, 'b', 'LineWidth', 1.5);
ylabel(ax1, 'HS T_j (\circC)', 'FontSize', 11);
title(ax1, sprintf('High-Side MOSFET at 21.0 V, 9 \\Omega (Steady T_j = %.2f \\circC, Margin = %.2f \\circC)', ...
      T_R6.Tj_HS_sim_C(1), T_R6.Margin_HS_C(1)), 'FontSize', 10.5);
grid(ax1, 'on');
xlim(ax1, [0 180]);
ylim(ax1, [50, 61.5]);
set(ax1, 'FontSize', 10);

% Bottom panel: Low-Side MOSFET
ax2 = axes(figTh, 'Units', 'normalized', 'Position', [0.11, 0.12, 0.84, 0.34]);
plot(ax2, t_traces{2}, ls_traces{2}, 'r', 'LineWidth', 1.5);
xlabel(ax2, 'Equivalent Time at C_{\theta} = 0.2 J/K (s)', 'FontSize', 11);
ylabel(ax2, 'LS T_j (\circC)', 'FontSize', 11);
title(ax2, sprintf('Low-Side MOSFET at 29.4 V, 9 \\Omega (Steady T_j = %.2f \\circC, Margin = %.2f \\circC)', ...
      T_R6.Tj_LS_sim_C(2), T_R6.Margin_LS_C(2)), 'FontSize', 10.5);
grid(ax2, 'on');
xlim(ax2, [0 180]);
ylim(ax2, [50, 57.5]);
set(ax2, 'FontSize', 10);

% Export exact canvas size (prevents title/label clipping)
set(figTh, 'PaperUnits', 'inches', 'PaperSize', [7.2, 5.2], 'PaperPosition', [0, 0, 7.2, 5.2]);
print(figTh, fullfile(modelDir, 'Fig3_R6_Thermal.pdf'), '-dpdf', '-vector');
fprintf('Saved thermal figure to: %s\n', fullfile(modelDir, 'Fig3_R6_Thermal.pdf'));
fprintf('Saved R6 CSV to: %s\n', csvFile);