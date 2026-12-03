%% ECE 4330 - R6 Verification: PLECS Periodic Steady-State Thermal Analysis
% Save as: Verify_R6_Thermal.m
clear; clc;

% 1. Connect to PLECS Standalone RPC Server
assert(exist('jsonrpc', 'file') == 2, 'Plexim jsonrpc.m not found on MATLAB path.');
proxy = jsonrpc('http://localhost:1080', 'Timeout', 600);

modelDir  = 'C:\Users\kline\OneDrive\Documents\GitHub\ECE4330DesignProject\PLECS simulations';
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

    % Matrix Dimension Check
    t = out.Time(:);
    Y = out.Values;
    if isequal(size(Y), [7, numel(t)])
        Y = Y.';
    end
    assert(isequal(size(Y), [numel(t), 7]), ...
        'Expected 7 PLECS signals and 1 row per time sample; got [%d x %d].', size(Y,1), size(Y,2));

    Tj_HS_sim = Y(end, 6); % Port 6: ThmGHS
    Tj_LS_sim = Y(end, 7); % Port 7: ThmGLS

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
figTh = figure('Position', [100, 100, 650, 420], 'Color', 'w');

subplot(2,1,1);
plot(t_traces{1}, hs_traces{1}, 'b', 'LineWidth', 1.5);
ylabel('HS T_j (\circC)');
title(sprintf('High-Side MOSFET at 21.0 V, 9 \\Omega (Steady T_j = %.2f \\circC, Margin = %.2f \\circC)', ...
      T_R6.Tj_HS_sim_C(1), T_R6.Margin_HS_C(1)));
grid on; xlim([0 180]);

subplot(2,1,2);
plot(t_traces{2}, ls_traces{2}, 'r', 'LineWidth', 1.5);
xlabel('Equivalent Time at C_{\theta} = 0.2 J/K (s)');
ylabel('LS T_j (\circC)');
title(sprintf('Low-Side MOSFET at 29.4 V, 9 \\Omega (Steady T_j = %.2f \\circC, Margin = %.2f \\circC)', ...
      T_R6.Tj_LS_sim_C(2), T_R6.Margin_LS_C(2)));
grid on; xlim([0 180]);

exportgraphics(figTh, fullfile(modelDir, 'Fig3_R6_Thermal.pdf'), 'ContentType', 'vector');
fprintf('Saved thermal figure to: %s\n', fullfile(modelDir, 'Fig3_R6_Thermal.pdf'));

fprintf('Saved R6 CSV to: %s\n', csvFile);