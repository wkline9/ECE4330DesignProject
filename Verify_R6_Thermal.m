%% ECE 4330 - R6 Verification: PLECS Periodic Steady-State Thermal Analysis
% Save as: Verify_R6_Thermal.m
clear; clc;

% 1. Connect to PLECS Standalone RPC Server
assert(exist('jsonrpc', 'file') == 2, 'Plexim jsonrpc.m not found on MATLAB path.');
proxy = jsonrpc('http://localhost:1080', 'Timeout', 600);

modelDir  = 'C:\Users\kline\OneDrive\Documents\Plexim\PLECS 5.0 (64 bit)'; % <-- Update if needed
modelName = '7. PWM resistance change with thermal';
modelPath = fullfile(modelDir, [modelName, '.plecs']);
assert(isfile(modelPath), 'PLECS model file not found at: %s', modelPath);

proxy.plecs.load(modelPath);

% 2. Run Steady-State Analysis at 21.0 V (HS worst) and 29.4 V (LS worst), 9 Ohm
Vbat_cases = [21.0, 29.4];
Tj_limit   = 125.0; % 150 °C datasheet Tj,max minus 25 °C project margin

th_results = [];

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
fprintf('Saved R6 CSV to: %s\n', csvFile);