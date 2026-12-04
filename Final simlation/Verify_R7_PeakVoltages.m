%% ECE 4330 - R7 Verification: Peak Device Voltages (Startup + Steady-State + Load Step)
clear; clc;

% 1. Connect to PLECS Standalone RPC Server
assert(exist('jsonrpc', 'file') == 2, 'Plexim jsonrpc.m not found on MATLAB path.');
proxy = jsonrpc('http://localhost:1080', 'Timeout', 1200);

modelDir = fileparts(mfilename('fullpath'));
modelName = 'Final E-Bike Buck Converter';
modelPath = fullfile(modelDir, [modelName, '.plecs']);
assert(isfile(modelPath), 'PLECS model file not found at: %s', modelPath);

proxy.plecs.load(modelPath);

% 2. Define All 7 Test Cases (6 Steady-State + 1 Bidirectional 24 V Load Step)
fs = 200e3; Ts = 1 / fs;
cases = {
    '21.0 V / 72 Ohm (Startup + SS)', 21.0, 72.0, 0, 0.05;
    '21.0 V / 9 Ohm (Startup + SS)',  21.0,  9.0, 0, 0.05;
    '24.0 V / 72 Ohm (Startup + SS)', 24.0, 72.0, 0, 0.05;
    '24.0 V / 9 Ohm (Startup + SS)',  24.0,  9.0, 0, 0.05;
    '29.4 V / 72 Ohm (Startup + SS)', 29.4, 72.0, 0, 0.05;
    '29.4 V / 9 Ohm (Startup + SS)',  29.4,  9.0, 0, 0.05;
    '24.0 V Load Step (72 <-> 9 Ohm)',24.0, 72.0, 1, 0.30;
};

res = [];
for k = 1:size(cases, 1)
    label = cases{k, 1};
    fprintf('Running R7 voltage check (%d/7): %s...\n', k, label);
    drawnow;

    opts = struct();
    opts.SolverOpts.TimeSpan = cases{k, 5};
    opts.SolverOpts.MaxStep  = Ts / 50; % 100 ns max step to catch switching/dead-time peaks
    opts.ModelVars.Vbat       = cases{k, 2};
    opts.ModelVars.Rload      = cases{k, 3};
    opts.ModelVars.StepEnable = cases{k, 4};

    out = simulate_binary(proxy, modelName, opts);
    save(fullfile(modelDir, 'raw', sprintf('Raw_R7_Case_%02d.mat', k)), 'out', 'opts', '-v7.3');

    t = out.Time(:);
    Y = out.Values;
    if size(Y, 2) == numel(t) && size(Y, 1) >= 11
        Y = Y.';
    end
    assert(size(Y, 1) == numel(t) && size(Y, 2) >= 11, ...
        'Expected at least 11 PLECS Outports (Ports 8-11 = Vds_HS, Vds_LS, V_Cin, V_Cout).');

    % Extract global maxima over the ENTIRE run (including startup & transients)
    [pk_Vds_HS, i1] = max(Y(:, 8));
    [pk_Vds_LS, i2] = max(Y(:, 9));
    [pk_V_Cin,  i3] = max(Y(:, 10));
    [pk_V_Cout, i4] = max(Y(:, 11));
    [pk_Vo,     ~ ] = max(Y(:, 1));

    res(k).Max_Vin_bus_V = max(Y(:,3));
    res(k).Min_Vin_bus_V = min(Y(:,3));
    res(k).Max_Ibat_A    = max(Y(:,4));
    res(k).Min_Ibat_A    = min(Y(:,4));
    res(k).Max_iL_A      = max(Y(:,2));
    res(k).Min_iL_A      = min(Y(:,2));
    res(k).Case               = string(label);
    res(k).Max_Vds_HS_V       = pk_Vds_HS;
    res(k).t_Vds_HS_ms        = t(i1) * 1e3;
    res(k).Max_Vds_LS_V       = pk_Vds_LS;
    res(k).t_Vds_LS_ms        = t(i2) * 1e3;
    res(k).Max_V_Cin_V        = pk_V_Cin;
    res(k).t_V_Cin_ms         = t(i3) * 1e3;
    res(k).Max_V_Cout_V       = pk_V_Cout;
    res(k).t_V_Cout_ms        = t(i4) * 1e3;
    res(k).Max_Vo_V           = pk_Vo;
    res(k).Pass_FETs_40V      = (pk_Vds_HS <= 40.0) && (pk_Vds_LS <= 40.0);
    res(k).Pass_Caps_42V      = (pk_V_Cin  <= 42.0) && (pk_V_Cout <= 42.0);
end

T_R7 = struct2table(res);
disp(T_R7);

% 3. Identify Overall Worst-Case Operating Point per Device
[maxHS, idxHS] = max(T_R7.Max_Vds_HS_V);
[maxLS, idxLS] = max(T_R7.Max_Vds_LS_V);
[maxCi, idxCi] = max(T_R7.Max_V_Cin_V);
[maxCo, idxCo] = max(T_R7.Max_V_Cout_V);

fprintf('\n=== R7 GLOBAL PEAK VOLTAGE SUMMARY (1.5x Rating Factor) ===\n');
fprintf('HS MOSFET Vds : %.4f V (Limit <= 40.00 V, 60 V rated -> %.2fx) | Case: %s\n', maxHS, 60/maxHS, T_R7.Case(idxHS));
fprintf('LS MOSFET Vds : %.4f V (Limit <= 40.00 V, 60 V rated -> %.2fx) | Case: %s\n', maxLS, 60/maxLS, T_R7.Case(idxLS));
fprintf('Input Cap Cin : %.4f V (Limit <= 42.00 V, 63 V rated -> %.2fx) | Case: %s\n', maxCi, 63/maxCi, T_R7.Case(idxCi));
fprintf('Output Cap Cout: %.4f V (Limit <= 42.00 V, 63 V rated -> %.2fx) | Case: %s\n', maxCo, 63/maxCo, T_R7.Case(idxCo));

csvFile = fullfile(modelDir, 'R7_PeakVoltage_Results.csv');
writetable(T_R7, csvFile);
fprintf('Saved R7 peak-voltage CSV to: %s\n', csvFile);