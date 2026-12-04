%% ECE 4330 - R4 Verification: 24 V Load Step (72 Ohm <-> 9 Ohm)
% Save as: Verify_R4_LoadStep.m
clear; clc;

% 1. Connect to PLECS Standalone RPC Server
assert(exist('jsonrpc', 'file') == 2, 'Plexim jsonrpc.m not found on MATLAB path.');
proxy = jsonrpc('http://localhost:1080', 'Timeout', 1200);

modelDir = fileparts(mfilename('fullpath'));
modelName = 'Final E-Bike Buck Converter';
modelPath = fullfile(modelDir, [modelName, '.plecs']);
assert(isfile(modelPath), 'PLECS model file not found at: %s', modelPath);

proxy.plecs.load(modelPath);

% 2. Run 24 V Load-Step Simulation (0.30 s captures 0.15 s step-up and 0.20 s step-down)
fprintf('Running R4 Load-Step Test: Vbat = 24.0 V, Rload = 72.0 Ohm, StepEnable = 1...\n');
drawnow;

opts.SolverOpts.TimeSpan  = 0.30;
opts.ModelVars.Vbat       = 24.0;
opts.ModelVars.Rload      = 72.0; % Base light load; S1 parallels 72/7 Ohm -> 9 Ohm
opts.ModelVars.StepEnable = 1;    % Enable load-step Pulse Generator

out = simulate_binary(proxy, modelName, opts);
save(fullfile(modelDir, 'raw', 'Raw_R4_LoadStep.mat'), 'out', 'opts', '-v7.3');

% 3. Matrix Dimension Check (1=Vo, 2=iL, 3=Vin, 4=Iin, 5=Io, 6=ThmGHS, 7=ThmGLS)
t = out.Time(:);
Y = out.Values;
% Replace the old 7-column check with:
if size(Y, 2) == numel(t) && size(Y, 1) >= 15
    Y = Y.';
end
assert(size(Y, 1) == numel(t) && size(Y, 2) >= 15, ...
    'Expected at least 15 PLECS signals; got [%d x %d].', size(Y,1), size(Y,2));
Vo = Y(:, 1);
iL = Y(:, 2);
Io = Y(:, 5);

% 4. Extract Settled Values & Transient Extrema (excluding 0-11 ms startup)
% Pre-step settled light load: 0.100 s to 0.145 s
m_pre   = (t >= 0.100) & (t <= 0.145);
Vo_pre  = trapz(t(m_pre), Vo(m_pre)) / (t(find(m_pre,1,'last')) - t(find(m_pre,1,'first')));

% Step-up window (72 -> 9 Ohm at 0.15 s): 0.149 s to 0.199 s
m_up    = (t >= 0.149) & (t <= 0.199);
Vo_min_up = min(Vo(m_up));
iL_pk_up  = max(iL(m_up)); % Also needed for R7 Isat >= 1.25 * Ipk check

% Full-load settled window: 0.170 s to 0.195 s
m_full  = (t >= 0.170) & (t <= 0.195);
Vo_full = trapz(t(m_full), Vo(m_full)) / (t(find(m_full,1,'last')) - t(find(m_full,1,'first')));

% Step-down window (9 -> 72 Ohm at 0.20 s): 0.199 s to 0.250 s
m_dn    = (t >= 0.199) & (t <= 0.250);
Vo_max_dn = max(Vo(m_dn));
iL_min_dn = min(iL(m_dn));

% Post-step settled light load: 0.230 s to 0.295 s
m_post  = (t >= 0.230) & (t <= 0.295);
Vo_post = trapz(t(m_post), Vo(m_post)) / (t(find(m_post,1,'last')) - t(find(m_post,1,'first')));

% 5. Build Summary Table & Export CSV
pass_settled   = all([Vo_pre, Vo_full, Vo_post] >= 16.2) && all([Vo_pre, Vo_full, Vo_post] <= 19.8);
pass_transient = (Vo_min_up >= 16.2) && (Vo_max_dn <= 19.8);

T_R4 = table(24.0, Vo_pre, Vo_min_up, Vo_full, Vo_max_dn, Vo_post, iL_pk_up, iL_min_dn, ...
    pass_settled, pass_transient, ...
    'VariableNames', {'Vbat_V', 'Vo_Settled_Pre_V', 'Vo_Min_StepUp_V', 'Vo_Settled_Full_V', ...
    'Vo_Max_StepDown_V', 'Vo_Settled_Post_V', 'iL_Peak_StepUp_A', 'iL_Min_StepDown_A', ...
    'Pass_R4_Settled', 'Pass_R4_Transient'});
disp(T_R4);

csvFile = fullfile(modelDir, 'R4_LoadStep_Results.csv');
writetable(T_R4, csvFile);
fprintf('Saved R4 CSV to: %s\n', csvFile);

% 6. Export Clean IEEE Figure (0.14 s to 0.22 s, excluding startup)
m_plot = (t >= 0.140) & (t <= 0.220);
t_ms   = t(m_plot) * 1e3;

fig = figure('Position', [100, 100, 650, 420], 'Color', 'w');
subplot(2,1,1);
plot(t_ms, Vo(m_plot), 'b', 'LineWidth', 1.2); hold on;
yline(16.2, '--r', '16.2 V Limit');
yline(19.8, '--r', '19.8 V Limit');
ylabel('Output Voltage V_o (V)');
title('R4: 24 V Load-Step Response (72 \Omega \leftrightarrow 9 \Omega)');
ylim([15.8 20.2]); grid on;

subplot(2,1,2);
plot(t_ms, iL(m_plot), 'Color', [0 0.5 0], 'LineWidth', 1.0); hold on;
plot(t_ms, Io(m_plot), 'k--', 'LineWidth', 1.2);
xlabel('Time (ms)'); ylabel('Current (A)');
legend('Inductor Current i_L', 'Load Current I_o', 'Location', 'best');
grid on;

exportgraphics(fig, fullfile(modelDir, 'Fig4_R4_LoadStep.pdf'), 'ContentType', 'vector');
fprintf('Saved R4 figure to: %s\n', fullfile(modelDir, 'Fig4_R4_LoadStep.pdf'));