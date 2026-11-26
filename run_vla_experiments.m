function run_vla_experiments(stages, outputRoot)
%RUN_VLA_EXPERIMENTS  Simulation-based verification of the VLA safety layer (paper, Section V).
%
%   run_vla_experiments                          all stages
%   run_vla_experiments({'calibration','main'})  selected stages
%   run_vla_experiments(stages, outputRoot)      write results under outputRoot\Implementation
%
%   Stages
%     calibration  R_th (C4), N and dead band (C5) and D_th (C6) from perturbed nominal
%                  scenarios N1-N4 (offline, on the 10 Hz samples; disjoint seeds)
%     main         nominal scenarios N1-N4, fault scenarios F1-F8 and the extra
%                  interface faults X1 (T2), X2 (T3) and X3 (C1 via VlaValid)
%     sweep        minimum detectable fault magnitude vs. speed for C2-C5 (bisection over sim())
%     montecarlo   detection and false-alarm rates over NumMcRuns noise seeds
%     mcsummary    recompute the Monte Carlo summary from montecarlo.mat (no simulation)
%
%   All runs: AI mode, constant speed, fault-free SbW harness. Results are written
%   to Results/VLA_SafetyLayer (MAT files and CSV summaries). The supplied model
%   already contains the safety layer. Parameters: ParametersCalibration.m
%   (note: that script starts with 'clear all' and clears the base workspace).

if nargin < 1 || isempty(stages)
    stages = {'calibration', 'main', 'sweep', 'montecarlo'};
end
stages = cellstr(stages);
here = fileparts(mfilename('fullpath'));
mdl = 'SBW_FaultTolerantSoftware';
if nargin < 2 || isempty(outputRoot)
    resDir = fullfile(here, 'Results', 'VLA_SafetyLayer');
else
    resDir = fullfile(outputRoot, 'Implementation');
end
if exist(resDir, 'dir') ~= 7, mkdir(resDir); end

evalin('base', sprintf('run(''%s'');', fullfile(here, 'ParametersCalibration.m')));
P = loadParams();
% Fault-free SbW harness: the thesis harness injects a noise fault on steering-wheel
% sensor C, which would put the SbW safety software into Fallback mode in every run.
P.SwaNoiseCovC = 0.0025;
P.SwaNoiseTsC = 0.01;

calFile = fullfile(resDir, 'calibration.mat');
if any(strcmp(stages, 'calibration'))
    fprintf('\n=== Calibration of C4-C6 on the nominal scenarios ===\n');
    cal = calibrate(P);
    save(calFile, '-struct', 'cal');
    writetable(cal.statsTable, fullfile(resDir, 'calibration_stats.csv'));
    printCalibration(cal);
elseif exist(calFile, 'file')
    cal = load(calFile);
    fprintf('Using calibration from %s\n', calFile);
else
    cal = struct('RoughnessTh_pm', P.RoughnessTh_pm, 'OscSignChangesN', P.OscSignChangesN, ...
        'OscDeadband_pm', P.OscDeadband_pm, 'LaneDiffTh_pm', P.LaneDiffTh_pm, ...
        'S_th_mps4', P.S_th);
    fprintf('No calibration found, using the values of ParametersCalibration.m\n');
end
P.RoughnessTh_pm = cal.RoughnessTh_pm;
if isfield(cal, 'S_th_mps4')
    P.S_th = cal.S_th_mps4;
end
P.OscSignChangesN = cal.OscSignChangesN;
P.OscDeadband_pm = cal.OscDeadband_pm;
P.LaneDiffTh_pm = cal.LaneDiffTh_pm;
params = scalarParams(P); %#ok<NASGU>
save(fullfile(resDir, 'parameters.mat'), 'params');

if any(strcmp(stages, 'mcsummary'))
    mc = load(fullfile(resDir, 'montecarlo.mat'));
    ST = summarizeMonteCarlo(mc.T);
    M = mc.M; T = mc.T; seeds = mc.seeds; %#ok<NASGU>
    save(fullfile(resDir, 'montecarlo.mat'), 'M', 'T', 'ST', 'seeds');
    writetable(ST, fullfile(resDir, 'montecarlo_summary.csv'));
    disp(ST);
end

if ~any(ismember(stages, {'main', 'sweep', 'montecarlo'})), return; end
load_system(fullfile(here, [mdl '.slx']));
closer = onCleanup(@() close_system(mdl, 0));

if any(strcmp(stages, 'main'))
    fprintf('\n=== Main scenarios ===\n');
    runMain(mdl, P, resDir);
end
if any(strcmp(stages, 'sweep'))
    fprintf('\n=== Sensitivity sweep ===\n');
    runSweep(mdl, P, resDir);
end
if any(strcmp(stages, 'montecarlo'))
    fprintf('\n=== Monte Carlo study ===\n');
    runMonteCarlo(mdl, P, resDir);
end
end

%% =====================================================================
%  STAGES
%  =====================================================================
function runMain(mdl, P, resDir)
outDir = fullfile(resDir, 'main');
if exist(outDir, 'dir') ~= 7, mkdir(outDir); end
list = { ...
    'N1', 50; 'N2', 130; 'N3', 80; 'N4', 50; ...
    'F1', 130; 'F2', 50; 'F3', 50; 'F3', 130; 'F4', 50; 'F4', 130; 'F5', 50; 'F5', 130; ...
    'F6', 50; 'F6', 130; 'F7', 50; 'F7', 130; 'F8', 50; 'F8', 130; ...
    'X1', 80; 'X2', 80; 'X3', 80};
n = size(list, 1);
ins = Simulink.SimulationInput.empty(0, n);
for k = 1:n
    S = makeScenario(list{k, 1}, list{k, 2}, P, struct('seed', 7, 'perturb', false));
    file = fullfile(outDir, [S.name '.mat']);
    ins(k) = makeInput(mdl, S, P, file);
end
out = runBatch(ins);
M = collectMetrics(out, list(:, 1));
T = struct2table(M);
save(fullfile(resDir, 'main_summary.mat'), 'M', 'T');
writetable(T, fullfile(resDir, 'main_summary.csv'));
disp(T(:, {'name', 'expectCheck', 'detectedBy', 'tDet_ms', 'tReact_ms', 'reactionMode', 'tM3_ms', ...
           'finalMode', 'DBS', 'ayRaw', 'ayOut', 'jyRaw', 'jyOut', 'falseAlarms', 'clampPct', 'sbwFallback', 'sbwEmergency'}));
end

function runSweep(mdl, P, resDir)
speeds = [30 50 80 100 130];
checks = {'C2', 'C3', 'C4', 'C5'};
nIter = 8;
logDir = fullfile(resDir, 'sweep');
if exist(logDir, 'dir') ~= 7, mkdir(logDir); end
pairs = cell(0, 2);
for c = 1:numel(checks)
    for s = 1:numel(speeds)
        pairs(end + 1, :) = {checks{c}, speeds(s)}; %#ok<AGROW>
    end
end
np = size(pairs, 1);
lo = zeros(np, 1); hi = zeros(np, 1);
for k = 1:np
    hi(k) = 3 * analyticThreshold(pairs{k, 1}, pairs{k, 2}, P);
end
% make sure the upper bound is detected
for rep = 1:4
    det = sweepBatch(mdl, P, pairs, hi, logDir);
    if all(det), break; end
    hi(~det) = 2 * hi(~det);
end
if ~all(det)
    warning('run_vla_experiments:sweep', 'Upper bound not detected for %d pairs.', sum(~det));
end
for it = 1:nIter
    mid = (lo + hi) / 2;
    det = sweepBatch(mdl, P, pairs, mid, logDir);
    hi(det) = mid(det);
    lo(~det) = mid(~det);
    fprintf('  bisection %d/%d done\n', it, nIter);
end
R = struct('check', pairs(:, 1), 'speed_kmph', pairs(:, 2));
for k = 1:np
    v = pairs{k, 2} / 3.6;
    R(k).minMag_pm = hi(k);                      % smallest magnitude detected (bisection upper bound)
    R(k).lowerBound_pm = lo(k);                  % largest magnitude not detected
    R(k).threshold_pm = configuredThreshold(pairs{k, 1}, pairs{k, 2}, P);
    R(k).ratio = hi(k) / R(k).threshold_pm;
    R(k).minMag_ay_mps2 = v^2 * hi(k);           % lateral-acceleration equivalent of the magnitude
    R(k).unit = sweepUnit(pairs{k, 1});
end
T = struct2table(R);
save(fullfile(resDir, 'sweep.mat'), 'R', 'T', 'speeds', 'checks', 'nIter');
writetable(T, fullfile(resDir, 'sweep.csv'));
disp(T);
end

function det = sweepBatch(mdl, P, pairs, mags, logDir)
np = size(pairs, 1);
ins = Simulink.SimulationInput.empty(0, np);
for k = 1:np
    id = ['S' pairs{k, 1}];
    S = makeScenario(id, pairs{k, 2}, P, struct('seed', 11, 'perturb', false, 'mag', mags(k)));
    file = fullfile(logDir, sprintf('%s_mag%.4e.mat', S.name, mags(k)));
    ins(k) = makeInput(mdl, S, P, file);
end
out = runBatch(ins);
det = false(np, 1);
for k = 1:np
    m = out(k).metrics;
    det(k) = ~isnan(m.tDetIntended_ms) && m.tDetIntended_ms <= 2000;
end
end

function runMonteCarlo(mdl, P, resDir)
nRuns = P.NumMcRuns;
seeds = P.McBaseSeed + (0:nRuns - 1);
jobs = cell(0, 3);
for s = seeds
    for nom = {'N1', 50; 'N2', 130; 'N3', 80; 'N4', 50}'
        jobs(end + 1, :) = {nom{1}, nom{2}, s}; %#ok<AGROW>
    end
    for f = {'F3', 50; 'F3', 130; 'F4', 50; 'F4', 130}'
        jobs(end + 1, :) = {f{1}, f{2}, s}; %#ok<AGROW>
    end
end
nj = size(jobs, 1);
logDir = fullfile(resDir, 'montecarlo');
if exist(logDir, 'dir') ~= 7, mkdir(logDir); end
M = [];
batch = 100;
for b0 = 1:batch:nj
    idx = b0:min(nj, b0 + batch - 1);
    ins = Simulink.SimulationInput.empty(0, numel(idx));
    for j = 1:numel(idx)
        J = jobs(idx(j), :);
        S = makeScenario(J{1}, J{2}, P, struct('seed', J{3}, 'perturb', true, 'mcShort', true));
        ins(j) = makeInput(mdl, S, P, fullfile(logDir, [S.name '.mat']));
    end
    out = runBatch(ins);
    Mb = collectMetrics(out, jobs(idx, 1));
    for j = 1:numel(Mb), Mb(j).seed = jobs{idx(j), 3}; end
    M = [M; Mb(:)]; %#ok<AGROW>
    fprintf('  Monte Carlo: %d/%d runs\n', idx(end), nj);
end
T = struct2table(M);
ST = summarizeMonteCarlo(T);
save(fullfile(resDir, 'montecarlo.mat'), 'M', 'T', 'ST', 'seeds');
writetable(T, fullfile(resDir, 'montecarlo_runs.csv'));
writetable(ST, fullfile(resDir, 'montecarlo_summary.csv'));
disp(ST);
end

function ST = summarizeMonteCarlo(T)
% Rates per scenario: false alarms on N1-N4, detection by the intended check within 2 s on F3/F4.
scn = strcat(T.id, '_', string(T.speed_kmph), 'kmph');
names = unique(scn, 'stable');
Sm = struct([]);
for k = 1:numel(names)
    r = T(scn == names(k), :);
    isNom = startsWith(names(k), 'N');
    e.scenario = char(names(k));
    e.type = ternary(isNom, 'false alarm', 'detection');
    e.runs = height(r);
    if isNom
        e.events = sum(r.falseAlarms > 0 | r.anyModeChange);
        e.medianTDet_ms = NaN; e.p95TDet_ms = NaN; e.maxTDet_ms = NaN;
        e.firstCheck = '-';
    else
        detected = ~isnan(r.tDetIntended_ms) & r.tDetIntended_ms <= 2000;
        e.events = sum(detected);
        e.medianTDet_ms = median(r.tDetIntended_ms(detected));
        e.p95TDet_ms = pct(r.tDetIntended_ms(detected), 95);
        e.maxTDet_ms = max(r.tDetIntended_ms(detected));
        [u, ~, j] = unique(r.detectedBy);
        cnt = accumarray(j, 1);
        e.firstCheck = strjoin(arrayfun(@(i) sprintf('%s:%d', u{i}, cnt(i)), 1:numel(u), 'UniformOutput', false), ' ');
    end
    e.rate = e.events / e.runs;
    [e.ciLow, e.ciHigh] = wilson(e.events, e.runs);
    e.t3Warnings = sum(r.t3Warnings);
    e.finalM3 = sum(r.finalMode == 3);
    e.sbwFallbackOrEmergency = sum(r.sbwFallback | r.sbwEmergency);
    e.bounded = sum(r.bounded);
    Sm = [Sm; e]; %#ok<AGROW>
end
ST = struct2table(Sm);
end

%% =====================================================================
%  CALIBRATION (offline, on the 10 Hz samples exactly as seen by the checks)
%  =====================================================================
function cal = calibrate(P)
noms = {'N1', 50; 'N2', 130; 'N3', 80; 'N4', 50};
rows = [];
allNoiseDk = 0;
scn = cell(0, 1);
for i = 1:size(noms, 1)
    for s = 0:P.NumCalRuns
        o = struct('perturb', s > 0, 'seed', P.CalBaseSeed + s - 1);
        S = makeScenario(noms{i, 1}, noms{i, 2}, P, o);
        st = sampleStats(S, P, 0);
        allNoiseDk = max(allNoiseDk, st.maxNoiseDk);
        scn{end + 1, 1} = S; %#ok<AGROW>
        rows = [rows; st]; %#ok<AGROW>
    end
end
deadband = P.CalMargin * allNoiseDk;
sc = zeros(numel(scn), 1);
for k = 1:numel(scn)
    st = sampleStats(scn{k}, P, deadband);
    sc(k) = st.maxSignChanges;
    rows(k).maxSignChanges = st.maxSignChanges;
    rows(k).maxSnap_mps4 = st.maxSnap_mps4;
end
cal.RoughnessTh_pm = P.CalMargin * max([rows.maxRoughness]);
cal.S_th_mps4 = P.CalMargin * max([rows.maxSnap_mps4]);
cal.OscDeadband_pm = deadband;
cal.OscSignChangesN = max(P.OscSignChangesN, max(sc));
cal.LaneDiffTh_pm = P.CalMargin * max([rows.maxLaneDiff]);
cal.LaneDiffTime_s = P.LaneDiffTime_s;
cal.CalMargin = P.CalMargin;
cal.NumCalRuns = P.NumCalRuns;
cal.CalBaseSeed = P.CalBaseSeed;
cal.rows = rows;
% per-scenario maxima over all calibration runs
names = {rows.scenario};
un = unique(names, 'stable');
st = struct([]);
for k = 1:numel(un)
    r = rows(strcmp(names, un{k}));
    e.scenario = un{k};
    e.maxRoughness_pm = max([r.maxRoughness]);
    e.maxSnap_mps4 = max([r.maxSnap_mps4]);
    e.maxSignChanges = max([r.maxSignChanges]);
    e.maxLaneDiff_pm = max([r.maxLaneDiff]);
    e.maxAmpRatio = max([r.maxAmpRatio]);          % max |kappa| / kappa_max(v)   (C2 margin)
    e.maxRateRatio = max([r.maxRateRatio]);        % max |dkappa|/Tvla / kappa_dot_max(v) (C3 margin)
    e.maxNoiseDk_pm = max([r.maxNoiseDk]);
    st = [st; e]; %#ok<AGROW>
end
cal.statsTable = struct2table(st);
end

function st = sampleStats(S, P, deadband)
T = P.Tvla_s;
k = S.vla.kappa;
val = S.vla.valid > 0.5 & isfinite(k);
k = k(val);
tA = S.vla.tVisible(val);
st.name = S.name;
st.scenario = sprintf('%s_%dkmph', S.id, S.vKmph);
st.seed = S.seed;
d2 = abs(k(3:end) - 2 * k(2:end - 1) + k(1:end - 2));
st.maxRoughness = max([0; d2]);
dk = diff(k);
sgn = sign(dk);
reversals = sgn(1:end-1) .* sgn(2:end) < 0;
v = max(S.v, P.VMin_mps);
st.maxSnap_mps4 = max([0; d2(reversals) * v^2 / T^2]);
st.maxAmpRatio = max(abs(k)) / kmaxOf(S.v, P);
st.maxRateRatio = max(abs(diff(k))) / T / kdmaxOf(S.v, P);
nz = S.vla.noise(val);
st.maxNoiseDk = max([0; abs(diff(nz))]);
st.maxSignChanges = maxSignChanges(k, P.OscWindow_smp, deadband);
% lane value visible at each VLA sample (same rule as the model: last lane sample visible at that step)
kl = zeros(size(k));
for j = 1:numel(k)
    i = find(S.lane.tVisible <= tA(j) + 1e-12, 1, 'last');
    kl(j) = S.lane.kappa(i);
end
st.maxLaneDiff = max(abs(k - kl));
end

function m = maxSignChanges(k, W, deadband)
% Same algorithm as the C5 MATLAB Function block.
sPrev = 0; buf = zeros(W, 1); idx = 1; m = 0;
for j = 2:numel(k)
    dk = k(j) - k(j - 1);
    s = (dk > deadband) - (dk < -deadband);
    change = 0;
    if s ~= 0
        if sPrev ~= 0 && s ~= sPrev, change = 1; end
        sPrev = s;
    end
    buf(idx) = change; idx = idx + 1; if idx > W, idx = 1; end
    m = max(m, sum(buf));
end
end

%% =====================================================================
%  SCENARIOS
%  =====================================================================
function S = makeScenario(id, vKmph, P, o)
% Mock VLA, lane and fallback signals for one scenario.
if ~isfield(o, 'seed'), o.seed = 1; end
if ~isfield(o, 'perturb'), o.perturb = false; end
if ~isfield(o, 'mag'), o.mag = []; end
if ~isfield(o, 'mcShort'), o.mcShort = false; end
T = P.Tvla_s; Ts = P.Ts_s;
v = vKmph / 3.6;
S.id = id; S.vKmph = vKmph; S.v = v; S.seed = o.seed; S.perturb = o.perturb;
S.name = sprintf('%s_%dkmph', id, vKmph);
if o.perturb, S.name = sprintf('%s_seed%d', S.name, o.seed); end
S.tInj = NaN; S.mag = NaN;
S.expect = struct('check', '', 'reaction', 0, 'final', 0);
tInj = P.TInj_s;
kBase = 1 / v^2;                                  % baseline curve: a_y = 1 m/s^2

switch id
    case 'N1', path = struct('type', 'lc', 't0', 2, 'T', 5, 'W', 3.5);   tEnd = 9;
    case 'N2', path = struct('type', 'lc', 't0', 2, 'T', 6, 'W', 3.5);   tEnd = 10;
    case 'N3', path = struct('type', 'curve', 't0', 2, 'T', 3, 'k', 1 / 250); tEnd = 10;
    case 'N4', path = struct('type', 'dlc', 't0', 2, 'T', 4.5, 'gap', 1.8, 'W', 3.5); tEnd = 15;
    otherwise, path = struct('type', 'curve', 't0', 1.5, 'T', 2.5, 'k', kBase); tEnd = tInj + 5;
end
S.path = path;

% fault definition
f = struct('type', 'none');
switch id
    case 'F1', f = struct('type', 'step', 'A', pick(o.mag, P.F1KappaStep_pm), 'dur', P.F1Duration_s);
        S.expect = struct('check', 'C2', 'reaction', 1, 'final', 0);
    case 'F2', f = struct('type', 'step', 'A', pick(o.mag, P.F2KappaStep_pm), 'dur', P.F2Duration_s);
        S.expect = struct('check', 'C3', 'reaction', 1, 'final', 0);
    case 'F3', f = struct('type', 'noise', 'A', pick(o.mag, P.F3NoiseSigma_pm), 'dur', inf);
        S.expect = struct('check', 'C4', 'reaction', 3, 'final', 3);
    case 'F4', f = struct('type', 'sine', 'A', pick(o.mag, P.F4Amp_pm), 'dur', P.F4Duration_s, 'freq', P.F4Freq_Hz);
        S.expect = struct('check', 'C5', 'reaction', 3, 'final', 3);
    case 'F5', f = struct('type', 'freeze');
        S.expect = struct('check', 'T1', 'reaction', 2, 'final', 3);
    case 'F6', f = struct('type', 'nan');
        S.expect = struct('check', 'C1', 'reaction', 2, 'final', 0);
    case 'F7', f = struct('type', 'step', 'A', pick(o.mag, P.F7PlateauFactor) * kmaxOf(v, P), 'dur', P.F7Duration_s);
        S.expect = struct('check', 'C2', 'reaction', 1, 'final', 3);
    case 'F8', f = struct('type', 'drift', 'A', pick(o.mag, P.F8BiasRate_pmps));
        S.expect = struct('check', 'C6', 'reaction', 3, 'final', 3);
        tEnd = tInj + P.LaneDiffTh_pm / f.A + P.LaneDiffTime_s + 3;
    case 'X1', f = struct('type', 'lost');
        S.expect = struct('check', 'T2', 'reaction', 2, 'final', 0);
    case 'X2', f = struct('type', 'late', 'delay', 0.07);
        S.expect = struct('check', 'T3', 'reaction', 0, 'final', 0);
    case 'X3', f = struct('type', 'invalid');
        S.expect = struct('check', 'C1', 'reaction', 2, 'final', 0);
    % sweep variants (2 s fault window)
    case 'SC2', f = struct('type', 'step', 'A', o.mag, 'dur', 0.5);
        S.expect = struct('check', 'C2', 'reaction', 1, 'final', 0);  tEnd = tInj + 2.2;
    case 'SC3', f = struct('type', 'step', 'A', kBase + o.mag, 'dur', inf);
        S.expect = struct('check', 'C3', 'reaction', 1, 'final', 0);  tEnd = tInj + 2.2;
    case 'SC4', f = struct('type', 'noise', 'A', o.mag, 'dur', 2);
        S.expect = struct('check', 'C4', 'reaction', 3, 'final', 3);  tEnd = tInj + 2.2;
    case 'SC5', f = struct('type', 'sine', 'A', o.mag, 'dur', 2, 'freq', P.F4Freq_Hz);
        S.expect = struct('check', 'C5', 'reaction', 3, 'final', 3);  tEnd = tInj + 2.2;
end
if ~strcmp(f.type, 'none')
    S.tInj = tInj;
    if isfield(f, 'A'), S.mag = f.A; end
end
if o.mcShort && ~startsWith(id, 'N'), tEnd = tInj + 3; end
S.fault = f;
S.tEnd = tEnd;

% random streams (independent of each other)
rs = RandStream('mt19937ar', 'Seed', o.seed);
rsFault = RandStream('mt19937ar', 'Seed', o.seed + 500000);

% 10 Hz VLA samples
K = floor(tEnd / T + 1e-9) + 1;
tk = (0:K - 1)' * T;
kap = pathKappa(path, tk, v);
noise = zeros(K, 1);
jit = zeros(K, 1);
if o.perturb
    noise = P.BenignNoiseSigma_pm * randn(rs, K, 1);
    noise(tk < 1.5) = 0;                             % none during the SbW initialisation phase
    jit = P.BenignJitter_s * rand(rs, K, 1);         % arrival delay after the frame time
    jit(1) = 0;
end
valid = ones(K, 1);
cnt = mod((0:K - 1)', P.SeqCounterMod);
deliver = true(K, 1);
arr = tk + jit;
inF = tk >= tInj - 1e-9;
kInj = find(inF, 1);
switch f.type
    case 'step'
        idx = inF & tk < tInj + f.dur - 1e-9;
        kap(idx) = f.A;
    case 'noise'
        idx = inF & tk < tInj + f.dur - 1e-9;
        kap(idx) = kap(idx) + f.A * randn(rsFault, sum(idx), 1);
    case 'sine'
        idx = inF & tk < tInj + f.dur - 1e-9;
        phi = 0;
        if o.perturb, phi = 2 * pi * rand(rsFault); end
        kap(idx) = kap(idx) + f.A * sin(2 * pi * f.freq * (tk(idx) - tInj) + phi);
    case 'drift'
        kap(inF) = kap(inF) + f.A * (tk(inF) - tInj);
    case 'freeze'
        deliver(inF) = false;
    case 'nan'
        kap(kInj) = NaN;
    case 'lost'
        deliver(kInj) = false;
    case 'late'
        arr(kInj) = tk(kInj) + f.delay;
    case 'invalid'
        valid(kInj) = 0;
end
kap = kap + noise;
S.vla.tFrame = tk(deliver);
S.vla.tArrival = arr(deliver);
S.vla.tVisible = visibleTime(arr(deliver), Ts);
S.vla.kappa = kap(deliver);
S.vla.counter = cnt(deliver);
S.vla.valid = valid(deliver);
S.vla.noise = noise(deliver);

% mock lane detection: same frames, available at the frame time
kl = pathKappa(path, tk, v);
if o.perturb
    kl = kl + P.LaneNoiseSigma_pm * randn(rs, K, 1);
end
S.lane.tVisible = visibleTime(tk, Ts);
S.lane.kappa = kl;

% deterministic fallback (mock MRM): follows the nominal path
tf = (0:0.01:tEnd + 1)';
S.fb.t = tf;
S.fb.kappa = pathKappa(path, tf, v);
% nominal path on a 10 ms grid (metrics)
S.nom.t = tf;
S.nom.kappa = S.fb.kappa;
end

function tv = visibleTime(t, Ts)
% A sample arriving at t is read in the first 1 ms cycle at or after t. The From Workspace
% time stamp is set half a cycle earlier to avoid floating-point ties.
tv = ceil(t / Ts - 1e-9) * Ts - 0.5 * Ts;
tv(1) = min(tv(1), 0);
end

function k = pathKappa(path, t, v)
switch path.type
    case 'lc'
        k = laneChange(t, path.t0, path.T, path.W, v);
    case 'dlc'
        t1 = path.t0 + path.T + path.gap;
        k = laneChange(t, path.t0, path.T, path.W, v) + laneChange(t, t1, path.T, -path.W, v);
    case 'curve'
        s = min(max((t - path.t0) / path.T, 0), 1);
        k = path.k * (1 - cos(pi * s)) / 2;
end
end

function k = laneChange(t, t0, T, W, v)
% Minimum-snap lateral profile y = W (35 s^4 - 84 s^5 + 70 s^6 - 20 s^7), kappa = y'' / v^2.
s = (t - t0) / T;
k = zeros(size(t));
in = s > 0 & s < 1;
s = s(in);
k(in) = W / T^2 * (420 * s.^2 - 1680 * s.^3 + 2100 * s.^4 - 840 * s.^5) / v^2;
end

%% =====================================================================
%  SIMULATION
%  =====================================================================
function in = makeInput(mdl, S, P, file)
in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('StopTime', num2str(S.tEnd, '%.4f'));
% NaN samples (F6) are injected inside the mock VLA; From Workspace data must be finite
kData = S.vla.kappa;
nanFlag = double(~isfinite(kData));
kData(~isfinite(kData)) = 0;
vars = { ...
    'AiModeActive', true; 'VehSpdInit_kmph', S.vKmph; 'VehSpdSlope_kmphps', 0; ...
    'SwaNoiseCovC', P.SwaNoiseCovC; 'SwaNoiseTsC', P.SwaNoiseTsC; ...
    'RoughnessTh_pm', P.RoughnessTh_pm; 'OscSignChangesN', P.OscSignChangesN; ...
    'RthSpeedNorm', P.RthSpeedNorm; 'S_th', P.S_th; 'C4StepGate', P.C4StepGate; ...
    'C6DelayComp', P.C6DelayComp; 'LaneDelay_s', P.LaneDelay_s; ...
    'OscDeadband_pm', P.OscDeadband_pm; 'LaneDiffTh_pm', P.LaneDiffTh_pm; ...
    'ScnKappaReq', timeseries(kData, S.vla.tVisible); ...
    'ScnNaNInject', timeseries(nanFlag, S.vla.tVisible); ...
    'ScnSeqCounter', timeseries(S.vla.counter, S.vla.tVisible); ...
    'ScnVlaValid', timeseries(S.vla.valid, S.vla.tVisible); ...
    'ScnKappaLane', timeseries(S.lane.kappa, S.lane.tVisible); ...
    'ScnLaneValid', timeseries(ones(size(S.lane.kappa)), S.lane.tVisible); ...
    'ScnKappaFallback', timeseries(S.fb.kappa, S.fb.t)};
for k = 1:size(vars, 1)
    in = in.setVariable(vars{k, 1}, vars{k, 2});
end
in = in.setPostSimFcn(@(o) postSim(o, S, P, file));
end

function out = runBatch(ins)
t = tic;
out = sim(ins, 'UseFastRestart', 'on', 'ShowProgress', 'off', 'StopOnError', 'off', 'ShowSimulationManager', 'off');
fprintf('  %d simulations in %.1f s\n', numel(ins), toc(t));
for k = 1:numel(out)
    if ~isempty(out(k).ErrorMessage)
        fprintf(2, '  run %d: %s\n', k, out(k).ErrorMessage);
    end
end
end

function r = postSim(simOut, S, P, file)
r.metrics = [];
r.postSimError = '';
try
    L = extractLogs(simOut);
    M = computeMetrics(L, S, P);
    r.metrics = M;
    if ~isempty(file)
        scenario = S; logs = L; metrics = M; %#ok<NASGU>
        save(file, 'scenario', 'logs', 'metrics');
    end
catch err
    r.postSimError = getReport(err, 'basic');
end
end

function L = extractLogs(simOut)
ls = simOut.logsout;
ref = ls.getElement('VlaMode').Values;
L.t = ref.Time;
for k = 1:ls.numElements
    e = ls.getElement(k);
    v = e.Values;
    d = double(v.Data(:));
    if numel(d) ~= numel(L.t)
        d = interp1(v.Time, d, L.t, 'previous', 'extrap');
    end
    L.(matlab.lang.makeValidName(e.Name)) = d;
end
end

function M = collectMetrics(out, ids)
M = [];
for k = 1:numel(out)
    m = out(k).metrics;
    if isempty(m)
        err = out(k).postSimError;
        if isempty(err), err = out(k).ErrorMessage; end
        error('run_vla_experiments:run', 'Run %d (%s) failed: %s', k, ids{k}, err);
    end
    M = [M; m]; %#ok<AGROW>
end
end

%% =====================================================================
%  METRICS
%  =====================================================================
function M = computeMetrics(L, S, P)
t = L.t; Ts = P.Ts_s; T = P.Tvla_s; v = S.v;
flagLog = {'T1_Timeout', 'T2_Sequence', 'C1_Invalid', 'C2_Amplitude', 'C3_Rate', 'C4_Roughness', 'C5_Oscillation', 'C6_LaneDeviation'};
flagId = {'T1', 'T2', 'C1', 'C2', 'C3', 'C4', 'C5', 'C6'};
nominal = isnan(S.tInj);
t0 = 0;
if ~nominal, t0 = S.tInj; end

M.name = S.name; M.id = S.id; M.speed_kmph = S.vKmph; M.seed = S.seed;
M.tInj_s = S.tInj; M.magnitude = S.mag;
M.expectCheck = S.expect.check; M.expectReaction = S.expect.reaction; M.expectFinal = S.expect.final;

% detection
first = nan(1, numel(flagLog));
rises = zeros(1, numel(flagLog));
for k = 1:numel(flagLog)
    f = L.(flagLog{k}) > 0.5;
    rises(k) = sum(diff([false; f]) > 0);
    i = find(f & t >= t0 - 1e-9, 1);
    if ~isempty(i), first(k) = t(i); end
end
[tDet, ~] = min(first);
if isnan(tDet)
    M.detectedBy = '-';
    M.tDet_ms = NaN;
else
    M.detectedBy = strjoin(flagId(abs(first - tDet) < 1e-9), '+');
    M.tDet_ms = round((tDet - t0) * 1000);
end
M.allFlags = strjoin(flagId(~isnan(first)), ',');
if isempty(M.allFlags), M.allFlags = '-'; end
iInt = find(strcmp(flagId, S.expect.check));
M.tDetIntended_ms = NaN;
if strcmp(S.expect.check, 'T3')
    f = L.T3_Jitter > 0.5;
    i = find(f & t >= t0 - 1e-9, 1);
    if ~isempty(i), M.tDetIntended_ms = round((t(i) - t0) * 1000); end
elseif ~isempty(iInt) && ~isnan(first(iInt))
    M.tDetIntended_ms = round((first(iInt) - t0) * 1000);
end
M.falseAlarms = 0;
if nominal, M.falseAlarms = sum(rises); end
M.t3Warnings = sum(diff([false; L.T3_Jitter > 0.5]) > 0);

% reaction (mode switches)
mode = round(L.VlaMode);
ch = find(diff(mode) ~= 0) + 1;
M.modeSequence = strjoin(arrayfun(@(m) sprintf('M%d', m), [mode(1); mode(ch)], 'UniformOutput', false), '>');
M.anyModeChange = any(mode ~= 0);
i = find(mode ~= 0 & t >= t0 - 1e-9, 1);
M.tReact_ms = NaN; M.reactionMode = 0;
if ~isempty(i)
    M.tReact_ms = round((t(i) - t0) * 1000);
    M.reactionMode = mode(i);
end
i = find(mode == 3, 1);
M.tM3_ms = NaN;
M.m3Cause = '-';
if ~isempty(i)
    M.tM3_ms = round((t(i) - t0) * 1000);
    active = flagId(4 + find(cellfun(@(n) L.(n)(i) > 0.5, flagLog(6:8))) + 1);   % C4-C6 set at M3 entry
    prev = mode(max(1, i - 1));
    cause = active;
    if prev == 1, cause{end + 1} = 'Tesc'; end
    if prev == 2, cause{end + 1} = 'Thold'; end
    if ~isempty(cause), M.m3Cause = strjoin(cause, '+'); end
end
M.finalMode = mode(end);

% bounded: output inside both envelopes at every 1 ms step
kOut = L.KappaOut; kMax = L.KappaMax; kdMax = L.KappaDotMax;
rate = [0; abs(diff(kOut))] / Ts;
M.ampMargin = max(abs(kOut) ./ kMax);                       % <= 1
M.rateMargin = max(rate(2:end) ./ kdMax(2:end));            % <= 1
rateRatio = rate(2:end) ./ kdMax(2:end);
M.rateExcessSteps = sum(rateRatio > 1 + 1e-12);
M.maxRateExcessRatio = max(rateRatio);
M.ampRatePrioritySteps = sum(L.AmpRatePriorityActive > 0.5);
bounded = M.ampMargin <= 1 + 1e-9 && M.rateMargin <= 1 + 1e-6;

% safe state
safe = M.finalMode == S.expect.final;
if M.finalMode == 3
    safe = safe && abs(kOut(end) - L.KappaFallback(end)) < 1e-6;
end
detected = ~nominal && ~isnan(M.tDetIntended_ms);
if nominal
    M.DBS = sprintf('-/%s/%s', yn(bounded), yn(safe && ~M.anyModeChange));
else
    M.DBS = sprintf('%s/%s/%s', yn(detected), yn(bounded), yn(safe));
end
M.detected = detected; M.bounded = bounded; M.safeState = safe;

% envelope compliance: peak lateral acceleration and jerk, raw command vs output.
% Jerk is compared on the 100 ms basis of the VLA samples (jyOut); jyOut1ms is the
% peak 1 ms rate of the rate-limited output (equals the limit whenever the command moves).
kRaw = S.vla.kappa(isfinite(S.vla.kappa) & S.vla.valid > 0.5);
M.ayRaw = v^2 * max(abs(kRaw));
M.jyRaw = v^2 * max([0; abs(diff(kRaw))]) / T;
M.ayOut = v^2 * max(abs(kOut));
nT = round(T / Ts);
M.jyOut = v^2 * max(abs(kOut(nT + 1:end) - kOut(1:end - nT))) / T;
M.jyOut1ms = v^2 * max(rate(2:end));
M.ayNom = v^2 * max(abs(S.nom.kappa));
M.ayLimit = v^2 * kmaxOf(v, P);
M.jyLimit = v^2 * kdmaxOf(v, P);

% lateral offset of the raw (held) command and of the output from the nominal path,
% 2 s after the injection (kinematic integration without lane-keeping feedback)
kNom = interp1(S.nom.t, S.nom.kappa, t, 'linear', 'extrap');
kReq = L.KappaReq;
for i = 2:numel(kReq)
    if ~isfinite(kReq(i)), kReq(i) = kReq(i - 1); end
end
M.latDevRaw2s_m = NaN; M.latDevOut2s_m = NaN;
if ~nominal
    w = t >= t0 - 1e-9 & t <= t0 + 2 + 1e-9;
    yNom = lateralPath(kNom(w), v, Ts);
    yRaw = lateralPath(kReq(w), v, Ts) - yNom;
    yOut = lateralPath(kOut(w), v, Ts) - yNom;
    % initial heading difference at injection is negligible (all paths coincide before t0)
    M.latDevRaw2s_m = abs(yRaw(end));
    M.latDevOut2s_m = abs(yOut(end));
end

% clamp time, amplitude-limit activity
M.clampPct = 100 * mean(mode == 1);
M.ampLimitPct = 100 * mean(abs(L.KappaValid) > kMax + 1e-12);

% SbW safety software and actuator path
M.sbwFallback = any(L.SbwFallbackFlag > 0.5);
M.sbwEmergency = any(L.SbwEmergencyFlag > 0.5);
M.rackPassThroughErr_mm = max(abs(L.SafeRackPosCmd_mm - L.AIRackPosCmd_mm));
M.rackTrackingErr_mm = max(abs(L.DMRackPos_mm - L.SafeRackPosCmd_mm));
M.rackInitPhaseMax_mm = max(abs(L.AIRackPosCmd_mm(t < 1)));
M.maxRack_mm = max(abs(L.AIRackPosCmd_mm));
end

function y = lateralPath(k, v, Ts)
psi = cumsum(v * k * Ts);
y = cumsum(v * sin(psi) * Ts);
end

%% =====================================================================
%  HELPERS
%  =====================================================================
function P = loadParams()
names = evalin('base', 'who');
P = struct();
for k = 1:numel(names)
    P.(names{k}) = evalin('base', names{k});
end
end

function p = scalarParams(P)
p = struct();
f = fieldnames(P);
for k = 1:numel(f)
    x = P.(f{k});
    if (isnumeric(x) || islogical(x)) && numel(x) <= 20
        p.(f{k}) = x;
    end
end
end

function x = pick(a, b)
if isempty(a), x = b; else, x = a; end
end

function k = kmaxOf(v, P)
k = min(P.AyMax_mps2 / max(v, P.VMin_mps)^2, P.KappaMech_pm);
end

function k = kdmaxOf(v, P)
k = P.JyMax_mps3 / max(v, P.VMin_mps)^2;
end

function thr = analyticThreshold(check, vKmph, P)
% Initial bracket of the sweep bisection.
v = vKmph / 3.6;
switch check
    case 'C2', thr = kmaxOf(v, P);                          % amplitude [1/m]
    case 'C3', thr = kdmaxOf(v, P) * P.Tvla_s;              % step size per sample [1/m]
    case 'C4', thr = P.RoughnessTh_pm / sqrt(6);            % noise sigma, rough scale [1/m]
    case 'C5', thr = max(P.OscDeadband_pm, 1e-6);           % oscillation amplitude, rough scale [1/m]
end
end

function thr = configuredThreshold(check, vKmph, P)
% Threshold of the check in the unit of its input (C4: R_th on |delta^2 kappa|, C5: dead band on |delta kappa|).
v = vKmph / 3.6;
switch check
    case 'C2', thr = kmaxOf(v, P);
    case 'C3', thr = kdmaxOf(v, P) * P.Tvla_s;
    case 'C4', thr = P.RoughnessTh_pm;
    case 'C5', thr = P.OscDeadband_pm;
end
end

function u = sweepUnit(check)
switch check
    case 'C2', u = 'step amplitude [1/m]';
    case 'C3', u = 'step size [1/m]';
    case 'C4', u = 'noise sigma [1/m]';
    case 'C5', u = 'oscillation amplitude [1/m]';
end
end

function [lo, hi] = wilson(x, n)
% Wilson score interval (95 %).
if n == 0, lo = NaN; hi = NaN; return; end
z = 1.96; p = x / n;
c = (p + z^2 / (2 * n)) / (1 + z^2 / n);
h = z * sqrt(p * (1 - p) / n + z^2 / (4 * n^2)) / (1 + z^2 / n);
lo = max(0, c - h); hi = min(1, c + h);
end

function s = yn(b)
if b, s = 'Y'; else, s = 'N'; end
end

function q = pct(x, p)
% Percentile (nearest rank).
x = sort(x(:));
if isempty(x), q = NaN; return; end
q = x(max(1, ceil(p / 100 * numel(x))));
end

function r = ternary(c, a, b)
if c, r = a; else, r = b; end
end

function printCalibration(cal)
fprintf('  R_th (C4)      = %.3g 1/m\n', cal.RoughnessTh_pm);
fprintf('  s_th (C4)      = %.6g m/s^4\n', cal.S_th_mps4);
fprintf('  dead band (C5) = %.3g 1/m,  N = %d\n', cal.OscDeadband_pm, cal.OscSignChangesN);
fprintf('  D_th (C6)      = %.3g 1/m,  T_d = %.2f s\n', cal.LaneDiffTh_pm, cal.LaneDiffTime_s);
disp(cal.statsTable);
end
