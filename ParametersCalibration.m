clear all;
clc;

%% ===================== EXISTING SbW SAFETY SOFTWARE (prior work) =====================

% Adaptive Steering Ratio LUT (Signals Generation, driver mode only)
PosRacklLowSpd_mm  = [-70;-70;-24;-8;0;8;24;70;70];                % [mm]    rack position breakpoints at low speed
PosRacklHighSpd_mm = [-70;-32;-6;-4;0;4;6;32;70];                  % [mm]    rack position breakpoints at high speed
AgSteerWhl_deg     = [-540,-300,-150,-100,0,100,150,300,540];      % [deg]   steering-wheel angle breakpoints
MinMaxVehSpd_kmph  = [0, 300];                                     % [km/h]  vehicle speed breakpoints of the LUT

% Sanity Checking
VariationTh = 300;        % [signal unit/sample] max. slope of the filtered signal (variation check)
NoiseTh     = 5*10^3;     % [signal unit/sample] max. slope of the unfiltered signal (noise check)
AmplitudeTh = 50*10^3;    % [signal unit]        max. absolute signal value (amplitude check)
TimeCnst    = 0.5;        % [s?] time constant of the variation-check filter (thesis Tab. 3.4 says s, old comment said ms - verify)

% Decision Mechanisms (2oo3 voting)
RckDiffAmplitudeTh    = 5;    % [mm]  max. pairwise difference between the 3 rack position sensors
StrWhlDiffAmplitudeTh = 300;  % [deg] max. pairwise difference between the 3 steering-wheel angle sensors (thesis Tab. 3.4 lists 20 - verify)

% Behavior Checking
SignDiffTimeTh   = 50;   % [ms]  max. time rack and steering wheel may point in opposite directions
RackPosDiffTh    = 3;    % [mm]  max. |rack command - measured rack position|
SteerWhlTqDiffTh = 0.5;  % [Nm]  max. |feedback torque command - measured steering-wheel torque|
SteerWhlAgTh     = 20;   % [deg] max. |steering ratio * rack position - steering-wheel angle|

% Recovery Mechanisms
ErrorCodeRangeTh = 1000; % [-] error codes above this value are treated as faults

%% ===================== VLA SAFETY LAYER =====================

% Sample times and operating mode
Ts_s          = 0.001;   % [s]   base sample time of the whole model (1 ms)
Tvla_s        = 0.1;     % [s]   sample period of the VLA and lane-detection outputs (10 Hz)
AiModeActive  = true;    % [-]   true: rack command from VLA Safety Layer, false: from driver control SW
kmph2mps      = 1/3.6;   % [(m/s)/(km/h)] conversion of VehSpd from the Vehicle Status bus

% Vehicle and steering geometry (kinematic bicycle model)
Wheelbase_m     = 2.8;                            % [m]      wheelbase L (illustrative, replace with vehicle data)
DeltaMax_deg    = 35;                             % [deg]    max. road-wheel angle at full lock (illustrative, replace with vehicle data)
DeltaMax_rad    = deg2rad(DeltaMax_deg);          % [rad]    same as above in rad
RackMax_mm      = 70;                             % [mm]     max. rack travel (from the LUT above)
RackGain_mmprad = RackMax_mm / DeltaMax_rad;      % [mm/rad] linkage gain c: x_rack = c * delta (replace with measured value if available)

% Speed-dependent kinematic envelopes (Eqs. 3-4 of the paper)
AyMax_mps2   = 4;                                 % [m/s^2]  max. lateral acceleration a_y,max (illustrative design value)
JyMax_mps3   = 5;                                 % [m/s^3]  max. lateral jerk j_y,max (illustrative design value)
KappaMech_pm = tan(DeltaMax_rad) / Wheelbase_m;   % [1/m]    mechanical curvature limit kappa_mech
VMin_mps     = sqrt(AyMax_mps2 / KappaMech_pm);   % [m/s]    speed floor v_min (chosen so the a_y limit meets kappa_mech)

% Timing and interface checks T1-T3
SeqCounterMod   = 256;                            % [-]       modulo of VlaSeqCounter (0..255)
TimeoutTh_s     = 3*Tvla_s;                       % [s]       T1: max. time without a counter change (300 ms)
TimeoutTh_smp   = round(TimeoutTh_s / Ts_s);      % [samples] T1 threshold in 1 ms samples
JitterMin_s     = 0.5*Tvla_s;                     % [s]       T3: min. allowed update interval (warning only)
JitterMax_s     = 1.5*Tvla_s;                     % [s]       T3: max. allowed update interval (warning only)

% Value checks C4-C6. R_th, the dead band and D_th were calibrated on perturbed nominal scenarios N1-N4
% (run_vla_experiments, stage 'calibration', margin CalMargin; see Results/VLA_SafetyLayer/calibration.mat).
RoughnessTh_pm   = 5.49e-4;                       % [1/m]     C4: max. |kappa_k - 2*kappa_k-1 + kappa_k-2| at a sign reversal of delta-kappa (R_th)
OscWindow_s      = 1;                             % [s]       C5: length of the sign-change window
OscWindow_smp    = round(OscWindow_s / Tvla_s);   % [samples] C5: window length in VLA samples (10)
OscSignChangesN  = 3;                             % [-]       C5: fault if more than N sign changes of delta-kappa in the window (N)
OscDeadband_pm   = 7.98e-5;                       % [1/m]     C4/C5: |delta-kappa| within this band has no sign (suppresses benign noise)
LaneDiffTh_pm    = 1.29e-4;                       % [1/m]     C6: max. |kappa_k - kappa_lane| (D_th)
LaneDiffTime_s   = 1;                             % [s]       C6: time the difference must persist before a fault (T_d)
RthSpeedNorm     = true;                          % [-]       C4: scale the roughness threshold with speed
S_th             = 21;                            % [m/s^4]   C4: lateral-snap threshold (recalibrated from nominal runs)
C4StepGate       = true;                          % [-]       C4: suppress reversals adjacent to a C2/C3-flagged step
AmpLookahead_s   = 0;                             % [s]       optional: anticipatory envelope horizon (0 = disabled)
C6DelayComp      = true;                          % [-]       C6: compare with the time-aligned VLA sample
LaneDelay_s      = 0;                             % [s]       configured lane-estimate latency (known/bounded)
C6LaneChangeAware= false;                         % [-]       unavailable without an independent lane-change cue

% Arbitration M0-M3
Thold_s  = 0.5;   % [s] M2: max. time the last valid curvature is held before handover
Tesc_s   = 1;     % [s] M1: max. time in clamp before escalation to M3

%% ===================== TEST HARNESS (Input Signals) =====================
% Vehicle speed (Ramp1 of the existing harness); the defaults reproduce the thesis ramp 0 -> 100 km/h in 10 s.
VehSpdInit_kmph    = 0;        % [km/h]   initial vehicle speed
VehSpdSlope_kmphps = 100/10;   % [km/h/s] vehicle speed slope (0 = constant speed, used by the VLA scenarios)
% Mock rack actuator, AI mode only: the measured rack positions follow the safe rack command
RackActTau_s       = 0.02;     % [s]      time constant of the first-order rack actuator model (illustrative)
% Noise of steering-wheel angle sensor C. The thesis values inject a sensor fault (the noise check fails
% within ~20 ms -> SbW Fallback mode). The VLA experiments use the values of sensor B (0.0025, 0.01) instead.
SwaNoiseCovC       = 0.005;    % [deg^2*s] noise power of steering-wheel angle sensor C
SwaNoiseTsC        = 0.001;    % [s]       noise sample time of steering-wheel angle sensor C

%% ===================== TEST SCENARIOS (fault injection) =====================
% Initial test values; adjust in the scenario scripts or sweep them with sim().
TInj_s            = 5;      % [s]        fault injection time t_inj
SimTime_s         = 15;     % [s]        simulation stop time
VehSpdLow_kmph    = 50;     % [km/h]     low test speed
VehSpdHigh_kmph   = 130;    % [km/h]     high test speed
F1KappaStep_pm    = 0.02;   % [1/m]      F1: step amplitude (6.5x kappa_max at 130 km/h)
F1Duration_s      = 0.5;    % [s]        F1: step duration (must stay below Tesc_s)
F2KappaStep_pm    = 0.015;  % [1/m]      F2: step inside kappa_max at 50 km/h (0.0207 1/m) but far above the rate limit
F2Duration_s      = 0.5;    % [s]        F2: step duration (transient; a persistent step would also be flagged by C6)
F3NoiseSigma_pm   = 5e-4;   % [1/m]      F3: standard deviation of the Gaussian noise on KappaReq
F4Freq_Hz         = 3;      % [Hz]       F4: oscillation frequency (2-4 Hz, below the 5 Hz Nyquist limit)
F4Amp_pm          = 1e-4;   % [1/m]      F4: oscillation amplitude (small enough to pass C3 and C4, so that C5 is exercised)
F4Duration_s      = 2;      % [s]        F4: burst duration
F7PlateauFactor   = 1.5;    % [-]        F7: plateau height as a multiple of kappa_max(v)
F7Duration_s      = 2;      % [s]        F7: plateau duration (must exceed Tesc_s)
F8BiasRate_pmps   = 1e-4;   % [1/(m*s)]  F8: slow drift rate of KappaReq relative to KappaLane
NumMcRuns         = 100;    % [-]        number of Monte Carlo runs (different noise seeds)
McBaseSeed        = 1;      % [-]        first random seed of the Monte Carlo study

% Benign perturbations of the nominal runs (Monte Carlo false-alarm study) and threshold calibration
BenignNoiseSigma_pm = 1e-5;  % [1/m]  std. dev. of benign sample noise on KappaReq
BenignJitter_s      = 0.01;  % [s]    max. arrival jitter of the VLA samples (uniform, +/-)
LaneNoiseSigma_pm   = 2e-5;  % [1/m]  std. dev. of the noise of the mock lane-curvature estimate
CalMargin           = 1.5;   % [-]    threshold = CalMargin * max. value seen on the nominal calibration runs
NumCalRuns          = 50;    % [-]    perturbed calibration runs per nominal scenario
CalBaseSeed         = 1001;  % [-]    first seed of the calibration runs (disjoint from the Monte Carlo seeds)

%% ===================== DEFAULT MOCK SIGNALS (straight drive, no fault) =====================
% Read by the From Workspace blocks of the mock VLA, mock lane detection and mock fallback.
% run_vla_experiments.m replaces them per run with Simulink.SimulationInput.setVariable.
ScnTime_s        = (0:6000)' * Tvla_s;                                             % [s]   VLA sample times (10 Hz, 600 s)
ScnKappaReq      = timeseries(zeros(size(ScnTime_s)), ScnTime_s);                  % [1/m] requested curvature
ScnSeqCounter    = timeseries(mod((0:numel(ScnTime_s)-1)', SeqCounterMod), ScnTime_s); % [-] sequence counter
ScnVlaValid      = timeseries(ones(size(ScnTime_s)), ScnTime_s);                   % [-]   validity flag
ScnNaNInject     = timeseries(zeros(size(ScnTime_s)), ScnTime_s);                  % [-]   1: KappaReq replaced by NaN (fault F6)
ScnKappaLane     = timeseries(zeros(size(ScnTime_s)), ScnTime_s);                  % [1/m] curvature of the mock lane detection
ScnLaneValid     = timeseries(ones(size(ScnTime_s)), ScnTime_s);                   % [-]   lane detection valid
ScnKappaFallback = timeseries([0; 0], [0; ScnTime_s(end)]);                        % [1/m] fallback curvature (mock MRM)

"DONE!"