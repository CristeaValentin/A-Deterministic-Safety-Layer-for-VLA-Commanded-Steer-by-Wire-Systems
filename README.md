# Deterministic VLA safety layer for steer-by-wire

This MATLAB/Simulink model checks steering requests from a mock vision-language-action (VLA) planner before passing a rack-position command to the existing steer-by-wire (SbW) safety software. It uses synthetic inputs and a simulated actuator. The results are model-in-the-loop evidence, not road tests, hardware-in-the-loop tests or measurements of execution time on a vehicle.

## 1. Open the supplied model

**Requirements:** MATLAB, Simulink and Stateflow. The supplied model was saved in **R2025b Update 7**; use that release if possible. The implementation experiments below run serially and do not require Parallel Computing Toolbox. Neither code generation nor a rebuild is needed.

1. Make a writable local copy of this repository. In MATLAB, set **Current Folder** to the folder containing this README and `SBW_FaultTolerantSoftware.slx`.
2. Start a fresh MATLAB session or save any unrelated work first. **`ParametersCalibration.m` calls `clear all`**, including when invoked from the experiment runner.
3. Run the following in the MATLAB Command Window:

   ```matlab
   run('ParametersCalibration.m')
   open_system('SBW_FaultTolerantSoftware.slx')
   open_system('SBW_FaultTolerantSoftware/Steer by Wire Software/VLA Safety Layer')
   out = sim('SBW_FaultTolerantSoftware');
   out.logsout.getElementNames()
   ```

   The default run is 10 seconds with a fixed-step `ode4` solver at 1 ms; the mock VLA updates at 10 Hz. The default command is a straight drive, but the inherited SbW harness has a speed ramp and sensor-noise settings of its own. Use the scripted runs below, not the default run, to examine the nominal and fault cases.

4. Close the model without saving before running a batch:

   ```matlab
   close_system('SBW_FaultTolerantSoftware',0)
   ```

## 2. Run the reviewer scenarios

From the **same folder**, run calibration and the designed scenarios:

```matlab
run_vla_experiments({'calibration','main'}, fullfile(pwd,'reviewer-output'))
```

The runner calibrates thresholds on nominal perturbations, then exercises nominal scenarios **N1–N4**, injected faults **F1–F8**, and interface faults **X1–X3**. It sets the speed and inputs for each run and adjusts the inherited sensor-noise settings so an unrelated SbW fault does not mask the VLA reaction.

**Where to look:** New files are written to `reviewer-output/Implementation/`. The runner appends `Implementation` to its output argument. The examples always pass that argument: **omitting it writes into the bundled reference results**. Reusing the same output folder can overwrite a previous run.

```matlab
T = readtable(fullfile(pwd,'reviewer-output','Implementation','main_summary.csv'));
rows = ismember(string(T.name), ["N3_80kmph","F5_50kmph"]);
disp(T(rows, {'name','detectedBy','modeSequence','tDet_ms','tM3_ms'}))
```

For orientation, the [bundled reference summary](Results/VLA_SafetyLayer/main_summary.csv) shows **N3 at 80 km/h** staying in normal mode (`M0`) with no detection. For **F5 at 50 km/h**, the counter freezes: the freshness check (`T1`) triggers hold (`M2`) 201 ms after injection, and the layer hands over to fallback (`M3`) at 701 ms. Per-scenario MAT files in `main/` contain `scenario`, `logs` and `metrics`. The archived outputs are reference evidence, not a guarantee that every value from a different revision will be identical.

### Optional stages

Use the same output folder so the following stages can reuse `calibration.mat`. Run the last command only after `montecarlo` has finished.

```matlab
run_vla_experiments({'sweep'},      fullfile(pwd,'reviewer-output'))
run_vla_experiments({'montecarlo'}, fullfile(pwd,'reviewer-output'))
run_vla_experiments({'mcsummary'},  fullfile(pwd,'reviewer-output'))
```

| Stage | What to inspect in the output folder |
| --- | --- |
| `calibration` | `calibration_stats.csv` and `calibration.mat` for the fitted thresholds |
| `main` | `main_summary.csv` and `main/` for reactions and time histories |
| `sweep` | `sweep.csv` for detectable fault magnitudes versus speed |
| `montecarlo` | `montecarlo_runs.csv` and `montecarlo_summary.csv` for repeated seeded runs |
| `mcsummary` | Refreshes the summary from `montecarlo.mat` without simulating again |

These are the **implementation-level experiments**. The larger journal campaigns and manuscript figure-generation scripts belong to the full paper project and are not included in this standalone folder.

## 3. Files included

| File or folder | Purpose |
| --- | --- |
| [`SBW_FaultTolerantSoftware.slx`](SBW_FaultTolerantSoftware.slx) | Integrated simulation model; start here. |
| [`ParametersCalibration.m`](ParametersCalibration.m) | Parameters, harness settings and default mock inputs. |
| [`run_vla_experiments.m`](run_vla_experiments.m) | Scenario generation, simulation, logging and implementation-level summaries. |
| [`Results/VLA_SafetyLayer/`](Results/VLA_SafetyLayer/) | Bundled calibration, summaries and per-scenario reference logs. |
| [`Architecture/`](Architecture/) | Optional simple and complete architecture models, XML and their data dictionary. Keep these files together. They are not required for the quick start. |

The supplied SLX already contains the integrated safety layer; no model-building script or rebuild is needed to run the reviewer scenarios.

**Troubleshooting:** If a workspace variable is missing, run the parameter script before simulating. If the model is not found, check that `pwd` is the directory containing the SLX. If MATLAB reports License Error 96, check access to your institution's license server. Simulink may recreate `slprj/` and `.slxc` files locally; these are caches, not missing inputs.
