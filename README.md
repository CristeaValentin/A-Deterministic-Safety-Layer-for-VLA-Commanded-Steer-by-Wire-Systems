# Deterministic VLA safety layer for steer-by-wire

This MATLAB/Simulink model checks steering requests from a mock vision-language-action (VLA) planner before passing a rack-position command to the existing steer-by-wire (SbW) safety software. It uses synthetic inputs and a simulated actuator. The results are model-in-the-loop evidence, not road tests, hardware-in-the-loop tests or measurements of execution time on a vehicle.

**To review the results without running MATLAB**, open [main_summary.csv](main_summary.csv) for the nominal and fault scenarios or [montecarlo_summary.csv](montecarlo_summary.csv) for the repeated trials. These reference files, the models and the scripts are all in the repository root.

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

**Where to look:** The command above writes new files to `reviewer-output/Implementation/`, separate from the published files at the repository root. If you omit the output argument, the runner creates or reuses `Results/VLA_SafetyLayer/` instead. You do not need to create either folder. Reusing an output folder can overwrite an earlier run.

```matlab
T = readtable(fullfile(pwd,'reviewer-output','Implementation','main_summary.csv'));
rows = ismember(string(T.name), ["N3_80kmph","F5_50kmph"]);
disp(T(rows, {'name','detectedBy','modeSequence','tDet_ms','tM3_ms'}))
```

Compare those rows with the published [main_summary.csv](main_summary.csv). In the reference run, **N3 at 80 km/h** stayed in normal mode (`M0`) with no detection. For **F5 at 50 km/h**, the counter froze: the freshness check (`T1`) triggered hold (`M2`) 201 ms after injection, and the layer handed over to fallback (`M3`) at 701 ms. The repository does not include individual scenario logs. Running the command above generates them in `reviewer-output/Implementation/main/`; each MAT file contains `scenario`, `logs` and `metrics`.

### Optional stages

Use the same output folder as the calibration run above. The runner looks there for `calibration.mat` and `montecarlo.mat`, not in the repository root. Run the last command only after `montecarlo` has finished.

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

## 3. Files in the repository root

| File | Purpose |
| --- | --- |
| [`SBW_FaultTolerantSoftware.slx`](SBW_FaultTolerantSoftware.slx) | Integrated simulation model; start here. |
| [`ParametersCalibration.m`](ParametersCalibration.m) | Parameters, harness settings and default mock inputs. |
| [`run_vla_experiments.m`](run_vla_experiments.m) | Scenario generation, simulation, logging and implementation-level summaries. |
| [System_Architecture_Simple.slx](System_Architecture_Simple.slx), [System_Architecture_Complete.slx](System_Architecture_Complete.slx) | Optional architecture views. Keep their shared [data dictionary](architecture_ddTool.sldd) alongside them. [System_Architecture.xml](System_Architecture.xml) is also provided. These files are not needed to run the reviewer scenarios. |
| [calibration_stats.csv](calibration_stats.csv), [calibration.mat](calibration.mat), [parameters.mat](parameters.mat) | Reference calibration statistics, fitted thresholds and simulation parameters. |
| [main_summary.csv](main_summary.csv), [main_summary.mat](main_summary.mat) | Reference metrics for each nominal and fault scenario. |
| [sweep.csv](sweep.csv), [sweep.mat](sweep.mat) | Reference sensitivity sweep: detectable fault magnitudes versus speed. |
| [montecarlo_runs.csv](montecarlo_runs.csv), [montecarlo_summary.csv](montecarlo_summary.csv), [montecarlo.mat](montecarlo.mat) | Per-run metrics, summary statistics and saved Monte Carlo results. |
| [.gitignore](.gitignore), [LICENSE](LICENSE) | Git exclusions for generated files, and the repository license. |

The supplied SLX already contains the integrated safety layer; no model-building script or rebuild is needed to run the reviewer scenarios.

**Troubleshooting:** If a workspace variable is missing, run the parameter script before simulating. If the model is not found, check that `pwd` is the directory containing the SLX. If MATLAB reports License Error 96, check access to your institution's license server. Simulink may recreate `slprj/` and `.slxc` files locally; these are caches, not missing inputs.
