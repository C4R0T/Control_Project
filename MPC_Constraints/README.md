# COMP0211 Section 2.5 — Input magnitude and input-rate constraints

Five of the six new QLabs runs maintained balance for 10 s of simulation time. R05 lost balance at 0.230 s, before the reference step. We omitted the optional C205 run because the earlier 0.5 V/sample test failed. B0 is the existing team reference.

[All seven traces](results/2_5/fig_2_5_traces.png) · [Performance](results/2_5/table_2_5_all_runs.csv) · [Activation times and tracking](results/2_5/table_2_5_activation.csv)

## Reproduce the results from the archived data

Start MATLAB in this directory to select the correct versions of the controller and helper functions. Run the following commands in a fresh session. The first script clears the workspace and closes figures. Replaying the recorded data does not require a live QLabs connection.

```matlab
s25_analyse
s25_report_metrics;
s25_report_figure
```

The two report functions use the archived run IDs. The comparison figure uses common scales for the six full runs and a shorter time axis for R05. A hit counts one valid sample within 0.001 of a bound, including consecutive samples. The step RMSE uses the unsmoothed arm error during the recorded 30° reference. An empty interval has no metric (`NaN`). The failed state remains in the angle trace, while control statistics end at the last enabled sample.

## What is included

- `cw_params.m`: project settings; finds `pendulum_model.mat` beside this file.
- `cw_build_mpc.m`: the team's YALMIP MPC implementation, including both constraints.
- `MPC_Pendulum.m`: runtime MPC function, patched to apply `mpcCfg.umax` and `mpcCfg.dumax` before building the optimizer.
- `s25_qlabs_run.m`: dedicated start/wait/finish workflow with unique run IDs and metadata saved for each constraint configuration.
- `s25_metrics.m`, `s25_plot_runs.m`, `s25_analyse.m`: calculate metrics, make four-panel evidence plots, and export CSV tables.
- `s25_experiment_plan.csv`: proposed test matrix.
- `Pendulum_MPC_QLabs.slx`, `pendulum_model.mat`: model dependencies.
- `data/B0_baseline_N50_P1.mat`: the existing team N=50, P=1 run copied as a baseline reference (not a newly repeated run).

## Important provenance note

B0 matches the team's `MPC_Analysis/data/N50_P1.mat` byte for byte. Its limits come from the team settings. The six additional recordings have full controller logs under `raw/` and processed logs under `data/`. The optional C205 appears only in the plan. The baseline audit counts potential rate hits on the original B0 signal. Use the measured runs in `results/2_5/` for comparisons.

## Requirements

- MATLAB with Simulink and Control System Toolbox for live experiments.
- Quanser Interactive Labs (QLabs), with QUBE 3 — Pendulum workspace.
- YALMIP on the MATLAB path.
- `quadprog` available (Optimization Toolbox).
- The Simulink model `Pendulum_MPC_QLabs.slx` and the QLabs interface installed/configured on the machine.

## Setup

1. Extract this folder to a normal local directory.
2. Open MATLAB and set the Current Folder to this directory.
3. Run:

```matlab
s25_check_setup
```

4. Open QLabs, select **Qube 3 – Pendulum**, and open the pendulum workspace.
5. Do not run the demo `Pendulum_controller.slx` for these experiments. The supplied MPC interface model is `Pendulum_MPC_QLabs.slx`.

## Run one experiment

Use a separate working copy for new experiments. The finish command writes files by run ID and will overwrite existing files of the same name. For example, use a new ID for a repetition of M3.

```matlab
s25_qlabs_run('start','M3_repeat01',3,10)
```

Then click **Lift Pendulum** in QLabs. The controller engages when `abs(alpha) <= 10 deg`.

When the run stops automatically (10 seconds after balance engagement, or earlier if balance is lost), save it:

```matlab
s25_qlabs_run('finish')
```

If you want MATLAB to wait for the model to stop:

```matlab
s25_qlabs_run('wait')
s25_qlabs_run('finish')
```

Use the limits in `s25_experiment_plan.csv` and preserve the study prefix for repeats. The run is saved in both `raw/` (full controller log) and `data/` (processed log plus metadata).

## Recommended experiment order

| Run ID | Study | `umax` (V) | `dumax` (V/sample) |
|---|---|---:|---:|
| `M3_umax3` | Magnitude | 3 | 10 |
| `M2_umax2` | Magnitude | 2 | 10 |
| `R15_dumax15` | Rate | 5 | 1.5 |
| `R1_dumax1` | Rate | 5 | 1 |
| `R05_dumax05` | Rate | 5 | 0.5 |
| `C31_umax3_dumax1` | Combined | 3 | 1 |
| `C205_umax2_dumax05` | Combined (strict; optional) | 2 | 0.5 |

The existing baseline is `umax=5 V`, `dumax=10 V/sample`, `N=50`, `Pscale=1`. The baseline is included for reference. The strictest combined test is optional and should only be attempted if earlier tests are stable. Stop if the pendulum repeatedly falls or the controller does not solve reliably.

## Analyse the real results

After the experiments have been saved, run:

```matlab
s25_analyse
```

Outputs are written to `results/2_5/`:

- one four-panel PNG per run: `theta`, `alpha`, `u`, and `delta-u`;
- comparison figures for magnitude, rate, and combined studies;
- `table_2_5_all_runs.csv`;
- `table_2_5_key_metrics.csv`.

The metric tables include stability/failure, settling and overshoot measures for the 30-degree arm step, RMS/peak input and input rate, constraint activation counts and percentages, measured limit violations, and solver timing/failures.

## Important experimental controls

Keep `N=50`, `Pscale=1`, `Q=diag([10 100 1 1])`, `R=1`, `Ts=0.002 s`, reference amplitude `30 deg`, step interval `3–7 s`, and simulation duration `10 s` fixed. Only change `umax` and/or `dumax` according to the experiment plan.

`dumax` is a per-sample increment in **V/sample**, not V/s. The first `delta-u` sample is measured relative to the previously applied initial input of zero, consistent with the MPC interface's `uprev=0` initialization.

## Timing and model compatibility

All valid solve times exceeded the 2 ms sampling period. The `operationally_feasible` flag tests balance, solver status and bounds only. These runs do not establish real-time performance.

The supplied Simulink model was saved in R2026a. The new recordings used R2025b with `set_param(0,'ErrorIfLoadNewModel','off')` for the batch session. Simulink issued version warnings for `slid` and `sltp_mm`. The model was left unchanged. Prefer a matching Simulink version or a compatible export for future live tests.
