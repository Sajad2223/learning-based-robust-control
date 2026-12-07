# V2: learned uncertain qLPV model + gridded gain-scheduled μ-controller bank

## What changed from v1

V2 preserves the v1 pipeline and adds independent train/validation/test data, noisy derivative estimation, validation-calibrated uncertainty, explicit tracking generalized plants, reference command filtering, learned nominal feedforward, validation weight tuning, controller reduction, frozen-time scheduled analysis, and Monte Carlo nonlinear validation.

The v1 derivative fit was too easy because the benchmark has an exact qLPV representation with `rho=x1^2`, and the oracle setting can use true derivatives. V2 keeps oracle mode as a sanity check but uses noisy mode for the main design.

## Data modes

- `oracle`: clean states and true derivatives.
- `noisy`: independent train/validation/test trajectories, measurement noise, disturbance, estimated derivatives.
- `mismatch`: noisy data with actuator lag/friction support for model-mismatch studies.

## Model and uncertainty

The main model remains `x2dot = theta1*x1 + theta2*(rho*x1) + theta3*x2 + theta4*u`, `rho=x1^2`. Bootstrap intervals are expanded and calibrated until validation prediction residual coverage reaches the target when possible.

## Tracking structure

Controllers map tracking error to feedback control, `u_fb = K(r_cmd-y)`. V2 can use a smooth reference command filter and learned nominal feedforward `u_ff`; reported ablations distinguish feedback-only from prefilter/feedforward-assisted performance.

## Controller synthesis and reduction

Local gridded μ synthesis is performed on frozen `rho` plants. The controller bank blends local outputs, not state matrices. Full-order and reduced-order banks are saved separately.

Selected weight profile: `grid_10_1.5_0.03`.

Full controller orders: `[45 51 57 63 65 63 63]`.

Reduced controller orders: `[4 4 4 4 4 4 4]`.

## Robustness interpretation

For `robstab` and `robustperf`, lower-bound margin greater than 1 is treated as certified pass, upper-bound margin below 1 as certified fail, and bounds containing 1 as indeterminate. Frozen-grid robust evidence and Monte Carlo validation are not a formal nonlinear global certificate.

## Main table

See `results_v2/tables/paper_main_table_v2.csv`.

## Commands

```bash
matlab -batch "run('tests/run_smoke_tests_v2.m')"
matlab -batch "run_all_v2"
```

## Known limitations

- This is still not a formal global LPV μ theorem.
- Scheduled bank interpolation is practical but not a proof of global LPV stability.
- Feedforward improves tracking and must be distinguished from feedback-only performance.
- `robustperf` at frozen grid points is not a nonlinear global certificate.
- Noisy derivative estimation is sensitive to filtering.
- If PID wins some nominal tracking metrics, that is reported rather than hidden.
