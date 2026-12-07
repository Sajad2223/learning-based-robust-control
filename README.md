# Learning-Based Robust Control

A MATLAB workflow that identifies a quasi-LPV model from nonlinear mass-spring-damper simulations, estimates coefficient uncertainty and designs a bank of local robust controllers. The controllers are blended and evaluated on the nonlinear plant.

## Getting started

MATLAB with Control System Toolbox. Robust Control Toolbox enables mu-synthesis; the implementation records when alternative controller-design fallbacks are used.

Run from the repository root:

```sh
matlab -batch "run_all"
```

## Project structure

`run_all.m` and `run_all_v2.m` are the study entry points. `src/` contains learning, synthesis and simulation functions. `tests/` contains smoke checks; `README_v2.md` explains the later variant.

## Configuration

The `run_all.m` and `run_all_v2.m` entry points select the study configuration. Robust synthesis requires Robust Control Toolbox; the code reports any controller-design fallback it uses. See `README_v2.md` for the later workflow.
