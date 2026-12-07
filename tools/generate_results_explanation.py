#!/usr/bin/env python3
"""Generate a paper-oriented explanation package from existing MATLAB results.

The script intentionally reads generated artifacts instead of rerunning the
MATLAB pipelines. It summarizes the available v1 and v2 results, creates an
inventory, and writes Markdown files suitable for a paper, thesis chapter, or
advisor meeting.
"""

from __future__ import annotations

import csv
import math
import re
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from statistics import mean, median


ROOT = Path.cwd()
OUT = ROOT / "results_explained"
RESULT_DIRS = [ROOT / "results", ROOT / "results_v2", ROOT / "archive_v1" / "results"]
RESULT_EXTS = {".csv", ".mat", ".png", ".pdf", ".log", ".txt"}


def ensure_out() -> None:
    OUT.mkdir(exist_ok=True)


def rel(path: Path) -> str:
    try:
        return str(path.relative_to(ROOT))
    except ValueError:
        return str(path)


def read_csv(path: str | Path) -> list[dict[str, str]]:
    p = ROOT / path if isinstance(path, str) else path
    if not p.exists():
        return []
    with p.open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def write_csv(path: Path, rows: list[dict[str, object]], fields: list[str] | None = None) -> None:
    if fields is None:
        fields = []
        for row in rows:
            for key in row:
                if key not in fields:
                    fields.append(key)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k, "") for k in fields})


def write_md(name: str, lines: list[str]) -> None:
    path = OUT / name
    text = "\n".join(lines).rstrip() + "\n"
    path.write_text(text, encoding="utf-8")


def fnum(value: object, digits: int = 6) -> str:
    try:
        x = float(value)
    except (TypeError, ValueError):
        return str(value)
    if math.isnan(x):
        return "NaN"
    if abs(x) >= 1000 or (0 < abs(x) < 1e-4):
        return f"{x:.{digits}e}"
    return f"{x:.{digits}g}"


def to_float(value: object, default: float = math.nan) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def boolish(value: object) -> bool:
    s = str(value).strip().lower()
    return s in {"1", "true", "yes", "pass", "passed"}


def md_table(rows: list[dict[str, object]], fields: list[str], limit: int | None = None) -> list[str]:
    if limit is not None:
        rows = rows[:limit]
    if not rows:
        return ["No rows available."]
    out = ["| " + " | ".join(fields) + " |", "| " + " | ".join(["---"] * len(fields)) + " |"]
    for row in rows:
        vals = []
        for field in fields:
            val = row.get(field, "")
            if isinstance(val, float):
                vals.append(fnum(val))
            else:
                vals.append(str(val))
        out.append("| " + " | ".join(vals) + " |")
    return out


def description_for(path: Path) -> str:
    name = path.name.lower()
    stem = path.stem.lower()
    if "theta_estimates" in name or "model_summary" in name:
        return "Learned qLPV coefficient estimates and fit diagnostics."
    if "theta_uncertainty" in name or "uncertainty" in name:
        return "Parameter/residual uncertainty bounds or uncertainty calibration artifact."
    if "kbank" in name or "controller_bank" in name:
        return "Controller-bank artifact or local synthesis summary."
    if "baseline" in name:
        return "Baseline controller design summary."
    if "closed_loop" in name or "summary_table" in name:
        return "Nonlinear closed-loop simulation metrics or saved simulation signals."
    if "robust" in name:
        return "Robust stability/performance analysis artifact."
    if "monte_carlo" in name:
        return "Monte Carlo nonlinear validation artifact."
    if "frozen" in name:
        return "Frozen-time scheduled-controller analysis artifact."
    if "coverage" in name:
        return "Data coverage diagnostic over state, input, and scheduling ranges."
    if "weight_sweep" in name:
        return "Validation-based weight tuning sweep."
    if "reduction" in name or "order" in name:
        return "Controller order reduction diagnostic."
    if "open_loop" in name:
        return "Open-loop trajectory figure or data artifact."
    if "derivative" in name or "qlpv_fit" in name:
        return "Derivative estimation or qLPV fit figure."
    if "tracking" in name:
        return "Closed-loop tracking figure."
    if "control_effort" in name:
        return "Closed-loop control effort figure."
    if "phase" in name:
        return "Closed-loop phase portrait figure."
    if "environment" in name:
        return "MATLAB/toolbox environment artifact."
    if path.suffix.lower() == ".log":
        return "Console log from a MATLAB batch run."
    if path.suffix.lower() == ".mat":
        return "MATLAB binary data artifact."
    if path.suffix.lower() in {".png", ".pdf"}:
        return f"Figure artifact: {stem}."
    return "Generated result artifact."


def build_inventory() -> list[dict[str, object]]:
    rows = []
    seen = set()
    for base in RESULT_DIRS:
        if not base.exists():
            continue
        for p in sorted(base.rglob("*")):
            if p.is_file() and p.suffix.lower() in RESULT_EXTS:
                rp = rel(p)
                if rp in seen:
                    continue
                seen.add(rp)
                used = "yes"
                if p.suffix.lower() == ".log":
                    used = "supporting only"
                rows.append({
                    "file_path": rp,
                    "file_type": p.suffix.lower().lstrip("."),
                    "short_description": description_for(p),
                    "used_in_explanation": used,
                })
    write_csv(OUT / "file_inventory.csv", rows, ["file_path", "file_type", "short_description", "used_in_explanation"])
    return rows


def parse_v1_rmse() -> tuple[float, float]:
    report = ROOT / "results" / "summary_report.txt"
    if not report.exists():
        report = ROOT / "archive_v1" / "results" / "summary_report.txt"
    if not report.exists():
        return math.nan, math.nan
    text = report.read_text(encoding="utf-8", errors="replace")
    m = re.search(r"Train/Test RMSE:\s*([0-9.eE+-]+)\s*/\s*([0-9.eE+-]+)", text)
    if not m:
        return math.nan, math.nan
    return float(m.group(1)), float(m.group(2))


def group_mean(rows: list[dict[str, str]], key: str, fields: list[str]) -> dict[str, dict[str, float]]:
    acc: dict[str, dict[str, list[float]]] = defaultdict(lambda: defaultdict(list))
    for row in rows:
        k = row.get(key, "")
        for field in fields:
            x = to_float(row.get(field))
            if math.isfinite(x):
                acc[k][field].append(x)
    out: dict[str, dict[str, float]] = {}
    for k, vals in acc.items():
        out[k] = {field: mean(v) for field, v in vals.items() if v}
    return out


def load_all() -> dict[str, list[dict[str, str]]]:
    return {
        "v1_theta": read_csv("results/data/theta_estimates.csv"),
        "v1_unc": read_csv("results/data/theta_uncertainty.csv"),
        "v1_kbank": read_csv("results/data/Kbank_summary.csv"),
        "v1_baseline": read_csv("results/data/baseline_summary.csv"),
        "v1_closed": read_csv("results/data/closed_loop_metrics.csv"),
        "v1_robust": read_csv("results/data/robustness_summary.csv"),
        "v2_model": read_csv("results_v2/tables/model_summary_v2.csv"),
        "v2_model_oracle": read_csv("results_v2/tables/model_summary_oracle.csv"),
        "v2_model_noisy": read_csv("results_v2/tables/model_summary_noisy.csv"),
        "v2_unc": read_csv("results_v2/tables/uncertainty_summary_v2.csv"),
        "v2_unc_cal": read_csv("results_v2/tables/uncertainty_calibration.csv"),
        "v2_full": read_csv("results_v2/tables/controller_bank_full_summary.csv"),
        "v2_reduced": read_csv("results_v2/tables/controller_bank_reduced_summary.csv"),
        "v2_reduce": read_csv("results_v2/tables/controller_reduction_summary.csv"),
        "v2_baseline": read_csv("results_v2/tables/baseline_summary_v2.csv"),
        "v2_closed": read_csv("results_v2/tables/closed_loop_metrics_v2.csv"),
        "v2_mc": read_csv("results_v2/tables/monte_carlo_summary.csv"),
        "v2_paper": read_csv("results_v2/tables/paper_main_table_v2.csv"),
        "v2_robust": read_csv("results_v2/tables/robustness_summary_v2.csv"),
        "v2_weight": read_csv("results_v2/tables/weight_sweep_summary.csv"),
        "v2_frozen": read_csv("results_v2/tables/frozen_scheduled_analysis.csv"),
        "v2_coverage_noisy": read_csv("results_v2/tables/data_coverage_noisy.csv"),
        "v2_coverage_oracle": read_csv("results_v2/tables/data_coverage_oracle.csv"),
        "v2_coverage_mismatch": read_csv("results_v2/tables/data_coverage_mismatch.csv"),
    }


def add_num(rows: list[dict[str, object]], category: str, item: str, subgroup: str, metric: str, value: object, source: str) -> None:
    rows.append({
        "category": category,
        "item": item,
        "subgroup": subgroup,
        "metric": metric,
        "value": value,
        "source": source,
    })


def build_numeric_summary(data: dict[str, list[dict[str, str]]]) -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []
    tr_rmse, te_rmse = parse_v1_rmse()
    add_num(rows, "v1_model", "qLPV derivative fit", "train", "RMSE", tr_rmse, "results/summary_report.txt")
    add_num(rows, "v1_model", "qLPV derivative fit", "test", "RMSE", te_rmse, "results/summary_report.txt")
    for r in data["v1_theta"]:
        p = r.get("parameter", "")
        for m in ["estimate", "true_value", "error"]:
            add_num(rows, "v1_model", p, "", m, r.get(m, ""), "results/data/theta_estimates.csv")
    for r in data["v1_unc"]:
        p = r.get("parameter", "")
        for m in ["ci_low", "ci_high", "abs_radius", "rel_radius"]:
            add_num(rows, "v1_uncertainty", p, "", m, r.get(m, ""), "results/data/theta_uncertainty.csv")
    for r in data["v1_kbank"]:
        subgroup = "rho=" + fnum(r.get("rho", ""))
        for m in ["controller_order", "CLperf", "controller_stable"]:
            add_num(rows, "v1_controller_bank", "scheduled_mu_bank local", subgroup, m, r.get(m, ""), "results/data/Kbank_summary.csv")
    for r in data["v1_baseline"]:
        for m in ["controller_order", "CLperf", "controller_stable"]:
            add_num(rows, "v1_baseline", r.get("name", ""), "", m, r.get(m, ""), "results/data/baseline_summary.csv")
    for r in data["v1_closed"]:
        item = r.get("controller", "")
        subgroup = r.get("scenario", "")
        for m in ["rms_tracking_error", "max_abs_tracking_error", "rms_control", "max_abs_control", "settling_time", "saturation_fraction", "stable"]:
            add_num(rows, "v1_closed_loop", item, subgroup, m, r.get(m, ""), "results/data/closed_loop_metrics.csv")
    for r in data["v1_robust"]:
        subgroup = "rho=" + fnum(r.get("rho", ""))
        for m in ["robust_stability_margin", "robust_performance_margin", "musyn_CLperf"]:
            add_num(rows, "v1_robustness", r.get("controller", ""), subgroup, m, r.get(m, ""), "results/data/robustness_summary.csv")

    for key in ["v2_model_oracle", "v2_model_noisy", "v2_model"]:
        source = {
            "v2_model_oracle": "results_v2/tables/model_summary_oracle.csv",
            "v2_model_noisy": "results_v2/tables/model_summary_noisy.csv",
            "v2_model": "results_v2/tables/model_summary_v2.csv",
        }[key]
        for r in data[key]:
            mode = r.get("mode", "noisy" if key == "v2_model" else "")
            p = r.get("parameter", "")
            for m in ["estimate", "true_value", "error", "train_rmse", "validation_rmse", "test_rmse"]:
                if m in r:
                    add_num(rows, "v2_model", p, mode, m, r.get(m, ""), source)
    for r in data["v2_unc"]:
        p = r.get("parameter", "")
        for m in ["nominal", "ci_low", "ci_high", "relative_radius", "validation_coverage", "test_coverage"]:
            add_num(rows, "v2_uncertainty", p, "noisy", m, r.get(m, ""), "results_v2/tables/uncertainty_summary_v2.csv")
    for r in data["v2_weight"]:
        for m in ["score", "mean_rms_tracking", "mean_rms_control", "mean_saturation", "controller_order", "CLperf"]:
            add_num(rows, "v2_weight_tuning", r.get("candidate", ""), "", m, r.get(m, ""), "results_v2/tables/weight_sweep_summary.csv")
    for key, source in [("v2_full", "results_v2/tables/controller_bank_full_summary.csv"), ("v2_reduced", "results_v2/tables/controller_bank_reduced_summary.csv")]:
        for r in data[key]:
            subgroup = "rho=" + fnum(r.get("rho", ""))
            for m in ["controller_order", "CLperf"]:
                add_num(rows, "v2_controller_bank", key, subgroup, m, r.get(m, ""), source)
    for r in data["v2_reduce"]:
        subgroup = "rho=" + fnum(r.get("rho", ""))
        for m in ["original_order", "selected_order", "strict_pass", "rel_norm_degradation", "max_step_degradation"]:
            add_num(rows, "v2_controller_reduction", "scheduled_mu_bank", subgroup, m, r.get(m, ""), "results_v2/tables/controller_reduction_summary.csv")
    for r in data["v2_closed"]:
        item = r.get("controller", "")
        subgroup = r.get("scenario", "")
        for m in ["rms_tracking_error_raw", "rms_tracking_error_command", "rms_tracking_error_after_transient", "max_abs_tracking_error", "rms_control", "max_abs_control", "saturation_fraction", "stable"]:
            add_num(rows, "v2_closed_loop", item, subgroup, m, r.get(m, ""), "results_v2/tables/closed_loop_metrics_v2.csv")
    for r in data["v2_mc"]:
        item = r.get("controller", "")
        for m in ["success_rate", "median_rms_tracking", "mean_rms_tracking", "p90_rms_tracking", "worst_rms_tracking", "median_rms_control", "saturation_fraction", "envelope_violations", "solver_failures"]:
            add_num(rows, "v2_monte_carlo", item, "", m, r.get(m, ""), "results_v2/tables/monte_carlo_summary.csv")
    for r in data["v2_robust"]:
        subgroup = "rho=" + fnum(r.get("rho", ""))
        for m in ["robust_stability_lower", "robust_stability_upper", "robust_performance_lower", "robust_performance_upper", "robust_stability_pass", "robust_performance_pass"]:
            add_num(rows, "v2_robustness", "scheduled_mu_bank local", subgroup, m, r.get(m, ""), "results_v2/tables/robustness_summary_v2.csv")
    for mode_key, source in [
        ("v2_coverage_oracle", "results_v2/tables/data_coverage_oracle.csv"),
        ("v2_coverage_noisy", "results_v2/tables/data_coverage_noisy.csv"),
        ("v2_coverage_mismatch", "results_v2/tables/data_coverage_mismatch.csv"),
    ]:
        for r in data[mode_key]:
            item = mode_key.replace("v2_coverage_", "")
            subgroup = r.get("set", "")
            for m in ["x1_min", "x1_max", "x2_min", "x2_max", "u_min", "u_max", "rho_max", "n_samples", "frac_outside_train_rho"]:
                add_num(rows, "v2_data_coverage", item, subgroup, m, r.get(m, ""), source)
    write_csv(OUT / "main_numeric_summary.csv", rows, ["category", "item", "subgroup", "metric", "value", "source"])
    return rows


def controller_rankings(data: dict[str, list[dict[str, str]]]) -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []
    v1 = group_mean(data["v1_closed"], "controller", ["rms_tracking_error", "rms_control", "saturation_fraction", "stable"])
    v1_orders = {r.get("name", ""): r.get("controller_order", "") for r in data["v1_baseline"]}
    v1_orders["scheduled_mu_bank"] = fnum(mean([to_float(r.get("controller_order")) for r in data["v1_kbank"]]))
    for ctrl, vals in sorted(v1.items(), key=lambda kv: kv[1].get("rms_tracking_error", math.inf)):
        rows.append({
            "version": "v1",
            "controller": ctrl,
            "mean_rms_tracking": vals.get("rms_tracking_error", ""),
            "median_rms_tracking": "",
            "p90_rms_tracking": "",
            "mean_or_median_rms_control": vals.get("rms_control", ""),
            "saturation_fraction": vals.get("saturation_fraction", ""),
            "success_rate": vals.get("stable", ""),
            "controller_order": v1_orders.get(ctrl, ""),
            "rank_basis": "mean over four v1 nonlinear scenarios",
        })
    orders = {r.get("controller", ""): r.get("controller_order", "") for r in data["v2_paper"]}
    for r in sorted(data["v2_mc"], key=lambda x: to_float(x.get("median_rms_tracking"))):
        ctrl = r.get("controller", "")
        rows.append({
            "version": "v2",
            "controller": ctrl,
            "mean_rms_tracking": r.get("mean_rms_tracking", ""),
            "median_rms_tracking": r.get("median_rms_tracking", ""),
            "p90_rms_tracking": r.get("p90_rms_tracking", ""),
            "mean_or_median_rms_control": r.get("median_rms_control", ""),
            "saturation_fraction": r.get("saturation_fraction", ""),
            "success_rate": r.get("success_rate", ""),
            "controller_order": orders.get(ctrl, ""),
            "rank_basis": "Monte Carlo median RMS tracking, with control and saturation as secondary metrics",
        })
    write_csv(OUT / "controller_ranking.csv", rows, [
        "version", "controller", "mean_rms_tracking", "median_rms_tracking", "p90_rms_tracking",
        "mean_or_median_rms_control", "saturation_fraction", "success_rate", "controller_order", "rank_basis",
    ])
    return rows


def robust_statement(data: dict[str, list[dict[str, str]]]) -> tuple[str, str]:
    if data["v2_robust"]:
        stab_pass = all(boolish(r.get("robust_stability_pass")) for r in data["v2_robust"])
        perf_pass = all(boolish(r.get("robust_performance_pass")) for r in data["v2_robust"])
        stab_lbs = [to_float(r.get("robust_stability_lower")) for r in data["v2_robust"]]
        perf_ubs = [to_float(r.get("robust_performance_upper")) for r in data["v2_robust"]]
        return (
            f"v2 robust stability lower bounds range from {fnum(min(stab_lbs))} to {fnum(max(stab_lbs))}; pass={int(stab_pass)}.",
            f"v2 robust performance upper bounds range from {fnum(min(perf_ubs))} to {fnum(max(perf_ubs))}; pass={int(perf_pass)}.",
        )
    return ("v2 robustness table was not found.", "v2 robust performance table was not found.")


def claim_support(data: dict[str, list[dict[str, str]]]) -> list[dict[str, object]]:
    v1_mean = group_mean(data["v1_closed"], "controller", ["rms_tracking_error", "rms_control", "saturation_fraction"])
    v2_mc = {r.get("controller", ""): r for r in data["v2_mc"]}
    v2_robust = data["v2_robust"]
    stab_all = bool(v2_robust) and all(boolish(r.get("robust_stability_pass")) for r in v2_robust)
    perf_all = bool(v2_robust) and all(boolish(r.get("robust_performance_pass")) for r in v2_robust)
    rows = [
        {
            "claim": "The qLPV model accurately represents the nonlinear plant in the oracle setting.",
            "supported_by": "v1 derivative RMSE and v2 oracle coefficient table.",
            "evidence_strength": "strong",
            "caveats": "This is strongest when true derivatives and the exact rho=x1^2 structure are used.",
            "safe_wording_for_paper": "In the oracle setting, the known qLPV structure recovers the nonlinear benchmark dynamics to near numerical accuracy.",
            "unsafe_wording_to_avoid": "The learning method will recover exact qLPV models for arbitrary nonlinear systems.",
        },
        {
            "claim": "The learned noisy-data coefficients remain close to the true coefficients.",
            "supported_by": "results_v2/tables/model_summary_v2.csv.",
            "evidence_strength": "strong",
            "caveats": "The structure is known and the benchmark is intentionally compatible with rho=x1^2.",
            "safe_wording_for_paper": "For the noisy v2 data, the four qLPV coefficients remain close to the true values.",
            "unsafe_wording_to_avoid": "The estimator is unbiased for all nonlinear plants.",
        },
        {
            "claim": "The uncertainty intervals contain the true parameters.",
            "supported_by": "v1 theta_uncertainty and v2 uncertainty_summary values.",
            "evidence_strength": "moderate",
            "caveats": "v1 uses a uniform 4 percent relative radius. v2 is calibrated to validation residual coverage but still depends on derivative filtering.",
            "safe_wording_for_paper": "The reported intervals contain the true benchmark coefficients in the generated experiments.",
            "unsafe_wording_to_avoid": "The uncertainty set is a formal set-membership certificate.",
        },
        {
            "claim": "Local mu controllers were synthesized over the rho grid.",
            "supported_by": "Kbank_summary.csv and controller_bank_full_summary.csv.",
            "evidence_strength": "strong",
            "caveats": "Synthesis is local and frozen-time at grid points.",
            "safe_wording_for_paper": "Local robust controllers were synthesized at each scheduling grid point.",
            "unsafe_wording_to_avoid": "A single globally certified LPV mu controller was synthesized.",
        },
        {
            "claim": "The v2 reduced controller bank preserves the local design adequately.",
            "supported_by": "controller_reduction_summary.csv: strict_pass=1 at all seven rho points.",
            "evidence_strength": "moderate",
            "caveats": "The acceptance test is nominal frozen-time and step/norm based, not a formal nonlinear robust certificate.",
            "safe_wording_for_paper": "Balanced reduction produced fourth-order local controllers that passed the implemented local validation checks.",
            "unsafe_wording_to_avoid": "Order reduction preserves all robust nonlinear guarantees.",
        },
        {
            "claim": "The scheduled mu bank stabilizes the nonlinear plant in tested scenarios.",
            "supported_by": "closed_loop_metrics_v2.csv and monte_carlo_summary.csv stable/success flags.",
            "evidence_strength": "moderate",
            "caveats": "This is empirical nonlinear validation over the generated scenarios and Monte Carlo cases.",
            "safe_wording_for_paper": "The scheduled bank was stable in all generated nonlinear test and Monte Carlo cases.",
            "unsafe_wording_to_avoid": "The scheduled bank is globally stable for all admissible nonlinear trajectories.",
        },
        {
            "claim": "The scheduled mu bank uses less RMS control than baselines in v1.",
            "supported_by": f"v1 closed-loop means: scheduled={fnum(v1_mean.get('scheduled_mu_bank', {}).get('rms_control', math.nan))}.",
            "evidence_strength": "strong",
            "caveats": "This is based on the four v1 scenarios and their averaging.",
            "safe_wording_for_paper": "In v1, the scheduled bank had the lowest mean RMS control among the compared controllers.",
            "unsafe_wording_to_avoid": "The scheduled bank always minimizes control effort.",
        },
        {
            "claim": "PID outperforms the scheduled mu bank in nominal v1 tracking RMS.",
            "supported_by": f"v1 closed-loop means: PID={fnum(v1_mean.get('classical_pid', {}).get('rms_tracking_error', math.nan))}, scheduled={fnum(v1_mean.get('scheduled_mu_bank', {}).get('rms_tracking_error', math.nan))}.",
            "evidence_strength": "strong",
            "caveats": "PID uses more control and has less systematic uncertainty treatment.",
            "safe_wording_for_paper": "PID achieves lower nominal mean RMS tracking in v1, while the scheduled bank uses less control.",
            "unsafe_wording_to_avoid": "The proposed controller dominates PID on all metrics.",
        },
        {
            "claim": "Local robust stability is certified at v2 frozen grid points.",
            "supported_by": "robustness_summary_v2.csv robust_stability_pass column.",
            "evidence_strength": "strong" if stab_all else "weak",
            "caveats": "The certificate applies to the modeled uncertain frozen local interconnections.",
            "safe_wording_for_paper": "For the modeled uncertainty, robust stability passes at the frozen v2 grid points.",
            "unsafe_wording_to_avoid": "Robust stability margins prove global nonlinear LPV stability.",
        },
        {
            "claim": "Robust performance is fully certified.",
            "supported_by": "robustness_summary_v2.csv robust_performance_pass column.",
            "evidence_strength": "unsupported" if not perf_all else "strong",
            "caveats": "v2 robust performance upper bounds are below one, so the implemented logic labels them certified fail.",
            "safe_wording_for_paper": "Robust performance was not certified by the implemented robustperf margin test.",
            "unsafe_wording_to_avoid": "The controller has certified robust performance over the uncertainty set.",
        },
        {
            "claim": "The current method is not a formal global nonlinear LPV mu theorem.",
            "supported_by": "Implementation architecture: local gridded synthesis, output blending, empirical nonlinear validation.",
            "evidence_strength": "strong",
            "caveats": "A formal theorem would require additional embedding, scheduling-rate, invariant-set, and interpolation analysis.",
            "safe_wording_for_paper": "The prototype provides frozen-grid robust evidence and nonlinear simulation evidence, not a global nonlinear certificate.",
            "unsafe_wording_to_avoid": "Fully certified nonlinear LPV mu synthesis.",
        },
    ]
    write_csv(OUT / "claim_support_matrix.csv", rows, [
        "claim", "supported_by", "evidence_strength", "caveats", "safe_wording_for_paper", "unsafe_wording_to_avoid",
    ])
    return rows


def figure_groups() -> dict[str, list[Path]]:
    groups: dict[str, list[Path]] = defaultdict(list)
    for base in [ROOT / "results" / "figures", ROOT / "results_v2" / "figures"]:
        if not base.exists():
            continue
        for p in sorted(base.iterdir()):
            if p.suffix.lower() in {".png", ".pdf"}:
                groups[rel(p.with_suffix(""))].append(p)
    return dict(sorted(groups.items()))


def table_files() -> list[Path]:
    files = []
    for base in [ROOT / "results", ROOT / "results_v2"]:
        if base.exists():
            files.extend(sorted(base.rglob("*.csv")))
    return files


def main_findings(data: dict[str, list[dict[str, str]]]) -> dict[str, object]:
    v1_means = group_mean(data["v1_closed"], "controller", ["rms_tracking_error", "rms_control", "saturation_fraction"])
    v2_mc = {r.get("controller", ""): r for r in data["v2_mc"]}
    selected_weight = data["v2_weight"][0] if data["v2_weight"] else {}
    reductions = data["v2_reduce"]
    full_orders = [to_float(r.get("original_order")) for r in reductions if math.isfinite(to_float(r.get("original_order")))]
    red_orders = [to_float(r.get("selected_order")) for r in reductions if math.isfinite(to_float(r.get("selected_order")))]
    return {
        "v1_means": v1_means,
        "v2_mc": v2_mc,
        "selected_weight": selected_weight,
        "full_order_mean": mean(full_orders) if full_orders else math.nan,
        "full_order_min": min(full_orders) if full_orders else math.nan,
        "full_order_max": max(full_orders) if full_orders else math.nan,
        "reduced_order_mean": mean(red_orders) if red_orders else math.nan,
        "reduced_order_min": min(red_orders) if red_orders else math.nan,
        "reduced_order_max": max(red_orders) if red_orders else math.nan,
    }


def results_explanation(data: dict[str, list[dict[str, str]]], inventory: list[dict[str, object]]) -> None:
    mf = main_findings(data)
    v1 = mf["v1_means"]
    v2_mc = mf["v2_mc"]
    robust_stab, robust_perf = robust_statement(data)
    lines = [
        "# Results Explanation",
        "",
        f"Generated from existing result artifacts on {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}. No full `run_all` or `run_all_v2` rerun was performed for this explanation package.",
        "",
        "## Scope",
        "",
        "This repository implements a reproducible MATLAB prototype for a learned uncertain qLPV model with a gridded gain-scheduled mu-controller bank. Both the original v1 result folder and the improved v2 result folder were found. The v2 folder is treated as the main result because it contains noisy-data learning, validation-based uncertainty calibration, weight tuning, order reduction, frozen scheduled analysis, Monte Carlo validation, and explicit robust pass/fail labels. The v1 folder is still explained because it documents the first working implementation and exposes useful baseline issues.",
        "",
        "## Result folders found",
        "",
    ]
    for folder in ["results", "results_v2", "archive_v1/results"]:
        p = ROOT / folder
        lines.append(f"- `{folder}`: {'found' if p.exists() else 'not found'}")
    lines += [
        "",
        "## Inventory summary",
        "",
        f"The file inventory contains {len(inventory)} result artifacts. It is saved as `results_explained/file_inventory.csv`.",
        "",
        "## Main numerical findings",
        "",
        "### v1 model learning",
        "",
    ]
    tr_rmse, te_rmse = parse_v1_rmse()
    lines.append(f"- v1 derivative RMSE: train {fnum(tr_rmse)}, test {fnum(te_rmse)}.")
    for r in data["v1_theta"]:
        lines.append(f"- `{r.get('parameter')}` estimate {fnum(r.get('estimate'))}, true {fnum(r.get('true_value'))}, error {fnum(r.get('error'))}.")
    rels = [to_float(r.get("rel_radius")) for r in data["v1_unc"]]
    if rels:
        lines.append(f"- v1 relative uncertainty radii are {', '.join(fnum(x) for x in rels)}. These are a uniform 4 percent radius in the generated table.")
    lines += [
        "",
        "The v1 derivative fit is almost exact. This is a useful sanity check, but it is also a warning: the benchmark was selected so the cubic stiffness is exactly qLPV under rho=x1^2, and the v1 workflow used oracle-style derivative information. It should not be presented as evidence that arbitrary nonlinear dynamics have been learned from noisy data.",
        "",
        "### v1 controller and closed-loop results",
        "",
    ]
    if data["v1_kbank"]:
        orders = [to_float(r.get("controller_order")) for r in data["v1_kbank"]]
        perfs = [to_float(r.get("CLperf")) for r in data["v1_kbank"]]
        lines.append(f"- Local v1 mu controller orders range from {fnum(min(orders))} to {fnum(max(orders))}; CLperf ranges from {fnum(min(perfs))} to {fnum(max(perfs))}.")
    for ctrl in sorted(v1):
        vals = v1[ctrl]
        lines.append(f"- `{ctrl}` mean RMS tracking {fnum(vals.get('rms_tracking_error'))}, mean RMS control {fnum(vals.get('rms_control'))}, mean saturation fraction {fnum(vals.get('saturation_fraction'))}.")
    lines += [
        "",
        "The v1 result is not a complete win for the proposed method. PID has the lowest mean nominal RMS tracking error in v1. The scheduled mu bank and the single robust LTI mu controller have similar tracking RMS, while the scheduled bank uses the lowest mean RMS control. The nominal mid-rho H-infinity controller has low synthesis CLperf but poor nonlinear tracking, which indicates a local-design or sign/tracking-convention sensitivity that v2 addresses more explicitly.",
        "",
        "### v2 learning and uncertainty",
        "",
    ]
    if data["v2_model"]:
        first = data["v2_model"][0]
        lines.append(f"- v2 noisy derivative RMSE: train {fnum(first.get('train_rmse'))}, validation {fnum(first.get('validation_rmse'))}, test {fnum(first.get('test_rmse'))}.")
        for r in data["v2_model"]:
            lines.append(f"- `{r.get('parameter')}` estimate {fnum(r.get('estimate'))}, true {fnum(r.get('true_value'))}, error {fnum(r.get('error'))}.")
    if data["v2_unc"]:
        cov_v = data["v2_unc"][0].get("validation_coverage")
        cov_t = data["v2_unc"][0].get("test_coverage")
        rels = [to_float(r.get("relative_radius")) for r in data["v2_unc"]]
        lines.append(f"- v2 calibrated coverage: validation {fnum(cov_v)}, test {fnum(cov_t)}; relative radii range from {fnum(min(rels))} to {fnum(max(rels))}.")
    lines += [
        "",
        "Unlike v1, v2's main model uses noisy data and estimated derivatives. The coefficient errors are larger than in the oracle case, but the estimates remain close to the true benchmark coefficients. The uncertainty radii are no longer the same for every parameter. They combine bootstrap information, a floor, a cap, and validation residual coverage.",
        "",
        "### v2 synthesis, reduction, and validation",
        "",
    ]
    sw = mf["selected_weight"]
    if sw:
        lines.append(f"- Selected v2 weight candidate: `{sw.get('candidate')}` with validation score {fnum(sw.get('score'))}, mean validation RMS tracking {fnum(sw.get('mean_rms_tracking'))}, mean RMS control {fnum(sw.get('mean_rms_control'))}, and CLperf {fnum(sw.get('CLperf'))}.")
    lines.append(f"- v2 local full-order controllers were reduced from order range {fnum(mf['full_order_min'])}-{fnum(mf['full_order_max'])} to order range {fnum(mf['reduced_order_min'])}-{fnum(mf['reduced_order_max'])}.")
    if data["v2_mc"]:
        for ctrl in sorted(v2_mc, key=lambda c: to_float(v2_mc[c].get("median_rms_tracking"))):
            r = v2_mc[ctrl]
            lines.append(f"- `{ctrl}` Monte Carlo success rate {fnum(r.get('success_rate'))}, median RMS tracking {fnum(r.get('median_rms_tracking'))}, p90 RMS tracking {fnum(r.get('p90_rms_tracking'))}, median RMS control {fnum(r.get('median_rms_control'))}, saturation fraction {fnum(r.get('saturation_fraction'))}.")
    lines += [
        "",
        "The v2 scheduled bank is competitive with PID but does not dominate it on all nominal tracking metrics. In the Monte Carlo summary, PID has the lowest median RMS tracking, but it uses substantially larger median RMS control and has a higher saturation fraction. The reduced scheduled bank has much lower order than the full bank and nearly the same Monte Carlo performance as the full bank.",
        "",
        "### Robustness",
        "",
        f"- {robust_stab}",
        f"- {robust_perf}",
        "",
        "The robust stability result is a frozen-grid statement about the modeled uncertain local plants. It is not a global nonlinear LPV certificate. The robust performance result should be stated as not certified in v2 because the implemented pass/fail logic reports robust performance failure at all local grid points.",
        "",
        "## Potential issues found",
        "",
        "### v1 train/test trajectories are too similar",
        "",
        "- Evidence: the v1 open-loop input figure overlays train and test inputs that are visually nearly identical.",
        "- Why it matters: similar excitation can make test error optimistic and does not probe extrapolation or independent validation.",
        "- Recommended fix: use independent train/validation/test seeds and trajectory families, as in the v2 data generator.",
        "",
        "### v1 derivative fit is oracle-like",
        "",
        "- Evidence: v1 train/test derivative RMSE values are approximately 0.0056 and 0.0064 and the scatter plot lies almost exactly on the diagonal.",
        "- Why it matters: the result is mainly a sanity check for a known qLPV embedding, not a hard noisy-system identification result.",
        "- Recommended fix: report v2 noisy-data derivative estimation and residual diagnostics as the main learning result.",
        "",
        "### v1 PID controller_stable flag is misleading",
        "",
        "- Evidence: v1 `baseline_summary.csv` marks `classical_pid` with controller_stable=0, while closed-loop simulations are stable.",
        "- Why it matters: a PID controller can contain an integrator, so internal controller stability is not the same as closed-loop stability.",
        "- Recommended fix: use separate `controller_internal_stable`, `nominal_closed_loop_stable`, and `nonlinear_sim_stable` fields, as in v2.",
        "",
        "### Nominal H-infinity has good synthesis CLperf but poor v1 nonlinear tracking",
        "",
        "- Evidence: v1 nominal H-infinity CLperf is about 0.716, but mean nonlinear RMS tracking is about 0.477.",
        "- Why it matters: local synthesis performance around one operating point may not transfer to large nonlinear excursions or mismatched tracking conventions.",
        "- Recommended fix: use the explicit tracking generalized plant and linear sanity checks, as in v2.",
        "",
        "### Robust performance margins were easy to misread",
        "",
        "- Evidence: v1 robust performance margins are below one, and v2 labels robust performance as `certified_fail_upper_bound_lt_1`.",
        "- Why it matters: CLperf from `musyn` and robust-performance margins from `robustperf` are not interchangeable.",
        "- Recommended fix: retain separate columns for `musyn` CLperf, robust stability bounds, robust performance bounds, and pass/fail labels.",
        "",
        "### Controller-bank interpolation is practical but not a proof",
        "",
        "- Evidence: the implementation runs all local controllers in parallel and blends their outputs using interpolation weights.",
        "- Why it matters: output blending avoids direct interpolation of different-order state-space matrices, but it does not by itself prove global LPV stability.",
        "- Recommended fix: use frozen dense-grid analysis, scheduling-rate analysis, and eventually formal LPV/IQC certification.",
        "",
        "### v1 controller orders are high",
        "",
        "- Evidence: v1 local controller orders range from 41 to 63.",
        "- Why it matters: high-order controllers are harder to interpret, implement, and defend in a paper demo.",
        "- Recommended fix: use the v2 reduction workflow and report reduced-order validation.",
        "",
        "### Scenario averages mix different tasks",
        "",
        "- Evidence: v1 and v2 summary metrics average regulation, step, sine, chirp, random reference, perturbed, and noise cases.",
        "- Why it matters: a single mean can hide task-specific tradeoffs.",
        "- Recommended fix: report per-scenario tables plus aggregate statistics, and keep validation and final test scenarios separate.",
    ]
    write_md("RESULTS_EXPLANATION.md", lines)


def method_details(data: dict[str, list[dict[str, str]]]) -> None:
    lines = [
        "# Method Details",
        "",
        "## 1. Nonlinear benchmark plant",
        "",
        "The benchmark is a forced nonlinear mass-spring-damper system with cubic stiffness. The state is x=[x1, x2], where x1 is position and x2 is velocity. The input is u, the disturbance is d, and the measured output is y=x1.",
        "",
        "The plant is:",
        "",
        "```text",
        "x1_dot = x2",
        "x2_dot = -(k0/m)*x1 - (k3/m)*x1^3 - (c/m)*x2 + (b/m)*u + d/m",
        "y      = x1",
        "```",
        "",
        "The benchmark was chosen because it is nonlinear but has a transparent qLPV embedding. It is complex enough to demonstrate learning, uncertainty, local robust synthesis, and nonlinear closed-loop simulation, while still simple enough that the true parameters are known for validation.",
        "",
        "## 2. qLPV transformation",
        "",
        "The scheduling variable is rho=x1^2. Since x1^3=(x1^2)*x1=rho*x1, the cubic stiffness term can be represented as a scheduling-dependent linear coefficient on x1.",
        "",
        "The qLPV state-space form is:",
        "",
        "```text",
        "x_dot = A(rho) x + B u + Bd d",
        "A(rho) = [0, 1; theta1 + theta2*rho, theta3]",
        "B      = [0; theta4]",
        "Bd     = [0; 1/m]",
        "y      = [1, 0] x",
        "```",
        "",
        "The physical interpretation of the coefficients is:",
        "",
        "- theta1 = -k0/m, the linear stiffness coefficient.",
        "- theta2 = -k3/m, the cubic stiffness coefficient after qLPV scheduling.",
        "- theta3 = -c/m, the damping coefficient.",
        "- theta4 = b/m, the input gain.",
        "",
        "## 3. Learning",
        "",
        "The main regression model is:",
        "",
        "```text",
        "x2_dot = theta1*x1 + theta2*(rho*x1) + theta3*x2 + theta4*u",
        "```",
        "",
        "v1 uses an oracle-like clean setting. The derivative fit is almost perfect because the benchmark is exactly representable by the selected qLPV basis and the derivative information is effectively true or very clean. v2 keeps the same qLPV-compatible main model but adds noisy data, estimated derivatives, independent train/validation/test sets, model-discovery diagnostics, and rollout diagnostics.",
        "",
        "In v2, the generator creates independent trajectory sets with different seeds and mixed excitations: multisine, chirp-like, PRBS-like, filtered random, and burst multisine signals. The noisy mode adds measurement noise, velocity noise, and process disturbance. The mismatch mode also supports unmodeled actuator lag and weak nonlinear friction.",
        "",
        "## 4. Uncertainty",
        "",
        "v1 reports a uniform 4 percent relative radius for all four parameters. Because every parameter has exactly the same relative radius, this should be described as a conservative assigned floor or simple uncertainty envelope, not as a fully calibrated data-driven result.",
        "",
        "v2 uses a more data-driven calibration. It combines row bootstrap, residual bootstrap, trajectory bootstrap, interval expansion, a minimum relative floor, a maximum cap, and validation residual coverage. The final v2 calibration reaches validation coverage of 0.982066 and test coverage of 1 in the generated noisy-data table.",
        "",
        "In MATLAB Robust Control Toolbox, parameter uncertainty is represented using `ureal` blocks. Each coefficient is replaced by a real uncertain scalar over its learned interval. At a fixed rho grid point, the local uncertain state matrix contains `th1 + th2*rho` and `th3`, while the input matrix contains `th4`.",
        "",
        "## 5. Local uncertain plants",
        "",
        "The function `buildLocalPlants.m` builds frozen local plants on a rho grid. For each rho_i it constructs:",
        "",
        "```text",
        "A_i = [0, 1; th1 + th2*rho_i, th3]",
        "B_i = [0; th4]",
        "C_i = [1, 0]",
        "D_i = 0",
        "```",
        "",
        "This is a frozen-time LPV/LFT interpretation: rho is fixed while Robust Control Toolbox analyzes parametric uncertainty in the learned coefficients. The residual dynamic uncertainty weight is saved separately to keep the main synthesis interconnection transparent.",
        "",
        "## 6. Mu synthesis",
        "",
        "v1 uses a mixed-sensitivity `augw` style construction. v2 adds `buildTrackingGeneralizedPlant.m`, which explicitly defines the controller input as tracking error e=r-y-n and the controller output as u_fb=K(e). The generalized plant includes weighted tracking error and weighted control effort.",
        "",
        "The main performance weights are Wp for tracking/regulation and Wu for control effort. v2 searches candidate weights on validation scenarios and selects the first-ranked candidate from `weight_sweep_summary.csv`: `grid_10_1.5_0.03`.",
        "",
        "`musyn` performs D-K iteration. Its CLperf output is the best achieved robust performance for the synthesis problem. It is useful for synthesis comparison, but it is not the same as a separate `robustperf` certificate after controller reduction and closed-loop interconnection.",
        "",
        "High controller orders are expected because D-K iteration introduces D-scalings and H-infinity controllers whose order includes plant, weights, uncertainty scaling dynamics, and synthesis artifacts. In v1, local controller orders reach 63. In v2, balanced model reduction reduces every local controller to order 4 under the implemented validation checks.",
        "",
        "## 7. Scheduled controller bank",
        "",
        "The scheduled controller is implemented as a bank. All local controllers run in parallel and receive the same tracking error. Their scalar outputs are blended with nonnegative piecewise-linear interpolation weights alpha_i(rho) that sum to one.",
        "",
        "This avoids direct interpolation of state-space matrices from controllers with different orders. The tradeoff is that output blending is a practical gain-scheduling implementation, not a formal proof of global LPV stability. v2 adds frozen scheduled analysis of the actual blended controller as evidence, but not a theorem.",
        "",
        "## 8. Reference prefilter and feedforward",
        "",
        "v2 adds a two-degree-of-freedom structure. A second-order reference command filter smooths raw references and computes command derivatives. A learned nominal inverse feedforward uses the learned theta values:",
        "",
        "```text",
        "k0_over_b = -theta1/theta4",
        "k3_over_b = -theta2/theta4",
        "c_over_b  = -theta3/theta4",
        "m_over_b  = 1/theta4",
        "u_ff = m_over_b*rddot + c_over_b*rdot + k0_over_b*r + k3_over_b*r^3",
        "u = saturate(u_ff + u_fb)",
        "```",
        "",
        "The final comparisons must distinguish feedback-only performance from prefilter/feedforward-assisted performance. v2 includes scheduled-bank ablations for this reason.",
        "",
        "## 9. Baselines",
        "",
        "The compared controllers are: a nominal H-infinity controller at mid-rho, a single robust LTI mu controller with uncertain rho, a classical PID/PIDF controller, and in v2 the full and reduced scheduled mu banks. v2 separates controller internal stability from nominal closed-loop stability so that a PID integrator is not mislabeled as a failed controller.",
        "",
        "## 10. Nonlinear closed-loop simulation",
        "",
        "The final validation is performed on the original nonlinear plant, not on the learned qLPV synthesis model. The closed-loop ODE includes plant states and all controller states. Saturation is applied in nonlinear simulation with umax=8. v2 logs raw reference, command reference, output, feedback control, feedforward control, saturated control, rho, scheduling weights, disturbances, envelope violations, and stability flags.",
        "",
        "## 11. Robustness analysis",
        "",
        "`robstab` analyzes robust stability of an uncertain closed-loop model. `robustperf` analyzes robust performance. v2 stores lower and upper bounds and applies explicit pass/fail logic: lower bound greater than one is a certified pass; upper bound less than one is a certified fail; otherwise the result is indeterminate. The v2 local frozen-grid robust stability checks pass, but robust performance checks fail by this convention.",
    ]
    write_md("METHOD_DETAILS.md", lines)


def figure_explanation(data: dict[str, list[dict[str, str]]]) -> None:
    groups = figure_groups()
    v1_means = group_mean(data["v1_closed"], "controller", ["rms_tracking_error", "rms_control", "saturation_fraction"])
    lines = [
        "# Figure-by-Figure Explanation",
        "",
        "This file explains every PNG/PDF figure found under `results/figures` and `results_v2/figures`. PNG and PDF files with the same stem are treated as the same figure exported in two formats.",
        "",
    ]

    def section(stem: str, title: str, purpose: str, plotted: str, axes: str, observations: list[str], interpretation: str, supports: str, not_prove: str, limitation: str, caption: str) -> None:
        paths = [rel(p) for p in groups.get(stem, [])]
        lines.extend([
            f"## {Path(stem).name}",
            "",
            f"Files: {', '.join('`' + p + '`' for p in paths)}",
            "",
            f"Purpose: {purpose}",
            "",
            f"What is plotted: {plotted}",
            "",
            f"Axes: {axes}",
            "",
            "Key observations:",
        ])
        for obs in observations:
            lines.append(f"- {obs}")
        lines.extend([
            "",
            f"Interpretation: {interpretation}",
            "",
            f"What this supports: {supports}",
            "",
            f"What this does not prove: {not_prove}",
            "",
            f"Possible issue or limitation: {limitation}",
            "",
            f"Suggested paper caption: {caption}",
            "",
        ])

    section(
        "results/figures/01_open_loop_trajectories",
        "v1 open-loop trajectories",
        "Show the open-loop excitation and resulting state trajectories used for qLPV learning and testing.",
        "Training and test input, position, and velocity traces.",
        "Time in seconds on the horizontal axis; input u, position x1/y, and velocity x2 on the vertical axes.",
        [
            "The train and test input traces are visually very similar, which makes the v1 test set less convincing as an independent validation set.",
            "The position and velocity trajectories cover nonzero ranges, giving nontrivial rho=x1^2 variation.",
            "Excitation coverage matters because theta2 is only identifiable when rho*x1 varies enough relative to x1, x2, and u.",
        ],
        "The figure demonstrates that the benchmark was excited, but it also exposes the v1 independence weakness.",
        "The v1 learning data contain informative open-loop motion.",
        "It does not prove generalization to independent excitations or noisy measurements.",
        "Use v2 data coverage figures as the main paper evidence because v2 has independent train/validation/test trajectories.",
        "Open-loop input and state trajectories for the first implementation. The near overlap of train and test inputs motivates the independent v2 data split.",
    )
    tr_rmse, te_rmse = parse_v1_rmse()
    section(
        "results/figures/02_derivative_fit",
        "v1 derivative fit",
        "Visualize the learned qLPV derivative prediction against the target acceleration.",
        "Predicted x2_dot versus true x2_dot.",
        "True x2_dot on the horizontal axis; predicted x2_dot on the vertical axis.",
        [
            f"The points lie almost exactly on the diagonal; train RMSE is {fnum(tr_rmse)} and test RMSE is {fnum(te_rmse)}.",
            "This is expected because the plant is exactly representable by the chosen qLPV basis and v1 uses oracle-style derivative information.",
            "A diagonal scatter alone can look too perfect; residual versus rho and residual autocorrelation plots are better for paper credibility.",
        ],
        "This is a sanity check that the regression and qLPV embedding are implemented correctly.",
        "The known qLPV form can reproduce the cubic benchmark in the clean/oracle setting.",
        "It does not prove robustness to measurement noise, derivative-estimation error, or unmodeled dynamics.",
        "For a paper, pair this with v2 noisy derivative and residual diagnostics.",
        "Oracle qLPV derivative fit for the cubic stiffness benchmark, showing near-exact recovery under the known scheduling map.",
    )
    rels = [to_float(r.get("rel_radius")) for r in data["v1_unc"]]
    section(
        "results/figures/03_parameter_uncertainty",
        "v1 parameter uncertainty",
        "Compare learned qLPV coefficients with true values and reported uncertainty intervals.",
        "Four coefficients theta1, theta2, theta3, theta4 with estimated values, intervals, and true values.",
        "Coefficient index/name on the horizontal axis; coefficient value on the vertical axis.",
        [
            "The estimates nearly coincide with the true values.",
            f"The reported relative radii are {', '.join(fnum(x) for x in rels)}; this confirms the uniform 4 percent uncertainty envelope.",
            "theta2 is the scheduling-sensitive cubic stiffness coefficient and is central to the LPV interpretation.",
        ],
        "The plot shows accurate parameter recovery and a conservative uncertainty envelope in v1.",
        "The true parameters lie inside the displayed v1 intervals.",
        "Uniform 4 percent intervals should not be described as fully data-calibrated uncertainty.",
        "The v2 calibration table is a stronger source for data-driven uncertainty claims.",
        "Learned qLPV coefficients and conservative uncertainty intervals for the clean v1 data.",
    )
    section(
        "results/figures/04_local_synthesis_performance",
        "v1 local synthesis performance",
        "Show local mu synthesis performance across the v1 rho grid.",
        "CLperf values at rho=0, 0.625, 1.25, 1.875, and 2.5.",
        "rho grid on the horizontal axis; CLperf or fallback metric on the vertical axis.",
        [
            "CLperf is about 0.768 to 0.839 over the grid.",
            "There is a visible performance increase around rho=1.875, indicating a harder local synthesis point or stronger local dynamics.",
            "The associated controller orders are high, from 41 to 63, which should be discussed separately.",
        ],
        "The figure shows successful local robust synthesis over the scheduling grid but also highlights order and local-difficulty variation.",
        "Local controllers were synthesized at all v1 grid points.",
        "It does not certify the interpolated scheduled bank globally.",
        "CLperf is a synthesis metric and should not be confused with robustperf margin pass/fail.",
        "Local mu synthesis performance over the v1 scheduling grid.",
    )
    section(
        "results/figures/05_closed_loop_tracking",
        "v1 nonlinear tracking",
        "Compare nonlinear closed-loop tracking for scheduled mu, nominal H-infinity, single robust LTI mu, and PID.",
        "Reference trajectory and output trajectories for each controller in a representative scenario.",
        "Time on the horizontal axis; output y and reference on the vertical axis.",
        [
            "The scheduled mu bank tracks the reference without the large oscillation seen in the nominal H-infinity response.",
            "The nominal H-infinity controller performs poorly despite a low synthesis CLperf, suggesting limited validity away from mid-rho or a tracking-convention sensitivity.",
            "PID tracks well in nominal scenarios, which is reflected in its lower mean v1 RMS tracking error.",
        ],
        "The plot demonstrates nonlinear closed-loop behavior on the original plant, not only linear synthesis performance.",
        "The scheduled bank is empirically stable and has reasonable tracking in this scenario.",
        "It is one scenario and does not prove global nonlinear robustness.",
        "Mention that PID is a strong nominal baseline rather than hiding it.",
        "Nonlinear closed-loop tracking comparison for the first implementation.",
    )
    section(
        "results/figures/06_control_effort",
        "v1 control effort",
        "Compare saturated control inputs for the controllers.",
        "Control input u over time, including saturation at +/-8.",
        "Time on the horizontal axis; saturated control on the vertical axis.",
        [
            "Initial saturation is visible for several controllers.",
            f"The scheduled bank has the lowest v1 mean RMS control: {fnum(v1_means.get('scheduled_mu_bank', {}).get('rms_control', math.nan))}.",
            "PID and the robust LTI controller often use more control to achieve their tracking behavior.",
        ],
        "The figure shows the central v1 tradeoff: scheduled robust control is more conservative in tracking but economical in control effort.",
        "The scheduled bank uses less RMS control in the v1 aggregate metrics.",
        "It does not show actuator thermal limits, implementation constraints, or a formal optimal-control result.",
        "v2 adds command filtering and feedforward rather than increasing the saturation limit.",
        "Control-effort comparison showing saturation and the lower RMS control of the scheduled bank in v1.",
    )
    section(
        "results/figures/07_phase_portrait",
        "v1 phase portrait",
        "Visualize closed-loop transient energy and damping in the x1-x2 plane.",
        "Position x1 versus velocity x2 for each controller.",
        "x1 on the horizontal axis; x2 on the vertical axis.",
        [
            "Large loops indicate oscillatory or energetic transients.",
            "The nominal H-infinity trajectory has larger loops, consistent with poor nonlinear tracking.",
            "The scheduled bank trajectory is more compact than the most oscillatory baseline.",
        ],
        "The phase portrait complements time-domain tracking plots by showing state-space convergence behavior.",
        "The nonlinear simulations remain bounded in the plotted scenarios.",
        "It does not certify all initial conditions or disturbances.",
        "Use together with quantitative metrics, not as a standalone performance claim.",
        "Closed-loop phase portraits for representative nonlinear simulations.",
    )
    section(
        "results/figures/08_summary_metrics",
        "v1 summary metrics",
        "Summarize mean RMS tracking and mean RMS control across the four v1 scenarios.",
        "Bar charts for controller-level aggregate metrics.",
        "Controller names on the horizontal axis; mean RMS tracking or mean RMS control on the vertical axis.",
        [
            f"PID has the lowest v1 mean RMS tracking error: {fnum(v1_means.get('classical_pid', {}).get('rms_tracking_error', math.nan))}.",
            f"Scheduled mu bank mean RMS tracking is {fnum(v1_means.get('scheduled_mu_bank', {}).get('rms_tracking_error', math.nan))}.",
            f"Scheduled mu bank has the lowest mean RMS control: {fnum(v1_means.get('scheduled_mu_bank', {}).get('rms_control', math.nan))}.",
        ],
        "The v1 conclusion is a tradeoff, not dominance: PID tracks better nominally, while the scheduled bank uses less control and has robust-design evidence.",
        "The metric bars support the tracking/control tradeoff statement.",
        "Averages over heterogeneous scenarios are not a complete robustness evaluation.",
        "Report per-scenario values in the table for detailed comparisons.",
        "Aggregate v1 closed-loop metrics showing PID's nominal tracking advantage and the scheduled bank's lower control effort.",
    )
    section(
        "results/figures/09_robustness_bounds",
        "v1 robustness bounds",
        "Plot local robust analysis metrics across the v1 rho grid.",
        "musyn CLperf, robust stability margin, and robust performance margin when available.",
        "rho grid on the horizontal axis; reported bound or margin on the vertical axis.",
        [
            "v1 robust stability margins are greater than one at all local grid points and decrease with rho.",
            "v1 robust performance margins are below one, approximately 0.882 to 0.988.",
            "The plot mixes synthesis CLperf and robust analysis margins, so the legend and interpretation must be explicit.",
        ],
        "For the modeled uncertainty at frozen grid points, robust stability is supported. Robust performance is not certified if the less-than-one convention indicates failure.",
        "Local frozen-grid robust stability evidence.",
        "It does not prove global nonlinear robust performance of the scheduled bank.",
        "Use v2 pass/fail robustness plot for clearer interpretation.",
        "Local robust stability and robust performance margins for the v1 frozen-grid designs.",
    )

    generic = {
        "data_coverage": ("Show independent train/validation/test state, input, and rho coverage.", "Coverage scatter/histogram diagnostics.", "state/input/rho ranges", "The v2 data split is more credible than v1 because the traces are independently generated."),
        "derivative_estimation": ("Show derivative estimation quality for noisy/oracle trajectories.", "Estimated and true derivatives plus residual diagnostics.", "time and derivative/residual axes", "Derivative estimation error is now visible and should be included in learning uncertainty."),
        "qlpv_fit": ("Show v2 qLPV fit and residual diagnostics.", "Predicted versus target acceleration, residual versus rho/u, residual autocorrelation.", "target/predicted/residual axes", "The noisy case is less perfect than v1 and is more realistic."),
        "uncertainty_coverage": ("Show calibrated validation residual bounds and relative parameter radii.", "Residual magnitude against calibrated bound and relative radius bar chart.", "sample index/parameter axes", "The uncertainty set is calibrated for empirical coverage, not formally proven set-membership."),
        "weight_sweep_pareto": ("Show validation tradeoff among weight candidates.", "Tracking, control, saturation, score, or Pareto-style candidate comparison.", "tracking/control/score axes", "The selected weights are chosen on validation rather than final test scenarios."),
        "controller_order": ("Show controller order before and after reduction.", "Full and reduced local orders.", "rho or controller index versus order", "The v2 reduction from high order to fourth order is central for paper-readiness."),
        "local_synthesis": ("Show v2 local synthesis CLperf over rho.", "CLperf versus scheduling point.", "rho versus CLperf", "Synthesis succeeds across the denser v2 grid."),
        "frozen_scheduled": ("Show dense frozen-time behavior of the blended scheduled controller.", "Pole real parts/damping or sensitivity/complementary norms.", "rho versus pole/norm metrics", "This is frozen-time evidence for the blended bank, not a global LPV theorem."),
        "scheduling_weights": ("Show interpolation weights alpha_i(rho).", "Piecewise-linear scheduling weights.", "rho versus alpha_i", "Weights are nonnegative and sum to one, with local dominance near grid points."),
        "nonlinear_tracking": ("Show final v2 nonlinear tracking.", "Raw reference, command reference, and controller outputs.", "time versus y/reference", "Tracking with prefilter/feedforward must be separated from feedback-only claims."),
        "control_effort": ("Show v2 control effort and saturation limits.", "Control input traces and saturation limits.", "time versus u", "The scheduled bank uses less control than PID in Monte Carlo median metrics."),
        "monte_carlo": ("Show Monte Carlo nonlinear validation statistics.", "Boxplots, success rates, and tracking-control scatter.", "controller versus metric", "Monte Carlo evidence is empirical and scenario-dependent."),
        "robustness": ("Show robust margins and pass/fail labels.", "Robust stability/performance bounds or binary pass flags.", "rho versus margin or pass flag", "Robust stability passes locally; robust performance is not certified in v2."),
        "ablation": ("Show scheduled-bank 2DOF ablations.", "Feedback-only, prefilter-only, feedforward-only, and full 2DOF comparisons.", "controller variant versus tracking/control metrics", "Do not attribute feedforward-assisted performance to feedback alone."),
    }

    for stem in sorted(groups):
        if stem.startswith("results/figures"):
            continue
        name = Path(stem).name
        key = "other"
        for k in generic:
            if k in name:
                key = k
                break
        if key == "other":
            purpose, plotted, axes, interp = ("Provide a supporting v2 diagnostic figure.", "Generated v2 diagnostic content.", "axes as labeled in the figure", "Use as supporting evidence with the associated CSV table.")
        else:
            purpose, plotted, axes, interp = generic[key]
        section(
            stem,
            name,
            purpose,
            plotted,
            axes,
            [
                "This is a v2 figure and should be interpreted together with the matching table in `results_v2/tables`.",
                "If both PNG and PDF are present, they represent the same plotted result in raster and vector-friendly formats.",
                "Smoke-labeled figures are test artifacts and should not be used as primary paper figures unless regenerated in full mode.",
            ],
            interp,
            "The corresponding v2 workflow component ran and produced a visual diagnostic.",
            "It does not replace the numerical table or a formal proof.",
            "Use final/full-mode figures for publication whenever available; avoid relying on smoke-test variants.",
            f"{name.replace('_', ' ')} for the v2 learned uncertain qLPV model with a gridded gain-scheduled mu-controller bank.",
        )

    write_md("FIGURE_BY_FIGURE_EXPLANATION.md", lines)


def table_explanation(data: dict[str, list[dict[str, str]]]) -> None:
    files = table_files()
    lines = [
        "# Table-by-Table Explanation",
        "",
        "This file explains every CSV table found under `results` and `results_v2`.",
        "",
    ]

    def note_for(path: Path, rows: list[dict[str, str]]) -> list[str]:
        name = path.name
        cols = list(rows[0].keys()) if rows else []
        notes = [
            f"How it was generated: this table was written by the MATLAB pipeline or its v2 refinement and read directly from `{rel(path)}`.",
            f"Rows: {len(rows)}.",
            f"Columns: {', '.join(cols) if cols else 'none detected'}.",
        ]
        if name == "theta_estimates.csv":
            notes += [
                "Column meanings: `parameter` names the qLPV regressor, `estimate` is the learned coefficient, `true_value` is the benchmark coefficient, and `error` is estimate minus true value.",
                "Main conclusion: v1 identifies all four coefficients nearly exactly.",
                "Caveat: this is the oracle-style v1 setting.",
            ]
        elif name == "theta_uncertainty.csv":
            notes += [
                "Column meanings: nominal coefficient, lower/upper interval, absolute radius, relative radius, and true value.",
                "Main conclusion: all v1 relative radii are exactly 0.04, and the true values lie within the intervals.",
                "Caveat: the equal 4 percent radii look like a conservative assigned uncertainty floor rather than a fully data-calibrated interval.",
            ]
        elif name == "Kbank_summary.csv":
            notes += [
                "Column meanings: rho grid point, synthesis method, weight profile, controller order, CLperf, and controller stability flag.",
                "Main conclusion: local v1 mu synthesis succeeded at all five grid points, but controller orders are high.",
            ]
        elif name == "baseline_summary.csv":
            notes += [
                "Column meanings: baseline name, design method, controller order, CLperf, and controller stability flag.",
                "Main conclusion: nominal H-infinity is low order and has low CLperf, single robust LTI mu is high order, and PID is low order.",
                "Caveat: PID controller_stable=0 should not be interpreted as closed-loop failure because integrators can make the controller internally marginal.",
            ]
        elif name in {"closed_loop_metrics.csv", "summary_table.csv"}:
            notes += [
                "Column meanings: scenario, controller, tracking error metrics, control effort metrics, settling/saturation, stable flag, and final time.",
                "Main conclusion: use per-scenario rows first; aggregate means show PID has lower v1 nominal RMS tracking while scheduled mu uses less RMS control.",
            ]
        elif name == "robustness_summary.csv":
            notes += [
                "Column meanings: rho, controller/method, robust stability margin, robust performance margin, musyn CLperf, and status.",
                "Main conclusion: robust stability margins are above one, while robust performance margins are below one in v1.",
                "Caveat: the v1 status text does not include explicit pass/fail semantics.",
            ]
        elif "weight_sweep" in name:
            notes += [
                "Column meanings: candidate label, validation score, mean validation tracking/control/saturation, controller order, CLperf, and method.",
                "Main conclusion: `grid_10_1.5_0.03` is the selected v2 validation-tuned weight candidate.",
            ]
        elif "controller_reduction" in name:
            notes += [
                "Column meanings: rho, original order, selected reduced order, strict pass flag, norm degradation, step degradation, and reason.",
                "Main conclusion: all seven v2 local controllers reduce to order 4 with strict pass.",
            ]
        elif "frozen_scheduled" in name:
            notes += [
                "Column meanings: dense rho point, pole/norm/DC-gain metrics, and stable flag.",
                "Main conclusion: the generated dense frozen-time analysis is evidence about the blended scheduled controller at fixed rho values.",
                "Caveat: this is not a scheduling-rate or nonlinear global proof.",
            ]
        elif "monte_carlo_summary" in name:
            notes += [
                "Column meanings: controller, success rate, tracking distribution statistics, control statistic, saturation, envelope violations, and solver failures.",
                "Main conclusion: PID has the lowest median RMS tracking in v2 Monte Carlo, while scheduled mu has substantially lower median RMS control and saturation than PID.",
            ]
        elif "paper_main_table" in name:
            notes += [
                "Column meanings: paper-facing controller metrics including tracking, control, saturation, success, order, and robust pass/fail flags.",
                "Main conclusion: the reduced scheduled bank is order 4 and passes local robust stability, but robust performance is not certified.",
            ]
        elif "robustness_summary_v2" in name:
            notes += [
                "Column meanings: lower/upper robust stability and performance bounds plus explicit pass/fail flags.",
                "Main conclusion: all v2 local points pass robust stability and fail robust performance by the implemented margin logic.",
            ]
        elif "data_coverage" in name:
            notes += [
                "Column meanings: set name, state/input/rho ranges, number of samples, and fraction outside training rho.",
                "Main conclusion: v2 records independent coverage diagnostics for train, validation, and test sets.",
            ]
        elif "model_summary" in name:
            notes += [
                "Column meanings: parameter estimate, true value, error, and in the combined table derivative RMSE values.",
                "Main conclusion: oracle errors are near numerical, while noisy v2 errors are larger but still small relative to parameter magnitudes.",
            ]
        elif "uncertainty" in name:
            notes += [
                "Column meanings: nominal value, interval bounds, radius or relative radius, and validation/test coverage where available.",
                "Main conclusion: v2 uncertainty is not uniform; it is calibrated to validation residual coverage.",
            ]
        elif "baseline_summary_v2" in name:
            notes += [
                "Column meanings: baseline name, method, weight, order, CLperf, controller internal stability, and nominal closed-loop stability.",
                "Main conclusion: v2 fixes the misleading PID diagnostic by separating internal and closed-loop stability.",
            ]
        elif "closed_loop_metrics_v2" in name:
            notes += [
                "Column meanings: final test scenario, controller, raw-reference tracking error, command-reference tracking error, post-transient error, control, saturation, envelope violations, and stable flag.",
                "Main conclusion: v2 explicitly separates raw reference and filtered command tracking, which is essential when using a prefilter/feedforward structure.",
            ]
        return notes

    for path in files:
        rows = read_csv(path)
        lines += [f"## {rel(path)}", ""]
        for note in note_for(path, rows):
            lines.append(f"- {note}")
        if rows:
            lines += ["", "Representative rows:", ""]
            fields = list(rows[0].keys())[:8]
            lines += md_table(rows, fields, limit=min(5, len(rows)))
        lines.append("")

    write_md("TABLE_BY_TABLE_EXPLANATION.md", lines)


def robustness_doc(data: dict[str, list[dict[str, str]]]) -> None:
    stab, perf = robust_statement(data)
    lines = [
        "# Robustness Interpretation",
        "",
        "## MATLAB functions used",
        "",
        "The local MATLAB help was checked with `matlab -batch \"help robstab; help robustperf; help musyn\"`. The help identifies `robstab` as robust stability analysis for uncertain dynamic systems, `robustperf` as robust performance margin analysis, and `musyn` as D-K iteration for robust controller design.",
        "",
        "## Margin convention used in this repository",
        "",
        "The v2 code implements the following interpretation for robust stability and robust performance margins:",
        "",
        "- If the reported lower bound is greater than 1, the property is treated as a certified pass.",
        "- If the reported upper bound is less than 1, the property is treated as a certified fail.",
        "- If the interval contains 1 or bounds are missing, the result is indeterminate.",
        "",
        "This convention is written into `src/analyzeRobustnessV2.m` and recorded in `results_v2/data/robustness_v2.mat`.",
        "",
        "## What robust stability means",
        "",
        "A robust stability margin greater than one means the uncertain closed-loop model remains stable for all modeled uncertainty values in the specified uncertainty set, at that frozen rho point and for that interconnection. It is a model-based statement, not a statement about every nonlinear trajectory of the original plant.",
        "",
        "## What robust performance means",
        "",
        "Robust performance is stronger than robust stability. It requires the uncertain closed-loop model to remain stable and satisfy the weighted performance objective for all modeled uncertainty values. Robust performance can fail even when robust stability passes because the system may stay stable but violate tracking/control/noise bounds.",
        "",
        "## v1 interpretation",
        "",
        "In v1, robust stability margins are greater than one at all five frozen rho points. The reported robust performance margins are below one, approximately 0.882 to 0.988. Because v1 did not store explicit lower/upper pass/fail columns, the safest statement is: v1 provides local frozen-grid robust stability evidence, but robust performance is not certified by the reported margins.",
        "",
        "## v2 interpretation",
        "",
        f"- {stab}",
        f"- {perf}",
        "",
        "Therefore the paper-safe v2 statement is: for the modeled parametric uncertainty, local frozen-grid robust stability is certified at the tested rho grid points, while local robust performance is not certified by the implemented robustperf margin test.",
        "",
        "## CLperf is not the same as robustperf",
        "",
        "`musyn` CLperf is the best achieved robust performance value during synthesis for the generalized plant passed to `musyn`. It is useful for selecting and comparing local synthesis runs. After synthesis, especially after order reduction or when connecting the controller to a slightly different analysis interconnection, `robustperf` is a separate analysis result. A CLperf below one should not be used as a substitute for robustperf pass/fail labels.",
        "",
        "## Frozen-grid analysis is not global nonlinear certification",
        "",
        "The local uncertain plants fix rho and analyze coefficient uncertainty. The scheduled controller bank then blends controller outputs as rho changes along nonlinear trajectories. These are different analysis objects. Robust margins at frozen grid points do not account for scheduling-rate effects, interpolation-induced dynamics, all nonlinear state constraints, or invariant envelope conditions. The current work provides frozen-grid robust evidence, dense frozen-time evidence for the blended bank, and nonlinear Monte Carlo evidence. It does not provide a formal global nonlinear robust-performance theorem.",
        "",
        "## Safe wording",
        "",
        "Use: `The learned uncertain qLPV model with a gridded gain-scheduled mu-controller bank passed local frozen-grid robust stability tests for the modeled uncertainty. Robust performance was not certified by the implemented robustperf margin test. Nonlinear Monte Carlo simulations provide empirical robustness evidence but not a formal global certificate.`",
    ]
    write_md("ROBUSTNESS_INTERPRETATION.md", lines)


def controller_comparison(data: dict[str, list[dict[str, str]]], rankings: list[dict[str, object]]) -> None:
    mf = main_findings(data)
    v1 = mf["v1_means"]
    v2 = mf["v2_mc"]
    lines = [
        "# Controller Comparison",
        "",
        "## Summary ranking",
        "",
        "`results_explained/controller_ranking.csv` contains the numeric ranking table. v2 Monte Carlo median RMS tracking is used as the main ranking basis for v2, while control effort, saturation, success rate, and order are reported as secondary metrics.",
        "",
        "## Scheduled mu bank",
        "",
        "Design philosophy: local robust controllers are synthesized at frozen rho grid points using the learned uncertain qLPV model. The scheduled controller runs all local controllers in parallel and blends their outputs using interpolation weights based on rho=x1^2.",
        "",
        "Strengths:",
        "",
        "- Systematic uncertainty handling through learned parameter intervals and local mu synthesis.",
        "- Low control effort relative to the main baselines in v1 and v2.",
        "- v2 reduced controllers are order 4 at every local grid point.",
        "- Local frozen-grid robust stability passes in v2.",
        "",
        "Weaknesses:",
        "",
        "- v1 full-order controllers are high order, from 41 to 63.",
        "- The scheduled bank does not beat PID on every nominal tracking metric.",
        "- Output blending is practical but is not a proof of global LPV stability.",
        "",
        f"v1 aggregate: mean RMS tracking {fnum(v1.get('scheduled_mu_bank', {}).get('rms_tracking_error', math.nan))}, mean RMS control {fnum(v1.get('scheduled_mu_bank', {}).get('rms_control', math.nan))}.",
        "",
        f"v2 Monte Carlo reduced bank: median RMS tracking {fnum(v2.get('scheduled_mu_bank_v2', {}).get('median_rms_tracking', ''))}, p90 RMS tracking {fnum(v2.get('scheduled_mu_bank_v2', {}).get('p90_rms_tracking', ''))}, median RMS control {fnum(v2.get('scheduled_mu_bank_v2', {}).get('median_rms_control', ''))}, saturation fraction {fnum(v2.get('scheduled_mu_bank_v2', {}).get('saturation_fraction', ''))}.",
        "",
        "## Scheduled mu bank full versus reduced",
        "",
        f"v2 full-order controllers have average order {fnum(mf['full_order_mean'])}. The reduced bank has average order {fnum(mf['reduced_order_mean'])}. Monte Carlo performance is nearly unchanged: reduced median RMS tracking {fnum(v2.get('scheduled_mu_bank_v2', {}).get('median_rms_tracking', ''))}; full median RMS tracking {fnum(v2.get('scheduled_mu_bank_v2_full', {}).get('median_rms_tracking', ''))}.",
        "",
        "## Nominal H-infinity at mid-rho",
        "",
        "Design philosophy: synthesize one nominal H-infinity controller at the middle scheduling point. This is low order and useful as a local linear robust-control baseline.",
        "",
        "Strengths: low order and good local synthesis metric.",
        "",
        "Weaknesses: v1 nonlinear tracking is poor despite low CLperf. The likely reasons are that one mid-rho local design does not cover nonlinear stiffness variation well, and v1's tracking interconnection was less explicit. v2 redesigns this baseline with the tracking generalized plant.",
        "",
        f"v1 aggregate: mean RMS tracking {fnum(v1.get('nominal_hinf_midrho', {}).get('rms_tracking_error', math.nan))}, mean RMS control {fnum(v1.get('nominal_hinf_midrho', {}).get('rms_control', math.nan))}.",
        "",
        f"v2 Monte Carlo: median RMS tracking {fnum(v2.get('nominal_hinf_midrho_v2', {}).get('median_rms_tracking', ''))}, median RMS control {fnum(v2.get('nominal_hinf_midrho_v2', {}).get('median_rms_control', ''))}.",
        "",
        "## Single robust LTI mu controller",
        "",
        "Design philosophy: synthesize one fixed robust controller by treating rho as an uncertain real parameter over the full range. This tests whether scheduling is useful beyond one robust LTI controller.",
        "",
        "Strengths: systematic uncertainty handling in a single fixed controller.",
        "",
        "Weaknesses: high order and more conservative than a local scheduled design. In v1 its tracking is very similar to the scheduled bank but with higher RMS control. In v2 it has median RMS tracking between scheduled mu and nominal H-infinity, with higher median RMS control than scheduled mu.",
        "",
        f"v1 aggregate: mean RMS tracking {fnum(v1.get('single_robust_lti_mu', {}).get('rms_tracking_error', math.nan))}, mean RMS control {fnum(v1.get('single_robust_lti_mu', {}).get('rms_control', math.nan))}.",
        "",
        f"v2 Monte Carlo: median RMS tracking {fnum(v2.get('single_robust_lti_mu_v2', {}).get('median_rms_tracking', ''))}, median RMS control {fnum(v2.get('single_robust_lti_mu_v2', {}).get('median_rms_control', ''))}.",
        "",
        "## PID",
        "",
        "Design philosophy: classical low-order feedback tuned on a nominal plant. It is a strong baseline because the benchmark is second order and smooth.",
        "",
        "Strengths: low order and strong nominal tracking. PID has the lowest mean v1 RMS tracking and lowest v2 Monte Carlo median RMS tracking.",
        "",
        "Weaknesses: less systematic uncertainty treatment, higher median RMS control in v2, and higher saturation fraction. The v1 controller_stable flag is misleading because it checks controller internal stability and an integrator can make that false while the closed loop is stable.",
        "",
        f"v1 aggregate: mean RMS tracking {fnum(v1.get('classical_pid', {}).get('rms_tracking_error', math.nan))}, mean RMS control {fnum(v1.get('classical_pid', {}).get('rms_control', math.nan))}.",
        "",
        f"v2 Monte Carlo: median RMS tracking {fnum(v2.get('classical_pid_v2', {}).get('median_rms_tracking', ''))}, median RMS control {fnum(v2.get('classical_pid_v2', {}).get('median_rms_control', ''))}, saturation fraction {fnum(v2.get('classical_pid_v2', {}).get('saturation_fraction', ''))}.",
        "",
        "## Fairness of 2DOF comparisons",
        "",
        "v2 applies the same reference prefilter and learned nominal feedforward in the fair main comparison. The scheduled-bank ablation results separate feedback-only, prefilter-only, feedforward-only, and full 2DOF behavior. Claims about feedback robustness should use feedback-only or clearly state when feedforward is included.",
    ]
    write_md("CONTROLLER_COMPARISON.md", lines)


def limitations_doc() -> None:
    lines = [
        "# Limitations and Next Steps",
        "",
        "## What can be claimed now",
        "",
        "- The benchmark has an exact qLPV embedding under rho=x1^2.",
        "- The implementation learns the qLPV coefficients accurately in oracle and noisy generated data.",
        "- The v2 uncertainty set is calibrated to validation residual coverage.",
        "- Local mu controllers were synthesized over a rho grid.",
        "- The v2 controller order reduction produces fourth-order local controllers that pass the implemented local checks.",
        "- Nonlinear simulations and Monte Carlo runs provide empirical evidence for closed-loop stability in the tested cases.",
        "- Local frozen-grid robust stability passes for the modeled uncertainty in v2.",
        "",
        "## What cannot be claimed yet",
        "",
        "- This is not fully certified nonlinear LPV mu synthesis.",
        "- The scheduled controller bank is not a formal global LPV controller with a proof of stability under arbitrary scheduling trajectories.",
        "- Robustperf failure means robust performance is not certified by the current local analysis.",
        "- Feedforward-assisted tracking should not be presented as feedback-only performance.",
        "- The uncertainty set is empirical and validation-calibrated, not a formal set-membership or conformal certificate.",
        "",
        "## High-priority next steps",
        "",
        "- Keep train/validation/test data independent and emphasize the v2 split over the v1 split.",
        "- Improve noisy derivative estimation and quantify derivative-filter sensitivity.",
        "- Calibrate uncertainty from validation residuals and report coverage in every run.",
        "- Continue reducing controller order and validate reduced controllers under robust analysis.",
        "- Tune weights only on validation scenarios, never on final test or Monte Carlo summaries.",
        "- Keep robust stability and robust performance pass/fail interpretation explicit.",
        "- Expand Monte Carlo tests and publish the sampled case definitions.",
        "- Separate feedback-only, prefilter-assisted, feedforward-assisted, and full 2DOF claims.",
        "",
        "## Medium-priority next steps",
        "",
        "- Add a gain-scheduled nominal H-infinity baseline on the same rho grid.",
        "- Add denser frozen scheduled analysis with scheduling-rate proxies.",
        "- Include residual dynamic uncertainty more directly in synthesis once the interconnection remains numerically reliable.",
        "- Add actuator lag or unmodeled friction mismatch as a standard final-test mode.",
        "- Add model-discovery diagnostics in the paper to show when extra nonlinear terms matter.",
        "- Add sign-convention sanity plots for all feedback controllers.",
        "",
        "## Long-term research next steps",
        "",
        "- Prove a nonlinear embedding and invariant envelope for admissible trajectories.",
        "- Replace the local bank with a formal LPV synthesis or IQC/LPV analysis framework.",
        "- Learn or estimate the scheduling map instead of assuming rho=x1^2.",
        "- Add output-feedback and state-estimation cases.",
        "- Move from the mass-spring-damper benchmark to a stronger application system.",
    ]
    write_md("LIMITATIONS_AND_NEXT_STEPS.md", lines)


def paper_section(data: dict[str, list[dict[str, str]]]) -> None:
    mf = main_findings(data)
    sw = mf["selected_weight"]
    v2 = mf["v2_mc"]
    stab, perf = robust_statement(data)
    tr_rmse, te_rmse = parse_v1_rmse()
    lines = [
        "# Paper Results Section Draft",
        "",
        "## 1. Benchmark and data generation",
        "",
        "We evaluated the prototype on a forced nonlinear mass-spring-damper system with cubic stiffness. The scheduling variable was chosen as rho=x1^2, which converts the cubic stiffness term x1^3 into rho*x1. This benchmark was selected because it provides a transparent nonlinear-to-qLPV embedding while retaining nonlinear closed-loop behavior under saturation and disturbance.",
        "",
        "The first implementation used a clean oracle-style data set and produced an almost exact derivative fit. In v2, independent train, validation, and test trajectories were generated using randomized initial conditions and mixed excitation signals. The noisy v2 mode includes measurement noise, velocity noise, and process disturbance; the mismatch mode additionally supports actuator lag and weak unmodeled friction.",
        "",
        "## 2. qLPV model learning",
        "",
        f"In v1, the derivative RMSE was {fnum(tr_rmse)} on the training set and {fnum(te_rmse)} on the test set. The learned coefficients were very close to the true values: theta1={fnum(data['v1_theta'][0].get('estimate'))}, theta2={fnum(data['v1_theta'][1].get('estimate'))}, theta3={fnum(data['v1_theta'][2].get('estimate'))}, and theta4={fnum(data['v1_theta'][3].get('estimate'))}. This confirms the qLPV embedding and regression implementation, but it should be interpreted as an oracle sanity check.",
        "",
    ]
    if data["v2_model"]:
        r0 = data["v2_model"][0]
        lines.append(f"For the v2 noisy-data model, the derivative RMSE values were {fnum(r0.get('train_rmse'))} on training data, {fnum(r0.get('validation_rmse'))} on validation data, and {fnum(r0.get('test_rmse'))} on test data. The learned coefficients remained close to the true parameters:")
        lines.append("")
        lines += md_table(data["v2_model"], ["parameter", "estimate", "true_value", "error"], limit=4)
        lines.append("")
    lines += [
        "## 3. Uncertainty construction",
        "",
        "The v1 uncertainty intervals use a uniform 4 percent relative radius around each parameter. This is conservative but should not be described as a fully data-calibrated uncertainty set. The v2 implementation uses bootstrap intervals and validation residual calibration.",
        "",
    ]
    if data["v2_unc"]:
        lines.append(f"The v2 calibrated uncertainty table reports validation coverage {fnum(data['v2_unc'][0].get('validation_coverage'))} and test coverage {fnum(data['v2_unc'][0].get('test_coverage'))}. The relative radii are:")
        lines.append("")
        lines += md_table(data["v2_unc"], ["parameter", "relative_radius", "ci_low", "ci_high"], limit=4)
        lines.append("")
    lines += [
        "## 4. Local mu synthesis over the scheduling grid",
        "",
    ]
    if sw:
        lines.append(f"v2 selected the validation-tuned weight candidate `{sw.get('candidate')}` with score {fnum(sw.get('score'))}, mean validation RMS tracking {fnum(sw.get('mean_rms_tracking'))}, mean RMS control {fnum(sw.get('mean_rms_control'))}, and CLperf {fnum(sw.get('CLperf'))}.")
    if data["v2_full"]:
        lines.append("")
        lines.append("The full-order v2 local controllers were synthesized at seven rho points:")
        lines.append("")
        lines += md_table(data["v2_full"], ["rho", "method", "weight", "controller_order", "CLperf"], limit=7)
        lines.append("")
    lines.append(f"Balanced reduction reduced the full-order controllers from order range {fnum(mf['full_order_min'])}-{fnum(mf['full_order_max'])} to order {fnum(mf['reduced_order_min'])}-{fnum(mf['reduced_order_max'])}. All seven reductions passed the implemented strict local validation checks.")
    lines += [
        "",
        "## 5. Nonlinear closed-loop evaluation",
        "",
        "The closed-loop simulations were performed on the original nonlinear plant with actuator saturation. The v2 main comparison uses the same reference prefilter and learned nominal feedforward for the feedback controllers, and includes scheduled-bank ablations to separate feedback-only and two-degree-of-freedom effects.",
        "",
        "The v2 Monte Carlo results are summarized below:",
        "",
    ]
    lines += md_table(data["v2_mc"], ["controller", "success_rate", "median_rms_tracking", "p90_rms_tracking", "median_rms_control", "saturation_fraction"], limit=None)
    lines += [
        "",
        "PID has the lowest median RMS tracking in the v2 Monte Carlo table. The reduced scheduled mu bank has higher median RMS tracking than PID but substantially lower median RMS control and a lower saturation fraction. The full and reduced scheduled banks have nearly identical Monte Carlo performance, indicating that order reduction did not materially change the tested nonlinear behavior.",
        "",
        "## 6. Robustness analysis",
        "",
        f"{stab} {perf}",
        "",
        "Thus, for the modeled uncertainty, local frozen-grid robust stability is certified in v2. Robust performance is not certified by the implemented robustperf margin logic. This distinction is important: robust stability evidence does not imply robust performance, and frozen-grid evidence does not constitute a global nonlinear LPV guarantee.",
        "",
        "## 7. Discussion of limitations",
        "",
        "The current prototype should be described as a learned uncertain qLPV model with a gridded gain-scheduled mu-controller bank. It provides a reproducible workflow, local robust synthesis evidence, dense frozen-time diagnostics, and nonlinear Monte Carlo validation. It does not yet provide a formal global nonlinear LPV mu-synthesis theorem. Future work should add invariant-envelope verification, formal scheduling-rate analysis, stronger uncertainty calibration, and comparison with formal LPV/IQC synthesis tools.",
    ]
    write_md("PAPER_RESULTS_SECTION_DRAFT.md", lines)


def presentation_points(data: dict[str, list[dict[str, str]]]) -> None:
    mf = main_findings(data)
    v2 = mf["v2_mc"]
    lines = [
        "# Presentation Talking Points",
        "",
        "## 30-second summary",
        "",
        "I built a MATLAB prototype that learns a qLPV model of a nonlinear cubic mass-spring-damper system, wraps the learned coefficients in parametric uncertainty, synthesizes local mu controllers over a scheduling grid, and implements a gain-scheduled controller bank by blending local controller outputs. The v2 results add noisy-data learning, validation-calibrated uncertainty, order reduction, dense frozen-time analysis, and Monte Carlo nonlinear validation. The method is not a global nonlinear certificate yet; it is a reproducible evidence-building workflow.",
        "",
        "## 2-minute technical summary",
        "",
        "The plant has cubic stiffness, so with rho=x1^2 the term x1^3 becomes rho*x1. That gives a qLPV model with four learned coefficients: linear stiffness, cubic stiffness, damping, and input gain. In the oracle v1 case the coefficients are recovered almost exactly, which validates the embedding. In v2, noisy data and estimated derivatives make the problem more realistic; the learned coefficients remain close to the true values and the uncertainty intervals are calibrated to validation residual coverage.",
        "",
        "For control, each frozen rho grid point is converted to an uncertain LFT-style plant using `ureal` coefficient blocks. `musyn` designs a local robust feedback controller. The scheduled controller runs all local controllers in parallel and blends their outputs using interpolation weights based on rho. v2 reduces the local controllers to order 4 and uses a reference prefilter plus learned feedforward in the fair 2DOF comparison.",
        "",
        "The main message is a tradeoff: PID is very strong on this simple nominal benchmark and has the best median tracking in v2 Monte Carlo, but it uses much more control and saturates more. The scheduled mu bank is competitive in tracking, lower in control effort, and has explicit local robust-stability evidence. Robust performance is not certified yet.",
        "",
        "## 5-minute walkthrough",
        "",
        "1. Start with the nonlinear mass-spring-damper plant and explain why cubic stiffness is useful for qLPV learning.",
        "2. Show the qLPV regression model and the meaning of theta1 through theta4.",
        "3. Show v1 as an oracle sanity check and explain why it is too easy.",
        "4. Move to v2 noisy data, derivative estimation, residual diagnostics, and uncertainty calibration.",
        "5. Explain local uncertain plants and gridded mu synthesis.",
        "6. Explain the controller bank: all local controllers run in parallel; only outputs are blended.",
        "7. Show order reduction from high-order local controllers to order 4.",
        "8. Show nonlinear closed-loop and Monte Carlo results.",
        "9. Discuss robustness: local robust stability passes, robust performance does not.",
        "10. Close with limitations and next steps toward formal LPV/IQC certification.",
        "",
        "## Figure-by-figure speaking notes",
        "",
        "- Open-loop trajectories: v1 is useful but train/test are too similar; v2 coverage fixes this.",
        "- Derivative fit: v1 diagonal plot validates the embedding but is oracle-like; v2 residual plots are more credible.",
        "- Parameter uncertainty: v1 has uniform 4 percent radii; v2 has calibrated nonuniform radii.",
        "- Local synthesis performance: mu synthesis succeeds over the grid, but high order is a practical issue.",
        "- Controller order reduction: v2 reduces every local controller to order 4 under implemented checks.",
        "- Nonlinear tracking: interpret raw-reference and command-reference tracking separately in v2.",
        "- Control effort: scheduled mu uses less control; PID tracks aggressively and saturates more.",
        "- Monte Carlo: PID has best median tracking; scheduled mu has lower control and robust-design evidence.",
        "- Robustness: stability passes locally; robust performance is not certified.",
        "",
        "## Main strengths",
        "",
        "- Reproducible end-to-end MATLAB workflow.",
        "- Clear benchmark with known qLPV embedding.",
        "- Data-driven coefficient learning and v2 uncertainty calibration.",
        "- Local robust synthesis and explicit scheduled-bank implementation.",
        "- Nonlinear validation on the original plant.",
        "- Honest comparison against strong baselines.",
        "",
        "## Main weaknesses",
        "",
        "- The benchmark structure is known and favorable.",
        "- v1 learning is too oracle-like.",
        "- Robust performance is not certified.",
        "- Output blending is not a formal LPV proof.",
        "- PID is very strong on nominal tracking for this second-order benchmark.",
        "",
        "## If asked why PID is better on nominal tracking",
        "",
        f"Say: PID is a strong baseline for a smooth second-order plant, and in v2 it has median RMS tracking {fnum(v2.get('classical_pid_v2', {}).get('median_rms_tracking', ''))}. The scheduled mu bank is more conservative because it is designed around uncertainty and control effort; its median RMS tracking is {fnum(v2.get('scheduled_mu_bank_v2', {}).get('median_rms_tracking', ''))}, but its median RMS control is {fnum(v2.get('scheduled_mu_bank_v2', {}).get('median_rms_control', ''))} versus PID's {fnum(v2.get('classical_pid_v2', {}).get('median_rms_control', ''))}. The claim is not that mu beats PID on every nominal metric; the claim is a robustness/control-effort tradeoff.",
        "",
        "## If asked what is new",
        "",
        "The novelty is the integrated workflow: learn a qLPV/LFT model from nonlinear data, convert learned uncertainty into robust-control uncertainty blocks, synthesize local mu controllers, implement a practical scheduled bank without interpolating incompatible state-space matrices, and validate on the original nonlinear plant with frozen-time and Monte Carlo diagnostics.",
        "",
        "## If asked whether this is truly certified",
        "",
        "No. The local frozen-grid robust stability checks are certified for the modeled uncertain local plants. The nonlinear scheduled controller is supported by simulation, Monte Carlo, and frozen-time analysis. It is not yet a formal global nonlinear LPV robust-performance certificate.",
        "",
        "## If asked why controller orders are high",
        "",
        "Full-order mu synthesis includes plant dynamics, weights, uncertainty scaling dynamics, and H-infinity synthesis artifacts. v1 orders reach roughly 60. v2 applies balanced reduction and validates fourth-order local controllers.",
        "",
        "## If asked how to improve it",
        "",
        "Add formal invariant-envelope verification, scheduling-rate/IQC analysis, stronger set-membership or conformal uncertainty, a gain-scheduled H-infinity baseline, and a harder application beyond the cubic benchmark.",
    ]
    write_md("PRESENTATION_TALKING_POINTS.md", lines)


def reviewer_qa() -> None:
    qa = [
        ("Why is the learning problem meaningful if the qLPV structure is known exactly?", "For this first benchmark, the known structure is intentional. It isolates the end-to-end pipeline and gives ground truth for debugging learning, uncertainty, synthesis, and nonlinear validation. It should be presented as a controlled prototype, not as proof that arbitrary nonlinear structure discovery is solved."),
        ("Are train and test data independent?", "In v1, visually the train and test inputs are too similar, so v1 independence is weak. v2 fixes this by using separate seeds and independent train, validation, and test trajectory sets."),
        ("Are you using true derivatives?", "v1 is oracle-like and uses true or very clean derivative information. v2 noisy mode estimates derivatives from measured data and should be the main result for learning under measurement noise."),
        ("Is the uncertainty set data-driven or hand-tuned?", "v1 uses a uniform 4 percent conservative radius, so it is partly assigned. v2 is more data-driven: bootstrap intervals are expanded and calibrated against validation residual coverage, with a floor and cap."),
        ("Why do all parameters have the same 4 percent uncertainty?", "That is a v1 simplification. It should be described as a conservative floor or assigned radius. v2 replaces it with nonuniform calibrated radii."),
        ("Why are the mu controllers so high order?", "Full-order D-K iteration and H-infinity synthesis include plant, weights, and scaling dynamics. v1 orders are high. v2 reduces the local controllers to order 4 while preserving the implemented local validation metrics."),
        ("Why does PID outperform the scheduled mu bank in nominal tracking?", "The plant is a smooth second-order benchmark, so PID is naturally strong. The scheduled mu bank is more conservative because it accounts for uncertainty and control effort. The honest v2 claim is competitive tracking with lower control effort and robust-stability evidence, not universal tracking dominance."),
        ("Why does the nominal H-infinity controller have good synthesis CLperf but poor nonlinear tracking?", "A mid-rho nominal design can look good for the local weighted linear problem but fail to cover nonlinear stiffness variation and large excursions. v1 may also have been sensitive to tracking/sign conventions. v2 uses an explicit tracking generalized plant and sign sanity checks."),
        ("Do robust stability margins greater than one prove nonlinear stability?", "No. They certify robust stability of the modeled uncertain frozen local interconnection at the analyzed rho points. They do not prove global nonlinear stability of the scheduled bank."),
        ("Does robustperf margin less than one mean robust performance failed?", "Under the implemented v2 convention, if the upper bound is below one, robust performance is labeled certified fail. The v2 table reports robust_performance_pass=0 at all grid points."),
        ("Is the scheduled controller bank a true LPV controller?", "It is a practical gain-scheduled controller bank. All local controllers run in parallel and outputs are blended by rho. It is not a formal LPV synthesis object with an automatic global proof."),
        ("Does blending controller outputs preserve robust stability?", "Not automatically. Output blending avoids direct interpolation of incompatible state-space matrices, but stability under time-varying scheduling requires additional analysis. The current work provides frozen-time and nonlinear simulation evidence."),
        ("What is the novelty compared with standard LPV or mu synthesis?", "The novelty is the integrated learning-to-robust-control prototype: data-based qLPV coefficient learning, uncertainty calibration, local LFT/mu synthesis, banked scheduling implementation, nonlinear validation, and explicit claim auditing."),
        ("What is the next step to make this publishable?", "Move the main claims to v2, add stronger noisy/mismatch experiments, include controller order reduction and Monte Carlo tables, add a formal invariant/scheduling-rate analysis or clearly frame the method as empirical frozen-grid evidence, and compare with a scheduled nominal H-infinity baseline or LPV/IQC tool."),
    ]
    lines = ["# Reviewer and Advisor Q&A", ""]
    for q, a in qa:
        lines += [f"## {q}", "", a, ""]
    write_md("REVIEWER_QA.md", lines)


def make_results_docs() -> None:
    ensure_out()
    inventory = build_inventory()
    data = load_all()
    build_numeric_summary(data)
    rankings = controller_rankings(data)
    claim_support(data)
    results_explanation(data, inventory)
    method_details(data)
    figure_explanation(data)
    table_explanation(data)
    robustness_doc(data)
    controller_comparison(data, rankings)
    limitations_doc()
    paper_section(data)
    presentation_points(data)
    reviewer_qa()


if __name__ == "__main__":
    make_results_docs()
    print(f"Wrote explanation package to {OUT}")
