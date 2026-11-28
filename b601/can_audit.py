"""Offline CAN 2.0 budget and signal-quantization audit for simulation traces."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .interface import CONTROL_PERIOD
from .model import JOINTS, ROOT
from .tune import write_json

MAX_CODE = 65535
BITRATE = 1_000_000
MANUAL_REVISION = "9dcbce6df00bfe5a887fd6839ec1f64b2a230778"
MANUAL_SHA256 = {
    "RS00": "47d0ae5c909df2d989b0485c870d36900b9e17c72e608efeb3e13b6e98953832",
    "RS06": "f2790b989d7aa3f1ecee321b0ca773db18f07a7b1da647b38cb714d361d32b2f",
}
FIELDS = {
    "q": np.full(6, 4. * np.pi),
    "dq": np.array([50., 50., 50., 33., 33., 33.]),
    "applied_torque": np.array([36., 36., 36., 14., 14., 14.]),
}


def quantize(values, limit):
    """Code and inverse using nearest 16-bit value on a symmetric interval."""
    if np.any(~np.isfinite(values)) or np.any(np.abs(values) > limit):
        raise ValueError("signal outside the finite protocol interval")
    code = np.rint((values + limit) * (MAX_CODE / (2. * limit))).astype(np.uint16)
    rebuilt = code.astype(float) * (2. * limit / MAX_CODE) - limit
    return code, rebuilt


def bus_budget(motors):
    # Extended Classical CAN, 8-byte payload, including three interframe bits.
    stuffing_region = 1 + 32 + 6 + 64 + 15
    base_bits = stuffing_region + 1 + 2 + 7 + 3
    worst = base_bits + (stuffing_region - 1) // 4
    rate = motors * 2 / CONTROL_PERIOD
    return dict(motors=motors, frames_per_s=rate, nominal_bits_per_frame=base_bits,
                upper_bound_bits_per_frame=worst,
                bus_fraction=[rate * bits / BITRATE for bits in (base_bits, worst)])


def can_audit(bench_file, trace_file):
    report = json.loads(bench_file.read_text())
    method = report["selected_hac"]
    lsb = {field: 2. * limit / MAX_CODE for field, limit in FIELDS.items()}
    results = {}
    limit_violations = 0
    with np.load(trace_file) as traces:
        for case in report["cases"][method]:
            metrics = {}
            for field, limit in FIELDS.items():
                values = traces[f"{method}/{case}/{field}"]
                _, rebuilt = quantize(values, limit)
                max_error = np.max(np.abs(values - rebuilt), axis=0)
                metrics[field] = max_error.tolist()
                limit_violations += int(np.count_nonzero(max_error > .5 * lsb[field] + 1e-12))
            results[case] = metrics
    return dict(manual_revision=MANUAL_REVISION, manual_sha256=MANUAL_SHA256,
                bitrate_nominal=BITRATE, field_width_bits=16,
                lsb_each_joint={key: value.tolist() for key, value in lsb.items()},
                assumed_can_ids=dict(zip(JOINTS, range(1, 7), strict=True)),
                transport_budgets=[bus_budget(6), bus_budget(7)],
                model_trace_backend=method, benchmark_sha256=hashlib.sha256(bench_file.read_bytes()).hexdigest(),
                quantization_max_abs_error_each_joint_by_case=results,
                quantization_violations=limit_violations, passed=limit_violations == 0,
                measured_can_traffic=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=ROOT / "artifacts")
    args = parser.parse_args()
    result = can_audit(args.data / "benchmark.json", args.data / "benchmark_traces.npz")
    write_json(args.data / "can_offline.json", result)
    print(f"Quantization violations: {result['quantization_violations']}")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
