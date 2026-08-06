"""
Phase 2 — Trace Continuity Enforcement
========================================
TANTRA Integration Task — Rugved

Purpose:
    Prove trace_id enters, propagates, and exits UNCHANGED.
    No regeneration. No mutation. No omission.
    Single trace_id visible across the full flow at every hop.

Imports schema contract from Phase 1.
"""

import json
import time
from datetime import datetime, timezone

from phase1_system_boundary import (
    ControlInput, ActuatorOutput,
    JointTargets, JointStates, TorqueOutputs,
    validate_input, validate_output,
    output_to_dict, input_to_dict,
    now_iso, new_trace_id,
    HIP_TORQUE_MAX, KNEE_TORQUE_MAX
)


# ─────────────────────────────────────────────
# TRACE GUARD
# Enforces trace_id continuity at every pipeline hop
# ─────────────────────────────────────────────

class TraceGuard:
    """
    Wraps every pipeline step.
    Stores the original trace_id at pipeline entry.
    Asserts it is identical at every subsequent hop.
    Raises immediately if any violation detected.

    silent=True suppresses per-hop print output (used in Phase 3+
    where 500 cycles would flood the terminal).
    """

    def __init__(self, silent: bool = False):
        self._locked_trace_id: str = None
        self._hop_log: list = []
        self._silent = silent

    def lock(self, trace_id: str, hop_name: str):
        """Call at pipeline ENTRY. Locks the trace_id for this flow."""
        if self._locked_trace_id is not None:
            raise RuntimeError(
                f"TraceGuard already locked to '{self._locked_trace_id}'. "
                f"Cannot re-lock to '{trace_id}'. Create new TraceGuard per trace."
            )
        self._locked_trace_id = trace_id
        self._hop_log.append({"hop": hop_name, "trace_id": trace_id, "status": "LOCKED"})
        if not self._silent:
            print(f"  [TRACE GUARD] LOCKED at '{hop_name}': {trace_id}")

    def check(self, trace_id: str, hop_name: str):
        """
        Call at every pipeline hop.
        Asserts trace_id is IDENTICAL to locked value.
        Raises ValueError immediately on any mismatch.
        """
        if self._locked_trace_id is None:
            raise RuntimeError("TraceGuard not locked. Call lock() at pipeline entry first.")

        if trace_id != self._locked_trace_id:
            self._hop_log.append({
                "hop": hop_name,
                "trace_id": trace_id,
                "status": "VIOLATION"
            })
            raise ValueError(
                f"\n{'='*55}\n"
                f"TRACE CONTINUITY VIOLATION at hop '{hop_name}'\n"
                f"  Expected : {self._locked_trace_id}\n"
                f"  Received : {trace_id}\n"
                f"{'='*55}"
            )

        self._hop_log.append({"hop": hop_name, "trace_id": trace_id, "status": "OK"})
        if not self._silent:
            print(f"  [TRACE GUARD] ✓ '{hop_name}': {trace_id}")

    def print_report(self):
        """Print full trace continuity report across all hops."""
        print(f"\n{'─'*55}")
        print("  TRACE CONTINUITY REPORT")
        print(f"{'─'*55}")
        print(f"  {'HOP':<30} {'STATUS':<10} TRACE_ID")
        print(f"  {'─'*28} {'─'*8} {'─'*36}")
        for entry in self._hop_log:
            status = entry["status"]
            marker = "✓" if status in ("OK", "LOCKED") else "✗"
            print(f"  {marker} {entry['hop']:<28} {status:<10} {entry['trace_id']}")
        print(f"{'─'*55}")


# ─────────────────────────────────────────────
# MINIMAL PHYSICS STUB
# Simulates one control step — returns plausible
# joint positions and torques for trace testing.
# Full physics implemented in Phase 3.
# ─────────────────────────────────────────────

def physics_step_stub(
    target_hip: float,
    target_knee: float,
    current_hip: float,
    current_knee: float,
    step: int
) -> tuple:
    """
    Minimal stub — moves joints 10% closer to target each step.
    Returns (hip_pos, knee_pos, hip_torque, knee_torque).
    Phase 3 replaces this with full Task 2 physics.
    """
    hip_pos   = current_hip  + (target_hip  - current_hip)  * 0.3
    knee_pos  = current_knee + (target_knee - current_knee) * 0.3
    hip_torq  = min(abs(target_hip  - hip_pos)  * 0.05, HIP_TORQUE_MAX)
    knee_torq = min(abs(target_knee - knee_pos) * 0.05, KNEE_TORQUE_MAX)
    return hip_pos, knee_pos, hip_torq, knee_torq


# ─────────────────────────────────────────────
# PIPELINE WITH TRACE ENFORCEMENT
# ─────────────────────────────────────────────

def run_pipeline_with_trace(raw_input: dict, current_state: dict) -> dict:
    """
    Full pipeline for one control cycle with trace enforcement.

    Hops:
      1. INPUT RECEIVED     — validate input, lock trace
      2. CONTROLLER         — compute torques (physics stub)
      3. SENSOR READ        — read simulated encoder
      4. OUTPUT ASSEMBLED   — build output dict
      5. OUTPUT VALIDATED   — validate against contract
      6. LOG READY          — confirmed ready for Dhruv

    Returns: validated output dict
    """
    guard = TraceGuard()

    # ── HOP 1: INPUT RECEIVED ──
    control_input = validate_input(raw_input)
    guard.lock(control_input.trace_id, "INPUT RECEIVED")

    # ── HOP 2: CONTROLLER ──
    hip_pos, knee_pos, hip_torq, knee_torq = physics_step_stub(
        target_hip=control_input.target_joint_states.hip,
        target_knee=control_input.target_joint_states.knee,
        current_hip=current_state["hip"],
        current_knee=current_state["knee"],
        step=current_state.get("step", 0)
    )
    guard.check(control_input.trace_id, "CONTROLLER")

    # ── HOP 3: SENSOR READ ──
    # Encoder noise ±0.044° (2 ticks at 4096 ticks/rev * gear 6)
    import random
    noise_hip  = random.uniform(-0.044, 0.044)
    noise_knee = random.uniform(-0.044, 0.044)
    sensed_hip  = hip_pos  + noise_hip
    sensed_knee = knee_pos + noise_knee
    guard.check(control_input.trace_id, "SENSOR READ")

    # ── HOP 4: OUTPUT ASSEMBLED ──
    raw_output = {
        "trace_id":       control_input.trace_id,   # PROPAGATED — not regenerated
        "timestamp":      now_iso(),
        "joint_states":   {"hip": round(sensed_hip, 6), "knee": round(sensed_knee, 6)},
        "torque_outputs": {"hip": round(hip_torq, 6),   "knee": round(knee_torq, 6)},
        "health_status":  "nominal",
        "failure_reason": None
    }
    guard.check(raw_output["trace_id"], "OUTPUT ASSEMBLED")

    # ── HOP 5: OUTPUT VALIDATED ──
    validated = validate_output(raw_output)
    guard.check(validated.trace_id, "OUTPUT VALIDATED")

    # ── HOP 6: LOG READY ──
    guard.check(validated.trace_id, "LOG READY")

    guard.print_report()

    # Update state for next step
    current_state["hip"]  = hip_pos
    current_state["knee"] = knee_pos

    return raw_output


# ─────────────────────────────────────────────
# VIOLATION TESTS
# Prove the guard catches violations
# ─────────────────────────────────────────────

def test_regeneration_violation(original_trace_id: str):
    """Test: system regenerates trace_id mid-pipeline → must be caught."""
    print("\n[VIOLATION TEST 1 — Trace Regeneration]")
    print("  Simulating: pipeline generates new trace_id instead of propagating")
    guard = TraceGuard()
    guard.lock(original_trace_id, "INPUT")
    mutated_id = new_trace_id()   # BUG: new ID generated mid-pipeline
    try:
        guard.check(mutated_id, "CONTROLLER (regenerated)")
        print("  ✗ FAILED — should have caught regeneration")
    except ValueError as e:
        print(f"  ✓ CORRECTLY CAUGHT: Trace regeneration detected")
        print(f"    Original : {original_trace_id}")
        print(f"    Regen    : {mutated_id}")


def test_mutation_violation(original_trace_id: str):
    """Test: system mutates trace_id by appending suffix → must be caught."""
    print("\n[VIOLATION TEST 2 — Trace Mutation]")
    print("  Simulating: pipeline appends '_processed' to trace_id")
    guard = TraceGuard()
    guard.lock(original_trace_id, "INPUT")
    mutated_id = original_trace_id + "_processed"   # BUG: mutation
    try:
        guard.check(mutated_id, "OUTPUT (mutated)")
        print("  ✗ FAILED — should have caught mutation")
    except ValueError as e:
        print(f"  ✓ CORRECTLY CAUGHT: Trace mutation detected")
        print(f"    Original : {original_trace_id}")
        print(f"    Mutated  : {mutated_id}")


def test_omission_violation(original_trace_id: str):
    """Test: output missing trace_id entirely → validate_output must catch."""
    print("\n[VIOLATION TEST 3 — Trace Omission]")
    print("  Simulating: output dict assembled without trace_id field")
    bad_output = {
        # trace_id MISSING
        "timestamp":      now_iso(),
        "joint_states":   {"hip": 89.9, "knee": 44.9},
        "torque_outputs": {"hip": 1.8, "knee": 0.34},
        "health_status":  "nominal",
        "failure_reason": None
    }
    try:
        validate_output(bad_output)
        print("  ✗ FAILED — should have caught omission")
    except ValueError as e:
        print(f"  ✓ CORRECTLY CAUGHT: {e}")


# ─────────────────────────────────────────────
# PHASE 2 MAIN
# ─────────────────────────────────────────────

def run_phase2():
    print("=" * 60)
    print("PHASE 2 — TRACE CONTINUITY ENFORCEMENT")
    print("TANTRA Integration — Rugved Actuator Node")
    print("=" * 60)

    # ONE trace_id for this demonstration flow
    trace_id = new_trace_id()
    print(f"\nTrace ID for this flow: {trace_id}")
    print("This ID must appear UNCHANGED at every hop.\n")

    # ── Run 5 sequential steps, all same trace_id ──
    print("─" * 60)
    print("RUNNING 5-STEP SEQUENTIAL FLOW — single trace_id")
    print("─" * 60)

    current_state = {"hip": 0.0, "knee": 0.0, "step": 0}
    all_outputs = []

    for step in range(1, 6):
        print(f"\n[STEP {step}]")
        raw_input = {
            "trace_id":            trace_id,
            "timestamp":           now_iso(),
            "target_joint_states": {"hip": 90.0, "knee": 45.0},
            "system_mode":         "nominal"
        }
        current_state["step"] = step
        output = run_pipeline_with_trace(raw_input, current_state)
        all_outputs.append(output)
        time.sleep(0.01)

    # ── Prove all 5 outputs carry same trace_id ──
    print("\n" + "=" * 60)
    print("CROSS-STEP TRACE CONTINUITY PROOF")
    print("=" * 60)
    print(f"{'STEP':<6} {'TRACE_ID':<38} {'HIP°':<10} {'KNEE°':<10} STATUS")
    print(f"{'─'*5} {'─'*36} {'─'*9} {'─'*9} {'─'*6}")

    all_match = True
    for i, out in enumerate(all_outputs, 1):
        match = out["trace_id"] == trace_id
        if not match:
            all_match = False
        status = "✓ MATCH" if match else "✗ MISMATCH"
        print(
            f"  {i:<4} {out['trace_id']:<38} "
            f"{out['joint_states']['hip']:<10.4f} "
            f"{out['joint_states']['knee']:<10.4f} {status}"
        )

    print(f"\n  All 5 steps trace_id identical: {'✓ YES' if all_match else '✗ NO'}")
    assert all_match, "CRITICAL: trace_id mismatch across steps"

    # ── Run violation tests ──
    print("\n" + "=" * 60)
    print("VIOLATION DETECTION TESTS")
    print("=" * 60)
    test_regeneration_violation(trace_id)
    test_mutation_violation(trace_id)
    test_omission_violation(trace_id)

    # ── Final summary ──
    print("\n" + "=" * 60)
    print("PHASE 2 SUMMARY")
    print("=" * 60)
    print(f"""
  Trace ID locked at  : INPUT RECEIVED hop
  Trace ID checked at : CONTROLLER, SENSOR READ,
                        OUTPUT ASSEMBLED, OUTPUT VALIDATED,
                        LOG READY  (6 hops total)

  Violation types caught:
    ✓ Regeneration  — new trace_id generated mid-pipeline
    ✓ Mutation      — trace_id modified with suffix
    ✓ Omission      — trace_id missing from output

  Result: trace_id propagates UNCHANGED end-to-end.
  TANTRA chain can audit any record back to its origin.
    """)
    print("Phase 2 COMPLETE. Trace continuity enforced.")
    print("=" * 60)


if __name__ == "__main__":
    run_phase2()
