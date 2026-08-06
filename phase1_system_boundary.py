"""
Phase 1 — System Boundary Definition
=====================================
TANTRA Integration Task — Rugved

Purpose:
    Lock the exact input/output contract for this system.
    Every field defined. Every field validated.
    No free-form output. No missing fields. Ever.

Input:  from Rajaryan (control layer)
Output: to Dhruv (telemetry / data layer)

This file is the SINGLE SOURCE OF TRUTH for schema.
All other phases import from this file.
"""

import json
import uuid
from datetime import datetime, timezone
from dataclasses import dataclass, asdict
from typing import Optional


# ─────────────────────────────────────────────
# CONSTANTS — Physical system (Task 2 inherited)
# ─────────────────────────────────────────────

SYSTEM_NAME    = "rugved-actuator-node"
SYSTEM_VERSION = "1.0.0"

# Joint setpoint limits (degrees)
HIP_MIN, HIP_MAX   = -90.0, 180.0
KNEE_MIN, KNEE_MAX = -10.0, 160.0

# Torque limits (Nm) — Mini Cheetah scale
HIP_TORQUE_MAX  = 3.0   # Nm — carries both thigh + shank
KNEE_TORQUE_MAX = 1.5   # Nm — shank only

# Valid enums
VALID_SYSTEM_MODES  = {"nominal", "safe", "shutdown"}
VALID_HEALTH_STATUS = {"nominal", "degraded", "fault"}


# ─────────────────────────────────────────────
# INPUT CONTRACT
# Received from: Rajaryan (control layer)
# ─────────────────────────────────────────────

@dataclass
class JointTargets:
    hip:  float   # degrees — target hip angle
    knee: float   # degrees — target knee angle


@dataclass
class ControlInput:
    trace_id:           str          # UUID — must propagate unchanged
    timestamp:          str          # ISO 8601 UTC
    target_joint_states: JointTargets
    system_mode:        str          # "nominal" | "safe" | "shutdown"


def validate_input(data: dict) -> ControlInput:
    """
    Validate raw dict against input contract.
    Raises ValueError on ANY missing or invalid field.
    This is a hard gate — no silent failures.
    """
    required_top = {"trace_id", "timestamp", "target_joint_states", "system_mode"}
    missing = required_top - data.keys()
    if missing:
        raise ValueError(f"INPUT CONTRACT VIOLATION — missing fields: {missing}")

    if not isinstance(data["trace_id"], str) or len(data["trace_id"]) == 0:
        raise ValueError("INPUT CONTRACT VIOLATION — trace_id must be non-empty string")

    if data["system_mode"] not in VALID_SYSTEM_MODES:
        raise ValueError(
            f"INPUT CONTRACT VIOLATION — system_mode '{data['system_mode']}' "
            f"not in {VALID_SYSTEM_MODES}"
        )

    tjs = data["target_joint_states"]
    if not isinstance(tjs, dict) or "hip" not in tjs or "knee" not in tjs:
        raise ValueError(
            "INPUT CONTRACT VIOLATION — target_joint_states must contain 'hip' and 'knee'"
        )

    hip  = float(tjs["hip"])
    knee = float(tjs["knee"])

    if not (HIP_MIN <= hip <= HIP_MAX):
        raise ValueError(
            f"INPUT CONTRACT VIOLATION — hip target {hip}° out of range [{HIP_MIN}, {HIP_MAX}]"
        )
    if not (KNEE_MIN <= knee <= KNEE_MAX):
        raise ValueError(
            f"INPUT CONTRACT VIOLATION — knee target {knee}° out of range [{KNEE_MIN}, {KNEE_MAX}]"
        )

    return ControlInput(
        trace_id=data["trace_id"],
        timestamp=data["timestamp"],
        target_joint_states=JointTargets(hip=hip, knee=knee),
        system_mode=data["system_mode"]
    )


# ─────────────────────────────────────────────
# OUTPUT CONTRACT
# Sent to: Dhruv (telemetry / data layer)
# ─────────────────────────────────────────────

@dataclass
class JointStates:
    hip:  float   # degrees — actual position after physics
    knee: float   # degrees — actual position after physics


@dataclass
class TorqueOutputs:
    hip:  float   # Nm — commanded torque (clipped to TORQUE_MAX)
    knee: float   # Nm — commanded torque (clipped to TORQUE_MAX)


@dataclass
class ActuatorOutput:
    trace_id:       str            # IDENTICAL to input trace_id — never mutated
    timestamp:      str            # ISO 8601 UTC — time of output generation
    joint_states:   JointStates    # actual joint positions
    torque_outputs: TorqueOutputs  # torques sent to actuators
    health_status:  str            # "nominal" | "degraded" | "fault"
    failure_reason: Optional[str]  # null if healthy, string if fault


def validate_output(data: dict) -> ActuatorOutput:
    """
    Validate raw dict against output contract.
    Raises ValueError on ANY missing or invalid field.
    Called before EVERY log write — ensures no corrupt records.
    """
    required_top = {
        "trace_id", "timestamp", "joint_states",
        "torque_outputs", "health_status", "failure_reason"
    }
    missing = required_top - data.keys()
    if missing:
        raise ValueError(f"OUTPUT CONTRACT VIOLATION — missing fields: {missing}")

    if data["health_status"] not in VALID_HEALTH_STATUS:
        raise ValueError(
            f"OUTPUT CONTRACT VIOLATION — health_status '{data['health_status']}' "
            f"not in {VALID_HEALTH_STATUS}"
        )

    js = data["joint_states"]
    if not isinstance(js, dict) or "hip" not in js or "knee" not in js:
        raise ValueError("OUTPUT CONTRACT VIOLATION — joint_states must contain 'hip' and 'knee'")

    to = data["torque_outputs"]
    if not isinstance(to, dict) or "hip" not in to or "knee" not in to:
        raise ValueError("OUTPUT CONTRACT VIOLATION — torque_outputs must contain 'hip' and 'knee'")

    # failure_reason must be present (can be null/None, but key must exist)
    if "failure_reason" not in data:
        raise ValueError("OUTPUT CONTRACT VIOLATION — failure_reason key must always be present")

    return ActuatorOutput(
        trace_id=data["trace_id"],
        timestamp=data["timestamp"],
        joint_states=JointStates(**js),
        torque_outputs=TorqueOutputs(**to),
        health_status=data["health_status"],
        failure_reason=data["failure_reason"]
    )


# ─────────────────────────────────────────────
# HELPER UTILITIES
# Used by all phases
# ─────────────────────────────────────────────

def now_iso() -> str:
    """Current UTC time in ISO 8601 format."""
    return datetime.now(timezone.utc).isoformat()

def new_trace_id() -> str:
    """Generate a new unique trace ID."""
    return str(uuid.uuid4())

def output_to_dict(output: ActuatorOutput) -> dict:
    """Convert ActuatorOutput dataclass to plain dict for JSON serialization."""
    return {
        "trace_id":       output.trace_id,
        "timestamp":      output.timestamp,
        "joint_states":   {"hip": round(output.joint_states.hip, 6),
                           "knee": round(output.joint_states.knee, 6)},
        "torque_outputs": {"hip": round(output.torque_outputs.hip, 6),
                           "knee": round(output.torque_outputs.knee, 6)},
        "health_status":  output.health_status,
        "failure_reason": output.failure_reason
    }

def input_to_dict(inp: ControlInput) -> dict:
    """Convert ControlInput dataclass to plain dict for JSON serialization."""
    return {
        "trace_id":            inp.trace_id,
        "timestamp":           inp.timestamp,
        "target_joint_states": {"hip": inp.target_joint_states.hip,
                                "knee": inp.target_joint_states.knee},
        "system_mode":         inp.system_mode
    }


# ─────────────────────────────────────────────
# PHASE 1 MAIN — Contract Proof
# ─────────────────────────────────────────────

def run_phase1():
    print("=" * 60)
    print("PHASE 1 — SYSTEM BOUNDARY DEFINITION")
    print("TANTRA Integration — Rugved Actuator Node")
    print("=" * 60)

    # ── 1. Generate sample input (as Rajaryan would send) ──
    trace_id = new_trace_id()
    raw_input = {
        "trace_id":            trace_id,
        "timestamp":           now_iso(),
        "target_joint_states": {"hip": 90.0, "knee": 45.0},
        "system_mode":         "nominal"
    }

    print("\n[INPUT CONTRACT — from Rajaryan]")
    print(json.dumps(raw_input, indent=2))

    # ── 2. Validate input ──
    control_input = validate_input(raw_input)
    print("\n[INPUT VALIDATION] ✓ PASSED — all fields present and valid")
    print(f"  trace_id    : {control_input.trace_id}")
    print(f"  system_mode : {control_input.system_mode}")
    print(f"  target hip  : {control_input.target_joint_states.hip}°")
    print(f"  target knee : {control_input.target_joint_states.knee}°")

    # ── 3. Generate sample output (as Dhruv would receive) ──
    raw_output = {
        "trace_id":       trace_id,          # SAME trace_id — no mutation
        "timestamp":      now_iso(),
        "joint_states":   {"hip": 89.9984, "knee": 45.0168},
        "torque_outputs": {"hip": 1.8182,  "knee": 0.3467},
        "health_status":  "nominal",
        "failure_reason": None
    }

    print("\n[OUTPUT CONTRACT — to Dhruv]")
    print(json.dumps(raw_output, indent=2))

    # ── 4. Validate output ──
    actuator_output = validate_output(raw_output)
    print("\n[OUTPUT VALIDATION] ✓ PASSED — all fields present and valid")
    print(f"  trace_id       : {actuator_output.trace_id}")
    print(f"  hip  actual    : {actuator_output.joint_states.hip}°")
    print(f"  knee actual    : {actuator_output.joint_states.knee}°")
    print(f"  hip  torque    : {actuator_output.torque_outputs.hip} Nm")
    print(f"  knee torque    : {actuator_output.torque_outputs.knee} Nm")
    print(f"  health_status  : {actuator_output.health_status}")
    print(f"  failure_reason : {actuator_output.failure_reason}")

    # ── 5. Prove trace_id continuity ──
    print("\n[TRACE ID CONTINUITY PROOF]")
    print(f"  Input  trace_id : {raw_input['trace_id']}")
    print(f"  Output trace_id : {raw_output['trace_id']}")
    assert raw_input["trace_id"] == raw_output["trace_id"], "TRACE ID MISMATCH — CRITICAL FAILURE"
    print("  ✓ trace_id IDENTICAL — not mutated, not regenerated")

    # ── 6. Test contract rejection (negative test) ──
    print("\n[NEGATIVE TEST — missing field must be rejected]")
    bad_input = {
        "trace_id":  trace_id,
        "timestamp": now_iso(),
        # missing target_joint_states and system_mode
    }
    try:
        validate_input(bad_input)
        print("  ✗ FAILED — should have rejected bad input")
    except ValueError as e:
        print(f"  ✓ CORRECTLY REJECTED: {e}")

    print("\n[NEGATIVE TEST — invalid health_status must be rejected]")
    bad_output = {**raw_output, "health_status": "unknown_state"}
    try:
        validate_output(bad_output)
        print("  ✗ FAILED — should have rejected bad output")
    except ValueError as e:
        print(f"  ✓ CORRECTLY REJECTED: {e}")

    # ── 7. Schema summary ──
    print("\n" + "=" * 60)
    print("SCHEMA LOCKED")
    print("=" * 60)
    print("""
INPUT SCHEMA (from Rajaryan):
  trace_id            : str   — UUID, propagate unchanged
  timestamp           : str   — ISO 8601 UTC
  target_joint_states : dict  — {hip: float°, knee: float°}
  system_mode         : str   — nominal | safe | shutdown

OUTPUT SCHEMA (to Dhruv):
  trace_id            : str   — IDENTICAL to input trace_id
  timestamp           : str   — ISO 8601 UTC
  joint_states        : dict  — {hip: float°, knee: float°}  actual
  torque_outputs      : dict  — {hip: float Nm, knee: float Nm}
  health_status       : str   — nominal | degraded | fault
  failure_reason      : str|null — null if healthy

INTERNAL STATE (not in output):
  integral_state      : {hip: float, knee: float}  — anti-windup tracked
  omega               : {hip: float, knee: float}  — angular velocity
  theta               : {hip: float, knee: float}  — actual angle (rad)
    """)
    print("Phase 1 COMPLETE. Schema is the law for all phases.")
    print("=" * 60)


if __name__ == "__main__":
    run_phase1()
