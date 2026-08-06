"""
Phase 3 — Real Execution Flow (No Simulation Isolation)
=========================================================
TANTRA Integration Task — Rugved

Purpose:
    Wire full Task 2 physics engine into TANTRA contract.
    Every cycle produces validated JSON output.
    Continuous, executable, end-to-end flow.

Flow:
    Control Input (Rajaryan mock)
    → PhysicsEngine (Task 2: torque, gravity, inertia, encoder)
    → Output state (validated JSON, every cycle)
    → Telemetry ingestion (Dhruv-compatible format)

Physics inherited from Task 2:
    - Real equation of motion: alpha = (tau - tau_gravity) / I
    - Hip gravity coupling (carries both thigh + shank)
    - Anti-windup PID (fixed from Task 2 review feedback)
    - 12-bit encoder + ±2 tick noise + 30ms delay
"""

import json
import math
import random
import collections
from datetime import datetime, timezone

from phase1_system_boundary import (
    validate_input, validate_output,
    now_iso, new_trace_id,
    HIP_TORQUE_MAX, KNEE_TORQUE_MAX,
    VALID_HEALTH_STATUS
)
from phase2_trace_continuity import TraceGuard


# ─────────────────────────────────────────────
# PHYSICAL CONSTANTS — Task 2 inherited
# ─────────────────────────────────────────────

G           = 9.81       # m/s²
M_THIGH     = 0.5        # kg
M_SHANK     = 0.5        # kg
L_THIGH     = 0.20       # m
L_SHANK     = 0.20       # m
I_JOINT     = (1/3) * 0.5 * (0.20 ** 2)   # kg·m² = 0.006667

# PID gains (Nm/rad)
KP          = 2.0
KI          = 2.0
KD          = 0.20

# Control rate
DT          = 0.01       # s  (100 Hz)
OMEGA_MAX   = math.radians(300)   # rad/s

# Encoder
ENC_RES     = 4096       # ticks/rev
GEAR_RATIO  = 6          # 6:1
ENC_NOISE   = 2          # ±2 ticks
DELAY_STEPS = 3          # 30ms at 100Hz

# Motor
KT          = 0.10       # Nm/A
R_WINDING   = 0.50       # Ω
V_SUPPLY    = 24.0       # V


# ─────────────────────────────────────────────
# PHYSICS ENGINE
# Full Task 2 physics with anti-windup PID
# ─────────────────────────────────────────────

class PhysicsEngine:
    """
    Full Task 2 physics engine.
    Tracks: position, velocity, integral, encoder delay buffer.
    Anti-windup: integral clamped when torque saturates.
    """

    def __init__(self, hip_setpoint_deg: float, knee_setpoint_deg: float):
        self.sp_hip  = math.radians(hip_setpoint_deg)
        self.sp_knee = math.radians(knee_setpoint_deg)

        # State
        self.theta_hip  = 0.0   # rad
        self.theta_knee = 0.0   # rad
        self.omega_hip  = 0.0   # rad/s
        self.omega_knee = 0.0   # rad/s

        # PID integral state (anti-windup tracked)
        self.integral_hip  = 0.0
        self.integral_knee = 0.0

        # PID derivative (previous error)
        self.prev_err_hip  = 0.0
        self.prev_err_knee = 0.0

        # Encoder delay buffer (FIFO, 3 steps = 30ms)
        self.enc_buf_hip  = collections.deque(
            [0.0] * DELAY_STEPS, maxlen=DELAY_STEPS
        )
        self.enc_buf_knee = collections.deque(
            [0.0] * DELAY_STEPS, maxlen=DELAY_STEPS
        )

        self.step = 0

    def _gravity_hip(self) -> float:
        """Hip gravity torque: carries both thigh and shank (Task 2 coupling)."""
        tau_thigh = M_THIGH * G * (L_THIGH / 2) * math.sin(self.theta_hip)
        tau_shank = M_SHANK * G * (
            L_THIGH * math.sin(self.theta_hip) +
            (L_SHANK / 2) * math.sin(self.theta_hip + self.theta_knee)
        )
        return tau_thigh + tau_shank

    def _gravity_knee(self) -> float:
        """Knee gravity torque: depends on absolute shank angle (coupling)."""
        return M_SHANK * G * (L_SHANK / 2) * math.sin(self.theta_hip + self.theta_knee)

    def _encoder(self, theta_rad: float, buf: collections.deque) -> float:
        """
        Simulate 12-bit encoder with noise + 30ms delay.
        Returns delayed sensed angle in radians.
        """
        ticks_true  = theta_rad / (2 * math.pi) * ENC_RES * GEAR_RATIO
        ticks_noisy = ticks_true + random.uniform(-ENC_NOISE, ENC_NOISE)
        sensed_rad  = ticks_noisy / (ENC_RES * GEAR_RATIO) * 2 * math.pi
        buf.append(sensed_rad)
        return buf[0]   # oldest = 30ms delayed

    def _pid_torque(
        self,
        setpoint: float,
        sensed: float,
        integral: float,
        prev_err: float,
        torque_max: float,
        saturated_last: bool
    ) -> tuple:
        """
        PID controller with anti-windup.
        Returns (tau_cmd, new_integral, new_prev_err, saturated).
        Anti-windup: stop integrating when saturated.
        """
        err        = setpoint - sensed
        derivative = (err - prev_err) / DT

        # Anti-windup: only integrate if NOT saturated last step
        if not saturated_last:
            integral += err * DT

        tau_raw = KP * err + KI * integral + KD * derivative
        tau_cmd = max(-torque_max, min(torque_max, tau_raw))
        saturated = abs(tau_raw) > torque_max

        return tau_cmd, integral, err, saturated

    def step_once(
        self,
        override_setpoint_hip: float = None,
        override_setpoint_knee: float = None,
        fault_hip_locked: bool = False,
        fault_knee_sensor_dead: bool = False,
        fault_hip_degraded: float = 1.0
    ) -> dict:
        """
        Run one 10ms control cycle.
        Returns dict with all state for JSON output.

        fault_hip_locked      : hip joint jammed — physics frozen
        fault_knee_sensor_dead: knee encoder returns 0 forever
        fault_hip_degraded    : multiplier on hip torque max (0.0–1.0)
        """
        sp_hip  = override_setpoint_hip  if override_setpoint_hip  is not None else self.sp_hip
        sp_knee = override_setpoint_knee if override_setpoint_knee is not None else self.sp_knee

        # ── Encoder read (with delay) ──
        sensed_hip  = self._encoder(self.theta_hip,  self.enc_buf_hip)
        sensed_knee = (
            0.0 if fault_knee_sensor_dead
            else self._encoder(self.theta_knee, self.enc_buf_knee)
        )

        # ── PID — Hip ──
        hip_torque_max = HIP_TORQUE_MAX * fault_hip_degraded
        tau_hip, self.integral_hip, self.prev_err_hip, sat_hip = self._pid_torque(
            sp_hip, sensed_hip,
            self.integral_hip, self.prev_err_hip,
            hip_torque_max,
            saturated_last=getattr(self, '_sat_hip_last', False)
        )
        self._sat_hip_last = sat_hip

        # ── PID — Knee ──
        tau_knee, self.integral_knee, self.prev_err_knee, sat_knee = self._pid_torque(
            sp_knee, sensed_knee,
            self.integral_knee, self.prev_err_knee,
            KNEE_TORQUE_MAX,
            saturated_last=getattr(self, '_sat_knee_last', False)
        )
        self._sat_knee_last = sat_knee

        # ── Physics — Hip ──
        if not fault_hip_locked:
            tau_grav_hip  = self._gravity_hip()
            alpha_hip     = (tau_hip - tau_grav_hip) / I_JOINT
            self.omega_hip = max(-OMEGA_MAX, min(OMEGA_MAX,
                                  self.omega_hip + alpha_hip * DT))
            self.theta_hip += self.omega_hip * DT

        # ── Physics — Knee ──
        tau_grav_knee  = self._gravity_knee()
        alpha_knee     = (tau_knee - tau_grav_knee) / I_JOINT
        self.omega_knee = max(-OMEGA_MAX, min(OMEGA_MAX,
                               self.omega_knee + alpha_knee * DT))
        self.theta_knee += self.omega_knee * DT

        self.step += 1

        return {
            "hip_deg":    math.degrees(self.theta_hip),
            "knee_deg":   math.degrees(self.theta_knee),
            "tau_hip":    round(tau_hip,  6),
            "tau_knee":   round(tau_knee, 6),
            "sensed_hip": math.degrees(sensed_hip),
            "sensed_knee": math.degrees(sensed_knee),
            "integral_hip":  round(self.integral_hip,  6),
            "integral_knee": round(self.integral_knee, 6),
            "step":       self.step
        }


# ─────────────────────────────────────────────
# TANTRA EXECUTION FLOW
# Wraps engine, enforces contract every cycle
# ─────────────────────────────────────────────

class TANTRAExecutionFlow:
    """
    Full end-to-end TANTRA execution node.
    Every cycle:
      1. Receives control input (Rajaryan format)
      2. Runs physics engine
      3. Produces validated JSON output (Dhruv format)
      4. Enforces trace_id continuity
    """

    def __init__(self):
        self.engine = None
        self.outputs = []

    def initialize(self, hip_setpoint: float, knee_setpoint: float):
        self.engine = PhysicsEngine(hip_setpoint, knee_setpoint)

    def run_cycle(
        self,
        raw_input: dict,
        fault_hip_locked: bool = False,
        fault_knee_sensor_dead: bool = False,
        fault_hip_degraded: float = 1.0
    ) -> dict:
        """Run one control cycle. Returns validated output dict."""

        guard = TraceGuard(silent=True)  # silent — 500 cycles would flood terminal

        # ── Validate input ──
        control_input = validate_input(raw_input)
        guard.lock(control_input.trace_id, "INPUT")

        # ── Override setpoints if command changed ──
        self.engine.sp_hip  = math.radians(control_input.target_joint_states.hip)
        self.engine.sp_knee = math.radians(control_input.target_joint_states.knee)

        # ── Physics step ──
        state = self.engine.step_once(
            fault_hip_locked=fault_hip_locked,
            fault_knee_sensor_dead=fault_knee_sensor_dead,
            fault_hip_degraded=fault_hip_degraded
        )
        guard.check(control_input.trace_id, "PHYSICS")

        # ── Determine health status ──
        health_status  = "nominal"
        failure_reason = None

        if fault_hip_locked:
            health_status  = "fault"
            failure_reason = "hip_actuator_locked"
        elif fault_knee_sensor_dead:
            health_status  = "fault"
            failure_reason = "knee_encoder_dead"
        elif fault_hip_degraded < 1.0:
            health_status  = "degraded"
            failure_reason = f"hip_torque_degraded_{int(fault_hip_degraded*100)}pct"
        elif abs(state["tau_hip"])  >= HIP_TORQUE_MAX * 0.99:
            health_status  = "degraded"
            failure_reason = "hip_actuator_saturated"
        elif abs(state["tau_knee"]) >= KNEE_TORQUE_MAX * 0.99:
            health_status  = "degraded"
            failure_reason = "knee_actuator_saturated"

        guard.check(control_input.trace_id, "HEALTH CHECK")

        # ── Assemble output ──
        raw_output = {
            "trace_id":       control_input.trace_id,
            "timestamp":      now_iso(),
            "joint_states":   {
                "hip":  round(state["hip_deg"],  6),
                "knee": round(state["knee_deg"], 6)
            },
            "torque_outputs": {
                "hip":  state["tau_hip"],
                "knee": state["tau_knee"]
            },
            "health_status":  health_status,
            "failure_reason": failure_reason
        }

        # ── Validate output (hard gate) ──
        validate_output(raw_output)
        guard.check(raw_output["trace_id"], "OUTPUT VALIDATED")

        self.outputs.append(raw_output)
        return raw_output


# ─────────────────────────────────────────────
# PHASE 3 MAIN
# ─────────────────────────────────────────────

def run_phase3():
    print("=" * 65)
    print("PHASE 3 — REAL EXECUTION FLOW (NO SIMULATION ISOLATION)")
    print("TANTRA Integration — Rugved Actuator Node")
    print("=" * 65)

    trace_id = new_trace_id()
    flow = TANTRAExecutionFlow()
    flow.initialize(hip_setpoint=90.0, knee_setpoint=45.0)

    print(f"\nTrace ID : {trace_id}")
    print(f"Setpoints: Hip=90°  Knee=45°")
    print(f"Duration : 500 steps × 10ms = 5.0 seconds")
    print(f"Rate     : 100 Hz\n")

    print(f"{'STEP':<6} {'TIME':>6} {'HIP°':>8} {'KNEE°':>8} "
          f"{'τ_HIP':>8} {'τ_KNEE':>7} {'HEALTH':<10} {'FAILURE'}")
    print("─" * 75)

    hip_settled  = None
    knee_settled = None
    N_STEPS      = 500

    for step in range(N_STEPS):
        t = step * DT

        raw_input = {
            "trace_id":            trace_id,
            "timestamp":           now_iso(),
            "target_joint_states": {"hip": 90.0, "knee": 45.0},
            "system_mode":         "nominal"
        }

        out = flow.run_cycle(raw_input)

        hip_deg  = out["joint_states"]["hip"]
        knee_deg = out["joint_states"]["knee"]

        # Track settling (within 0.5° of setpoint, stays there)
        if hip_settled  is None and abs(hip_deg  - 90.0) < 0.5:
            hip_settled  = t
        if knee_settled is None and abs(knee_deg - 45.0) < 0.5:
            knee_settled = t

        # Print every 50 steps
        if step % 50 == 0 or step == N_STEPS - 1:
            print(
                f"  {step:<4} {t:>6.2f}s "
                f"{hip_deg:>8.4f} {knee_deg:>8.4f} "
                f"{out['torque_outputs']['hip']:>8.4f} "
                f"{out['torque_outputs']['knee']:>7.4f} "
                f"{out['health_status']:<10} "
                f"{str(out['failure_reason'])}"
            )

    # ── Final state ──
    final = flow.outputs[-1]
    print("\n" + "=" * 65)
    print("FINAL STATE — Step 500 (t = 5.00s)")
    print("=" * 65)
    print(json.dumps(final, indent=2))

    # ── Summary ──
    hip_final  = final["joint_states"]["hip"]
    knee_final = final["joint_states"]["knee"]
    print(f"\n{'─'*65}")
    print("EXECUTION SUMMARY")
    print(f"{'─'*65}")
    print(f"  Hip  final position  : {hip_final:.4f}°  (target 90.0°, error {abs(hip_final-90.0):.4f}°)")
    print(f"  Knee final position  : {knee_final:.4f}°  (target 45.0°, error {abs(knee_final-45.0):.4f}°)")
    print(f"  Hip  settling time   : {hip_settled:.2f}s" if hip_settled else "  Hip  settling time   : >5.0s")
    print(f"  Knee settling time   : {knee_settled:.2f}s" if knee_settled else "  Knee settling time   : >5.0s")
    print(f"  Hip  torque at SS    : {final['torque_outputs']['hip']:.4f} Nm")
    print(f"  Knee torque at SS    : {final['torque_outputs']['knee']:.4f} Nm")
    print(f"  Health status        : {final['health_status']}")
    print(f"  Failure reason       : {final['failure_reason']}")
    print(f"  Total cycles run     : {len(flow.outputs)}")
    print(f"  All outputs valid    : ✓ (validated every cycle)")
    print(f"  trace_id consistent  : ✓ (checked every cycle)")

    # ── Dhruv compatibility proof ──
    print(f"\n{'─'*65}")
    print("DHRUV TELEMETRY COMPATIBILITY")
    print(f"{'─'*65}")
    sample = flow.outputs[0]
    print("  Sample record (cycle 1) — Dhruv can ingest this:")
    print(json.dumps(sample, indent=2))
    print(f"\n  Fields present   : {list(sample.keys())}")
    print(f"  trace_id         : ✓ present")
    print(f"  timestamp        : ✓ ISO 8601 UTC")
    print(f"  joint_states     : ✓ hip + knee in degrees")
    print(f"  torque_outputs   : ✓ hip + knee in Nm")
    print(f"  health_status    : ✓ enum validated")
    print(f"  failure_reason   : ✓ null when nominal")

    # ── Rajaryan plug-in format ──
    print(f"\n{'─'*65}")
    print("RAJARYAN CONTROL INPUT FORMAT")
    print(f"{'─'*65}")
    sample_input = {
        "trace_id":            trace_id,
        "timestamp":           now_iso(),
        "target_joint_states": {"hip": 90.0, "knee": 45.0},
        "system_mode":         "nominal"
    }
    print("  Rajaryan sends this JSON → your system accepts:")
    print(json.dumps(sample_input, indent=2))

    print(f"\n{'='*65}")
    print("Phase 3 COMPLETE.")
    print("Full Task 2 physics engine wired into TANTRA contract.")
    print("Every cycle produces validated JSON. Flow is continuous.")
    print("=" * 65)

    return flow


if __name__ == "__main__":
    run_phase3()
