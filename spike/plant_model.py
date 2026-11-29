#!/usr/bin/env python3
"""F450 propulsion + body-drag plant model (stdlib only, no Sim/SITL dependency).

Drop-in plant for a 400-800 Hz simulation loop: give it four PWM commands, the
loop timestep and the air-relative velocity; it returns per-motor thrust,
per-motor current, pack bus voltage and the body drag force.

    from plant_model import PlantModel

    plant = PlantModel()                       # 0.981 kg F450, 3S, 1045 props
    out = plant.step([1500, 1500, 1500, 1500], dt=1 / 400,
                     velocity_body=(0.0, 0.0, -1.0),    # 1 m/s climbing
                     wind_body=(0.0, 0.0, 0.0))
    out.thrust_n          # (n1, n2, n3, n4) newtons, along body -z
    out.drag_body_n       # (x, y, z) newtons in body FRD, opposes v_rel
    out.total_current_a   # A drawn from the pack
    out.bus_voltage_v     # V after sag

No imports outside the standard library; safe to run at 800 Hz in pure Python
(see ``benchmark()`` / the ``Performance`` test case).

Frames
------
``velocity_body`` and ``wind_body`` are body-FRD (x forward, y right, z down),
m/s.  Thrust acts along body -z.  ``wind_body`` is the velocity of the air mass,
so the aerodynamically relevant quantity is ``velocity_body - wind_body``: a
tailwind equal to the airspeed gives zero drag.  The caller is responsible for
rotating world velocity into the body frame; this module has no world model.

Model
-----
::

    pwm --linear duty--> V_motor --motor + prop load--> w (rad/s)
        --first-order lag tau--> T = k_T w^2,  Q = k_Q w^2

    k_T = Ct * rho * D^4 / (4*pi^2)        [T = Ct*rho*n^2*D^4, n in rev/s]
    k_Q = Cp * rho * D^5 / (8*pi^3)        [Q = Cp*rho*n^2*D^5/(2*pi)]

Steady-state rotor speed for one motor comes from the torque balance::

    eta*Kt*(I - Io) = k_Q*w^2                  shaft torque = aero load
    I = (V - Ke*w) / R,   R = Rm + R_esc       motor electrical equation
    => k_Q*w^2 + (eta*Kt*Ke/R)*w + eta*Kt*Io - eta*Kt*V/R = 0
       w = (-a1 + sqrt(a1^2 - 4*k_Q*a0)) / (2*k_Q),  a1 = eta*Kt*Ke/R

with the back-EMF constant Ke = 60/(2*pi*Kv) V.s/rad and, in SI, Kt = Ke N.m/A.
This is a load-dependent actuator: rotor speed falls as the prop loads up, so
thrust is not linear in PWM (unlike the existing backend's T = (pwm-1000)*0.01).

Pack bus voltage is the fixed point of::

    V = Voc - (sum_i I_i + I_avionics) * R_pack
    I_i = clip((thr_i*V - Ke*w_i)/R, 0, I_esc_limit)

solved in closed form: per-motor current is piecewise linear in V, so ``V`` can
be written directly for a trial set of current-clipped motors, and the set is
refined until self-consistent (``bus_iterations`` caps the passes; one pass in
normal flight, none of the four motors clipped).  ``I_esc_limit`` is a hard ESC
ceiling: when the unconstrained operating point would exceed it the rotor speed
is instead pinned to the speed that draws exactly the limit, so current never
exceeds 30 A.  Regeneration is not modelled (negative electrical current clips
to 0); the rotor still spools down through the lag.

Rotor lag
---------
State is the rotor speed per motor.  Each step advances it with the exact
zero-order-hold solution of dw/dt = (w_ss - w)/tau::

    w += (w_ss - w) * (1 - exp(-dt/tau))

which is unconditionally stable at any dt (unlike an explicit Euler step) and
exact for a constant voltage command.  Because thrust goes as w^2, thrust rise
is slightly slower than a first-order response on thrust itself: 10-90% takes
2.6*tau (78 ms at tau = 30 ms) when the bus voltage is constant.  At full
throttle from rest it takes ~120 ms, because pack sag and the ESC current
ceiling hold the available voltage down until the rotors have spun up.

.. warning:: Assumption consistency (read before trusting absolute numbers)

   Three of the supplied aero constants over-determine the rotor.  For any
   rotor, FOM = P_ideal/P_shaft = Ct^1.5 * sqrt(2/pi) / Cp, so
   {Ct=0.10, Cp=0.030, FOM=0.65} cannot all be true (0.10/0.030 implies
   FOM=0.841).  ``cp_source`` selects which pair wins:

   * ``"fom"`` (default): trust Ct and FOM, derive Cp = 0.03882.  This is the
     configuration that reproduces the required static sanity targets
     (700-900 g/motor at full throttle, hover at 45-55% throttle).
   * ``"spec"``: trust Ct=0.10 and Cp=0.030 verbatim, FOM is then a derived
     quantity (0.841) and the plant is ~19% optimistic on rpm at the top end
     (~1.03 kg/motor static).

Assumptions that are *not* measured on this airframe are listed in
``ASSUMPTIONS`` below and repeated by ``PlantModel.describe()``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# --------------------------------------------------------------------------
# Platform constants (see ASSUMPTIONS for provenance of each)
# --------------------------------------------------------------------------
RHO = 1.225                     # kg/m3, ISA sea level
GRAVITY = 9.80665               # m/s2
D_PROP = 0.254                  # m, 10x4.5 in -> 254 mm
CT = 0.10                       # thrust coefficient, n in rev/s
CP_SPEC = 0.030                 # power coefficient as supplied
FOM = 0.65                      # prop figure of merit as supplied
KV_RPM_PER_V = 920.0            # nameplate
RM_OHM = 0.12                   # motor phase resistance, cold
IO_A = 0.5                      # no-load current
ETA_DRIVETRAIN = 0.85           # ESC + bearing + wiring mechanical efficiency
TAU_MOTOR_S = 0.030             # rotor first-order lag
CDA_M2 = 0.04                   # body drag area, 0.03-0.05 plausible
CELLS = 3
V_CELL_FULL = 4.20              # 12.6 V pack hot off the charger
V_CELL_NOMINAL = 3.70           # 11.1 V nominal
PACK_R_OHM = 0.03               # lumped pack internal resistance
ESC_CURRENT_LIMIT_A = 30.0      # per-ESC ceiling
PWM_MIN = 1000.0
PWM_MAX = 2000.0
MASS_AUW_KG = 0.981             # measured 2026-09-02 (project record)
N_MOTORS = 4

# ArduPilot Quad-X spin directions: 1 FR + 2 RL CCW, 3 FL + 4 RR CW.
# Reaction torque about body +z is -sign_i * Q_i.  Assumed wiring, not measured.
SPIN_SIGN = (1.0, 1.0, -1.0, -1.0)

#: Provenance of every number above.  ``"measured"`` items are the only ones
#: with bench/flight evidence; everything else is a catalogue or textbook value.
ASSUMPTIONS = (
    ("mass_kg = 0.981", "measured", "project record 2026-09-02 (AUW, 450 mm frame)"),
    ("D = 0.254 m", "nominal", "10x4.5 in prop, imperial size to mm; not callipered"),
    ("Ct = 0.10", "assumed", "textbook small-prop value; no bench thrust stand data"),
    ("Cp = 0.030", "assumed", "supplied value; see cp_source inconsistency note"),
    ("FOM = 0.65", "assumed", "supplied value; used to derive Cp in default mode"),
    ("Kv = 920 rpm/V", "nameplate", "motor label, unmeasured; +-5% unit spread typical"),
    ("Rm = 0.12 ohm", "assumed", "typical 2212, cold winding; no temperature rise modelled"),
    ("Io = 0.5 A", "assumed", "no-load current at ~10 V; unmeasured"),
    ("eta_drivetrain = 0.85", "assumed", "ESC + bearings + wiring, not bench-measured"),
    ("tau_motor = 0.030 s", "assumed", "required by the task; spool-down uses same tau"),
    ("pack_r = 0.03 ohm", "assumed", "lumped 3S pack; no cell-level, SoC or thermal model"),
    ("Voc = 3 x 4.20 V", "assumed", "full-charge rest voltage; no surface-charge decay"),
    ("ESC limit = 30 A", "nameplate", "hard ceiling, no thermal derating"),
    ("CdA = 0.04 m2", "assumed", "isotropic in body axes; real frame is not (props add vertical area)"),
    ("pwm -> duty is linear", "assumed", "1000-2000 us maps 0-100%; no ESC deadband or curve"),
)


# --------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class PlantConfig:
    """Tunable plant parameters.  Defaults are the assumed F450 values."""

    n_motors: int = N_MOTORS
    rho: float = RHO
    gravity: float = GRAVITY
    D_m: float = D_PROP
    Ct: float = CT
    Cp_spec: float = CP_SPEC
    FOM: float = FOM
    cp_source: str = "fom"
    Kv_rpm_per_v: float = KV_RPM_PER_V
    Rm_ohm: float = RM_OHM
    Io_a: float = IO_A
    eta_drivetrain: float = ETA_DRIVETRAIN
    esc_r_ohm: float = 0.0
    esc_current_limit_a: float = ESC_CURRENT_LIMIT_A
    tau_motor_s: float = TAU_MOTOR_S
    tau_spindown_s: float | None = None
    cells: int = CELLS
    v_cell_full_v: float = V_CELL_FULL
    pack_r_ohm: float = PACK_R_OHM
    avionics_current_a: float = 0.0
    cda_m2: float = CDA_M2
    cda_vertical_m2: float | None = None
    pwm_min: float = PWM_MIN
    pwm_max: float = PWM_MAX
    bus_iterations: int = 6      # max active-set passes in the bus solve

    def __post_init__(self) -> None:
        if self.cp_source not in ("fom", "spec"):
            raise ValueError(f"cp_source must be 'fom' or 'spec', got {self.cp_source!r}")
        for name in ("rho", "D_m", "Ct", "Cp_spec", "FOM", "Kv_rpm_per_v",
                     "Rm_ohm", "tau_motor_s", "pwm_max"):
            if getattr(self, name) <= 0.0:
                raise ValueError(f"{name} must be > 0, got {getattr(self, name)!r}")
        if not 0.0 < self.eta_drivetrain <= 1.0:
            raise ValueError(f"eta_drivetrain must be in (0, 1], got {self.eta_drivetrain!r}")
        if self.Io_a < 0.0:
            raise ValueError(f"Io_a must be >= 0, got {self.Io_a!r}")
        if self.esc_r_ohm < 0.0 or self.pack_r_ohm < 0.0:
            raise ValueError("resistances must be >= 0")
        if self.cda_m2 < 0.0 or (self.cda_vertical_m2 is not None and self.cda_vertical_m2 < 0.0):
            raise ValueError("CdA must be >= 0")
        if self.pwm_max <= self.pwm_min:
            raise ValueError("pwm_max must exceed pwm_min")
        if self.tau_spindown_s is not None and self.tau_spindown_s <= 0.0:
            raise ValueError("tau_spindown_s must be > 0 or None")
        if self.bus_iterations < 1:
            raise ValueError("bus_iterations must be >= 1")

    # -- derived electrical constants ------------------------------------
    @property
    def ke_v_per_rads(self) -> float:
        """Back-EMF constant Ke = 60/(2*pi*Kv), V.s/rad."""
        return 60.0 / (2.0 * math.pi * self.Kv_rpm_per_v)

    @property
    def kt_nm_per_a(self) -> float:
        """Torque constant, N.m/A (numerically equal to Ke in SI)."""
        return self.ke_v_per_rads

    @property
    def r_series_ohm(self) -> float:
        return self.Rm_ohm + self.esc_r_ohm

    @property
    def v_pack_oc_v(self) -> float:
        return self.cells * self.v_cell_full_v

    @property
    def v_pack_nominal_v(self) -> float:
        return self.cells * V_CELL_NOMINAL

    # -- derived aero constants ------------------------------------------
    @property
    def cp_effective(self) -> float:
        """Power coefficient actually used by the model."""
        if self.cp_source == "spec":
            return self.Cp_spec
        return self.Ct ** 1.5 * math.sqrt(2.0 / math.pi) / self.FOM

    @property
    def k_thrust(self) -> float:
        """T = k_thrust * w^2, N/(rad/s)^2."""
        return self.Ct * self.rho * self.D_m ** 4 / (4.0 * math.pi ** 2)

    @property
    def k_torque(self) -> float:
        """Q = k_torque * w^2, N.m/(rad/s)^2."""
        return self.cp_effective * self.rho * self.D_m ** 5 / (8.0 * math.pi ** 3)

    @property
    def disk_area_m2(self) -> float:
        return math.pi * self.D_m ** 2 / 4.0

    @property
    def tau_down_s(self) -> float:
        return self.tau_motor_s if self.tau_spindown_s is None else self.tau_spindown_s

    def implied_fom(self, cp: float | None = None) -> float:
        """FOM implied by (Ct, Cp): Ct^1.5*sqrt(2/pi)/Cp."""
        cp = self.cp_effective if cp is None else cp
        return self.Ct ** 1.5 * math.sqrt(2.0 / math.pi) / cp


# --------------------------------------------------------------------------
# Output container
# --------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class PlantOutput:
    """One plant evaluation.  Tuples are per-motor unless stated otherwise."""

    thrust_n: tuple[float, ...]
    motor_rpm: tuple[float, ...]
    motor_current_a: tuple[float, ...]
    motor_torque_nm: tuple[float, ...]
    throttle: tuple[float, ...]
    total_thrust_n: float
    bus_voltage_v: float
    total_current_a: float
    electrical_power_w: float
    drag_body_n: tuple[float, float, float]
    yaw_torque_nm: float
    airspeed_mps: float
    time_s: float

    @property
    def net_force_body_n(self) -> tuple[float, float, float]:
        """Thrust + drag in body FRD (thrust along -z), N.  Convenience only."""
        dx, dy, dz = self.drag_body_n
        return (dx, dy, dz - self.total_thrust_n)

    def as_dict(self) -> dict:
        return {
            "thrust_n": list(self.thrust_n),
            "motor_rpm": list(self.motor_rpm),
            "motor_current_a": list(self.motor_current_a),
            "motor_torque_nm": list(self.motor_torque_nm),
            "throttle": list(self.throttle),
            "total_thrust_n": self.total_thrust_n,
            "bus_voltage_v": self.bus_voltage_v,
            "total_current_a": self.total_current_a,
            "electrical_power_w": self.electrical_power_w,
            "drag_body_n": list(self.drag_body_n),
            "yaw_torque_nm": self.yaw_torque_nm,
            "airspeed_mps": self.airspeed_mps,
            "time_s": self.time_s,
        }


def _as_vec3(value, name: str) -> tuple[float, float, float]:
    if value is None:
        return (0.0, 0.0, 0.0)
    try:
        x, y, z = value
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a 3-sequence (x, y, z), got {value!r}") from exc
    return (float(x), float(y), float(z))


# --------------------------------------------------------------------------
# Plant
# --------------------------------------------------------------------------
class PlantModel:
    """F450 propulsion and drag plant with rotor-speed state.

    Parameters
    ----------
    config : PlantConfig, optional
        Plant parameters; defaults are the assumed F450 values.
    mass_kg : float, optional
        AUW used by ``hover_pwm`` / ``describe``.  Does not enter ``step``
        (the caller owns rigid-body dynamics).
    initial_rpm : float
        Rotor speed at t = 0 for every motor.  Use 0 for a cold start, or
        ``reset_to_hover()`` to start trimmed.
    """

    def __init__(self, config: PlantConfig | None = None, mass_kg: float = MASS_AUW_KG,
                 initial_rpm: float = 0.0) -> None:
        self.cfg = config if config is not None else PlantConfig()
        self.mass_kg = float(mass_kg)
        cfg = self.cfg

        # Hot-path copies: avoid property/math work inside the 800 Hz loop.
        self._ke = cfg.ke_v_per_rads
        self._kt = cfg.kt_nm_per_a
        self._r = cfg.r_series_ohm
        self._r_pack = cfg.pack_r_ohm
        self._v_oc = cfg.v_pack_oc_v
        self._eta = cfg.eta_drivetrain
        self._io = cfg.Io_a
        self._kq = cfg.k_torque
        self._k_thrust = cfg.k_thrust
        self._tau_up = cfg.tau_motor_s
        self._tau_down = cfg.tau_down_s
        self._ilim = float(cfg.esc_current_limit_a) if cfg.esc_current_limit_a else math.inf
        self._cda_xy = cfg.cda_m2
        self._cda_z = cfg.cda_m2 if cfg.cda_vertical_m2 is None else cfg.cda_vertical_m2
        self._pwm_span = cfg.pwm_max - cfg.pwm_min
        self._n_iter = int(cfg.bus_iterations)
        self._n = int(cfg.n_motors)

        # Speed that draws exactly the ESC current ceiling (inf if unreachable).
        head = self._eta * self._kt * (self._ilim - self._io)
        self._omega_at_ilim = math.sqrt(head / self._kq) if head > 0.0 else 0.0

        self._omega = [0.0] * self._n
        self._time = 0.0
        self._v_bus = self._v_oc
        self.reset(initial_rpm=initial_rpm)

    # -- state -----------------------------------------------------------
    def reset(self, initial_rpm: float = 0.0, initial_bus_v: float | None = None) -> None:
        """Clear the rotor state and clock."""
        omega = max(0.0, float(initial_rpm)) * 2.0 * math.pi / 60.0
        self._omega = [omega] * self._n
        self._time = 0.0
        self._v_bus = self._v_oc if initial_bus_v is None else float(initial_bus_v)

    def reset_to_hover(self, mass_kg: float | None = None) -> float:
        """Set every rotor to the steady speed that holds ``mass_kg``.  Returns PWM."""
        pwm = self.hover_pwm(mass_kg)
        throttle = (pwm - self.cfg.pwm_min) / self._pwm_span
        v_bus = self._solve_bus_quasi([throttle] * self._n)[0]
        omega = self._omega_ss(throttle * v_bus)
        self._omega = [omega] * self._n
        self._v_bus = v_bus
        self._time = 0.0
        return pwm

    @property
    def time_s(self) -> float:
        return self._time

    @property
    def motor_omega_rad_s(self) -> tuple[float, ...]:
        return tuple(self._omega)

    @property
    def motor_rpm(self) -> tuple[float, ...]:
        return tuple(w * 60.0 / (2.0 * math.pi) for w in self._omega)

    @property
    def bus_voltage_v(self) -> float:
        return self._v_bus

    # -- pwm handling ----------------------------------------------------
    def _throttles(self, pwm) -> tuple[float, ...]:
        """pwm (scalar broadcast, or one value per motor) -> duty in [0, 1]."""
        if isinstance(pwm, (int, float)):
            raw = [float(pwm)] * self._n
        else:
            raw = [float(p) for p in pwm]
            if len(raw) != self._n:
                raise ValueError(f"expected {self._n} pwm values, got {len(raw)}")
        lo = self.cfg.pwm_min
        return tuple(min(1.0, max(0.0, (p - lo) / self._pwm_span)) for p in raw)

    # -- electrical ------------------------------------------------------
    def _omega_ss(self, v_motor: float) -> float:
        """Steady-state rotor speed (rad/s) for a motor terminal voltage."""
        if v_motor <= 0.0:
            return 0.0
        kq = self._kq
        a1 = self._eta * self._ke * self._ke / self._r
        a0 = self._eta * self._kt * self._io - self._eta * self._kt * v_motor / self._r
        disc = a1 * a1 - 4.0 * kq * a0
        if disc <= 0.0:
            return 0.0
        omega = (-a1 + math.sqrt(disc)) / (2.0 * kq)
        if omega > self._omega_at_ilim:
            omega = self._omega_at_ilim
        return omega if omega > 0.0 else 0.0

    def _current(self, v_motor: float, omega: float) -> float:
        """Motor/pack current, clipped to [0, ESC limit] (no regeneration)."""
        current = (v_motor - self._ke * omega) / self._r
        if current < 0.0:
            return 0.0
        return self._ilim if current > self._ilim else current

    def _solve_bus(self, throttles, omegas, v_guess: float) -> float:
        """Exact bus voltage for the given rotor state.

        Per-motor current is piecewise linear in the bus voltage::

            I_i = clip((thr_i*V - Ke*w_i)/R, 0, I_esc)

        so ``V = Voc - Rp*(sum I_i + I_av)`` is solved in closed form for a
        trial set of clipped motors, and the set is refined until it is
        self-consistent (at most a handful of passes; one in normal flight).
        ``v_guess`` is only used as a seed for the classification.
        """
        if self._r_pack <= 0.0:
            return self._v_oc
        n = len(throttles)
        # mode: 0 = free, -1 = clipped at zero, +1 = clipped at the ESC limit
        mode = [0] * n
        v = v_guess
        for _ in range(self._n_iter):
            free_den = 1.0
            numer = self._v_oc - self._r_pack * self.cfg.avionics_current_a
            for i, (thr, omega, m) in enumerate(zip(throttles, omegas, mode)):
                if m == 0:
                    free_den += self._r_pack * thr / self._r
                    numer += self._r_pack * self._ke * omega / self._r
                elif m > 0:
                    numer -= self._r_pack * self._ilim
            v = numer / free_den
            changed = False
            for i, (thr, omega) in enumerate(zip(throttles, omegas)):
                raw = (thr * v - self._ke * omega) / self._r
                m = -1 if raw < 0.0 else (1 if raw > self._ilim else 0)
                if m != mode[i]:
                    mode[i] = m
                    changed = True
            if not changed:
                break
        return v

    def _solve_bus_quasi(self, throttles) -> tuple[float, list[float]]:
        """Bus voltage and steady-state rotor speeds, self-consistent."""
        v = self._v_oc
        omega = [0.0] * len(throttles)
        for _ in range(40):
            omega = [self._omega_ss(thr * v) for thr in throttles]
            v_new = self._solve_bus(throttles, omega, v)
            if abs(v_new - v) < 1e-12:
                v = v_new
                break
            v = v_new
        omega = [self._omega_ss(thr * v) for thr in throttles]
        return v, omega

    # -- drag ------------------------------------------------------------
    def drag_force(self, velocity_body=(0.0, 0.0, 0.0),
                   wind_body=(0.0, 0.0, 0.0)) -> tuple[float, float, float]:
        """Quadratic body drag F = -0.5*rho*CdA*|v_rel|*v_rel, N (body FRD).

        ``v_rel = velocity_body - wind_body``.  Same CdA on x/y unless
        ``cda_vertical_m2`` is set, in which case z uses that value.
        """
        vel = _as_vec3(velocity_body, "velocity_body")
        wind = _as_vec3(wind_body, "wind_body")
        rx, ry, rz = vel[0] - wind[0], vel[1] - wind[1], vel[2] - wind[2]
        speed = math.sqrt(rx * rx + ry * ry + rz * rz)
        if speed < 1e-12:
            return (0.0, 0.0, 0.0)
        k_xy = 0.5 * self.cfg.rho * self._cda_xy * speed
        k_z = 0.5 * self.cfg.rho * self._cda_z * speed
        return (-k_xy * rx, -k_xy * ry, -k_z * rz)

    # -- outputs ---------------------------------------------------------
    def _make_output(self, throttles, omega, v_bus, velocity_body, wind_body,
                     time_s: float) -> PlantOutput:
        thrust = [self._k_thrust * w * w for w in omega]
        torque = [self._kq * w * w for w in omega]
        current = [self._current(thr * v_bus, w) for thr, w in zip(throttles, omega)]
        total_current = sum(current) + self.cfg.avionics_current_a
        drag = self.drag_force(velocity_body, wind_body)
        vel = _as_vec3(velocity_body, "velocity_body")
        wind = _as_vec3(wind_body, "wind_body")
        airspeed = math.sqrt(sum((a - b) ** 2 for a, b in zip(vel, wind)))
        yaw = -sum(s * q for s, q in zip(SPIN_SIGN[: self._n], torque))
        return PlantOutput(
            thrust_n=tuple(thrust),
            motor_rpm=tuple(w * 60.0 / (2.0 * math.pi) for w in omega),
            motor_current_a=tuple(current),
            motor_torque_nm=tuple(torque),
            throttle=tuple(throttles),
            total_thrust_n=sum(thrust),
            bus_voltage_v=v_bus,
            total_current_a=total_current,
            electrical_power_w=v_bus * total_current,
            drag_body_n=drag,
            yaw_torque_nm=yaw,
            airspeed_mps=airspeed,
            time_s=time_s,
        )

    # -- main entry points ------------------------------------------------
    def step(self, pwm, dt: float, velocity_body=(0.0, 0.0, 0.0),
             wind_body=(0.0, 0.0, 0.0)) -> PlantOutput:
        """Advance the plant by ``dt`` seconds and return the new outputs.

        ``pwm`` is 1000-2000 us, either one scalar (broadcast to all motors) or
        one value per motor; out-of-range values are clipped to the endpoints.
        """
        dt = float(dt)
        if not dt > 0.0:
            raise ValueError(f"dt must be > 0, got {dt!r}")
        throttles = self._throttles(pwm)

        # 1. Bus voltage consistent with the rotor state carried into this step.
        v_bus = self._solve_bus(throttles, self._omega, self._v_bus)

        # 2. Rotor speed: exact ZOH first-order lag toward the steady state.
        omega_new = []
        for thr, omega in zip(throttles, self._omega):
            w_ss = self._omega_ss(thr * v_bus)
            tau = self._tau_up if w_ss >= omega else self._tau_down
            alpha = -math.expm1(-dt / tau)
            w = omega + (w_ss - omega) * alpha
            omega_new.append(max(w, 0.0))

        # 3. Bus voltage consistent with the new state (currents fall as rotors
        #    spin up, so the sag from step 1 is slightly pessimistic).
        v_bus = self._solve_bus(throttles, omega_new, v_bus)

        self._omega = omega_new
        self._v_bus = v_bus
        self._time += dt
        return self._make_output(throttles, omega_new, v_bus,
                                 velocity_body, wind_body, self._time)

    def quasi_static(self, pwm, velocity_body=(0.0, 0.0, 0.0),
                     wind_body=(0.0, 0.0, 0.0)) -> PlantOutput:
        """Steady-state operating point for ``pwm``; does not touch the state."""
        throttles = self._throttles(pwm)
        v_bus, omega = self._solve_bus_quasi(throttles)
        return self._make_output(throttles, omega, v_bus,
                                 velocity_body, wind_body, self._time)

    # -- helpers ----------------------------------------------------------
    def thrust_for_rpm(self, rpm: float) -> float:
        """Static thrust (N) for a rotor speed in rpm, T = Ct*rho*n^2*D^4."""
        n = float(rpm) / 60.0
        return self.cfg.Ct * self.cfg.rho * n * n * self.cfg.D_m ** 4

    def rpm_for_thrust(self, thrust_n: float) -> float:
        """Inverse of :meth:`thrust_for_rpm`."""
        if thrust_n <= 0.0:
            return 0.0
        n = math.sqrt(thrust_n / (self.cfg.Ct * self.cfg.rho * self.cfg.D_m ** 4))
        return n * 60.0

    def hover_pwm(self, mass_kg: float | None = None,
                  velocity_body=(0.0, 0.0, 0.0),
                  wind_body=(0.0, 0.0, 0.0)) -> float:
        """PWM (all motors) whose steady-state total thrust carries mass at zero
        body acceleration in level flight.

        With a non-zero velocity this only balances thrust against weight and the
        vertical component of drag; it is not an attitude solution.
        """
        mass = self.mass_kg if mass_kg is None else float(mass_kg)
        drag = self.drag_force(velocity_body, wind_body)
        need = mass * self.cfg.gravity - drag[2]     # drag z is +ve downwards
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            v_bus, omega = self._solve_bus_quasi([mid] * self._n)
            if self._k_thrust * omega[0] ** 2 * self._n < need:
                lo = mid
            else:
                hi = mid
        return self.cfg.pwm_min + 0.5 * (lo + hi) * self._pwm_span

    def hover_throttle(self, mass_kg: float | None = None, **kwargs) -> float:
        """Hover throttle as a 0-1 fraction."""
        return (self.hover_pwm(mass_kg, **kwargs) - self.cfg.pwm_min) / self._pwm_span

    def static_thrust_n(self, pwm=None) -> float:
        """Total steady-state thrust (N) at full throttle or at a given PWM."""
        if pwm is None:
            pwm = self.cfg.pwm_max
        return self.quasi_static(pwm).total_thrust_n

    def describe(self) -> dict:
        """Every constant, derived value and sanity check, for logging."""
        full = self.quasi_static(self.cfg.pwm_max)
        hover_pwm = self.hover_pwm()
        return {
            "config": {
                "cp_source": self.cfg.cp_source,
                "Cp_spec": self.cfg.Cp_spec,
                "Cp_effective": self.cfg.cp_effective,
                "Ct": self.cfg.Ct,
                "FOM_supplied": self.cfg.FOM,
                "FOM_implied": self.cfg.implied_fom(),
                "Kv_rpm_per_v": self.cfg.Kv_rpm_per_v,
                "Ke_v_per_rads": self.cfg.ke_v_per_rads,
                "Rm_ohm": self.cfg.Rm_ohm,
                "esc_r_ohm": self.cfg.esc_r_ohm,
                "Io_a": self.cfg.Io_a,
                "eta_drivetrain": self.cfg.eta_drivetrain,
                "tau_motor_s": self.cfg.tau_motor_s,
                "tau_spindown_s": self.cfg.tau_down_s,
                "v_pack_oc_v": self.cfg.v_pack_oc_v,
                "pack_r_ohm": self.cfg.pack_r_ohm,
                "esc_current_limit_a": self.cfg.esc_current_limit_a,
                "cda_m2": self.cfg.cda_m2,
                "cda_vertical_m2": self._cda_z,
                "mass_kg": self.mass_kg,
                "k_thrust_n_per_rads2": self.cfg.k_thrust,
                "k_torque_nm_per_rads2": self.cfg.k_torque,
            },
            "sanity": {
                "full_throttle_rpm": full.motor_rpm[0],
                "full_throttle_thrust_n_per_motor": full.thrust_n[0],
                "full_throttle_thrust_gf_per_motor": full.thrust_n[0] / 9.80665 * 1000.0,
                "full_throttle_current_a_per_motor": full.motor_current_a[0],
                "full_throttle_bus_v": full.bus_voltage_v,
                "full_throttle_power_w": full.electrical_power_w,
                "thrust_to_weight": full.total_thrust_n / (self.mass_kg * self.cfg.gravity),
                "hover_pwm": hover_pwm,
                "hover_throttle": (hover_pwm - self.cfg.pwm_min) / self._pwm_span,
                "hover_thrust_per_motor_n": self.mass_kg * self.cfg.gravity / self._n,
            },
            "assumptions": [{"quantity": q, "status": s, "note": n} for q, s, n in ASSUMPTIONS],
        }


def benchmark(n_steps: int = 2000, dt: float = 1.0 / 400.0) -> float:
    """Steps per second of wall time for a full 4-motor ``step``. For reporting."""
    import time as _time

    plant = PlantModel()
    pwm = [1520.0, 1480.0, 1500.0, 1490.0]
    started = _time.perf_counter()
    for _ in range(n_steps):
        plant.step(pwm, dt, velocity_body=(0.0, 0.0, -0.5))
    elapsed = _time.perf_counter() - started
    return n_steps / elapsed


if __name__ == "__main__":
    import json

    result = PlantModel().describe()
    print(json.dumps(result, indent=2))
    print(f"\nbenchmark: {benchmark():,.0f} steps/s")
