#!/usr/bin/env python3
"""Unit tests and a printed PWM -> RPM -> thrust/current table for plant_model.

Run with the repo venv::

    .venv/bin/python spike/test_plant_model.py          # table, then tests
    .venv/bin/python -m unittest spike.test_plant_model -v   # tests only

The tests never start SITL, ArduPilot or PyBullet: the plant model is pure
Python.  Where a closed form exists (rotor speed vs voltage, first-order lag,
quadratic drag) the expected value is recomputed here from first principles
rather than read back from the module, so a formula error in plant_model.py
fails the test instead of agreeing with itself.
"""

import dataclasses
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from plant_model import (  # noqa: E402
    CDA_M2,
    CT,
    D_PROP,
    ESC_CURRENT_LIMIT_A,
    FOM,
    IO_A,
    KV_RPM_PER_V,
    MASS_AUW_KG,
    PACK_R_OHM,
    RM_OHM,
    RHO,
    SPIN_SIGN,
    TAU_MOTOR_S,
    PlantConfig,
    PlantModel,
    benchmark,
)

G = 9.80665
GF = 1000.0 / G          # newtons -> grams-force


# --------------------------------------------------------------------------
# Independent reference implementation (deliberately not imported from the
# module under test: same physics, written out longhand).
# --------------------------------------------------------------------------
def ref_ke(kv=KV_RPM_PER_V):
    return 60.0 / (2.0 * math.pi * kv)


def ref_omega_ss(v_motor, cp, eta, kv=KV_RPM_PER_V, rm=RM_OHM, io=IO_A,
                 d=D_PROP, rho=RHO, ilim=ESC_CURRENT_LIMIT_A):
    """Steady rotor speed for one motor, from the torque/voltage balance."""
    ke = ref_ke(kv)
    kq = cp * rho * d ** 5 / (8.0 * math.pi ** 3)
    a1 = eta * ke * ke / rm
    a0 = eta * ke * io - eta * ke * v_motor / rm
    disc = a1 * a1 - 4.0 * kq * a0
    if disc <= 0.0:
        return 0.0
    omega = (-a1 + math.sqrt(disc)) / (2.0 * kq)
    omega_limit = math.sqrt(max(eta * ke * (ilim - io), 0.0) / kq)
    return max(0.0, min(omega, omega_limit))


def ref_quasi_static(throttle, cfg, v_oc=None):
    """(v_bus, omega) by bisection on the bus fixed point; no module internals."""
    v_oc = cfg.v_pack_oc_v if v_oc is None else v_oc
    ke = ref_ke(cfg.Kv_rpm_per_v)
    r = cfg.Rm_ohm + cfg.esc_r_ohm

    def current(v):
        omega = ref_omega_ss(throttle * v, cfg.cp_effective, cfg.eta_drivetrain,
                             cfg.Kv_rpm_per_v, cfg.Rm_ohm, cfg.Io_a, cfg.D_m,
                             cfg.rho, cfg.esc_current_limit_a)
        return max(0.0, min((throttle * v - ke * omega) / r, cfg.esc_current_limit_a))

    lo, hi = 0.0, v_oc
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        # residual > 0 means the pack can supply more voltage than demanded
        if mid - (v_oc - (current(mid) * cfg.n_motors + cfg.avionics_current_a) * cfg.pack_r_ohm) > 0.0:
            hi = mid
        else:
            lo = mid
    v_bus = 0.5 * (lo + hi)
    omega = ref_omega_ss(throttle * v_bus, cfg.cp_effective, cfg.eta_drivetrain,
                         cfg.Kv_rpm_per_v, cfg.Rm_ohm, cfg.Io_a, cfg.D_m,
                         cfg.rho, cfg.esc_current_limit_a)
    return v_bus, omega


def thrust_of(omega, cfg):
    return cfg.Ct * cfg.rho * (omega / (2.0 * math.pi)) ** 2 * cfg.D_m ** 4


# --------------------------------------------------------------------------
# Table
# --------------------------------------------------------------------------
def print_table(model):
    cfg = model.cfg
    print("=" * 100)
    print("F450 propulsion plant: PWM -> RPM -> thrust / current")
    print(f"  mass {model.mass_kg:.3f} kg (measured)   props 10x4.5 (D={cfg.D_m:.3f} m)   "
          f"Kv={cfg.Kv_rpm_per_v:.0f} rpm/V   Rm={cfg.Rm_ohm:.3f} ohm   Io={cfg.Io_a:.2f} A")
    print(f"  aero Cp mode='{cfg.cp_source}' -> Cp={cfg.cp_effective:.5f} "
          f"(spec {cfg.Cp_spec:.3f}, implied FOM {cfg.implied_fom():.3f})   "
          f"eta_drivetrain={cfg.eta_drivetrain:.2f}   tau={cfg.tau_motor_s * 1e3:.0f} ms")
    print(f"  pack 3S R={cfg.pack_r_ohm:.3f} ohm   ESC limit {cfg.esc_current_limit_a:.0f} A   "
          f"CdA={cfg.cda_m2:.3f} m2")
    print("  eta_sys = ideal induced power (T^1.5/sqrt(2*rho*A)) / electrical power, per motor")
    print()

    for label, v_cell in (("full charge 12.6 V", 4.20), ("nominal 11.1 V", 3.70)):
        v_oc = cfg.cells * v_cell
        print(f"-- {label} (Voc={v_oc:.1f} V) " + "-" * (74 - len(label)))
        print(f"{'PWM':>5s} {'thr%':>5s} {'RPM':>6s} {'T/mot N':>8s} {'T/mot gf':>9s} "
              f"{'I/mot A':>8s} {'Vbus V':>7s} {'sum I A':>8s} {'P elec W':>9s} {'eta_sys':>8s}")
        probes = [1000, 1100, 1200, 1300, 1400, 1420, 1450, 1500, 1600, 1700, 1800, 1900, 2000]
        for pwm in probes:
            out = model.quasi_static(pwm) if v_cell == 4.20 else _at_pack(model, pwm, v_oc)
            thrust_motor = out.thrust_n[0]
            ideal_power = thrust_motor ** 1.5 / math.sqrt(2.0 * cfg.rho * cfg.disk_area_m2)
            elec_motor = out.bus_voltage_v * out.motor_current_a[0]
            eff = ideal_power / elec_motor if elec_motor > 1e-9 else 0.0
            print(f"{pwm:5d} {out.throttle[0] * 100:5.1f} {out.motor_rpm[0]:6.0f} "
                  f"{thrust_motor:8.3f} {thrust_motor * GF:9.0f} {out.motor_current_a[0]:8.2f} "
                  f"{out.bus_voltage_v:7.2f} {out.total_current_a:8.1f} "
                  f"{out.electrical_power_w:9.0f} {eff:8.3f}")
        hover_pwm = model.hover_pwm() if v_cell == 4.20 else _hover_pwm_at_pack(model, v_oc)
        out = model.quasi_static(hover_pwm) if v_cell == 4.20 else _at_pack(model, hover_pwm, v_oc)
        print(f"{'hover':>5s} {out.throttle[0] * 100:5.1f} {out.motor_rpm[0]:6.0f} "
              f"{out.thrust_n[0]:8.3f} {out.thrust_n[0] * GF:9.0f} {out.motor_current_a[0]:8.2f} "
              f"{out.bus_voltage_v:7.2f} {out.total_current_a:8.1f} "
              f"{out.electrical_power_w:9.0f} {'-':>8s}   <- {model.mass_kg:.3f} kg trim, "
              f"{out.total_thrust_n:.2f} N total")
        print()

    full = model.quasi_static(2000)
    hover_pwm = model.hover_pwm()
    spec = PlantModel(PlantConfig(cp_source="spec"))
    spec_full = spec.quasi_static(2000)
    print("-- sanity targets (3S) " + "-" * 76)
    nom_full = _at_pack(model, 2000, 11.1)
    nom_hover = _hover_pwm_at_pack(model, 11.1)
    checks = [
        ("thrust/motor at full throttle, 11.1 V", nom_full.thrust_n[0] * GF, "g", 700, 900),
        ("hover throttle, 0.981 kg, 11.1 V", (nom_hover - 1000.0) / 10.0, "%", 45, 55),
        ("thrust/motor at full throttle, 12.6 V", full.thrust_n[0] * GF, "g", 700, 1000),
        ("hover throttle, 0.981 kg, 12.6 V", (hover_pwm - 1000.0) / 10.0, "%", 40, 55),
        ("thrust to weight, 12.6 V full", full.total_thrust_n / (model.mass_kg * G), "-", 2.5, 5.0),
        ("full-throttle current/ESC, 12.6 V", full.motor_current_a[0], "A", 5, 30),
    ]
    for name, value, unit, lo, hi in checks:
        ok = lo <= value <= hi
        print(f"  [{'PASS' if ok else 'FAIL'}] {name:42s} {value:9.2f} {unit:2s} "
              f"(want {lo:g}-{hi:g})")
    print(f"  hover PWM {hover_pwm:.0f} us ({(hover_pwm - 1000.0) / 10.0:.1f}% throttle) at 12.6 V, "
          f"{nom_hover:.0f} us ({(nom_hover - 1000.0) / 10.0:.1f}%) at 11.1 V; "
          f"{full.total_thrust_n / (model.mass_kg * G):.2f} T/W at full throttle")
    print()
    print("-- Cp provenance (the three supplied aero constants cannot all hold) " + "-" * 30)
    print(f"  FOM = Ct^1.5*sqrt(2/pi)/Cp is an identity, so Ct=0.10 with Cp=0.030 implies "
          f"FOM={spec.cfg.implied_fom():.3f},")
    print(f"  not {FOM:.2f}.  cp_source='fom' derives Cp={cfg.cp_effective:.5f} from FOM=0.65 "
          f"(default);")
    print(f"  cp_source='spec' uses Cp=0.030 verbatim -> {spec_full.motor_rpm[0]:.0f} rpm, "
          f"{spec_full.thrust_n[0] * GF:.0f} gf, {spec_full.motor_current_a[0]:.1f} A "
          f"at 12.6 V (vs {full.motor_rpm[0]:.0f} rpm, {full.thrust_n[0] * GF:.0f} gf, "
          f"{full.motor_current_a[0]:.1f} A).")
    print(f"  benchmark: {benchmark():,.0f} plant steps/s (need >800/s for an 800 Hz loop)")
    print("=" * 100)


def _at_pack(model, pwm, v_oc):
    """quasi_static with the pack rest voltage overridden (table convenience)."""
    clone = PlantModel(_cfg_with_pack(model.cfg, v_oc), mass_kg=model.mass_kg)
    return clone.quasi_static(pwm)


def _hover_pwm_at_pack(model, v_oc):
    clone = PlantModel(_cfg_with_pack(model.cfg, v_oc), mass_kg=model.mass_kg)
    return clone.hover_pwm()


def _cfg_with_pack(cfg, v_oc):
    return dataclasses.replace(cfg, v_cell_full_v=v_oc / cfg.cells)


# --------------------------------------------------------------------------
# Tests
# --------------------------------------------------------------------------
class TestDerivedConstants(unittest.TestCase):
    def setUp(self):
        self.cfg = PlantConfig(cp_source="fom")
        self.model = PlantModel(self.cfg)

    def test_back_emf_constant(self):
        self.assertAlmostEqual(self.cfg.ke_v_per_rads, 60.0 / (2.0 * math.pi * 920.0), places=12)
        self.assertAlmostEqual(self.cfg.kt_nm_per_a, self.cfg.ke_v_per_rads, places=15)

    def test_thrust_coefficient_matches_textbook_form(self):
        # T = Ct*rho*n^2*D^4 with n in rev/s must equal k_thrust*omega^2
        expected = CT * RHO * D_PROP ** 4 / (4.0 * math.pi ** 2)
        self.assertAlmostEqual(self.cfg.k_thrust, expected, places=18)
        n = 120.0
        self.assertAlmostEqual(self.model.thrust_for_rpm(n * 60.0),
                               CT * RHO * n * n * D_PROP ** 4, places=12)

    def test_torque_coefficient_matches_textbook_form(self):
        # Q = Cp*rho*n^2*D^5/(2*pi)
        n = 120.0
        omega = n * 2.0 * math.pi
        expected = self.cfg.cp_effective * RHO * n * n * D_PROP ** 5 / (2.0 * math.pi)
        self.assertAlmostEqual(self.cfg.k_torque * omega ** 2, expected, places=15)

    def test_fom_identity_round_trip(self):
        # default config: Cp derived from FOM, so implied FOM is exactly FOM
        self.assertAlmostEqual(self.cfg.implied_fom(), FOM, places=12)
        self.assertAlmostEqual(self.cfg.cp_effective,
                               CT ** 1.5 * math.sqrt(2.0 / math.pi) / FOM, places=15)
        self.assertAlmostEqual(self.cfg.cp_effective, 0.0388174, places=6)

    def test_spec_mode_uses_cp_verbatim(self):
        cfg = PlantConfig(cp_source="spec")
        self.assertEqual(cfg.cp_effective, 0.030)
        self.assertAlmostEqual(cfg.implied_fom(), 0.841, places=3)

    def test_invalid_configs_are_rejected(self):
        for kwargs in ({"cp_source": "magic"}, {"Kv_rpm_per_v": 0.0}, {"Rm_ohm": -1.0},
                       {"eta_drivetrain": 1.5}, {"cda_m2": -0.1}, {"pwm_max": 900.0},
                       {"bus_iterations": 0}, {"tau_motor_s": 0.0}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                PlantConfig(**kwargs)


class TestStaticOperatingPoint(unittest.TestCase):
    def setUp(self):
        self.model = PlantModel()

    def test_zero_throttle_produces_no_thrust(self):
        out = self.model.quasi_static(1000)
        self.assertEqual(out.total_thrust_n, 0.0)
        self.assertEqual(sum(out.motor_current_a), 0.0)
        self.assertEqual(out.total_current_a, 0.0)

    def test_thrust_is_monotonic_in_pwm(self):
        previous = -1.0
        for pwm in range(1000, 2001, 25):
            thrust = self.model.quasi_static(pwm).thrust_n[0]
            self.assertGreaterEqual(thrust, previous - 1e-12)
            previous = thrust

    def test_quasi_static_matches_independent_solver(self):
        cfg = self.model.cfg
        for pwm in (1050, 1200, 1400, 1500, 1700, 2000):
            with self.subTest(pwm=pwm):
                out = self.model.quasi_static(pwm)
                v_ref, w_ref = ref_quasi_static((pwm - 1000) / 1000.0, cfg)
                self.assertAlmostEqual(out.bus_voltage_v, v_ref, places=5)
                self.assertAlmostEqual(out.motor_rpm[0], w_ref * 60.0 / (2.0 * math.pi), places=4)
                self.assertAlmostEqual(out.thrust_n[0], thrust_of(w_ref, cfg), places=9)

    def test_thrust_follows_square_of_rpm(self):
        base = self.model.thrust_for_rpm(4000)
        self.assertAlmostEqual(self.model.thrust_for_rpm(8000), 4.0 * base, places=10)
        self.assertAlmostEqual(self.model.rpm_for_thrust(base), 4000.0, places=8)

    def test_static_thrust_matches_required_band_at_nominal_pack(self):
        # 3S nominal 11.1 V: the design point the 700-900 g target describes
        nominal = _at_pack(self.model, 2000, 11.1)
        grams = nominal.thrust_n[0] * GF
        self.assertGreater(grams, 700.0)
        self.assertLess(grams, 900.0)

    def test_full_charge_thrust_is_plausible(self):
        # A fresh 12.6 V pack makes ~20% more thrust than nominal; still sane.
        full = self.model.quasi_static(2000)
        grams = full.thrust_n[0] * GF
        self.assertGreater(grams, 700.0)
        self.assertLess(grams, 1000.0)
        self.assertLessEqual(full.bus_voltage_v, self.model.cfg.v_pack_oc_v)

    def test_thrust_to_weight(self):
        full = self.model.quasi_static(2000)
        ratio = full.total_thrust_n / (MASS_AUW_KG * G)
        self.assertGreater(ratio, 2.5)
        self.assertLess(ratio, 5.0)

    def test_hover_throttle_band(self):
        nominal = PlantModel(_cfg_with_pack(self.model.cfg, 11.1), mass_kg=MASS_AUW_KG)
        self.assertGreater(nominal.hover_throttle(), 0.45)
        self.assertLess(nominal.hover_throttle(), 0.55)
        self.assertGreater(self.model.hover_throttle(), 0.38)
        self.assertLess(self.model.hover_throttle(), 0.55)

    def test_hover_pwm_balances_weight(self):
        for mass in (0.8, MASS_AUW_KG, 1.3):
            with self.subTest(mass=mass):
                pwm = self.model.hover_pwm(mass)
                total = self.model.quasi_static(pwm).total_thrust_n
                self.assertAlmostEqual(total / (mass * G), 1.0, places=3)

    def test_hover_pwm_increases_with_mass(self):
        self.assertLess(self.model.hover_pwm(0.7), self.model.hover_pwm(1.2))

    def test_thrust_does_not_depend_on_inflow_documented_limitation(self):
        # Static Ct is used at all airspeeds: a documented limitation, asserted
        # here so a future inflow model is a deliberate change.
        still = self.model.quasi_static(1600, velocity_body=(0.0, 0.0, 0.0))
        fast = self.model.quasi_static(1600, velocity_body=(0.0, -15.0, 0.0))
        self.assertEqual(still.thrust_n, fast.thrust_n)


class TestElectrical(unittest.TestCase):
    def setUp(self):
        self.model = PlantModel()

    def test_bus_voltage_sags_under_load(self):
        no_load = self.model.quasi_static(1000)
        self.assertAlmostEqual(no_load.bus_voltage_v, self.model.cfg.v_pack_oc_v, places=12)
        full = self.model.quasi_static(2000)
        self.assertLess(full.bus_voltage_v, no_load.bus_voltage_v - 1.0)

    def test_bus_voltage_decreases_monotonically_with_throttle(self):
        previous = 1e9
        for pwm in range(1000, 2001, 50):
            v = self.model.quasi_static(pwm).bus_voltage_v
            self.assertLess(v, previous + 1e-9)
            previous = v

    def test_zero_pack_resistance_removes_sag(self):
        model = PlantModel(PlantConfig(pack_r_ohm=0.0))
        self.assertAlmostEqual(model.quasi_static(2000).bus_voltage_v,
                               model.cfg.v_pack_oc_v, places=12)

    def test_ohm_law_on_the_pack(self):
        out = self.model.quasi_static(1800)
        expected = self.model.cfg.v_pack_oc_v - out.total_current_a * self.model.cfg.pack_r_ohm
        self.assertAlmostEqual(out.bus_voltage_v, expected, places=9)

    def test_total_current_is_sum_of_motors(self):
        out = self.model.quasi_static(1700)
        self.assertAlmostEqual(out.total_current_a, sum(out.motor_current_a), places=12)
        self.assertAlmostEqual(out.electrical_power_w,
                               out.bus_voltage_v * out.total_current_a, places=12)

    def test_current_at_least_no_load_current_when_spinning(self):
        out = self.model.quasi_static(1600)
        for current in out.motor_current_a:
            self.assertGreater(current, self.model.cfg.Io_a)

    def test_current_below_esc_limit_in_normal_flight(self):
        out = self.model.quasi_static(2000)
        for current in out.motor_current_a:
            self.assertLess(current, ESC_CURRENT_LIMIT_A)
            self.assertGreater(current, 5.0)

    def test_esc_limit_clips_blocked_rotor_inrush(self):
        # At rest, a full-throttle command would demand V/R ~ 105 A per motor.
        model = PlantModel()
        model.reset(initial_rpm=0.0)
        out = model.step(2000, dt=1.0 / 400.0)
        for current in out.motor_current_a:
            self.assertAlmostEqual(current, ESC_CURRENT_LIMIT_A, places=9)

    def test_esc_limit_is_absolute_under_overvoltage(self):
        # 6S pack: the unconstrained operating point exceeds 30 A, so the ESC
        # ceiling must cap current and therefore thrust.
        cfg = PlantConfig(cells=6, cp_source="fom")
        model = PlantModel(cfg)
        out = model.quasi_static(2000)
        self.assertLessEqual(max(out.motor_current_a), ESC_CURRENT_LIMIT_A + 1e-9)
        self.assertAlmostEqual(max(out.motor_current_a), ESC_CURRENT_LIMIT_A, places=9)
        unlimited = PlantModel(PlantConfig(cells=6, esc_current_limit_a=1000.0))
        self.assertGreater(unlimited.quasi_static(2000).motor_current_a[0],
                           ESC_CURRENT_LIMIT_A)
        self.assertGreater(unlimited.quasi_static(2000).thrust_n[0], out.thrust_n[0])

    def test_more_pack_resistance_means_less_thrust(self):
        stiff = PlantModel(PlantConfig(pack_r_ohm=0.0)).quasi_static(2000).thrust_n[0]
        saggy = PlantModel(PlantConfig(pack_r_ohm=0.08)).quasi_static(2000).thrust_n[0]
        self.assertGreater(stiff, saggy)

    def test_avionics_load_adds_to_pack_current(self):
        base = PlantModel()
        loaded = PlantModel(PlantConfig(avionics_current_a=1.5))
        out = loaded.quasi_static(1500)
        self.assertAlmostEqual(out.total_current_a - sum(out.motor_current_a), 1.5, places=12)
        # Extra sag pulls the motor currents down, so the pack sees < 1.5 A more.
        delta = out.total_current_a - base.quasi_static(1500).total_current_a
        self.assertGreater(delta, 1.0)
        self.assertLess(delta, 1.5)

    def test_energy_balance_closes(self):
        # V*I = I^2*R + Kt*w*(I-Io) + Kt*w*Io holds to machine precision:
        # electrical in = copper loss + mechanical power at the shaft + no-load
        # (iron/friction) loss; the drivetrain efficiency then scales the
        # mechanical power down to what reaches the prop.
        cfg = self.model.cfg
        ke = cfg.ke_v_per_rads
        for pwm in (1300, 1600, 2000):
            with self.subTest(pwm=pwm):
                out = self.model.quasi_static(pwm)
                v = out.bus_voltage_v * out.throttle[0]
                omega = out.motor_rpm[0] * 2.0 * math.pi / 60.0
                current = out.motor_current_a[0]
                electrical = v * current
                copper = current * current * (cfg.Rm_ohm + cfg.esc_r_ohm)
                mechanical = ke * (current - cfg.Io_a) * omega
                no_load = ke * omega * cfg.Io_a
                self.assertAlmostEqual(electrical, copper + mechanical + no_load, places=9)
                propulsive = cfg.eta_drivetrain * mechanical
                self.assertLess(propulsive, electrical)

    def test_wind_produces_expected_drag_in_hover(self):
        wind = 5.0
        out = self.model.quasi_static(1500, velocity_body=(0.0, 0.0, 0.0),
                                      wind_body=(-wind, 0.0, 0.0))
        # Air moving toward -x is a +x relative airflow, so drag pushes -x.
        self.assertAlmostEqual(out.drag_body_n[0], -0.5 * RHO * CDA_M2 * wind * wind, places=9)
        self.assertAlmostEqual(out.airspeed_mps, wind, places=12)


class TestRotorLag(unittest.TestCase):
    def setUp(self):
        # Zero pack resistance makes the bus voltage independent of the rotor
        # state, so the lag has a closed-form solution to compare against.
        self.cfg = PlantConfig(pack_r_ohm=0.0)
        self.model = PlantModel(self.cfg)

    def test_first_step_matches_exponential(self):
        pwm, dt = 1200, 1.0 / 400.0
        throttle = (pwm - 1000) / 1000.0
        w_ss = ref_omega_ss(throttle * self.cfg.v_pack_oc_v, self.cfg.cp_effective,
                            self.cfg.eta_drivetrain)
        self.model.reset(initial_rpm=0.0)
        expected = w_ss * (1.0 - math.exp(-dt / TAU_MOTOR_S))
        out = self.model.step(pwm, dt)
        self.assertAlmostEqual(out.motor_rpm[0], expected * 60.0 / (2.0 * math.pi), places=6)

    def test_lag_matches_exponential_over_many_steps(self):
        pwm, dt, steps = 1200, 1.0 / 400.0, 12
        throttle = (pwm - 1000) / 1000.0
        w_ss = ref_omega_ss(throttle * self.cfg.v_pack_oc_v, self.cfg.cp_effective,
                            self.cfg.eta_drivetrain)
        self.model.reset()
        for _ in range(steps):
            out = self.model.step(pwm, dt)
        expected = w_ss * (1.0 - math.exp(-steps * dt / TAU_MOTOR_S))
        self.assertAlmostEqual(out.motor_rpm[0], expected * 60.0 / (2.0 * math.pi), places=6)

    def test_thrust_lags_the_command(self):
        self.model.reset()
        out = self.model.step(1800, 1.0 / 400.0)
        steady = self.model.quasi_static(1800).thrust_n[0]
        self.assertLess(out.thrust_n[0], 0.5 * steady)
        self.assertGreater(out.thrust_n[0], 0.0)

    def test_settles_to_steady_state(self):
        self.model.reset()
        for _ in range(400):                    # 1 s = 33 tau
            out = self.model.step(1600, 1.0 / 400.0)
        steady = self.model.quasi_static(1600)
        self.assertAlmostEqual(out.thrust_n[0] / steady.thrust_n[0], 1.0, places=4)
        self.assertAlmostEqual(out.motor_rpm[0], steady.motor_rpm[0], places=2)

    def test_dt_invariance_of_the_lag(self):
        half = 0.5 / 400.0
        self.model.reset()
        one = self.model.step(1400, 2.0 * half)
        self.model.reset()
        for _ in range(2):
            two = self.model.step(1400, half)
        self.assertAlmostEqual(one.motor_rpm[0], two.motor_rpm[0], places=9)

    def test_spindown_uses_the_same_tau_by_default(self):
        self.model.reset(initial_rpm=5000.0)
        out = self.model.step(1000, 1.0 / 400.0)
        expected = 5000.0 * math.exp(-(1.0 / 400.0) / TAU_MOTOR_S)
        self.assertAlmostEqual(out.motor_rpm[0], expected, places=6)
        self.assertEqual(out.thrust_n[0] > 0.0, True)

    def test_optional_slower_spindown(self):
        model = PlantModel(PlantConfig(pack_r_ohm=0.0, tau_spindown_s=0.15))
        model.reset(initial_rpm=5000.0)
        out = model.step(1000, 1.0 / 400.0)
        self.assertAlmostEqual(out.motor_rpm[0], 5000.0 * math.exp(-(1.0 / 400.0) / 0.15), places=6)
        self.assertGreater(out.motor_rpm[0], 4200.0)

    def test_reset_to_hover_starts_trimmed(self):
        self.model.reset_to_hover()
        out = self.model.step(self.model.hover_pwm(), 1.0 / 400.0)
        self.assertAlmostEqual(out.total_thrust_n / (MASS_AUW_KG * G), 1.0, places=3)

    def test_documented_rise_times(self):
        # Constant bus: 10-90% is 2.6*tau.  Full throttle from rest is slower
        # because pack sag + the ESC ceiling hold the voltage down (~120 ms).
        dt = 1.0 / 400.0
        steady = PlantModel(PlantConfig(pack_r_ohm=0.0))
        steady.reset()
        trace = [steady.step(2000, dt).thrust_n[0] for _ in range(400)]
        final = trace[-1]

        def rise(samples):
            t10 = next((i + 1) * dt for i, v in enumerate(samples) if v >= 0.1 * samples[-1])
            t90 = next((i + 1) * dt for i, v in enumerate(samples) if v >= 0.9 * samples[-1])
            return t90 - t10

        self.assertAlmostEqual(rise(trace), 2.6 * TAU_MOTOR_S, delta=0.006)

        loaded = PlantModel()
        loaded.reset()
        loaded_trace = [loaded.step(2000, dt).thrust_n[0] for _ in range(400)]
        self.assertGreater(rise(loaded_trace), 0.10)
        self.assertLess(rise(loaded_trace), 0.20)
        self.assertAlmostEqual(loaded_trace[-1] / final, loaded.quasi_static(2000).thrust_n[0] / final,
                               places=4)


class TestDrag(unittest.TestCase):
    def setUp(self):
        self.model = PlantModel()

    def test_no_airspeed_no_drag(self):
        self.assertEqual(self.model.drag_force(), (0.0, 0.0, 0.0))
        self.assertEqual(self.model.drag_force((3.0, -2.0, 1.0), (3.0, -2.0, 1.0)),
                         (0.0, 0.0, 0.0))

    def test_quadratic_law(self):
        v = 10.0
        fx = self.model.drag_force((v, 0.0, 0.0))[0]
        self.assertAlmostEqual(fx, -0.5 * RHO * CDA_M2 * v * v, places=9)
        self.assertAlmostEqual(self.model.drag_force((2.0 * v, 0.0, 0.0))[0], 4.0 * fx, places=9)

    def test_drag_opposes_motion_on_every_axis(self):
        f = self.model.drag_force((5.0, -3.0, 2.0))
        self.assertLess(f[0], 0.0)
        self.assertGreater(f[1], 0.0)
        self.assertLess(f[2], 0.0)

    def test_wind_shifts_the_reference_frame(self):
        body = (0.0, 0.0, -2.0)
        wind = (0.0, 0.0, -1.0)
        relative = self.model.drag_force((0.0, 0.0, -1.0))
        self.assertAlmostEqual(self.model.drag_force(body, wind)[2], relative[2], places=12)

    def test_cda_scaling_and_vertical_override(self):
        v = 8.0
        loose = PlantModel(PlantConfig(cda_m2=0.05))
        tight = PlantModel(PlantConfig(cda_m2=0.03))
        self.assertAlmostEqual(loose.drag_force((v, 0.0, 0.0))[0]
                               / tight.drag_force((v, 0.0, 0.0))[0], 0.05 / 0.03, places=9)
        split = PlantModel(PlantConfig(cda_m2=0.04, cda_vertical_m2=0.08))
        f = split.drag_force((0.0, 0.0, 5.0))
        self.assertAlmostEqual(f[2], -0.5 * RHO * 0.08 * 25.0, places=9)

    def test_zero_cda_is_drag_free(self):
        model = PlantModel(PlantConfig(cda_m2=0.0))
        self.assertEqual(model.drag_force((10.0, 10.0, -5.0)), (0.0, 0.0, 0.0))


class TestApi(unittest.TestCase):
    def setUp(self):
        self.model = PlantModel()

    def test_scalar_pwm_broadcasts_to_all_motors(self):
        out = self.model.quasi_static(1500)
        self.assertEqual(len(out.thrust_n), 4)
        self.assertEqual(len(set(out.thrust_n)), 1)

    def test_per_motor_pwm_is_independent(self):
        out = self.model.quasi_static([1400, 1500, 1600, 1500])
        self.assertLess(out.thrust_n[0], out.thrust_n[1])
        self.assertLess(out.thrust_n[1], out.thrust_n[2])
        self.assertAlmostEqual(out.total_thrust_n, sum(out.thrust_n), places=12)

    def test_pwm_is_clipped_not_rejected(self):
        low = self.model.quasi_static(500)
        high = self.model.quasi_static(2500)
        self.assertEqual(low.total_thrust_n, 0.0)
        self.assertAlmostEqual(high.total_thrust_n, self.model.quasi_static(2000).total_thrust_n,
                               places=9)

    def test_bad_length_and_bad_dt_raise(self):
        with self.assertRaises(ValueError):
            self.model.quasi_static([1500, 1500, 1500])
        for dt in (0.0, -1e-3):
            with self.assertRaises(ValueError):
                self.model.step(1500, dt)

    def test_quasi_static_does_not_touch_state(self):
        self.model.reset(initial_rpm=3000.0)
        before = self.model.motor_rpm
        self.model.quasi_static(2000)
        self.assertEqual(self.model.motor_rpm, before)
        self.assertEqual(self.model.time_s, 0.0)

    def test_step_advances_time_and_state(self):
        out = self.model.step(1500, 1.0 / 400.0)
        self.assertAlmostEqual(out.time_s, 1.0 / 400.0, places=12)
        self.assertGreater(self.model.motor_rpm[0], 0.0)

    def test_net_force_puts_thrust_along_minus_z(self):
        out = self.model.quasi_static(1500, velocity_body=(0.0, 0.0, 1.0))
        fx, fy, fz = out.net_force_body_n
        self.assertAlmostEqual(fz, out.drag_body_n[2] - out.total_thrust_n, places=12)
        self.assertLess(fz, 0.0)
        self.assertLess(out.drag_body_n[2], 0.0)

    def test_yaw_torque_sign_convention(self):
        out = self.model.quasi_static([1500, 1500, 1500, 1500])
        torque = out.motor_torque_nm[0]
        expected = -sum(SPIN_SIGN) * torque
        self.assertAlmostEqual(out.yaw_torque_nm, expected, places=12)
        self.assertAlmostEqual(sum(SPIN_SIGN), 0.0, places=12)   # balanced frame

    def test_output_serialises(self):
        data = self.model.quasi_static(1500).as_dict()
        for key in ("thrust_n", "motor_rpm", "motor_current_a", "bus_voltage_v",
                    "total_current_a", "drag_body_n", "yaw_torque_nm", "time_s"):
            self.assertIn(key, data)
        self.assertEqual(len(data["thrust_n"]), 4)
        self.assertIsInstance(data["bus_voltage_v"], float)

    def test_describe_reports_full_sanity_block(self):
        described = self.model.describe()
        self.assertIn("sanity", described)
        self.assertIn("assumptions", described)
        self.assertGreater(len(described["assumptions"]), 10)
        sanity = described["sanity"]
        self.assertGreater(sanity["thrust_to_weight"], 2.5)
        self.assertGreater(sanity["hover_throttle"], 0.38)


class TestPerformance(unittest.TestCase):
    def test_step_is_fast_enough_for_800_hz(self):
        model = PlantModel()
        pwm = [1520.0, 1480.0, 1500.0, 1490.0]
        for _ in range(50):                       # warm up
            model.step(pwm, 1.0 / 800.0)
        import time
        started = time.perf_counter()
        steps = 2000
        for _ in range(steps):
            model.step(pwm, 1.0 / 800.0)
        per_step = (time.perf_counter() - started) / steps
        self.assertLess(per_step, 1.0e-3, f"{per_step * 1e6:.1f} us/step exceeds 1 ms")


if __name__ == "__main__":
    print_table(PlantModel())
    sys.stdout.flush()
    unittest.main(verbosity=2)
