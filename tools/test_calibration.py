"""Sensor calibration harness (tools/calibration, docs/sensor-calibration.md).

The statistics, dataset and composer-profile tests always run (NumPy and SciPy).
FIRE_TEST_FMU=1 adds the toolchain tests through the Rumoca-exported FMU (FMPy;
build/venv has it, ./setup.sh), FIRE_TEST_FMU=1 FIRE_TEST_OMC=1 the Rumoca/OpenModelica
cross-check, FIRE_TEST_CALIBRATION=1 the pilots, FIRE_TEST_MILUV=1 the MILUV reuse and
FIRE_TEST_CHAMBERS=1 the Causal Chambers DPS310 noise comparison.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/calibration"))
from cp_calibration import dataset, stochastic  # noqa: E402

COMPOSE = ROOT / "tools/fire-compose/target/debug/fire-compose"
T = 0.108


def simulate(n, b, sw, sd, tau, seed):
    rng = np.random.default_rng(seed)
    phi = math.exp(-T / tau)
    d = np.empty(n)
    d[0] = sd * rng.standard_normal()
    for k in range(1, n):
        d[k] = phi * d[k - 1] + sd * math.sqrt(1 - phi * phi) * rng.standard_normal()
    return b + d + sw * rng.standard_normal(n)


BOUNDS = stochastic.Bounds((1e-3, 10.0), (1e-3, 1e3), (0.5, 1e5))


class Stochastic(unittest.TestCase):
    def test_recovers_drift_and_white_noise(self):
        y = simulate(12000, 12.0, 0.2, 3.0, 30.0, 5)
        est = stochastic.fit(y, T, BOUNDS)
        self.assertAlmostEqual(est["sigma_w"], 0.2, delta=0.01)
        for name, truth, grid in (("tau", 30.0, np.geomspace(3, 300, 21)),
                                  ("sigma_d", 3.0, np.geomspace(0.5, 20, 21)),
                                  ("b", 12.0, np.linspace(est["b"] - 6, est["b"] + 6, 21))):
            p = stochastic.profile(y, T, BOUNDS, name, grid, mle=est)
            self.assertTrue(p["identifiable"], name)
            lo, hi = p["interval95"]
            self.assertLessEqual(lo, truth, name)
            self.assertGreaterEqual(hi, truth, name)

    def test_short_record_does_not_resolve_the_drift_time(self):
        y = simulate(280, 12.0, 0.2, 3.0, 300.0, 6)   # 30 s record, tau 300 s
        est = stochastic.fit(y, T, BOUNDS)
        p = stochastic.profile(y, T, BOUNDS, "tau", np.geomspace(1, 5e4, 25), mle=est)
        self.assertTrue(not p["identifiable"] or p["weakly_identified"], p["interval95"])

    def test_white_noise_only_has_white_innovations(self):
        y = 3.0 + 0.5 * np.random.default_rng(7).standard_normal(4000)
        est = stochastic.fit(y, T, BOUNDS, drift=False)
        self.assertAlmostEqual(est["sigma_w"], 0.5, delta=0.02)
        _, nu = stochastic.loglik(y, T, est["b"], est["sigma_w"], 0.0, 1.0, innovations=True)
        self.assertGreater(stochastic.ljung_box(nu)["p_value"], 0.001)

    def test_allan_deviation_of_white_noise_falls_as_one_over_root_tau(self):
        a = stochastic.allan_deviation(np.random.default_rng(8).standard_normal(20000), 1.0)
        t, d = np.array(a["tau_s"]), np.array(a["adev"])
        slope = np.polyfit(np.log(t[:8]), np.log(d[:8]), 1)[0]
        self.assertAlmostEqual(slope, -0.5, delta=0.05)


class Fitting(unittest.TestCase):
    def test_hac_standard_error_allows_for_autocorrelated_residuals(self):
        from cp_calibration import fitting
        rng = np.random.default_rng(3)
        t = np.linspace(0, 1, 2000)
        ses, hacs, errs = [], [], []
        for _ in range(40):
            e = np.empty_like(t)
            e[0] = rng.standard_normal()
            for k in range(1, len(t)):
                e[k] = 0.9 * e[k - 1] + math.sqrt(1 - 0.81) * rng.standard_normal()
            y = 2.0 + 0.5 * t + e
            f = fitting.fit(lambda p: y - p["a"] - p["b"] * t, ["a", "b"], {"a": 0.0, "b": 0.0},
                            {"a": (-10, 10), "b": (-10, 10)}, scale={"a": 1.0, "b": 1.0})
            ses.append(f["standard_error"]["a"]); hacs.append(f["standard_error_hac"]["a"]); errs.append(f["estimate"]["a"] - 2)
            self.assertGreater(f["residual_lag1"], 0.8)
        true_sd = float(np.std(errs))
        self.assertLess(np.mean(ses), 0.5 * true_sd)            # independent errors understate it
        self.assertGreater(np.mean(hacs), 2 * np.mean(ses))      # HAC moves toward it


class ImuWorkflow(unittest.TestCase):
    def test_time_bins_of_an_irregular_stream(self):
        from cp_calibration import imu
        rng = np.random.default_rng(1)
        t = np.cumsum(rng.choice([0.004, 0.008], 50000))
        m, empty = imu.bin_means(t, np.full(len(t), 2.5), 1.0, 0.0, 100.0)
        self.assertEqual(empty, 0)
        self.assertTrue(np.allclose(m, 2.5))

    def test_gauss_markov_window_variance(self):
        from cp_calibration import imu
        rng = np.random.default_rng(2)
        T, tau, s = 600.0, 200.0, 1.0
        v = [np.var(imu.simulate_model(int(T), 1.0, 0.0, s, tau, rng)) for _ in range(400)]
        expect = s ** 2 * (1 - 2 * tau / T + 2 * (tau / T) ** 2 * (1 - math.exp(-T / tau)))
        self.assertAlmostEqual(np.mean(v) / expect, 1.0, delta=0.05)

    def test_noise_density_from_one_second_means(self):
        rng = np.random.default_rng(3)
        rate, N = 200, 1e-4
        x = N * math.sqrt(rate) * rng.standard_normal(rate * 4000)
        est = stochastic.fit(x.reshape(-1, rate).mean(axis=1), 1.0, stochastic.Bounds((1e-7, 1.0), (1e-7, 1.0), (2.0, 1e5)), drift=False)
        self.assertAlmostEqual(est["sigma_w"] / N, 1.0, delta=0.03)


class Datasets(unittest.TestCase):
    def test_changed_dataset_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            ds = dataset.write(Path(d) / "x", {"time_s": [0.1, 0.2], "pressure_pa": [1e5, 1e5], "temperature_k": [300, 300]},
                               {"time_s": [0.0], "pressure_pa": [1e5], "temperature_k": [300]}, {"synthetic": True})
            dataset.read(Path(d) / "x", {"sha256": ds.sha256})
            (Path(d) / "x.csv").write_text((Path(d) / "x.csv").read_text().replace("100000.0", "100001.0", 1))
            with self.assertRaises(ValueError):
                dataset.read(Path(d) / "x", {"sha256": ds.sha256})

    def test_recorded_dataset_is_named_by_its_hashes(self):
        with tempfile.TemporaryDirectory() as d:
            ds = dataset.write(Path(d) / "bench", {"time_s": [0.1], "edge": [1], "reference_time_s": [0.09]},
                               {"time_s": [0.0], "speed_rad_s": [100.0]}, {"kind": "rpm"})
            h = dataset.hashes(Path(d) / "bench.csv")
            self.assertEqual(h, {"sha256": ds.sha256, "reference_sha256": ds.reference_sha256})
            never = lambda: self.fail("a recorded dataset is not generated")
            got = dataset.obtain({"name": "b", "file": "bench", **h}, Path(d), never, "rpm")
            self.assertEqual(got.sha256, ds.sha256)
            with self.assertRaises(ValueError):       # no hashes stated
                dataset.obtain({"name": "b", "file": "bench"}, Path(d), never, "rpm")
            with self.assertRaises(ValueError):       # another kind
                dataset.obtain({"name": "b", "file": "bench", **h}, Path(d), never, "power_module")
            with self.assertRaises(ValueError):       # changed reference
                dataset.obtain({"name": "b", "file": "bench", **h, "reference_sha256": "0" * 64}, Path(d), never, "rpm")
            self.assertEqual(dataset.obtain({"name": "g"}, Path(d), lambda: "generated", "rpm"), "generated")


def part(*args):
    return subprocess.run([str(COMPOSE), "part", "barometer", "infineon_dps310", "--json", *args],
                          capture_output=True, text=True, cwd=ROOT)


@unittest.skipUnless(COMPOSE.exists(), "build tools/fire-compose first")
class ComposerProfiles(unittest.TestCase):
    PROFILE = """[profile]
kind = "barometer"
part = "infineon_dps310"
level = "B1"
unit = "U1"
synthetic = {synthetic}
[parameters]
pressureBias = {{ value = 11.5, class = "measured", dataset = "bench1" }}
pressureDriftTau = {{ value = 40.0, class = "measured", dataset = "bench1" }}
"""

    def test_datasheet_profile_classifies_its_values(self):
        r = json.loads(part().stdout)
        p = r["parameters"]
        self.assertEqual(r["evidence"], "datasheet-derived")
        self.assertEqual(p["pressureNoiseStd"]["class"], "specified")
        self.assertEqual(p["samplePeriod"]["class"], "derived")
        self.assertAlmostEqual(p["samplePeriod"]["value"], 0.108)   # 104.4 ms pressure + 3.6 ms temperature
        self.assertEqual(p["pressureDriftStd"]["class"], "assumed")
        self.assertEqual(p["pressureDriftTau"]["class"], "assumed")
        self.assertTrue(any(u.startswith("pressure drift over time") for u in r["unknown"]))

    def test_no_drift_scenario(self):
        r = json.loads(part("--drift", "none").stdout)
        self.assertEqual(r["parameters"]["pressureDriftStd"]["value"], 0.0)
        self.assertNotIn("pressureDriftTau", r["parameters"])

    def test_period_shorter_than_the_measurement_time_is_refused(self):
        r = part("--set", "samplePeriod = 0.1044")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("pressure and temperature", r.stderr)

    def test_calibration_profile_overlays_the_part(self):
        with tempfile.TemporaryDirectory() as d:
            for synthetic, evidence in (("false", "measurement-calibrated"), ("true", "synthetic-calibrated (not a device)")):
                f = Path(d) / "p.toml"
                f.write_text(self.PROFILE.format(synthetic=synthetic))
                r = json.loads(part("--calibration", str(f)).stdout)
                self.assertEqual(r["evidence"], evidence)
                self.assertEqual(r["parameters"]["pressureBias"]["value"], 11.5)
                self.assertEqual(r["parameters"]["pressureBias"]["class"], "measured")
                self.assertEqual(r["parameters"]["pressureNoiseStd"]["class"], "specified")
                self.assertEqual(r["calibration"]["measured"], ["pressureBias", "pressureDriftTau"])

    def test_profile_for_another_part_or_without_a_dataset_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "p.toml"
            f.write_text(self.PROFILE.format(synthetic="false").replace("infineon_dps310", "bosch_bmp388"))
            self.assertIn("fitted for part", part("--calibration", str(f)).stderr)
            f.write_text(self.PROFILE.format(synthetic="false").replace(', dataset = "bench1"', "", 1))
            self.assertIn("names no dataset", part("--calibration", str(f)).stderr)


def peripheral(kind, part_id, level, *args):
    return subprocess.run([str(COMPOSE), "part", kind, part_id, "--level", level, "--json", *args],
                          capture_output=True, text=True, cwd=ROOT)


@unittest.skipUnless(COMPOSE.exists(), "build tools/fire-compose first")
class PeripheralLevels(unittest.TestCase):
    def test_analog_power_module_classifies_its_values(self):
        r = json.loads(peripheral("power_module", "holybro_pm02_v3", "W2").stdout)
        p = r["parameters"]
        self.assertEqual(p["currentGain"]["class"], "derived")
        self.assertAlmostEqual(p["currentGain"]["value"], 1 / 36.364)
        self.assertEqual(p["ampsPerVolt"]["class"], "specified")
        self.assertEqual(p["adcBits"]["class"], "assumed")
        self.assertEqual(r["evidence"], "datasheet-derived")

    def test_power_module_part_defaults_to_the_sampled_level(self):
        r = json.loads(subprocess.run([str(COMPOSE), "part", "power_module", "holybro_pm02_v3", "--json"],
                                      capture_output=True, text=True, cwd=ROOT).stdout)
        self.assertEqual(r["level"], "W1")

    def test_peripheral_calibration_overlay(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "p.toml"
            f.write_text('[profile]\nkind = "rpm"\npart = "melexis_us5881"\nlevel = "R2"\n'
                         '[parameters]\nedgeDelay = { value = 2e-5, class = "measured", dataset = "bench" }\n')
            r = json.loads(peripheral("rpm", "melexis_us5881", "R2", "--calibration", str(f)).stdout)
            self.assertEqual(r["evidence"], "measurement-calibrated")
            self.assertEqual(r["parameters"]["edgeDelay"]["class"], "measured")
            f.write_text(f.read_text().replace('level = "R2"', 'level = "R1"'))
            self.assertIn("fitted at level", peripheral("rpm", "melexis_us5881", "R2", "--calibration", str(f)).stderr)


def _fmpy():
    try:
        import fmpy  # noqa: F401
        return True
    except ImportError:
        return False


@unittest.skipUnless(os.environ.get("FIRE_TEST_FMU") == "1" and _fmpy(), "FIRE_TEST_FMU=1 with FMPy")
class Toolchain(unittest.TestCase):
    def test_exported_barometer(self):
        from cp_calibration import barometer, pipeline
        m = barometer.Model()
        try:
            r = pipeline.toolchain_check(m)
        finally:
            m.close()
        failed = [c for c in r["checks"] if not c["pass"]]
        self.assertFalse(failed, failed)


@unittest.skipUnless(os.environ.get("FIRE_TEST_FMU") == "1" and _fmpy(), "FIRE_TEST_FMU=1 with FMPy")
class PowerAndRpmToolchain(unittest.TestCase):
    def test_power_module_models(self):
        from cp_calibration import power
        m = power.Models()
        try:
            r = power.toolchain_check(m)
        finally:
            m.close()
        self.assertFalse([c for c in r["checks"] if not c["pass"]])

    def test_rpm_event_contract(self):
        from cp_calibration import rpm
        from cp_calibration.fmu import Slave, export
        s, ramp = Slave(export(rpm.E1)), Slave(export("x", wrapper=rpm.RAMP, wrapper_model="RpmRamp"))
        try:
            r = rpm.contract_check(s, ramp)
        finally:
            s.close()
            ramp.close()
        self.assertFalse([c for c in r["checks"] if not c["pass"]])
        lost = [x for x in r["rows"] if x["lost_times"]]
        self.assertTrue(lost and all(x["count"] == x["expected"] for x in r["rows"]))


@unittest.skipUnless(os.environ.get("FIRE_TEST_FMU") == "1" and os.environ.get("FIRE_TEST_OMC") == "1" and _fmpy(),
                     "FIRE_TEST_FMU=1 FIRE_TEST_OMC=1 with FMPy and omc")
class CompilerCrossCheck(unittest.TestCase):
    def test_rumoca_and_openmodelica_agree(self):
        from cp_calibration import crosscheck
        r = crosscheck.run()
        self.assertTrue(r["pass"], crosscheck.markdown(r))


@unittest.skipUnless(os.environ.get("FIRE_TEST_CALIBRATION") == "1" and _fmpy(), "FIRE_TEST_CALIBRATION=1 with FMPy")
class PowerAndRpmPilots(unittest.TestCase):
    def test_power_module(self):
        from cp_calibration import power
        r = power.run(ROOT / "tools/calibration/experiments/power_pm02_synthetic.toml")
        self.assertTrue(r["toolchain"]["pass"])
        self.assertTrue(all(x["recovered"] for x in r["recovery"]))
        self.assertTrue(r["identifiability"]["shunt_and_gain"]["flagged"])
        self.assertTrue(r["mismatch"]["revealed"])
        for h in r["holdout"]:
            self.assertTrue(h["calibrated"]["pass"])
            self.assertFalse(h["reference"]["pass"])
        self.assertEqual(r["profile_in_composer"]["evidence"], "synthetic-calibrated (not a device)")

    def test_rpm(self):
        from cp_calibration import rpm
        r = rpm.run(ROOT / "tools/calibration/experiments/rpm_us5881_synthetic.toml")
        self.assertTrue(r["toolchain"]["pass"])
        self.assertTrue(all(x["recovered"] for x in r["recovery"]))
        self.assertTrue(r["identifiability"]["delay_and_clock_offset"]["flagged"])
        self.assertTrue(r["mismatch"]["revealed"])
        self.assertTrue(all(h["calibrated"]["pass"] for h in r["holdout"]))


@unittest.skipUnless(os.environ.get("FIRE_TEST_CALIBRATION") == "1" and _fmpy(), "FIRE_TEST_CALIBRATION=1 with FMPy")
class Pilot(unittest.TestCase):
    def test_dps310_synthetic(self):
        from cp_calibration import pipeline
        r = pipeline.run(ROOT / "tools/calibration/experiments/dps310_synthetic.toml")
        self.assertTrue(r["toolchain"]["pass"])
        for x in r["recovery"]:
            if x["identifiable"]:
                self.assertTrue(x["recovered"], x)
        for case in r["identifiability"].values():
            self.assertTrue(case["flagged"], case)
        self.assertTrue(r["mismatch"]["revealed"])
        for ev in r["holdout"]:
            # The calibrated profile predicts every held-out set better than the
            # datasheet-derived one, and its timing is exact.
            self.assertGreater(ev["calibrated"]["loglik_per_reading"], ev["datasheet_derived"]["loglik_per_reading"])
            self.assertLess(ev["timing"]["max_spacing_error_s"], 1e-6)
            self.assertAlmostEqual(ev["timing"]["first_delivery_s"], ev["timing"]["expected_first_delivery_s"], places=6)
        # The 30 min static hold passes the predeclared thresholds. (The 120 s
        # step set fails the mean-error threshold, whose rationale assumed a
        # 30 min record: the report shows that failure; the threshold is not
        # changed after the fact.)
        static = next(ev for ev in r["holdout"] if ev["dataset"] == "holdout_static")
        self.assertTrue(static["calibrated"]["pass"], static)
        self.assertEqual(r["profile_in_composer"]["evidence"], "synthetic-calibrated (not a device)")


def recorded_experiment(synthetic: Path, run_dir: Path, work: Path) -> Path:
    """The synthetic experiment's train and holdout datasets, copied as files
    and named by their hashes, in an experiment with no truth and no mismatch
    check: what a bench experiment looks like."""
    import shutil
    import tomllib
    exp = tomllib.loads(synthetic.read_text())
    (work / "data").mkdir(parents=True)
    e = exp["experiment"]
    lines = ["[experiment]"] + [f"{k} = {json.dumps(v)}" for k, v in e.items() if k != "thresholds"]
    lines += [f'thresholds = "{(synthetic.parent / e["thresholds"]).as_posix()}"', ""]
    for k in ("logger", "fit"):
        if k in exp:
            lines += [f"[{k}]"] + [f"{a} = {json.dumps(v)}" for a, v in exp[k].items()] + [""]
    for spec in exp["datasets"]:
        for suffix in (".csv", ".reference.csv", ".json"):
            shutil.copy(run_dir / "data" / (spec["name"] + suffix), work / "data")
        h = dataset.hashes(work / "data" / spec["name"])
        keep = {k: v for k, v in spec.items() if k in ("name", "role", "tags", "rpm", "stimulus")}
        lines += ["[[datasets]]"] + [f"{k} = {json.dumps(v)}" for k, v in {**keep, "file": f"data/{spec['name']}", **h}.items()] + [""]
    path = work / "recorded.toml"
    path.write_text("\n".join(lines))
    return path


@unittest.skipUnless(os.environ.get("FIRE_TEST_CALIBRATION") == "1" and _fmpy(), "FIRE_TEST_CALIBRATION=1 with FMPy")
class RecordedData(unittest.TestCase):
    """The pipelines on datasets read from files rather than generated."""

    def check(self, module, name):
        exp = ROOT / f"tools/calibration/experiments/{name}.toml"
        with tempfile.TemporaryDirectory() as d:
            synth = module.run(exp, Path(d) / "synthetic")
            rec = module.run(recorded_experiment(exp, Path(d) / "synthetic", Path(d) / "rec"), Path(d) / "recorded")
        self.assertEqual(rec["recovery"], [])
        self.assertIsNone(rec["mismatch"])
        self.assertTrue(all(d["sha256"] == synth["datasets"][n]["sha256"] for n, d in rec["datasets"].items()))
        return synth, rec

    def test_rpm(self):
        from cp_calibration import rpm
        synth, rec = self.check(rpm, "rpm_us5881_synthetic")
        self.assertEqual(rec["calibration"]["edgeDelay"], synth["calibration"]["edgeDelay"])
        self.assertEqual([h["calibrated"]["pass"] for h in rec["holdout"]], [h["calibrated"]["pass"] for h in synth["holdout"]])

    def test_power_module(self):
        from cp_calibration import power
        synth, rec = self.check(power, "power_pm02_synthetic")
        self.assertEqual(rec["calibration"]["static"]["current"]["estimate"],
                         synth["calibration"]["static"]["current"]["estimate"])


@unittest.skipUnless(os.environ.get("FIRE_TEST_CHAMBERS") == "1" and COMPOSE.exists(),
                     "FIRE_TEST_CHAMBERS=1 (downloads 2.6 MB of Causal Chambers data once)")
class CausalChambers(unittest.TestCase):
    def test_dps310_noise_against_oversampling(self):
        from cp_calibration import chambers
        r = chambers.run()
        self.assertEqual([s["oversampling"] for s in r["settings"]], [1, 8])
        self.assertEqual(r["datasheet"]["fast_mode_pressureNoiseStd_pa"], 2.5)
        for s in r["settings"]:
            self.assertEqual(sorted(s["units"]), sorted(chambers.UNITS))
            self.assertTrue(all(u["n"] == 100 for u in s["units"].values()))


@unittest.skipUnless(os.environ.get("FIRE_TEST_MILUV") == "1" and _fmpy(),
                     "FIRE_TEST_MILUV=1 with the MILUV bag in build/calibration/datasets/miluv")
class Miluv(unittest.TestCase):
    def test_reuse(self):
        from cp_calibration import imu
        r = imu.run(ROOT / "tools/calibration/experiments/imu_miluv_static.toml")
        for rec in r["recordings"].values():
            for c, ch in rec["compose_model"]["channels"].items():
                self.assertLess(abs(ch["ratio"][0] - 1), 0.2, c)    # the configured model reproduces the fitted noise
        self.assertFalse(r["barometer"]["accepted"])


if __name__ == "__main__":
    unittest.main()
