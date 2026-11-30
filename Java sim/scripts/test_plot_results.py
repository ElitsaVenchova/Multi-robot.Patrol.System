"""Plot contract tests; run with python -m unittest discover -s scripts -p 'test_*.py'."""
# Този тестов файл проверява договора за входните данни и стабилността на генерираните графики.
# Наборът от тестове помага да се гарантира, че всички визуализации отговарят на очаквания формат.
from pathlib import Path
import sys
import tempfile
import unittest
from contextlib import redirect_stderr
from io import StringIO
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pandas as pd
import numpy as np
from plot_results import generate, validate, SYSTEMS, TYPES, main

# Контролните променливи трябва да са фиксирани в един експериментален пакет.
CONTROLS = ("patrol_deviation_probability", "patrol_max_deviation_duration_min",
            "encounter_rearm_policy", "charge_threshold_wh")
FLEET_LABELS = {
    "DRONE": "Дронове",
    "HYBRID": "Хибридна група",
    "TURTLEBOT": "Наземни роботи",
}


# Възвръща фиктивен набор от експериментални редове, който покрива всички допустими комбинации.
def fixture(patrol_scenarios=("small", "large")):
    rows = []
    for kind in TYPES:
        for system in SYSTEMS:
            for scenario in (patrol_scenarios if kind == "PATROL_DENSITY" else ("small",)):
                for i in range(2):
                    rows.append(dict(schema_version=1, experiment_id="fixture", design_id=f"{kind}_{system}",
                        point_id=f"{scenario}_{i}", experiment_type=kind, system_type=system,
                        resource_scenario=scenario, runs=3, valid_capture_coefficient_runs=3,
                        mean_capture_coefficient=0.4 + i * 0.1, std_capture_coefficient=0.05,
                        patrol_density_robots_per_m=0.01 + (i * 0.01 if kind != "ATTACK_DENSITY" else 0),
                        attack_probability_per_tick=0.1 + (i * 0.2 if kind == "ATTACK_DENSITY" else 0),
                        duration_min=720, perimeter_length_m=200, perimeter_type="LINEAR", patrol_strategy="AsyncPatrol",
                        patrol_deviation_probability=0.1, patrol_max_deviation_duration_min=10,
                        encounter_rearm_policy="EXIT_EITHER_RANGE", charge_threshold_wh=5.0,
                        attack_model="PoissonAttack", attack_duration_min=10,
                        capture_definition="intercepted_over_resolved", cost_model="example",
                        mean_activity_coefficient=2.0, mean_tco_eur=2000 + i * 1000, std_tco_eur=0.02,
                        energy_price_eur_per_kwh=0.25))
    return pd.DataFrame(rows)


class PlotTests(unittest.TestCase):
    # CLI тестовете проверяват, че пакетът е валиден и че статусът е маркиран като COMPLETE.
    def test_cli_requires_an_existing_complete_batch_status(self):
        with tempfile.TemporaryDirectory() as directory:
            summary = Path(directory) / "experiment_summary.csv"
            fixture().to_csv(summary, index=False)
            status = Path(directory) / "status.txt"
            for value in (None, "RUNNING", "FAILED", ""):
                with self.subTest(status=value):
                    if value is not None:
                        status.write_text(value)
                    with patch("plot_results.generate") as generate_mock, redirect_stderr(StringIO()):
                        with self.assertRaises(SystemExit) as failure:
                            main([str(summary), "--output", str(Path(directory) / "plots")])
                        self.assertEqual(1, failure.exception.code)
                        generate_mock.assert_not_called()
            status.write_text("COMPLETE\n")
            custom_output = Path(directory) / "custom"
            with patch("plot_results.generate", return_value=[]) as generate_mock:
                self.assertEqual(0, main([str(summary), "--output", str(custom_output)]))
                generate_mock.assert_called_once()
                pd.testing.assert_frame_equal(fixture(), generate_mock.call_args.args[0])
                self.assertEqual(custom_output, generate_mock.call_args.args[1])

    def test_cli_defaults_to_plots_beside_the_batch_summary(self):
        with tempfile.TemporaryDirectory() as directory:
            batch = Path(directory) / "experiment"
            batch.mkdir()
            summary = batch / "experiment_summary.csv"
            fixture().to_csv(summary, index=False)
            (batch / "status.txt").write_text("COMPLETE\n")

            self.assertEqual(0, main([str(summary)]))
            self.assertCountEqual(
                [
                    "comparison_1_patrol_density.png",
                    "comparison_2_patrol_density.png",
                    "comparison_attack_intensity.png",
                    "comparison_capture_vs_tco.png",
                    "comparison_tco_vs_capture.png",
                ],
                [path.name for path in (batch / "plots").glob("*.png")],
            )

    def test_added_comparison_controls_must_be_defined_and_constant(self):
        for column, changed in zip(CONTROLS, (0.2, 11, "AFTER_OTHER_ENCOUNTER", 6.0)):
            for value in (changed, None):
                with self.subTest(column=column, value=value):
                    data = fixture(); data.loc[0, column] = value
                    with self.assertRaisesRegex(ValueError, column):
                        validate(data)

    def test_legacy_summaries_warn_about_each_missing_comparison_control(self):
        for missing in (CONTROLS, ("charge_threshold_wh",)):
            with self.subTest(missing=missing):
                data = fixture().drop(columns=list(missing))
                with self.assertWarnsRegex(UserWarning, "not been fully validated as comparable") as warning:
                    actual = validate(data)
                for column in missing:
                    self.assertIn(column, str(warning.warning))
                pd.testing.assert_frame_equal(data, actual)
        data = fixture().drop(columns=["charge_threshold_wh"])
        data.loc[0, "patrol_deviation_probability"] = 0.2
        with self.assertWarns(UserWarning), self.assertRaisesRegex(ValueError, "patrol_deviation_probability"):
            validate(data)

    def test_plot_arrays_and_tco_axes_match_the_input_statistics(self):
        data = fixture()
        # Capture decreases with cost so sorting by capture would reverse the TCO curve.
        data["mean_capture_coefficient"] = 0.8 - np.arange(len(data)) * 0.02
        data["std_capture_coefficient"] = np.arange(len(data)) * 0.001 + 0.01
        data["std_tco_eur"] = np.arange(len(data)) + 2.0
        data = data.sample(frac=1, random_state=7)
        original = data.copy(deep=True)
        rendered = []

        def capture_figure(figure, path):
            rendered.append((Path(path).name, figure.axes[0]))

        with tempfile.TemporaryDirectory() as directory, \
                patch("matplotlib.axes.Axes.errorbar", autospec=True) as errorbar, \
                patch("matplotlib.axes.Axes.legend", autospec=True), \
                patch("matplotlib.figure.Figure.savefig", autospec=True, side_effect=capture_figure):
            paths = generate(data, directory)
        pd.testing.assert_frame_equal(original, data)
        self.assertEqual([name for name, _ in rendered], [path.name for path in paths])
        expected_figures = [
            ("comparison_1_patrol_density.png", "Patrol density (robots/m)", "Mean capture coefficient", "large"),
            ("comparison_2_patrol_density.png", "Patrol density (robots/m)", "Mean capture coefficient", "small"),
            ("comparison_attack_intensity.png", "Attack probability per one-minute tick",
             "Mean capture coefficient", "Attack intensity"),
            ("comparison_capture_vs_tco.png", "Mean TCO (EUR)", "Mean capture coefficient",
             "TCO and capture coefficient"),
            ("comparison_tco_vs_capture.png", "Mean capture coefficient", "Mean TCO (EUR)",
             "TCO and capture coefficient"),
        ]
        self.assertEqual(len(expected_figures), len(rendered))
        for (name, axis), (filename, xlabel, ylabel, title) in zip(rendered, expected_figures):
            with self.subTest(filename=filename):
                self.assertEqual(filename, name)
                self.assertEqual(xlabel, axis.get_xlabel())
                self.assertEqual(ylabel, axis.get_ylabel())
                self.assertEqual(f"AsyncPatrol · {title} (±SD)", axis.get_title())
        axes = [axis for _, axis in rendered]

        self.assertEqual(15, errorbar.call_count)
        calls = iter(errorbar.call_args_list)

        def check(axis, label, x, y, yerr, xerr=None):
            args, kwargs = next(calls)
            self.assertIs(axis, args[0])
            self.assertEqual(label, kwargs["label"])
            np.testing.assert_allclose(args[1], x)
            np.testing.assert_allclose(args[2], y)
            np.testing.assert_allclose(kwargs["yerr"], yerr)
            if xerr is None:
                self.assertNotIn("xerr", kwargs)
            else:
                np.testing.assert_allclose(kwargs["xerr"], xerr)

        for axis, scenario in zip(axes[:2], ("large", "small"), strict=True):
            patrol = data[(data.experiment_type == "PATROL_DENSITY") & (data.resource_scenario == scenario)]
            for system, label in FLEET_LABELS.items():
                curve = patrol[patrol.system_type == system].sort_values("patrol_density_robots_per_m")
                check(axis, label, [0.01, 0.02], curve.mean_capture_coefficient, curve.std_capture_coefficient)

        attack = data[data.experiment_type == "ATTACK_DENSITY"]
        for system, label in FLEET_LABELS.items():
            curve = attack[attack.system_type == system].sort_values("attack_probability_per_tick")
            check(axes[2], label, [0.1, 0.3], curve.mean_capture_coefficient, curve.std_capture_coefficient)

        tco = data[data.experiment_type == "TCO"]
        for system, label in FLEET_LABELS.items():
            curve = tco[tco.system_type == system].sort_values("mean_tco_eur")
            check(axes[3], label, [2000, 3000], curve.mean_capture_coefficient,
                  curve.std_capture_coefficient, xerr=curve.std_tco_eur)
        for system, label in FLEET_LABELS.items():
            curve = tco[tco.system_type == system].sort_values("mean_tco_eur")
            check(axes[4], label, curve.mean_capture_coefficient, [2000, 3000],
                  curve.std_tco_eur, xerr=curve.std_capture_coefficient)

    def test_generates_one_patrol_figure_per_resource_scenario(self):
        with tempfile.TemporaryDirectory() as directory:
            paths = generate(fixture(("small", "large", "medium")), directory)
            self.assertEqual(6, len(paths))
            self.assertCountEqual(paths, Path(directory).glob("*.png"))
            self.assertEqual(
                ["comparison_1_patrol_density.png", "comparison_2_patrol_density.png",
                 "comparison_3_patrol_density.png"],
                [path.name for path in paths[:3]],
            )
            for path in paths:
                with self.subTest(filename=path.name), path.open("rb") as image:
                    self.assertEqual(b"\x89PNG\r\n\x1a\n", image.read(8))

    def test_patrol_sweeps_must_share_density_grid(self):
        data = fixture()
        drone_patrol = (data.experiment_type == "PATROL_DENSITY") & (data.system_type == "DRONE")
        data.loc[drone_patrol, "patrol_density_robots_per_m"] += 0.01
        with self.assertRaisesRegex(ValueError, "same patrol_density_robots_per_m values"):
            validate(data)

    def test_patrol_sweeps_must_share_attack_probability(self):
        data = fixture()
        drone_patrol = (data.experiment_type == "PATROL_DENSITY") & (data.system_type == "DRONE")
        data.loc[drone_patrol, "attack_probability_per_tick"] = 0.2
        with self.assertRaisesRegex(ValueError, "Attack probabilities differ across systems"):
            validate(data)

    def test_attack_sweeps_must_share_probability_grid(self):
        data = fixture()
        drone_attack = (data.experiment_type == "ATTACK_DENSITY") & (data.system_type == "DRONE")
        point = drone_attack & (data.point_id == "small_0")
        data.loc[point, "attack_probability_per_tick"] = 0.2
        with self.assertRaisesRegex(ValueError, "same attack_probability_per_tick values"):
            validate(data)

    def test_attack_sweeps_must_share_resource_scenario_and_density(self):
        for column, value in (("resource_scenario", "large"), ("patrol_density_robots_per_m", 0.03)):
            with self.subTest(column=column):
                data = fixture()
                drone_attack = (data.experiment_type == "ATTACK_DENSITY") & (data.system_type == "DRONE")
                data.loc[drone_attack, column] = value
                with self.assertRaisesRegex(ValueError, "shared resource scenario and fleet density"):
                    validate(data)

    def test_missing_columns_and_undefined_capture_fail_clearly(self):
        with self.assertRaisesRegex(ValueError, "Missing required columns"):
            validate(fixture().drop(columns=["mean_capture_coefficient"]))
        data = fixture(); data.loc[0, "mean_capture_coefficient"] = float("nan")
        with self.assertRaisesRegex(ValueError, "undefined"):
            validate(data)

    def test_mixed_batches_and_missing_designs_are_rejected(self):
        data = fixture(); data.loc[0, "experiment_id"] = "another_batch"
        with self.assertRaisesRegex(ValueError, "one experiment batch"):
            validate(data)
        with self.assertRaisesRegex(ValueError, "all three system types"):
            validate(fixture().query("system_type != 'HYBRID'"))

    def test_control_changes_and_duplicate_summaries_are_rejected(self):
        data = fixture(); data.loc[0, "duration_min"] += 1
        with self.assertRaisesRegex(ValueError, "controlled"):
            validate(data)
        data = fixture()
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            validate(pd.concat([data, data.iloc[:1]], ignore_index=True))

    def test_missing_input_exits_with_failure(self):
        with self.assertRaises(SystemExit) as failure:
            main(["file_that_does_not_exist.csv"])
        self.assertEqual(1, failure.exception.code)


if __name__ == "__main__":
    unittest.main()
