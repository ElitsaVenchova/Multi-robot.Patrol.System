"""Compare drone, hybrid and ground fleets from one complete experiment batch."""

from pathlib import Path
import argparse
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

LABELS = {"DRONE": "Дронове", "HYBRID": "Хибридна група", "TURTLEBOT": "Наземни роботи"}
SYSTEMS = tuple(LABELS)
ROOT = Path(__file__).resolve().parents[1]


def validate(data):
    """Проверява дали таблицата е непразна и версията е поддържана."""
    if data.empty:
        raise ValueError("The summary contains no experiment results")
    if not (data.schema_version == 1).all():
        raise ValueError("Unsupported CSV schema version")
    return data


def save(fig, ax, filename, output):
    """Записва и затваря фигурата; връща пътя до файла."""
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    path = Path(output) / filename
    fig.savefig(path)
    plt.close(fig)
    return path


def capture_plot(rows, x, xlabel, title,
                 filename, strategy, output):
    """Сравнява коефициента на улавяне за трите типа системи."""
    fig, ax = plt.subplots()
    for system in SYSTEMS:
        curve = rows[rows.system_type == system].sort_values(x)
        ax.errorbar(
            curve[x], curve.mean_capture_coefficient,
            yerr=curve.std_capture_coefficient,
            marker="o", capsize=3, label=system,
        )
    ax.set(
        xlabel=xlabel,
        ylabel="Mean capture coefficient",
        ylim=(0, 1),
        title=f"{strategy} · {title} (±SD)",
    )
    return save(fig, ax, filename, output)


def generate(data, output=ROOT / "outputs" / "plots"):
    """Генерира диаграми от един пълен пакет с една стратегия за патрулиране.

    PATROL_DENSITY се разделя по ресурсен сценарий. ATTACK_DENSITY и TCO
    използват всички редове от съответния тип, които трябва да са съпоставими.
    Данните и стандартните отклонения не се променят; оста на коефициента
    е ограничена до [0, 1], включително при разменени оси.
    """
    data = validate(data)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({
        "font.size": 10,
        "figure.figsize": (7, 4.5),
        "savefig.dpi": 200,
    })
    paths = []
    strategy = data.patrol_strategy.iloc[0]

    # Отделна диаграма за всеки ресурсен сценарий при промяна на плътността.
    patrol = data[data.experiment_type == "PATROL_DENSITY"]
    for i, (scenario, rows) in enumerate(
        patrol.groupby("resource_scenario", sort=True), 1
    ):
        paths.append(capture_plot(
            rows, "patrol_density_robots_per_m", "Patrol density (robots/m)",
            scenario.replace("_", " "), f"comparison_{i}_patrol_density.png",
            strategy, output,
        ))

    # Сравнение при промяна на интензивността на атаките.
    attack = data[data.experiment_type == "ATTACK_DENSITY"]
    paths.append(capture_plot(
        attack, "attack_probability_per_tick", "Attack probability per one-minute tick",
        "Attack intensity", "comparison_attack_intensity.png", strategy, output,
    ))

    # Двете ориентации използват еднакви редове, подредба, средни стойности и SD.
    tco = data[data.experiment_type == "TCO"]
    for swapped in (False, True):
        fig, ax = plt.subplots()
        for system in SYSTEMS:
            curve = tco[tco.system_type == system].sort_values("mean_tco_eur")
            cost, capture = curve.mean_tco_eur, curve.mean_capture_coefficient
            cost_sd, capture_sd = curve.std_tco_eur, curve.std_capture_coefficient
            ax.errorbar(
                capture if swapped else cost,
                cost if swapped else capture,
                xerr=capture_sd if swapped else cost_sd,
                yerr=cost_sd if swapped else capture_sd,
                marker="o", capsize=3, label=system,
            )
        ax.set(
            xlabel="Mean capture coefficient" if swapped else "Mean TCO (EUR)",
            ylabel="Mean TCO (EUR)" if swapped else "Mean capture coefficient",
            title=f"{strategy} · TCO and capture coefficient (±SD)",
        )
        # Коефициентът на улавяне винаги се показва в диапазона [0, 1].
        if swapped:
            ax.set_xlim(0, 1)
        else:
            ax.set_ylim(0, 1)
        filename = f"comparison_{'tco_vs_capture' if swapped else 'capture_vs_tco'}.png"
        paths.append(save(fig, ax, filename, output))
    return paths


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "summary_csv", type=Path,
        help="experiment_summary.csv from one complete batch",
    )
    parser.add_argument(
        "--output", type=Path,
        help="output directory (default: plots beside the summary CSV)",
    )
    args = parser.parse_args(argv)
    try:
        if not args.summary_csv.is_file():
            raise ValueError(
                f"Experiment summary not found: {args.summary_csv}; run an experiment batch first"
            )
        status = args.summary_csv.parent / "status.txt"
        if not status.is_file():
            raise ValueError("Missing batch status.txt; require a COMPLETE experiment batch")
        if status.read_text().strip() != "COMPLETE":
            raise ValueError("Experiment batch is incomplete or failed")
        # По подразбиране записва в папка plots до CSV файла.
        output = args.output if args.output is not None else args.summary_csv.parent / "plots"
        paths = generate(pd.read_csv(args.summary_csv), output)
        print(f"Generated {len(paths)} figures in {output}")
    except (ValueError, OSError, KeyError) as error:
        parser.exit(1, f"Cannot generate figures: {error}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
