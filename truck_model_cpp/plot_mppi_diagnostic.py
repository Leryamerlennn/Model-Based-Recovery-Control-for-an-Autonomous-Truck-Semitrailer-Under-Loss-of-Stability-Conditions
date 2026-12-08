#!/usr/bin/env python3
"""Plots for the acceleration, steering-doublet and recovery experiment."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


LABELS = {
    "uncontrolled": "Без управления: угол удерживается",
    "stabilizer": "Стабилизатор",
    "mppi_steering": "MPPI: только руль",
    "mppi_full": "MPPI: руль и ускорение",
}

PLOTS = [
    ("vx", "Продольная скорость $v_x$, м/с"),
    ("vy", "Боковая скорость $v_y$, м/с"),
    ("r1", "Угловая скорость тягача $r_1$, рад/с"),
    ("r2", "Угловая скорость полуприцепа $r_2$, рад/с"),
    ("eta", "Угол складывания $\\eta$, рад"),
    ("eta_dot", "Скорость складывания $\\dot{\\eta}$, рад/с"),
    ("delta", "Угол руля $\\delta$, рад"),
    ("steering_rate", "Скорость поворота руля, рад/с"),
    ("ax", "Продольное ускорение $a_x$, м/с²"),
    ("trailer_slip", "Угол увода полуприцепа, рад"),
    ("aerodynamic_drag", "Аэродинамическая сила, Н"),
    ("rolling_resistance", "Сопротивление качению, Н"),
]

MPPI_DIAGNOSTIC_PLOTS = [
    ("mppi_ess", "Effective sample size (ESS)"),
    ("mppi_min_cost", "Минимальная стоимость"),
    ("mppi_mean_cost", "Средняя стоимость"),
    ("mppi_max_weight", "Максимальный нормализованный вес"),
    ("mppi_mean_min_cost_gap", "Средняя − минимальная стоимость"),
]


def phase_transitions(frame: pd.DataFrame) -> list[tuple[float, str]]:
    first_algorithm = frame["algorithm"].iloc[0]
    reference = frame[frame["algorithm"] == first_algorithm].sort_values("t")
    changed = reference["phase"].ne(reference["phase"].shift())
    rows = reference.loc[changed, ["t", "phase"]]
    return [(float(row.t), str(row.phase)) for row in rows.itertuples()][1:]


def plot_experiment(
    data: pd.DataFrame, output: Path, *, minimum_time: float | None = None,
    straight: bool = False,
) -> None:
    frame = data if minimum_time is None else data[data["t"] >= minimum_time]
    transitions = phase_transitions(data)
    fig, axes = plt.subplots(5, 3, figsize=(17, 20), constrained_layout=True)

    for axis, (field, title) in zip(axes.flat, PLOTS):
        for algorithm, rows in frame.groupby("algorithm", sort=False):
            axis.plot(
                rows["t"], rows[field],
                label=LABELS.get(algorithm, algorithm), linewidth=1.35,
            )
        for time, _ in transitions:
            if minimum_time is None or time >= minimum_time:
                axis.axvline(time, color="black", alpha=0.22, linewidth=0.8)
        axis.set_title(title, fontsize=10)
        axis.set_xlabel("Время, с")
        axis.grid(alpha=0.25)

    trajectory_axis = axes.flat[len(PLOTS)]
    for algorithm, rows in frame.groupby("algorithm", sort=False):
        trajectory_axis.plot(
            rows["x"], rows["y"],
            label=LABELS.get(algorithm, algorithm), linewidth=1.4,
        )
    trajectory_axis.set_title("Траектория грузовика $(x,y)$", fontsize=10)
    trajectory_axis.set_xlabel("x, м")
    trajectory_axis.set_ylabel("y, м")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(alpha=0.25)

    phase_axis = axes.flat[len(PLOTS) + 1]
    phase_axis.axis("off")
    phase_axis.set_title("Переходы фаз", fontsize=10)
    phase_text = "Прямолинейное движение" if straight else "\n".join(
        f"t = {time:.2f} с: {phase}" for time, phase in transitions
    )
    phase_axis.text(0.05, 0.95, phase_text, va="top", fontsize=11)
    axes.flat[len(PLOTS) + 2].axis("off")

    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3)
    title = "Прямолинейное движение" if straight else "Разгон, рулевой doublet и восстановление"
    if data["phase"].eq("traction").any():
        title = "Поворот под тягой и восстановление автопоезда"
    if minimum_time is not None:
        title += f" (увеличено с {minimum_time:g} с)"
    fig.suptitle(title, fontsize=15, y=1.07)
    fig.savefig(output, dpi=160, bbox_inches="tight")
    plt.close(fig)
    print(output)


def plot_mppi_diagnostics(data: pd.DataFrame, output: Path) -> None:
    frame = data.dropna(subset=["mppi_ess"])
    if frame.empty:
        print("В CSV нет рассчитанной MPPI-диагностики")
        return

    fig, axes = plt.subplots(3, 2, figsize=(14, 13), constrained_layout=True)
    for axis, (field, title) in zip(axes.flat, MPPI_DIAGNOSTIC_PLOTS):
        for algorithm, rows in frame.groupby("algorithm", sort=False):
            axis.plot(
                rows["t"], rows[field],
                label=LABELS.get(algorithm, algorithm), linewidth=1.25,
            )
        axis.set_title(title)
        axis.set_xlabel("Время, с")
        axis.grid(alpha=0.25)

    summary_axis = axes.flat[len(MPPI_DIAGNOSTIC_PLOTS)]
    summary_axis.axis("off")
    summary_lines = []
    for algorithm, rows in frame.groupby("algorithm", sort=False):
        summary_lines.extend([
            LABELS.get(algorithm, algorithm),
            f"  ESS: min={rows.mppi_ess.min():.3f}, "
            f"mean={rows.mppi_ess.mean():.3f}, max={rows.mppi_ess.max():.3f}",
            f"  max weight: mean={rows.mppi_max_weight.mean():.4f}",
            f"  cost gap: mean={rows.mppi_mean_min_cost_gap.mean():.2f}",
            "",
        ])
    summary_axis.set_title("Сводка")
    summary_axis.text(0.02, 0.98, "\n".join(summary_lines), va="top", fontsize=11)

    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside upper center", ncol=2)
    fig.suptitle("Диагностика распределения весов MPPI", fontsize=15, y=1.07)
    fig.savefig(output, dpi=160, bbox_inches="tight")
    plt.close(fig)
    print(output)

    print("\nСводка MPPI:")
    for algorithm, rows in frame.groupby("algorithm", sort=False):
        print(
            f"{LABELS.get(algorithm, algorithm)}: "
            f"ESS min/mean/max={rows.mppi_ess.min():.3f}/"
            f"{rows.mppi_ess.mean():.3f}/{rows.mppi_ess.max():.3f}, "
            f"mean max_weight={rows.mppi_max_weight.mean():.4f}, "
            f"mean cost gap={rows.mppi_mean_min_cost_gap.mean():.2f}"
        )


def plot_tire_diagnostics(data: pd.DataFrame, output: Path, minimum_time: float) -> None:
    axles = [("front", "Передняя ось тягача"), ("rear", "Задняя ось тягача"),
             ("trailer", "Ось полуприцепа")]
    if not all(f"{axle}_rho_requested" in data for axle, _ in axles):
        print("В старом CSV нет диагностики шин — нужен новый прогон симуляции")
        return
    frame = data[data.t >= minimum_time].dropna(subset=["front_rho"])
    if frame.empty:
        return
    fig, axes = plt.subplots(5, 3, figsize=(17, 19), constrained_layout=True)
    for column, (axle, title) in enumerate(axles):
        for algorithm, rows in frame.groupby("algorithm", sort=False):
            for row, field in enumerate(["rho", "fx", "fy"]):
                axis = axes[row, column]
                line, = axis.plot(rows.t, rows[f"{axle}_{field}"],
                                  label=LABELS.get(algorithm, algorithm), linewidth=1.3)
                axis.plot(rows.t, rows[f"{axle}_{field}_requested"],
                          color=line.get_color(), linestyle="--", alpha=0.65, linewidth=1)
            axes[3, column].plot(rows.t, rows[f"{axle}_slip_angle"], linewidth=1.3)
            magnitude = (rows[f"{axle}_fx"] ** 2 + rows[f"{axle}_fy"] ** 2) ** 0.5
            axes[4, column].plot(rows.t, magnitude, linewidth=1.3)
        axes[0, column].axhline(1, color="black", linestyle=":", linewidth=1)
        # Normal loads and mu are common to all variants in this experiment.
        reference = frame[frame.algorithm == frame.algorithm.iloc[0]]
        axes[4, column].plot(reference.t, reference[f"{axle}_friction_limit"],
                             color="black", linestyle=":", label="Предел μFz")
        for row, label in enumerate(["Использование сцепления ρ", "Продольная сила Fx, Н",
                                      "Боковая сила Fy, Н", "Угол увода, рад",
                                      "Результирующая сила и предел μFz, Н"]):
            axis = axes[row, column]
            axis.set_title(f"{title}\n{label}", fontsize=10)
            axis.set_xlabel("Время, с")
            axis.grid(alpha=0.25)
            for time, _ in phase_transitions(data):
                if time >= minimum_time:
                    axis.axvline(time, color="black", alpha=0.18, linewidth=0.8)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3)
    fig.suptitle("Шины: сплошная — после ограничения, пунктир — до ограничения\n"
                 "Точечная линия — предел сцепления; силы в локальных осях шин",
                 fontsize=13, y=1.065)
    fig.savefig(output, dpi=160, bbox_inches="tight")
    plt.close(fig)
    print(output)

    print("\nНасыщение шин: доля отсчётов с запросом силы выше μFz")
    for phase_label, selected in [("Показанный участок", frame),
                                  ("Восстановление", frame[frame.phase == "recovery"])]:
        if selected.empty:
            continue
        print(phase_label + ":")
        for algorithm, rows in selected.groupby("algorithm", sort=False):
            summary = "; ".join(
                f"{axle}: max ρ до ограничения={rows[f'{axle}_rho_requested'].max():.2f}, "
                f"насыщение={100 * rows[f'{axle}_saturated'].mean():.1f}%"
                for axle, _ in axles)
            print(f"  {LABELS.get(algorithm, algorithm)}: {summary}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", type=Path)
    parser.add_argument("--out", type=Path, default=Path("diagnostic_plots"))
    parser.add_argument("--zoom-start", type=float, default=29.5)
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    data = pd.read_csv(args.csv)
    straight = data["phase"].eq("straight").all()
    prefix = "mppi_straight" if straight else "mppi_impulse"
    if data["phase"].eq("traction").any():
        prefix = "mppi_powered_turn"
    plot_tire_diagnostics(data, args.out / f"{prefix}_tire_diagnostics.png",
                          minimum_time=0.0 if straight else args.zoom_start)
    if straight:
        plot_experiment(data, args.out / "mppi_straight_overview.png", straight=True)
        plot_mppi_diagnostics(data, args.out / "mppi_straight_diagnostics.png")
    else:
        plot_experiment(data, args.out / f"{prefix}_overview.png")
        plot_experiment(
            data,
            args.out / f"{prefix}_recovery_zoom.png",
            minimum_time=args.zoom_start,
        )
        plot_mppi_diagnostics(data, args.out / "mppi_sampling_diagnostics.png")


if __name__ == "__main__":
    main()
