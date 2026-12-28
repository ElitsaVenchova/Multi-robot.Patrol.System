# Reproducible experiments

The pipeline runs simulations, exports per-run and aggregate results, and plots comparisons of drone, hybrid, and ground fleets from one completed batch.

**Requirements:** Java 17+, Maven, Python 3.12. Run all commands from the `Java sim` project directory.

**Contents:** [Quick start](#quick-start) · [Comparison figures](#comparison-figures) · [Configure a batch](#configure-a-batch) · [Units and formulas](#units-and-formulas) · [State time and attack outcomes](#state-time-and-attack-outcomes) · [Results and reproduction](#results-and-reproduction) · [Known limitations](#known-limitations)

## Quick start

```powershell
mvn compile javafx:run "-Djavafx.args=-e configs/experiments/illustrative.yaml"
python -m pip install -r scripts/requirements.txt
python scripts/plot_results.py outputs/illustrative_reproducible/experiment_summary.csv
```

Pass `-o` / `--output <directory>` (or `--output=<directory>`) with `-e` to write the batch under a directory other than `outputs/`. The runner still creates `<output>/<experimentId>/` inside that location.

`illustrative.yaml` defines 9 designs with 30 parameter combinations and 3 repetitions each, for 90 simulations. Its two patrol resource scenarios yield five PNGs in `outputs/illustrative_reproducible/plots/`.

Use a new `experimentId` for each simulation batch. The runner refuses an existing batch directory, including one from a failed run.

**How realistic are the inputs?**

- The `*_demo*.yaml` robot models are approximations from public datasheets, not measurements. Ground robots follow TurtleBot3 Waffle Pi class hardware; drones follow a Mavic Air class quadcopter. Each file header states its source and units.
- Station models, battery prices, cycle lives, and the electricity tariff are still **illustrative inputs**. Review them before reporting research results.
- The demo drones can travel up to 300 m per tick, so use a perimeter much longer than 300 m for drone and hybrid runs.

## Comparison figures

The script reads `experiment_summary.csv` and writes PNGs to the `plots/` directory next to it. Pass `--output <directory>` to choose another destination. Rerunning the plotter overwrites files with matching names.

| File | X-axis | Y-axis |
|---|---|---|
| `comparison_<n>_patrol_density.png` | Patrol density (robots/m) | Mean capture coefficient |
| `comparison_attack_intensity.png` | Attack probability per one-minute tick | Mean capture coefficient |
| `comparison_capture_vs_tco.png` | Mean TCO (EUR) | Mean capture coefficient |
| `comparison_tco_vs_capture.png` | Mean capture coefficient | Mean TCO (EUR) |

There is one patrol-density figure per resource scenario, numbered from 1 in alphabetical order by scenario name, plus one attack-intensity figure and two TCO figures. Patrol density is the total robot count divided by the perimeter length in meters.

Each chart uses Bulgarian labels for the three fleets and shows the patrol strategy in the title. The two TCO charts use the same summary rows and statistics with the axes swapped. Error bars show population standard deviations (SDs) for each plotted mean.

## Configure a batch

Copy `src/main/resources/configs/experiments/illustrative.yaml` and supply approved values. Paths may be filesystem paths (relative to the working directory) or classpath resources.

### Command line

| Flag | Purpose |
|---|---|
| `-e <experiment.yaml>` | Run a batch |
| `-r <scenario-or-snapshot.yaml>` | Run a single simulation (the only mode with visualization) |

### Experiment document

The top-level fields are `experimentId`, `baseConfig`, `repetitions`, and `designs`. Every point starts from the shared standalone scenario referenced by `baseConfig`.

| Element | Fields |
|---|---|
| Design | unique `id`, `type`, `system`, list of explicit `points` |
| Point | unique `id`, `resourceScenario`, and optional `simulation`, `perimeter`, `robots`, `chargingStations`, `patrol`, and `attackModel` sections |

The four mapping sections override only the fields supplied, including explicit zeroes. If `patrol.model` or `attackModel.model` changes, that section uses the new model's standalone defaults and required parameters. The two list sections replace the corresponding base lists. An empty `chargingStations` list means no stations.

This example is a runner configuration. The baseline inherits `AsyncPatrol`, `PoissonAttack` with lambda `0.3`, and a tariff of `0.25` EUR/kWh. The longer attack lifetime inherits the model and lambda.

```yaml
experimentId: point_overrides
baseConfig: configs/scenarios/experiment_demo.yaml
repetitions: 2
designs:
  - id: ground_scenarios
    type: TCO
    system: TURTLEBOT
    points:
      - { id: baseline, resourceScenario: demo }
      - id: encounter
        resourceScenario: demo
        patrol: { model: EncounterPatrol }
      - id: longer_attacks
        resourceScenario: demo
        attackModel: { duration: 20 }
      - id: higher_tariff
        resourceScenario: demo
        simulation: { energyPriceEurPerKwh: 0.30 }
```

This example demonstrates point overrides. Use the exported rows to inspect the results. A plottable batch needs the full design grid and shared controls described below.

### Defining variants

- Define resource variants with the existing robot and station YAML models. Battery capacity and price may differ between variants; station models define slots and power.
- Hybrid points give both ground and drone counts.
- For a comparable attack sweep, change attack probability while holding the fleet composition and resource configuration constant within each system.
- For a comparable patrol sweep, keep fleet proportions and the resource configuration fixed within each resource scenario as fleet size varies.

### Design grid for plotting

The runner can execute a subset of designs during development. The plotter requires one design for every combination of experiment type and fleet type.

| Design type | Requirements for plotting |
|---|---|
| `PATROL_DENSITY` | Use at least two shared resource scenarios and at least two distinct patrol densities. Every scenario and fleet must use the same density values. Keep attack probability fixed across all patrol-density rows. |
| `ATTACK_DENSITY` | Use the same resource scenario and patrol density for all fleets. Sweep the same set of at least two distinct attack probabilities for each fleet. |
| `TCO` | Include at least two configurations per fleet. Share one attack probability, cost model, and electricity tariff across all TCO rows. Mean TCO, TCO SD, and the tariff must be finite and non-negative. |

### Patrol algorithms

Use a single patrol strategy per plotted batch. The project includes `fleet_study_async.yaml` for `AsyncPatrol` and `fleet_study_encounter.yaml` for `EncounterPatrol`. Run and plot each plan using its own summary CSV.

### Plot input checks

- The CLI requires a schema-version 1 summary from one batch and a sibling `status.txt` containing `COMPLETE`. Each design and point ID pair must be unique.
- Every point must have at least one run with defined capture and finite capture mean and SD. Individual runs with undefined capture are excluded from those statistics.
- Keep simulation duration, perimeter type and length, patrol strategy, and attack duration constant across the summary. Use `PoissonAttack` and the `intercepted_over_resolved` capture definition throughout.
- When the deviation probability, maximum deviation duration, rearm policy, or charge threshold column is present, every row must contain the same value. Older summaries that omit any of these columns produce a warning about comparability.
- Programmatic `generate(data, output)` calls validate the summary data directly and bypass the CLI status check. Omitting `output` in this API writes to the project’s `outputs/plots/`.

## Units and formulas

| Parameter | Unit or formula |
|---|---|
| Simulation tick | Exactly one minute |
| Simulation duration, attack duration, deviation duration | Integer minutes (ticks) |
| Perimeter length, robot positions, sensor ranges | m |
| Robot `maxSpeed` | m/min (numerically the maximum distance per tick) |
| Battery capacity and level, charge threshold | Wh |
| Movement `batteryConsumptionRate` | Wh/m; energy = path length × rate |
| LiDAR `lidarBatteryConsumptionRate` | Wh/scan |
| Robot `baselineConsumptionWhPerMinute` | Wh/min; default 0.01 preserves the former constant drain |
| Station `power` | W per occupied slot; charge per tick = power / 60 Wh |
| Robot/station `price`, battery `replacementCostEur` | EUR |
| `energyPriceEurPerKwh` | EUR/kWh |
| Battery `cycleLife` | Equivalent full discharge cycles |
| Legacy battery `averageBatteryLife` | Hours; kept as metadata, not used as cycle life |

### Charging and energy accounting

- Station power was converted from the old charge increments of 1 and 5 to 60 W and 300 W, which preserves the 1 Wh and 5 Wh added per tick. This is a compatibility conversion, not a hardware claim.
- Every occupied slot receives the full configured power; changing the slot count does not divide it. The existing queue-selection heuristic and charging timing are unchanged.
- Charged and discharged energy are accumulated from clamped battery-level changes. Empty batteries add no phantom discharge, and a nearly full battery accepts only its remaining capacity.
- Batteries start full, and that initial energy is not billed.
- Charging efficiency is 1. Grid overhead, charger idle consumption, and calendar aging are not modeled.

### Battery wear

For each robot:

```text
equivalentFullDischargeCycles = cumulativeActualDischargedWh / batteryCapacityWh
batteryWearEur = replacementCostEur * equivalentFullDischargeCycles / cycleLife
```

### Total cost of ownership

```text
robotAcquisitionEur   = sum(robot model price × count)
stationAcquisitionEur = sum(station purchase price)
energyEur             = sum(actualChargedWh) / 1000 * energyPriceEurPerKwh
batteryReplacementEur = sum(robot batteryWearEur)
TCO = robotAcquisitionEur + stationAcquisitionEur + energyEur + batteryReplacementEur
```

- Wear is fractional depreciation, so it accrues before any whole battery is replaced.
- To produce finite TCO results for plotting, specify the electricity tariff, battery replacement prices, and cycle lives. The exporter writes unavailable cost terms as empty fields.
- TCO excludes maintenance, staffing, financing, and non-battery replacements.

## State time and attack outcomes

### Robot states

Each robot contributes exactly one state count (one minute) per tick.

- Accounting uses the state reached during the update. A tick in which charging completes is counted as `CHARGING`, even if the robot switches to patrol for its next tick.
- Acquiring a charging slot counts as entering `CHARGING`; energy flows from the following update. This preserves the existing control flow.
- States: `PATROLLING`, `GOING_TO_PATROL`, `GOING_TO_CHARGE`, `WAITING_FOR_CHARGE`, `CHARGING`, `ERROR`.
- `WAITING_FOR_CHARGE` marks an unavailable charging slot or service, as distinct from travel.
- `ERROR` currently means battery exhaustion only. Configured hardware failure probabilities are not executed by the model, and no new failure process was introduced.

Every run checks that each robot's state counts equal the elapsed duration, so system state counts equal robot count × duration.

### System activity

```text
activityCoefficient = sum(robot PATROLLING minutes) / sum(robot non-PATROLLING minutes)
```

- It is a ratio of sums, not a mean of per-robot ratios, and it can exceed one.
- It is undefined when there is no non-patrol time.
- The summary retains the mean activity coefficient for analysis in the CSV.

### Attack outcomes

Ticks run at times `0` through `duration - 1`; the terminal boundary is time `duration`. At that boundary:

- active attacks that have expired, or have no configured duration, are marked missed;
- intercepted attacks stay intercepted, including durationless ones;
- unexpired active attacks stay unresolved and are excluded from capture statistics.

```text
captureCoefficient = intercepted / (intercepted + missed)
```

- With no resolved attacks, capture is undefined. Undefined values are empty CSV fields, never zero percent.
- Detection time is the delay from creation to interception, in minutes, among intercepted attacks. It is undefined if nothing was intercepted.
- A LiDAR scan covers the actual robot movement during the tick, extended by its sensor range. Attacks are generated before robot updates, so attacks active at the scan tick can be detected anywhere along that movement. Exact crossing time within a tick is not modeled; interception time remains the integer tick, and attacks already expired at that tick follow the existing expiration rule.
- `detection_fraction_generated` is intercepted/generated and differs from resolved-attack capture.
- Legacy `successRate` keeps intercepted/generated for existing APIs and exports. Placeholder response-time metrics are not in the experiment schema.

`PoissonAttack.lambda` is a Bernoulli probability in [0, 1] per one-minute tick, not a conventional Poisson rate. At most one attack is generated per tick, so the expected number over T ticks is T × lambda. No attack or patrol algorithm is replaced by this framework.

## Results and reproduction

### Output files

Each `outputs/<experimentId>/` directory contains:

| File | Content |
|---|---|
| `experiment_runs.csv` | One row per simulation: identifiers, seeds, model/count and resource configuration, physical parameters, outcomes, costs, state totals, config path and hash |
| `experiment_summary.csv` | One row per parameter combination: total and valid run counts, means, and population SDs for each metric |
| `experiment_robot_states.csv` | One row per robot per run: time in each state, battery throughput, equivalent discharge cycles, wear cost |
| `configs/<designId>/<pointId>/run-<index>.yaml` | Resolved scenario snapshots with robot/station models, cost settings, and the actual run seed |
| `experiment.yaml`, `runtime.txt`, `status.txt` | Plan, runtime and statistical assumptions, batch completion status (the plotting script rejects incomplete or failed batches) |
| `plots/` | Comparison PNGs after running the plotting CLI with its default output directory |

### Seeds

- `runSeed = simulation.seed + repetitionIndex`, using the point's effective YAML seed and a zero-based index.
- Points with the same master seed reuse the same seed at equal repetition indices.
- The simulator shares one random generator between behaviors, so equal seeds do **not** guarantee identical attack scenarios when configurations consume random numbers differently. Do not describe these runs as using aligned common random streams.

### Reproducing a run

```powershell
mvn javafx:run "-Djavafx.args=-r outputs/illustrative_reproducible/configs/tco_turtlebot/p0/run-1.yaml"
```

Snapshot loading from the filesystem uses the embedded model definitions. Keep the matching source revision or build with the results so you can rerun the snapshot with the same implementation.

### Statistics

- Aggregation uses per-run metrics, never pooled event counts or per-robot ratios.
- Undefined values are excluded separately for each metric's mean and SD. Total and valid run counts stay visible.
- SD is the population SD (divides by the number of defined observations), following the project's existing convention. One defined observation gives SD 0.
- SD error bars are not confidence intervals. The TCO figures show both capture and cost variation on their axes.

### Execution constraints

- The static world and random provider require sequential runs.
- World construction resets static robot, station, and perimeter state; IDs and random seeds reset at the start of each run.
- A small coordinate-scale floating-point tolerance in movement validation stops rounded positions from falsely exceeding the configured speed.

## Known limitations

The pipeline checks preserve current simulation behavior. These pre-existing issues still need separate model validation because they can affect physical interpretation:

- abandoned or exhausted robots remaining in charging queues;
- exact LiDAR distance checks after cell lookup;
- scans and movement that exceed available energy;
- charging-selection units and multi-slot waiting estimates;
- circular Async patrol direction and section allocation.

Exported state and energy totals alone cannot attribute a run's battery-exhaustion time to a specific cause.
