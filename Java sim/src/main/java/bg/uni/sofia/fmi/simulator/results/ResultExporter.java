package bg.uni.sofia.fmi.simulator.results;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.*;
import java.util.stream.Collectors;

import bg.uni.sofia.fmi.simulator.config.*;
import bg.uni.sofia.fmi.simulator.domain.enums.BotState;
import bg.uni.sofia.fmi.simulator.experiments.ExperimentRunner;
import bg.uni.sofia.fmi.simulator.util.FileUtils;

// This class will handle exporting the results to a CSV file
// It will create a file "simulation_results.csv" in the "outputs" directory
public class ResultExporter {
    private static final String OUTPUT_DIR = "outputs/";
    private static final String FILE_NAME = "simulation_results.csv";

    public void export(SimulationMetrics metrics) {
        FileUtils.ensureDirectoryExists(OUTPUT_DIR);

        File file = new File(OUTPUT_DIR + FILE_NAME);
        boolean fileExists = file.exists();
        try (FileWriter writer = new FileWriter(file, true)) {
            // Write header only once
            if (!fileExists) {
                writer.append("total_attacks,intercepted,missed,success_rate,avg_detection_time\n");
            }
            // Write data row
            writer.append(String.valueOf(metrics.getTotalAttacks())).append(",");
            writer.append(String.valueOf(metrics.getInterceptedAttacks())).append(",");
            writer.append(String.valueOf(metrics.getMissedAttacks())).append(",");
            writer.append(String.valueOf(metrics.getSuccessRate())).append(",");
            writer.append(String.valueOf(metrics.getAverageDetectionTime())).append("\n");
        } catch (IOException e) {
            throw new RuntimeException("Error writing results file", e);
        }
    }

    /** Отделните пакетни файлове никога не добавят данни към съществуващия CSV файл,
     предназначени за еднократно изпълнение. */
    public static final class ExperimentOutput implements AutoCloseable {
        private final Path directory;
        private final BufferedWriter runs, robots;
        private boolean finished;
        private boolean runHeader, robotHeader;
        /** Package-private seam for deterministic I/O-failure tests. */
        @FunctionalInterface interface WriterOpener {
            BufferedWriter open(Path path) throws IOException;
        }
        public ExperimentOutput(Path directory, Object plan) throws IOException {
            this(directory, plan, Files::newBufferedWriter);
        }
        ExperimentOutput(Path directory, Object plan, WriterOpener opener) throws IOException {
            this.directory = directory;
            Files.createDirectories(directory.getParent());
            Files.createDirectory(directory); // Refuse to overwrite, including incomplete batches.
            BufferedWriter openedRuns = null;
            try {
                Files.writeString(directory.resolve("experiment.yaml"), ConfigLoader.toYaml(plan));
                Files.writeString(directory.resolve("status.txt"), "RUNNING\n");
                Files.writeString(directory.resolve("runtime.txt"), "java=" + System.getProperty("java.version")
                        + "\nschema=1\ntick_minutes=1\ncharging_efficiency=1\nstatistic=per_run_population_standard_deviation\n"
                        + "seed_design=shared_seed_not_aligned_random_streams\n");
                openedRuns = opener.open(directory.resolve("experiment_runs.csv"));
                robots = opener.open(directory.resolve("experiment_robot_states.csv"));
                runs = openedRuns;
            } catch (IOException | RuntimeException | Error failure) {
                if (openedRuns != null) {
                    try { openedRuns.close(); }
                    catch (IOException | RuntimeException | Error cleanup) {
                        if (cleanup != failure) failure.addSuppressed(cleanup);
                    }
                }
                recordFailure(failure);
                throw failure;
            }
        }

        //Записва информацията за изпълнението: config, реален contex и състояния на роботите
        public void write(ExperimentRunner.CompletedRun result) throws IOException {
            ExperimentRunner.PreparedRun c = result.context();
            //Записване конфигурацията на изпълението(repetition) за всяка точка (pointId) в папки по designId.
            String relative = "configs/" + c.designId() + "/" + c.pointId() + "/run-" + c.repetition() + ".yaml";
            Path path = directory.resolve(relative);
            Files.createDirectories(path.getParent());
            Files.writeString(path, c.configurationYaml());
            //Записва реалния контекст на изпълнението като ред в experiment_runs.csv
            Map<String, Object> row = context(c);
            row.put("run_index", c.repetition());
            row.put("seed", c.seed());
            row.put("configuration_path", relative);
            row.put("configuration_sha256", sha256(c.configurationYaml()));
            row.putAll(MetricsAggregator.experimentValues(result.metrics()));
            if (!runHeader) {//Задава заглавието нa csv файла еднократно (с попълване на флаг runHeader)
                csv(runs, row.keySet());
                runHeader = true;
            }
            csv(runs, row.values());
            runs.flush();
            //Записване на experiment_robot_states
            SimulationConfig config = c.configuration();
            List<String> modelNames = new ArrayList<>();
            for (RobotConfig r : config.getRobots()) {//Модела на бота от конфигурацията, за да после се запишев csv-то
                for (int i = 0; i < r.getCount(); i++) {
                    modelNames.add(r.getModel());
                }
            }
            int index = 0;
            for (RobotMetrics robot : result.metrics().getRobots()) {
                Map<String, Object> robotRow = new LinkedHashMap<>();
                robotRow.put("experiment_id", c.experimentId());
                robotRow.put("design_id", c.designId());
                robotRow.put("point_id", c.pointId());
                robotRow.put("run_index", c.repetition());
                robotRow.put("seed", c.seed());
                robotRow.put("robot_id", robot.id());
                robotRow.put("robot_name", robot.name());
                robotRow.put("robot_type", robot.type());
                robotRow.put("robot_model", modelNames.get(index++));
                for (BotState state : BotState.values()) {
                    robotRow.put(state.name().toLowerCase(Locale.ROOT) + "_min", robot.stateMinutes().getOrDefault(state, 0L));
                }
                robotRow.put("total_min", robot.totalMinutes());
                robotRow.put("charged_wh", robot.chargedWh());
                robotRow.put("discharged_wh", robot.dischargedWh());
                robotRow.put("equivalent_discharge_cycles", robot.equivalentDischargeCycles());
                robotRow.put("battery_wear_eur", robot.batteryWearEur());
                if (!robotHeader) {//Задава заглавието нa csv файла еднократно (с попълване на флаг robotHeader)
                    csv(robots, robotRow.keySet());
                    robotHeader = true;
                }
                csv(robots, robotRow.values());
            }
            robots.flush();
        }
        //Записване агрегираните резулатите от изпълнението на експеримента в csv файла experiment_summary.csv
        public void finish(List<MetricsAggregator.ExperimentSummary> summaries) throws IOException {
            try (BufferedWriter writer = Files.newBufferedWriter(directory.resolve("experiment_summary.csv"))) {
                boolean header = false;
                for (MetricsAggregator.ExperimentSummary summary : summaries) {
                    LinkedHashMap<String, Object> row = context(summary.context());
                    row.put("runs", summary.runs());
                    for (Map.Entry<String, MetricsAggregator.Statistic> item : summary.statistics().entrySet()) {
                        row.put("valid_" + item.getKey() + "_runs", item.getValue().count());
                        row.put("mean_" + item.getKey(), item.getValue().mean());
                        row.put("std_" + item.getKey(), item.getValue().std());
                    }
                    if (!header) {//Задава заглавието нa csv файла еднократно (с попълване на флаг header)
                        csv(writer, row.keySet());
                        header = true;
                    }
                    csv(writer, row.values());
                }
            }
            finished = true;
        }

        //Зареждане в Map на контекста на подготвено изпълнение
        private static LinkedHashMap<String, Object> context(ExperimentRunner.PreparedRun r) {
            SimulationConfig config = r.configuration();
            LinkedHashMap<String, Object> row = new LinkedHashMap<>();
            row.put("schema_version", 1);
            row.put("experiment_id", r.experimentId());
            row.put("design_id", r.designId());
            row.put("experiment_type", r.type());
            row.put("system_type", r.system());
            row.put("point_id", r.pointId());
            row.put("resource_scenario", r.resourceScenario());
            row.put("master_seed", r.masterSeed());
            row.put("patrol_strategy", config.getPatrolModel().getModel());
            row.put("patrol_deviation_probability", config.getPatrolModel().getDeviationProbability());
            row.put("patrol_max_deviation_duration_min", config.getPatrolModel().getMaxDeviationDuration());
            row.put("encounter_rearm_policy", config.getPatrolModel().getEncounterRearmPolicy());
            row.put("charge_threshold_wh", config.getSimulation().getChargeThreshold());
            row.put("robot_configuration", config.getRobots().stream().map(b ->
                    b.getModel() + ":" + b.getCount()).collect(Collectors.joining(";")));
            row.put("station_configuration", config.getChargingStations().stream().map(s ->
                    s.getModel() + "@" + s.getX() + ":" + s.getY()).collect(Collectors.joining(";")));
            row.put("battery_configuration", config.getRobots().stream().map(b -> {
                RobotModelConfig.BatteryConfig battery = config.getRobotModels().get(b.getModel()).getBattery();
                return b.getModel() + ":capacityWh=" + battery.getBatteryCapacity() + ":cycleLife=" + battery.getCycleLife()
                        + ":replacementEur=" + battery.getReplacementCostEur();
            }).collect(Collectors.joining(";")));
            row.put("station_model_configuration", config.getChargingStations().stream().map(s -> {
                ChargingStationModelConfig model = config.getStationModels().get(s.getModel());
                return s.getModel() + ":slots=" +model.getSlots() + ":powerWPerSlot=" + model.getPower() +
                        ":priceEur=" + model.getPrice();
            }).collect(Collectors.joining(";")));
            row.put("robot_count", config.getRobots().stream().mapToInt(RobotConfig::getCount).sum());
            row.put("patrol_density_robots_per_m",
                    config.getRobots().stream().mapToInt(RobotConfig::getCount).sum() / (double) config.getPerimeter().getSize());
            row.put("attack_model", config.getAttackModel().getModel());
            row.put("attack_probability_per_tick", config.getAttackModel().getLambda());
            row.put("attack_duration_min", config.getAttackModel().getDuration());
            row.put("duration_min", config.getSimulation().getDuration());
            row.put("perimeter_length_m", config.getPerimeter().getSize());
            row.put("perimeter_type", config.getPerimeter().getType());
            row.put("energy_price_eur_per_kwh", config.getSimulation().getEnergyPriceEurPerKwh());
            row.put("cost_model", "acquisition_charged_energy_discharge_cycle_wear_v1");
            row.put("capture_definition", "intercepted_over_resolved");
            return row;
        }
        public static String sha256(String value) {
            try {
                return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256")
                        .digest(value.getBytes(StandardCharsets.UTF_8)));
            } catch (NoSuchAlgorithmException e) {
                throw new IllegalStateException(e);
            }
        }
        /** RFC 4180 quoting; undefined floating-point values are empty fields. */
        private static void csv(Writer writer, Collection<?> fields) throws IOException {
            List<String> values = new ArrayList<>();
            for (Object field : fields) {
                String text = field == null || (field instanceof Double && !Double.isFinite((Double) field)) ? "" : field.toString();
                values.add("\"" + text.replace("\"", "\"\"") + "\"");
            }
            writer.write(String.join(",", values) + "\n");
        }
        @Override public void close() throws IOException {
            try {
                Files.writeString(directory.resolve("status.txt"), finished ? "COMPLETE\n" : "FAILED\n");
            } catch (IOException | RuntimeException | Error failure) {
                recordFailure(failure);
                throw failure;
            }
        }
        private void recordFailure(Throwable failure) {
            finished = false; // A later cleanup call must not publish a failed batch as complete.
            try {
                Files.writeString(directory.resolve("status.txt"), "FAILED\n");
            }
            catch (IOException | RuntimeException | Error statusFailure) {
                if (statusFailure != failure) failure.addSuppressed(statusFailure);
            }
        }
    }
}
