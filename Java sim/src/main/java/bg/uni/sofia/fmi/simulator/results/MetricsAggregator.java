package bg.uni.sofia.fmi.simulator.results;

import bg.uni.sofia.fmi.simulator.config.ConfigLoader;
import bg.uni.sofia.fmi.simulator.config.SimulationConfig;
import bg.uni.sofia.fmi.simulator.domain.enums.BotState;
import bg.uni.sofia.fmi.simulator.experiments.ExperimentRunner;

import java.util.*;

//Агрегира резултатите от експериментите.
public class MetricsAggregator {
    public record Statistic(int count, double mean, double std) { }
    public record ExperimentSummary(ExperimentRunner.PreparedRun context,
                                    int runs, Map<String, Statistic> statistics) { }

    //Статистиките за една метрика за едно изпълнение. Пресмята count, mean и std,
    //което послед се записва като <metricName, Statistic>.
    //Също премахва бекрайните/недефинираните стойности.
    public static Statistic statistic(List<Double> values) {
        double[] finite = values.stream().mapToDouble(Double::doubleValue).filter(Double::isFinite).toArray();
        if (finite.length == 0) return new Statistic(0, Double.NaN, Double.NaN);
        double mean = Arrays.stream(finite).average().orElseThrow();
        double variance = Arrays.stream(finite).map(v -> (v - mean) * (v - mean)).average().orElseThrow();
        return new Statistic(finite.length, mean, Math.sqrt(variance));
    }

    //Създава map метриките от изпълнението на една симулация.
    public static Map<String, Double> experimentValues(SimulationMetrics m) {
        Map<String, Double> v = new LinkedHashMap<>();
        v.put("capture_coefficient", m.getCaptureCoefficient());
        v.put("activity_coefficient", m.getActivityCoefficient());
        v.put("detection_fraction_generated", m.getTotalAttacks() == 0 ? Double.NaN :
                (double) m.getInterceptedAttacks() / m.getTotalAttacks());
        v.put("detection_time_min", m.getAverageDetectionTime());
        v.put("generated_attacks", (double) m.getTotalAttacks());
        v.put("intercepted_attacks", (double) m.getInterceptedAttacks());
        v.put("missed_attacks", (double) m.getMissedAttacks());
        v.put("active_attacks", (double) m.getActiveAttacks());
        v.put("resolved_attacks", (double) m.getInterceptedAttacks() + m.getMissedAttacks());
        v.put("robot_acquisition_eur", m.getRobotAcquisitionCost());
        v.put("station_acquisition_eur", m.getStationAcquisitionCost());
        v.put("energy_eur", m.getEnergyCost());
        v.put("battery_replacement_eur", m.getBatteryReplacementCost());
        v.put("tco_eur", m.getTco());
        v.put("charged_wh", m.getRobots().stream().mapToDouble(RobotMetrics::chargedWh).sum());
        v.put("discharged_wh", m.getRobots().stream().mapToDouble(RobotMetrics::dischargedWh).sum());
        v.put("equivalent_discharge_cycles", m.getRobots().stream().mapToDouble(RobotMetrics::equivalentDischargeCycles).sum());
        //За всяко състояние на робота колко минути е прекарал в него
        for (BotState state : BotState.values())
            v.put(state.name().toLowerCase(Locale.ROOT) + "_min", (double) m.getRobots().stream()
                    .mapToLong(r -> r.stateMinutes().getOrDefault(state, 0L)).sum());
        return v;
    }

    //Агрегира експерименти по експеримент, дизайн, тип, система, точка и ресурсен сценарий
    public List<ExperimentSummary> aggregateExperiments(List<ExperimentRunner.CompletedRun> runs) {
        Map<String, List<ExperimentRunner.CompletedRun>> groups = new LinkedHashMap<>();
        for (ExperimentRunner.CompletedRun run : runs) {
            ExperimentRunner.PreparedRun c = run.context();
            SimulationConfig config = c.configuration();
            //Задава се 0, за да се избегне разлика при различни изпълнения на симуляцията за целите на агрегирането.
            config.getSimulation().setSeed(0L);
            //Създава се ключ, който съдържа информация за експеримента, дизайн, тип, система, точка и ресурсен сценарий
            // и самата конфигурация на симуляцията, за да групира съвместно същите експерименти.
            String key = List.of(c.experimentId(), c.designId(), c.type(), c.system(), c.pointId(), c.resourceScenario())
                    + ConfigLoader.toYaml(config);
            groups.computeIfAbsent(key, k -> new ArrayList<>()).add(run);
        }
        List<ExperimentSummary> summaries = new ArrayList<>();
        //Итериране по групите от експерименти
        for (List<ExperimentRunner.CompletedRun> group : groups.values()) {
            Map<String, Statistic> stats = new LinkedHashMap<>();
            //За всяка група се взимат метриките от експеримента като map (experimentValues) в списък
            List<Map<String, Double>> values = group.stream().map(r -> experimentValues(r.metrics())).toList();
            //Итерира по имета на метриките върнати от experimentValues и за всяка създава статистика (средно, стандартно отклонение и размер)
            for (String name : values.get(0).keySet()){
                stats.put(name, statistic(values.stream().map(v -> v.get(name)).toList()));
            }
            //Добавя обощената информация от групираните експертиметни
            summaries.add(new ExperimentSummary(group.get(0).context(), group.size(), Collections.unmodifiableMap(stats)));
        }
        return List.copyOf(summaries);
    }
}