package bg.uni.sofia.fmi.simulator.results;

import bg.uni.sofia.fmi.simulator.domain.enums.BotState;
import java.util.Map;

/** One-minute state counts and physical battery throughput for one robot. */
public record RobotMetrics(long id, String name, String type, Map<BotState, Long> stateMinutes,
        double chargedWh, double dischargedWh, double equivalentDischargeCycles, double batteryWearEur) {
    //Копира прекараните минути във всяко от състоянията
    public RobotMetrics { stateMinutes = Map.copyOf(stateMinutes); }
    //Време на патрулиране
    public long patrolMinutes() { return stateMinutes.getOrDefault(BotState.PATROLLING, 0L); }
    //Общо време на действие на патрола
    public long totalMinutes() { return stateMinutes.values().stream().mapToLong(Long::longValue).sum(); }
    //Време в определено състояние
    public long getStateMinutes(BotState state) { return stateMinutes.getOrDefault(state, 0L); }
}
