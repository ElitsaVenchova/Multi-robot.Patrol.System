package bg.uni.sofia.fmi.simulator.domain;

import bg.uni.sofia.fmi.simulator.domain.enums.BotState;

import java.util.Collections;
import java.util.EnumMap;
import java.util.Map;

/** Събира статистика по време на симулацията, отделно от работното състояние на домейна. */
public class SimulationStats {
    private final EnumMap<BotState, Long> stateTicks = new EnumMap<>(BotState.class);
    private double chargedWh;
    private double dischargedWh;

    public void recordStateTick(BotState state) {
        stateTicks.merge(state, 1L, Long::sum);
    }

    public void addChargedWh(double amountWh) {
        chargedWh += amountWh;
    }

    public void addDischargedWh(double amountWh) {
        dischargedWh += amountWh;
    }

    public Map<BotState, Long> getStateTicks() {
        return Collections.unmodifiableMap(stateTicks);
    }

    public double getChargedWh() {
        return chargedWh;
    }

    public double getDischargedWh() {
        return dischargedWh;
    }
}
