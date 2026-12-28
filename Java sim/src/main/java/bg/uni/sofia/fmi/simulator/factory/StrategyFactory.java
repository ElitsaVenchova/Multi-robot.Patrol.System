package bg.uni.sofia.fmi.simulator.factory;

import bg.uni.sofia.fmi.simulator.config.AttackConfig;
import bg.uni.sofia.fmi.simulator.config.PatrolConfig;
import bg.uni.sofia.fmi.simulator.strategy.attack.LoadModel;
import bg.uni.sofia.fmi.simulator.strategy.attack.PoissonAttack;
import bg.uni.sofia.fmi.simulator.strategy.attack.VulnerabilityAttack;
import bg.uni.sofia.fmi.simulator.strategy.patrol.*;
import bg.uni.sofia.fmi.simulator.util.ValidationUtils;

// Фабрика за създаване на стратегии за патрулиране и генериране на атаки от конфигурацията
public class StrategyFactory {

    // Създаване на модел за патрулиране от конфигурацията. 
    // В зависимост от зададения тип, се създава съответната стратегия.
    public static PatrolModel createPatrol(PatrolConfig config) {
        ValidationUtils.checkNotNull(config, "Patrol config");
        ValidationUtils.checkNotNull(config.getModel(), "Patrol model");
        // В зависимост от зададения тип, се създава съответната стратегия. 
        // Ако типът е невалиден, се хвърля грешка.
        return switch (config.getModel()) {
            case "PhasePatrol" -> new PhasePatrol(config);
            case "CounterPhasePatrol" -> new CounterPhasePatrol(config);
            case "AsyncPatrol" -> new AsyncPatrol(config);
            case "EncounterPatrol" -> new EncounterPatrol(config);
            case "RingPatrol" -> new RingPatrol(config);
            default -> throw new IllegalArgumentException(
                    "Unknown patrol model: " + config.getModel());
        };
    }

    // Създаване на модел за генериране на атаки от конфигурацията.
    // В зависимост от зададения тип, се създава съответната стратегия.
    public static LoadModel createAttack(AttackConfig config) {
        ValidationUtils.checkNotNull(config, "Attack config");
        ValidationUtils.checkNotNull(config.getModel(), "Attack model");
        // В зависимост от зададения тип, се създава съответната стратегия.
        // Ако типът е невалиден, се хвърля грешка.
        return switch (config.getModel()) {
            case "PoissonAttack" -> {
                ValidationUtils.checkNotNull(config.getLambda(), "PoissonAttack lambda");
                yield new PoissonAttack(config.getLambda(),
                        config.getDuration());
            }
            case "VulnerabilityAttack" -> new VulnerabilityAttack(config.getDuration());
            default -> throw new IllegalArgumentException("Unknown attack model: " + config.getModel());
        };
    }
}