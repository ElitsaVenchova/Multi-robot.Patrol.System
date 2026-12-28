package bg.uni.sofia.fmi.simulator.config;

import bg.uni.sofia.fmi.simulator.domain.Battery;
import bg.uni.sofia.fmi.simulator.domain.enums.PerimeterType;
import bg.uni.sofia.fmi.simulator.util.ValidationUtils;

// Клас за валидация на конфигурацията спрямо очакваната структура и изисквания
// [TODO] да се обновят накрая
public class SchemaValidator {
    public static void validate(SimulationConfig config) {

        ValidationUtils.checkNotNull(config, "Config");
        ValidationUtils.checkNotNull(config.getSimulation(), "simulation section");
        ValidationUtils.checkPositive(config.getSimulation().getDuration(), "Simulation duration");

        ValidationUtils.checkNotNull(config.getRobots(), "Robots");
        if (config.getRobots().isEmpty()) {
            throw new IllegalArgumentException("At least one robot must be defined");
        }

        ValidationUtils.checkNotNull(config.getPatrol(), "Patrol model");
        ValidationUtils.checkNotNull(config.getAttackModel(), "Attack model");
        ValidationUtils.checkNotNull(config.getPatrol().getEncounterRearmPolicy(), "Encounter rearm policy");
        ValidationUtils.checkNotNull(config.getPerimeter(), "Perimeter");
        ValidationUtils.checkPositive(config.getPerimeter().getSize(), "Perimeter length");
        PerimeterType.valueOf(config.getPerimeter().getType().toUpperCase(java.util.Locale.ROOT));
        ValidationUtils.checkNotNull(config.getSimulation().getSeed(), "simulation.seed");
        ValidationUtils.checkNonNegative(config.getSimulation().getChargeThreshold(), "chargeThreshold Wh");
        Double tariff = config.getSimulation().getEnergyPriceEurPerKwh();
        if (tariff != null) ValidationUtils.checkNonNegative(tariff, "energy tariff EUR/kWh");
        for (RobotConfig robot : config.getRobots()) {
            ValidationUtils.checkNotNull(robot.getModel(), "Robot model");
            ValidationUtils.checkPositive(robot.getCount(), "Robot count");
        }
        if (config.getChargingStations() == null) config.setChargingStations(new java.util.ArrayList<>());
        for (ChargingStationConfig station : config.getChargingStations()) {
            ValidationUtils.checkNotNull(station.getModel(), "Station model");
            ValidationUtils.checkRange(station.getX(), 0, config.getPerimeter().getSize(), "Station x");
            if (!Double.isFinite(station.getY()))
                throw new IllegalArgumentException("Invalid station model/position");
        }
        if ("PoissonAttack".equals(config.getAttackModel().getModel())) {
            Double probability = ValidationUtils.checkNotNull(config.getAttackModel().getLambda(), "PoissonAttack lambda");
            ValidationUtils.checkProbability(probability, "PoissonAttack lambda");
        }
        Integer duration = config.getAttackModel().getDuration();
        if (duration != null) ValidationUtils.checkNonNegative(duration, "Attack duration");
        ValidationUtils.checkProbability(config.getPatrol().getDeviationProbability(), "deviation probability");
        if (config.getPatrol().getDeviationProbability() > 0
                && config.getPatrol().getMaxDeviationDuration() <= 0)
            throw new IllegalArgumentException("Invalid patrol deviation parameters");
    }

    public static void validateRobotModel(RobotModelConfig model) {
        ValidationUtils.checkPositive(model.getMaxSpeed(), "speed m/min");
        ValidationUtils.checkNonNegative(model.getPrice(), "robot price EUR");
        ValidationUtils.checkNonNegative(model.getBatteryConsumptionRate(), "movement Wh/m");
        ValidationUtils.checkNonNegative(model.getBaselineConsumptionWhPerMinute(), "baseline Wh/min");
        ValidationUtils.checkNotNull(model.getBattery(), "Battery");
        ValidationUtils.checkNotNull(model.getLidar(), "Lidar");
        ValidationUtils.checkNotNull(model.getCommunicationModule(), "Communication module");
        ValidationUtils.checkPositive(model.getBattery().getBatteryCapacity(), "battery capacity Wh");
        ValidationUtils.checkNonNegative(model.getLidar().getLidarRange(), "LiDAR range m");
        ValidationUtils.checkNonNegative(model.getLidar().getLidarBatteryConsumptionRate(), "LiDAR Wh/scan");
        new Battery(model.getBattery().getBatteryCapacity(), model.getBattery().getAverageBatteryLife(),
                model.getBattery().getCycleLife(), model.getBattery().getReplacementCostEur());
    }
    public static void validateStationModel(ChargingStationModelConfig model) {
        ValidationUtils.checkPositive(model.getSlots(), "Station slots");
        ValidationUtils.checkPositive(model.getPower(), "charging power W per slot");
        ValidationUtils.checkNonNegative(model.getPrice(), "station price EUR");
    }
}
