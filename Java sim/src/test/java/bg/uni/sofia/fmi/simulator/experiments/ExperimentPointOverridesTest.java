package bg.uni.sofia.fmi.simulator.experiments;

import bg.uni.sofia.fmi.simulator.config.ConfigLoader;
import bg.uni.sofia.fmi.simulator.domain.World;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.yaml.snakeyaml.error.YAMLException;

import java.nio.file.Files;
import java.util.List;

import static org.junit.Assert.*;

public class ExperimentPointOverridesTest {
    @Rule public TemporaryFolder folder = new TemporaryFolder();

    private static final String DEMO = "configs/scenarios/experiment_demo.yaml";
    private static final String BASELINE = """
            - id: baseline
              resourceScenario: base
            """;
    private static final String ASYNC = "patrol: { model: AsyncPatrol, deviationProbability: 0.1, "
            + "maxDeviationDuration: 10, encounterRearmPolicy: AFTER_OTHER_ENCOUNTER }\n";
    private static final String VULNERABILITY = "attackModel: { model: VulnerabilityAttack, duration: 80 }\n";

    @Test public void partialSectionsInheritFieldsAndListsReplaceIndependently() throws Exception {
        var plan = plan(DEMO, """
                - id: overlay
                  resourceScenario: variant
                  simulation: { energyPriceEurPerKwh: 0, chargeThreshold: 0 }
                  perimeter: { size: 250 }
                  robots: [{ model: turtlebot_pi, count: 1 }]
                  chargingStations: []
                  patrol: { model: AsyncPatrol, deviationProbability: 0 }
                  attackModel: { duration: 120 }
                """ + BASELINE);
        var runs = new ExperimentRunner().prepare(plan);
        var config = runs.get(0).configuration();
        assertEquals(720, config.getSimulation().getDuration());
        assertEquals(42L, config.getSimulation().getSeed().longValue());
        assertEquals(0.0, config.getSimulation().getEnergyPriceEurPerKwh(), 0);
        assertEquals(0.0, config.getSimulation().getChargeThreshold(), 0);
        assertEquals(250, config.getPerimeter().getSize());
        assertEquals("LINEAR", config.getPerimeter().getType());
        assertEquals(1, config.getRobots().size());
        assertEquals("turtlebot_pi", config.getRobots().get(0).getModel());
        assertEquals(1, config.getRobots().get(0).getCount());
        assertTrue(config.getChargingStations().isEmpty());
        assertEquals("AsyncPatrol", config.getPatrolModel().getModel());
        assertEquals(0.0, config.getPatrolModel().getDeviationProbability(), 0);
        assertEquals(10, config.getPatrolModel().getMaxDeviationDuration());
        assertEquals("PoissonAttack", config.getAttackModel().getModel());
        assertEquals(0.3, config.getAttackModel().getLambda(), 0);
        assertEquals(Integer.valueOf(120), config.getAttackModel().getDuration());

        var inherited = runs.get(2).configuration();
        var base = new ConfigLoader().load(DEMO);
        assertEquals(ConfigLoader.toYaml(base.getSimulation()), ConfigLoader.toYaml(inherited.getSimulation()));
        assertEquals(ConfigLoader.toYaml(base.getPerimeter()), ConfigLoader.toYaml(inherited.getPerimeter()));
        assertEquals(ConfigLoader.toYaml(base.getRobots()), ConfigLoader.toYaml(inherited.getRobots()));
        assertEquals(ConfigLoader.toYaml(base.getChargingStations()), ConfigLoader.toYaml(inherited.getChargingStations()));
        assertEquals(ConfigLoader.toYaml(base.getPatrolModel()), ConfigLoader.toYaml(inherited.getPatrolModel()));
        assertEquals(ConfigLoader.toYaml(base.getAttackModel()), ConfigLoader.toYaml(inherited.getAttackModel()));
    }

    @Test public void newModelsUseTheSameDefaultsAndFieldsAsStandaloneYaml() throws Exception {
        String patrol = "patrol: { model: EncounterPatrol }\n";
        String attack = "attackModel: { model: PoissonAttack, lambda: 0 }\n";
        var standalone = new ConfigLoader().load(scenario(patrol + attack));
        var plan = plan(scenario(ASYNC + VULNERABILITY), """
                - id: switch_models
                  resourceScenario: base
                  patrol: { model: EncounterPatrol }
                  attackModel: { model: PoissonAttack, lambda: 0 }
                """);
        var config = new ExperimentRunner().prepare(plan).get(0).configuration();
        assertEquals(ConfigLoader.toYaml(standalone.getPatrolModel()), ConfigLoader.toYaml(config.getPatrolModel()));
        assertEquals(ConfigLoader.toYaml(standalone.getAttackModel()), ConfigLoader.toYaml(config.getAttackModel()));
    }

    @Test public void requiredPoissonLambdaAndNestedTypesAreValidated() throws Exception {
        String modelOnly = "attackModel: { model: PoissonAttack }\n";
        var standalone = assertThrows(IllegalArgumentException.class,
                () -> new ConfigLoader().load(scenario(ASYNC + modelOnly)));
        var plan = plan(scenario(ASYNC + VULNERABILITY), BASELINE + "  " + modelOnly);
        var runner = new ExperimentRunner();
        var missingLambda = assertThrows(IllegalArgumentException.class, () -> runner.prepare(plan));
        assertEquals(standalone.getMessage(), missingLambda.getMessage());
        assertTrue(missingLambda.getMessage().contains("lambda"));

        for (String malformed : List.of("patrol: { encounterRearmPolicy: UNKNOWN }",
                "simulation: { duration: abc }", "perimeter: { unexpected: 5 }")) {
            var malformedPlan = plan(DEMO, BASELINE + "  " + malformed + "\n");
            assertThrows(YAMLException.class, () -> runner.prepare(malformedPlan));
        }
    }

    @Test public void formerExperimentKeysFailDuringYamlLoading() throws Exception {
        var tariff = assertThrows(YAMLException.class,
                () -> read("energyPriceEurPerKwh: 0.30\n" + experimentYaml(DEMO, BASELINE)));
        assertTrue(tariff.getMessage().contains("Unable to find property 'energyPriceEurPerKwh'"));
        var probability = assertThrows(YAMLException.class,
                () -> plan(DEMO, BASELINE + "  attackProbability: 0.3\n"));
        assertTrue(probability.getMessage().contains("Unable to find property 'attackProbability'"));
    }

    @Test public void repetitionsPairByEffectiveMasterSeedAndCheckOverflow() throws Exception {
        var runner = new ExperimentRunner();
        var plan = plan(DEMO, BASELINE + """
                - id: inherited
                  resourceScenario: other
                  simulation: { duration: 15 }
                - id: zero_seed
                  resourceScenario: other
                  simulation: { seed: 0 }
                """);
        var runs = runner.prepare(plan);
        assertEquals(List.of(42L, 42L, 42L, 42L, 0L, 0L),
                runs.stream().map(ExperimentRunner.PreparedRun::masterSeed).toList());
        assertEquals(List.of(42L, 43L, 42L, 43L, 0L, 1L),
                runs.stream().map(ExperimentRunner.PreparedRun::seed).toList());
        for (var run : runs) {
            assertEquals(run.seed(), run.configuration().getSimulation().getSeed().longValue());
        }
        var overflow = plan(DEMO, BASELINE + "  simulation: { seed: 9223372036854775807 }\n");
        assertThrows(ArithmeticException.class, () -> runner.prepare(overflow));
    }

    @Test public void invalidLaterPointFailsBeforeOutputOrSimulation() throws Exception {
        var plan = plan(DEMO, BASELINE + """
                - id: invalid_tariff
                  resourceScenario: base
                  simulation: { energyPriceEurPerKwh: -0.1 }
                """);
        var before = World.getPerimeter();
        var root = folder.getRoot().toPath();
        var failure = assertThrows(IllegalArgumentException.class, () -> new ExperimentRunner().runBatch(plan, root));
        assertTrue(failure.getMessage().contains("energy tariff"));
        assertSame(before, World.getPerimeter());
        assertFalse(Files.exists(root.resolve(plan.getExperimentId())));
    }

    @Test public void shippedExperimentsKeepTheirEffectiveTariffsAndAttackSweeps() {
        for (String name : List.of("illustrative", "illustrative2")) {
            var plan = ConfigLoader.read("configs/experiments/" + name + ".yaml", ExperimentConfig.class);
            var base = new ConfigLoader().load(plan.getBaseConfig());
            var runs = new ExperimentRunner().prepare(plan);
            assertEquals(name, 90, runs.size());
            for (var run : runs) {
                var config = run.configuration();
                double lambda = run.type() != ExperimentConfig.Type.ATTACK_DENSITY ? 0.3 : switch (run.pointId()) {
                    case "p0" -> 0.1;
                    case "p1" -> 0.3;
                    case "p2" -> 0.6;
                    default -> throw new AssertionError(run.pointId());
                };
                assertEquals(name, 0.25, config.getSimulation().getEnergyPriceEurPerKwh(), 0);
                assertEquals(name, lambda, config.getAttackModel().getLambda(), 0);
                assertEquals(base.getAttackModel().getDuration(), config.getAttackModel().getDuration());
                assertEquals("PoissonAttack", config.getAttackModel().getModel());
                assertEquals(ConfigLoader.toYaml(base.getPatrolModel()), ConfigLoader.toYaml(config.getPatrolModel()));
                assertEquals(ConfigLoader.toYaml(base.getPerimeter()), ConfigLoader.toYaml(config.getPerimeter()));
                config.getSimulation().setSeed(run.masterSeed());
                assertEquals(ConfigLoader.toYaml(base.getSimulation()), ConfigLoader.toYaml(config.getSimulation()));
                var point = plan.getDesigns().stream().filter(d -> d.getId().equals(run.designId())).findFirst().orElseThrow()
                        .getPoints().stream().filter(p -> p.getId().equals(run.pointId())).findFirst().orElseThrow();
                assertEquals(ConfigLoader.toYaml(point.getRobots()), ConfigLoader.toYaml(config.getRobots()));
                assertEquals(ConfigLoader.toYaml(point.getChargingStations()), ConfigLoader.toYaml(config.getChargingStations()));
            }
        }
    }

    @Test public void migratingATariffAffectsOnlyTheDesignatedExperimentOnASharedBase() throws Exception {
        var runner = new ExperimentRunner();
        var migrated = plan(DEMO, BASELINE + "  simulation: { energyPriceEurPerKwh: 0.30 }\n");
        var other = plan(DEMO, BASELINE);
        other.setExperimentId("other");
        assertEquals(0.30, runner.prepare(migrated).get(0).configuration().getSimulation().getEnergyPriceEurPerKwh(), 0);
        assertEquals(0.25, runner.prepare(other).get(0).configuration().getSimulation().getEnergyPriceEurPerKwh(), 0);
    }

    private String scenario(String strategies) throws Exception {
        var path = folder.newFile().toPath();
        Files.writeString(path, """
                simulation: { duration: 100, seed: 42, chargeThreshold: 5 }
                perimeter: { size: 200, type: LINEAR }
                robots: [{ model: turtlebot_demo, count: 1 }]
                """ + strategies);
        return path.toString();
    }

    private ExperimentConfig plan(String base, String points) throws Exception {
        return read(experimentYaml(base, points));
    }

    private ExperimentConfig read(String yaml) throws Exception {
        var path = folder.newFile().toPath();
        Files.writeString(path, yaml);
        return ConfigLoader.read(path.toString(), ExperimentConfig.class);
    }

    private static String experimentYaml(String base, String points) {
        return """
                experimentId: overrides
                baseConfig: '%s'
                repetitions: 2
                designs:
                  - id: ground
                    type: TCO
                    system: TURTLEBOT
                    points:
                """.formatted(base.replace("'", "''")) + points.indent(6);
    }
}
