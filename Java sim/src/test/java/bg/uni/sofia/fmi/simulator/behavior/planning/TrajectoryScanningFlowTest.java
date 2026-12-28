package bg.uni.sofia.fmi.simulator.behavior.planning;

import bg.uni.sofia.fmi.simulator.behavior.collisionAvoidance.ObstacleAvoidance;
import bg.uni.sofia.fmi.simulator.behavior.energyManagment.EnergyManager;
import bg.uni.sofia.fmi.simulator.behavior.navigation.Navigation;
import bg.uni.sofia.fmi.simulator.domain.Attack;
import bg.uni.sofia.fmi.simulator.domain.Battery;
import bg.uni.sofia.fmi.simulator.domain.Bot;
import bg.uni.sofia.fmi.simulator.domain.CommunicationModule;
import bg.uni.sofia.fmi.simulator.domain.Lidar;
import bg.uni.sofia.fmi.simulator.domain.Perimeter;
import bg.uni.sofia.fmi.simulator.domain.Position;
import bg.uni.sofia.fmi.simulator.domain.World;
import bg.uni.sofia.fmi.simulator.domain.enums.AttackStatus;
import bg.uni.sofia.fmi.simulator.domain.enums.BotState;
import bg.uni.sofia.fmi.simulator.domain.enums.PerimeterType;
import bg.uni.sofia.fmi.simulator.domain.enums.RobotType;
import bg.uni.sofia.fmi.simulator.strategy.patrol.Direction;
import bg.uni.sofia.fmi.simulator.strategy.patrol.PatrolModel;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

public class TrajectoryScanningFlowTest {
    @Test
    public void scansActualObstacleAdjustedMovementAndPreservesEnergyAccounting() {
        TestPatrol patrol = new TestPatrol(new Position(10), null);
        ObstacleAvoidance avoidance = new ObstacleAvoidance() {
            @Override
            public Position avoid(Bot bot, Position nextStep) {
                return new Position(4);
            }
        };
        Bot bot = createBot(new Perimeter(20, PerimeterType.LINEAR), patrol,
                new Position(0), 10, new Lidar(0, 3), 2, avoidance);
        Attack onPath = addAttack(3, 0);
        Attack outsidePath = addAttack(8, 0);

        bot.update(0);

        assertEquals(AttackStatus.INTERCEPTED, onPath.getStatus());
        assertEquals(AttackStatus.ACTIVE, outsidePath.getStatus());
        assertEquals(4, bot.getMovementThisTick().endX(), 0);
        assertEquals(4, bot.getMovementThisTick().distance(), 0);
        assertEquals(11.5, bot.getBattery().getDischargedWh(), 1e-12);
    }

    @Test
    public void scansMultipleRevolutionsUsingActualDirectedDistance() {
        TestPatrol patrol = new TestPatrol(new Position(300), Direction.RIGHT);
        Bot bot = createBot(new Perimeter(200, PerimeterType.CIRCULAR), patrol,
                new Position(0), 300, new Lidar(9.2, 4), 1, new ObstacleAvoidance());
        Attack betweenEndpoints = addAttack(150, 0);

        bot.update(0);

        assertEquals(AttackStatus.INTERCEPTED, betweenEndpoints.getStatus());
        assertEquals(0, bot.getMovementThisTick().startX(), 0);
        assertEquals(100, bot.getMovementThisTick().endX(), 0);
        assertEquals(300, bot.getMovementThisTick().distance(), 0);
        assertEquals(1, bot.getMovementThisTick().direction());
        assertEquals(304.5, bot.getBattery().getDischargedWh(), 1e-12);
    }

    @Test
    public void stationaryPatrolStillScansAndChargesSensorOnce() {
        TestPatrol patrol = new TestPatrol(null, null);
        Bot bot = createBot(new Perimeter(20, PerimeterType.LINEAR), patrol,
                new Position(5), 10, new Lidar(0, 3), 2, new ObstacleAvoidance());
        Attack atRobot = addAttack(5, 0);

        bot.update(0);

        assertEquals(AttackStatus.INTERCEPTED, atRobot.getStatus());
        assertNull(bot.getMovementThisTick());
        assertEquals(3.5, bot.getBattery().getDischargedWh(), 1e-12);
    }

    @Test
    public void trajectoryIsClearedBetweenTicks() {
        TestPatrol patrol = new TestPatrol(new Position(5), null);
        Bot bot = createBot(new Perimeter(20, PerimeterType.LINEAR), patrol,
                new Position(0), 10, new Lidar(0, 1), 1, new ObstacleAvoidance());
        Attack onFirstPath = addAttack(3, 0);

        bot.update(0);
        patrol.target = null;
        Attack atOldStart = addAttack(0, 1);
        bot.update(1);

        assertEquals(AttackStatus.INTERCEPTED, onFirstPath.getStatus());
        assertEquals(AttackStatus.ACTIVE, atOldStart.getStatus());
        assertNull(bot.getMovementThisTick());
        assertEquals(8, bot.getBattery().getDischargedWh(), 1e-12);
    }

    @Test
    public void sensorDoesNotScanAfterPatrolExecutionDisablesIt() {
        TestPatrol patrol = new TestPatrol(new Position(10), null);
        patrol.stateAfterExecute = BotState.GOING_TO_PATROL;
        Bot bot = createBot(new Perimeter(20, PerimeterType.LINEAR), patrol,
                new Position(0), 10, new Lidar(0, 3), 0, new ObstacleAvoidance());
        Attack onMovement = addAttack(5, 0);

        bot.update(0);

        assertEquals(AttackStatus.ACTIVE, onMovement.getStatus());
        assertEquals(0.5, bot.getBattery().getDischargedWh(), 1e-12);
    }

    private static Bot createBot(Perimeter perimeter, TestPatrol patrol, Position start,
                                 double speed, Lidar lidar, double movementEnergyRate,
                                 ObstacleAvoidance avoidance) {
        World.reset();
        World.setPerimeter(perimeter);
        Navigation navigation = new Navigation(avoidance);
        SimplePlanningController planning = new SimplePlanningController(
                new EnergyManager(0), patrol, navigation);
        return new Bot(1, start, new Battery(1000, 5000, null, null), lidar,
                new CommunicationModule(1, 1, 0, 1), speed, RobotType.GROUND,
                "test", 0, 1, movementEnergyRate, planning, 0.5);
    }

    private static Attack addAttack(double x, int creationTime) {
        Attack attack = new Attack(new Position(x), creationTime, null);
        World.getPerimeter().addAttack(attack);
        return attack;
    }

    private static final class TestPatrol implements PatrolModel {
        private Position target;
        private final Direction direction;
        private BotState stateAfterExecute;

        private TestPatrol(Position target, Direction direction) {
            this.target = target;
            this.direction = direction;
        }

        @Override
        public void initialize(Bot bot) {
        }

        @Override
        public Position execute(Bot bot, int currentTime) {
            if (stateAfterExecute != null) {
                bot.setState(stateAfterExecute);
            }
            return target;
        }

        @Override
        public Direction getMovementDirection() {
            return direction;
        }
    }
}
