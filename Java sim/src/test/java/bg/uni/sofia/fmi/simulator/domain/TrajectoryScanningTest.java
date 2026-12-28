package bg.uni.sofia.fmi.simulator.domain;

import bg.uni.sofia.fmi.simulator.domain.enums.AttackStatus;
import bg.uni.sofia.fmi.simulator.domain.enums.PerimeterType;
import org.junit.Test;

import java.util.List;

import static org.junit.Assert.assertEquals;

public class TrajectoryScanningTest {
    @Test
    public void linearRightMovementScansTheSweptInterval() {
        Perimeter perimeter = new Perimeter(200, PerimeterType.LINEAR);
        Attack atStart = addAttack(perimeter, 10, 0, null);
        Attack atEnd = addAttack(perimeter, 80, 0, null);
        Attack before = addAttack(perimeter, 9, 0, null);
        Attack after = addAttack(perimeter, 81, 0, null);
        Attack fractionalOutside = addAttack(perimeter, 80.5, 0, null);

        scan(perimeter, 20, 70, 50, 1, 10, 0);

        assertIntercepted(atStart, atEnd);
        assertEquals(AttackStatus.ACTIVE, before.getStatus());
        assertEquals(AttackStatus.ACTIVE, after.getStatus());
        assertEquals(AttackStatus.ACTIVE, fractionalOutside.getStatus());
    }

    @Test
    public void linearLeftMovementClampsObservedIntervalAtBoundary() {
        Perimeter perimeter = new Perimeter(200, PerimeterType.LINEAR);
        Attack atBoundary = addAttack(perimeter, 0, 0, null);
        Attack atLimit = addAttack(perimeter, 30, 0, null);
        Attack outside = addAttack(perimeter, 31, 0, null);

        scan(perimeter, 20, 5, 15, -1, 10, 0);

        assertIntercepted(atBoundary, atLimit);
        assertEquals(AttackStatus.ACTIVE, outside.getStatus());
    }

    @Test
    public void circularRightMovementScansAcrossOrigin() {
        Perimeter perimeter = new Perimeter(200, PerimeterType.CIRCULAR);
        Attack atStartLimit = addAttack(perimeter, 180, 0, null);
        Attack beforeOrigin = addAttack(perimeter, 199, 0, null);
        Attack atOrigin = addAttack(perimeter, 0, 0, null);
        Attack atEndLimit = addAttack(perimeter, 20, 0, null);
        Attack outside = addAttack(perimeter, 21, 0, null);
        Attack fractionalOutside = addAttack(perimeter, 20.5, 0, null);

        scan(perimeter, 190, 10, 20, 1, 10, 0);

        assertIntercepted(atStartLimit, beforeOrigin, atOrigin, atEndLimit);
        assertEquals(AttackStatus.ACTIVE, outside.getStatus());
        assertEquals(AttackStatus.ACTIVE, fractionalOutside.getStatus());
    }

    @Test
    public void circularLeftMovementScansAcrossOrigin() {
        Perimeter perimeter = new Perimeter(200, PerimeterType.CIRCULAR);
        Attack atStartLimit = addAttack(perimeter, 180, 0, null);
        Attack beforeOrigin = addAttack(perimeter, 199, 0, null);
        Attack atOrigin = addAttack(perimeter, 0, 0, null);
        Attack atEndLimit = addAttack(perimeter, 20, 0, null);
        Attack outside = addAttack(perimeter, 21, 0, null);

        scan(perimeter, 10, 190, 20, -1, 10, 0);

        assertIntercepted(atStartLimit, beforeOrigin, atOrigin, atEndLimit);
        assertEquals(AttackStatus.ACTIVE, outside.getStatus());
    }

    @Test
    public void circularMovementLongerThanHalfPerimeterUsesDirectedDistance() {
        Perimeter perimeter = new Perimeter(200, PerimeterType.CIRCULAR);
        Attack beforeOrigin = addAttack(perimeter, 190, 0, null);
        Attack atOrigin = addAttack(perimeter, 0, 0, null);
        Attack atEnd = addAttack(perimeter, 110, 0, null);
        Attack beyondEnd = addAttack(perimeter, 111, 0, null);
        Attack behindStart = addAttack(perimeter, 189, 0, null);

        scan(perimeter, 0, 100, 100, 1, 10, 0);

        assertIntercepted(beforeOrigin, atOrigin, atEnd);
        assertEquals(AttackStatus.ACTIVE, beyondEnd.getStatus());
        assertEquals(AttackStatus.ACTIVE, behindStart.getStatus());
    }

    @Test
    public void circularTravelAtFullCoverageThresholdObservesEveryCell() {
        Perimeter perimeter = new Perimeter(200, PerimeterType.CIRCULAR);
        Attack atStart = addAttack(perimeter, 1, 0, null);
        Attack opposite = addAttack(perimeter, 100, 0, null);
        Attack beforeOrigin = addAttack(perimeter, 199, 0, null);

        scan(perimeter, 0, 180, 180, 1, 10, 0);

        assertIntercepted(atStart, opposite, beforeOrigin);
    }

    @Test
    public void completeAndMultipleRevolutionsObserveWholePerimeter() {
        for (double distance : new double[]{200, 300}) {
            Perimeter perimeter = new Perimeter(200, PerimeterType.CIRCULAR);
            Attack atStart = addAttack(perimeter, 0, 0, null);
            Attack opposite = addAttack(perimeter, 100, 0, null);
            Attack beforeOrigin = addAttack(perimeter, 199, 0, null);

            scan(perimeter, 0, distance % 200, distance, 1, 9.2, 0);

            assertIntercepted(atStart, opposite, beforeOrigin);
        }
    }

    @Test
    public void stationaryScanningAndAttackLifecycleRemainUnchanged() {
        Perimeter perimeter = new Perimeter(20, PerimeterType.LINEAR);
        Attack stationary = addAttack(perimeter, 5, 0, null);
        Attack expired = addAttack(perimeter, 5, 0, 1);
        Attack future = addAttack(perimeter, 5, 3, null);
        Attack inactive = addAttack(perimeter, 5, 0, null);
        inactive.miss();

        new Lidar(0, 0).detect(new Position(5), perimeter, 1);

        assertEquals(AttackStatus.INTERCEPTED, stationary.getStatus());
        assertEquals(AttackStatus.MISSED, expired.getStatus());
        assertEquals(AttackStatus.ACTIVE, future.getStatus());
        assertEquals(AttackStatus.MISSED, inactive.getStatus());
    }

    @Test
    public void repeatedAttackEntriesAreInterceptedOnlyOnce() {
        Perimeter perimeter = new Perimeter(20, PerimeterType.LINEAR);
        CountingAttack attack = new CountingAttack(5);
        perimeter.addAttack(attack);
        perimeter.addAttack(attack);

        scan(perimeter, 0, 10, 10, 1, 0, 0);

        assertEquals(1, attack.interceptions);
    }

    @Test
    public void sweptQueryOrderingIsDeterministic() {
        Perimeter perimeter = new Perimeter(20, PerimeterType.CIRCULAR);
        Attack atTwo = addAttack(perimeter, 2, 0, null);
        Attack atFour = addAttack(perimeter, 4, 0, null);
        Attack atNineteen = addAttack(perimeter, 19, 0, null);

        List<Attack> first = perimeter.getAttacksObservedAlong(18, 4, 6, 1, 1);
        List<Attack> second = perimeter.getAttacksObservedAlong(18, 4, 6, 1, 1);

        assertEquals(List.of(atTwo, atFour, atNineteen), first);
        assertEquals(first, second);
    }

    private static void scan(Perimeter perimeter, double start, double end, double distance,
                             int direction, double range, int currentTime) {
        Bot.Movement movement = new Bot.Movement(start, end, distance, direction);
        new Lidar(range, 0).detect(new Position(end), movement, perimeter, currentTime);
    }

    private static Attack addAttack(Perimeter perimeter, double x, int creationTime, Integer duration) {
        Attack attack = new Attack(new Position(x), creationTime, duration);
        perimeter.addAttack(attack);
        return attack;
    }

    private static void assertIntercepted(Attack... attacks) {
        for (Attack attack : attacks) {
            assertEquals(AttackStatus.INTERCEPTED, attack.getStatus());
        }
    }

    private static final class CountingAttack extends Attack {
        private int interceptions;

        private CountingAttack(double x) {
            super(new Position(x), 0, null);
        }

        @Override
        public void intercept(int time) {
            interceptions++;
            super.intercept(time);
        }
    }
}
