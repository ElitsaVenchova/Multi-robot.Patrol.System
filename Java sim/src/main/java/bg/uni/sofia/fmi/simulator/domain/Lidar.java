package bg.uni.sofia.fmi.simulator.domain;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * LiDAR сензор на робота, който може да открива атаки, други ботове и т.н.
 * в определен радиус и консумира батерия при използване
 * @param range                  в метри, обхват на LiDAR сензора
 * @param batteryConsumptionRate консумирана енергия на сканиране, в Wh
 */
public record Lidar(double range, double batteryConsumptionRate) {

    //Открива атаки в радиус от позицията на робота и ги прекъсва, ако са активни
    public void detect(Position botPosition, Perimeter perimeter, int currentTime) {
        detect(botPosition, null, perimeter, currentTime);
    }

    /** Detects attacks along this tick's movement, or around the current position when stationary. */
    public void detect(Position botPosition, Bot.Movement movement, Perimeter perimeter, int currentTime) {
        List<Attack> nearby;
        if (movement == null || movement.distance() == 0) {
            nearby = perimeter.getNearbyAttacks(botPosition.getX(), range);
        } else {
            nearby = perimeter.getAttacksObservedAlong(movement.startX(), movement.endX(),
                    movement.distance(), movement.direction(), range);
        }

        Set<Attack> processed = new HashSet<>();
        for (Attack attack : nearby) {
            if (!processed.add(attack)) {
                continue;
            }
            synchronized (attack) {
                if (!attack.isActive() || attack.getCreationTime() > currentTime) {
                    continue;
                }
                if (attack.isExpired(currentTime)) {
                    attack.miss();
                } else {
                    attack.intercept(currentTime);
                }
            }
        }
    }
}
