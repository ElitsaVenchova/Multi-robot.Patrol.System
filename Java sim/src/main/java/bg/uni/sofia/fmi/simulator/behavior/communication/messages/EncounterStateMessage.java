package bg.uni.sofia.fmi.simulator.behavior.communication.messages;

import bg.uni.sofia.fmi.simulator.strategy.patrol.PatrolSection;
import bg.uni.sofia.fmi.simulator.util.ValidationUtils;

/**
 * Addressed only to the selected peer. Reciprocal state messages establish a pair;
 * there is no separate selection/acceptance payload. Section endpoints are defensive copies.
 */
public record EncounterStateMessage(long senderId, double maxSpeed, PatrolSection patrolSection)
        implements CommunicationMessage {
    public EncounterStateMessage {
        ValidationUtils.checkNotNull(patrolSection, "Patrol section");
        ValidationUtils.checkPositive(maxSpeed, "Maximum speed");
    }
}