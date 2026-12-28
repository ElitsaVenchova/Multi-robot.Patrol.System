package bg.uni.sofia.fmi.simulator.domain;

import bg.uni.sofia.fmi.simulator.util.ValidationUtils;

/**
 * Описва характеристиките на комуникационния модул на робота.
 *
 * @param communicationRange максимален обхват на връзката в метри
 * @param speed скорост на предаване на данни в bit/s
 * @param latency латентност на предаването в милисекунди
 * @param reliability вероятност за успешно предаване на съобщение [0.0, 1.0]
 */
public record CommunicationModule(
        double communicationRange,
        double speed,
        double latency,
        double reliability
) {
    public CommunicationModule {
        ValidationUtils.checkNonNegative(communicationRange, "Communication range");
        ValidationUtils.checkPositive(speed, "Communication speed");
        ValidationUtils.checkNonNegative(latency, "Communication latency");
        ValidationUtils.checkProbability(reliability, "Communication reliability");
    }
}