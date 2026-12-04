#pragma once

#include <algorithm>

#include "tap/drivers.hpp"

#include "control/chassis/constants/chassis_constants.hpp"

namespace src::control::chassis
{
/**
 * @ingroup chassis
 *
 * @param[in] drivers The global drivers object.
 * @return This robot's chassis power budget in watts, as most recently reported by the referee
 *      system. Stale or zero if the referee system is offline; callers should pair this with
 *      `refSerial.getRefSerialReceivingData()`, as `getChassisPowerTarget` does.
 */
inline float getChassisPowerLimit(tap::Drivers* drivers)
{
    return drivers->refSerial.getRobotData().chassis.powerConsumptionLimit;
}

/**
 * @ingroup chassis
 *
 * The chassis power the power loop should hold the drivetrain to right now.
 *
 * The referee limit, read live, less `POWER_TARGET_MARGIN_W` so small disagreements between our
 * sensor and the referee's do not slowly drain the buffer, and cut back further once the referee's
 * power buffer falls more than `POWER_BUFFER_DEADBAND_J` below full, so the buffer is never spent
 * down toward the 5 second chassis power-off. Never above the limit. See the buffer constants in
 * `chassis_constants.hpp`.
 *
 * @param[in] drivers The global drivers object.
 * @return The power target, in watts. `POWER_FALLBACK_LIMIT_W` while the referee system is
 *      offline. Never negative.
 */
inline float getChassisPowerTarget(tap::Drivers* drivers)
{
    if (!drivers->refSerial.getRefSerialReceivingData())
    {
        return POWER_FALLBACK_LIMIT_W;
    }

    float limit = getChassisPowerLimit(drivers);
    float buffer = drivers->refSerial.getRobotData().chassis.powerBuffer;

    // SUPERCAP: if (capacitorBank && capacitorBank->isEnabled()) {
    //     // The cap board charges from whatever the chassis leaves under the limit.
    //     capacitorBank->setPowerLimit(limit);
    //     capacitorBank->setEnergyBuffer(buffer);
    //     // Sprint power comes from the cap, so the referee buffer is still untouched.
    //     // Needs a sprint flag from the operator interface (Shift held, or stick past walk speed).
    //     if (sprinting && capacitorBank->canSprint(SPRINT_THRESHOLD_PERCENT))
    //     {
    //         return limit + SUPERCAP_SPRINT_BONUS_W;
    //     }
    //     // Walking: fall through to the buffer-protecting target below; the cap recharges.
    // }

    float bufferDeficit =
        std::max((POWER_BUFFER_FULL_J - POWER_BUFFER_DEADBAND_J) - buffer, 0.0f);
    return std::max(
        limit - POWER_TARGET_MARGIN_W - POWER_BUFFER_GAIN_W_PER_J * bufferDeficit,
        0.0f);
}

/**
 * @ingroup chassis
 *
 * The output scale to use while no power sensor is online: `POWER_NO_SENSOR_SCALE`, cut in
 * proportion as the referee's power buffer drains, so a cap set too high for this robot settles
 * the buffer instead of emptying it.
 *
 * Full cap while the buffer is at or above `POWER_BUFFER_FULL_J - POWER_BUFFER_DEADBAND_J`,
 * falling linearly to 0 at `POWER_NO_SENSOR_MIN_BUFFER_J`.
 *
 * @param[in] drivers The global drivers object.
 * @return The scale, in [0, `POWER_NO_SENSOR_SCALE`]. `POWER_NO_SENSOR_SCALE` while the referee
 *      system is offline, since there is then no buffer to protect or read.
 */
inline float getNoSensorScale(tap::Drivers* drivers)
{
    if (!drivers->refSerial.getRefSerialReceivingData())
    {
        return POWER_NO_SENSOR_SCALE;
    }

    float buffer = drivers->refSerial.getRobotData().chassis.powerBuffer;
    float fullBuffer = POWER_BUFFER_FULL_J - POWER_BUFFER_DEADBAND_J;
    float bufferFraction = std::clamp(
        (buffer - POWER_NO_SENSOR_MIN_BUFFER_J) / (fullBuffer - POWER_NO_SENSOR_MIN_BUFFER_J),
        0.0f,
        1.0f);
    return POWER_NO_SENSOR_SCALE * bufferFraction;
}

/**
 * @ingroup chassis
 *
 * Holds the measured chassis power to a target by scaling every drive motor output by one factor.
 *
 * Sign: power is positive when energy flows from the PM01 chassis port into the chassis. While
 * the sensor is online, each call integrates
 *
 *     scale += POWER_LOOP_GAIN_PER_W_S * (targetW - max(measuredW, 0)) * tap::Drivers::DT / 1000
 *
 * and clamps the result to [0, 1]. Drawing more than the target makes the error negative and
 * lowers the scale; drawing less raises it, never past 1. Regenerated power is not credited by
 * the referee system, so a negative reading counts as 0.
 *
 * While the sensor is offline (or absent) the scale is set to the caller's no-sensor scale (see
 * `getNoSensorScale`), which never exceeds `POWER_NO_SENSOR_SCALE`, so a lost sensor always means
 * less output. When the sensor comes back the loop starts from that scale and climbs.
 */
class PowerLimiter
{
public:
    /**
     * Advances the loop by one main loop period, `tap::Drivers::DT`.
     *
     * @param[in] sensorOnline Whether `measuredW` is fresh and valid.
     * @param[in] measuredW Measured chassis power, in watts, positive into the chassis. Ignored
     *      when `sensorOnline` is false.
     * @param[in] targetW The power to hold the chassis to, in watts.
     * @param[in] noSensorScale The scale to hold while `sensorOnline` is false. Clamped to
     *      [0, `POWER_NO_SENSOR_SCALE`].
     * @return The new scale, in [0, 1].
     */
    float update(bool sensorOnline, float measuredW, float targetW, float noSensorScale)
    {
        if (!sensorOnline)
        {
            scale = std::clamp(noSensorScale, 0.0f, POWER_NO_SENSOR_SCALE);
            return scale;
        }
        float errorW = targetW - std::max(measuredW, 0.0f);
        scale = std::clamp(scale + POWER_LOOP_GAIN_PER_W_S * errorW * tap::Drivers::DT / 1E3F, 0.0f, 1.0f);
        return scale;
    }

    /// Drops the scale back to the no-sensor cap, `POWER_NO_SENSOR_SCALE`.
    void reset() { scale = POWER_NO_SENSOR_SCALE; }

    /// @return The scale the last `update` produced, in [0, 1].
    float getScale() const { return scale; }

private:
    float scale = POWER_NO_SENSOR_SCALE;
};
}  // namespace src::control::chassis
