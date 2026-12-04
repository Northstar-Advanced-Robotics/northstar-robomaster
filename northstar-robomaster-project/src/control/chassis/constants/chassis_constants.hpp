#ifndef CHASSIS_CONSTANTS_HPP_
#define CHASSIS_CONSTANTS_HPP_

#include "tap/motor/dji_motor.hpp"

#include "modm/container/pair.hpp"

/**
 * Selects the chassis constants for the robot currently being built, and defines the constants
 * shared by every chassis.
 *
 * Robot-specific values (wheel diameter, PID gains, dimensions) live in each target's
 * `*_chassis_constants.hpp`; `standard` is used as the fallback when no known target is defined.
 */
#ifdef TARGET_STANDARD
#include "robot/standard/standard_chassis_constants.hpp"
#elif TARGET_SENTRY
#include "robot/sentry/sentry_chassis_constants.hpp"
#elif TARGET_HERO
#include "robot/hero/hero_chassis_constants.hpp"
#elif TURRET
#include "robot/standard/standard_chassis_constants.hpp"
#elif TARGET_TEST_BED
#include "robot/standard/standard_chassis_constants.hpp"
#else
#include "robot/standard/standard_chassis_constants.hpp"
#endif

namespace src::control::chassis
{
// hardware constants, not specific to any particular chassis
/// CAN ID of the left front drive motor.
static constexpr tap::motor::MotorId LEFT_FRONT_MOTOR_ID = tap::motor::MOTOR2;
/// CAN ID of the left back drive motor.
static constexpr tap::motor::MotorId LEFT_BACK_MOTOR_ID = tap::motor::MOTOR3;
/// CAN ID of the right front drive motor.
static constexpr tap::motor::MotorId RIGHT_FRONT_MOTOR_ID = tap::motor::MOTOR1;
/// CAN ID of the right back drive motor.
static constexpr tap::motor::MotorId RIGHT_BACK_MOTOR_ID = tap::motor::MOTOR4;

/**
 * Measured-power loop (`PowerLimiter`). Sign: power is positive into the chassis from the PM01
 * chassis port.
 */
/// How fast the power loop moves the output scale per watt of error, in 1/(W*s). At 0.1, drawing
/// 50 W over the target cuts the scale by 5 per second (0.01 per 2 ms loop). Chosen by estimate to
/// settle without oscillation with a few milliseconds of sensor delay; tune on the robot.
static constexpr float POWER_LOOP_GAIN_PER_W_S = 0.1f;
/// The highest output scale used while no power sensor is online, in [0, 1]. `getNoSensorScale`
/// cuts it further as the referee buffer drains. Set it low enough to keep the chassis under the
/// lowest limit (75 W) at full stick, so that cut rarely acts.
/// Starting guess; confirm on each robot.
static constexpr float POWER_NO_SENSOR_SCALE = 0.4f;
/// Referee buffer level at which the no-sensor scale reaches 0, in joules. It rises linearly to
/// `POWER_NO_SENSOR_SCALE` at `POWER_BUFFER_FULL_J - POWER_BUFFER_DEADBAND_J`. Kept above 0 so the
/// buffer settles with energy to spare instead of emptying.
static constexpr float POWER_NO_SENSOR_MIN_BUFFER_J = 10.0f;
/// How far below the referee limit the power loop aims, in watts. Covers small disagreement
/// between our sensor and the referee's measurement, so it does not slowly drain the buffer.
static constexpr float POWER_TARGET_MARGIN_W = 2.0f;

/// Power target used when the referee system is offline, in watts, so an unplugged referee
/// system slows the robot rather than letting it draw freely. The ARCC 2026 default (HP Priority)
/// Infantry limit, and the lowest of the robot limits.
static constexpr float POWER_FALLBACK_LIMIT_W = 75.0f;

/**
 * Referee power buffer protection. Per the ARCC 2026 rules (Events Manual 3.3.1.4), chassis power
 * over the limit drains a buffer capped at 60 J, and if the buffer is empty while still over the
 * limit **the chassis is powered off for 5 seconds**. The power loop therefore never plans to
 * spend the buffer: it runs at the limit while the buffer is within `POWER_BUFFER_DEADBAND_J` of
 * full, and below that cuts the target in proportion so the buffer refills long before it empties.
 */
/// The referee's buffer energy limit, in joules.
static constexpr float POWER_BUFFER_FULL_J = 60.0f;
/// How far the buffer may fall below full before the power target is cut, in joules. Absorbs
/// small, brief overshoots without slowing the robot.
static constexpr float POWER_BUFFER_DEADBAND_J = 10.0f;
/// How much the power target drops per joule the buffer is below the deadband, in watts per joule.
/// Backs up the power loop: if it lets the buffer drain anyway, the target itself comes down.
static constexpr float POWER_BUFFER_GAIN_W_PER_J = 3.0f;

/// Top speed of an M3508 at the **motor shaft**, in RPM: its 482 RPM free-running output speed
/// scaled up through the 3591:187 gearbox. Roughly 9256. These are the units `mpsToRpm` and the
/// wheel velocity PID work in.
static constexpr float MAX_M3508_RPM_CHASSIS =
    482.0 / tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508;

/**
 * Rescales a pair of joystick axes so that a full diagonal deflection commands the same speed
 * as a full deflection along one axis.
 *
 * The sticks are square but speed should be radial, so pushing both axes fully would otherwise
 * ask for `sqrt(2)` times the intended speed. Scaling by the ratio of the larger axis to the
 * vector's magnitude maps the square input range onto a circle while preserving direction.
 *
 * @param[in] vert The vertical (forward) axis, from -1 to 1.
 * @param[in] hor The horizontal (sideways) axis, from -1 to 1.
 * @return The rescaled vertical and horizontal axes, in that order. Zero input maps to zero.
 */
[[maybe_unused]] static modm::Pair<float, float> getNormalizedInput(float vert, float hor)
{
    if (vert == 0.0f && hor == 0.0f)
    {
        return modm::Pair<float, float>(0.0f, 0.0f);
    }

    float magnitude = sqrtf((vert * vert) + (hor * hor));

    float maxDeflection = modm::max(fabsf(vert), fabsf(hor));

    return modm::Pair<float, float>(
        vert * (maxDeflection / magnitude),
        hor * (maxDeflection / magnitude));
}
}  // namespace src::control::chassis

#endif  // CHASSIS_CONSTANTS_HPP_