#ifndef DJI_SIX_FLYWHEEL_SUBSYSTEM_HPP_
#define DJI_SIX_FLYWHEEL_SUBSYSTEM_HPP_

#include <array>

#include <modm/container/pair.hpp>

#include "tap/algorithms/ramp.hpp"
#include "tap/motor/dji_motor.hpp"

#include "control/flywheel/flywheel_constants.hpp"
#include "modm/math/filter/pid.hpp"

#include "three_flywheel_subsystem.hpp"

namespace src::control::flywheel
{
/**
 * @ingroup flywheel
 *
 * A six-wheel flywheel: two stages of the three-wheel layout (left, right, and down) one behind
 * the other, driven by six DJI motors.
 *
 * Both stages are commanded to the same launch speed, so the second stage tops up whatever the
 * first stage lost and the projectile leaves more consistently. As with the three-wheel flywheel,
 * the down wheels run at the selected spin percentage of the side wheels' speed, which is what puts
 * spin on the projectile. Each wheel runs its own velocity PID against its encoder, with ramped
 * setpoints so that spinning up does not draw a current spike.
 */
class DJISixFlywheelSubsystem : public ThreeFlywheelSubsystem
{
public:
    /// Index of each wheel in the per-wheel arrays. Front is the stage the projectile meets first.
    enum Wheel : uint8_t
    {
        FRONT_LEFT = 0,
        FRONT_RIGHT,
        FRONT_DOWN,
        BACK_LEFT,
        BACK_RIGHT,
        BACK_DOWN,

        WHEEL_COUNT
    };

    /**
     * @param[in] drivers The global drivers object.
     * @param[in] frontLeftMotorId CAN ID of the front stage's left motor.
     * @param[in] frontRightMotorId CAN ID of the front stage's right motor.
     * @param[in] frontDownMotorId CAN ID of the front stage's lower motor.
     * @param[in] backLeftMotorId CAN ID of the back stage's left motor.
     * @param[in] backRightMotorId CAN ID of the back stage's right motor.
     * @param[in] backDownMotorId CAN ID of the back stage's lower motor.
     * @param[in] canBus The CAN bus all six motors are on.
     * @param[in] inverted Whether each motor's direction is reversed, indexed by `Wheel`.
     */
    DJISixFlywheelSubsystem(
        tap::Drivers *drivers,
        tap::motor::MotorId frontLeftMotorId,
        tap::motor::MotorId frontRightMotorId,
        tap::motor::MotorId frontDownMotorId,
        tap::motor::MotorId backLeftMotorId,
        tap::motor::MotorId backRightMotorId,
        tap::motor::MotorId backDownMotorId,
        tap::can::CanBus canBus,
        std::array<bool, WHEEL_COUNT> inverted = {true, true, true, true, true, true});

    /// Initializes all six motors. Must be called before the flywheels can be commanded.
    void initialize() override;

    /**
     * Selects the spin setting, which changes the ratio between the down wheels' and the side
     * wheels' speeds and the table used to convert launch speed to RPM.
     *
     * @param[in] spin The spin setting as a percentage. Unsupported values fall back to 100.
     */
    void setDesiredSpin(u_int16_t spin) override;

    /// @return The currently selected spin setting, as a percentage.
    float getDesiredSpin() const override { return desiredSpinValue; }

    /**
     * Sets the launch speed for both stages, with the down wheels scaled by the selected spin.
     *
     * @param[in] speed The desired launch speed, in meters/second.
     */
    void setDesiredLaunchSpeed(float speed) override;

    /**
     * Sets every wheel to a motor speed directly, bypassing the launch speed conversion. The down
     * wheels are still scaled by the selected spin.
     *
     * @param[in] rpm The desired motor speed, in RPM.
     */
    void setDesiredFlywheelSpeed(float rpm) override;

    /// @param[in] wheel The wheel to query.
    /// @return That wheel's requested launch speed, in meters/second.
    float getDesiredLaunchSpeed(Wheel wheel) const { return desiredLaunchSpeeds[wheel]; }

    /// @return The requested launch speed averaged across all six wheels, in meters/second.
    float getDesiredLaunchSpeed() const override;

    /// @param[in] wheel The wheel to query.
    /// @return That wheel's target motor speed, in RPM. This is the ramp's destination, not the
    ///     value currently being commanded.
    float getDesiredFlywheelSpeed(Wheel wheel) const { return rpmRamps[wheel].getTarget(); }

    /// @return The target motor speed averaged across all six wheels, in RPM.
    float getDesiredFlywheelSpeed() const override;

    /// @param[in] wheel The wheel to query.
    /// @return That wheel's measured speed, in RPM.
    float getCurrentFlywheelMotorRPM(Wheel wheel) const
    {
        return motors[wheel].getEncoder()->getVelocity() * 60.0f / M_TWOPI;
    }

    /// @return The measured speed averaged across all six wheels, in RPM.
    float getCurrentFlywheelAverageMotorRPM() const override;

    /// Advances the speed ramps and runs each wheel's velocity PID. Called once per control loop
    /// iteration by the scheduler.
    void refresh() override;

    /// Cuts every motor's output. Called instead of `refresh` when the remote disconnects, so the
    /// flywheels do not keep spinning unattended.
    void refreshSafeDisconnect() override;

    /// @return The name used to identify this subsystem in logs and the scheduler.
    const char *getName() const override { return "Flywheels"; }

private:
    /// @return `true` if `wheel` is one of the down wheels, which are scaled by spin.
    static constexpr bool isDownWheel(uint8_t wheel)
    {
        return wheel == FRONT_DOWN || wheel == BACK_DOWN;
    }

    /// Velocity controller for each wheel, indexed by `Wheel`.
    std::array<modm::Pid<float>, WHEEL_COUNT> velocityPids;

    /// Each wheel's requested launch speed, in meters/second, indexed by `Wheel`.
    std::array<float, WHEEL_COUNT> desiredLaunchSpeeds{};

    /// Ramps each wheel's commanded speed toward its target, indexed by `Wheel`.
    std::array<tap::algorithms::Ramp, WHEEL_COUNT> rpmRamps;

    /// The flywheel motors, indexed by `Wheel`.
    std::array<tap::motor::DjiMotor, WHEEL_COUNT> motors;

    /// Time in milliseconds of the previous refresh, used to advance the ramps.
    uint32_t prevTime = 0;

    /**
     * @param[in] launchSpeed The desired launch speed, in meters/second.
     * @return The motor speed that produces it, in RPM, interpolated from the measured table for
     *      the currently selected spin setting.
     */
    float launchSpeedToFlywheelRpm(float launchSpeed) const override;
};

}  // namespace src::control::flywheel

#endif  // DJI_SIX_FLYWHEEL_SUBSYSTEM_HPP_
