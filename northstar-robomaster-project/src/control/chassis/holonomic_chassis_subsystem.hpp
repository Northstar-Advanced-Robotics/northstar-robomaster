#pragma once

#include <array>

#include "tap/algorithms/ramp.hpp"
#include "tap/drivers.hpp"

#include "communication/can/chassis/chassis_power_sensor.hpp"
#include "control/chassis/chassis_power.hpp"
#include "control/chassis/chassis_subsystem.hpp"
#include "control/chassis/constants/chassis_constants.hpp"
#include "modm/math/filter/pid.hpp"

#if defined(PLATFORM_HOSTED) && defined(ENV_UNIT_TESTS)
#include "tap/mock/dji_motor_mock.hpp"
#else
#include "control/turret/turret_motor.hpp"
#endif

namespace src::control::chassis
{
/**
 * @ingroup chassis
 *
 * Which motor is wired where, and how the wheel velocity loop is tuned.
 *
 * Every robot bolts its drive motors to different CAN IDs, so this is supplied per robot from
 * `robot/<target>/<target>_chassis_constants.hpp` rather than hardcoded.
 */
struct ChassisConfig
{
    /// CAN ID of the left front drive motor.
    tap::motor::MotorId leftFrontId;
    /// CAN ID of the left back drive motor.
    tap::motor::MotorId leftBackId;
    /// CAN ID of the right back drive motor.
    tap::motor::MotorId rightBackId;
    /// CAN ID of the right front drive motor.
    tap::motor::MotorId rightFrontId;
    /// The CAN bus all four drive motors are on.
    tap::can::CanBus canBus;
    /// Gains and output limit for the per-wheel velocity PID run in `refresh`.
    modm::Pid<float>::Parameter wheelVelocityPidConfig;
};

/**
 * @ingroup chassis
 *
 * The four-wheel omnidirectional drivetrain, with wheels mounted at 45 degrees on the corners.
 *
 * Resolves a translation and rotation request into four wheel speeds, ramping the translation so
 * the robot does not lurch, and runs a velocity PID per wheel. Power is limited in `refresh` by
 * scaling the PID outputs so the measured draw meets `getChassisPowerTarget` (see `PowerLimiter`).
 * Positive output on all four motors pushes the left side forward and the right side back (the
 * right-side motors are mirrored) -- a clockwise pivot -- so `rotational` is negated before it
 * reaches the wheels to make it counterclockwise positive.
 *
 * Translation is never interpreted in the chassis frame directly -- both drive methods supply a
 * heading and rotate the request into it, which is what makes turret-relative and field-relative
 * driving the same code path. See `driveBasedOnHeading`.
 */
class HolonomicChassisSubsystem : public ChassisSubsystem
{
public:
    /// Index of each drive motor within `motors`, `desiredOutput`, and `pidControllers`.
    enum class MotorId : uint8_t
    {
        LF = 0,
        LB,
        RF,
        RB,
        NUM_MOTORS,
    };

    using Pid = modm::Pid<float>;

#if defined(PLATFORM_HOSTED) && defined(ENV_UNIT_TESTS)
    using Motor = testing::NiceMock<tap::mock::DjiMotorMock>;
#else
    using Motor = tap::motor::DjiMotor;
#endif

    /**
     * @param[in] drivers The global drivers object, used for CAN, the IMU, and the referee system.
     * @param[in] config Motor IDs, CAN bus, and wheel velocity PID gains for this robot.
     * @param[in] yawMotor The turret yaw motor, read to find where the turret points relative to
     *      the chassis.
     * @param[in] chassisOdometry Odometry to drive from and feed. Optional: when omitted, the
     *      rotation limit falls back to the ramped setpoints instead of measured velocity, and no
     *      odometry is updated in `refresh`.
     * @param[in] powerSensor The chassis power sensor on the PM01 chassis port. Optional: while it
     *      is absent or offline, every motor output is capped at `getNoSensorScale`, at most
     *      `POWER_NO_SENSOR_SCALE`.
     */
    HolonomicChassisSubsystem(
        tap::Drivers* drivers,
        const ChassisConfig& config,
        src::control::turret::TurretMotor* yawMotor,
        ChassisOdometry* chassisOdometry = nullptr,
        src::communication::can::ChassisPowerSensor* powerSensor = nullptr);

    /// Initializes all four drive motors. Must be called before the chassis can be driven.
    void initialize() override;

    void setVelocityTurretDrive(float forward, float sideways, float rotational) override;

    /// Implemented by passing `-getChassisYaw()` as the heading, which rotates the field-frame
    /// request back into the chassis frame.
    void setVelocityFieldDrive(float forward, float sideways, float rotational) override;

    /// Sign is inverted relative to the wheel sum, so the result is counterclockwise positive.
    float getChassisRotationSpeed() override;

    /// The motor's top wheel speed, less the robot's translation speed (from odometry, or from the
    /// ramped setpoints when no odometry is attached), scaled by the power loop's current scale so
    /// beyblade spin backs off before translation while power is limiting.
    float calculateMaxRotationSpeed() override;

    /// The power sensor's measured chassis power, in watts, positive into the chassis and never
    /// negative. 0 while the sensor is absent or offline.
    float getChassisPowerDraw() override;

    /// Runs each wheel's velocity PID against the speeds computed by the last drive call, scales
    /// the outputs by `powerLimiter` so the measured power meets `getChassisPowerTarget`, then
    /// advances the attached odometry. Called once per control loop
    /// iteration by the scheduler.
    void refresh() override;

    /// Cuts all four motors' output and resets the ramps and wheel PIDs. Called instead of
    /// `refresh` when the remote disconnects, so the robot coasts to a stop rather than continuing
    /// on its last command, and starts from rest when the remote comes back.
    void refreshSafeDisconnect() override;

private:
    /**
     * The one drive path: ramps the request, rotates the translation by `heading` into the chassis
     * frame, and resolves it and the rotation into four wheel speeds. Translation has priority: if
     * it alone exceeds what a motor can reach, all four are scaled down together, and rotation
     * only gets the wheel speed left over. Power limiting happens in `refresh`.
     *
     * If all four motors are offline, resets the drive state (see `resetDriveState`) instead, so
     * driving starts from rest when they come back.
     *
     * @param[in] forward Desired forward velocity in the frame named by `heading`, in m/s.
     * @param[in] sideways Desired leftward velocity in the frame named by `heading`, in m/s.
     * @param[in] rotational Desired rotational velocity, in radians/second, counterclockwise
     *      positive. Ramped, and not affected by `heading`.
     * @param[in] heading The angle, in radians, that the translation request is expressed relative
     *      to: 0 means it is already in the chassis frame, and larger values rotate it
     *      counterclockwise.
     */
    void driveBasedOnHeading(float forward, float sideways, float rotational, float heading);

    /// Zeros the ramps, wheel setpoints, and wheel PIDs, and drops the power loop back to its
    /// no-sensor cap, so the next drive starts from rest rather than resuming a stale setpoint.
    void resetDriveState();

    /**
     * Steps a ramp one iteration toward its target, choosing the acceleration limit by whether
     * that means speeding up or slowing down.
     *
     * Braking is allowed to be more aggressive than accelerating, which is why the two limits are
     * separate. Both are **magnitudes**: `Ramp::update` takes the sign from the direction of
     * travel, so passing a negative value here has no effect. Starting from zero counts as
     * accelerating.
     *
     * @param[in,out] ramp The ramp to advance, in m/s for translation or radians/second for
     *      rotation.
     * @param[in] maxAcceleration Limit applied when the ramp is moving away from zero, in
     *      ramp-units per second squared.
     * @param[in] maxDeceleration Limit applied when the ramp is moving toward zero or reversing,
     *      in ramp-units per second squared. The ramp advances by one main loop period,
     *      `tap::Drivers::DT`.
     */
    static void applyAccelerationToRamp(
        tap::algorithms::Ramp& ramp,
        float maxAcceleration,
        float maxDeceleration);

    /// @return Whether a power sensor is attached and currently online.
    bool isPowerSensorOnline() const;

    /**
     * Converts a desired wheel surface speed into the motor speed that produces it.
     *
     * @param[in] mps Desired speed at the wheel's contact patch, in m/s.
     * @return The corresponding **motor-shaft** speed in RPM -- before the gearbox, not wheel RPM.
     *      This matches the units the velocity PID compares against in `refresh`.
     */
    static float mpsToRpm(float mps)
    {
        return mps / (M_PI * WHEEL_DIAMETER_M) * 60.0f / CHASSIS_GEAR_RATIO;
    }

    /// The inverse of `mpsToRpm`: motor-shaft RPM to wheel surface speed in m/s.
    static float rpmToMps(float rpm)
    {
        return rpm * CHASSIS_GEAR_RATIO / 60.0f * (M_PI * WHEEL_DIAMETER_M);
    }

    static constexpr size_t NUM_MOTORS = static_cast<size_t>(MotorId::NUM_MOTORS);

    /// Per-wheel target speeds in motor RPM, produced by the last drive call and consumed by
    /// `refresh`. Indexed by `MotorId`.
    std::array<float, NUM_MOTORS> desiredOutput{};

    /// Per-wheel velocity controllers. Indexed by `MotorId`.
    std::array<Pid, NUM_MOTORS> pidControllers;

    /// Rate limiters for the three velocity axes, in order: forward, sideways (in the frame the
    /// request was made in), rotational.
    std::array<tap::algorithms::Ramp, 3> rampControllers;

    /// The chassis power sensor, or nullptr if this robot has none.
    src::communication::can::ChassisPowerSensor* powerSensor;

    /// Scales every motor output so the measured power meets the target. See `PowerLimiter`.
    PowerLimiter powerLimiter;

protected:
    /// The four drive motors. Indexed by `MotorId`.
    std::array<Motor, NUM_MOTORS> motors;
};  // class HolonomicChassisSubsystem
}  // namespace src::control::chassis
