#ifndef CHASSIS_POWER_SENSOR_HPP_
#define CHASSIS_POWER_SENSOR_HPP_

#include <cstdint>

#include "tap/communication/can/can_bus.hpp"
#include "tap/communication/can/can_rx_listener.hpp"
#include "tap/communication/sensors/current/current_sensor_interface.hpp"
#include "tap/communication/sensors/voltage/voltage_sensor_interface.hpp"

#include "chassis_power_sensor_frame.hpp"

namespace tap
{
class Drivers;
}  // namespace tap

namespace src::communication::can
{
/**
 * @ingroup communication
 *
 * The chassis power sensing board: an INA260 in series with the PM01 chassis port, read by a
 * Feather M4 CAN Express that sends one frame every 2 ms (see `chassis_power_sensor_frame.hpp`).
 * It measures exactly the power the referee system counts against the chassis limit.
 *
 * Sign: positive current and power mean energy flowing from the PM01 chassis port into the
 * chassis.
 *
 * @warning Every getter is valid only while `isOnline()` is `true`. Offline they return the last
 *      frame received (or 0 before the first one), which may be stale or an error frame. Check
 *      `isOnline()` every time before using a reading.
 *
 * Implements taproot's current and voltage sensor interfaces so a future cap board, or taproot's
 * own power limiter, can stand in for it.
 */
class ChassisPowerSensor : public tap::can::CanRxListener,
                           public tap::communication::sensors::current::CurrentSensorInterface,
                           public tap::communication::sensors::voltage::VoltageSensorInterface
{
public:
    /// Longest gap since the last frame before the sensor counts as offline, in milliseconds
    /// (10 frames).
    static constexpr uint32_t TIMEOUT_MS = 20;
    /// Lowest plausible chassis bus voltage, in millivolts. Below this the reading is treated as
    /// a fault.
    static constexpr float MIN_VOLTAGE_MV = 18'000.0f;
    /// Highest plausible chassis bus voltage, in millivolts.
    static constexpr float MAX_VOLTAGE_MV = 30'000.0f;
    /// Largest plausible current magnitude, in milliamps.
    static constexpr float MAX_ABS_CURRENT_MA = 40'000.0f;

    /**
     * @param[in] drivers The global drivers object.
     * @param[in] canBus The bus the board is on: the chassis motor bus.
     * @param[in] canId The board's frame ID, normally
     *      `chassis_power_sensor_frame::DEFAULT_CAN_ID`.
     */
    ChassisPowerSensor(tap::Drivers* drivers, tap::can::CanBus canBus, uint32_t canId);

    /// Starts listening for the board's frames. Call once at startup.
    void initialize();

    /**
     * Decodes one frame. Rejects (ignores) frames whose length is not
     * `chassis_power_sensor_frame::LENGTH`; error frames are stored, and `isOnline` reports them.
     *
     * @param[in] message The received frame.
     */
    void processMessage(const modm::can::Message& message) override;

    /// Does nothing: frames are decoded as they arrive, and `isOnline` checks the timeout itself
    /// each time it is called.
    void update() override {}

    /**
     * @return `true` only if all hold: a frame arrived less than `TIMEOUT_MS` ago, its status
     *      byte is 0, its voltage is within [`MIN_VOLTAGE_MV`, `MAX_VOLTAGE_MV`], and its current
     *      magnitude is at most `MAX_ABS_CURRENT_MA`. `false` before the first frame.
     */
    bool isOnline() const;

    /// @return The mean chassis current over the last frame's period, in milliamps. Positive into
    ///     the chassis. Valid only while `isOnline()`.
    float getCurrentMa() const override;

    /// @return The mean chassis bus voltage over the last frame's period, in millivolts. Valid
    ///     only while `isOnline()`.
    float getVoltageMv() const override;

    /**
     * The frame's power field: the mean of each sample's V*I over the period, which tracks the
     * energy drawn more accurately than mean V times mean I when the current ripples.
     *
     * @return The mean chassis power, in watts. Never negative: the board clamps regen to 0, which
     *      is also the conservative choice for the buffer estimate. Valid only while `isOnline()`.
     */
    float getPowerW() const;

    /// @return How many frames have been missed, by sequence number, since startup. For debugging.
    uint32_t getSequenceGaps() const { return sequenceGaps; }

private:
    /// The most recent frame, in raw units.
    chassis_power_sensor_frame::Frame lastFrame{};
    /// When `lastFrame` arrived, in milliseconds.
    uint32_t lastReceiveTimeMs = 0;
    /// Whether any frame has arrived yet.
    bool received = false;
    /// Running count of frames missed, from sequence number jumps.
    uint32_t sequenceGaps = 0;
};
}  // namespace src::communication::can

#endif  // CHASSIS_POWER_SENSOR_HPP_
