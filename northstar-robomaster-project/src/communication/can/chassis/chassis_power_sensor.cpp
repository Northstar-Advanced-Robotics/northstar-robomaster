#include "chassis_power_sensor.hpp"

#include <cmath>

#include "tap/architecture/clock.hpp"

#include "modm/architecture/interface/can_message.hpp"

namespace src::communication::can
{
namespace frame = chassis_power_sensor_frame;

ChassisPowerSensor::ChassisPowerSensor(
    tap::Drivers* drivers,
    tap::can::CanBus canBus,
    uint32_t canId)
    : tap::can::CanRxListener(drivers, canId, canBus)
{
}

void ChassisPowerSensor::initialize() { attachSelfToRxHandler(); }

void ChassisPowerSensor::processMessage(const modm::can::Message& message)
{
    if (message.getLength() != frame::LENGTH)
    {
        return;
    }

    frame::Frame decoded = frame::decode(message.data);
    if (received)
    {
        // Missed frames between the previous one and this one; wraps with the 8 bit counter.
        sequenceGaps += static_cast<uint8_t>(decoded.sequence - lastFrame.sequence - 1);
    }

    lastFrame = decoded;
    lastReceiveTimeMs = tap::arch::clock::getTimeMilliseconds();
    received = true;
}

bool ChassisPowerSensor::isOnline() const
{
    if (!received)
    {
        return false;
    }
    // Unsigned subtraction stays correct across the millisecond clock wrapping.
    if (tap::arch::clock::getTimeMilliseconds() - lastReceiveTimeMs >= TIMEOUT_MS)
    {
        return false;
    }
    if ((lastFrame.status & frame::STATUS_ERROR_MASK) != 0)
    {
        return false;
    }
    float voltageMv = getVoltageMv();
    if (voltageMv < MIN_VOLTAGE_MV || voltageMv > MAX_VOLTAGE_MV)
    {
        return false;
    }
    return std::fabs(getCurrentMa()) <= MAX_ABS_CURRENT_MA;
}

float ChassisPowerSensor::getCurrentMa() const
{
    return lastFrame.currentRaw * frame::CURRENT_MA_PER_LSB;
}

float ChassisPowerSensor::getVoltageMv() const
{
    return lastFrame.voltageRaw * frame::VOLTAGE_MV_PER_LSB;
}

float ChassisPowerSensor::getPowerW() const
{
    return lastFrame.powerRaw * frame::POWER_MW_PER_LSB / 1000.0f;
}
}  // namespace src::communication::can
