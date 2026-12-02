#ifndef CHASSIS_POWER_SENSOR_FRAME_HPP_
#define CHASSIS_POWER_SENSOR_FRAME_HPP_

#include <cstdint>

/**
 * @file chassis_power_sensor_frame.hpp
 *
 * Wire format of the chassis power sensing board's CAN frame. This file is the spec shared with
 * the board's firmware (Feather M4 CAN Express + INA260): it depends on nothing but `<cstdint>` so
 * the firmware can include a copy of it unchanged. Change both sides together.
 *
 * One 8 byte data frame, standard 11 bit ID, little-endian, sent every `PERIOD_MS`:
 *
 * | Bytes | Type   | Field       | Units                 | Notes                              |
 * |-------|--------|-------------|-----------------------|------------------------------------|
 * | 0-1   | int16  | current     | `CURRENT_MA_PER_LSB`  | raw INA260 register, mean, signed  |
 * | 2-3   | uint16 | bus voltage | `VOLTAGE_MV_PER_LSB`  | raw INA260 register, mean          |
 * | 4-5   | uint16 | power       | `POWER_MW_PER_LSB`    | mean of per-sample V*I, >= 0       |
 * | 6     | uint8  | sequence    |                       | +1 every frame, wraps              |
 * | 7     | uint8  | status      | `StatusBits`          | unused bits 0                      |
 *
 * Means are over one period. Power is the mean of each sample's V*I, not the product of the mean V
 * and mean I, and is clamped to 0 because the field is unsigned: regen shows only in the current.
 *
 * Sign: positive current and power mean energy flowing from the PM01 chassis port into the
 * chassis, the direction the referee system counts against the power limit.
 */
namespace src::communication::can::chassis_power_sensor_frame
{
/**
 * The board's CAN ID. Clear of the chassis<->turret MCB link (0x1F8-0x1FE), DJI feedback
 * (0x201-0x20B) and DJI command groups (0x1FE, 0x1FF, 0x200, 0x2FE, 0x2FF).
 *
 * Lower than all of them, so this frame wins arbitration over motor feedback and commands. At
 * `PERIOD_MS` it takes about 6.5% of the bus, which delays motor frames slightly but cannot starve
 * them; do not raise the rate. Damiao motors take software-set IDs: keep them clear of this one.
 */
static constexpr uint32_t DEFAULT_CAN_ID = 0x40;

/// Data length of the frame, in bytes. Frames of any other length are rejected.
static constexpr uint8_t LENGTH = 8;

/// Period the board sends the frame at, in milliseconds (500 Hz). About 6.5% of a 1 Mbps bus.
static constexpr uint32_t PERIOD_MS = 2;

/// Current register scale, in milliamps per LSB (INA260 datasheet).
static constexpr float CURRENT_MA_PER_LSB = 1.25f;
/// Bus voltage register scale, in millivolts per LSB (INA260 datasheet).
static constexpr float VOLTAGE_MV_PER_LSB = 1.25f;
/// Power field scale, in milliwatts per LSB.
static constexpr float POWER_MW_PER_LSB = 10.0f;

/// Bits of the status byte. Any of them set means the frame's measurements must not be used.
enum StatusBits : uint8_t
{
    /// The board failed to read the INA260 over I2C during the period.
    STATUS_I2C_ERROR = 1u << 0,
    /// A sample's current was outside the INA260's +-15 A range.
    STATUS_CURRENT_OVER_RANGE = 1u << 1,
    /// At least one conversion was missed during the period.
    STATUS_SAMPLE_MISSED = 1u << 2,
};

/// Every status bit that marks a frame invalid. Unused bits are included, so a frame from
/// firmware that sets a bit this side does not know about is also rejected.
static constexpr uint8_t STATUS_ERROR_MASK = 0xff;

/// One decoded frame, still in raw register units.
struct Frame
{
    /// Mean current, in `CURRENT_MA_PER_LSB`. Positive into the chassis.
    int16_t currentRaw;
    /// Mean bus voltage, in `VOLTAGE_MV_PER_LSB`.
    uint16_t voltageRaw;
    /// Mean power, in `POWER_MW_PER_LSB`. Never negative.
    uint16_t powerRaw;
    /// Frame counter, increments by one every frame and wraps.
    uint8_t sequence;
    /// `StatusBits`.
    uint8_t status;
};

/**
 * Decodes the frame's payload. Byte by byte, so it is independent of host endianness and
 * alignment.
 *
 * @param[in] data The frame's data bytes. At least `LENGTH` must be readable; the caller checks
 *      the length first.
 * @return The decoded fields.
 */
inline Frame decode(const uint8_t* data)
{
    Frame f;
    f.currentRaw = static_cast<int16_t>(static_cast<uint16_t>(data[0] | (data[1] << 8)));
    f.voltageRaw = static_cast<uint16_t>(data[2] | (data[3] << 8));
    f.powerRaw = static_cast<uint16_t>(data[4] | (data[5] << 8));
    f.sequence = data[6];
    f.status = data[7];
    return f;
}

/**
 * Encodes a frame's payload, the inverse of `decode`. For the firmware and for tests.
 *
 * @param[in] f The fields to send.
 * @param[out] data `LENGTH` bytes to write.
 */
inline void encode(const Frame& f, uint8_t* data)
{
    uint16_t current = static_cast<uint16_t>(f.currentRaw);
    data[0] = static_cast<uint8_t>(current & 0xff);
    data[1] = static_cast<uint8_t>(current >> 8);
    data[2] = static_cast<uint8_t>(f.voltageRaw & 0xff);
    data[3] = static_cast<uint8_t>(f.voltageRaw >> 8);
    data[4] = static_cast<uint8_t>(f.powerRaw & 0xff);
    data[5] = static_cast<uint8_t>(f.powerRaw >> 8);
    data[6] = f.sequence;
    data[7] = f.status;
}
}  // namespace src::communication::can::chassis_power_sensor_frame

#endif  // CHASSIS_POWER_SENSOR_FRAME_HPP_
