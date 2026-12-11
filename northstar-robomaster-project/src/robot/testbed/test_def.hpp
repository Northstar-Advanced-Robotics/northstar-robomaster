/**
 * Declares the test bed's subsystems, commands, and mappings, and selects which of them are built.
 *
 * The test bed is a bench fixture used to bring up hardware in isolation, so which peripherals are
 * attached changes from day to day. The `USING_*` defines below say what is currently on the bench.
 * `testbed_control.cpp` includes every `using_*.hpp` unconditionally, and each of those files
 * guards its own contents on the matching switch -- so commenting a define out here drops that
 * hardware from the build, and a motor that is not on the bench cannot stall bring-up of the rest.
 *
 * Everything is declared at file scope, which is why this header is included by
 * `testbed_control.cpp` alone.
 */
#ifdef TARGET_TEST_BED

#ifndef TEST_DEF_HPP_
#define TEST_DEF_HPP_

#include <memory>

#include "tap/control/concurrent_command.hpp"
#include "tap/control/governor/governor_limited_command.hpp"
#include "tap/control/hold_command_mapping.hpp"
#include "tap/control/hold_repeat_command_mapping.hpp"
#include "tap/control/remote_map_state.hpp"
#include "tap/control/toggle_command_mapping.hpp"
#include "tap/control/trigger.hpp"
#include "tap/control/trigger_helpers.hpp"

#include "control/agitator/multi_shot_cv_command_mapping.hpp"

// #define USING_CHASSIS
// #define USING_TURRET
// #define USING_AGITATOR
// #define USING_HERO_AGITATOR
#define USING_FLYWHEEL
// #define USING_TWO_FLYWHEEL  // with USING_FLYWHEEL: test two flywheels instead of three
// #define USING_SIX_FLYWHEEL  // with USING_FLYWHEEL: test six flywheels instead of three

#include "control/dummy_subsystem.hpp"

#include "drivers_singleton.hpp"

src::robot::testbed::driversFunc drivers = src::robot::testbed::DoNotUse_getDrivers;
src::control::DummySubsystem dummySubsystem(drivers());

#ifdef USING_CHASSIS

#include "control/chassis/chassis_beyblade_command.hpp"
#include "control/chassis/chassis_drive_command.hpp"
#include "control/chassis/chassis_orient_drive_command.hpp"
#include "control/chassis/chassis_wiggle_command.hpp"
#include "control/chassis/constants/chassis_constants.hpp"
#include "control/chassis/holonomic_chassis_subsystem.hpp"
#include "control/turret/constants/turret_constants.hpp"

#endif

#ifdef USING_TURRET

#include "control/turret/algorithms/chassis_frame_turret_controller.hpp"
#include "control/turret/algorithms/world_frame_chassis_imu_turret_controller.hpp"
#include "control/turret/algorithms/world_frame_turret_imu_turret_controller.hpp"
#include "control/turret/constants/turret_constants.hpp"
#include "control/turret/cv/turret_cv_control_command.hpp"
#include "control/turret/turret_subsystem.hpp"
#include "control/turret/user/turret_user_control_command.hpp"

#endif

#ifdef USING_AGITATOR

#include "tap/control/setpoint/commands/move_unjam_integral_comprised_command.hpp"

#include "control/agitator/constant_velocity_agitator_command.hpp"
#include "control/agitator/constants/agitator_constants.hpp"
#include "control/agitator/manual_fire_rate_reselection_manager.hpp"
#include "control/agitator/set_fire_rate_command.hpp"
#include "control/agitator/unjam_spoke_agitator_command.hpp"
#include "control/agitator/velocity_agitator_subsystem.hpp"

#endif

#ifdef USING_HERO_AGITATOR
#include "tap/control/setpoint/commands/move_unjam_integral_comprised_command.hpp"

#include "control/governor/flywheel_on_governor.hpp"
#include "control/governor/ref_system_projectile_launched_governor.hpp"

// flywheel
#include "control/flywheel/dji_two_flywheel_subsystem.hpp"
#include "control/flywheel/flywheel_constants.hpp"
#include "control/flywheel/two_flywheel_run_command.hpp"

// agitator
#include "control/agitator/constant_velocity_agitator_command.hpp"
#include "control/agitator/constants/agitator_constants.hpp"
#include "control/agitator/set_fire_rate_command.hpp"
#include "control/agitator/unjam_spoke_agitator_command.hpp"
#include "control/agitator/velocity_agitator_subsystem.hpp"

// kicker
#include "control/kicker/constant_velocity_kicker_command.hpp"
#include "control/kicker/constants/kicker_constants.hpp"
#include "control/kicker/kicker_subsystem.hpp"
#include "control/kicker/kicker_subsystem_config.hpp"

#endif

#ifdef USING_FLYWHEEL

#include "control/flywheel/dji_six_flywheel_subsystem.hpp"
#include "control/flywheel/dji_three_flywheel_subsystem.hpp"
#include "control/flywheel/dji_two_flywheel_subsystem.hpp"
#include "control/flywheel/flywheel_adjustable_speed_command.hpp"
#include "control/flywheel/flywheel_constants.hpp"
#include "control/flywheel/three_flywheel_run_command.hpp"
#include "control/flywheel/two_flywheel_run_command.hpp"

// kicker, fed only once the flywheels are up to speed
#include "control/governor/flywheel_on_governor.hpp"
#include "control/kicker/constant_velocity_kicker_command.hpp"
#include "control/kicker/constants/kicker_constants.hpp"
#include "control/kicker/kicker_subsystem.hpp"

#endif

#endif

#endif