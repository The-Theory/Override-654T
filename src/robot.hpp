////////////////////////////////////////////////////////////////
// Codebase of 654T - Tsunami								  //
// Lake Travis High School, Texas, United States			  //
// VEX Override 2026-2027									  //
//															  //
// By Theo Hallgren, Ryan Koontz, and Sebastian Ditsch 		  //
// Using LemLib by Liam Teale								  //
// 															  //
// Source available on: github.com/The-Theory/Override-654T	  //
// under GPL-3.0 license									  //
////////////////////////////////////////////////////////////////

#pragma once

#include "main.h"			// IWYU pragma: keep
#include "lemlib/api.hpp"	// IWYU pragma: keep
#include "tide/mechanism.hpp"
#include "tide/odom.hpp"
#include "tide/mcl.hpp"
#include "tide/override.hpp"

////////////////////////////////////////////////////////////////
#pragma region Ports ///////////////////////////////////////////
////////////////////////////////////////////////////////////////

// Drivetrain
// Claw is the front
inline pros::MotorGroup	leftMotors ({ -8, -10 }, pros::MotorGearset::blue);
inline pros::MotorGroup rightMotors({  7,   9 }, pros::MotorGearset::blue);

// The IMU over- or under-counts turns by a percent or two, which bends every leg after a turn.
// Spin N full turns back onto a tile seam: IMU_SCALE = N·360 / the rotation it read (Info page θ change)
constexpr double IMU_SCALE = 1.0;
struct ScaledImu : pros::Imu {
	using pros::Imu::Imu;
	double get_rotation() const override { return pros::Imu::get_rotation() * IMU_SCALE; }
	double get_heading() const override { return std::fmod(std::fmod(get_rotation(), 360) + 360, 360); }
};

// Sensors
inline pros::Rotation 	verticalEncoder(5);
inline pros::Rotation 	horizontalEncoder(-12);
inline pros::Rotation 	winchEncoder(-14);
inline ScaledImu 	  	imu(13);
inline pros::Distance 	leftDistance(2);
inline pros::Distance 	rightDistance(3);
inline pros::Distance 	frontDistance(15);
inline pros::Distance 	backDistance(1);
inline pros::Optical  	colorSensor(6);
inline pros::Distance	clawDistance(4);

// Mechanisms
inline pros::Motor 		activeToggle(-17, pros::MotorGearset::green);
inline pros::Motor 		claw(-18, pros::MotorGearset::green);	// Reversed so + closes
inline pros::MotorGroup winchMotors({21, -20, -19}, pros::MotorGearset::blue);

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Mechanisms //////////////////////////////////////
////////////////////////////////////////////////////////////////

constexpr double LIFT_TOP    = 1200;	// winch [deg] top of travel since the regear; caps old-scale targets
constexpr double LIFT_LOADED = LIFT_TOP;	// winch [deg] the "FF up" run measures at: the highest the autons carry

inline tide::Mechanism winch(winchMotors, winchEncoder, {
	.kP		= 67.53,
	.kI		= 4.9110,
	.kD		= 619.0,
	.kG		= 1423,	// [mV]
}, {.min = 0, .max = LIFT_TOP});	// Boots resting on bottom


#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Control /////////////////////////////////////////
////////////////////////////////////////////////////////////////

inline pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Driver curves
inline lemlib::ExpoDriveCurve throttleCurve(
	3,		// deadband		[/127]
	10,		// min output	[/127]
	1.019	// expo gain
);
inline lemlib::ExpoDriveCurve steerCurve(
	3,		// deadband		[/127]
	10,		// min output	[/127]
	1.019	// expo gain
);

inline lemlib::Drivetrain drivetrain(
	&leftMotors,
	&rightMotors,
	11.4173,					// track width [in]
	lemlib::Omniwheel::NEW_275,
	450,						// [rpm]
	2							// horizontal drift	all omni wheels: they slide sideways, so curves go slower
);

// Odometry
constexpr float TRACKING_WHEEL = lemlib::Omniwheel::NEW_2;	// [in] diameter
constexpr float TRACKING_WHEEL_H = lemlib::Omniwheel::NEW_275;	// [in] diameter, horizontal
inline lemlib::TrackingWheel verticalWheel(&verticalEncoder, TRACKING_WHEEL, 0.40);	// Offset tuner 2026-12-01: cw 0.17, ccw 0.64
inline lemlib::TrackingWheel horizontalWheel(&horizontalEncoder, TRACKING_WHEEL_H, -2.83);	// Offset tuner 2026-12-01: cw and ccw agree; tape said 2.1, the pivot isn't the frame's middle
inline lemlib::OdomSensors sensors(
	&verticalWheel, nullptr, 
	&horizontalWheel, nullptr,
	&imu
);

// Chassis PID
inline lemlib::ControllerSettings lateralController(
	9.826,		// kP
	0.28795,	// kI
	233.55,		// kD
	6,			// anti windup		[in] wider pushes the robot on after it should be slowing
	1,			// small error		[in]
	100,		// small timeout	[ms]
	1.5,		// large error		[in] wider counts a friction stall short of the target as arrived
	500,		// large timeout	[ms]
	0			// slew
);
inline lemlib::ControllerSettings angularController(
	0.883,		// kP
	0.03169,	// kI
	16.41,		// kD
	20,			// anti windup		[deg] integral pushes through turn friction once this close
	1,			// small error		[deg]
	100,		// small timeout	[ms]
	3,			// large error		[deg]
	500,		// large timeout	[ms]
	0			// slew
);

inline lemlib::Chassis chassis(drivetrain, lateralController, angularController, sensors);

// Tracking center to each bumper [in], tape-measured 2026-11-28
constexpr double FRONT_BUMPER = 8.1;	// Claw end
constexpr double BACK_BUMPER  = 7.2;	// Toggle wheel end
constexpr double CLAW         = 7;	// Middle of a held cuppin

// Offsets from the tracking center
inline tide::Odom odom(chassis, leftMotors, rightMotors, verticalEncoder, {
	// sensor			right [in]	forward [in]	facing
	// Tape-measured 2026-11-28
	{leftDistance,		-5.55,		-1.8,			tide::dir::WEST},
	{rightDistance,		 5.55,		-1.8,			tide::dir::EAST},
	{frontDistance,		-5.2,		 1.3,			tide::dir::NORTH},
	{backDistance,		 0,			 0.1,			tide::dir::SOUTH},
}, {
	.toolForward   = CLAW,	// [in] lands the held cuppin on target

	// Paste the Tune page's "FF down" / "FF up" results; until then moves use LemLib's PID and Replay won't run
	.lateral       = {1150, 149.52, 20.74},	// [mV], [mV per in/s], [mV per in/s²]; measured 2026-12-08
	.lateralLoaded = {1161, 146.62, 20.09},
	.angular       = {1495, 15.85, 2.21},	// per deg
	.angularLoaded = {1507, 17.74, 2.82},
	.load          = [] { return winch.position() / LIFT_LOADED; },
});

// Pulls odom toward where the distance sensors say the walls are; mcl.enabled = false turns it off
inline tide::Mcl mcl(chassis, odom, tide::override::beamStops(), tide::override::beamPosts());

// Claw's piece sensor, looking out the front; guess: at the mouth. Measure like odom's mounts
inline const tide::DistanceMount clawMount = {clawDistance, 0, FRONT_BUMPER, 0};

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Startup /////////////////////////////////////////
////////////////////////////////////////////////////////////////

inline void initRobot() {
	claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
	activeToggle.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	colorSensor.set_integration_time(20);  // Refresh rate on color sensor
	chassis.calibrate();
	mcl.start();
	winch.start();
}

#pragma endregion
////////////////////////////////////////////////////////////////
