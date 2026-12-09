#pragma once

#include "robot.hpp"
#include "tide/control.hpp"
#include "tide/record.hpp"
#include "tide/screen.hpp"
#include <cmath>

////////////////////////////////////////////////////////////////
#pragma region Body ////////////////////////////////////////////
////////////////////////////////////////////////////////////////

const double PICKUP_SEATED = 2;		// [in] claw sensor reading when a piece is fully in; guess, tune at a crawl
const double CLAW_CLOSE_S  = 0.15;	// [s] claw takes to shut; guess, raise if fast pickups still close late
const int PICKUP_HEIGHT = 110;

// Claw control. Flip CLAW_CLOSE_MV, not the calls, if the motor's direction changes: replay and the sim read it
const int CLAW_CLOSE_MV = -12000;
inline bool closes(double mv) { return mv * CLAW_CLOSE_MV > 0; }
inline bool opens(double mv)  { return mv * CLAW_CLOSE_MV < 0; }

inline void stopClaw() 	{ claw.move_voltage(0);		 }
inline void closeClaw() { claw.move_voltage(CLAW_CLOSE_MV);  }
inline void openClaw() 	{ claw.move_voltage(-CLAW_CLOSE_MV); }

// Closes early by how far the robot drives in while the claw shuts, so it lands on a seated piece at any speed
inline bool pieceSeatsByClose(tide::Odom::Speeds& speed) {
	speed.update(chassis.getPose());
	return tide::Odom::inches(clawDistance) <= PICKUP_SEATED + std::max(0.0, speed.v) * CLAW_CLOSE_S;
}

inline void trappedPickupMacro() {
	tide::Odom::Speeds speed;
	while (!pieceSeatsByClose(speed)) {
		controller.rumble(".");
		openClaw();
		pros::delay(15);
		if (tide::stopAsked()) {
			stopClaw();
			return;
		}
	}

	closeClaw();
	winch.moveBy(PICKUP_HEIGHT);
}

inline void scoreMacro() {
	openClaw();
	winch.moveTo(0);
	pros::delay(750);
	stopClaw();
}

// Where the center sits with the back (Toggle wheel) flush on the wall under a Toggle
inline tide::Point flushOn(tide::Point toggle) {
	const tide::Point off = tide::toField(0, -BACK_BUMPER, tide::bearing({0, 0}, toggle));
	return {toggle.x + off.x, toggle.y + off.y};
}

// Heading with the back to a Toggle
inline double backTo(tide::Point toggle) { return std::fmod(tide::bearing(toggle, {0, 0}) + 360, 360); }

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Toggle //////////////////////////////////////////
////////////////////////////////////////////////////////////////

constexpr int TOGGLE_MV   = 12000; 	// max voltage for toggles
constexpr int TOGGLE_NEAR = 50;		// Proximity for toggles
constexpr double TOGGLE_HUE_SPAN = 25;	// [deg] either side of the alliance hue; narrower and a real face can miss it
constexpr double TOGGLE_MIN_SAT  = 0.25;	// Below this the hue is noise, as in dim light; too high and the alliance face never counts

inline bool spinToggle = false;	// Driver override of toggles
inline bool autoFlip   = false;	// Driver's auto flipping; never on before driver control in a match
inline bool flipNow    = false;	// waitForToggle wants the Toggle in reach flipped

// Whether color sensor clearly sees alliance color; anything unsure counts as not ours, so it flips
inline bool toggleShowsAlliance() {
	const double allianceHue = tide::screen::alliance() == tide::Alliance::RED ? 0 : 220;
	const double off = std::remainder(colorSensor.get_hue() - allianceHue, 360);
	return std::fabs(off) < TOGGLE_HUE_SPAN && colorSensor.get_saturation() >= TOGGLE_MIN_SAT;
}

// Whether a toggle is close enough
inline bool toggleInReach() {
	const std::int32_t near = colorSensor.get_proximity();
	return near != PROS_ERR && near >= TOGGLE_NEAR;	// Unplugged sensor never spins
}

// Check if an opp. toggle is within range
inline bool toggleNeedsFlip() {
	return toggleInReach() && !toggleShowsAlliance();
}

// Flips a toggle in reach to alliance color while autoFlip or waitForToggle asks
inline void autoToggle() {
	bool lit = false;
	while (true) {
		const bool inReach = toggleInReach();
		if (inReach != lit) colorSensor.set_led_pwm(inReach ? 100 : 0);  // Turn on light when near

		const bool flip = (autoFlip || flipNow) && lit && inReach && !toggleShowsAlliance();
		if (spinToggle || flip) activeToggle.move_voltage(TOGGLE_MV);
		else activeToggle.brake();

		lit = inReach;
		pros::delay(10);
	}
}

// Has autoToggle flip the Toggle in reach and waits for it; false on timeout
inline bool waitForToggle(int timeout = 3000) {
	const std::uint32_t start = pros::millis();
	flipNow = true;
	while (toggleNeedsFlip() && pros::millis() - start < timeout) pros::delay(10);
	flipNow = false;
	return !toggleNeedsFlip();
}

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Recording ///////////////////////////////////////
////////////////////////////////////////////////////////////////

// In autons.cpp, beside the steps a replay's grabs use
extern tide::Recorder recorder;	// What a driver recording keeps besides the drive
void toggleRecording();			// Driver: from the Skills start, starts a recording or ends and saves it

#pragma endregion
////////////////////////////////////////////////////////////////
