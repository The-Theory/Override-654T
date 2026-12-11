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

#include "macros.hpp"
#include "tide/control.hpp"
#include "tide/screen.hpp"

using namespace tide::btn;

////////////////////////////////////////////////////////////////

void disabled() {}
void competition_initialize() {}
void autonomous() {
	autoFlip = false;	// Only waitForToggle flips in an auton; the Y binding restores it after a driver-run test
	tide::screen::runAuton();
}

////////////////////////////////////////////////////////////////

void opcontrol() {
	tide::Control ctlr(controller);
	ctlr.when(L).bidir(winch)												// L1/L2 raise and lower the winch
		.when(X).macro(closeClaw)											// X closes the claw
		.when(R1).onlyIf(clawOpen).macro(trappedPickupMacro)				// R1 picks up with the claw open,
		.when(R1).onlyIf(clawShut).macro(scoreMacro)						// and scores once it's shut
		.when(LEFT).run(tide::screen::runSelected)							// LEFT runs the auton or tuner picked on the brain
		.when(Y).toggle(autoFlip, pros::competition::is_connected())		// Y toggles auto-flip, on from the start in a match
		.when(B).run(toggleRecording)										// B starts or stops recording
		.when(R2).hold(spinToggle)											// R2 spins the Toggle wheel while held
		.when(A).macro(raiseToPinHeight);									// A raises the claw to a cuppin's Pin

	while (true) {
		ctlr.update();
		chassis.curvature(ctlr.axis(LY), ctlr.axis(RX));
	}
}
