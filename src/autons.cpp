#include "macros.hpp"
#include "tide/autotune.hpp"
#include "tide/override.hpp"
#include "tide/screen.hpp"
#include <algorithm>
#include <optional>
#include <cstdio>

using namespace tide::dir;
using namespace tide::override;
using tide::Wall;

////////////////////////////////////////////////////////////////
#pragma region Steps ///////////////////////////////////////////
////////////////////////////////////////////////////////////////
// One thing each, few arguments. A field that differs is handled by what the robot
// senses, not by offsets; routines compose these instead of growing flags

constexpr double STANDOFF      = 8;		// [in] tool stops this short of a piece or goal, then finishes slowly
constexpr int    CREEP_MV      = 3000;	// slow enough to stop on the claw sensor
constexpr int    GRAB_MM       = 85;	// claw sensor reading once a piece is in the mouth
constexpr int    GRAB_MS       = 300;	// keeps backing while the claw closes, so the piece seats
constexpr double SCORE_BACKOFF = 8;		// [in] clear of the stack before turning


constexpr int    SQUARE_MV     = 4000;	// push that squares the bumper on a wall without bouncing off
constexpr int    LOADER_LIFT   = 70;	// winch [deg] lifts a Match Load over the opening's lip before pulling out
constexpr double LOADER_PULL   = 6;		// [in] out of the Loader before turning

constexpr int CLEAR[] = {300, 600, 900, 1200};	// winch [deg] to carry a piece over a goal with 0, 1, 2, 3 Pins on it

bool clawSeesPiece() { return clawDistance.get_distance() < GRAB_MM; }

// Where the claw sensor sees the piece meant to be at nominal: the scanned object nearest it, so a
// shifted piece or robot still lines up, and neighbors (wall Cups) aren't mistaken for it
tide::Point spotted(tide::Point nominal) {
	constexpr double SWEEP = 20;		// [deg] either side
	constexpr double PIECE_R = 1.55;	// [in] Pin flange / Cup rim
	constexpr double TRUST = 3;			// [in] further off than this is something else
	const std::vector<tide::Point> seen = odom.scan(clawMount, SWEEP, PIECE_R);
	const tide::Point* best = nullptr;
	for (const tide::Point& p : seen)
		if (!best || std::hypot(p.x - nominal.x, p.y - nominal.y) < std::hypot(best->x - nominal.x, best->y - nominal.y)) best = &p;
	if (!best || std::hypot(best->x - nominal.x, best->y - nominal.y) > TRUST) {
		std::printf("Scan at (%.1f, %.1f): nothing near, using the nominal spot\n", nominal.x, nominal.y);
		return nominal;
	}
	std::printf("Scan at (%.1f, %.1f): piece %+.1f, %+.1f in off\n", nominal.x, nominal.y, best->x - nominal.x, best->y - nominal.y);
	return *best;
}

// Drives straight onto target until the claw sees a piece, then grabs; false if nothing showed up
bool driveOnto(tide::Point target) {
	odom.approachStraight(target, STANDOFF);
	const bool seen = odom.creep(CREEP_MV, clawSeesPiece);
	closeClaw();
	odom.creep(CREEP_MV, [] { return false; }, GRAB_MS);
	if (!seen) std::printf("Grab at (%.1f, %.1f) FAILED: claw saw nothing\n", target.x, target.y);
	return seen;
}

// Picks up a piece off the tiles
// - heading: robot facing at pickup, for pieces boxed in by a goal or wall; else straight from where it is
bool grab(tide::Point piece, std::optional<double> heading = {}) {
	openClaw();
	if (heading) odom.approach(piece, *heading, STANDOFF);
	else         odom.approachStraight(piece, STANDOFF);
	return driveOnto(spotted(piece));	// Line up on where it really is
}

// Grabs the next Match Load in a Loader's bottom opening, driving in square to the wall. No scan: the
// tube centers the piece, and its sides would read as objects
bool intoLoader(tide::Point loader) {
	openClaw();
	odom.approach(loader, WEST, STANDOFF);
	odom.wallReset(loader.y < 0 ? Wall::AUDIENCE : Wall::FAR);	// Lines up on the tube
	return driveOnto(loader);
}

// Next Match Load out of a Loader, lifted over the opening's lip and pulled clear
bool grabLoad(tide::Point loader) {
	const bool got = intoLoader(loader);
	winch.moveTo(LOADER_LIFT);
	pros::delay(100);
	//odom.moveBy(-LOADER_PULL); //might not be needed
	return got;
}

// Drives the held piece onto the goal, drops it, backs away
// - heading: robot facing on the goal; else straight from where it is
void score(tide::Point goal, std::optional<double> heading = {}) {
	double height = winch.position();
	if (heading) odom.approach(goal, *heading, 0);
	else         odom.approachStraight(goal, 0);
	winch.moveTo(100);
	pros::delay(250+height);
	openClaw();
	odom.moveBy(-SCORE_BACKOFF);
	winch.moveTo(70);
	stopClaw();
}

// Back squared and pressed on the Toggle behind until it shows our color; also resets the
// coordinate across that wall and the heading
void pressToggle(tide::Point toggle) {
	const tide::Point flush = flushOn(toggle);
	//odom.pushUntilStall(-SQUARE_MV, 800, 150); According to team overlords this is no longer needed
	const lemlib::Pose at = chassis.getPose();
	const bool wallAlongX = std::fabs(toggle.y) > std::fabs(toggle.x);
	chassis.setPose(wallAlongX ? at.x : flush.x, wallAlongX ? flush.y : at.y, backTo(toggle));
	//odom.moveBy(-2, 0, 0, 500, {}, true);	// Keep pressing while it flips.  Same thing as line 105
	waitForToggle();
}

// Set down centered on a Toggle, back to it, holding the preload
void startOnToggle(tide::Point toggle) {
	closeClaw();
	const tide::Point flush = flushOn(toggle);
	chassis.setPose(flush.x, flush.y, backTo(toggle));
	pressToggle(toggle);
}

void driveForward(int speed = 0, int time = 0){ //truly a refined craft
	chassis.arcade(speed, 0);
	pros::delay(time);
	chassis.arcade(0, 0);
}

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Recording ///////////////////////////////////////
////////////////////////////////////////////////////////////////

constexpr double SNAP_IN = 8;	// [in] a recorded grab this close to a named spot happens at that spot

// Each spot and its twin on the far half, rotated 180°, since Skills uses the whole field
std::vector<tide::Point> bothHalves(std::initializer_list<tide::Point> red) {
	std::vector<tide::Point> all(red);
	for (const tide::Point p : red) all.push_back({-p.x, -p.y});
	return all;
}

// Not crosses: their Pins lie off the spot
const std::vector<tide::Point> CUPPINS = bothHalves({cuppin::RED_WALL_S, cuppin::RED_WALL_N, cuppin::AUDIENCE_WALL_W,
	cuppin::AUDIENCE_WALL_E, cuppin::DIAGONAL_INNER, cuppin::DIAGONAL_OUTER, cuppin::MIDFIELD_W, cuppin::MIDFIELD_S});
const std::vector<tide::Point> LOADERS = {loader::S, loader::N};	// intoLoader squares on the red wall

// The spot within SNAP_IN of the claw, if there is one
std::optional<tide::Point> nearClaw(const std::vector<tide::Point>& spots) {
	const lemlib::Pose pose = chassis.getPose();
	const tide::Point tool = tide::toField(0, CLAW, pose.theta);
	for (const tide::Point& s : spots)
		if (std::hypot(s.x - pose.x - tool.x, s.y - pose.y - tool.y) < SNAP_IN) return s;
	return {};
}

// Claw on playback. A recorded grab the claw doesn't see here gets a short creep first; if that
// misses, small errors have piled up along the path, so at a named spot the grab happens at that spot
// on this field, found by the claw sensor (and the wall, at a Loader), and anywhere else by a scan
// ahead of the mouth. Drops stay where recorded: the winch has set the piece on the goal by then
double replayClawWas = tide::MAX_VOLTAGE;	// The preload is already held when playback starts
void replayClaw(double mv) {
	double& was = replayClawWas;
	const double heading = chassis.getPose().theta;	// As recorded: the replay got to the spot first
	if (closes(mv) && !closes(was) && !clawSeesPiece() && !odom.creep(CREEP_MV, clawSeesPiece, 600)) {
		if (const auto load = nearClaw(LOADERS)) intoLoader(*load);
		else if (const auto piece = nearClaw(CUPPINS)) grab(*piece, heading);
		else {
			const lemlib::Pose pose = chassis.getPose();
			const tide::Point ahead = tide::toField(0, FRONT_BUMPER + 2, pose.theta);
			driveOnto(spotted({pose.x + ahead.x, pose.y + ahead.y}));
		}
	}
	claw.move_voltage(mv);
	was = mv;
}

tide::Recorder recorder(odom, chassis, {
	{"claw",   [] { return double(claw.get_voltage()); }, replayClaw, 1000, true},
	{"winch",  [] { return winch.position(); },           [](double at) { winch.moveTo(at); }, 20},
	{"toggle", [] { return double(activeToggle.get_voltage() > 0); }, [](double on) { spinToggle = on > 0.5; }},
});

// Back squared on the Q1 Toggle's wall and the pose set there, the same way for a recording and its
// replay: a start crooked by even a degree turns the whole path
void squareOnQ1() {
	const tide::Point start = flushOn(toggle::Q1);
	chassis.setPose(start.x, start.y, backTo(toggle::Q1));	// Roughly there before the push
	odom.pushUntilStall(-SQUARE_MV, 800, 150);
	chassis.setPose(start.x, start.y, backTo(toggle::Q1));	// Exactly, now squared: the push turned a crooked start straight
}

void toggleRecording() {
	if (recorder.recording()) {
		recorder.stop();
		return;
	}
	squareOnQ1();	// Driver Skills starts where the Skills auton does
	recorder.start("skills");
}

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Sections ////////////////////////////////////////
///////////////////////////////////////////////////////////////
// Pieces of routines; not on the selector

// Q1 Toggle, preload and both diagonal cuppins on the Q1 alliance goal; ends holding the outer one
void leftBase() { 
	startOnToggle(toggle::Q1);
	closeClaw();
	winch.moveTo(300);
	//go to goal
	chassis.moveToPoint(-48, 0, 1200, {}, false); //to goal kinda slowly
	odom.turnTo(180, 900);
	chassis.moveToPoint(-48, -24, 1000, {}, false);
	//score preload in q1 goal
	winch.moveTo(100);
	pros::delay(200);
	openClaw();
	//odom.turnTo(180, 700); //south and delay
	odom.wallReset(Wall::RED);
	odom.moveBy(-SCORE_BACKOFF);
	stopClaw();
	//go to first cuppin
	//odom.aim(cuppin::DIAGONAL_INNER, 1000, {.minSpeed = 50}, false);
	chassis.turnToPoint(-24, -24, 1500);
	winch.moveTo(60);
	odom.moveBy(18); //drive up full speed
	driveForward(25, 500); //slower
	closeClaw();
	//go to goal and score
	winch.moveTo(350);
	chassis.turnToPoint(-48, -24, 1500);
	chassis.moveToPoint(-48, -24, 1500);
	winch.moveTo(100);
	odom.wallReset(Wall::RED);
	openClaw();
	odom.moveBy(-SCORE_BACKOFF-2);
	stopClaw();
	//go to second cuppin
	chassis.turnToPoint(-48, -48, 1500, {.minSpeed = 50}, false);
	winch.moveTo(60);
	odom.moveBy(22);
	driveForward(25, 400);
	closeClaw();
	driveForward(25, 200);
	//go to goal and score
	winch.moveTo(550);
	odom.turnTo(355, 1000);
	odom.moveBy(17);
	winch.moveTo(100);
	pros::delay(500);
	openClaw();
	

	/*
	grab(cuppin::DIAGONAL_INNER);
	winch.moveTo(CLEAR[1]);
	score(goal::Q1_ALLIANCE, WEST);

	grab(cuppin::DIAGONAL_OUTER);
	winch.moveTo(CLEAR[2]);
	*/
}

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Routines ////////////////////////////////////////
////////////////////////////////////////////////////////////////
// Full autons, picked on the selector

void xAuton(tide::Alliance) { //sebcode 12/21
	startOnToggle(toggle::Q2);
	closeClaw();
	winch.moveTo(300);

	chassis.moveToPoint(0, -48, 1200, {}, false); //to goal kinda slowly
	odom.turnTo(270, 900);
	chassis.moveToPoint(-24, -48, 1000, {}, false);
	//odom.approach(goal::Q2_ALLIANCE, WEST, 7); 
	//chassis.moveToPose(-24, -52, 270, 10000, {.minSpeed = 50, .earlyExitRange = 2}); //drops the winch randomly
	winch.moveTo(0);
	odom.turnTo(270, 500); //truly facing west, also delay
	openClaw();
	pros::delay(100);
	odom.moveBy(-SCORE_BACKOFF);
	stopClaw();

	//pickup 1st wall cuppin
	//grab(cuppin::AUDIENCE_WALL_W);
	odom.turnTo(225, 1000);
	winch.moveTo(70);
	chassis.arcade(80, 0); //slap in 80 forward, 0 turn
	pros::delay(1100);
	chassis.arcade(0, 0);
	closeClaw();

	//try to get out
	chassis.swingToHeading(225, DriveSide::LEFT, 1000); //left side locked so no scraping
	pros::delay(400); //test, can remove
	odom.turnTo(270, 1000);
	winch.moveTo(330); //face west
	odom.moveBy(-19);

	//score in goal
	odom.turnTo(295, 600);
	chassis.moveToPoint(-24, -48, 1000, {}, false);
	winch.moveTo(0);
	odom.turnTo(270, 800); //truly facing west, also delay
	openClaw();
	odom.moveBy(-SCORE_BACKOFF);
	stopClaw();

}

void leftAuton(tide::Alliance) {
	leftBase();
	odom.moveBy(-SCORE_BACKOFF);
	stopClaw();
}
void skillsAuton(tide::Alliance) {
	leftBase();
	stopClaw();
	winch.moveTo(70);
	for (int a = 1; a <= 2; a++) {
		chassis.moveToPoint(-48, -60, 1500, {.forwards=false, .minSpeed = 80}, false);
		odom.turnTo(270);
		openClaw();
		// The drive team loads a Pin, a Pin, then a Cup + Pin: the Q2 goal has no Cup to hold a Cup + Pin yet
		grabLoad(loader::S);
		odom.moveBy(-15);
		odom.turnTo(0);
		winch.moveTo(1050); //slightly less than clear 3
		score(goal::Q1_ALLIANCE, NORTH);
	}
	/*for (int height : {CLEAR[0], CLEAR[1]}) {
		grabLoad(loader::S);
		winch.moveTo(height);
		score(goal::Q2_ALLIANCE, EAST - 30);			// Driving in from the Loader side, clear of the wall cuppin
	}*/
	/// Q2 Toggle, then park in Midfield //////////////////////
	//chassis.moveToPoint(-30, -35, 1500, {}, false);	// North of the Q2 goal
	//chassis.moveToPoint(0, -35, 1500, {}, false);
	odom.turnTo(NORTH);
	chassis.moveToPoint(-48, -60, 1500, {.forwards = false, .minSpeed = 75}, false);
	odom.wallReset(Wall::AUDIENCE);
	//toggle and go to middle
	odom.turnTo(EAST);
	chassis.moveToPoint(0, -60, 2000, {.minSpeed = 75}, false);
	odom.turnTo(NORTH);
	chassis.moveToPoint(0, flushOn(toggle::Q2).y - 3, 1500, {.forwards = false}, false);
	pressToggle(toggle::Q2);
	chassis.moveToPoint(0, 0, 1500, {}, false); 
}

// The last driver recording, played back from the Skills start
double replayPulled = 0, replayTurned = 0;	// How far MCL moved the pose during the last replay

void replayAuton(tide::Alliance) {
	squareOnQ1();
	replayClawWas = tide::MAX_VOLTAGE;
	const double pulled = mcl.pulled(), turned = mcl.turned();
	recorder.replay("skills");
	replayPulled = mcl.pulled() - pulled;
	replayTurned = mcl.turned() - turned;
	std::printf("replay: MCL moved the pose %.1f in, %.1f°\n", replayPulled, replayTurned);
}

void testAuton(tide::Alliance) {
	// odom.moveBy(24);
}

void blankAuto(tide::Alliance) {}

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Tuning //////////////////////////////////////////
////////////////////////////////////////////////////////////////

std::string tuneWinch() {
	// Starts held at mid-travel, so the relay never runs up from the bottom at full swing and overshoots;
	// swings around the current kG, so up and down are even from the first cycle
	constexpr double MID = LIFT_TOP / 2;
	winch.moveTo(MID);
	pros::delay(1500);
	const tide::TuneResult result = tide::autotune("winch", tide::mechanismPlant(winch),
		{.setpoint = MID, .amplitude = 3'000, .maxDeviation = 400, .hysteresis = 2, .bias = winch.getGains().kG});
	winch.moveTo(0);
	return result.summary;
}

// Needs ~2 ft clear around the robot
std::string tuneAngular() {
	return tide::autotune("angular", tide::angularPlant(leftMotors, rightMotors, imu), 
		{.setpoint = 0, .amplitude = 8000, .maxDeviation = 45}).summary;
}

// Needs ~1 ft clear in front and behind. A big swing so it measures driving, not friction
std::string tuneLateral() {
	return tide::autotune("lateral", tide::lateralPlant(leftMotors, rightMotors, verticalEncoder, TRACKING_WHEEL),
		{.setpoint = 0, .amplitude = 7000, .maxDeviation = 12, .hysteresis = 0.25, .rule = tide::TuneRule::SOME_OVERSHOOT}).summary;
}

// Spins 5 turns in place each way; paste each offset into verticalWheel / horizontalWheel
std::string tuneOffset() {
	return tide::trackingOffset(leftMotors, rightMotors, imu, {
		{"Vertical",   verticalEncoder,   TRACKING_WHEEL},
		{"Horizontal", horizontalEncoder, TRACKING_WHEEL_H},
	});
}

// Drive and turn feedforward, lift down then up, since a raised lift is more inertia.
// ~2 ft clear front and back; paste each into the matching tide::Feedforward
std::string characterizeAt(int lift) {
	winch.moveTo(lift);
	pros::delay(1500);
	const char* pose = lift == 0 ? "down" : "up";
	char lateral[16], angular[16];
	std::snprintf(lateral, sizeof(lateral), "lateral-%s", pose);
	std::snprintf(angular, sizeof(angular), "angular-%s", pose);
	std::string out = tide::characterize(lateral, tide::lateralPlant(leftMotors, rightMotors, verticalEncoder, TRACKING_WHEEL));
	out += tide::characterize(angular, tide::angularPlant(leftMotors, rightMotors, imu));
	winch.moveTo(0);
	return out;
}
std::string ffLiftDown() { return characterizeAt(0); }
std::string ffLiftUp()   { return characterizeAt(LIFT_LOADED); }

// Facing a wall a few inches off it, room to spin; after Mounts. Paste into FRONT_BUMPER / BACK_BUMPER
std::string tuneBumpers() { return odom.measureBumpers(0); }

// Back a few inches from a wall, room to spin; paste the results into odom's mounts
std::string tuneMounts() {
	constexpr double SENSOR_WIDTH = 11.22047;	// [in]
	return odom.measureMounts(0, 1, SENSOR_WIDTH, -6000, 10);	// 10" off: the claw end's corners swing wide
}

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region SelectorScreen //////////////////////////////////
////////////////////////////////////////////////////////////////

// Auton page
const std::vector<tide::screen::Auton> autons = {
	{"Left", leftAuton},
	{"X auton", xAuton},
	{"Skills",	skillsAuton},	// Skills only - crosses Auton Line
	{"Replay",	replayAuton},	// Last driver recording (B in driver control), from the Skills start
	{"Test",	testAuton},		// For testing only
	{"Blank", 	blankAuto},		// Does nothing except toggle
};

// Tune page
const std::vector<tide::screen::Tuner> tuners = {
	{"Winch",      tuneWinch},
	{"Angular",    tuneAngular},
	{"Lateral",    tuneLateral},
	{"Offset",     tuneOffset},
	{"Mounts",     tuneMounts},
	{"Bumpers",    tuneBumpers},
	{"FF down",    ffLiftDown},
	{"FF up",      ffLiftUp},
	{"Send rec",   [] { return std::string(recorder.send("skills") ? "Sent skills\n" : "Nothing recorded\n"); }},	// To tools/recording.py on the laptop
};

// Info page
std::string robotInfo() {
	using tide::screen::hottest;
	using tide::screen::inches;
	const lemlib::Pose pose = chassis.getPose();
	const tide::Odom::TrackReport& track = odom.lastTrack();
	char text[800];
	std::snprintf(text, sizeof(text),
		"Pose\tx %.1f\ty %.1f\theading %.1f°\n"
		"MCL\t±%.1f\t±%.1f in\t%d beams\n"
		"Replay\toff %.1f in, worst %.1f\theading %.1f°, worst %.1f°\tMCL moved %.1f in %.1f°\n"
		"Distance\tL %s in\tR %s in\n"
		"\tF %s in\tB %s in\tclaw %d mm\n"
		"Winch\t%.0f°\n"
		"Toggle\thue %.0f°\tnear %d\t%s\n"
		"Temps\tdrive %.0f °C\twinch %.0f °C\tclaw %.0f °C",
		pose.x, pose.y, pose.theta,
		mcl.spread().x, mcl.spread().y, mcl.readingsUsed(),
		track.meanIn(), track.worstIn, track.meanDeg(), track.worstDeg, replayPulled, replayTurned,
		inches(leftDistance).c_str(), inches(rightDistance).c_str(),
		inches(frontDistance).c_str(), inches(backDistance).c_str(), clawDistance.get(),
		winch.position(),
		colorSensor.get_hue(), colorSensor.get_proximity(), toggleShowsAlliance() ? "ours" : "not ours",
		std::max(hottest(leftMotors), hottest(rightMotors)), hottest(winchMotors), claw.get_temperature());
	return text;
}

void initialize() {
	recorder.builtIn("skills",
#include "recordings/skills.inc"	// tools/recording.py writes it from the terminal
	);
	tide::screen::init(autons, tuners, robotInfo, {"Nanny"});
	initRobot();
	pros::Task{autoToggle}; // Start autoToggling
}

#pragma endregion
////////////////////////////////////////////////////////////////
