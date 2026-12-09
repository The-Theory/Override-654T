#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <random>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#ifdef __EMSCRIPTEN__
#include <emscripten/fiber.h>
#endif

// Off-brain stand-in for the robot and field: fake PROS devices read and write this, physics moves it
namespace sim {

////////////////////////////////////////////////////////////////
#pragma region Scheduler ///////////////////////////////////////
////////////////////////////////////////////////////////////////

/**
 * PROS tasks on sim time. Only one task runs at a time, and time only moves once every task
 * is waiting in delay(), so runs are deterministic. Tasks are threads passing a baton on the
 * desktop and Asyncify fibers in the browser; everything else is shared.
 */
class Scheduler {
public:
	std::uint32_t now = 0;	// [ms]

	// Returns the task's handle, for notify()
	void* spawn(std::function<void()> fn) {
		auto task = std::make_unique<Task>();
		task->wake = now;
		task->fn = std::move(fn);
		Task* handle = task.get();
		start(handle);
		tasks.push_back(std::move(task));
		return handle;
	}

	// PROS task notifications: a count per task, which the task takes for itself
	void notify(void* task) { notes[task]++; }
	std::uint32_t take() { return std::exchange(notes[current], 0); }

	// From inside a task
	void delay(std::uint32_t ms) {
		current->wake = now + ms;
		suspend();
	}

	// Runs tasks until done(), stepping the world 1 ms at a time between them
	void run(const std::function<bool()>& done, const std::function<void()>& step) {
		while (!done()) {
			Task* next = nullptr;
			for (auto& t : tasks)
				if (!t->finished && (!next || t->wake < next->wake)) next = t.get();
			if (!next) return;
			while (now < next->wake && !done()) {
				step();
				now++;
			}
			if (done()) return;
			resume(next);
		}
	}

private:
	struct Task;
	std::vector<std::unique_ptr<Task>> tasks;
	Task* current = nullptr;
	std::map<const void*, std::uint32_t> notes;

	static void body(Task* t) {
		t->fn();
		t->finished = true;
	}

#ifdef __EMSCRIPTEN__
	static constexpr std::size_t C_STACK = 256 * 1024, ASYNC_STACK = 128 * 1024;

	struct Task {
		std::uint32_t wake = 0;
		bool finished = false;
		std::function<void()> fn;
		emscripten_fiber_t fiber;
		std::vector<char> cStack = std::vector<char>(C_STACK), asyncStack = std::vector<char>(ASYNC_STACK);
		Scheduler* owner;
	};

	emscripten_fiber_t mainFiber;
	std::vector<char> mainStack = std::vector<char>(ASYNC_STACK);
	bool mainReady = false;

	// A fiber's entry must never return, so a finished task parks itself on main for good
	static void entry(void* arg) {
		Task* t = static_cast<Task*>(arg);
		body(t);
		t->owner->suspend();
	}

	void start(Task* t) {
		t->owner = this;
		emscripten_fiber_init(&t->fiber, entry, t, t->cStack.data(), C_STACK, t->asyncStack.data(), ASYNC_STACK);
	}

	void resume(Task* t) {
		if (!mainReady) {
			emscripten_fiber_init_from_current_context(&mainFiber, mainStack.data(), ASYNC_STACK);
			mainReady = true;
		}
		current = t;
		emscripten_fiber_swap(&mainFiber, &t->fiber);
	}

	void suspend() {
		Task* self = current;
		current = nullptr;
		emscripten_fiber_swap(&self->fiber, &mainFiber);
	}
#else
	struct Task {
		std::uint32_t wake = 0;
		bool finished = false;
		std::function<void()> fn;
		std::condition_variable cv;
	};

	std::mutex m;
	std::condition_variable mainCv;

	void start(Task* t) {
		std::thread([this, t] {
			{
				std::unique_lock lock(m);
				t->cv.wait(lock, [&] { return current == t; });
			}
			body(t);
			std::lock_guard lock(m);
			current = nullptr;
			mainCv.notify_one();
		}).detach();	// Background loops never end; the process exits around them
	}

	void resume(Task* t) {
		std::unique_lock lock(m);
		current = t;
		t->cv.notify_one();
		mainCv.wait(lock, [&] { return current == nullptr; });
	}

	void suspend() {
		std::unique_lock lock(m);
		Task* self = current;
		current = nullptr;
		mainCv.notify_one();
		self->cv.wait(lock, [&] { return current == self; });
	}
#endif
};

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region Devices /////////////////////////////////////////
////////////////////////////////////////////////////////////////

enum Brake { COAST, BRAKE, HOLD };

struct Motor {
	int    mv        = 0;		// commanded, as the robot code sees it
	Brake  brake     = COAST;
	double cartridge = 200;		// free speed [rpm]
	double rpm       = 0;
	double degrees   = 0;
};

struct Rotation {
	double centideg = 0;
	double velocity = 0;		// [centideg/s]
};

// Where a distance sensor really sits, from the tracking center
struct Mount {
	double right, forward;		// [in]
	double facing;				// [deg] clockwise from robot front
};

// A motor-driven arm or lift read by a rotation sensor
struct Joint {
	std::vector<std::int8_t> ports;
	int    sensor;
	double sensorPerMotor = 1;		// sensor degrees per motor degree
	double gravityMv      = 0;		// voltage gravity takes back while lifted
	double min            = -INFINITY;	// hard stops [sensor deg]
	double max            = INFINITY;
	double angle          = 0;
	double velocity       = 0;		// [sensor deg/s]
};

struct Frame {
	double t, x, y, theta;			// truth
	double ox, oy, otheta;			// what odom thinks
};

#pragma endregion
////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////
#pragma region World ///////////////////////////////////////////
////////////////////////////////////////////////////////////////

inline double toRad(double degrees) { return degrees * std::numbers::pi / 180; }

class World {
public:
	Scheduler sched;
	std::map<int, Motor> motors;
	std::map<int, Rotation> rotations;
	std::map<int, Mount> mounts;
	std::vector<Joint> joints;

	// Robot truth; set from the robot's own config, override in src/sim.hpp
	double halfField = 70.2;		// center to inside of the perimeter [in]
	double width = 18;				// footprint [in]
	double front = 9, back = 9;		// [in] from the tracking center
	double driveTau = 0.25;			// [s] drive speed time constant; lower is snappier
	double liftTau  = 0;			// [s] added to driveTau with the first joint at its top: a raised lift is more inertia
	double driveStiction = 1200;	// [mV] friction eats this much of a side's voltage, so less doesn't move it
	double trackWidth = 12, wheelDiameter = 3.25, wheelRpm = 450;
	double topSpeed = 0;			// [in/s] at 12 V with no friction; 0 takes it from wheelRpm and wheelDiameter
	std::vector<std::int8_t> left, right;
	int    trackingPort = 0;
	double trackingDiameter = 2, trackingOffset = 0;	// [in] + right of center
	int    sidePort = 0;								// horizontal tracking wheel, if any
	double sideDiameter = 2, sideOffset = 0;			// [in] + ahead of center
	double lateralGrip = INFINITY;	// [in/s²] most sideways acceleration the wheels hold before the robot slides out of a curve
	double imuDrift = 0;			// [deg/s]
	double wheelScale = 1;			// tracking wheel's real diameter over the configured one
	double noise = 1;				// --noise: scales shake()'s random friction and sensor errors; 1 is a guess at a real robot, 0 runs clean

	// Field Elements standing on the tiles, like Loaders: the robot stops on them and so do distance beams
	struct Block { double minX, maxX, minY, maxY; };
	std::vector<Block> blocks;

	// How the real world differs from what the auton assumes, for --setup and --distance-scale
	double setupRight = 0, setupBack = 0, setupTheta = 0;	// [in, deg] where the robot really sits, past where the auton's first setPose says, robot-relative: back is off the wall it faces
	double distanceScale = 1;						// distance sensors read this times the true range

	// Pose: LemLib frame, heading clockwise from +y [deg]
	double x = 0, y = 0, theta = 0;
	double odomX = 0, odomY = 0, odomTheta = 0;	// written by the fake chassis, for the log
	double imuOffset = 0;
	bool   placed = false;

	// Set by the game layer (game.hpp); empty without one, like in check.cpp
	std::function<void()> game;	// after each physics ms
	std::function<std::pair<double, std::int32_t>(int port)> optical;	// hue [deg], proximity 0-255
	std::function<std::int32_t(int port)> pieceDistance;	// [mm] to a piece, or -1 if that port doesn't see pieces
	std::function<double(double sx, double sy, double dx, double dy)> clutter;	// [in] a beam from (sx, sy) along (dx, dy) goes before hitting a Goal or piece

	std::vector<Frame> frames;
	std::vector<std::pair<double, std::string>> events;
	std::uint32_t logStart = 0;

	Motor& motor(int port) { return motors[std::abs(port)]; }
	Rotation& rotation(int port) { return rotations[std::abs(port)]; }

	// First setPose puts the robot there, like setting it on the tiles; later ones only move odom
	void place(double px, double py, double heading) {
		if (placed) return;
		placed = true;
		imuOffset -= heading + setupTheta - theta;	// IMU reading doesn't jump
		const double h = toRad(heading);
		x = px + setupRight * std::cos(h) - setupBack * std::sin(h);
		y = py - setupRight * std::sin(h) - setupBack * std::cos(h);
		theta = heading + setupTheta;
	}

	double imu() const { return theta + imuOffset + imuDrift * sched.now / 1000.0; }

	// Draws this run's friction and sensor errors from seed, each σ times noise; after the robot's config, which it scales
	void shake(unsigned seed) {
		if (noise <= 0) return;
		rng.seed(seed);
		auto off = [&](double sigma) { return std::normal_distribution<double>(0, sigma * noise)(rng); };
		for (int side = 0; side < 2; side++) {
			sideGrip[side]     = 1 + off(0.10);	// worn wheels, a rubbing gear
			sideStrength[side] = 1 + off(0.03);	// motor to motor
		}
		for (auto& row : tileGrip)
			for (double& g : row) g = 1 + off(0.15);	// tiles differ, and so do their seams
		driveTau      *= 1 + off(0.15);
		wheelScale    *= 1 + off(0.005);
		imuDrift      += off(0.02);
		distanceScale *= 1 + off(0.01);
		slideGrip      = 1 + off(0.20);	// worn rollers, a dusty field
		distanceNoise  = 0.4 * noise;
		slipNoise      = 0.01 * noise;
		std::printf("Noise %g seed %u: grip L %.2f R %.2f sideways %.2f, strength L %.2f R %.2f, driveTau %.2f s, wheel x%.4f, IMU %+.3f deg/s, distance x%.3f\n",
					noise, seed, sideGrip[0], sideGrip[1], slideGrip, sideStrength[0], sideStrength[1], driveTau, wheelScale, imuDrift, distanceScale);
	}

	void event(const char* fmt, ...) {
		char text[160];
		va_list args;
		va_start(args, fmt);
		std::vsnprintf(text, sizeof(text), fmt, args);
		va_end(args);
		const double t = (sched.now - logStart) / 1000.0;
		std::printf("%6.2f  %s\n", t, text);
		events.push_back({t, text});
	}

	// Distance sensor reading [mm]; 9999 like the real one with nothing in range
	std::int32_t distance(int port) {
		if (pieceDistance)
			if (const std::int32_t mm = pieceDistance(std::abs(port)); mm >= 0) return mm;
		const auto it = mounts.find(std::abs(port));
		if (it == mounts.end()) return 9999;
		const Mount& m = it->second;
		const double h = toRad(theta);
		const double sx = x + m.right * std::cos(h) + m.forward * std::sin(h);
		const double sy = y - m.right * std::sin(h) + m.forward * std::cos(h);
		const double beam = toRad(theta + m.facing);
		const double dx = std::sin(beam), dy = std::cos(beam);
		double hit = INFINITY;
		if (dx > 1e-9)  hit = std::min(hit, ( halfField - sx) / dx);
		if (dx < -1e-9) hit = std::min(hit, (-halfField - sx) / dx);
		if (dy > 1e-9)  hit = std::min(hit, ( halfField - sy) / dy);
		if (dy < -1e-9) hit = std::min(hit, (-halfField - sy) / dy);
		for (const Block& b : blocks) hit = std::min(hit, rayHit(b, sx, sy, dx, dy));
		if (clutter) hit = std::min(hit, clutter(sx, sy, dx, dy));
		const double mm = (hit * distanceScale + gauss(distanceNoise)) * 25.4;
		return mm > 2000 ? 9999 : std::lround(mm);
	}

	// One millisecond of physics
	void step() {
		constexpr double DT = 0.001;
		const double inPerSec = topSpeed > 0 ? topSpeed : wheelRpm / 60 * std::numbers::pi * wheelDiameter;

		const double h0 = theta;
		const double x0 = x, y0 = y;
		const double vl = sideSpeed(0, left, vL, inPerSec, DT);
		const double vr = sideSpeed(1, right, vR, inPerSec, DT);
		const double omega = (vl - vr) / trackWidth;	// [rad/s] clockwise
		theta += omega * DT * 180 / std::numbers::pi;
		const double mid = toRad((h0 + theta) / 2);
		const double v = (vl + vr) / 2;

		// The wheels hold the robot on its curve with up to lateralGrip sideways; past that it slides out
		const double grip = lateralGrip * slideGrip * tileGrip[tile(x)][tile(y)];
		vSide += (std::clamp(v * omega - vSide / DT, -grip, grip) - v * omega) * DT;

		x += (v * std::sin(mid) + vSide * std::cos(mid)) * DT;
		y += (v * std::cos(mid) - vSide * std::sin(mid)) * DT;
		const double freeX = x, freeY = y;
		hitWalls((command(left) + command(right)) / 2 / 12000 * inPerSec, DT);
		if (x != freeX || y != freeY) vSide = 0;	// A wall stops the slide

		// Wheels can't outrun a wall, so what it let through sets their speed; that's what makes a stall
		const double forward = (x - x0) * std::sin(mid) + (y - y0) * std::cos(mid);
		const double dTheta = toRad(theta - h0);
		vL = forward / DT + omega * trackWidth / 2;
		vR = forward / DT - omega * trackWidth / 2;
		driveMotors(left, vL);
		driveMotors(right, vR);

		if (trackingPort) {
			// Slip comes and goes over a couple of seconds rather than per ms, where it would average out
			slip += -slip * DT / SLIP_TAU + gauss(slipNoise * std::sqrt(2 * DT / SLIP_TAU));
			roll(trackingPort, (forward - trackingOffset * dTheta) * (1 + slip), trackingDiameter, DT);
		}
		if (sidePort) {
			// Leftward is positive, like LemLib's horizontal wheel
			const double rightward = (x - x0) * std::cos(mid) - (y - y0) * std::sin(mid);
			roll(sidePort, -(rightward + sideOffset * dTheta), sideDiameter, DT);
		}

		for (Joint& j : joints) stepJoint(j, DT);
		for (auto& [port, m] : motors)
			if (!driven(port)) freeSpin(m, DT);
		if (game) game();

		if ((sched.now - logStart) % 10 == 0)
			frames.push_back({(sched.now - logStart) / 1000.0, x, y, theta, odomX, odomY, odomTheta});
	}

private:
	double vL = 0, vR = 0;	// [in/s]

	// shake()'s draws; all neutral without --noise
	static constexpr double SLIP_TAU = 2;	// [s] how long a stretch of tracking wheel slip lasts
	std::mt19937 rng;
	double sideGrip[2] = {1, 1}, sideStrength[2] = {1, 1};	// left, right: friction and top speed factors
	double tileGrip[6][6] = {{1, 1, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1}, {1, 1, 1, 1, 1, 1}};
	double distanceNoise = 0;	// [in] σ per reading
	double slipNoise = 0;		// σ of the tracking wheel's slip, as a fraction of its travel
	double slip = 0;

	double slideGrip = 1;		// lateralGrip factor
	double vSide = 0;			// [in/s] sliding right

	double gauss(double sigma) { return sigma > 0 ? std::normal_distribution<double>(0, sigma)(rng) : 0; }

	// Turns a tracking wheel's rotation sensor by travel [in]
	void roll(int port, double travel, double diameter, double dt) {
		Rotation& r = rotation(port);
		const double delta = travel / (std::numbers::pi * diameter * wheelScale) * 36000;
		r.centideg += delta;
		r.velocity = delta / dt;
	}
	int tile(double at) const { return std::clamp(int((at + halfField) / (2 * halfField) * 6), 0, 5); }

	static double tau(Brake b, int mv, double running) {
		if (mv != 0) return running;
		return b == COAST ? 0.3 : b == BRAKE ? 0.08 : 0.04;	// Coast rolls on, brake shorts the motor
	}

	// How far the first joint is up its travel, 0..1
	double liftRaised() const {
		if (joints.empty() || !std::isfinite(joints[0].min) || !std::isfinite(joints[0].max)) return 0;
		const Joint& j = joints[0];
		return std::clamp((j.angle - j.min) / (j.max - j.min), 0.0, 1.0);
	}

	// Mean commanded voltage of a side
	double command(const std::vector<std::int8_t>& ports) {
		double mv = 0;
		for (int p : ports) mv += motor(p).mv;
		return ports.empty() ? 0 : mv / ports.size();
	}

	double sideSpeed(int side, const std::vector<std::int8_t>& ports, double v, double maxSpeed, double dt) {
		if (ports.empty()) return 0;
		const double mv = command(ports);
		const double stiction = driveStiction * sideGrip[side] * tileGrip[tile(x)][tile(y)];
		// Friction opposes the motion while moving, braking included; at rest it holds anything under stiction
		const double friction = std::fabs(v) > 0.5 ? std::copysign(stiction, v) : std::clamp(mv, -stiction, stiction);
		const double target = (mv - friction) / (12000 - stiction) * maxSpeed * sideStrength[side];
		return v + (target - v) * dt / tau(motor(ports[0]).brake, mv, driveTau + liftTau * liftRaised());
	}

	void driveMotors(const std::vector<std::int8_t>& ports, double v) {
		for (int p : ports) {
			Motor& m = motor(p);
			m.rpm = v / (std::numbers::pi * wheelDiameter) * 60 * m.cartridge / wheelRpm;
			m.degrees += m.rpm * 6 * 0.001;
		}
	}

	std::array<std::array<double, 2>, 4> corners() const {
		const double h = toRad(theta);
		std::array<std::array<double, 2>, 4> out;
		int i = 0;
		for (double r : {-width / 2, width / 2})
			for (double f : {-back, front})
				out[i++] = {x + r * std::cos(h) + f * std::sin(h), y - r * std::sin(h) + f * std::cos(h)};
		return out;
	}

	// Footprint as field-axis extents {min x, max x, min y, max y}
	std::array<double, 4> extent() const {
		std::array<double, 4> e = {INFINITY, -INFINITY, INFINITY, -INFINITY};
		for (auto [cx, cy] : corners()) e = {std::min(e[0], cx), std::max(e[1], cx), std::min(e[2], cy), std::max(e[3], cy)};
		return e;
	}

	// A bumper driven into a wall pivots flush on the corner touching it, like slamming into the perimeter
	// to square up. ponytail: then pushes the center straight out; no sliding along the wall
	// - push: commanded forward speed [in/s], since the wall has already stopped the wheels
	void hitWalls(double push, double dt) {
		constexpr double SQUARE_RATE = 3;			// [deg per inch pushed into the wall]
		constexpr double WALLS[] = {270, 90, 180, 0};	// outward heading of the red, blue, audience, far walls
		auto [minX, maxX, minY, maxY] = extent();
		const bool hit[] = {minX < -halfField, maxX > halfField, minY < -halfField, maxY > halfField};
		for (int i = 0; i < 4; i++) {
			if (!hit[i]) continue;
			const double off = std::remainder(theta - WALLS[i], 360.0);	// 0 when the front faces the wall
			const double err = std::fabs(off) < 90 ? off : std::remainder(off - 180, 360.0);
			const double into = push * std::cos(toRad(off));
			if (into <= 0 || std::fabs(err) >= 60) continue;

			const double turn = -std::copysign(std::min(std::fabs(err), SQUARE_RATE * into * dt), err);
			const double nx = std::sin(toRad(WALLS[i])), ny = std::cos(toRad(WALLS[i]));
			auto c = corners();
			const auto pivot = *std::max_element(c.begin(), c.end(), [&](auto a, auto b) { return a[0] * nx + a[1] * ny < b[0] * nx + b[1] * ny; });
			const double a = toRad(turn), dx = x - pivot[0], dy = y - pivot[1];
			x = pivot[0] + dx * std::cos(a) + dy * std::sin(a);
			y = pivot[1] - dx * std::sin(a) + dy * std::cos(a);
			theta += turn;
		}

		// Wheels don't slip sideways, so back out along the heading; near parallel to the wall, straight out
		std::tie(minX, maxX, minY, maxY) = extent();
		const double hx = std::sin(toRad(theta)), hy = std::cos(toRad(theta));
		auto backOut = [&](double depth, double along, double& axis) {
			if (std::fabs(along) < 0.3) { axis += depth; return; }
			x += depth / along * hx;
			y += depth / along * hy;
		};
		if (maxX > halfField)  backOut(halfField - maxX, hx, x);
		if (minX < -halfField) backOut(-halfField - minX, hx, x);
		if (maxY > halfField)  backOut(halfField - maxY, hy, y);
		if (minY < -halfField) backOut(-halfField - minY, hy, y);
		for (const Block& b : blocks) backOutOf(b);
	}

	// Distance along a ray from (sx, sy) to where it enters b, or infinity if it misses
	static double rayHit(const Block& b, double sx, double sy, double dx, double dy) {
		double in = 0, out = INFINITY;
		for (auto [s, d, lo, hi] : {std::array{sx, dx, b.minX, b.maxX}, std::array{sy, dy, b.minY, b.maxY}}) {
			if (std::fabs(d) < 1e-9) {
				if (s < lo || s > hi) return INFINITY;
				continue;
			}
			const double t1 = (lo - s) / d, t2 = (hi - s) / d;
			in  = std::max(in, std::min(t1, t2));
			out = std::min(out, std::max(t1, t2));
		}
		return in <= out ? in : INFINITY;
	}

	// Backs the footprint out of b along the heading, the way it came in, since the wheels don't slip
	// sideways. ponytail: a robot sliding in sideways gets shoved along its heading; fine for backing in
	void backOutOf(const Block& b) {
		const double h = toRad(theta), hx = std::sin(h), hy = std::cos(h);
		double forward = 0, backward = 0;	// [in] it has to move to clear b
		for (double cx : {b.minX, b.maxX})
			for (double cy : {b.minY, b.maxY}) {
				const double dx = cx - x, dy = cy - y;
				const double r = dx * std::cos(h) - dy * std::sin(h), f = dx * hx + dy * hy;
				if (std::fabs(r) >= width / 2 || f <= -back || f >= front) continue;
				if (f < 0) forward = std::max(forward, f + back);
				else backward = std::max(backward, front - f);
			}
		for (auto [cx, cy] : corners()) {
			if (cx <= b.minX || cx >= b.maxX || cy <= b.minY || cy >= b.maxY) continue;
			const bool behind = (cx - x) * hx + (cy - y) * hy < 0;
			const double ux = behind ? hx : -hx, uy = behind ? hy : -hy;
			const double tx = ux > 1e-9 ? (b.maxX - cx) / ux : ux < -1e-9 ? (b.minX - cx) / ux : INFINITY;
			const double ty = uy > 1e-9 ? (b.maxY - cy) / uy : uy < -1e-9 ? (b.minY - cy) / uy : INFINITY;
			(behind ? forward : backward) = std::max(behind ? forward : backward, std::min(tx, ty));
		}
		x += (forward - backward) * hx;
		y += (forward - backward) * hy;
	}

	bool driven(int port) const {
		auto in = [port](const std::vector<std::int8_t>& ports) {
			return std::any_of(ports.begin(), ports.end(), [port](int p) { return std::abs(p) == port; });
		};
		if (in(left) || in(right)) return true;
		return std::any_of(joints.begin(), joints.end(), [&](const Joint& j) { return in(j.ports); });
	}

	static void freeSpin(Motor& m, double dt) {
		const double target = m.mv / 12000.0 * m.cartridge;
		m.rpm += (target - m.rpm) * dt / tau(m.brake, m.mv, 0.05);
		m.degrees += m.rpm * 6 * dt;
	}

	void stepJoint(Joint& j, double dt) {
		double mv = 0;
		for (int p : j.ports) mv += motor(p).mv;
		mv /= j.ports.size();
		const Brake brake = motor(j.ports[0]).brake;
		const bool held = mv == 0 && brake != COAST;
		const double freeSpeed = motor(j.ports[0]).cartridge * 6 * j.sensorPerMotor;	// [sensor deg/s]
		const double target = held ? 0 : (mv - j.gravityMv) / 12000 * freeSpeed;
		j.velocity += (target - j.velocity) * dt / tau(brake, mv, 0.05);
		j.angle += j.velocity * dt;
		if (j.angle < j.min) { j.angle = j.min; j.velocity = std::max(j.velocity, 0.0); }
		if (j.angle > j.max) { j.angle = j.max; j.velocity = std::min(j.velocity, 0.0); }

		Rotation& r = rotation(j.sensor);
		r.centideg = j.angle * 100;
		r.velocity = j.velocity * 100;
		for (int p : j.ports) {
			Motor& m = motor(p);
			m.rpm = j.velocity / 6 / j.sensorPerMotor;
			m.degrees = j.angle / j.sensorPerMotor;
		}
	}
};

// Function-local so fake devices built in static initializers find it ready
inline World& world() {
	static World w;
	return w;
}

#pragma endregion
////////////////////////////////////////////////////////////////

} // namespace sim
