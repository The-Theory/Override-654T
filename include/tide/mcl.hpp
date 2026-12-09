////////////////////////////////////////////////////////////////
// Tide - Controller binding library for PROS				  //
// Built for 654T - Tsunami, VEX Override 2026-2027			  //
//															  //
// By Theo Hallgren											  //
// Documentation in docs/tide.md							  //
//															  //
// Source available on: github.com/The-Theory/Override-654T	  //
// under GPL-3.0 license									  //
////////////////////////////////////////////////////////////////


#pragma once

#include "tide/odom.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>
#include <tuple>
#include <vector>

namespace tide {

////////////////////////////////////////////////////////////////
#pragma region MCL /////////////////////////////////////////////
////////////////////////////////////////////////////////////////

struct MclSettings {
	int    particles    = 300;
	double startSpread  = 1.5;	// [in] σ of the cloud around a pose that was just set
	double moveNoise    = 0.05;	// [in per in] odom error grows with travel
	double baseNoise    = 0.02;	// [in] per update, so the cloud never collapses to a point
	double startTurn    = 1;	// [deg] σ of heading guesses around a pose that was just set
	double turnNoise    = 0.005;	// [deg per deg] IMU error grows with turning
	double baseTurn     = 0.005;	// [deg] per update, for IMU drift
	double maxRange     = 60;	// [in] readings past this are too noisy to help
	double maxIncidence = 35;	// [deg] off the wall's normal before the beam can glance off or miss
	double sensorSigma  = 0.6;	// [in] reading noise, plus sensorScale of the range
	double sensorScale  = 0.03;
	double outlier      = 0.05;	// likelihood floor for a reading nothing explains
	double blocked      = 0.3;	// likelihood of a short reading: a robot or piece in the beam
	double maxStep      = 0.03;	// [in] most the pose is pulled per update, so trackers never see it jump
	double maxTurnStep  = 0.02;	// [deg]
	double maxSpread    = 3;	// [in] cloud σ on an axis past which that axis isn't corrected
	double maxTurnSpread = 2;	// [deg]
	double jump         = 4;	// [in] odom moving more than this in one update was a setPose: restart there
	int    periodMs     = 20;
};

/**
 * Monte Carlo localization: keeps a cloud of guesses at where the robot really is, moves them
 * with odom (plus noise), and keeps the ones whose distance sensors would read what the real
 * ones read off the field walls. Odom is pulled slowly toward the cloud, so it stops drifting.
 * - Guesses carry a heading offset from the IMU too, which walls on two sides pin down
 * - A beam that reads short (a robot or piece in the way) barely counts against a guess
 */
class Mcl {
public:
	Mcl(lemlib::Chassis& chassis, const Odom& odom, std::vector<Box> boxes, std::vector<Circle> posts = {}, MclSettings settings = {})
		: chassis(chassis), odom(odom), boxes(std::move(boxes)), posts(std::move(posts)), settings(settings) {}

	bool enabled = true;

	void start() {
		pros::Task([this] {
			restart(chassis.getPose());
			std::uint32_t wake = pros::millis();
			while (true) {
				if (enabled) step();
				else last = chassis.getPose();
				pros::Task::delay_until(&wake, settings.periodMs);
			}
		});
	}

	// One update: move the cloud with odom, weigh it by the sensors, pull odom toward it
	void step() {
		const lemlib::Pose pose = chassis.getPose();
		const double dx = pose.x - last.x, dy = pose.y - last.y, dh = std::remainder(pose.theta - last.theta, 360.0);
		if (std::hypot(dx, dy) > settings.jump) return restart(pose);

		// A guess with its heading off by h moved along a path turned by h
		std::normal_distribution<double> noise(0, settings.moveNoise * std::hypot(dx, dy) + settings.baseNoise);
		std::normal_distribution<double> turnNoise(0, settings.turnNoise * std::fabs(dh) + settings.baseTurn);
		for (Guess& g : cloud) {
			const double c = std::cos(toRad(g.h)), s = std::sin(toRad(g.h));
			g = {g.x + dx * c + dy * s + noise(rng), g.y - dx * s + dy * c + noise(rng), g.h + turnNoise(rng)};
		}

		if (weigh(pose)) resample();
		estimate();
		last = pose;

		// Each axis only once the cloud agrees on it; a wall seen on one axis says nothing about the other
		const double cx = spreadX < settings.maxSpread ? std::clamp(mean.x - pose.x, -settings.maxStep, settings.maxStep) : 0;
		const double cy = spreadY < settings.maxSpread ? std::clamp(mean.y - pose.y, -settings.maxStep, settings.maxStep) : 0;
		const double ch = spreadH < settings.maxTurnSpread ? std::clamp(mean.h, -settings.maxTurnStep, settings.maxTurnStep) : 0;
		if (cx == 0 && cy == 0 && ch == 0) return;
		// Fresh, so a setPose made while this step ran isn't overwritten; the next step sees it as a jump
		const lemlib::Pose now = chassis.getPose();
		if (std::hypot(now.x - pose.x, now.y - pose.y) > settings.jump) return;
		chassis.setPose(now.x + cx, now.y + cy, now.theta + ch);
		pulledIn += std::hypot(cx, cy);
		pulledDeg += std::fabs(ch);
		for (Guess& g : cloud) g.h -= ch;	// Offsets are from odom's heading, which just moved
		mean.h -= ch;
		last = lemlib::Pose(pose.x + cx, pose.y + cy, pose.theta + ch);
	}

	// The cloud's center and σ per axis [in], and heading offset from odom and its σ [deg]
	Point center() const { return {mean.x, mean.y}; }
	Point spread() const { return {spreadX, spreadY}; }
	// How far it has moved the pose in all, since start(): a lot over a short drive means the beams disagree with odom
	double pulled() const { return pulledIn; }
	double turned() const { return pulledDeg; }
	double headingOffset() const { return mean.h; }
	double headingSpread() const { return spreadH; }
	int readingsUsed() const { return used; }

private:
	lemlib::Chassis& chassis;
	const Odom& odom;
	const std::vector<Box> boxes;
	const std::vector<Circle> posts;
	const MclSettings settings;

	struct Guess { double x, y, h; };	// [in, in, deg off odom's heading]

	std::mt19937 rng{654};	// Fixed, so a sim run repeats
	std::vector<Guess> cloud;
	std::vector<double> weights;
	lemlib::Pose last{0, 0, 0};
	Guess mean{0, 0, 0};
	double spreadX = 0, spreadY = 0, spreadH = 0;
	double pulledIn = 0, pulledDeg = 0;
	int used = 0;

	void restart(const lemlib::Pose& pose) {
		std::normal_distribution<double> noise(0, settings.startSpread), turn(0, settings.startTurn);
		cloud.assign(settings.particles, {});
		for (Guess& g : cloud) g = {pose.x + noise(rng), pose.y + noise(rng), turn(rng)};
		weights.assign(cloud.size(), 1.0 / cloud.size());
		last = pose;
		estimate();
	}

	// Distance along a ray to the first wall, box or post, and the cosine between ray and that surface's normal
	std::pair<double, double> cast(double sx, double sy, double dx, double dy) const {
		const double half = odom.getSettings().halfField;
		double hit = INFINITY, cosine = 0;
		auto face = [&](double d, double c) { if (d > 0 && d < hit) { hit = d; cosine = c; } };
		if (dx > 1e-9)  face(( half - sx) / dx, dx);
		if (dx < -1e-9) face((-half - sx) / dx, -dx);
		if (dy > 1e-9)  face(( half - sy) / dy, dy);
		if (dy < -1e-9) face((-half - sy) / dy, -dy);
		for (const Box& b : boxes) {
			// Slab test, remembering which slab was entered last: that's the face it hits
			double in = -INFINITY, out = INFINITY, c = 0;
			for (const auto [s, d, lo, hi] : {std::tuple{sx, dx, b.minX, b.maxX}, std::tuple{sy, dy, b.minY, b.maxY}}) {
				if (std::fabs(d) < 1e-9) { if (s < lo || s > hi) in = INFINITY; continue; }
				double t1 = (lo - s) / d, t2 = (hi - s) / d;
				if (t1 > t2) std::swap(t1, t2);
				if (t1 > in) { in = t1; c = std::fabs(d); }
				out = std::min(out, t2);
			}
			if (in <= out) face(in, c);
		}
		for (const Circle& c : posts) {
			const auto [d, cos] = rayToCircle(sx, sy, dx, dy, c);
			face(d, cos);
		}
		return {hit, cosine};
	}

	// Reweighs the cloud by every usable reading; false if none was usable
	bool weigh(const lemlib::Pose& pose) {
		const double minCos = std::cos(toRad(settings.maxIncidence));
		struct Reading { const DistanceMount* mount; double inches, sigma; };
		std::vector<Reading> readings;
		for (const DistanceMount& m : odom.getMounts()) {
			const double reading = Odom::inches(m.sensor);
			if (std::isnan(reading) || reading > settings.maxRange) continue;
			// Judge the angle from the cloud's center: a glancing beam reads garbage for every guess alike
			const Point at = toField(m.right, m.forward, pose.theta + mean.h);
			const double beam = toRad(pose.theta + mean.h + m.facing);
			const auto [range, cosine] = cast(mean.x + at.x, mean.y + at.y, std::sin(beam), std::cos(beam));
			if (cosine < minCos || range > settings.maxRange + 6) continue;
			readings.push_back({&m, reading, settings.sensorSigma + settings.sensorScale * reading});
		}
		used = readings.size();
		if (readings.empty()) return false;

		for (std::size_t i = 0; i < cloud.size(); i++) {
			const Guess& g = cloud[i];
			for (const Reading& r : readings) {
				const Point at = toField(r.mount->right, r.mount->forward, pose.theta + g.h);
				const double beam = toRad(pose.theta + g.h + r.mount->facing);
				const double expected = cast(g.x + at.x, g.y + at.y, std::sin(beam), std::cos(beam)).first;
				const double z = (r.inches - expected) / r.sigma;
				weights[i] *= std::max(std::exp(-0.5 * z * z), z < -3 ? settings.blocked : settings.outlier);
			}
		}

		double total = 0;
		for (double w : weights) total += w;
		if (!(total > 0)) {	// Nothing fit at all: odom is lost or every beam is blocked; keep the cloud as it was
			weights.assign(cloud.size(), 1.0 / cloud.size());
			return false;
		}
		for (double& w : weights) w /= total;
		return true;
	}

	// Low-variance resampling, once the weights have bunched up
	void resample() {
		double squares = 0;
		for (double w : weights) squares += w * w;
		if (1 / squares > cloud.size() / 2.0) return;

		std::vector<Guess> next;
		next.reserve(cloud.size());
		const double stride = 1.0 / cloud.size();
		double target = std::uniform_real_distribution<double>(0, stride)(rng), sum = weights[0];
		for (std::size_t i = 0, k = 0; k < cloud.size(); k++, target += stride) {
			while (target > sum && i + 1 < cloud.size()) sum += weights[++i];
			next.push_back(cloud[i]);
		}
		cloud = std::move(next);
		weights.assign(cloud.size(), stride);
	}

	void estimate() {
		Guess m{0, 0, 0};
		for (std::size_t i = 0; i < cloud.size(); i++) {
			m.x += weights[i] * cloud[i].x;
			m.y += weights[i] * cloud[i].y;
			m.h += weights[i] * cloud[i].h;
		}
		double vx = 0, vy = 0, vh = 0;
		for (std::size_t i = 0; i < cloud.size(); i++) {
			vx += weights[i] * (cloud[i].x - m.x) * (cloud[i].x - m.x);
			vy += weights[i] * (cloud[i].y - m.y) * (cloud[i].y - m.y);
			vh += weights[i] * (cloud[i].h - m.h) * (cloud[i].h - m.h);
		}
		mean = m;
		spreadX = std::sqrt(vx);
		spreadY = std::sqrt(vy);
		spreadH = std::sqrt(vh);
	}

	static double toRad(double degrees) { return degrees * std::numbers::pi / 180; }
};

#pragma endregion
////////////////////////////////////////////////////////////////

} // namespace tide
