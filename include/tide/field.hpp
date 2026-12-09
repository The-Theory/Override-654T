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

#include "lemlib/api.hpp"	// IWYU pragma: keep
#include <cmath>
#include <utility>

namespace tide {

////////////////////////////////////////////////////////////////
#pragma region Geometry ////////////////////////////////////////
////////////////////////////////////////////////////////////////

// LemLib headings, pulled in with `using namespace tide::dir;`
namespace dir {
constexpr double NORTH = 0;
constexpr double EAST  = 90;
constexpr double SOUTH = 180;
constexpr double WEST  = 270;

constexpr double NORTH_EAST = 45;
constexpr double SOUTH_EAST = 135;
constexpr double SOUTH_WEST = 225;
constexpr double NORTH_WEST = 315;
}

constexpr double TILE = 23.4;	// [in] tile pitch: 140.4" inside the perimeter / 6

// Field position or offset [in]
struct Point { double x, y; };

// A field element standing on the tiles that distance beams stop on, like a Loader [in]
struct Box { double minX, maxX, minY, maxY; };

// Round thing distance beams stop on, such as a Goal [in]
struct Circle { Point at; double r; };

// How far a beam from (sx, sy) along unit (dx, dy) goes to the circle's edge, INFINITY if it passes or starts inside,
// and the cosine between beam and surface normal there
inline std::pair<double, double> rayToCircle(double sx, double sy, double dx, double dy, const Circle& c) {
	const double along = (c.at.x - sx) * dx + (c.at.y - sy) * dy, across = (c.at.x - sx) * dy - (c.at.y - sy) * dx;
	if (std::fabs(across) >= c.r) return {INFINITY, 0};
	const double half = std::sqrt(c.r * c.r - across * across), t = along - half;
	if (t <= 0) return {INFINITY, 0};
	return {t, half / c.r};
}

// Robot-frame offset [in] (+right, +forward) along field axes, for a LemLib heading [deg]
inline Point toField(double right, double forward, double heading) {
	const double h = lemlib::degToRad(heading);
	return {right * std::cos(h) + forward * std::sin(h), -right * std::sin(h) + forward * std::cos(h)};
}

// LemLib heading [deg] that points from one spot at another
inline double bearing(Point from, Point to) { return lemlib::radToDeg(std::atan2(to.x - from.x, to.y - from.y)); }

// Perimeter walls; field frame has +x toward blue station, +y away from audience
enum class Wall { RED, BLUE, AUDIENCE, FAR };

#pragma endregion
////////////////////////////////////////////////////////////////

}
