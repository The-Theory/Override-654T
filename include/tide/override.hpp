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

#include "tide/field.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

// VEX Override 2026-2027 game element positions
namespace tide {

////////////////////////////////////////////////////////////////
#pragma region Positions ///////////////////////////////////////
////////////////////////////////////////////////////////////////

// Red side; blue runs the same code from the spot rotated 180°
// Pulled in with `using namespace tide::override;`, map in docs/field-map.svg
namespace override {

namespace goal {
constexpr Point Q1_ALLIANCE = {-47.1, -23.5};
constexpr Point Q1_NEUTRAL  = {-47.1,  23.6};
constexpr Point Q2_ALLIANCE = {-23.5, -47.1};
constexpr Point Q2_NEUTRAL  = { 23.6, -47.1};
constexpr Point MIDFIELD    = {  0,     0  };
}

namespace cuppin {
constexpr Point RED_WALL_S      = {-68.6, -23.5};
constexpr Point RED_WALL_N      = {-68.6,  23.6};
constexpr Point AUDIENCE_WALL_W = {-23.5, -68.6};
constexpr Point AUDIENCE_WALL_E = { 23.6, -68.6};
constexpr Point DIAGONAL_INNER  = {-23.6, -23.6};
constexpr Point DIAGONAL_OUTER  = {-47.1, -47.1};
constexpr Point MIDFIELD_W      = {-23.5,   0  };
constexpr Point MIDFIELD_S      = {  0,   -23.5};
}

namespace cross {
constexpr Point Q1_INNER = {-23.5,  23.6};
constexpr Point Q1_OUTER = {-47.1,  47.1};
constexpr Point Q2_INNER = { 23.6, -23.5};
constexpr Point Q2_OUTER = { 47.1, -47.1};
}

namespace toggle {
constexpr Point Q1 = {-70.2,   0  };
constexpr Point Q2 = {  0,   -70.2};
}

// Center of the stack in the tube (Appendix A, Field Element Locations); the open face is 3.74" off the wall
namespace loader {
constexpr Point S = {-68.2, -58.8};
constexpr Point N = {-68.2,  58.8};
}

constexpr double GOAL_RADIUS = 2.8;	// [in] where a distance beam stops on a Goal: an Alliance Goal's base is 5.61 wide, the others guessed alike

// Where distance beams stop on Goals, red and blue
inline std::vector<Circle> beamPosts() {
	std::vector<Circle> posts = {{goal::MIDFIELD, GOAL_RADIUS}};
	for (const Point g : {goal::Q1_ALLIANCE, goal::Q1_NEUTRAL, goal::Q2_ALLIANCE, goal::Q2_NEUTRAL}) {
		posts.push_back({g, GOAL_RADIUS});
		posts.push_back({{-g.x, -g.y}, GOAL_RADIUS});
	}
	return posts;
}

// Where distance beams stop on the tiles: all four Loaders, red and blue (Appendix A: 3.74" deep, 4.02" wide)
inline std::vector<Box> beamStops() {
	std::vector<Box> boxes;
	for (const Point l : {loader::S, loader::N, Point{-loader::S.x, -loader::S.y}, Point{-loader::N.x, -loader::N.y}}) {
		const double wall = std::copysign(70.2, l.x), face = wall - std::copysign(3.74, l.x);
		boxes.push_back({std::min(wall, face), std::max(wall, face), l.y - 2.01, l.y + 2.01});
	}
	return boxes;
}

}

#pragma endregion
////////////////////////////////////////////////////////////////

}
