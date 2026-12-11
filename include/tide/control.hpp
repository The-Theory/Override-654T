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

#include "tide/mechanism.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <initializer_list>
#include <string>
#include <vector>



namespace tide {

////////////////////////////////////////////////////////////////
#pragma region ButtonNames /////////////////////////////////////
////////////////////////////////////////////////////////////////
// One button, or several held together
struct Input { unsigned int mask; };

// Two inputs controlling one mechanism in opposite directions
struct Pair { Input fwd, rev; };

// Analog stick axis
struct Axis { pros::controller_analog_e_t id; };

/**
 * Adding inputs makes a combo.
 */
inline Input operator+(Input a, Input b) { return {a.mask | b.mask}; }

/**
 * Negating a pair swaps direction.
 * - Avoids requiring port negation.
 */
inline Pair operator-(Pair p) { return {p.rev, p.fwd}; }

// Short names for inputs, pulled in with `using namespace tide::btn;`
namespace btn {
// Buttons
const Input L1      = {1u << pros::E_CONTROLLER_DIGITAL_L1};
const Input L2      = {1u << pros::E_CONTROLLER_DIGITAL_L2};
const Input R1      = {1u << pros::E_CONTROLLER_DIGITAL_R1};
const Input R2      = {1u << pros::E_CONTROLLER_DIGITAL_R2};
const Input UP      = {1u << pros::E_CONTROLLER_DIGITAL_UP};
const Input DOWN    = {1u << pros::E_CONTROLLER_DIGITAL_DOWN};
const Input LEFT    = {1u << pros::E_CONTROLLER_DIGITAL_LEFT};
const Input RIGHT   = {1u << pros::E_CONTROLLER_DIGITAL_RIGHT};
const Input A       = {1u << pros::E_CONTROLLER_DIGITAL_A};
const Input B       = {1u << pros::E_CONTROLLER_DIGITAL_B};
const Input X       = {1u << pros::E_CONTROLLER_DIGITAL_X};
const Input Y       = {1u << pros::E_CONTROLLER_DIGITAL_Y};

// Pairs
const Pair L        = {L1,      L2};
const Pair R        = {R1,      R2};
const Pair DPAD_V   = {UP,      DOWN};
const Pair DPAD_H   = {RIGHT,   LEFT};
const Pair FACE_V   = {Y,       A};
const Pair FACE_H   = {B,       X};

// Axes
const Axis LX       = {pros::E_CONTROLLER_ANALOG_LEFT_X};
const Axis LY       = {pros::E_CONTROLLER_ANALOG_LEFT_Y};
const Axis RX       = {pros::E_CONTROLLER_ANALOG_RIGHT_X};
const Axis RY       = {pros::E_CONTROLLER_ANALOG_RIGHT_Y};
}
#pragma endregion
////////////////////////////////////////////////////////////////



////////////////////////////////////////////////////////////////
#pragma region ControlClass ////////////////////////////////////
////////////////////////////////////////////////////////////////
// Max voltage used as default for all motors - VEX motors cap inputs above 12V
const int MAX_VOLTAGE = 12000;  // [mV]

// Defined in Triggers below
class When;
class WhenPair;

// One binding with its own toggle, macro and timing state
struct Binding {
	std::function<void(Binding&)> run;
	bool state   = false;       // Toggle state, or whether a hold motor is spinning
	bool running = false;       // Macro in progress
	int  step    = 0;           // Next altmacro routine
	bool queued  = false;       // altmacro triggered while busy: next routine starts once this one returns
	pros::task_t task = nullptr; // Thread of the running macro
	bool armed   = false;       // Pressed, and not let go since
	bool fired   = false;       // Already fired during this press
	std::uint32_t pressedAt = 0; // When the input was last pressed [ms]
	std::uint32_t firedAt   = 0; // When the binding last fired [ms]
};

// For a macro or altmacro routine: true once its button is pressed again, so it can stop early
inline bool stopAsked() { return pros::Task::notify_take(true, 0) > 0; }

class Control {
public:
	Control(pros::Controller& controller) : ctrl(controller) {}

	/**
	 * Starts a binding on a button or combo.
	 * Example: `when(A + UP)`.
	 */
	When when(Input input);

	/**
	 * Starts a binding on a forward and reverse pair.
	 * Example: `when(R)`.
	 */
	WhenPair when(Pair pair);

	/**
	 * Adds a custom function to run every update.
	 */
	Control& on(std::function<void()> fn) {
		// Saves this binding to run every update()
		return add({}, [fn](Binding&) { fn(); });
	}

	// Down now, and not overridden by a held combo
	bool held(Input in) const {
		return allHeld(in, now) && !shadowed(in, now);
	}

	// Held now but not last cycle
	// Partially letting go of a combo doesn't trigger remaining buttons
	bool pressed(Input in) const {
		return held(in) && !wasHeld(in) && (now & ~was & in.mask);
	}

	// Held last cycle but not now
	// Completing a combo doesn't release the buttons inside it
	bool released(Input in) const {
		return wasHeld(in) && !held(in) && (was & ~now & in.mask);
	}

	int axis(Axis a) const { return ctrl.get_analog(a.id); }  // -127 to 127

	/**
	 * Waits 10 ms, snapshots the controller state, then runs every binding.
	 * Call each iteration; it paces the driver loop, so the loop needs no delay of its own.
	 */
	void update() {
		pros::delay(10);	// Controller and motors refresh every 10 ms; waiting first keeps the snapshot fresh
		time = pros::millis();  // Shared by every binding for hold timing
		was = now;  // Save last cycle
		now = 0;
		// Each button represents 1 bit in a pool of 4 bytes (an Integer)
		// Only 12 are in use (20 are kept at 0)
		// Could be used for a second controller with future development
		for (int id = FIRST_BUTTON; id <= LAST_BUTTON; id++) {
			if (ctrl.get_digital((pros::controller_digital_e_t)id)) now |= 1u << id;
		}
		// Run every saved binding
		for (Binding& binding : bindings) binding.run(binding);
	}

private:
	friend class When;
	friend class WhenPair;

	static const int WARN_LINE = 7;  // bottom of screen

	// Digital button ids fitted in a bitmask
	static const int FIRST_BUTTON = pros::E_CONTROLLER_DIGITAL_L1;
	static const int LAST_BUTTON  = pros::E_CONTROLLER_DIGITAL_A;

	/**
	 * Clamps a binding's voltage to what a V5 motor accepts.
	 */
	static int checkVoltage(int mv) {
		const int voltage = std::clamp(mv, -MAX_VOLTAGE, MAX_VOLTAGE);
		if (voltage != mv) {
			// Terminal needs "pros terminal" to show
			printf("Tide: %d mV out of range, clamped to %d\n", mv, voltage);
			pros::lcd::print(WARN_LINE, "Tide: %d mV -> %d", mv, voltage);
		}
		return voltage;
	}

	/**
	 * Spins a motor, or stops it once when it was spinning.
	 * Stopping only once keeps macros on the same motor from being overwritten.
	 */
	static void drive(pros::AbstractMotor& motor, Binding& self, int voltage) {
		if (voltage != 0) motor.move_voltage(voltage);
		else if (self.state) motor.move_voltage(0);
		self.state = voltage != 0;
	}

	/**
	 * Runs a function in its own thread in order to avoid disrupting the main program.
	 */
	static void launch(Binding& self, std::function<void()> fn) {
		self.running = true;
		// New thread and run
		pros::Task thread([&self, fn] {
			// Code here won't disrupt driving, for example
			fn();
			self.running = false;
		});
		self.task = static_cast<pros::task_t>(thread);
	}

	/**
	 * Saves a binding, and records its inputs so combos can take priority.
	 */
	Control& add(std::initializer_list<Input> inputs, std::function<void(Binding&)> run) {
		for (const Input in : inputs) boundInputs.push_back(in);
		bindings.push_back({run});
		// Returns itself so bindings can chain
		return *this;
	}

	// Every button of the input is down in this snapshot
	static bool allHeld(Input in, unsigned int state) { return (state & in.mask) == in.mask; }

	// True if a bigger combo containing this input is held, so the combo wins
	bool shadowed(Input in, unsigned int state) const {
		for (const Input other : boundInputs) {
			const bool bigger = other.mask != in.mask && (other.mask & in.mask) == in.mask;
			if (bigger && allHeld(other, state)) return true;
		}
		return false;
	}

	// Same as held() but last cycle
	bool wasHeld(Input in) const { return allHeld(in, was) && !shadowed(in, was); }

	pros::Controller& ctrl;
	std::deque<Binding> bindings;   // Deque so macro threads can keep a reference
	std::vector<Input> boundInputs; // Every input a binding uses
	unsigned int now = 0, was = 0;  // One bit per button, this cycle and last
	std::uint32_t time = 0;         // When this update started [ms]
};
#pragma endregion
////////////////////////////////////////////////////////////////



////////////////////////////////////////////////////////////////
#pragma region Triggers ////////////////////////////////////////
////////////////////////////////////////////////////////////////
/**
 * Bindings on a forward and reverse pair.
 * Example: `when(R)`.
 */
class WhenPair {
public:
	WhenPair(Control& control, Pair pair) : ctl(control), fwd(pair.fwd), rev(pair.rev) {}

	/**
	 * Only lets the motor spin while the condition is true.
	 * Checked every update, so the motor stops as soon as it turns false.
	 * - Useful for safety locks, like keeping an intake off while the arm is up.
	 */
	WhenPair& onlyIf(std::function<bool()> condition) {
		allowed = condition;
		return *this;
	}

	/**
	 * Motor control for a forward and reverse button.
	 * Stops on release.
	 * - Useful for intakes.
	 */
	Control& bidir(pros::AbstractMotor& motor, int mv = MAX_VOLTAGE) {
		const int voltage = Control::checkVoltage(mv);
		// Saves this binding to run every update()
		return ctl.add({fwd, rev}, [*this, &motor, voltage](Binding& self) {
			Control::drive(motor, self, output(voltage));  // Stop once if neither held
		});
	}

	/**
	 * Manual control of a PID mechanism.
	 * Holds position on release instead of stopping.
	 * - Useful for lifts that would otherwise sag.
	 */
	Control& bidir(Mechanism& mech, int mv = MAX_VOLTAGE) {
		const int voltage = Control::checkVoltage(mv);
		// Saves this binding to run every update()
		return ctl.add({fwd, rev}, [*this, &mech, voltage](Binding& self) {
			const int out = output(voltage);
			if (out != 0) mech.drive(out);
			else if (self.state) mech.hold();  // Once, so macros moving it aren't overwritten
			self.state = out != 0;
		});
	}

private:
	Control& ctl;
	Input fwd, rev;
	std::function<bool()> allowed;  // onlyIf(), empty means always allowed

	// Condition from onlyIf(), true when none was given
	bool allows() const { return !allowed || allowed(); }

	// +voltage while forward is held, -voltage while reverse is, else 0
	int output(int voltage) const {
		if (!allows()) return 0;
		if (ctl.held(fwd)) return voltage;
		if (ctl.held(rev)) return -voltage;
		return 0;
	}
};

/**
 * Bindings on a button or combo.
 * Can be used for a family of macros, such as using `A` as a modifier to reach several macros:
 * (`A`+`UP`, `A`+`DOWN`, etc).
 */
class When {
public:
	When(Control& control, Input input) : ctl(control), input(input) {}

	/**
	 * Triggers on release instead of press.
	 */
	When& onRelease() {
		release = true;
		return *this;
	}

	/**
	 * Waits until the button has been held this long before firing.
	 * With onRelease(), fires on release only if it was held at least this long.
	 * - Useful for giving a button a separate long-press action.
	 */
	When& heldFor(int ms) {
		minHold = std::max(ms, 0);
		return *this;
	}

	/**
	 * Fires on release, only if the button was held for less than this long.
	 * - Useful for a quick tap, alongside a heldFor() binding on the same button.
	 */
	When& heldUnder(int ms) {
		maxHold = std::max(ms, 0);
		release = true;  // A tap is only known once the button is let go
		return *this;
	}

	/**
	 * Keeps firing at this interval for as long as the button stays held.
	 * Has no effect with onRelease().
	 * - Useful for nudging a mechanism in small steps.
	 */
	When& repeat(int ms) {
		every = std::max(ms, 0);
		return *this;
	}

	/**
	 * Only fires if the condition is true at that moment.
	 * For hold(), checked every update instead.
	 * - Useful for safety locks, like only picking up while the cascade is down.
	 */
	When& onlyIf(std::function<bool()> condition) {
		allowed = condition;
		return *this;
	}

	/**
	 * Rumbles the controller whenever the binding fires.
	 * Uses '.' for short, '-' for long, and ' ' for pauses, up to 8 characters.
	 * - Useful for letting the driver feel that a macro started.
	 */
	When& rumble(std::string rumblePattern) {
		pattern = rumblePattern;
		return *this;
	}

	/**
	 * Runs while button is held.
	 * Stops on release.
	 * Uses heldFor(), onlyIf() and rumble(), other modifiers don't apply.
	 */
	Control& hold(pros::AbstractMotor& motor, int mv = MAX_VOLTAGE) {
		const int voltage = Control::checkVoltage(mv);
		// Saves this binding to run every update()
		return ctl.add({input}, [*this, &motor, voltage](Binding& self) {
			Control::drive(motor, self, holding(self) ? voltage : 0); // Spin while held, stop once after
		});
	}

	/**
	 * Flag is true while button is held, false otherwise.
	 * Set every update, so code changing it in between is overwritten.
	 * Uses heldFor(), onlyIf() and rumble(), other modifiers don't apply.
	 * - Useful for driver overrides read by another task.
	 */
	Control& hold(bool& flag) {
		// Saves this binding to run every update()
		return ctl.add({input}, [*this, &flag](Binding& self) {
			flag = self.state = holding(self);
		});
	}

	/**
	 * Fires once when triggered.
	 * Requires button to be released to be able to trigger again.
	 */
	Control& run(std::function<void()> fn) {
		// Saves this binding to run every update()
		return ctl.add({input}, [*this, fn](Binding& self) {
			if (triggered(self)) fn();  // If triggered, run
		});
	}

	/**
	 * New trigger toggles state, which begins as start.
	 * Inputted function is run every update with the toggle state.
	 * - Useful for pneumatics.
	 */
	Control& toggle(std::function<void(bool)> fn, bool start = false) {
		// Saves this binding to run every update()
		return ctl.add({input}, [*this, fn, start](Binding& self) {
			if (triggered(self)) self.state = !self.state; // On trigger, invert state
			fn(self.state != start);                       // Call function every time with state
		});
	}

	/**
	 * New trigger flips flag, which begins as start.
	 * Set every update, so code changing it in between is put back.
	 * - Useful for driver modes read by another task.
	 */
	Control& toggle(bool& flag, bool start = false) {
		return toggle([&flag](bool on) { flag = on; }, start);
	}

	/**
	 * New trigger toggles motor state.
	 * Motor keeps running after release.
	 * - Only sets the motor on a press, so macros on the same motor aren't overwritten.
	 * - Reads the motor instead of remembering, so a macro stopping it doesn't cost an extra press.
	 */
	Control& toggle(pros::AbstractMotor& motor, int mv = MAX_VOLTAGE) {
		const int voltage = Control::checkVoltage(mv);
		// Saves this binding to run every update()
		return ctl.add({input}, [*this, &motor, voltage](Binding& self) {
			if (!triggered(self)) return;
			// Past half the toggle voltage in its direction, so brake hold isn't mistaken for spinning
			const std::int32_t out = motor.get_voltage();
			const bool spinning = out != PROS_ERR && (voltage > 0 ? out > voltage / 2 : out < voltage / 2);
			motor.move_voltage(spinning ? 0 : voltage);
		});
	}

	/**
	 * Runs fn in its own thread in order to avoid disrupting the main program (op control).
	 * Triggering a macro while it's running asks it to stop (stopAsked()) instead of starting another.
	 */
	Control& macro(std::function<void()> fn) {
		// Saves this binding to run every update()
		return ctl.add({input}, [*this, fn](Binding& self) {
			if (!triggered(self)) return;
			if (self.running) pros::c::task_notify(self.task);
			else Control::launch(self, fn);
		});
	}

	/**
	 * Routines run in order, one per trigger.
	 * Loops back to the first after the last.
	 * Triggering while one runs asks it to stop (stopAsked()) and starts the next as soon as it returns.
	 */
	Control& altmacro(std::initializer_list<std::function<void()>> routines) {
		if (routines.size() == 0) return ctl;
		// Copy the list so it outlives this call
		std::vector<std::function<void()>> list(routines);
		// Saves this binding to run every update()
		return ctl.add({input}, [*this, list](Binding& self) {
			if (triggered(self)) {
				if (self.running) pros::c::task_notify(self.task);
				self.queued = true;
			}
			if (!self.queued || self.running) return;  // Routines never overlap
			self.queued = false;
			const int turn = self.step;
			self.step = (turn + 1) % list.size();  // Advance to the next routine
			Control::launch(self, list[turn]);
		});
	}

	/**
	 * Routines run in order, one per trigger.
	 * Loops back to the first after the last.
	 * Takes the routines directly instead of a braced list.
	 */
	template <typename... Fns>
	Control& altmacro(Fns... routines) {
		// Packs the routines into a braced list
		return altmacro({std::function<void()>(routines)...});
	}

private:
	Control& ctl;
	Input input;
	bool release = false;           // onRelease()
	std::uint32_t minHold = 0;      // heldFor() [ms]
	std::uint32_t maxHold = 0;      // heldUnder(), 0 means no limit [ms]
	std::uint32_t every   = 0;      // repeat(), 0 means fire once [ms]
	std::function<bool()> allowed;  // onlyIf(), empty means always allowed
	std::string pattern;            // rumble(), empty means no rumble

	/**
	 * Remembers when the button went down, so hold times can be measured.
	 */
	void track(Binding& self) const {
		if (ctl.pressed(input)) {
			self.armed     = true;
			self.fired     = false;
			self.pressedAt = ctl.time;
		}
		if (!ctl.held(input)) self.armed = false;
	}

	// How long the current or last press lasted [ms]
	std::uint32_t heldTime(const Binding& self) const { return ctl.time - self.pressedAt; }

	// Condition from onlyIf(), true when none was given
	bool allows() const { return !allowed || allowed(); }

	// Rumble from rumble(), if one was given
	void buzz() const { if (!pattern.empty()) ctl.ctrl.rumble(pattern.c_str()); }

	/**
	 * True on the update this binding should fire, once every modifier agrees.
	 */
	bool triggered(Binding& self) const {
		track(self);
		bool due = false;
		if (release) {
			// Released, and the press lasted within heldFor() and heldUnder()
			const std::uint32_t held = heldTime(self);
			due = ctl.released(input) && held >= minHold && (maxHold == 0 || held < maxHold);
		} else if (self.armed && heldTime(self) >= minHold) {
			// Held long enough: fire once, then again every repeat() interval
			due = !self.fired || (every > 0 && ctl.time - self.firedAt >= every);
		}
		if (!due) return false;
		self.fired   = true;
		self.firedAt = ctl.time;
		if (!allows()) return false;  // Skipped until the next time it's due
		buzz();
		return true;
	}

	// True while hold() should be on, once heldFor() and onlyIf() agree; rumbles as it turns on
	bool holding(Binding& self) const {
		track(self);
		const bool waiting = minHold > 0 && (!self.armed || heldTime(self) < minHold);
		const bool on = ctl.held(input) && !waiting && allows();
		if (on && !self.state) buzz();
		return on;
	}
};

// Return When and WhenPair, which are defined after Control
inline When Control::when(Input input) { return When(*this, input); }
inline WhenPair Control::when(Pair pair) { return WhenPair(*this, pair); }
#pragma endregion
////////////////////////////////////////////////////////////////

}
