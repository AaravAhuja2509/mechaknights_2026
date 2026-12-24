#include "main.h"
#include "lemlib/api.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <new> // needed by applyGains (rebuilds LemLib's PID objects)

// ============================================================================
// WHAT CHANGED IN THIS VERSION (turn fixes, 1 tracking wheel)
//   - Every auton turn now gets TURN_TIMEOUT (2000 ms) instead of 500-1000 ms.
//     A turn that settles early still ends early, so this costs no time. It
//     only stops turns from being cut off before they finish.
//   - Turns count as done after 300 ms within 1 degree (was 500 ms within
//     1.5 degrees), or 150 ms within 0.5 degrees (same as before).
//   - The tuner's turn test uses a size and speed you pick (L1/L2 size,
//     R1/R2 speed), so you can test the turns your auton really does,
//     e.g. 145 degrees at speed 64, not only 90 degrees at full speed.
//   - The "creep forward until the claw sees something" loops are now one
//     function, creepToObject(), with a pros::delay(10) and a timeout.
//   - The horizontal tracking wheel is gone: one vertical wheel (port -15,
//     offset 0) + IMU. The horizontal wheel's code and comments are removed.
//   - Brain line 1 shows the vertical wheel vs the motor encoders again (the
//     push test in section 5 uses it). Line 2 shows the turn test settings.
// Still the same:
//   - Autograb closes the claw when something is within 140 mm. It is on in
//     driver control and off in autonomous (aug switches it).
//   - driveTo(x, y): turn to face a field point, then driveStraight to it.
//   - L2 drives the slide to its bottom stop and re-zeros it there.
//   - Read "TUNING ORDER" in section 5 before retuning.
// ============================================================================

// ============================================================================
// HOW THE THREE PID CONTROLLERS WORK TOGETHER
//
//   Lateral PID         distance left to drive (inches)  -> forward/back power
//   Angular PID         heading error for a TURN (deg)   -> turning power
//   Straight heading    heading error while DRIVING      -> left/right difference
//
// Turns (and curved moves such as moveToPoint / moveToPose) are run by LemLib.
// Straight drives use driveStraight(): one loop doing lateral PID + heading
// hold, and it is the only thing writing to the drive motors while it runs.
// ============================================================================

// ============================================================================
// 1. ROBOT SETTINGS
//    Change numbers here, not further down.
// ============================================================================

// ---- Drivetrain --------------------------------------------------------------
pros::MotorGroup rightMotors({6, 7, 8}, pros::MotorGearset::green);
pros::MotorGroup leftMotors({-3, -4, -5}, pros::MotorGearset::green);

const double DRIVE_WHEEL_DIAMETER = 3.25; // inches
const double DRIVE_WHEEL_RPM = 333;		  // 200 rpm green motors geared up
const double DRIVE_MOTOR_RPM = 200;		  // green motors
const double TRACK_WIDTH = 12;			  // inches, centre of left wheels to centre of right wheels
const float HORIZONTAL_DRIFT = 2;		  // 2 = every drive wheel is an omni (LemLib's value for that)

// ---- Sensors -----------------------------------------------------------------
pros::Imu imu(16);
pros::Distance distance(2);

// One tracking wheel, vertical (it measures forward/back and gives Y).
// Heading comes from the IMU. There is no horizontal wheel, so sideways
// sliding (for example being pushed) is not measured.
// LemLib's offset = how far the wheel sits sideways from the turning centre,
// negative = left of centre.
// A VEX "2 inch" omni really rolls at 2.125" (lemlib::Omniwheel::NEW_2).
// Check it with the push test in section 5 and change it if the 48" push is off.
const float TRACKING_DIAMETER = lemlib::Omniwheel::NEW_2; // 2.125
const float VERTICAL_OFFSET = 0;						  // inches

// Vertical wheel: flip the sign (-15 <-> 15) if Y goes DOWN when you push
// the robot forward.
pros::Rotation verticalEnc(-15);

// ---- PID gains ---------------------------------------------------------------
// Starting points = your last tuned numbers (same motors and gearing).
// Retune them with the tuner (section 5), then copy the final numbers here.
const float DRIVE_KP = 8, DRIVE_KI = 0.05, DRIVE_KD = 10;
const float TURN_KP = 3, TURN_KI = 0.00, TURN_KD = 16;
const float STRAIGHT_KP = 3, STRAIGHT_KI = 0, STRAIGHT_KD = 10; // heading hold while driving

// ---- Shared drive settings ---------------------------------------------------
// Used by LemLib's linear controller AND by driveStraight, so both behave alike.
const float DRIVE_WINDUP_RANGE = 3;	 // inches: I only builds up inside this range
const float DRIVE_SMALL_ERROR = 1;	 // inches
const int DRIVE_SMALL_TIMEOUT = 100; // ms inside the small range = done
const float DRIVE_LARGE_ERROR = 3;	 // inches
const int DRIVE_LARGE_TIMEOUT = 500; // ms inside the large range = done
const float DRIVE_SLEW = 20;		 // max power increase per 10 ms (0 = off)

// ---- Turn settings -----------------------------------------------------------
// TURN_TIMEOUT is the most time one turn may take. A turn that settles sooner
// ends sooner, so a long timeout costs nothing. A short one cuts turns off
// wherever they are, which is what made the auton turns inconsistent.
const int TURN_TIMEOUT = 1500;		// ms, used by every turn in the auton
const float TURN_SMALL_ERROR = 0.5; // degrees
const int TURN_SMALL_TIMEOUT = 150; // ms inside the small range = done
const float TURN_LARGE_ERROR = 1;	// degrees (was 1.5)
const int TURN_LARGE_TIMEOUT = 300; // ms inside the large range = done (was 500)

// Straight heading PID limits.
const float STRAIGHT_WINDUP_RANGE = 3;	  // degrees: I only builds up inside this range
const float STRAIGHT_I_LIMIT = 200;		  // cap on the stored I sum
const float STRAIGHT_MAX_CORRECTION = 50; // max left/right difference, of 127

// ---- Mechanisms --------------------------------------------------------------
pros::Motor claw(11, pros::MotorGearset::green);
pros::MotorGroup slide({1, -10}, pros::MotorGearset::blue);
pros::Motor toggle(20);

const double slide_UP = 800;
const double GEAR_RATIO = 6.0;
const double CLAW_UP = 120 * GEAR_RATIO;
bool slideAuto = false;
bool aug = true; // autograb on/off (driver control turns it on, autonomous turns it off)
const double heights[] = {400, 1100, 2300, 4000, 5400, 7000};

pros::Controller master(pros::E_CONTROLLER_MASTER);

// ============================================================================
// 2. LEMLIB SETUP
// ============================================================================

lemlib::TrackingWheel verticalWheel(&verticalEnc, TRACKING_DIAMETER, VERTICAL_OFFSET);

lemlib::Drivetrain drivetrain(&leftMotors,			// left side
							  &rightMotors,			// right side
							  TRACK_WIDTH,			// track width, inches
							  DRIVE_WHEEL_DIAMETER, // drive wheel size, inches
							  DRIVE_WHEEL_RPM,		// wheel rpm
							  HORIZONTAL_DRIFT		// horizontal drift
);

// Odometry: the vertical wheel gives forward/back, the IMU gives heading.
lemlib::OdomSensors sensors(&verticalWheel, // vertical tracking wheel 1
							nullptr,		// vertical tracking wheel 2
							nullptr,		// horizontal tracking wheel 1 (none)
							nullptr,		// horizontal tracking wheel 2 (none)
							&imu);

// Driving forward/back (LemLib moves such as moveToPoint).
lemlib::ControllerSettings linearController(DRIVE_KP,
											DRIVE_KI,
											DRIVE_KD,
											DRIVE_WINDUP_RANGE,	 // anti-windup range
											DRIVE_SMALL_ERROR,	 // small error range, inches
											DRIVE_SMALL_TIMEOUT, // small error timeout, ms
											DRIVE_LARGE_ERROR,	 // large error range, inches
											DRIVE_LARGE_TIMEOUT, // large error timeout, ms
											DRIVE_SLEW			 // slew (max acceleration)
);

// Turning.
lemlib::ControllerSettings angularController(TURN_KP,
											 TURN_KI,
											 TURN_KD,
											 3,					 // anti-windup range
											 TURN_SMALL_ERROR,	 // small error range, degrees
											 TURN_SMALL_TIMEOUT, // small error timeout, ms
											 TURN_LARGE_ERROR,	 // large error range, degrees
											 TURN_LARGE_TIMEOUT, // large error timeout, ms
											 0					 // slew (0 = off)
);

lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors);

// ============================================================================
// 3. STRAIGHT DRIVING (lateral PID + straight heading PID)
// ============================================================================

// A PID that uses the real time between updates.
// The I and D terms are scaled to a 10 ms step, which is what LemLib's PID
// assumes, so the same lP/lI/lD numbers mean the same thing in both places.
class TimedPID
{
public:
	TimedPID(float kP, float kI, float kD, float windupRange, float integralLimit, float outputLimit)
		: kP(kP), kI(kI), kD(kD), windupRange(windupRange),
		  integralLimit(integralLimit), outputLimit(outputLimit) {}

	void setGains(float p, float i, float d)
	{
		kP = p;
		kI = i;
		kD = d;
	}

	// Call before every new movement.
	void reset()
	{
		integral = 0;
		prevError = 0;
		derivative = 0;
		lastMicros = 0;
	}

	float update(float error)
	{
		const std::uint64_t now = pros::micros();
		float steps = 1; // elapsed time in units of 10 ms
		bool first = lastMicros == 0;
		if (!first)
		{
			steps = (now - lastMicros) / 10000.0f;
			if (steps < 0.1f) // guard against a near-zero dt spike
				steps = 0.1f;
		}
		lastMicros = now;

		// Integral: only near the target, reset when the error crosses zero.
		if ((error > 0) != (prevError > 0))
			integral = 0;
		if (windupRange != 0 && std::fabs(error) > windupRange)
			integral = 0;
		else
			integral += error * steps;
		if (integral > integralLimit)
			integral = integralLimit;
		if (integral < -integralLimit)
			integral = -integralLimit;

		// Derivative: change per 10 ms, lightly smoothed so sensor steps don't kick.
		float rawDerivative = first ? 0 : (error - prevError) / steps;
		derivative = 0.5f * derivative + 0.5f * rawDerivative;
		prevError = error;

		float out = kP * error + kI * integral + kD * derivative;
		if (out > outputLimit)
			out = outputLimit;
		if (out < -outputLimit)
			out = -outputLimit;
		return out;
	}

private:
	float kP, kI, kD;
	float windupRange, integralLimit, outputLimit;
	float integral = 0, prevError = 0, derivative = 0;
	std::uint64_t lastMicros = 0;
};

TimedPID straightLateralPID(DRIVE_KP, DRIVE_KI, DRIVE_KD, DRIVE_WINDUP_RANGE, 1000, 127);
TimedPID straightHeadingPID(STRAIGHT_KP, STRAIGHT_KI, STRAIGHT_KD, STRAIGHT_WINDUP_RANGE,
							STRAIGHT_I_LIMIT, STRAIGHT_MAX_CORRECTION);

// Live gains (the tuner changes these). Start at the values from section 1.
float lP = DRIVE_KP, lI = DRIVE_KI, lD = DRIVE_KD;
float aP = TURN_KP, aI = TURN_KI, aD = TURN_KD;
float sP = STRAIGHT_KP, sI = STRAIGHT_KI, sD = STRAIGHT_KD;

// Set to true from any task to stop a driveStraight early.
std::atomic<bool> straightCancel{false};
std::atomic<bool> straightRunning{false};

struct StraightResult
{
	float distanceError; // inches short of the target (negative = went past)
	float overshoot;	 // furthest it went past the target, inches
	float sideways;		 // drift to the right of the start line, inches
	float headingError;	 // held heading minus final heading, degrees
	int timeMs;			 // how long it took
	bool timedOut;		 // true if it hit the timeout instead of settling
};

// Wait until no LemLib motion is running. (Don't use chassis.waitUntilDone()
// before the first motion: in LemLib 0.5.6 it never returns until a motion
// has finished at least once.)
void waitForChassisIdle()
{
	while (chassis.isInMotion())
		pros::delay(10);
}

// Drive straight `inches` (negative = backwards) while holding a heading.
//   heading:  NAN (default) = keep the heading the robot has now,
//             or a number = hold that field heading (e.g. 90).
//   maxSpeed: 0-127.
// Blocks until it settles, times out, is cancelled, or the robot is disabled.
StraightResult driveStraight(float inches, int timeoutMs, float maxSpeed = 127, float heading = NAN)
{
	// Never share the drive motors with a LemLib motion.
	if (chassis.isInMotion())
	{
		chassis.cancelAllMotions();
		waitForChassisIdle();
	}

	straightCancel = false;
	straightRunning = true;

	straightLateralPID.setGains(lP, lI, lD);
	straightLateralPID.reset();
	straightHeadingPID.setGains(sP, sI, sD);
	straightHeadingPID.reset();

	const lemlib::Pose start = chassis.getPose();
	const float holdHeading = std::isnan(heading) ? start.theta : heading;
	// Unit vector along the held heading. LemLib: 0 deg = +Y, clockwise positive.
	const float fx = std::sin(lemlib::degToRad(holdHeading));
	const float fy = std::cos(lemlib::degToRad(holdHeading));
	const float direction = inches >= 0 ? 1 : -1;

	if (maxSpeed > 127)
		maxSpeed = 127;
	if (maxSpeed < 0)
		maxSpeed = 0;

	const std::uint32_t startMs = pros::millis();
	std::uint32_t loopTime = startMs;
	int smallSince = -1, largeSince = -1;
	float furthest = 0, prevForward = 0;
	float along = 0, headErr = 0, distErr = inches;
	bool timedOut = false;

	while (true)
	{
		const int elapsed = pros::millis() - startMs;
		if (elapsed >= timeoutMs)
		{
			timedOut = true;
			break;
		}
		if (straightCancel || pros::competition::is_disabled())
			break;

		// ---- Where are we, measured along and across the start line?
		const lemlib::Pose pose = chassis.getPose();
		const float dx = pose.x - start.x;
		const float dy = pose.y - start.y;
		along = dx * fx + dy * fy; // inches driven along the line
		distErr = inches - along;
		// Shortest signed angle, so 359 -> 1 is +2, not -358.
		headErr = lemlib::angleError(holdHeading, pose.theta, false);

		if (along * direction > furthest)
			furthest = along * direction;

		// ---- Exit: inside the small or large range for long enough.
		const int now = pros::millis();
		if (std::fabs(distErr) < DRIVE_SMALL_ERROR)
		{
			if (smallSince < 0)
				smallSince = now;
		}
		else
			smallSince = -1;
		if (std::fabs(distErr) < DRIVE_LARGE_ERROR)
		{
			if (largeSince < 0)
				largeSince = now;
		}
		else
			largeSince = -1;
		if ((smallSince >= 0 && now - smallSince >= DRIVE_SMALL_TIMEOUT) ||
			(largeSince >= 0 && now - largeSince >= DRIVE_LARGE_TIMEOUT))
			break;

		// ---- Lateral PID: forward/back power.
		float forward = straightLateralPID.update(distErr);
		if (forward > maxSpeed)
			forward = maxSpeed;
		if (forward < -maxSpeed)
			forward = -maxSpeed;
		// Slew only limits speeding up, so braking is never delayed.
		if (DRIVE_SLEW > 0 && std::fabs(forward) > std::fabs(prevForward))
		{
			if (forward > prevForward + DRIVE_SLEW)
				forward = prevForward + DRIVE_SLEW;
			if (forward < prevForward - DRIVE_SLEW)
				forward = prevForward - DRIVE_SLEW;
		}
		prevForward = forward;

		// ---- Straight heading PID: left/right difference.
		// Positive error = robot has turned left of the line, so speed up the
		// left side. Same for forward and backward (it's a heading hold).
		const float correction = straightHeadingPID.update(headErr);

		// ---- Combine. Steering gets priority: shrink forward power so that
		// forward + correction never goes past 127.
		const float room = 127 - std::fabs(correction);
		if (forward > room)
			forward = room;
		if (forward < -room)
			forward = -room;

		leftMotors.move(static_cast<int>(std::lround(forward + correction)));
		rightMotors.move(static_cast<int>(std::lround(forward - correction)));

		pros::Task::delay_until(&loopTime, 10); // steady 100 Hz loop
	}

	// Stop cleanly (brake mode is HOLD, so the robot stays put).
	leftMotors.move(0);
	rightMotors.move(0);
	straightRunning = false;

	const lemlib::Pose end = chassis.getPose();
	const float edx = end.x - start.x;
	const float edy = end.y - start.y;
	StraightResult result;
	result.distanceError = inches - (edx * fx + edy * fy);
	result.overshoot = furthest > std::fabs(inches) ? furthest - std::fabs(inches) : 0;
	result.sideways = edx * fy - edy * fx;
	result.headingError = lemlib::angleError(holdHeading, end.theta, false);
	result.timeMs = pros::millis() - startMs;
	result.timedOut = timedOut;
	return result;
}

// Turn in place with LemLib's angular PID. Blocks until done.
// Use TURN_TIMEOUT as the timeout unless you have a reason not to.
void turnTo(float heading, int timeoutMs, int maxSpeed = 127)
{
	waitForChassisIdle();
	lemlib::TurnToHeadingParams params;
	params.maxSpeed = maxSpeed;
	chassis.turnToHeading(heading, timeoutMs, params, false); // false = wait for it
}

// Drive to field point (x, y) in a straight line:
//   1. work out the heading that points at (x, y) from where the robot is NOW
//   2. turn to it (skipped if already within 3 degrees)
//   3. driveStraight the distance, holding that heading
//   forwards false = back of the robot leads (it faces away from the point).
//   timeoutMs is for the drive only; the turn gets TURN_TIMEOUT.
// Because the target is a field point, any error from the previous move is
// fixed here instead of piling up.
void driveTo(float x, float y, int timeoutMs, bool forwards = true, float maxSpeed = 127)
{
	waitForChassisIdle();
	const lemlib::Pose p = chassis.getPose();
	const float dx = x - p.x;
	const float dy = y - p.y;
	const float dist = std::sqrt(dx * dx + dy * dy);
	float heading = lemlib::radToDeg(std::atan2(dx, dy)); // 0 = +Y, 90 = +X
	if (!forwards)
		heading += 180; // face away from the point
	if (std::fabs(lemlib::angleError(heading, p.theta, false)) > 3)
		turnTo(heading, TURN_TIMEOUT);
	driveStraight(forwards ? dist : -dist, timeoutMs, maxSpeed, heading);
}

// Boomerang: curve to (x, y) and arrive facing `heading`. Blocks until done.
// Uses LemLib's moveToPose, so it runs on the lateral + angular (turn) PIDs.
//   forwards  false = drive the curve backwards (back of the robot leads)
//   maxSpeed  0-127, caps driving + turning together
//   lead      0.3 = heads toward the target early ... 0.7 = wide, late curve
//   drift     LemLib caps curve speed at sqrt(drift * radius * 9.8).
//             2 crawls at ~20/127 on short curves, 8 is the default here.
//   minSpeed  0 = off: slows down and settles on the target.
//             20+ = never slower than this, ends as soon as it crosses the
//             target line (less precise, can carry past). Good for chaining.
// Note: within 7.5" of the target LemLib stops following the curve and just
// turns to the final heading. Keep that in mind on short curves.
void curveTo(float x, float y, float heading, int timeoutMs,
			 bool forwards = true, float maxSpeed = 127,
			 float lead = 0.5, float drift = 8,
			 float minSpeed = 0)
{
	waitForChassisIdle();

	lemlib::Pose p = chassis.getPose();
	printf("CURVE START: X %.2f Y %.2f H %.2f  TARGET: X %.2f Y %.2f H %.2f\n",
		   p.x, p.y, p.theta, x, y, heading);

	lemlib::MoveToPoseParams params;
	params.forwards = forwards;
	params.maxSpeed = maxSpeed;
	params.lead = lead;
	params.horizontalDrift = drift;
	params.minSpeed = minSpeed;

	chassis.moveToPose(x, y, heading, timeoutMs, params, false);

	p = chassis.getPose();
	printf("CURVE END: X %.2f Y %.2f H %.2f\n", p.x, p.y, p.theta);
}

// ============================================================================
// 4. BRAIN SCREEN
//    X/Y/heading, tracking wheel vs motor encoders, IMU, gains, last test.
// ============================================================================

// Results of the last test.
float lastError = 0;	  // inches (drive) or degrees (turn) off target at the end
float lastOvershoot = 0;  // how far it went past the target
float lastSideways = 0;	  // sideways drift, inches
float lastHeadingErr = 0; // drive test: heading drift, degrees
int lastTimeMs = 0;		  // how long the move took

// Tuner turn test: how big a turn and how fast (section 5: L1/L2 and R1/R2
// change these). Starts as your auton's 35 -> 180 turn: 145 degrees at 64.
float turnTestAngle = 145; // degrees, 5 to 170
int turnTestSpeed = 64;	   // max turn speed, 20 to 127

// Sensor readings at the last reset, so the screen shows distance since then.
double vertStartIn = 0;
double motorStartIn = 0;

double wheelInches(pros::Rotation &enc)
{
	double wheelDegrees = enc.get_position() / 100.0; // centidegrees -> degrees
	return wheelDegrees / 360.0 * M_PI * TRACKING_DIAMETER;
}

double motorEncoderInches()
{
	// Average of both sides: motor degrees -> wheel degrees -> inches.
	double motorDegrees = (leftMotors.get_position() + rightMotors.get_position()) / 2.0;
	double wheelDegrees = motorDegrees * DRIVE_WHEEL_RPM / DRIVE_MOTOR_RPM;
	return wheelDegrees / 360.0 * M_PI * DRIVE_WHEEL_DIAMETER;
}

// Robot position becomes 0,0,0 and the screen distances go back to 0.
void resetAll()
{
	chassis.setPose(0, 0, 0);
	vertStartIn = wheelInches(verticalEnc);
	motorStartIn = motorEncoderInches();
}

// Runs in its own task, 20 times a second. It only reads, never drives.
void screenLoop()
{
	while (true)
	{
		lemlib::Pose pose = chassis.getPose();
		double vert = wheelInches(verticalEnc) - vertStartIn;
		double motor = motorEncoderInches() - motorStartIn;

		pros::lcd::print(0, "X %.2f  Y %.2f  H %.2f", pose.x, pose.y, pose.theta);
		pros::lcd::print(1, "Vert %.2f in  Motors %.2f in", vert, motor);
		pros::lcd::print(2, "IMU %.2f  Turn test %.0f deg @ %d", imu.get_rotation(), turnTestAngle, turnTestSpeed);
		pros::lcd::print(3, "Lateral  P %.2f  I %.3f  D %.2f", lP, lI, lD);
		pros::lcd::print(4, "Angular  P %.2f  I %.3f  D %.2f", aP, aI, aD);
		pros::lcd::print(5, "Straight P %.2f  I %.3f  D %.2f", sP, sI, sD);
		pros::lcd::print(6, "Last: err %.2f  overshoot %.2f  %d ms", lastError, lastOvershoot, lastTimeMs);
		pros::lcd::print(7, "Drift: sideways %.2f in  heading %.2f", lastSideways, lastHeadingErr);
		pros::delay(50);
	}
}

// ============================================================================
// 5. LIVE PID TUNER   (runs at the start of driver control while TUNING = true)
//
//   LEFT / RIGHT   pick a gain: lP lI lD (lateral), aP aI aD (turning),
//                               sP sI sD (straight heading)
//   UP / DOWN      change it
//   A              run a test:
//                    lateral or straight gains -> reset to 0,0,0 and
//                                                 driveStraight DRIVE_TEST_DIST
//                    turn gains -> turn from 0 to the turn test size at the
//                                  turn test speed, next press back to 0
//   L1 / L2        turn test size  +5 / -5 degrees (5 to 170)
//   R1 / R2        turn test speed +5 / -5 (20 to 127)
//                  Both show on brain line 2. Set them to match a real auton
//                  turn: turnTo(180, ..., 64) while facing 35 = 145 deg @ 64.
//   X              reset position and screen distances to 0
//   Y              run the full autonomous() with the current gains
//   B              leave the tuner and drive normally
//   Joysticks      drive between tests
//
// ---- ODOMETRY CHECKS FIRST (do these before touching any gain) ---------------
//   1. Push test: press X, push the robot by hand straight forward 48" along a
//      tape measure. Brain line 1 "Vert" should read 48. If it reads e.g. 45.2,
//      set TRACKING_DIAMETER = 2.125 * 48 / 45.2. Y should be ~48, X ~0.
//      If Y goes negative, flip the vertical wheel's port sign (section 1).
//   2. Spin test: press X, then hold the right stick and spin in place for
//      5 full turns. X and Y should stay within ~1". If they wander in a circle,
//      VERTICAL_OFFSET is wrong: measure how far the wheel sits sideways from
//      the turning centre (negative = left) and put that in section 1.
//
// ---- TUNING ORDER -----------------------------------------------------------
//   Turn (aP aI aD) first, then lateral (lP lI lD), then straight (sP sI sD).
//   For each one: set I to 0, raise P until it overshoots a little and wobbles,
//   raise D until the wobble stops, then add a little I only if it stops short.
//   Targets: turn 90 deg -> err < 0.5, overshoot < 1, ~600 ms
//            drive 50"   -> err < 0.5", overshoot < 0.5", sideways < 0.5"
//            straight    -> heading drift < 1 deg over 50" (test both
//                           forward and backward: DRIVE_TEST_DIST = -50)
//   Turns: once 90 deg at full speed is good, also test the sizes and speeds
//   your auton uses (L1/L2, R1/R2), e.g. 145 @ 64, 40 @ 75, 90 @ 55.
//   A long buzz after a turn test = it ran out of TURN_TIMEOUT before settling.
//   All-omni drives slide more when they stop, so expect to need more D on
//   lateral and turn than before.
//
// Controller screen: one row per PID (l, a, s). The row with ">" holds the
// selected gain, and that gain is shown in [brackets].
// When you're happy, copy the numbers into section 1 and set TUNING = false.
// ============================================================================

const bool TUNING = true;
const float DRIVE_TEST_DIST = 25; // inches; make it negative to test backwards

void autonomous(); // defined in section 6, used by the Y button

const int NUM_GAINS = 9;
int selected = 0; // 0-2 lateral, 3-5 angular, 6-8 straight heading
float *gainValues[] = {&lP, &lI, &lD, &aP, &aI, &aD, &sP, &sI, &sD};
float gainSteps[] = {0.5, 0.01, 0.5, 0.1, 0.01, 0.5, 0.1, 0.01, 0.5};

// Push the tuner's gains into LemLib.
// LemLib's PID gains are const, so its PID objects are rebuilt in place. This
// is only safe while no LemLib motion is reading them, so wait for idle first.
void applyGains()
{
	waitForChassisIdle();
	chassis.lateralPID.~PID();
	new (&chassis.lateralPID) lemlib::PID(lP, lI, lD, DRIVE_WINDUP_RANGE, true);
	chassis.angularPID.~PID();
	new (&chassis.angularPID) lemlib::PID(aP, aI, aD, 3, true);
}

// Prints one controller row, e.g. ">s 2.0 [0.00] 10.0"
void printGainRow(int row, char name, int firstIndex)
{
	char text[32];
	char parts[3][10];
	const char *formats[3] = {"%.1f", "%.2f", "%.1f"}; // P, I, D
	for (int i = 0; i < 3; i++)
	{
		char number[8];
		std::snprintf(number, sizeof(number), formats[i], *gainValues[firstIndex + i]);
		if (selected == firstIndex + i)
			std::snprintf(parts[i], sizeof(parts[i]), "[%s]", number);
		else
			std::snprintf(parts[i], sizeof(parts[i]), " %s ", number);
	}
	char marker = (selected >= firstIndex && selected < firstIndex + 3) ? '>' : ' ';
	std::snprintf(text, sizeof(text), "%c%c%s%s%s", marker, name, parts[0], parts[1], parts[2]);
	master.print(row, 0, "%-19.19s", text);
}

void showTuner()
{
	printGainRow(0, 'l', 0);
	pros::delay(60); // the controller screen needs a gap between prints
	printGainRow(1, 'a', 3);
	pros::delay(60);
	printGainRow(2, 's', 6);
	pros::delay(60);
}

void runTest()
{
	applyGains();
	int start = pros::millis();

	if (selected < 3 || selected >= 6) // straight test: lateral + straight heading PID
	{
		resetAll();
		StraightResult r = driveStraight(DRIVE_TEST_DIST, 4000);
		lastError = r.distanceError;
		lastOvershoot = r.overshoot;
		lastSideways = r.sideways;
		lastHeadingErr = r.headingError;
		if (r.timedOut)
			master.rumble("-"); // long buzz = it never settled
	}
	else // turn test: 0 -> turnTestAngle, next press back to 0 (LemLib angular PID)
	{
		const float startHeading = chassis.getPose().theta;
		// Go to whichever end (0 or turnTestAngle) is further from where we are.
		const float toZero = std::fabs(lemlib::angleError(0, startHeading, false));
		const float toAngle = std::fabs(lemlib::angleError(turnTestAngle, startHeading, false));
		const float target = toZero < toAngle ? turnTestAngle : 0;
		// +1 = turning clockwise (heading going up), -1 = counter-clockwise.
		const float direction = lemlib::angleError(target, startHeading, false) >= 0 ? 1 : -1;
		float past = 0;

		// Same turn the auton does: same exit rules, timeout and speed cap.
		lemlib::TurnToHeadingParams params;
		params.maxSpeed = turnTestSpeed;
		const int turnStart = pros::millis();
		chassis.turnToHeading(target, TURN_TIMEOUT, params); // runs in the background
		while (chassis.isInMotion())
		{
			// How far it has gone past the target (0 until it gets there).
			float beyond = lemlib::angleError(chassis.getPose().theta, target, false) * direction;
			if (beyond > past)
				past = beyond;
			pros::delay(10);
		}
		const int turnMs = pros::millis() - turnStart;

		lemlib::Pose end = chassis.getPose();
		lastError = lemlib::angleError(target, end.theta, false);
		lastOvershoot = past;
		// The tracking wheel sits on the turning centre, so X and Y should stay
		// near 0 in a turn. If they move a lot, check VERTICAL_OFFSET.
		lastSideways = std::sqrt(end.x * end.x + end.y * end.y);
		lastHeadingErr = 0;
		const bool timedOut = turnMs >= TURN_TIMEOUT - 10;
		if (timedOut)
			master.rumble("-"); // long buzz = it ran out of time, never settled
		printf("TURN TEST: %.0f -> %.0f at speed %d: err %.2f, overshoot %.2f, %d ms%s\n",
			   startHeading, target, turnTestSpeed, lastError, lastOvershoot, turnMs,
			   timedOut ? " (TIMED OUT)" : "");
	}

	lastTimeMs = pros::millis() - start;
}

void tuner()
{
	resetAll();
	showTuner();

	while (true)
	{
		chassis.arcade(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
					   master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));

		bool changed = false;

		if (master.get_digital_new_press(DIGITAL_RIGHT))
		{
			selected = (selected + 1) % NUM_GAINS;
			changed = true;
		}
		if (master.get_digital_new_press(DIGITAL_LEFT))
		{
			selected = (selected + NUM_GAINS - 1) % NUM_GAINS;
			changed = true;
		}
		if (master.get_digital_new_press(DIGITAL_UP))
		{
			*gainValues[selected] += gainSteps[selected];
			changed = true;
		}
		if (master.get_digital_new_press(DIGITAL_DOWN))
		{
			*gainValues[selected] -= gainSteps[selected];
			if (*gainValues[selected] < 0)
				*gainValues[selected] = 0;
			changed = true;
		}

		// ---- Turn test size (L1 / L2) and speed (R1 / R2), shown on brain line 2
		if (master.get_digital_new_press(DIGITAL_L1) && turnTestAngle < 170)
			turnTestAngle += 5;
		if (master.get_digital_new_press(DIGITAL_L2) && turnTestAngle > 5)
			turnTestAngle -= 5;
		if (master.get_digital_new_press(DIGITAL_R1))
		{
			turnTestSpeed += 5;
			if (turnTestSpeed > 127)
				turnTestSpeed = 127;
		}
		if (master.get_digital_new_press(DIGITAL_R2))
		{
			turnTestSpeed -= 5;
			if (turnTestSpeed < 20)
				turnTestSpeed = 20;
		}

		if (master.get_digital_new_press(DIGITAL_A))
		{
			runTest();
			changed = true;
		}
		if (master.get_digital_new_press(DIGITAL_X))
		{
			resetAll();
			lastError = 0;
			changed = true;
		}
		if (master.get_digital_new_press(DIGITAL_Y))
		{
			applyGains();
			resetAll();
			autonomous();
			aug = true; // autonomous() turned autograb off
			changed = true;
		}
		if (master.get_digital_new_press(DIGITAL_B))
		{
			master.clear();
			return;
		}

		if (changed)
			showTuner();
		pros::delay(10);
	}
}

// ============================================================================
// 6. COMPETITION FUNCTIONS
// ============================================================================

void turnRelative(float degrees)
{
	turnTo(chassis.getPose().theta + degrees, TURN_TIMEOUT);
}

// Autograb: closes the claw ONCE when something comes within GRAB_MM of the
// distance sensor, then stays quiet so it never fights the driver's buttons.
// It re-arms only after the object has moved past CLEAR_MM (the gap between
// the two numbers stops sensor noise from re-triggering it).
// A manual open (clawManualOpen) also blocks it for 2 s AND until the object
// is gone, so opening with an object still in front does not re-grab it.
// While aug is off (autonomous runs the claw itself) it stays armed, so it
// grabs as soon as aug turns back on, same as before.
const int GRAB_MM = 140;
const int CLEAR_MM = 200;
const std::uint32_t MANUAL_LOCK_MS = 2000;
std::atomic<bool> grabArmed{true};
std::atomic<std::uint32_t> grabLockUntil{0};

// Call whenever the driver opens the claw by hand.
void clawManualOpen()
{
	grabArmed = false;
	grabLockUntil = pros::millis() + MANUAL_LOCK_MS;
}

void autograb()
{
	while (true)
	{
		const int mm = distance.get_distance();
		if (!aug)
		{
			grabArmed = true;
		}
		else if (grabArmed)
		{
			if (mm <= GRAB_MM)
			{
				pros::delay(100);
				claw.move(69);
				grabArmed = false; // one grab per object
			}
		}
		else if (mm > CLEAR_MM && pros::millis() >= grabLockUntil)
		{
			grabArmed = true; // object gone and lock over: ready for the next one
		}
		pros::delay(20);
	}
}

void autograb(int sp)
{
	while (true)
	{
		const int mm = distance.get_distance();
		if (!aug)
		{
			grabArmed = true;
		}
		else if (grabArmed)
		{
			if (mm <= GRAB_MM)
			{
				pros::delay(100);
				claw.move(sp);
				grabArmed = false; // one grab per object
			}
		}
		else if (mm > CLEAR_MM && pros::millis() >= grabLockUntil)
		{
			grabArmed = true; // object gone and lock over: ready for the next one
		}
		pros::delay(20);
	}
}

// Auton: drive forward at `speed` until the claw sensor sees something within
// GRAB_MM (autograb then closes the claw), then stop.
// Gives up after timeoutMs, so a missed object can't stall the whole auton.
// Returns true if it found something.
// The pros::delay(10) matters: a loop with no delay hogs the brain and can
// starve other tasks, such as LemLib's odometry.
const int CREEP_TIMEOUT = 3000; // ms
bool creepToObject(int speed, int timeoutMs = CREEP_TIMEOUT)
{
	const std::uint32_t start = pros::millis();
	bool found = false;
	while (pros::millis() - start < static_cast<std::uint32_t>(timeoutMs) &&
		   !pros::competition::is_disabled())
	{
		if (distance.get_distance() <= GRAB_MM)
		{
			found = true;
			break;
		}
		leftMotors.move(speed);
		rightMotors.move(speed);
		pros::delay(10);
	}
	leftMotors.move(0);
	rightMotors.move(0);
	return found;
}

void initialize()
{
	pros::lcd::initialize();
	chassis.calibrate(); // calibrates the IMU: keep the robot still

	resetAll();
	pros::Task screenTask(screenLoop);

	claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	claw.tare_position();
	slide.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD); // _all = both slide motors
	slide.tare_position_all();
	leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	rightMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

	pros::Task autograbTask(autograb);
}

void disabled() {}

void competition_initialize() {}

// ============================================================================
// AUTONOMOUS
// Start with the robot facing "forward" = heading 0.
// +Y is straight ahead of where the robot starts, +X is to its right.
//
//   driveTo(x, y, timeout)           drive forwards to (x, y)
//   driveTo(x, y, timeout, false)    drive backwards to (x, y)
//   turnTo(heading, TURN_TIMEOUT)    turn in place
//   curveTo(x, y, heading, timeout)  boomerang curve, arrive facing heading
//   creepToObject(speed)             drive forward until the claw sees something
// To fix a point: press X in the tuner at the start spot, push the robot to
// where it should be, and copy X and Y off the brain.
// ============================================================================
StraightResult driveBackward(float inches, int timeoutMs, float maxSpeed = 127, float heading = NAN)
{
	return driveStraight(-std::fabs(inches), timeoutMs, maxSpeed, heading);
}
void autonomous()
{
	aug = false;
	chassis.setPose(0, 8, 0);

	toggle.move(127);
	pros::delay(500);
	toggle.move(0);

	slide.move_absolute(400, 600);
	slideAuto = true;

	// ---- Score the preload
	turnTo(64, TURN_TIMEOUT, 64);
	driveStraight(23, 1200, 127); // backs in at heading 60 to score
	slide.move_absolute(100, 600);
	pros::delay(250);
	aug = false;
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	driveBackward(20, 1500, 127);
	turnTo(31, TURN_TIMEOUT, 64);
	// slide.move_absolute(1400, 200);
	driveStraight(34, 2000, 127);
	slide.move_absolute(00, 600);
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	aug = true;
	// turnTo(35, TURN_TIMEOUT, 64);
	driveStraight(7, 2000, 30);
	slide.move_absolute(900, 200);
	driveStraight(3, 1000, 30);
	turnTo(180, TURN_TIMEOUT, 64);
	driveStraight(22, 1100, 127);
	slide.move_absolute(300, 600);
	// driveTo(24, 31, 2250, true);
	pros::delay(250);
	aug = false;
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	driveBackward(15, 2000, 127);
	slide.move_absolute(0, 200);
	aug = true;
	turnTo(130, TURN_TIMEOUT, 64);
	driveStraight(22.5, 1500, 127);
	slide.move_absolute(00, 600);
	driveStraight(14, 1000, 40);
	slide.move_absolute(1400, 600);
	// turnTo(260, 1000);
	turnTo(270, TURN_TIMEOUT, 64);
	driveStraight(26, 1500, 60);
	slide.move_absolute(600, 600);
	pros::delay(250);
	aug = false;
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	pros::delay(100);
	slide.move_absolute(0, 600);
	driveBackward(36, 1500, 127);
	turnTo(180, TURN_TIMEOUT, 64);
	aug = true;
	// slide.move_absolute(0, 600);
	slide.move(-127);
	pros::delay(500);
	slide.move(0);
	creepToObject(40);
	pros::delay(500);
	driveBackward(14, 1500, 127);

	turnTo(270, TURN_TIMEOUT, 64);
	slide.move_absolute(1850, 600); // moved up: lifts during both drives
	driveStraight(36, 2500, 40);
	pros::delay(1000);
	slide.move_absolute(1200, 600);

	aug = false;
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	pros::delay(100);
	slide.move_absolute(0, 600);
	driveBackward(36, 1500, 127);
	turnTo(180, TURN_TIMEOUT, 64);

	aug = true;
	slide.move(-127);
	pros::delay(500);
	slide.move(0);
	creepToObject(40);
	pros::delay(1000);

	driveBackward(14, 1250, 127);
	slide.move_absolute(200, 600);
	turnTo(330, TURN_TIMEOUT, 64);
	slide.move_absolute(800, 600);
	driveStraight(25, 2000, 127);
	slide.move_absolute(100, 600);
	aug = false;
	pros::delay(500);
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	driveBackward(2, 1500, 127);
	turnTo(330, TURN_TIMEOUT, 64);
	driveBackward(22, 1500, 127);
	turnTo(180, TURN_TIMEOUT, 64);
	aug = true;
	slide.move(-127);
	pros::delay(2000);
	slide.move(0);
	creepToObject(40);
	pros::delay(1000);
	driveBackward(14, 1250, 100);
	slide.move_absolute(200, 600);
	turnTo(330, TURN_TIMEOUT, 64);
	slide.move_absolute(1200, 600);
	// driveStraight(22, 1500, 127);
	driveStraight(25, 2000, 40);
	slide.move_absolute(800, 600);
	aug = false;
	pros::delay(500);
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	driveBackward(2, 1500, 127);
	turnTo(320, TURN_TIMEOUT, 64);
	driveBackward(22, 1500, 127);
	turnTo(180, TURN_TIMEOUT, 64);
	aug = true;
	slide.move(-127);
	pros::delay(500);
	slide.move(0);
	creepToObject(40);
	pros::delay(1000);
	driveBackward(14, 1250, 100);
	slide.move_absolute(200, 600);
	turnTo(330, TURN_TIMEOUT, 64);
	slide.move_absolute(1800, 600);
	// driveStraight(22, 1500, 127);
	driveStraight(25, 2000, 40);
	slide.move_absolute(1200, 600);
	aug = false;
	pros::delay(500);
	claw.move(-127);
	pros::delay(250);
	claw.move(0);
	driveBackward(2, 1500, 127);
	turnTo(320, TURN_TIMEOUT, 64);
	driveBackward(22, 1500, 127);
	turnTo(180, TURN_TIMEOUT, 64);
	aug = true;
	slide.move(-127);
	pros::delay(500);
	slide.move(0);
	creepToObject(40);
	pros::delay(1000);
	driveBackward(14, 1250, 100);
	slide.move_absolute(0, 600);
	turnTo(330, TURN_TIMEOUT, 64);
	slide.move_absolute(2000, 600);
	// driveStraight(22, 1500, 127);
	driveStraight(25, 2000, 40);
	slide.move_absolute(1300, 600);
	aug = false;
	pros::delay(500);
	claw.move(-127);
	pros::delay(250);
	claw.move(0);

	driveBackward(22, 1500, 127);
	turnTo(180, TURN_TIMEOUT, 64);
	driveBackward(50, 1500, 127);
	turnTo(270, TURN_TIMEOUT, 64);
	driveBackward(5, 500, 127);
	toggle.move(127);
	pros::delay(500);
	toggle.move(0);
	driveStraight(55, 2500, 127);

	/*driveTo(-12.2, -4.0, 1000); // pull back out

	// ---- Run to the far side
	driveTo(-12.2, -34.0, 4500, false); // faces 0, backs down the field
	driveTo(-28.2, -34.0, 4500, false); // faces 90, backs left

	// ---- Push in and come back out (faces 180)
	driveTo(-28.2, -16.0, 2500, false);
	driveTo(-28.2, -32.0, 2500);

	// ---- Diagonal, then line up facing 270
	driveTo(-47.0, -13.2, 3500, false); // faces 135
	driveTo(-31.0, -13.2, 1500, false); // faces 270*/

	// ---- Cycles (unchanged: chained full-speed curves)
	/*for (int i = 0; i < 2; i++)
	{
		driveBackward(5, 1000, 64);
		slide.move_absolute(200, 600);
		aug = true;
		curveTo(-55, 14, 0, 4500, true, 96, 0.35, 2, 96);
		driveBackward(5, 1000, 64);
		// turnTo(175, 1000, 64);
		// driveStraight(5, 1000, 48);
		// driveBackward(5, 1000, 48);
		// turnTo(0, 1000, 64);
		slide.move_absolute(heights[i + 4], 600);
		curveTo(35, 24, 260, 4500, true, 127, 0.35, 2, 127);
		aug = false;
		claw.move(-100);
	}
	for (int i = 0; i < 3; i++)
	{
		curveTo(-55, 20, 0, 4500, true, 127, 0.35, 2, 127);
		curveTo(-45, -19, 348, 4500, false, 127, 0.35, 2, 127);
	}

	// ---- Finish
	chassis.moveToPose(-57.5, -50, 90, 2500, {.forwards = false}, false);
	driveTo(-50, -50, 2500, false); // faces 270, backs right
	driveTo(-60, -50, 2500);		// forward 10
	turnTo(315, 1000);
	chassis.moveToPoint(-70, -70, 2500, {.forwards = false}, false);*/
}

int slideStage = 0;
bool slideHoming = false;	 // true while L2 is driving the slide to the bottom
std::uint32_t homeStart = 0; // when L2 was pressed (ms)
bool xDriving = false;		 // true while X is creeping forward to grab

// True if the driver is touching anything other than X: a stick past a small
// deadband or any other button held. Uses get_digital (held), not
// get_digital_new_press, so it doesn't eat the presses the handlers below use.
bool otherDriverInput()
{
	const int DEADBAND = 10;
	const pros::controller_analog_e_t sticks[] = {
		pros::E_CONTROLLER_ANALOG_LEFT_X, pros::E_CONTROLLER_ANALOG_LEFT_Y,
		pros::E_CONTROLLER_ANALOG_RIGHT_X, pros::E_CONTROLLER_ANALOG_RIGHT_Y};
	for (auto s : sticks)
		if (std::abs(master.get_analog(s)) > DEADBAND)
			return true;

	const pros::controller_digital_e_t buttons[] = {
		DIGITAL_A, DIGITAL_B, DIGITAL_Y, DIGITAL_L1, DIGITAL_L2, DIGITAL_R1,
		DIGITAL_R2, DIGITAL_UP, DIGITAL_DOWN, DIGITAL_LEFT, DIGITAL_RIGHT};
	for (auto b : buttons)
		if (master.get_digital(b))
			return true;
	return false;
}

void opcontrol()
{
	aug = true; // autograb on for driver control

	if (TUNING)
		tuner();

	while (true)
	{
		int throttle = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

		// ---- X:  forward until autograb has something. Cancelled by
		// pressing X again, reaching an object, or any other stick/button input.
		if (master.get_digital_new_press(DIGITAL_X))
		{
			if (xDriving)
			{
				xDriving = false; // second press: cancel
			}
			else
			{
				xDriving = true;
				aug = true;
				grabArmed = true; // grab even if a manual-open lock is pending
				grabLockUntil = 0;
			}
		}
		if (xDriving && (otherDriverInput() || distance.get_distance() <= GRAB_MM))
			xDriving = false;

		// ---- Drive: split arcade (left stick forward/back, right stick turns)
		if (xDriving)
		{
			leftMotors.move(40);
			rightMotors.move(40);
		}
		else
		{
			chassis.arcade(throttle, turn); // also stops the motors right after X ends
		}

		// ---- Toggle
		if (master.get_digital(DIGITAL_A))
			toggle.move_velocity(600);
		else
			toggle.move_velocity(0);

		// ---- Claw
		if (master.get_digital_new_press(DIGITAL_R1))
		{
			claw.move(80);
		}
		if (master.get_digital_new_press(DIGITAL_R2))
		{
			clawManualOpen(); // before moving, so autograb can't close it mid-open
			claw.move(-80);
			pros::delay(125);
			claw.move(0);
		}

		// ---- Slide: L1 up, DOWN down, otherwise hold (unless a preset is moving it)
		if (master.get_digital(DIGITAL_L1))
		{
			slide.move(127);
			slideAuto = false;
			slideHoming = false; // L1/DOWN always win over L2
		}
		else if (master.get_digital(DIGITAL_DOWN))
		{
			slide.move(-127);
			slideAuto = false;
			slideHoming = false;
		}
		else if (!slideAuto)
		{
			slide.move(0);
		}

		// ---- UP: step through 4 slide heights
		if (master.get_digital_new_press(DIGITAL_UP))
		{
			if (slideStage < 4)
				slideStage++;
			slide.move_absolute(heights[slideStage - 1], 600);
			slideAuto = true;
			slideHoming = false;
		}

		// ---- L2: drive the slide down until it hits the bottom, then call that 0
		if (master.get_digital_new_press(DIGITAL_L2))
		{
			slide.move(-85);
			slideAuto = true; // stops the "hold" line above from cancelling it
			slideHoming = true;
			homeStart = pros::millis();
			slideStage = 0;
		}
		if (slideHoming)
		{
			const int elapsed = pros::millis() - homeStart;
			// Barely moving after the first 200 ms = it's sitting on the bottom.
			const bool stopped = elapsed > 200 && std::fabs(slide.get_actual_velocity()) < 10;
			if (stopped || elapsed > 3000) // 3000 ms = give up, just in case
			{
				slide.move(0);			   // HOLD brake keeps it there
				slide.tare_position_all(); // the bottom is the new 0 for the UP presets
				slideHoming = false;
			}
		}

		// ---- Y: run the auton (for testing)
		if (master.get_digital_new_press(DIGITAL_Y))
		{
			autonomous();
			aug = true; // autonomous() turned autograb off
		}
		if (master.get_digital_new_press(DIGITAL_B))
		{
			clawManualOpen(); // B can open the claw too
			claw.move((claw.get_position() >= 0) ? -40 : 40);
			pros::delay(125);
			claw.move(0);
		}

		pros::delay(10);
	}
}
