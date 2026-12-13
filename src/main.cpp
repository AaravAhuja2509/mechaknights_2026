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
// HOW THE THREE PID CONTROLLERS WORK TOGETHER
//
//   Lateral PID         distance left to drive (inches)  -> forward/back power
//   Angular PID         heading error for a TURN (deg)   -> turning power
//   Straight heading    heading error while DRIVING      -> left/right difference
//
// Turns (and curved moves such as moveToPoint / moveToPose) are still run by
// LemLib, using LemLib's lateral and angular PIDs.
//
// Straight drives use driveStraight() below instead of moveToPoint. It runs one
// loop that does both jobs itself:
//     forward power = lateral PID (same lP lI lD gains as LemLib's)
//     correction    = straight heading PID (its own sP sI sD gains)
//     left  motors  = forward + correction
//     right motors  = forward - correction
// Only this loop writes to the drive motors while it runs, so nothing fights it.
// LemLib's odometry task keeps running in the background the whole time; it
// only reads sensors, it never drives motors.
//
// Why not a background heading task on top of moveToPoint? LemLib's motion
// sets the drive motors every 10 ms with no way to add a correction, so a second
// task would just overwrite (or be overwritten by) LemLib. Two writers = jitter.
// ============================================================================

// ============================================================================
// 1. ROBOT SETTING
//    Change numbers here, not further down.
// ============================================================================

// ---- Drivetrain --------------------------------------------------------------
pros::MotorGroup rightMotors({6, 7, 8}, pros::MotorGearset::green);
pros::MotorGroup leftMotors({-3, -4, -5}, pros::MotorGearset::green);

const double DRIVE_WHEEL_DIAMETER = 3.25; // inches
const double DRIVE_WHEEL_RPM = 333;		  // 200 rpm green motors geared up
const double DRIVE_MOTOR_RPM = 200;		  // green motors
const double TRACK_WIDTH = 15;			  // inches, left wheels to right wheels: MEASURE

double prevX = 0.0, prevY = 0.0;

// ---- Sensors -----------------------------------------------------------------
pros::Imu imu(16);
pros::Distance distance(12);

// Vertical tracking wheel. CHECK THESE:
//   port 15           use -15 if Y goes negative when you push the robot forward
//   TRACKING_DIAMETER  wheel diameter in inches
//   TRACKING_OFFSET    inches sideways from the turning centre (negative = left)
const double TRACKING_DIAMETER = 2;
const double TRACKING_OFFSET = 0;
pros::Rotation verticalEnc(15);

// Horizontal tracking wheel. CHECK THESE:
//   port 14           use -14 if X goes negative when you push the robot forward
pros::Rotation horizontalEnc(14);

// ---- PID gains ---------------------------------------------------------------
// Find these with the tuner (section 4), then copy the final numbers here.
const float DRIVE_KP = 8, DRIVE_KI = 0.05, DRIVE_KD = 10;
const float TURN_KP = 2.5, TURN_KI = 0.05, TURN_KD = 15.5;
const float STRAIGHT_KP = 3, STRAIGHT_KI = 0, STRAIGHT_KD = 10; // heading hold while driving

// ---- Shared drive settings ---------------------------------------------------
// Used by LemLib's linear controller AND by driveStraight, so both behave alike.
const float DRIVE_WINDUP_RANGE = 3;	 // inches: I only builds up inside this range
const float DRIVE_SMALL_ERROR = 1;	 // inches
const int DRIVE_SMALL_TIMEOUT = 100; // ms inside the small range = done
const float DRIVE_LARGE_ERROR = 3;	 // inches
const int DRIVE_LARGE_TIMEOUT = 500; // ms inside the large range = done
const float DRIVE_SLEW = 20;		 // max power increase per 10 ms (0 = off)

// Straight heading PID limits.
const float STRAIGHT_WINDUP_RANGE = 3;	  // degrees: I only builds up inside this range
const float STRAIGHT_I_LIMIT = 200;		  // cap on the stored I sum
const float STRAIGHT_MAX_CORRECTION = 50; // max left/right difference, of 127

// ---- Mechanisms --------------------------------------------------------------
pros::Motor claw(11, pros::MotorGearset::green);
pros::MotorGroup slide({-1, 10}, pros::MotorGearset::green);
pros::Motor toggle(20);

const double slide_UP = 800;
const double GEAR_RATIO = 6.0;
const double CLAW_UP = 120 * GEAR_RATIO;
bool slideAuto = false;

pros::Controller master(pros::E_CONTROLLER_MASTER);

// ============================================================================
// 2. LEMLIB SETUP
// ============================================================================

lemlib::TrackingWheel verticalWheel(&verticalEnc, TRACKING_DIAMETER, TRACKING_OFFSET);
lemlib::TrackingWheel horizontalWheel(&horizontalEnc, TRACKING_DIAMETER, TRACKING_OFFSET);

lemlib::Drivetrain drivetrain(&leftMotors,			// left side
							  &rightMotors,			// right side
							  TRACK_WIDTH,			// track width, inches
							  DRIVE_WHEEL_DIAMETER, // drive wheel size, inches
							  DRIVE_WHEEL_RPM,		// wheel rpm
							  2						// horizontal drift: 2 for an all-omni drive
);

// Odometry uses the vertical tracking wheel plus the IMU.
lemlib::OdomSensors sensors(&verticalWheel, // vertical tracking wheel 1
							nullptr,		// vertical tracking wheel 2
							&horizontalWheel,		// horizontal tracking wheel 1
							nullptr,		// horizontal tracking wheel 2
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
											 3,	  // anti-windup range
											 0.5, // small error range, degrees
											 150, // small error timeout, ms
											 1.5, // large error range, degrees
											 500, // large error timeout, ms
											 0	  // slew (0 = off)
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
	int lc = 0;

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
		// left side. This is the same whether driving forward or backward,
		// because it's a heading hold, not "aim at a point".
		const float correction = straightHeadingPID.update(headErr);

		// ---- Combine. Steering gets priority: shrink forward power so that
		// forward + correction never goes past 127 (otherwise the correction
		// would be clipped off one side and the robot couldn't steer).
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
void turnTo(float heading, int timeoutMs, int maxSpeed = 127)
{
	waitForChassisIdle();
	lemlib::TurnToHeadingParams params;
	params.maxSpeed = maxSpeed;
	chassis.turnToHeading(heading, timeoutMs, params, false); // false = wait for it
}

// Boomerang: curve to (x, y) and arrive facing `heading`. Blocks until done.
// Uses LemLib's moveToPose, so it runs on the lateral + angular (turn) PIDs.
//   forwards  false = drive the curve backwards (back of the robot leads)
//   maxSpeed  0-127, caps driving + turning together
//   lead      0.3 = heads toward the target early ... 0.7 = wide, late curve
//   drift     LemLib caps curve speed at sqrt(drift * radius * 9.8).
//             2 (the drivetrain setting) crawls at ~20/127 on short curves,
//             so 8 is the default here. Raise it if curves are slow, lower it
//             if the robot slides.
//   minSpeed  0 = off: slows down and settles on the target.
//             20-40 = never drives slower than this, and ends as soon as it
//             crosses the target line (less precise, can carry 1-2" past).
// Note: within 7.5" of the target LemLib stops following the curve and just
// turns to the final heading (fixed in 0.5.6). Keep that in mind on short curves.
void curveTo(float x, float y, float heading, int timeoutMs,
			 bool forwards = true, float maxSpeed = 127,
			 float lead = 0.5, float drift = 8,
			 float minSpeed = 0)
{

	waitForChassisIdle();

	lemlib::Pose p = chassis.getPose();

	float dx = x - p.x;
	float dy = y - p.y;

	float bearing = lemlib::radToDeg(atan2(dx, dy));

	printf("CURVE START: X %.2f Y %.2f H %.2f\n",
		   p.x, p.y, p.theta);

	printf("TARGET: X %.2f Y %.2f H %.2f\n",
		   x, y, heading);

	printf("TARGET BEARING: %.2f\n", bearing);

	lemlib::MoveToPoseParams params;
	params.forwards = forwards;
	params.maxSpeed = maxSpeed;
	params.lead = lead;
	params.horizontalDrift = drift;
	params.minSpeed = minSpeed;

	chassis.moveToPose(x, y, heading, timeoutMs, params, false);

	p = chassis.getPose();

	printf("CURVE END: X %.2f Y %.2f H %.2f\n",
		   p.x, p.y, p.theta);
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

// Sensor readings at the last reset, so the screen shows distance since then.
double trackStartIn = 0;
double motorStartIn = 0;

double trackingWheelInches()
{
	double wheelDegrees = verticalEnc.get_position() / 100.0; // centidegrees -> degrees
	return wheelDegrees / 360.0 * 3.14159265 * TRACKING_DIAMETER;
}

double motorEncoderInches()
{
	// Average of both sides: motor degrees -> wheel degrees -> inches.
	double motorDegrees = (leftMotors.get_position() + rightMotors.get_position()) / 2.0;
	double wheelDegrees = motorDegrees * DRIVE_WHEEL_RPM / DRIVE_MOTOR_RPM;
	return wheelDegrees / 360.0 * 3.14159265 * DRIVE_WHEEL_DIAMETER;
}

// Robot position becomes 0,0,0 and the screen distances go back to 0.
void resetAll()
{
	chassis.setPose(0, 0, 0);
	trackStartIn = trackingWheelInches();
	motorStartIn = motorEncoderInches();
}

// Runs in its own task, 20 times a second. It only reads, never drives.
void screenLoop()
{
	while (true)
	{
		lemlib::Pose pose = chassis.getPose();
		double track = trackingWheelInches() - trackStartIn;
		double motor = motorEncoderInches() - motorStartIn;

		pros::lcd::print(0, "X %.2f  Y %.2f  H %.2f", pose.x, pose.y, pose.theta);
		pros::lcd::print(1, "Wheel %.2f  Motor %.2f  Slip %.2f in", track, motor, motor - track);
		pros::lcd::print(2, "IMU rotation: %.2f deg", imu.get_rotation());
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
//                    turn gains -> turn to 90, next press back to 0
//   X              reset position and screen distances to 0
//   Y              run the full autonomous() with the current gains
//   B              leave the tuner and drive normally
//   Joysticks      drive between tests
//
// Controller screen: one row per PID (l, a, s). The row with ">" holds the
// selected gain, and that gain is shown in [brackets].
// When you're happy, copy the numbers into section 1 and set TUNING = false.
// ============================================================================

const bool TUNING = true;
const float DRIVE_TEST_DIST = 50; // inches; make it negative to test backwards

void autonomous(); // defined in section 6, used by the Y button

const int NUM_GAINS = 9;
int selected = 0; // 0-2 lateral, 3-5 angular, 6-8 straight heading
const char *gainNames[] = {"lP", "lI", "lD", "aP", "aI", "aD", "sP", "sI", "sD"};
float *gainValues[] = {&lP, &lI, &lD, &aP, &aI, &aD, &sP, &sI, &sD};
float gainSteps[] = {0.5, 0.01, 0.5, 0.1, 0.01, 0.5, 0.1, 0.01, 0.5};

// Push the tuner's gains into LemLib.
// LemLib's PID gains are const, so its PID objects are rebuilt in place. This
// is only safe while no LemLib motion is reading them, so wait for idle first.
// driveStraight's PIDs read lP/lI/lD and sP/sI/sD at the start of every drive,
// so they need nothing here.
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
	else // turn test: 0 -> 90, next press 90 -> 0 (LemLib angular PID)
	{
		float startHeading = chassis.getPose().theta;
		float target = startHeading < 45 ? 90 : 0;
		float direction = target > startHeading ? 1 : -1;
		float past = 0;
		chassis.turnToHeading(target, 2000);
		while (chassis.isInMotion())
		{
			float beyond = (chassis.getPose().theta - target) * direction;
			if (beyond > past)
				past = beyond;
			pros::delay(10);
		}
		lemlib::Pose end = chassis.getPose();
		lastError = target - end.theta;
		lastOvershoot = past;
		lastSideways = end.x; // should stay near 0 for a turn in place
		lastHeadingErr = 0;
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
	float target = chassis.getPose().theta + degrees;
	chassis.turnToHeading(target, 1000, {}, false);
}

double speed()
{
    while (true)
    {
        lemlib::Pose pose = chassis.getPose();

        double dx = pose.x - prevX;
        double dy = pose.y - prevY;

        double speed = sqrt(dx * dx + dy * dy) / 0.02;

        prevX = pose.x;
        prevY = pose.y;

        pros::delay(20);
		return speed;
    }
}

void autograb(){
	while (true){
		if (distance.get_distance() <= 95)
		{
			if (!master.get_digital_new_press(DIGITAL_R2))
			{
				claw.move(64);
			}
			else
			{
				claw.move(-80);
				pros::delay(500);
				claw.move(0);
				pros::delay(2000);
			}
		}
		pros::delay(20);
	}
}

void initialize()
{
	pros::lcd::initialize();
	chassis.calibrate(); // calibrates the IMU: keep the robot still

	resetAll();
	pros::Task screenTask(screenLoop);

	claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	claw.tare_position();
	slide.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	slide.tare_position();
	leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	rightMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

	pros::Task autograbTask(autograb);
	//pros::Task speedTask(speed);
}

void disabled() {}

void competition_initialize() {

}

// Start with the robot facing "forward" = heading 0.
// +Y is straight ahead of where the robot starts, +X is to its right.
//
// Use these for moves:
//   driveStraight(24, 2000);        24" forward holding the current heading
//   driveStraight(-12, 1500, 80);   12" backward at max speed 80
//   driveStraight(30, 2000, 127, 90); 30" forward holding heading 90
//   turnTo(90, 1000);               turn in place to heading 90
//   curveTo(-14.1, 24.76, -89.55, 5000);  boomerang to x, y, arriving facing -89.55
// Find a target's x, y, heading: press X in the tuner at the start spot, push
// the robot by hand to where it should be, and read the top line of the brain.
void autonomous()
{
	chassis.setPose(0, 0, 0);

	chassis.moveToPoint(0, -15, 2000, {.forwards = false}, false); // Forward 15"
	chassis.moveToPoint(0, 0.5, 2000, {}, false);				   // Back into toggle

	
	slide.move_absolute(800, 200);
	slideAuto = true;

	turnRelative(70);
	claw.move(127);

	driveStraight(-25, 1250, 127, 70); // forward to score
	claw.move(0);

	driveStraight(12, 1000, 127, 70); // back up
	turnTo(0, 1000);

	driveStraight(-30, 4500, 127, 0);
	turnTo(90, 1000);
	driveStraight(-16, 4500, 127, 90);
	// driveStraight(-4, 750, 127, 90);

	turnTo(180, 1000);
	driveStraight(-18, 2500, 127, 180);
	driveStraight(16, 2500, 127, 180);
	turnTo(135, 1000);
	driveStraight(-26.5, 3500, 127, 135);
	// chassis.moveToPose(-17, -26, 1000, 135, {.forwards = false}, false);
	turnTo(270, 1000);
	driveStraight(-16, 1500, 127, 270);
	for (int i = 0; i < 2; i++){
		curveTo(-55, 4, 0, 4500, true, 127, 0.35, 2, 127);
		curveTo(-26, -7, 270, 4500, false, 127, 0.35, 2, 127);
	}

	for (int i = 0; i < 3; i++){
		curveTo(-55, 4, 0, 4500, true, 127, 0.35, 2, 127);
		curveTo(-45, -27, 348, 4500, false, 127, 0.35, 2, 127);
	}
	chassis.moveToPose(-57.5, -50, 90, 2500, {.forwards = false}, false);
	turnTo(270, 1000);
	chassis.moveToPoint(-50, -50, 2500, {.forwards = false}, false);

	driveStraight(10, 2500, 127, 270);
	turnTo(315, 1000);
	chassis.moveToPoint(-70, -70, 2500, {.forwards = false}, false);
}

int slideStage = 0;
void opcontrol()
{
    if (TUNING)
        tuner();

    while (true)
    {
        // ---- Drive: split arcade (left stick forward/back, right stick turns)
        int throttle = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(throttle, turn);

        // ---- Claw and slide presets
		if (master.get_digital(DIGITAL_A))
		{
			toggle.move_velocity(600);
		}
		else
		{
			toggle.move_velocity(0);
		}

		if (master.get_digital_new_press(DIGITAL_R1)){
			claw.move(64);
		}
		if (master.get_digital_new_press(DIGITAL_R2)){
			claw.move(-80);
			pros::delay(500);
			claw.move(0);
		}

        // ---- slide: L1 up, L2 down, otherwise hold (unless a preset is moving it)
        if (master.get_digital(DIGITAL_L1))
        {
            slide.move(127);
            slideAuto = false;
        }
        else if (master.get_digital(DIGITAL_L2))
        {
            slide.move(-127);
            slideAuto = false;
        }
        else if (!slideAuto)
        {
            slide.move(0);
        }

		if (master.get_digital_new_press(DIGITAL_B)){
			turnRelative(180);
		}
		
		if (master.get_digital_new_press(DIGITAL_UP)) {
    		slideStage++;

    		if (slideStage == 1) {
        		slide.move_absolute(400, 600);
        		slideAuto = true;
    		}
    		else if (slideStage == 2) {
        		slide.move_absolute(900, 600);
        		slideAuto = true;
    		}
    		else if (slideStage == 3) {
        		slide.move_absolute(1800, 600);
        		slideAuto = true;
    		}
    		else if (slideStage == 4) {
        		slide.move_absolute(2300, 600);
        		slideAuto = true;
    		}
    		else {
        		slideStage = 4;
   			}
		}

		if (master.get_digital_new_press(DIGITAL_DOWN)) {
			slide.move_absolute(0, 600);
		}
        pros::delay(10);
    }
}
