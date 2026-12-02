// SPDX-FileCopyrightText: 2026 Nilo Technologies
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"
#include "id.h"
#include "math_functions.h"
#include "types.h"

#include <stdbool.h>
#include <stdint.h>

/**
 * @defgroup vehicle Vehicle
 * A wheeled vehicle controller. The vehicle drives an existing dynamic chassis body. Each
 * wheel casts against the world once per step and is solved as a soft suspension plus tire
 * constraint in every substep. Engine, clutch, gearbox and differentials are solved implicitly
 * once per step.
 *
 * Conventions: wheel positions, forward and up are in the chassis body's local frame.
 * Steering input is positive to the right. Wheel spin is positive when rolling forward.
 *
 * WheeledVehicles are not supported in recorded worlds or snapshots.
 * @{
 */

/// Maximum number of wheels on one vehicle
#define B3_MAX_VEHICLE_WHEELS 8

/// Maximum number of forward gears
#define B3_MAX_VEHICLE_GEARS 8

/// Maximum number of differentials
#define B3_MAX_VEHICLE_DIFFERENTIALS 4

/// Maximum number of anti-roll bars
#define B3_MAX_VEHICLE_ANTI_ROLL_BARS 4

/// How a wheel probes the ground
typedef enum b3WheeledVehicleCastType
{
	/// Rounded cylinder matching the wheel radius and width. Does not fall into cracks.
	b3_wheeledVehicleCastCylinder,

	/// Sphere with the wheel radius
	b3_wheeledVehicleCastSphere,

	/// Single ray through the wheel center. Cheapest.
	b3_wheeledVehicleCastRay,
} b3WheeledVehicleCastType;

/// Suspension settings for one wheel. Lengths are measured from the attachment point to the
/// wheel center along the chassis down axis.
typedef struct b3WheeledVehicleSuspension
{
	/// Length at full compression, where the bump stop engages (m)
	float minLength;

	/// Length at full extension (m)
	float maxLength;

	/// Extra spring length that pushes the car up without changing the stiffness (m)
	float preload;

	/// Ride frequency, computed against the wheel's sprung mass (Hz)
	float frequency;

	/// Damping ratio while compressing
	float compressionDamping;

	/// Damping ratio while extending
	float reboundDamping;

	/// Hard stop at minLength so hard landings do not sink the wheel through the chassis
	bool enableBumpStop;

	/// How much of the speed the chassis meets the bump stop with it comes back up with, from 0 to 1.
	/// At 0 the stop takes the whole landing and the car stays down. Above 0 a car that lands hard
	/// enough to bottom out bounces, as off the rubber of a real bump stop. A stop met slower than
	/// 1 m/s does not bounce, so driving over bumps does not set it off.
	float bumpStopRestitution;
} b3WheeledVehicleSuspension;

/// Tire friction. Each axis is a 3 point curve: zero at no slip, rising to the peak, then
/// falling to the slide value. The coefficients are multiplied by the ground friction relative
/// to the default shape friction (0.6).
typedef struct b3WheeledVehicleTire
{
	/// Slip ratio of peak longitudinal grip
	float longitudinalPeakSlip;

	/// Peak longitudinal friction coefficient
	float longitudinalPeakFriction;

	/// Slip ratio where the tire is fully sliding
	float longitudinalSlideSlip;

	/// Fully sliding longitudinal friction coefficient
	float longitudinalSlideFriction;

	/// Slip angle of peak lateral grip (radians)
	float lateralPeakAngle;

	/// Peak lateral friction coefficient
	float lateralPeakFriction;

	/// Slip angle where the tire is fully sliding (radians)
	float lateralSlideAngle;

	/// Fully sliding lateral friction coefficient
	float lateralSlideFriction;

	/// Rolling resistance coefficient, a torque of coefficient * load * radius opposing spin
	float rollingResistance;

	/// Distance the tire rolls for its slip ratio to build up (m). At low speed a small difference
	/// between the wheel and ground speed then takes a moment to become a large slip, so pulling
	/// away does not break the tire loose at once. At speed it settles within a step. 0 is off.
	float longitudinalRelaxationLength;

	/// How fast the grip falls as the load on the tire rises, as on real tires: every friction
	/// coefficient is scaled by 1 - loadSensitivity * (load / referenceLoad - 1), with the load ratio
	/// held between 0.25 and the point where more load would stop adding force (at most 4). A loaded
	/// tire grips less per newton, so moving weight onto one axle (anti-roll bars, springs, the center
	/// of mass) costs that axle grip and shifts the balance. Road tires sit around 0.1 to 0.25 (a tire
	/// at twice its reference load then grips 10-25% less per newton). 0 is off: grip is proportional
	/// to the load. At most 1.
	float loadSensitivity;

	/// The load at which the friction coefficients above apply (N). 0 uses the wheel's static load,
	/// so a car standing still grips as its coefficients say and only the weight transfer changes.
	float referenceLoad;

	/// Extra grip while the contact patch slides slowly over the ground, as a fraction. Rubber grips
	/// harder the slower it slides, so a tire has more grip in a hairpin than in a fast bend, and
	/// more when it bites than when it spins or locks. Every friction coefficient is scaled by
	/// 1 + slideSpeedGrip / (1 + (slideSpeed / slideSpeedReference)^2), where slideSpeed is how fast
	/// the patch moves over the ground: the wheel's rim speed less its forward speed, and its
	/// sideways speed, together. At 0.25 a tire that is not sliding grips a quarter harder than its
	/// coefficients say, and one sliding at slideSpeedReference an eighth harder. The coefficients
	/// themselves are what is left at high sliding speed. 0 is off: grip does not depend on speed.
	/// At most 2.
	float slideSpeedGrip;

	/// The sliding speed at which half of slideSpeedGrip is left (m/s). At the peak slip angle the
	/// patch slides at the car's speed times the sine of that angle (2.4 m/s at 36 km/h and 14
	/// degrees, 6.7 m/s at 100 km/h), and at the peak slip ratio at the car's speed times that ratio.
	float slideSpeedReference;

	/// Grip against the speed the wheel travels over the ground at, as a fraction. Every friction
	/// coefficient is scaled by 1 + speedGrip / (1 + (speed / speedGripReference)^2), so the
	/// coefficients themselves are what the tire has at high speed. A negative value takes grip away
	/// at low speed: at -0.4 a tire standing still has 0.6 of its coefficients, one at
	/// speedGripReference 0.8 of them, and one at three times that 0.96. That is how the cars of
	/// some racing games behave, which brake and corner harder the faster they go. A positive value
	/// does the opposite. Unlike slideSpeedGrip it does not look at how the tire slides, so it also
	/// acts on a tire that grips: under ABS a braking tire does not slide, and slideSpeedGrip then
	/// gives the same grip at every speed. 0 is off. From -0.9 to 2.
	float speedGrip;

	/// The speed at which half of speedGrip is left (m/s)
	float speedGripReference;

	/// How rounded the friction curves are, from 0 to 1. At 0 each curve is straight lines between
	/// its three points. At 1 it is a smooth curve through the same points, as on a real tire: grip
	/// builds 1.5 times as fast from no slip, eases into the peak, and eases from the peak into the
	/// slide value, with no corner at either. The peak and slide values and where they sit do not
	/// move. The steeper start makes the car answer the steering sooner at small slip angles.
	float curveRounding;

	/// Grip lost when the tire is far from its best temperature, as a fraction. A cold tire grips
	/// less, and so does one overheated by sliding, so a car has less grip on its first corners
	/// and loses some again when it is driven sideways for long. Every friction coefficient is
	/// scaled by 1 - temperatureGrip * x^2 / (1 + x^2), where x = (temperature -
	/// optimalTemperature) / temperatureRange. The coefficients themselves hold at
	/// optimalTemperature. At 0.2 a tire one temperatureRange off grips 10% less, and no tire
	/// loses more than 20%. 0 is off: grip does not depend on temperature. At most 0.95.
	float temperatureGrip;

	/// The temperature the tire grips best at (degrees Celsius). Road tires sit around 70 to 90,
	/// racing slicks around 90 to 110.
	float optimalTemperature;

	/// How far from optimalTemperature half of temperatureGrip is lost (degrees). A small range is
	/// a tire that only works in a narrow window. At least 1.
	float temperatureRange;

	/// The heat it takes to warm the tire by one degree (J per degree). The work the tire does
	/// heats it: the tire force times the speed the contact patch slides over the ground at, along
	/// and across the wheel, and the rolling resistance force times the rim speed. Along the wheel
	/// a tire below its grip counts as slipping in proportion to its force, up to
	/// longitudinalPeakSlip at its peak force, as a real tire does. Cornering at 1 g and 100 km/h
	/// on a 1400 kg car is about 15 kW a tire, which warms a tire of 6000 by 2.5 degrees a second
	/// before cooling. A lower value is a tire that warms up and overheats
	/// sooner. 0 holds the tire at ambientTemperature. The temperature is tracked whether or not
	/// temperatureGrip uses it, see b3WheeledVehicleWheelState.
	float heatCapacity;

	/// The share of its heat above ambientTemperature that the tire loses each second standing
	/// still (1/s). At 0.003 a hot tire on a parked car takes about 6 minutes to lose two thirds
	/// of it.
	float coolingRate;

	/// Added to coolingRate for each m/s the chassis moves at (1/s per m/s): moving air and a
	/// fresh road under the tire carry heat away faster. At 0.0005 a car at 100 km/h cools its
	/// tires 5 times as fast as a parked one.
	float coolingSpeedRate;

	/// The temperature of the air and the road (degrees Celsius): what the tire starts at and
	/// cools toward
	float ambientTemperature;
} b3WheeledVehicleTire;

/// Wheel definition
typedef struct b3WheeledVehicleWheelDef
{
	/// Suspension attachment point in chassis local space
	b3Vec3 position;

	/// Wheel radius (m)
	float radius;

	/// Wheel width (m)
	float width;

	/// Spin inertia of the wheel and brake disc (kg*m^2)
	float inertia;

	/// Multiplier on the vehicle steer angle. 1 for front wheels, 0 for fixed wheels, negative for
	/// rear steering.
	float steerFactor;

	/// Brake torque at full brake input (N*m)
	float maxBrakeTorque;

	/// Brake torque at full handbrake input (N*m)
	float maxHandBrakeTorque;

	/// Spin damping (N*m*s/rad)
	float angularDamping;

	/// Ground probe shape
	b3WheeledVehicleCastType castType;

	b3WheeledVehicleSuspension suspension;
	b3WheeledVehicleTire tire;
} b3WheeledVehicleWheelDef;

/// Chassis settings
typedef struct b3WheeledVehicleChassis
{
	/// Chassis mass (kg). Zero or less keeps the mass computed from the body's shapes.
	float mass;

	/// Place the center of mass at the resting axle height. Lowering the center of mass is the
	/// most effective way to stop a car from flipping.
	bool autoCenterOfMass;

	/// Added to the center of mass, local space (m)
	b3Vec3 centerOfMassOffset;

	/// Forward axis in chassis local space
	b3Vec3 forward;

	/// Up axis in chassis local space. Suspensions extend along the opposite direction.
	b3Vec3 up;

	/// Ground normals steeper than this are ignored by the wheels (radians)
	float maxSlopeAngle;

	/// Filter for the wheel casts. The chassis's own shapes are always ignored.
	b3QueryFilter castFilter;
} b3WheeledVehicleChassis;

/// Engine settings. The torque curve is linear from idle to the peak and from the peak to the
/// max rpm.
typedef struct b3WheeledVehicleEngine
{
	/// Peak torque (N*m)
	float maxTorque;

	/// Rpm of peak torque
	float peakTorqueRpm;

	/// Fraction of the peak torque available at idle
	float idleTorqueScale;

	/// Fraction of the peak torque available at the max rpm
	float maxRpmTorqueScale;

	/// Idle rpm. The engine never drops below it.
	float idleRpm;

	/// Rev limiter rpm
	float maxRpm;

	/// Engine and flywheel inertia (kg*m^2)
	float inertia;

	/// Internal friction, gives engine braking (N*m*s/rad)
	float angularDamping;
} b3WheeledVehicleEngine;

/// Maximum number of turbo stages
#define B3_MAX_VEHICLE_TURBO_STAGES 2

/// One compressor stage. Its shaft spools toward a target set by the pedal and the engine rpm and
/// spins down with the bleed time. The boost it delivers is what the shaft makes, capped by what
/// the pedal asks for. A stage with zero gain is off.
typedef struct b3WheeledVehicleTurboStage
{
	/// Torque added at full boost, as a fraction of the torque curve. 0.5 gives 1.5 times the torque.
	float gain;

	/// Rpm where boost starts to build
	float spoolRpm;

	/// Rpm where the stage reaches full boost. The boost target eases in between the two.
	float fullBoostRpm;

	/// Turbo lag: time constant of the shaft spooling up at full load and the full boost rpm (s).
	/// Exhaust energy drives the shaft, so the lag is longer below that rpm or at part load and
	/// shorter above it, and the spool up gathers pace as boost builds.
	float spoolTime;

	/// Time constant of the shaft spinning down off throttle (s). The boost itself dumps through the
	/// blow-off valve within about 0.1 s, but a shaft still spinning brings it back as soon as the
	/// throttle opens, so a longer bleed time keeps more boost through shifts and short lifts.
	float bleedTime;
} b3WheeledVehicleTurboStage;

/// Forced induction. The torque curve is multiplied by 1 plus the summed boost of the stages. All
/// zero, as in b3DefaultWheeledVehicleDef, is a naturally aspirated engine.
///
/// The pedal asks for a share of the fully boosted torque, (1 + the summed gains) times the curve.
/// The engine makes the first 1 / (1 + gains) of the pedal with the throttle plate alone, so boost
/// only builds past that point. The boost built so far caps the torque.
///
/// A single turbo uses one stage. A sequential twin turbo uses a small fast stage at low rpm and a
/// large slow stage higher up. A supercharger has no lag: an instant fraction of 1 and a parasitic
/// torque for the belt drive.
typedef struct b3WheeledVehicleTurbo
{
	b3WheeledVehicleTurboStage stages[B3_MAX_VEHICLE_TURBO_STAGES];

	/// Fraction of the shaft spool that follows its target with no lag. 0 for an exhaust driven
	/// turbo, between 0 and 1 for an electrically assisted turbo, 1 for a supercharger.
	float instantFraction;

	/// Torque the engine spends driving the compressor at full boost, scaled by the boost (N*m)
	float parasiticTorque;

	/// Anti-lag: the shaft and the manifold pressure ignore the pedal, so boost holds off throttle
	/// and through shifts. They still follow the rpm.
	bool antiLag;
} b3WheeledVehicleTurbo;

typedef enum b3WheeledVehicleTransmissionMode
{
	/// Shifts by rpm. Pressing reverse while stopped selects reverse. See also
	/// b3WheeledVehicleAssists::brakeReverse.
	b3_wheeledVehicleTransmissionAuto,

	/// Use b3WheeledVehicle_SetGear
	b3_wheeledVehicleTransmissionManual,
} b3WheeledVehicleTransmissionMode;

/// Gearbox and clutch
typedef struct b3WheeledVehicleTransmission
{
	b3WheeledVehicleTransmissionMode mode;

	/// Forward gear ratios, first gear first
	float gearRatios[B3_MAX_VEHICLE_GEARS];

	/// Number of forward gears in use
	int gearCount;

	/// Reverse gear ratio (positive)
	float reverseRatio;

	/// Final drive ratio applied to all gears
	float finalDrive;

	/// Automatic upshift rpm
	float shiftUpRpm;

	/// Automatic downshift rpm
	float shiftDownRpm;

	/// Time with the clutch open and the throttle cut during a shift (s)
	float shiftTime;

	/// Time for the clutch to re-engage after a shift (s)
	float clutchReleaseTime;

	/// Minimum time between automatic shifts (s)
	float shiftLatency;

	/// Clutch coupling strength (N*m*s/rad)
	float clutchStrength;

	/// Shifts as a driver does. While the clutch is open the engine goes to the speed the gear it
	/// is going into needs: the revs fall on an upshift and are blipped up on a downshift, within
	/// shiftTime. Then the throttle comes back in with the clutch over clutchReleaseTime, so the
	/// clutch takes up a matched engine. Without it the throttle returns the moment the shift ends,
	/// with the clutch still open: the revs flare, and the clutch drags the engine to the new
	/// speed, which kicks the car on an upshift and brakes the driven wheels on a downshift.
	bool revMatch;
} b3WheeledVehicleTransmission;

/// A differential splits engine torque between two wheels
typedef struct b3WheeledVehicleDifferential
{
	/// Wheel index or -1
	int leftWheel;

	/// Wheel index or -1
	int rightWheel;

	/// Share of the engine torque this differential receives. Shares should sum to 1.
	float torqueRatio;

	/// Share of this differential's torque sent to the left wheel
	float leftRightSplit;

	/// Max wheel speed ratio before torque moves to the slower wheel. 1 or less is an open
	/// differential.
	float limitedSlipRatio;

	/// Clutch type limited slip: friction between the two wheels' shafts, as the clutch packs of a
	/// plate differential or the gears of a helical one give. It holds the two wheels at one speed
	/// until that takes more than the locking torque, and past that passes the locking torque from
	/// the faster wheel to the slower one. The locking torque is the most the torques on the two
	/// wheels can differ by:
	///   preloadTorque + accelerationLock * drive torque into the differential    (engine driving)
	///   preloadTorque + decelerationLock * engine braking into the differential  (engine braking)
	/// Unlike limitedSlipRatio it never moves more than that, so the wheel with grip gets more of
	/// the drive without getting all of it, and it works with the throttle rather than the wheel
	/// speeds: nearly open on a light throttle, tighter the harder the engine pulls. All three at
	/// zero is the default and leaves the differential as limitedSlipRatio has it. Needs both
	/// wheels.

	/// Locking torque there is with no torque going through the differential (N*m)
	float preloadTorque;

	/// Locking torque per unit of drive torque into the differential, 0 to 1. 0.3 lets the slower
	/// wheel have up to 65% of the drive against 35% (a torque bias ratio of 1.86), 0.5 up to 75%
	/// against 25% (3). 1 locks the two wheels together under power.
	float accelerationLock;

	/// Locking torque per unit of engine braking into the differential, 0 to 1
	float decelerationLock;
} b3WheeledVehicleDifferential;

/// Drivetrain layout
typedef struct b3WheeledVehicleDrivetrain
{
	b3WheeledVehicleDifferential differentials[B3_MAX_VEHICLE_DIFFERENTIALS];
	int differentialCount;

	/// Limited slip between differentials. 1 or less is open.
	float centerLimitedSlipRatio;
} b3WheeledVehicleDrivetrain;

/// Anti-roll bar connecting two wheels. Pushes on the compression difference.
typedef struct b3WheeledVehicleAntiRollBar
{
	int leftWheel;
	int rightWheel;

	/// Stiffness (N/m)
	float stiffness;
} b3WheeledVehicleAntiRollBar;

typedef struct b3WheeledVehicleAntiRoll
{
	b3WheeledVehicleAntiRollBar bars[B3_MAX_VEHICLE_ANTI_ROLL_BARS];
	int barCount;
} b3WheeledVehicleAntiRoll;

/// Steering
typedef struct b3WheeledVehicleSteering
{
	/// Steer angle at rest (radians)
	float maxAngle;

	/// Speed where the max angle is halved, it falls off with speed squared. Zero disables. (m/s)
	float speedReference;

	/// Rate toward a larger steer angle (rad/s)
	float steerSpeed;

	/// Rate back toward center (rad/s)
	float returnSpeed;

	/// 0 parallel steering, 1 full Ackermann geometry
	float ackermann;

	/// Extra lock while the input steers into a rear slide, as a fraction of the slide angle past the
	/// rear tires' peak slip angle, from 0 to 1. It is for a car with a speed falloff (speedReference
	/// above 0): the falloff leaves a few degrees of lock at speed, less than the angle the car is
	/// sliding at, so opposite lock cannot point the wheels where the car is going. At 1, full
	/// opposite lock adds the whole of that excess to the lock the speed leaves. It scales with the
	/// input and never exceeds maxAngle, so with speedReference 0, where full input already gives
	/// maxAngle, it adds nothing at full input. Steering away from the slide, and a rear that is
	/// still within its grip, are unchanged. 0 is off.
	float counterSteerLock;
} b3WheeledVehicleSteering;

/// Driving assists and arcade shortcuts
typedef struct b3WheeledVehicleAssists
{
	/// Steers into a rear slide, as a fraction of the slide angle
	float counterSteer;

	/// Lateral grip multiplier on handbraked wheels at full handbrake. Below 1 makes drifting easy.
	float driftGripScale;

	/// Limits the throttle so no grounded driven wheel gets more torque than its tire can transmit
	/// at peak grip. The engine makes up what its own friction and spin-up take, until the wheels
	/// get 90% of that. On wheels behind the center of mass it also leaves room for the cornering
	/// force, so full throttle mid corner does not spin the car.
	bool tractionControl;

	/// Caps the brake torque at what the tire can transmit at peak grip so the wheels do not lock.
	/// It leaves room for the cornering force, so the car still steers while braking in a turn,
	/// releases a wheel that slips past its peak, and caps engine braking on driven wheels too.
	bool abs;

	/// How much of the side grip ABS keeps free for steering goes to the brake instead, from 0 to 1,
	/// on the wheels ahead of the center of mass. The wheels behind it always keep their side grip:
	/// giving it up there swings the tail out under braking in a turn.
	/// At 0 the cornering force keeps all its slip angle asks for and the brake gets what is left
	/// (never under 30% of the peak): the car steers best under braking and slows the least. At 1
	/// the brake is capped as in a straight line and the tire shares its grip as it does without
	/// ABS, still without locking. The useful range is 0 to about 0.3: past it the tire's own
	/// friction ellipse sets the split and more bias changes little. Around 0.2 a car held at its
	/// front tires' peak slip angle slows as hard as without ABS and still turns more.
	float absBrakeBias;

	/// Extra grip on every tire while braking with the steered wheels cornering, as a fraction of
	/// the grip, from 0 to 1 (0.1 is 10% more). An arcade aid for braking into a corner: it follows
	/// the brake times how close the steered wheels are to their peak slip angle, and takes 0.2 s
	/// to come in and to fade out. Braking in a straight line and cornering off the brake get
	/// nothing. 0 is off.
	float brakeSteerGrip;

	/// Downforce coefficient, force = downforce * speed^2 (N*s^2/m^2)
	float downforce;

	/// Aerodynamic drag coefficient, force = drag * speed^2 (N*s^2/m^2)
	float drag;

	/// Raises the point where lateral tire forces act toward the center of mass height.
	/// 0 is physical, 1 removes all roll from cornering.
	float rollInfluence;

	/// Angular acceleration from input while all wheels are airborne (rad/s^2)
	float airControl;

	/// Angular damping while all wheels are airborne (1/s)
	float airAngularDamping;

	/// Roll-only righting stiffness while partly grounded or stuck on the side or roof (1/s^2)
	float selfRighting;

	/// Limits tilt from the world up axis (radians). 0 disables.
	float maxTiltAngle;

	/// Yaw damping: resists sudden changes of the yaw rate while a wheel is on the ground, and
	/// leaves a steady turn alone (1/s). It damps the difference between the yaw rate and the
	/// yaw rate the car has had lately, which follows it over yawDampingTime. A change slower
	/// than that passes; a quick one is slowed, as if the car had more yaw inertia: under a
	/// torque that lasts, the yaw rate builds 1 + yawDamping * yawDampingTime times slower.
	/// The car turns in a little later and swings less when the steering is thrown from lock to
	/// lock. The handbrake takes it away, so a handbrake turn rotates as it would without. A
	/// steering aid of the kind racing games layer under a pad. 0 is off.
	float yawDamping;

	/// How long the yaw rate takes to count as the car's own, so that yaw damping stops
	/// resisting it (s)
	float yawDampingTime;

	/// Yaw acceleration limit: the most the yaw rate may change in a second while a wheel is on
	/// the ground (rad/s^2). Unlike yaw damping it never pulls the yaw rate back toward an
	/// earlier one: a car that has started to rotate carries on at the rate it has reached, so a
	/// swing from lock to lock or a pendulum turn keeps its momentum, and the car only changes
	/// its rotation more gradually. Below yawAccelerationLimitSpeed the limit rises with the
	/// square of how far under that speed the car is, so it hardly acts at a walking pace. The
	/// handbrake takes it away, as it does yaw damping. The cars of some racing games behave so
	/// under their pad steering: one held its yaw acceleration to 2.4 rad/s^2 above 55 km/h.
	/// 0 is off.
	float yawAccelerationLimit;

	/// The forward speed above which yawAccelerationLimit holds in full (m/s)
	float yawAccelerationLimitSpeed;

	/// Holds the car still at low speed with no throttle
	bool stickyTire;

	/// Speed below which the sticky tire engages (m/s)
	float stickySpeed;

	/// Time below the sticky speed before it engages (s)
	float stickyTime;

	/// With the automatic gearbox and no forward input, the brake selects reverse and drives
	/// backward once stopped. Off, the brake only brakes and holds the car still.
	bool brakeReverse;

	/// Pulling away from a standstill, holds the driven tires at their peak slip so full throttle
	/// neither spins them up nor leaves grip unused. Works with traction control on or off, and
	/// ends when the throttle is released or the tires grip at full throttle with room to spare.
	bool launchControl;
} b3WheeledVehicleAssists;

/// Vehicle definition. Use b3DefaultWheeledVehicleDef to initialize. The default is a 1300 kg rear
/// wheel drive sedan with 4 wheels in the order front left, front right, rear left, rear right.
typedef struct b3WheeledVehicleDef
{
	/// Existing dynamic body used as the chassis. Create its shapes before the vehicle.
	b3BodyId chassisId;

	b3WheeledVehicleChassis chassis;
	b3WheeledVehicleWheelDef wheels[B3_MAX_VEHICLE_WHEELS];
	int wheelCount;
	b3WheeledVehicleEngine engine;
	b3WheeledVehicleTurbo turbo;
	b3WheeledVehicleTransmission transmission;
	b3WheeledVehicleDrivetrain drivetrain;
	b3WheeledVehicleAntiRoll antiRoll;
	b3WheeledVehicleSteering steering;
	b3WheeledVehicleAssists assists;

	void* userData;

	/// Used internally to detect a valid definition. DO NOT SET.
	int internalValue;
} b3WheeledVehicleDef;

/// Driver input
typedef struct b3WheeledVehicleInput
{
	/// -1 full reverse, 1 full forward. With the automatic gearbox, the opposite direction brakes
	/// first and selects reverse once stopped.
	float forward;

	/// 0 to 1. With the automatic gearbox and b3WheeledVehicleAssists::brakeReverse, it also selects
	/// reverse once stopped when there is no forward input.
	float brake;

	/// -1 full left, 1 full right
	float steer;

	/// 0 to 1
	float handbrake;
} b3WheeledVehicleInput;

/// Vehicle readout, updated each step
typedef struct b3WheeledVehicleState
{
	/// Forward speed (m/s)
	float speed;

	float engineRpm;

	/// Summed turbo boost. The engine makes 1 + boost times its torque curve.
	float boost;

	/// -1 reverse, 0 neutral, 1 and up forward gears
	int gear;

	bool isShifting;

	/// Throttle and brake after the automatic gearbox logic
	float throttle;
	float brake;

	/// Center steer angle, positive left (radians)
	float steerAngle;

	int wheelsInContact;

	/// Upside down or on its side and nearly stopped for 2 seconds. See b3WheeledVehicle_Reset.
	bool stuck;

	/// Launch control is managing the drive torque
	bool isLaunching;

	/// Traction control held the drive torque below what the throttle asked for in the last step.
	/// False while launch control is doing that instead, and always false with the assist off.
	bool isTractionControlActive;

	/// ABS held the brake torque of at least one wheel below what the brake asked for in the last
	/// step. Always false with the assist off.
	bool isAbsActive;
} b3WheeledVehicleState;

/// Wheel readout, updated each step
typedef struct b3WheeledVehicleWheelState
{
	bool hasContact;

	b3Pos contactPoint;
	b3Vec3 contactNormal;
	b3ShapeId groundShapeId;
	uint64_t userMaterialId;

	/// Attachment point to wheel center (m)
	float suspensionLength;

	/// 0 fully extended, 1 at the bump stop
	float compression;

	/// Normal force (N)
	float load;

	/// Forward tire force on the chassis (N)
	float longitudinalForce;

	/// Lateral tire force on the chassis (N)
	float lateralForce;

	float slipRatio;

	/// Radians
	float slipAngle;

	/// Spin (rad/s)
	float angularVelocity;

	/// Accumulated spin angle for visuals (radians)
	float rotationAngle;

	/// Steer angle, positive left (radians)
	float steerAngle;

	float driveTorque;
	float brakeTorque;

	/// Tire temperature (degrees Celsius), see b3WheeledVehicleTire::heatCapacity
	float temperature;

	/// The sticky tire is holding this wheel
	bool isSticky;
} b3WheeledVehicleWheelState;

/// Bits in b3WheeledVehicleWheelData::flags
typedef enum b3WheeledVehicleWheelFlags
{
	b3_wheeledVehicleWheelContact = 0x1,
	b3_wheeledVehicleWheelSticky = 0x2,
} b3WheeledVehicleWheelFlags;

/// Wheel state and transform packed for bulk reads, see b3WheeledVehicle_GetWheelData. Every field is
/// made of 4 byte words, and the only 8 byte fields, groundShapeId and userMaterialId, come last,
/// so the record has no padding and a fixed 120 byte (30 word) layout. Words are little endian, as on wasm, x86 and ARM. From JavaScript,
/// view the output with a Float32Array for the floats and a Uint32Array over the same memory for
/// the flags and ids. The comments give the word offset of each field. Without contact the
/// contact point, normal, ground shape and material are zero.
typedef struct b3WheeledVehicleWheelData
{
	/// [0] Wheel center in world space, as b3WheeledVehicle_GetWheelTransform. Rounded to float in
	/// double precision builds.
	b3Vec3 position;

	/// [3] Wheel rotation in world space as x, y, z, w
	b3Quat rotation;

	/// [7] Contact point in world space, rounded to float in double precision builds
	b3Vec3 contactPoint;

	/// [10]
	b3Vec3 contactNormal;

	/// [13] Attachment point to wheel center (m)
	float suspensionLength;

	/// [14] 0 fully extended, 1 at the bump stop
	float compression;

	/// [15] Normal force (N)
	float load;

	/// [16] Forward tire force on the chassis (N)
	float longitudinalForce;

	/// [17] Lateral tire force on the chassis (N)
	float lateralForce;

	/// [18]
	float slipRatio;

	/// [19] Radians
	float slipAngle;

	/// [20] Spin (rad/s)
	float angularVelocity;

	/// [21] Accumulated spin angle for visuals (radians)
	float rotationAngle;

	/// [22] Steer angle, positive left (radians)
	float steerAngle;

	/// [23]
	float driveTorque;

	/// [24]
	float brakeTorque;

	/// [25] b3WheeledVehicleWheelFlags
	uint32_t flags;

	/// [26] index1 as int32, then [27] world0 in the low 16 bits and generation in the high 16 bits
	b3ShapeId groundShapeId;

	/// [28] low 32 bits, [29] high 32 bits
	uint64_t userMaterialId;
} b3WheeledVehicleWheelData;

B3_API b3WheeledVehicleDef b3DefaultWheeledVehicleDef( void );
B3_API b3WheeledVehicleWheelDef b3DefaultWheeledVehicleWheelDef( void );

/// Create a vehicle on an existing dynamic chassis body. Destroying the chassis destroys the
/// vehicle.
B3_API b3WheeledVehicleId b3CreateWheeledVehicle( b3WorldId worldId, const b3WheeledVehicleDef* def );
B3_API void b3DestroyWheeledVehicle( b3WheeledVehicleId wheeledVehicleId );
B3_API bool b3WheeledVehicle_IsValid( b3WheeledVehicleId wheeledVehicleId );
B3_API b3BodyId b3WheeledVehicle_GetChassisBody( b3WheeledVehicleId wheeledVehicleId );
B3_API int b3WheeledVehicle_GetWheelCount( b3WheeledVehicleId wheeledVehicleId );

B3_API void b3WheeledVehicle_SetInput( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleInput input );
B3_API b3WheeledVehicleInput b3WheeledVehicle_GetInput( b3WheeledVehicleId wheeledVehicleId );

/// Select a gear: -1 reverse, 0 neutral, 1 and up forward. Used by the manual gearbox, the
/// automatic gearbox may change it again.
B3_API void b3WheeledVehicle_SetGear( b3WheeledVehicleId wheeledVehicleId, int gear );

/// Teleport the chassis, clear its velocity and reset the drivetrain
B3_API void b3WheeledVehicle_Reset( b3WheeledVehicleId wheeledVehicleId, b3Pos position, b3Quat rotation );

/// Live settings. Changes take effect on the next step.
B3_API void b3WheeledVehicle_SetChassis( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleChassis chassis );
B3_API b3WheeledVehicleChassis b3WheeledVehicle_GetChassis( b3WheeledVehicleId wheeledVehicleId );
B3_API void b3WheeledVehicle_SetWheel( b3WheeledVehicleId wheeledVehicleId, int wheelIndex, b3WheeledVehicleWheelDef wheel );
B3_API b3WheeledVehicleWheelDef b3WheeledVehicle_GetWheel( b3WheeledVehicleId wheeledVehicleId, int wheelIndex );
B3_API void b3WheeledVehicle_SetEngine( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleEngine engine );
B3_API b3WheeledVehicleEngine b3WheeledVehicle_GetEngine( b3WheeledVehicleId wheeledVehicleId );
B3_API void b3WheeledVehicle_SetTurbo( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleTurbo turbo );
B3_API b3WheeledVehicleTurbo b3WheeledVehicle_GetTurbo( b3WheeledVehicleId wheeledVehicleId );
B3_API void b3WheeledVehicle_SetTransmission( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleTransmission transmission );
B3_API b3WheeledVehicleTransmission b3WheeledVehicle_GetTransmission( b3WheeledVehicleId wheeledVehicleId );
B3_API void b3WheeledVehicle_SetDrivetrain( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleDrivetrain drivetrain );
B3_API b3WheeledVehicleDrivetrain b3WheeledVehicle_GetDrivetrain( b3WheeledVehicleId wheeledVehicleId );
B3_API void b3WheeledVehicle_SetAntiRoll( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleAntiRoll antiRoll );
B3_API b3WheeledVehicleAntiRoll b3WheeledVehicle_GetAntiRoll( b3WheeledVehicleId wheeledVehicleId );
B3_API void b3WheeledVehicle_SetSteering( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleSteering steering );
B3_API b3WheeledVehicleSteering b3WheeledVehicle_GetSteering( b3WheeledVehicleId wheeledVehicleId );
B3_API void b3WheeledVehicle_SetAssists( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleAssists assists );
B3_API b3WheeledVehicleAssists b3WheeledVehicle_GetAssists( b3WheeledVehicleId wheeledVehicleId );

B3_API void b3WheeledVehicle_SetUserData( b3WheeledVehicleId wheeledVehicleId, void* userData );
B3_API void* b3WheeledVehicle_GetUserData( b3WheeledVehicleId wheeledVehicleId );

B3_API b3WheeledVehicleState b3WheeledVehicle_GetState( b3WheeledVehicleId wheeledVehicleId );
B3_API b3WheeledVehicleWheelState b3WheeledVehicle_GetWheelState( b3WheeledVehicleId wheeledVehicleId, int wheelIndex );

/// Wheel center and orientation in world space, including steering and spin. The wheel's
/// axle is the chassis local axis up x forward.
B3_API b3WorldTransform b3WheeledVehicle_GetWheelTransform( b3WheeledVehicleId wheeledVehicleId, int wheelIndex );

/// Writes the state and world transform of every wheel into data, in wheel order, in one call.
/// Writes at most capacity records and returns the number written, 0 for a negative capacity.
B3_API int b3WheeledVehicle_GetWheelData( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleWheelData* data, int capacity );

/// Set a tire's temperature (degrees Celsius), for tire warmers or a car that joins with warm
/// tires. A tire starts at its ambientTemperature, and b3WheeledVehicle_Reset returns it there.
/// Read it back from b3WheeledVehicle_GetWheelState.
B3_API void b3WheeledVehicle_SetTireTemperature( b3WheeledVehicleId wheeledVehicleId, int wheelIndex, float temperature );

/// Sprung mass carried by a wheel's suspension (kg)
B3_API float b3WheeledVehicle_GetSprungMass( b3WheeledVehicleId wheeledVehicleId, int wheelIndex );

/// Number of vehicles in the world
B3_API int b3World_GetWheeledVehicleCount( b3WorldId worldId );

/**@}*/ // vehicle
