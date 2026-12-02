// SPDX-FileCopyrightText: 2026 Nilo Technologies
// SPDX-License-Identifier: MIT

#include "wheeled_vehicle.h"

#include "body.h"
#include "core.h"
#include "id_pool.h"
#include "joint.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"

// needed for dll export
#include "box3d/box3d.h"

#include <float.h>
#include <stddef.h>

#define B3_VEHICLE_REFERENCE_FRICTION 0.6f

// Launch control: it arms below this speed (m/s) and aims each driven tire at this fraction of its
// peak slip. Its torque cap is the tire's peak torque times 1 + gain x (target - slip): at most
// the wheel scale on the wheel itself, since a light wheel spins up at once on any torque past the
// tire's peak, and at most the engine scale on the throttle, so the engine makes enough torque to
// fill the wheel cap while it also revs up. It ends once the engine has not been held back for
// this long (s).
#define B3_LAUNCH_SPEED 1.0f
#define B3_LAUNCH_TARGET 0.9f
#define B3_LAUNCH_GAIN 1.0f
#define B3_LAUNCH_WHEEL_SCALE 1.1f
#define B3_LAUNCH_ENGINE_SCALE 2.0f
#define B3_LAUNCH_DONE_TIME 0.3f

// With traction control the engine makes up its own friction and spin-up until the clutch passes
// this share of the driven tires' peak torque. The margin covers the load moving off a tire
// faster than last step's load shows: at 0.95 a car driving onto a light slab pushed it away, and
// at 1 the tires slip.
#define B3_TRACTION_TARGET 0.9f

// Pulling away, the clutch slips below a floor that starts at the launch rpm and rises with the
// road speed until it meets the wheels at this ratio of the launch rpm, where the clutch locks
#define B3_CLUTCH_LOCK_RATIO 1.3f

// The slip ratio relaxation settles at no less than this speed (m/s)
#define B3_RELAXATION_MIN_SPEED 1.0f

// Tire temperatures stay within these (degrees Celsius)
#define B3_TIRE_MIN_TEMPERATURE -100.0f
#define B3_TIRE_MAX_TEMPERATURE 1000.0f

#define B3_RPM_TO_RADIANS ( 2.0f * B3_PI / 60.0f )

// The bump stop pushes with at most this multiple of the wheel's static load (sprung weight)
#ifndef B3_BUMP_STOP_MAX_LOAD
#define B3_BUMP_STOP_MAX_LOAD 6.0f
#endif

// Bump stop restitution acts when the chassis meets the stop faster than this (m/s), as contact
// restitution has its threshold: a wheel that taps its stop over a bump does not bounce the car
#define B3_BUMP_STOP_BOUNCE_SPEED 1.0f

// The most the spring and the bump stop lean from the strut (degrees), whatever the ground normal.
// A kerb face or the edge of a step tilts the normal up to 45 degrees, and the suspension then
// shoved the car sideways at ground level and tripped it; the ground a car stands on is well inside.
#ifndef B3_SUSPENSION_MAX_TILT
#define B3_SUSPENSION_MAX_TILT 10.0f
#endif

// The axis the spring and the bump stop push along: the ground normal, leaned no further than
// B3_SUSPENSION_MAX_TILT from the strut (up)
static b3Vec3 b3SuspensionAxis( b3Vec3 normal, b3Vec3 up )
{
	float maxTilt = B3_SUSPENSION_MAX_TILT * B3_PI / 180.0f;
	float cosMax = cosf( maxTilt );
	float c = b3Dot( normal, up );
	if ( c >= cosMax )
	{
		return normal;
	}

	b3Vec3 side = b3MulSub( normal, c, up );
	float length = b3Length( side );
	if ( length < 1e-6f )
	{
		return up;
	}

	return b3Add( b3MulSV( cosMax, up ), b3MulSV( sinf( maxTilt ) / length, side ) );
}

// Changing direction with the automatic gearbox, the brake stays on down to this speed (m/s) while
// the shift is still in progress
#define B3_DIRECTION_STOP_SPEED 0.1f

// Time the brake and steer grip takes to come in and to fade out (s)
#define B3_BRAKE_STEER_GRIP_TIME 0.2f
#define B3_RADIANS_TO_RPM ( 60.0f / ( 2.0f * B3_PI ) )
#define B3_VEHICLE_RING_COUNT 12

// cos and sin at 30 degree increments, exact so the cast shape is the same on every platform
static const float b3_ringCos[B3_VEHICLE_RING_COUNT] = { 1.0f,	0.8660254f,	 0.5f, 0.0f, -0.5f, -0.8660254f,
														 -1.0f, -0.8660254f, -0.5f, 0.0f, 0.5f,	 0.8660254f };
static const float b3_ringSin[B3_VEHICLE_RING_COUNT] = { 0.0f,	0.5f,  0.8660254f,	1.0f,  0.8660254f,	0.5f,
														 0.0f, -0.5f, -0.8660254f, -1.0f, -0.8660254f, -0.5f };

static float b3DegToRad( float degrees )
{
	return degrees * ( B3_PI / 180.0f );
}

b3WheeledVehicleWheelDef b3DefaultWheeledVehicleWheelDef( void )
{
	b3WheeledVehicleWheelDef def = { 0 };
	def.radius = 0.34f;
	def.width = 0.22f;
	def.inertia = 1.1f;
	def.steerFactor = 0.0f;
	def.maxBrakeTorque = 1500.0f;
	def.maxHandBrakeTorque = 0.0f;
	def.angularDamping = 0.2f;
	def.castType = b3_wheeledVehicleCastCylinder;

	def.suspension.minLength = 0.2f;
	def.suspension.maxLength = 0.4f;
	def.suspension.preload = 0.0f;
	def.suspension.frequency = 1.8f;
	def.suspension.compressionDamping = 0.5f;
	def.suspension.reboundDamping = 0.8f;
	def.suspension.enableBumpStop = true;
	def.suspension.bumpStopRestitution = 0.0f;

	def.tire.longitudinalPeakSlip = 0.1f;
	def.tire.longitudinalPeakFriction = 1.2f;
	def.tire.longitudinalSlideSlip = 0.4f;
	def.tire.longitudinalSlideFriction = 0.96f;
	def.tire.lateralPeakAngle = b3DegToRad( 7.0f );
	def.tire.lateralPeakFriction = 1.15f;
	def.tire.lateralSlideAngle = b3DegToRad( 20.0f );
	def.tire.lateralSlideFriction = 0.92f;
	def.tire.rollingResistance = 0.015f;
	def.tire.longitudinalRelaxationLength = 0.3f;
	def.tire.loadSensitivity = 0.0f;
	def.tire.referenceLoad = 0.0f;
	def.tire.slideSpeedGrip = 0.0f;
	def.tire.slideSpeedReference = 3.0f;
	def.tire.speedGrip = 0.0f;
	def.tire.speedGripReference = 10.0f;
	def.tire.curveRounding = 0.0f;
	def.tire.temperatureGrip = 0.0f;
	def.tire.optimalTemperature = 85.0f;
	def.tire.temperatureRange = 40.0f;
	def.tire.heatCapacity = 6000.0f;
	def.tire.coolingRate = 0.003f;
	def.tire.coolingSpeedRate = 0.0005f;
	def.tire.ambientTemperature = 20.0f;
	return def;
}

b3WheeledVehicleDef b3DefaultWheeledVehicleDef( void )
{
	b3WheeledVehicleDef def = { 0 };

	def.chassis.mass = 1300.0f;
	def.chassis.autoCenterOfMass = true;
	def.chassis.centerOfMassOffset = b3Vec3_zero;
	def.chassis.forward = (b3Vec3){ 0.0f, 0.0f, 1.0f };
	def.chassis.up = (b3Vec3){ 0.0f, 1.0f, 0.0f };
	def.chassis.maxSlopeAngle = b3DegToRad( 80.0f );
	def.chassis.castFilter = b3DefaultQueryFilter();

	// Left is +x when forward is +z and up is +y
	b3Vec3 positions[4] = {
		{ 0.78f, -0.05f, 1.3f },
		{ -0.78f, -0.05f, 1.3f },
		{ 0.78f, -0.05f, -1.3f },
		{ -0.78f, -0.05f, -1.3f },
	};

	def.wheelCount = 4;
	for ( int i = 0; i < 4; ++i )
	{
		b3WheeledVehicleWheelDef* wheel = def.wheels + i;
		*wheel = b3DefaultWheeledVehicleWheelDef();
		wheel->position = positions[i];

		bool front = i < 2;
		wheel->steerFactor = front ? 1.0f : 0.0f;
		wheel->maxBrakeTorque = front ? 2000.0f : 1200.0f;
		wheel->maxHandBrakeTorque = front ? 0.0f : 3000.0f;
		wheel->suspension.frequency = front ? 1.8f : 2.0f;
	}

	def.engine.maxTorque = 380.0f;
	def.engine.peakTorqueRpm = 4500.0f;
	def.engine.idleTorqueScale = 0.6f;
	def.engine.maxRpmTorqueScale = 0.75f;
	def.engine.idleRpm = 900.0f;
	def.engine.maxRpm = 6800.0f;
	def.engine.inertia = 0.3f;
	def.engine.angularDamping = 0.08f;

	def.transmission.mode = b3_wheeledVehicleTransmissionAuto;
	float ratios[6] = { 3.3f, 2.1f, 1.5f, 1.15f, 0.92f, 0.78f };
	for ( int i = 0; i < 6; ++i )
	{
		def.transmission.gearRatios[i] = ratios[i];
	}
	def.transmission.gearCount = 6;
	def.transmission.reverseRatio = 3.2f;
	def.transmission.finalDrive = 3.9f;
	def.transmission.shiftUpRpm = 6000.0f;
	def.transmission.shiftDownRpm = 2600.0f;
	def.transmission.shiftTime = 0.15f;
	def.transmission.clutchReleaseTime = 0.2f;
	def.transmission.shiftLatency = 0.5f;
	def.transmission.clutchStrength = 10.0f;

	def.drivetrain.differentialCount = 1;
	def.drivetrain.differentials[0] = (b3WheeledVehicleDifferential){
		.leftWheel = 2,
		.rightWheel = 3,
		.torqueRatio = 1.0f,
		.leftRightSplit = 0.5f,
		.limitedSlipRatio = 1.4f,
	};
	for ( int i = 1; i < B3_MAX_VEHICLE_DIFFERENTIALS; ++i )
	{
		def.drivetrain.differentials[i] = (b3WheeledVehicleDifferential){
			.leftWheel = -1,
			.rightWheel = -1,
			.torqueRatio = 0.0f,
			.leftRightSplit = 0.5f,
			.limitedSlipRatio = 1.0f,
		};
	}
	def.drivetrain.centerLimitedSlipRatio = 1.4f;

	def.antiRoll.barCount = 2;
	def.antiRoll.bars[0] = (b3WheeledVehicleAntiRollBar){ 0, 1, 25000.0f };
	def.antiRoll.bars[1] = (b3WheeledVehicleAntiRollBar){ 2, 3, 15000.0f };
	for ( int i = 2; i < B3_MAX_VEHICLE_ANTI_ROLL_BARS; ++i )
	{
		def.antiRoll.bars[i] = (b3WheeledVehicleAntiRollBar){ -1, -1, 0.0f };
	}

	def.steering.maxAngle = b3DegToRad( 35.0f );
	def.steering.speedReference = 10.0f;
	def.steering.steerSpeed = 4.0f;
	def.steering.returnSpeed = 6.0f;
	def.steering.counterSteerLock = 0.0f;
	def.steering.ackermann = 0.7f;

	def.assists.counterSteer = 0.2f;
	def.assists.driftGripScale = 1.0f;
	def.assists.tractionControl = true;
	def.assists.abs = false;
	def.assists.absBrakeBias = 0.0f;
	def.assists.brakeSteerGrip = 0.0f;
	def.assists.downforce = 1.5f;
	def.assists.drag = 0.6f;
	def.assists.rollInfluence = 0.25f;
	def.assists.airControl = 1.0f;
	def.assists.airAngularDamping = 2.0f;
	def.assists.selfRighting = 3.0f;
	def.assists.maxTiltAngle = 0.0f;
	def.assists.yawDamping = 0.0f;
	def.assists.yawDampingTime = 0.3f;
	def.assists.yawAccelerationLimit = 0.0f;
	def.assists.yawAccelerationLimitSpeed = 15.0f;
	def.assists.stickyTire = true;
	def.assists.stickySpeed = 0.25f;
	def.assists.stickyTime = 0.0f;
	def.assists.brakeReverse = true;
	def.assists.launchControl = true;

	def.internalValue = B3_SECRET_COOKIE;
	return def;
}

static float b3SanitizeFloat( float value, float lower, float upper, float fallback )
{
	if ( b3IsValidFloat( value ) == false )
	{
		return fallback;
	}

	return b3ClampFloat( value, lower, upper );
}

static b3WheeledVehicleChassis b3SanitizeChassis( b3WheeledVehicleChassis c )
{
	c.mass = b3SanitizeFloat( c.mass, 0.0f, FLT_MAX, 0.0f );
	if ( b3IsValidVec3( c.centerOfMassOffset ) == false )
	{
		c.centerOfMassOffset = b3Vec3_zero;
	}

	b3Vec3 up = b3IsValidVec3( c.up ) && b3LengthSquared( c.up ) > 1e-6f ? b3Normalize( c.up ) : b3Vec3_axisY;
	b3Vec3 forward = b3IsValidVec3( c.forward ) ? c.forward : b3Vec3_axisZ;
	forward = b3MulSub( forward, b3Dot( forward, up ), up );
	forward = b3LengthSquared( forward ) > 1e-6f ? b3Normalize( forward ) : b3Perp( up );
	c.up = up;
	c.forward = forward;
	c.maxSlopeAngle = b3SanitizeFloat( c.maxSlopeAngle, 0.0f, 0.5f * B3_PI, b3DegToRad( 80.0f ) );
	return c;
}

static b3WheeledVehicleWheelDef b3SanitizeWheel( b3WheeledVehicleWheelDef w )
{
	if ( b3IsValidVec3( w.position ) == false )
	{
		w.position = b3Vec3_zero;
	}

	w.radius = b3SanitizeFloat( w.radius, 0.01f, 100.0f, 0.34f );
	w.width = b3SanitizeFloat( w.width, 0.0f, 100.0f, 0.22f );
	w.inertia = b3SanitizeFloat( w.inertia, 1e-3f, FLT_MAX, 1.0f );
	w.steerFactor = b3SanitizeFloat( w.steerFactor, -10.0f, 10.0f, 0.0f );
	w.maxBrakeTorque = b3SanitizeFloat( w.maxBrakeTorque, 0.0f, FLT_MAX, 0.0f );
	w.maxHandBrakeTorque = b3SanitizeFloat( w.maxHandBrakeTorque, 0.0f, FLT_MAX, 0.0f );
	w.angularDamping = b3SanitizeFloat( w.angularDamping, 0.0f, FLT_MAX, 0.0f );
	if ( w.castType < b3_wheeledVehicleCastCylinder || w.castType > b3_wheeledVehicleCastRay )
	{
		w.castType = b3_wheeledVehicleCastCylinder;
	}

	b3WheeledVehicleSuspension* s = &w.suspension;
	s->maxLength = b3SanitizeFloat( s->maxLength, 0.0f, 100.0f, 0.4f );
	s->minLength = b3SanitizeFloat( s->minLength, 0.0f, s->maxLength, 0.0f );
	s->preload = b3SanitizeFloat( s->preload, -s->maxLength, 100.0f, 0.0f );
	s->frequency = b3SanitizeFloat( s->frequency, 0.0f, 100.0f, 0.0f );
	s->compressionDamping = b3SanitizeFloat( s->compressionDamping, 0.0f, 100.0f, 0.0f );
	s->reboundDamping = b3SanitizeFloat( s->reboundDamping, 0.0f, 100.0f, 0.0f );
	s->bumpStopRestitution = b3SanitizeFloat( s->bumpStopRestitution, 0.0f, 1.0f, 0.0f );

	b3WheeledVehicleTire* t = &w.tire;
	t->longitudinalPeakSlip = b3SanitizeFloat( t->longitudinalPeakSlip, 1e-3f, 100.0f, 0.1f );
	t->longitudinalSlideSlip =
		b3SanitizeFloat( t->longitudinalSlideSlip, t->longitudinalPeakSlip, 100.0f, t->longitudinalPeakSlip );
	t->longitudinalPeakFriction = b3SanitizeFloat( t->longitudinalPeakFriction, 0.0f, 100.0f, 0.0f );
	t->longitudinalSlideFriction = b3SanitizeFloat( t->longitudinalSlideFriction, 0.0f, 100.0f, 0.0f );
	t->lateralPeakAngle = b3SanitizeFloat( t->lateralPeakAngle, 1e-3f, 0.5f * B3_PI, 0.12f );
	t->lateralSlideAngle = b3SanitizeFloat( t->lateralSlideAngle, t->lateralPeakAngle, 0.5f * B3_PI, t->lateralPeakAngle );
	t->lateralPeakFriction = b3SanitizeFloat( t->lateralPeakFriction, 0.0f, 100.0f, 0.0f );
	t->lateralSlideFriction = b3SanitizeFloat( t->lateralSlideFriction, 0.0f, 100.0f, 0.0f );
	t->rollingResistance = b3SanitizeFloat( t->rollingResistance, 0.0f, 10.0f, 0.0f );
	t->longitudinalRelaxationLength = b3SanitizeFloat( t->longitudinalRelaxationLength, 0.0f, 10.0f, 0.0f );
	t->loadSensitivity = b3SanitizeFloat( t->loadSensitivity, 0.0f, 1.0f, 0.0f );
	t->referenceLoad = b3SanitizeFloat( t->referenceLoad, 0.0f, 1e7f, 0.0f );
	t->slideSpeedGrip = b3SanitizeFloat( t->slideSpeedGrip, 0.0f, 2.0f, 0.0f );
	t->slideSpeedReference = b3SanitizeFloat( t->slideSpeedReference, 0.01f, 1000.0f, 3.0f );
	t->speedGrip = b3SanitizeFloat( t->speedGrip, -0.9f, 2.0f, 0.0f );
	t->speedGripReference = b3SanitizeFloat( t->speedGripReference, 0.01f, 1000.0f, 10.0f );
	t->curveRounding = b3SanitizeFloat( t->curveRounding, 0.0f, 1.0f, 0.0f );
	t->temperatureGrip = b3SanitizeFloat( t->temperatureGrip, 0.0f, 0.95f, 0.0f );
	t->optimalTemperature = b3SanitizeFloat( t->optimalTemperature, B3_TIRE_MIN_TEMPERATURE, B3_TIRE_MAX_TEMPERATURE, 85.0f );
	t->temperatureRange = b3SanitizeFloat( t->temperatureRange, 1.0f, 1000.0f, 40.0f );
	t->heatCapacity = b3SanitizeFloat( t->heatCapacity, 0.0f, 1e9f, 0.0f );
	t->coolingRate = b3SanitizeFloat( t->coolingRate, 0.0f, 100.0f, 0.0f );
	t->coolingSpeedRate = b3SanitizeFloat( t->coolingSpeedRate, 0.0f, 100.0f, 0.0f );
	t->ambientTemperature = b3SanitizeFloat( t->ambientTemperature, B3_TIRE_MIN_TEMPERATURE, B3_TIRE_MAX_TEMPERATURE, 20.0f );
	return w;
}

static b3WheeledVehicleEngine b3SanitizeEngine( b3WheeledVehicleEngine e )
{
	e.maxTorque = b3SanitizeFloat( e.maxTorque, 0.0f, FLT_MAX, 0.0f );
	e.idleRpm = b3SanitizeFloat( e.idleRpm, 0.0f, 1e6f, 900.0f );
	e.maxRpm = b3SanitizeFloat( e.maxRpm, e.idleRpm + 1.0f, 1e6f, e.idleRpm + 1.0f );
	e.peakTorqueRpm = b3SanitizeFloat( e.peakTorqueRpm, e.idleRpm, e.maxRpm, e.idleRpm );
	e.idleTorqueScale = b3SanitizeFloat( e.idleTorqueScale, 0.0f, 10.0f, 1.0f );
	e.maxRpmTorqueScale = b3SanitizeFloat( e.maxRpmTorqueScale, 0.0f, 10.0f, 1.0f );
	e.inertia = b3SanitizeFloat( e.inertia, 1e-3f, FLT_MAX, 0.3f );
	e.angularDamping = b3SanitizeFloat( e.angularDamping, 0.0f, FLT_MAX, 0.0f );
	return e;
}

static b3WheeledVehicleTurbo b3SanitizeTurbo( b3WheeledVehicleTurbo t )
{
	for ( int i = 0; i < B3_MAX_VEHICLE_TURBO_STAGES; ++i )
	{
		b3WheeledVehicleTurboStage* s = t.stages + i;
		s->gain = b3SanitizeFloat( s->gain, 0.0f, 10.0f, 0.0f );
		s->spoolRpm = b3SanitizeFloat( s->spoolRpm, 0.0f, 1e6f, 0.0f );
		s->fullBoostRpm = b3SanitizeFloat( s->fullBoostRpm, s->spoolRpm, 1e6f, s->spoolRpm );
		s->spoolTime = b3SanitizeFloat( s->spoolTime, 0.0f, 100.0f, 0.0f );
		s->bleedTime = b3SanitizeFloat( s->bleedTime, 0.0f, 100.0f, 0.0f );
	}

	t.instantFraction = b3SanitizeFloat( t.instantFraction, 0.0f, 1.0f, 0.0f );
	t.parasiticTorque = b3SanitizeFloat( t.parasiticTorque, 0.0f, FLT_MAX, 0.0f );
	return t;
}

static b3WheeledVehicleTransmission b3SanitizeTransmission( b3WheeledVehicleTransmission t )
{
	if ( t.mode != b3_wheeledVehicleTransmissionAuto && t.mode != b3_wheeledVehicleTransmissionManual )
	{
		t.mode = b3_wheeledVehicleTransmissionAuto;
	}

	t.gearCount = b3ClampInt( t.gearCount, 1, B3_MAX_VEHICLE_GEARS );
	for ( int i = 0; i < B3_MAX_VEHICLE_GEARS; ++i )
	{
		t.gearRatios[i] = b3SanitizeFloat( t.gearRatios[i], 0.0f, 1000.0f, 1.0f );
	}

	t.reverseRatio = b3SanitizeFloat( t.reverseRatio, 0.0f, 1000.0f, 3.0f );
	t.finalDrive = b3SanitizeFloat( t.finalDrive, 0.0f, 1000.0f, 1.0f );
	t.shiftUpRpm = b3SanitizeFloat( t.shiftUpRpm, 0.0f, 1e6f, 6000.0f );
	t.shiftDownRpm = b3SanitizeFloat( t.shiftDownRpm, 0.0f, t.shiftUpRpm, 0.0f );
	t.shiftTime = b3SanitizeFloat( t.shiftTime, 0.0f, 10.0f, 0.0f );
	t.clutchReleaseTime = b3SanitizeFloat( t.clutchReleaseTime, 0.0f, 10.0f, 0.0f );
	t.shiftLatency = b3SanitizeFloat( t.shiftLatency, 0.0f, 10.0f, 0.0f );
	t.clutchStrength = b3SanitizeFloat( t.clutchStrength, 0.0f, FLT_MAX, 0.0f );
	return t;
}

static int b3SanitizeWheelIndex( int index, int wheelCount )
{
	return 0 <= index && index < wheelCount ? index : -1;
}

static b3WheeledVehicleDrivetrain b3SanitizeDrivetrain( b3WheeledVehicleDrivetrain d, int wheelCount )
{
	d.differentialCount = b3ClampInt( d.differentialCount, 0, B3_MAX_VEHICLE_DIFFERENTIALS );
	for ( int i = 0; i < B3_MAX_VEHICLE_DIFFERENTIALS; ++i )
	{
		b3WheeledVehicleDifferential* diff = d.differentials + i;
		diff->leftWheel = b3SanitizeWheelIndex( diff->leftWheel, wheelCount );
		diff->rightWheel = b3SanitizeWheelIndex( diff->rightWheel, wheelCount );
		diff->torqueRatio = b3SanitizeFloat( diff->torqueRatio, 0.0f, 1.0f, 0.0f );
		diff->leftRightSplit = b3SanitizeFloat( diff->leftRightSplit, 0.0f, 1.0f, 0.5f );
		diff->limitedSlipRatio = b3SanitizeFloat( diff->limitedSlipRatio, 0.0f, FLT_MAX, 1.0f );
		diff->preloadTorque = b3SanitizeFloat( diff->preloadTorque, 0.0f, FLT_MAX, 0.0f );
		diff->accelerationLock = b3SanitizeFloat( diff->accelerationLock, 0.0f, 1.0f, 0.0f );
		diff->decelerationLock = b3SanitizeFloat( diff->decelerationLock, 0.0f, 1.0f, 0.0f );
	}

	d.centerLimitedSlipRatio = b3SanitizeFloat( d.centerLimitedSlipRatio, 0.0f, FLT_MAX, 1.0f );
	return d;
}

static b3WheeledVehicleAntiRoll b3SanitizeAntiRoll( b3WheeledVehicleAntiRoll a, int wheelCount )
{
	a.barCount = b3ClampInt( a.barCount, 0, B3_MAX_VEHICLE_ANTI_ROLL_BARS );
	for ( int i = 0; i < B3_MAX_VEHICLE_ANTI_ROLL_BARS; ++i )
	{
		b3WheeledVehicleAntiRollBar* bar = a.bars + i;
		bar->leftWheel = b3SanitizeWheelIndex( bar->leftWheel, wheelCount );
		bar->rightWheel = b3SanitizeWheelIndex( bar->rightWheel, wheelCount );
		bar->stiffness = b3SanitizeFloat( bar->stiffness, 0.0f, FLT_MAX, 0.0f );
	}
	return a;
}

static b3WheeledVehicleSteering b3SanitizeSteering( b3WheeledVehicleSteering s )
{
	s.maxAngle = b3SanitizeFloat( s.maxAngle, 0.0f, 0.5f * B3_PI, 0.0f );
	s.speedReference = b3SanitizeFloat( s.speedReference, 0.0f, FLT_MAX, 0.0f );
	s.steerSpeed = b3SanitizeFloat( s.steerSpeed, 0.0f, FLT_MAX, 0.0f );
	s.returnSpeed = b3SanitizeFloat( s.returnSpeed, 0.0f, FLT_MAX, 0.0f );
	s.ackermann = b3SanitizeFloat( s.ackermann, 0.0f, 1.0f, 0.0f );
	s.counterSteerLock = b3SanitizeFloat( s.counterSteerLock, 0.0f, 1.0f, 0.0f );
	return s;
}

static b3WheeledVehicleAssists b3SanitizeAssists( b3WheeledVehicleAssists a )
{
	a.counterSteer = b3SanitizeFloat( a.counterSteer, 0.0f, 10.0f, 0.0f );
	a.driftGripScale = b3SanitizeFloat( a.driftGripScale, 0.0f, 10.0f, 1.0f );
	a.downforce = b3SanitizeFloat( a.downforce, 0.0f, FLT_MAX, 0.0f );
	a.drag = b3SanitizeFloat( a.drag, 0.0f, FLT_MAX, 0.0f );
	a.rollInfluence = b3SanitizeFloat( a.rollInfluence, 0.0f, 1.0f, 0.0f );
	a.airControl = b3SanitizeFloat( a.airControl, 0.0f, FLT_MAX, 0.0f );
	a.airAngularDamping = b3SanitizeFloat( a.airAngularDamping, 0.0f, FLT_MAX, 0.0f );
	a.selfRighting = b3SanitizeFloat( a.selfRighting, 0.0f, FLT_MAX, 0.0f );
	a.maxTiltAngle = b3SanitizeFloat( a.maxTiltAngle, 0.0f, B3_PI, 0.0f );
	a.yawDamping = b3SanitizeFloat( a.yawDamping, 0.0f, FLT_MAX, 0.0f );
	a.yawDampingTime = b3SanitizeFloat( a.yawDampingTime, 0.01f, 10.0f, 0.3f );
	a.yawAccelerationLimit = b3SanitizeFloat( a.yawAccelerationLimit, 0.0f, FLT_MAX, 0.0f );
	a.yawAccelerationLimitSpeed = b3SanitizeFloat( a.yawAccelerationLimitSpeed, 0.01f, 1000.0f, 15.0f );
	a.stickySpeed = b3SanitizeFloat( a.stickySpeed, 0.0f, FLT_MAX, 0.0f );
	a.stickyTime = b3SanitizeFloat( a.stickyTime, 0.0f, FLT_MAX, 0.0f );
	a.absBrakeBias = b3SanitizeFloat( a.absBrakeBias, 0.0f, 1.0f, 0.0f );
	a.brakeSteerGrip = b3SanitizeFloat( a.brakeSteerGrip, 0.0f, 1.0f, 0.0f );
	return a;
}

static b3WheeledVehicle* b3GetWheeledVehicleFullId( b3World* world, b3WheeledVehicleId wheeledVehicleId )
{
	int id = wheeledVehicleId.index1 - 1;
	b3WheeledVehicle* vehicle = b3Array_Get( world->vehicles, id );
	B3_ASSERT( vehicle->id == id && vehicle->generation == wheeledVehicleId.generation );
	return vehicle;
}

static b3WheeledVehicle* b3GetWheeledVehicle( b3WheeledVehicleId wheeledVehicleId )
{
	b3World* world = b3GetWorld( wheeledVehicleId.world0 );
	return b3GetWheeledVehicleFullId( world, wheeledVehicleId );
}

static b3World* b3GetWheeledVehicleWorld( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWorld( wheeledVehicleId.world0 );
}

static bool b3IsJointIdValidInternal( b3World* world, b3JointId jointId )
{
	if ( jointId.index1 < 1 || world->joints.count < jointId.index1 || jointId.world0 != world->worldId )
	{
		return false;
	}

	b3Joint* joint = world->joints.data + ( jointId.index1 - 1 );
	return joint->jointId == jointId.index1 - 1 && joint->generation == jointId.generation &&
		   joint->type == b3_wheeledVehicleWheelJoint;
}

static bool b3IsBodyIdValidInternal( b3World* world, b3BodyId bodyId )
{
	if ( bodyId.index1 < 1 || world->bodies.count < bodyId.index1 || bodyId.world0 != world->worldId )
	{
		return false;
	}

	b3Body* body = world->bodies.data + ( bodyId.index1 - 1 );
	return body->id == bodyId.index1 - 1 && body->generation == bodyId.generation;
}

static b3BodyId b3GetWheeledVehicleAnchor( b3World* world )
{
	if ( b3IsBodyIdValidInternal( world, world->wheeledVehicleAnchorId ) )
	{
		return world->wheeledVehicleAnchorId;
	}

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_staticBody;
	bodyDef.name = "vehicle anchor";
	b3WorldId worldId = { (uint16_t)( world->worldId + 1 ), world->generation };
	world->wheeledVehicleAnchorId = b3CreateBody( worldId, &bodyDef );
	return world->wheeledVehicleAnchorId;
}

static float b3GravityLength( b3World* world )
{
	float g = b3Length( world->gravity );
	return g > 0.0f ? g : 9.81f;
}

static float b3RestLength( const b3WheeledVehicleWheelDef* wheel, float gravity )
{
	const b3WheeledVehicleSuspension* s = &wheel->suspension;
	float omega = 2.0f * B3_PI * s->frequency;
	float compression = omega > 0.0f ? gravity / ( omega * omega ) : s->maxLength - s->minLength;
	return b3ClampFloat( s->maxLength + s->preload - compression, s->minLength, s->maxLength );
}

// Sprung masses from the center of mass and the wheel layout. Solves for the masses that
// balance the chassis weight and moments with the smallest variation (PhysX style).
static void b3ComputeSprungMasses( b3World* world, b3WheeledVehicle* v )
{
	int n = v->wheelCount;
	float mass = b3Body_GetMass( v->chassisId );
	b3Vec3 center = b3Body_GetLocalCenter( v->chassisId );
	b3Vec3 up = v->chassis.up;
	b3Vec3 forward = v->chassis.forward;
	b3Vec3 left = b3Cross( up, forward );

	float x[B3_MAX_VEHICLE_WHEELS], z[B3_MAX_VEHICLE_WHEELS];
	float sx = 0.0f, sz = 0.0f, sxx = 0.0f, sxz = 0.0f, szz = 0.0f;
	for ( int i = 0; i < n; ++i )
	{
		b3Vec3 d = b3Sub( v->wheels[i].def.position, center );
		x[i] = b3Dot( d, left );
		z[i] = b3Dot( d, forward );
		sx += x[i];
		sz += z[i];
		sxx += x[i] * x[i];
		sxz += x[i] * z[i];
		szz += z[i] * z[i];
	}

	// [n sx sz; sx sxx sxz; sz sxz szz] * [a b c] = [mass 0 0]
	float c00 = sxx * szz - sxz * sxz;
	float c01 = sxz * sz - sx * szz;
	float c02 = sx * sxz - sxx * sz;
	float det = n * c00 + sx * c01 + sz * c02;

	float sprung[B3_MAX_VEHICLE_WHEELS];
	float scale = 1.0f + sxx + szz;
	if ( n >= 3 && b3AbsFloat( det ) > 1e-6f * scale * scale * scale )
	{
		float a = mass * c00 / det;
		float b = mass * c01 / det;
		float c = mass * c02 / det;
		for ( int i = 0; i < n; ++i )
		{
			sprung[i] = a + b * x[i] + c * z[i];
		}
	}
	else
	{
		for ( int i = 0; i < n; ++i )
		{
			sprung[i] = mass / n;
		}
	}

	float minMass = 0.05f * mass / n;
	float total = 0.0f;
	for ( int i = 0; i < n; ++i )
	{
		sprung[i] = b3MaxFloat( sprung[i], minMass );
		total += sprung[i];
	}

	B3_UNUSED( world );
	for ( int i = 0; i < n; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		const b3WheeledVehicleSuspension* s = &wheel->def.suspension;
		float m = total > 0.0f ? sprung[i] * mass / total : 0.0f;
		float omega = 2.0f * B3_PI * s->frequency;
		wheel->sprungMass = m;
		wheel->stiffness = m * omega * omega;
		wheel->compressionDamping = 2.0f * m * s->compressionDamping * omega;
		wheel->reboundDamping = 2.0f * m * s->reboundDamping * omega;
	}
}

static void b3ApplyWheeledVehicleMass( b3World* world, b3WheeledVehicle* v )
{
	b3MassData massData;
	massData.mass = v->chassis.mass > 0.0f ? v->chassis.mass : v->baseMass;
	float scale = v->baseMass > 0.0f ? massData.mass / v->baseMass : 1.0f;
	massData.inertia = b3MulSM( scale, v->baseInertia );
	massData.center = v->baseCenter;

	if ( v->chassis.autoCenterOfMass && v->wheelCount > 0 )
	{
		float g = b3GravityLength( world );
		b3Vec3 up = v->chassis.up;
		float height = 0.0f;
		for ( int i = 0; i < v->wheelCount; ++i )
		{
			const b3WheeledVehicleWheelDef* wheel = &v->wheels[i].def;
			height += b3Dot( wheel->position, up ) - b3RestLength( wheel, g );
		}
		height /= v->wheelCount;
		massData.center = b3MulAdd( massData.center, height - b3Dot( massData.center, up ), up );
	}

	massData.center = b3Add( massData.center, v->chassis.centerOfMassOffset );

	if ( massData.mass > 0.0f )
	{
		b3Body_SetMassData( v->chassisId, massData );
	}

	b3ComputeSprungMasses( world, v );
	v->massDirty = false;
}

b3WheeledVehicleId b3CreateWheeledVehicle( b3WorldId worldId, const b3WheeledVehicleDef* def )
{
	B3_CHECK_DEF( def );

	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return b3_nullWheeledVehicleId;
	}

	// WheeledVehicles run outside the recorded op stream
	B3_ASSERT( world->recording == NULL );
	if ( world->recording != NULL )
	{
		return b3_nullWheeledVehicleId;
	}

	B3_ASSERT( b3Body_IsValid( def->chassisId ) );
	B3_ASSERT( b3Body_GetType( def->chassisId ) == b3_dynamicBody );
	B3_ASSERT( 0 < def->wheelCount && def->wheelCount <= B3_MAX_VEHICLE_WHEELS );
	if ( b3Body_IsValid( def->chassisId ) == false || def->wheelCount <= 0 )
	{
		return b3_nullWheeledVehicleId;
	}

	b3BodyId anchorId = b3GetWheeledVehicleAnchor( world );

	int id = b3AllocId( &world->wheeledVehicleIdPool );
	if ( id == world->vehicles.count )
	{
		b3Array_Push( world->vehicles, (b3WheeledVehicle){ 0 } );
	}

	b3WheeledVehicle* v = b3Array_Get( world->vehicles, id );
	uint16_t generation = v->generation;
	*v = (b3WheeledVehicle){ 0 };
	v->id = id;
	v->generation = generation + 1;
	v->chassisId = def->chassisId;
	v->userData = def->userData;

	v->wheelCount = b3MinInt( def->wheelCount, B3_MAX_VEHICLE_WHEELS );
	v->chassis = b3SanitizeChassis( def->chassis );
	for ( int i = 0; i < v->wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		wheel->def = b3SanitizeWheel( def->wheels[i] );
		wheel->suspensionLength = wheel->def.suspension.maxLength;
		wheel->temperature = wheel->def.tire.ambientTemperature;
		wheel->groundBodyId = anchorId;
		wheel->jointId = b3CreateWheeledVehicleWheelJointInternal( world, v->chassisId, anchorId );
	}

	v->engine = b3SanitizeEngine( def->engine );
	v->turbo = b3SanitizeTurbo( def->turbo );
	v->transmission = b3SanitizeTransmission( def->transmission );
	v->drivetrain = b3SanitizeDrivetrain( def->drivetrain, v->wheelCount );
	v->antiRoll = b3SanitizeAntiRoll( def->antiRoll, v->wheelCount );
	v->steering = b3SanitizeSteering( def->steering );
	v->assists = b3SanitizeAssists( def->assists );

	b3MassData massData = b3Body_GetMassData( v->chassisId );
	v->baseMass = massData.mass;
	v->baseCenter = massData.center;
	v->baseInertia = massData.inertia;

	v->engineSpeed = v->engine.idleRpm * B3_RPM_TO_RADIANS;
	v->gear = 1;

	b3ApplyWheeledVehicleMass( world, v );

	return (b3WheeledVehicleId){ id + 1, world->worldId, v->generation };
}

static void b3DestroyWheeledVehicleInternal( b3World* world, b3WheeledVehicle* v )
{
	for ( int i = 0; i < v->wheelCount; ++i )
	{
		b3JointId jointId = v->wheels[i].jointId;
		if ( b3IsJointIdValidInternal( world, jointId ) )
		{
			b3Joint* joint = b3GetJointFullId( world, jointId );
			b3DestroyJointInternal( world, joint, false );
		}
	}

	b3FreeId( &world->wheeledVehicleIdPool, v->id );
	v->id = B3_NULL_INDEX;
}

void b3DestroyWheeledVehicle( b3WheeledVehicleId wheeledVehicleId )
{
	b3World* world = b3GetUnlockedWorld( wheeledVehicleId.world0 );
	if ( world == NULL )
	{
		return;
	}

	b3WheeledVehicle* v = b3GetWheeledVehicleFullId( world, wheeledVehicleId );
	b3DestroyWheeledVehicleInternal( world, v );
	b3DestroyUnusedWheeledVehicleAnchor( world );
}

// The anchor lives only while the world has a vehicle. Once the last one is gone, by
// b3DestroyWheeledVehicle or with its chassis in b3DestroyBody, the anchor is destroyed and
// forgotten, so the world keeps no body of its own and the next vehicle makes a new anchor.
// A world never records while it has vehicles, so destroying the anchor records nothing.
void b3DestroyUnusedWheeledVehicleAnchor( b3World* world )
{
	if ( B3_IS_NULL( world->wheeledVehicleAnchorId ) || b3GetIdCount( &world->wheeledVehicleIdPool ) > 0 )
	{
		return;
	}

	b3BodyId anchorId = world->wheeledVehicleAnchorId;
	world->wheeledVehicleAnchorId = b3_nullBodyId;
	if ( b3IsBodyIdValidInternal( world, anchorId ) )
	{
		b3DestroyBody( anchorId );
	}
}

void b3DestroyWheeledVehiclesOnBody( b3World* world, b3BodyId bodyId )
{
	if ( B3_ID_EQUALS( bodyId, world->wheeledVehicleAnchorId ) )
	{
		world->wheeledVehicleAnchorId = b3_nullBodyId;
	}

	for ( int i = 0; i < world->vehicles.count; ++i )
	{
		b3WheeledVehicle* v = world->vehicles.data + i;
		if ( v->id != B3_NULL_INDEX && v->generation != 0 && B3_ID_EQUALS( v->chassisId, bodyId ) )
		{
			b3DestroyWheeledVehicleInternal( world, v );
		}
	}
}

bool b3WheeledVehicle_IsValid( b3WheeledVehicleId id )
{
	if ( B3_MAX_WORLDS <= id.world0 )
	{
		return false;
	}

	b3World* world = b3GetWorld( id.world0 );
	if ( world == NULL || world->inUse == false || world->worldId != id.world0 )
	{
		return false;
	}

	if ( id.index1 < 1 || world->vehicles.count < id.index1 )
	{
		return false;
	}

	b3WheeledVehicle* v = world->vehicles.data + ( id.index1 - 1 );
	return v->id == id.index1 - 1 && v->generation == id.generation;
}

int b3World_GetWheeledVehicleCount( b3WorldId worldId )
{
	b3World* world = b3GetWorldFromId( worldId );
	return b3GetIdCount( &world->wheeledVehicleIdPool );
}

b3BodyId b3WheeledVehicle_GetChassisBody( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->chassisId;
}

int b3WheeledVehicle_GetWheelCount( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->wheelCount;
}

static void b3WakeWheeledVehicle( b3WheeledVehicle* v )
{
	b3Body_SetAwake( v->chassisId, true );
}

void b3WheeledVehicle_SetInput( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleInput input )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	input.forward = b3SanitizeFloat( input.forward, -1.0f, 1.0f, 0.0f );
	input.brake = b3SanitizeFloat( input.brake, 0.0f, 1.0f, 0.0f );
	input.steer = b3SanitizeFloat( input.steer, -1.0f, 1.0f, 0.0f );
	input.handbrake = b3SanitizeFloat( input.handbrake, 0.0f, 1.0f, 0.0f );
	v->input = input;

	if ( input.forward != 0.0f || input.brake != 0.0f || input.steer != 0.0f || input.handbrake != 0.0f )
	{
		b3World* world = b3GetWheeledVehicleWorld( wheeledVehicleId );
		if ( world->locked == false )
		{
			b3WakeWheeledVehicle( v );
		}
	}
}

b3WheeledVehicleInput b3WheeledVehicle_GetInput( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->input;
}

// Fully extended with no ground, so the readouts never report a stale contact
static void b3ClearWheelContact( b3WheeledVehicleWheel* wheel )
{
	wheel->hasContact = false;
	wheel->suspensionLength = wheel->def.suspension.maxLength;
	wheel->contactPoint = b3Pos_zero;
	wheel->contactNormal = b3Vec3_zero;
	wheel->groundShapeId = b3_nullShapeId;
	wheel->userMaterialId = 0;
}

static void b3ShiftTo( b3WheeledVehicle* v, int gear )
{
	if ( v->gear == gear )
	{
		return;
	}

	v->gear = gear;
	v->shiftTimer = v->transmission.shiftTime;
	v->clutchTimer = v->shiftTimer > 0.0f ? 0.0f : v->transmission.clutchReleaseTime;
	v->latencyTimer = v->transmission.shiftLatency;
}

void b3WheeledVehicle_SetGear( b3WheeledVehicleId wheeledVehicleId, int gear )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	b3ShiftTo( v, b3ClampInt( gear, -1, v->transmission.gearCount ) );
}

void b3WheeledVehicle_Reset( b3WheeledVehicleId wheeledVehicleId, b3Pos position, b3Quat rotation )
{
	b3World* world = b3GetUnlockedWorld( wheeledVehicleId.world0 );
	if ( world == NULL )
	{
		return;
	}

	b3WheeledVehicle* v = b3GetWheeledVehicleFullId( world, wheeledVehicleId );
	b3Body_SetTransform( v->chassisId, position, rotation );
	b3Body_SetLinearVelocity( v->chassisId, b3Vec3_zero );
	b3Body_SetAngularVelocity( v->chassisId, b3Vec3_zero );
	b3WakeWheeledVehicle( v );

	for ( int i = 0; i < v->wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		wheel->omega = 0.0f;
		wheel->stickyTimer = 0.0f;
		wheel->bumpApproach = 0.0f;
		wheel->temperature = wheel->def.tire.ambientTemperature;
		b3ClearWheelContact( wheel );
		if ( b3IsJointIdValidInternal( world, wheel->jointId ) )
		{
			b3Joint* joint = b3GetJointFullId( world, wheel->jointId );
			b3WheeledVehicleWheelJoint* sim = &b3GetJointSim( world, joint )->wheeledVehicleWheelJoint;
			sim->omega = 0.0f;
			sim->springImpulse = 0.0f;
			sim->bumpImpulse = 0.0f;
			sim->longitudinalImpulse = 0.0f;
			sim->lateralImpulse = 0.0f;
			sim->hasContact = false;
		}
	}

	v->engineSpeed = v->engine.idleRpm * B3_RPM_TO_RADIANS;
	for ( int i = 0; i < B3_MAX_VEHICLE_TURBO_STAGES; ++i )
	{
		v->turboSpool[i] = 0.0f;
		v->turboPressure[i] = 0.0f;
	}
	v->boost = 0.0f;
	v->gear = 1;
	v->shiftTimer = 0.0f;
	v->clutchTimer = 0.0f;
	v->latencyTimer = 0.0f;
	v->steer = 0.0f;
	v->stuckTimer = 0.0f;
	v->rightingSide = 0.0f;
	v->righting = false;
	v->stuck = false;
	v->isLaunching = false;
	v->launchSpent = false;
	v->tractionControlActive = false;
	v->absActive = false;
	v->brakeSteerBlend = 0.0f;
	v->yawReference = 0.0f;
	v->yawLimitRate = 0.0f;
	v->yawLimitTarget = 0.0f;
}

void b3WheeledVehicle_SetChassis( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleChassis chassis )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->chassis = b3SanitizeChassis( chassis );
	v->massDirty = true;
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleChassis b3WheeledVehicle_GetChassis( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->chassis;
}

void b3WheeledVehicle_SetWheel( b3WheeledVehicleId wheeledVehicleId, int wheelIndex, b3WheeledVehicleWheelDef wheel )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	B3_ASSERT( 0 <= wheelIndex && wheelIndex < v->wheelCount );
	if ( wheelIndex < 0 || v->wheelCount <= wheelIndex )
	{
		return;
	}

	v->wheels[wheelIndex].def = b3SanitizeWheel( wheel );
	v->massDirty = true;
	b3WakeWheeledVehicle( v );
}

void b3WheeledVehicle_SetTireTemperature( b3WheeledVehicleId wheeledVehicleId, int wheelIndex, float temperature )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	B3_ASSERT( 0 <= wheelIndex && wheelIndex < v->wheelCount );
	if ( wheelIndex < 0 || v->wheelCount <= wheelIndex )
	{
		return;
	}

	b3WheeledVehicleWheel* wheel = v->wheels + wheelIndex;
	wheel->temperature =
		b3SanitizeFloat( temperature, B3_TIRE_MIN_TEMPERATURE, B3_TIRE_MAX_TEMPERATURE, wheel->def.tire.ambientTemperature );
	// As the other setters do: a parked car whose grip depends on the temperature must see it
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleWheelDef b3WheeledVehicle_GetWheel( b3WheeledVehicleId wheeledVehicleId, int wheelIndex )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	B3_ASSERT( 0 <= wheelIndex && wheelIndex < v->wheelCount );
	return v->wheels[b3ClampInt( wheelIndex, 0, v->wheelCount - 1 )].def;
}

void b3WheeledVehicle_SetEngine( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleEngine engine )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->engine = b3SanitizeEngine( engine );
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleEngine b3WheeledVehicle_GetEngine( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->engine;
}

void b3WheeledVehicle_SetTurbo( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleTurbo turbo )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->turbo = b3SanitizeTurbo( turbo );
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleTurbo b3WheeledVehicle_GetTurbo( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->turbo;
}

void b3WheeledVehicle_SetTransmission( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleTransmission transmission )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->transmission = b3SanitizeTransmission( transmission );
	v->gear = b3ClampInt( v->gear, -1, v->transmission.gearCount );
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleTransmission b3WheeledVehicle_GetTransmission( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->transmission;
}

void b3WheeledVehicle_SetDrivetrain( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleDrivetrain drivetrain )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->drivetrain = b3SanitizeDrivetrain( drivetrain, v->wheelCount );
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleDrivetrain b3WheeledVehicle_GetDrivetrain( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->drivetrain;
}

void b3WheeledVehicle_SetAntiRoll( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleAntiRoll antiRoll )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->antiRoll = b3SanitizeAntiRoll( antiRoll, v->wheelCount );
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleAntiRoll b3WheeledVehicle_GetAntiRoll( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->antiRoll;
}

void b3WheeledVehicle_SetSteering( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleSteering steering )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->steering = b3SanitizeSteering( steering );
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleSteering b3WheeledVehicle_GetSteering( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->steering;
}

void b3WheeledVehicle_SetAssists( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleAssists assists )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	v->assists = b3SanitizeAssists( assists );
	b3WakeWheeledVehicle( v );
}

b3WheeledVehicleAssists b3WheeledVehicle_GetAssists( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->assists;
}

void b3WheeledVehicle_SetUserData( b3WheeledVehicleId wheeledVehicleId, void* userData )
{
	b3GetWheeledVehicle( wheeledVehicleId )->userData = userData;
}

void* b3WheeledVehicle_GetUserData( b3WheeledVehicleId wheeledVehicleId )
{
	return b3GetWheeledVehicle( wheeledVehicleId )->userData;
}

b3WheeledVehicleState b3WheeledVehicle_GetState( b3WheeledVehicleId wheeledVehicleId )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	b3WheeledVehicleState state = { 0 };
	state.speed = v->speed;
	state.engineRpm = v->engineSpeed * B3_RADIANS_TO_RPM;
	state.boost = v->boost;
	state.gear = v->gear;
	state.isShifting = v->shiftTimer > 0.0f;
	state.throttle = v->throttle;
	state.brake = v->brake;
	state.steerAngle = v->steer;
	state.wheelsInContact = v->wheelsInContact;
	state.stuck = v->stuck;
	state.isLaunching = v->isLaunching;
	state.isTractionControlActive = v->tractionControlActive;
	state.isAbsActive = v->absActive;
	return state;
}

static float b3GetWheelCompression( const b3WheeledVehicleWheel* wheel )
{
	const b3WheeledVehicleSuspension* s = &wheel->def.suspension;
	float travel = s->maxLength - s->minLength;
	return travel > 0.0f ? b3ClampFloat( ( s->maxLength - wheel->suspensionLength ) / travel, 0.0f, 1.0f ) : 0.0f;
}

static b3WorldTransform b3GetWheelTransform( const b3WheeledVehicle* v, const b3WheeledVehicleWheel* wheel, b3WorldTransform chassis )
{
	b3Vec3 up = v->chassis.up;
	b3Vec3 axle = b3Cross( up, v->chassis.forward );
	b3Vec3 localCenter = b3MulSub( wheel->def.position, wheel->suspensionLength, up );
	b3Quat steer = b3MakeQuatFromAxisAngle( up, wheel->steerAngle );
	b3Quat spin = b3MakeQuatFromAxisAngle( axle, wheel->rotationAngle );
	b3Quat localRotation = b3MulQuat( steer, spin );

	b3WorldTransform result;
	result.p = b3TransformWorldPoint( chassis, localCenter );
	result.q = b3MulQuat( chassis.q, localRotation );
	return result;
}

// The one place the wheel readout is built, b3WheeledVehicle_GetWheelData packs this
static b3WheeledVehicleWheelState b3MakeWheelState( const b3WheeledVehicleWheel* wheel )
{
	b3WheeledVehicleWheelState state = { 0 };
	state.hasContact = wheel->hasContact;
	state.contactPoint = wheel->contactPoint;
	state.contactNormal = wheel->contactNormal;
	state.groundShapeId = wheel->groundShapeId;
	state.userMaterialId = wheel->userMaterialId;
	state.suspensionLength = wheel->suspensionLength;
	state.compression = b3GetWheelCompression( wheel );
	state.load = wheel->load;
	state.longitudinalForce = wheel->longitudinalForce;
	state.lateralForce = wheel->lateralForce;
	state.slipRatio = wheel->slipRatio;
	state.slipAngle = wheel->slipAngle;
	state.angularVelocity = wheel->omega;
	state.rotationAngle = wheel->rotationAngle;
	state.steerAngle = wheel->steerAngle;
	state.driveTorque = wheel->driveTorque;
	state.brakeTorque = wheel->brakeTorque;
	state.temperature = wheel->temperature;
	state.isSticky = wheel->isSticky;
	return state;
}

b3WheeledVehicleWheelState b3WheeledVehicle_GetWheelState( b3WheeledVehicleId wheeledVehicleId, int wheelIndex )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	B3_ASSERT( 0 <= wheelIndex && wheelIndex < v->wheelCount );
	return b3MakeWheelState( v->wheels + b3ClampInt( wheelIndex, 0, v->wheelCount - 1 ) );
}

b3WorldTransform b3WheeledVehicle_GetWheelTransform( b3WheeledVehicleId wheeledVehicleId, int wheelIndex )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	B3_ASSERT( 0 <= wheelIndex && wheelIndex < v->wheelCount );
	b3WheeledVehicleWheel* wheel = v->wheels + b3ClampInt( wheelIndex, 0, v->wheelCount - 1 );
	return b3GetWheelTransform( v, wheel, b3Body_GetTransform( v->chassisId ) );
}

// Every documented word offset, JavaScript readers hard code them
#define B3_CHECK_WHEEL_WORD( field, word )                                                                                       \
	_Static_assert( offsetof( b3WheeledVehicleWheelData, field ) == ( word ) * 4, "wheel data layout is part of the API" )
B3_CHECK_WHEEL_WORD( position, 0 );
B3_CHECK_WHEEL_WORD( rotation, 3 );
B3_CHECK_WHEEL_WORD( contactPoint, 7 );
B3_CHECK_WHEEL_WORD( contactNormal, 10 );
B3_CHECK_WHEEL_WORD( suspensionLength, 13 );
B3_CHECK_WHEEL_WORD( compression, 14 );
B3_CHECK_WHEEL_WORD( load, 15 );
B3_CHECK_WHEEL_WORD( longitudinalForce, 16 );
B3_CHECK_WHEEL_WORD( lateralForce, 17 );
B3_CHECK_WHEEL_WORD( slipRatio, 18 );
B3_CHECK_WHEEL_WORD( slipAngle, 19 );
B3_CHECK_WHEEL_WORD( angularVelocity, 20 );
B3_CHECK_WHEEL_WORD( rotationAngle, 21 );
B3_CHECK_WHEEL_WORD( steerAngle, 22 );
B3_CHECK_WHEEL_WORD( driveTorque, 23 );
B3_CHECK_WHEEL_WORD( brakeTorque, 24 );
B3_CHECK_WHEEL_WORD( flags, 25 );
B3_CHECK_WHEEL_WORD( groundShapeId, 26 );
B3_CHECK_WHEEL_WORD( userMaterialId, 28 );
_Static_assert( sizeof( b3WheeledVehicleWheelData ) == 30 * 4, "wheel data layout is part of the API" );
#undef B3_CHECK_WHEEL_WORD

int b3WheeledVehicle_GetWheelData( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleWheelData* data, int capacity )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	int count = b3ClampInt( capacity, 0, v->wheelCount );
	b3WorldTransform chassis = b3Body_GetTransform( v->chassisId );

	for ( int i = 0; i < count; ++i )
	{
		const b3WheeledVehicleWheel* wheel = v->wheels + i;
		b3WheeledVehicleWheelState state = b3MakeWheelState( wheel );
		b3WorldTransform xf = b3GetWheelTransform( v, wheel, chassis );

		b3WheeledVehicleWheelData* out = data + i;
		out->position = (b3Vec3){ (float)xf.p.x, (float)xf.p.y, (float)xf.p.z };
		out->rotation = xf.q;
		out->contactPoint = (b3Vec3){ (float)state.contactPoint.x, (float)state.contactPoint.y, (float)state.contactPoint.z };
		out->contactNormal = state.contactNormal;
		out->suspensionLength = state.suspensionLength;
		out->compression = state.compression;
		out->load = state.load;
		out->longitudinalForce = state.longitudinalForce;
		out->lateralForce = state.lateralForce;
		out->slipRatio = state.slipRatio;
		out->slipAngle = state.slipAngle;
		out->angularVelocity = state.angularVelocity;
		out->rotationAngle = state.rotationAngle;
		out->steerAngle = state.steerAngle;
		out->driveTorque = state.driveTorque;
		out->brakeTorque = state.brakeTorque;
		out->flags = ( state.hasContact ? b3_wheeledVehicleWheelContact : 0u ) | ( state.isSticky ? b3_wheeledVehicleWheelSticky : 0u );
		out->groundShapeId = state.groundShapeId;
		out->userMaterialId = state.userMaterialId;
	}

	return count;
}

float b3WheeledVehicle_GetSprungMass( b3WheeledVehicleId wheeledVehicleId, int wheelIndex )
{
	b3WheeledVehicle* v = b3GetWheeledVehicle( wheeledVehicleId );
	B3_ASSERT( 0 <= wheelIndex && wheelIndex < v->wheelCount );
	return v->wheels[b3ClampInt( wheelIndex, 0, v->wheelCount - 1 )].sprungMass;
}

// Pre-step

typedef struct b3WheelCastContext
{
	b3World* world;
	int chassisBodyId;
	b3Vec3 up;
	float minSlopeCos;
	// A cast that starts inside the ground counts as a contact only while the car is the right way up
	bool acceptStartInside;

	bool hit;
	float fraction;
	b3Pos point;
	b3Vec3 normal;
	b3ShapeId shapeId;
	uint64_t userMaterialId;
	int triangleIndex;
	int childIndex;

	// Closest hit the shape cast could not resolve, it may be in front of the accepted hit
	bool degenerate;
	float degenerateFraction;
} b3WheelCastContext;

static float b3WheelCastCallback( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t userMaterialId,
								  int triangleIndex, int childIndex, void* context )
{
	b3WheelCastContext* ctx = context;
	b3Shape* shape = b3Array_Get( ctx->world->shapes, shapeId.index1 - 1 );
	if ( shape->bodyId == ctx->chassisBodyId || shape->sensorIndex != B3_NULL_INDEX )
	{
		return -1.0f;
	}

	if ( b3LengthSquared( normal ) < 0.25f )
	{
		if ( fraction > 0.0f )
		{
			// The shape cast did not converge, the caller falls back to a ray if nothing closer was hit
			if ( ctx->degenerate == false || fraction < ctx->degenerateFraction )
			{
				ctx->degenerate = true;
				ctx->degenerateFraction = fraction;
			}
			return -1.0f;
		}

		// Started inside, there is no normal. On a car past its side the wheels are in the air and the
		// cast starts in the ground the body lies on: a contact there pins the car to its roof.
		if ( ctx->acceptStartInside == false )
		{
			return -1.0f;
		}

		// A wheel that starts inside a dynamic body, another car most often, has run into it: it is
		// not standing on it. Taken for ground it put the suspension past its bump stop, which threw
		// the car up at the stop's full force. The bodies' own contact deals with the overlap.
		b3Body* body = b3Array_Get( ctx->world->bodies, shape->bodyId );
		if ( body->type == b3_dynamicBody )
		{
			return -1.0f;
		}
		normal = ctx->up;
	}

	if ( b3Dot( normal, ctx->up ) < ctx->minSlopeCos )
	{
		return -1.0f;
	}

	ctx->hit = true;
	ctx->fraction = fraction;
	ctx->point = point;
	ctx->normal = normal;
	ctx->shapeId = shapeId;
	ctx->userMaterialId = userMaterialId;
	ctx->triangleIndex = triangleIndex;
	ctx->childIndex = childIndex;
	return fraction;
}

// Grip against the speed the contact patch slides over the ground at, as a Stribeck curve has it:
// rubber grips hardest when it barely slides and less the faster it does. The friction coefficients
// scale by 1 + gain / (1 + (speed / reference)^2), so they are what is left at high sliding speed and
// the gain is what comes on top with none. The speeds are along and across the wheel, so the
// squared sliding speed needs no square root. No transcendental functions, for determinism.
static float b3TireSlideSpeedScale( const b3WheeledVehicleTire* tire, float slideLong, float slideLat )
{
	float gain = tire->slideSpeedGrip;
	if ( gain <= 0.0f )
	{
		return 1.0f;
	}

	float reference = tire->slideSpeedReference;
	float r2 = reference * reference;
	return 1.0f + gain * r2 / ( r2 + slideLong * slideLong + slideLat * slideLat );
}

// The fastest a car's own tires can change its yaw rate (rad/s^2). A faster change seen by the
// yaw acceleration limit is taken to be a hit, and only this much of it is held back.
#define B3_YAW_LIMIT_TIRE_ACCEL 12.0f

// Grip against the speed the wheel travels over the ground at: the friction coefficients scale by
// 1 + gain / (1 + (speed / reference)^2), so they are what the tire has at high speed, and a
// negative gain takes grip away at low speed. The speeds are along and across the wheel, so the
// squared speed needs no square root. No transcendental functions, for determinism.
static float b3TireSpeedScale( const b3WheeledVehicleTire* tire, float speedLong, float speedLat )
{
	float gain = tire->speedGrip;
	if ( gain == 0.0f )
	{
		return 1.0f;
	}

	float reference = tire->speedGripReference;
	float r2 = reference * reference;
	return 1.0f + gain * r2 / ( r2 + speedLong * speedLong + speedLat * speedLat );
}

// Tire temperature. The work the tire does heats it, power in watts over its heat capacity, and it
// loses heat in proportion to how far above the ambient temperature it is, faster the faster the
// car moves. The cooling term is implicit, so it is stable for any rate and time step, and it works
// on the degrees above ambient, so a tire at ambient that does no work stays there exactly.
static void b3UpdateTireTemperature( b3WheeledVehicleWheel* wheel, float power, float airSpeed, float dt )
{
	const b3WheeledVehicleTire* tire = &wheel->def.tire;
	if ( tire->heatCapacity <= 0.0f )
	{
		wheel->temperature = tire->ambientTemperature;
		return;
	}

	float cooling = tire->coolingRate + tire->coolingSpeedRate * airSpeed;
	float above = wheel->temperature - tire->ambientTemperature + dt * power / tire->heatCapacity;
	float temperature = tire->ambientTemperature + above / ( 1.0f + dt * cooling );
	wheel->temperature = b3SanitizeFloat( temperature, B3_TIRE_MIN_TEMPERATURE, B3_TIRE_MAX_TEMPERATURE, tire->ambientTemperature );
}

// Grip against the tire's temperature: all of it at the optimal temperature, and less the further
// the tire is from it either way, cold or overheated. The friction coefficients scale by
// 1 - loss * x^2 / (1 + x^2) with x the distance from the optimum in temperature ranges, so the
// curve is flat at the optimum, loses half of the loss one range away and never more than the
// loss. No transcendental functions, for determinism.
static float b3TireTemperatureScale( const b3WheeledVehicleTire* tire, float temperature )
{
	float loss = tire->temperatureGrip;
	if ( loss <= 0.0f )
	{
		return 1.0f;
	}

	float x = ( temperature - tire->optimalTemperature ) / tire->temperatureRange;
	float x2 = x * x;
	return 1.0f - loss * x2 / ( 1.0f + x2 );
}

// Load sensitivity, linear in the load as in the Magic Formula: the friction coefficients scale by
// 1 - sensitivity * (load / reference - 1), so a tire grips less per newton as its load rises. The
// force, scale * load, then peaks at a load ratio of (1 + k) / 2k; the ratio is capped there so more
// load never means less force, and at 4. Below 0.25 (a wheel lifting) it holds, so a nearly unloaded
// tire does not read an absurd coefficient. No transcendental functions, for determinism.
static float b3TireLoadScale( const b3WheeledVehicleTire* tire, float load, float staticLoad )
{
	float k = tire->loadSensitivity;
	if ( k <= 0.0f )
	{
		return 1.0f;
	}

	float reference = tire->referenceLoad > 0.0f ? tire->referenceLoad : staticLoad;
	if ( reference <= 0.0f || load <= 0.0f )
	{
		return 1.0f;
	}

	float maxRatio = b3MinFloat( 4.0f, ( 1.0f + k ) / ( 2.0f * k ) );
	float ratio = b3ClampFloat( load / reference, 0.25f, maxRatio );
	return 1.0f - k * ( ratio - 1.0f );
}

// The rise of a tire curve, from 0 at no slip to 1 at the peak, for x = slip / peak slip in [0, 1].
// A straight line at rounding 0. At 1 a cubic that starts 1.5 times as steep and arrives level, so
// the curve has no corner at the peak.
static float b3TireRise( float x, float rounding )
{
	return x + rounding * x * 0.5f * ( 1.0f - x * x );
}

static float b3TireCurve( float slip, float peakSlip, float peakFriction, float slideSlip, float slideFriction, float rounding )
{
	if ( slip <= peakSlip )
	{
		// The straight line as it was, plus the rounding on top, so that at rounding 0 the result
		// is the same to the last bit as before the rounding existed
		float x = slip / peakSlip;
		return peakFriction * slip / peakSlip + peakFriction * ( b3TireRise( x, rounding ) - x );
	}

	if ( slip < slideSlip )
	{
		// Rounded, the way from the peak to the slide value leaves and arrives level (a smoothstep)
		float t = ( slip - peakSlip ) / ( slideSlip - peakSlip );
		t += rounding * ( t * t * ( 3.0f - 2.0f * t ) - t );
		return b3LerpFloat( peakFriction, slideFriction, t );
	}

	return slideFriction;
}

static float b3EngineTorqueAt( const b3WheeledVehicleEngine* e, float rpm )
{
	if ( rpm >= e->maxRpm )
	{
		return 0.0f;
	}

	float scale;
	if ( rpm <= e->peakTorqueRpm )
	{
		float range = e->peakTorqueRpm - e->idleRpm;
		float t = range > 0.0f ? b3ClampFloat( ( rpm - e->idleRpm ) / range, 0.0f, 1.0f ) : 1.0f;
		scale = b3LerpFloat( e->idleTorqueScale, 1.0f, t );
	}
	else
	{
		float range = e->maxRpm - e->peakTorqueRpm;
		float t = range > 0.0f ? b3ClampFloat( ( rpm - e->peakTorqueRpm ) / range, 0.0f, 1.0f ) : 1.0f;
		scale = b3LerpFloat( 1.0f, e->maxRpmTorqueScale, t );
	}

	return scale * e->maxTorque;
}

// Boost target of a turbo stage, 0 to 1. It eases in from the spool rpm to the full boost rpm and
// scales with the load, as the exhaust flow does.
static float b3TurboTarget( const b3WheeledVehicleTurboStage* s, float load, float rpm )
{
	float t = rpm >= s->spoolRpm ? 1.0f : 0.0f;
	float range = s->fullBoostRpm - s->spoolRpm;
	if ( range > 0.0f )
	{
		t = b3ClampFloat( ( rpm - s->spoolRpm ) / range, 0.0f, 1.0f );
		t = t * t * ( 3.0f - 2.0f * t );
	}

	return load * t;
}

// Share of the full boost the pedal asks for, 0 to 1. The pedal requests torque up to the fully
// boosted peak. The engine makes the first 1 / (1 + fullBoost) of it with the throttle plate
// alone, so boost only builds once the pedal is past that point.
static float b3TurboLoad( float throttle, float fullBoost )
{
	if ( fullBoost <= 0.0f )
	{
		return 0.0f;
	}

	return b3ClampFloat( ( throttle * ( 1.0f + fullBoost ) - 1.0f ) / fullBoost, 0.0f, 1.0f );
}

// Time constant of the manifold pressure dumping through the blow-off valve (s)
#define B3_TURBO_DUMP_TIME 0.1f

// Updates each stage's shaft spool and delivered pressure and returns the summed boost. The shaft
// spins down slowly off throttle while the pressure dumps fast, so a shift or a short lift keeps
// most of the spool and the boost comes back as soon as the throttle opens. Implicit, so a time
// constant of zero or one far below the step is stable.
static float b3UpdateTurbo( b3WheeledVehicle* v, float throttle, float rpm, float dt, float fullBoost )
{
	const b3WheeledVehicleTurbo* turbo = &v->turbo;
	float load = b3TurboLoad( throttle, fullBoost );

	// Anti-lag keeps the shaft driven and the manifold pressurized off throttle
	float shaftLoad = turbo->antiLag ? 1.0f : load;

	float boost = 0.0f;
	for ( int i = 0; i < B3_MAX_VEHICLE_TURBO_STAGES; ++i )
	{
		const b3WheeledVehicleTurboStage* s = turbo->stages + i;
		if ( s->gain == 0.0f )
		{
			v->turboSpool[i] = 0.0f;
			v->turboPressure[i] = 0.0f;
			continue;
		}

		float target = b3TurboTarget( s, shaftLoad, rpm );
		float spool = v->turboSpool[i];
		float tau = s->bleedTime;
		if ( target > spool )
		{
			// Exhaust energy drives the shaft, so the lag is long near the boost threshold or at part
			// load and short high in the rev range. Boost adds air and so exhaust, so the spool up
			// gathers pace as it builds. spoolTime is the time constant at full load, the full boost
			// rpm and half spool.
			float rpmRatio = s->fullBoostRpm > 0.0f ? rpm / s->fullBoostRpm : 1.0f;
			float drive = b3ClampFloat( shaftLoad * rpmRatio * ( 0.5f + spool ), 0.2f, 3.0f );
			tau = s->spoolTime / drive;
		}
		spool += ( target - spool ) * dt / ( tau + dt );
		v->turboSpool[i] = spool;

		// The pressure is what the shaft makes, capped by what the pedal asks for. It fills at once
		// and dumps within a fraction of a second.
		float delivered = b3MinFloat( b3LerpFloat( spool, target, turbo->instantFraction ), target );
		float pressure = v->turboPressure[i];
		if ( delivered >= pressure )
		{
			pressure = delivered;
		}
		else
		{
			pressure += ( delivered - pressure ) * dt / ( B3_TURBO_DUMP_TIME + dt );
		}
		v->turboPressure[i] = pressure;

		boost += s->gain * pressure;
	}

	return boost;
}

// Moves torque away from the faster side once the speed ratio passes the limited slip ratio
static void b3LimitSlip( float speedA, float speedB, float ratio, float* shareA, float* shareB )
{
	if ( ratio <= 1.0f )
	{
		return;
	}

	float a = b3AbsFloat( speedA );
	float b = b3AbsFloat( speedB );
	float total = *shareA + *shareB;
	const float minSpeed = 1.0f;
	if ( a > ratio * b3MaxFloat( b, minSpeed ) )
	{
		float excess = a / b3MaxFloat( b, minSpeed ) - ratio;
		float f = b3ClampFloat( excess / ( 0.5f * ratio ), 0.0f, 1.0f );
		*shareA *= 1.0f - f;
		*shareB = total - *shareA;
	}
	else if ( b > ratio * b3MaxFloat( a, minSpeed ) )
	{
		float excess = b / b3MaxFloat( a, minSpeed ) - ratio;
		float f = b3ClampFloat( excess / ( 0.5f * ratio ), 0.0f, 1.0f );
		*shareB *= 1.0f - f;
		*shareA = total - *shareB;
	}
}

// Torque share per wheel from the differentials. Shares sum to 1 over all driven wheels.
static void b3ComputeTorqueShares( const b3WheeledVehicle* v, float shares[B3_MAX_VEHICLE_WHEELS] )
{
	for ( int i = 0; i < B3_MAX_VEHICLE_WHEELS; ++i )
	{
		shares[i] = 0.0f;
	}

	const b3WheeledVehicleDrivetrain* d = &v->drivetrain;
	float diffShares[B3_MAX_VEHICLE_DIFFERENTIALS];
	float diffSpeeds[B3_MAX_VEHICLE_DIFFERENTIALS];
	float totalShare = 0.0f;
	for ( int i = 0; i < d->differentialCount; ++i )
	{
		const b3WheeledVehicleDifferential* diff = d->differentials + i;
		diffShares[i] = diff->torqueRatio;
		float speed = 0.0f;
		int count = 0;
		if ( diff->leftWheel >= 0 )
		{
			speed += b3AbsFloat( v->wheels[diff->leftWheel].omega );
			count += 1;
		}
		if ( diff->rightWheel >= 0 )
		{
			speed += b3AbsFloat( v->wheels[diff->rightWheel].omega );
			count += 1;
		}
		diffSpeeds[i] = count > 0 ? speed / count : 0.0f;
		totalShare += diffShares[i];
	}

	if ( totalShare <= 0.0f )
	{
		return;
	}

	// Center limited slip: each differential against the slowest one
	if ( d->differentialCount > 1 && d->centerLimitedSlipRatio > 1.0f )
	{
		int slowest = 0;
		for ( int i = 1; i < d->differentialCount; ++i )
		{
			if ( diffShares[i] > 0.0f && ( diffShares[slowest] == 0.0f || diffSpeeds[i] < diffSpeeds[slowest] ) )
			{
				slowest = i;
			}
		}

		for ( int i = 0; i < d->differentialCount; ++i )
		{
			if ( i != slowest && diffShares[i] > 0.0f )
			{
				b3LimitSlip( diffSpeeds[i], diffSpeeds[slowest], d->centerLimitedSlipRatio, diffShares + i,
							 diffShares + slowest );
			}
		}
	}

	for ( int i = 0; i < d->differentialCount; ++i )
	{
		const b3WheeledVehicleDifferential* diff = d->differentials + i;
		float share = diffShares[i] / totalShare;
		if ( diff->leftWheel >= 0 && diff->rightWheel >= 0 && diff->leftWheel != diff->rightWheel )
		{
			float left = diff->leftRightSplit;
			float right = 1.0f - left;
			b3LimitSlip( v->wheels[diff->leftWheel].omega, v->wheels[diff->rightWheel].omega, diff->limitedSlipRatio,
						 &left, &right );
			shares[diff->leftWheel] += share * left;
			shares[diff->rightWheel] += share * right;
		}
		else if ( diff->leftWheel >= 0 )
		{
			shares[diff->leftWheel] += share;
		}
		else if ( diff->rightWheel >= 0 )
		{
			shares[diff->rightWheel] += share;
		}
	}
}

// Wheel speed after this step with the given drive torque, taking last step's ground reaction and
// this step's brake as they are
static float b3PredictWheelSpeed( const b3WheeledVehicleWheel* wheel, float driveTorque, float h )
{
	float invI = 1.0f / wheel->def.inertia;
	float groundTorque = wheel->hasContact ? -wheel->longitudinalForce * wheel->def.radius : 0.0f;
	float speed = wheel->omega + h * invI * ( driveTorque + groundTorque );

	// The brake slows the wheel and cannot reverse it
	float brake = h * invI * wheel->brakeTorque;
	return speed > 0.0f ? b3MaxFloat( speed - brake, 0.0f ) : b3MinFloat( speed + brake, 0.0f );
}

// Clutch type limited slip: friction between the two output shafts of each differential, solved as
// a friction row. The torque that would leave the two wheels at one speed after this step passes
// from the faster wheel to the slower one, up to half the locking torque, which leaves the torques
// on the two wheels the locking torque apart.
// Where both tires grip, the road sets the wheel speeds and this torque does not change them: last
// step's ground reaction then carries last step's torque, and the row adds to it step by step
// until it reaches its limit, as a clutch that is made to slip does. Where a wheel spins, the row
// takes its excess to the other wheel within the step.
static void b3LockDifferentials( const b3WheeledVehicle* v, float torques[B3_MAX_VEHICLE_WHEELS], bool power, float h )
{
	const b3WheeledVehicleDrivetrain* d = &v->drivetrain;
	for ( int i = 0; i < d->differentialCount; ++i )
	{
		const b3WheeledVehicleDifferential* diff = d->differentials + i;
		int left = diff->leftWheel;
		int right = diff->rightWheel;
		if ( left < 0 || right < 0 || left == right || left >= v->wheelCount || right >= v->wheelCount )
		{
			continue;
		}

		float input = b3AbsFloat( torques[left] + torques[right] );
		float lock = diff->preloadTorque + ( power ? diff->accelerationLock : diff->decelerationLock ) * input;
		if ( lock <= 0.0f )
		{
			continue;
		}

		const b3WheeledVehicleWheel* wheelL = v->wheels + left;
		const b3WheeledVehicleWheel* wheelR = v->wheels + right;
		float speedL = b3PredictWheelSpeed( wheelL, torques[left], h );
		float speedR = b3PredictWheelSpeed( wheelR, torques[right], h );
		float invI = 1.0f / wheelL->def.inertia + 1.0f / wheelR->def.inertia;

		// From the left wheel to the right one
		float cross = b3ClampFloat( ( speedL - speedR ) / ( h * invI ), -0.5f * lock, 0.5f * lock );
		torques[left] -= cross;
		torques[right] += cross;
	}
}

static float b3GetGearRatio( const b3WheeledVehicle* v )
{
	const b3WheeledVehicleTransmission* t = &v->transmission;
	if ( v->gear > 0 )
	{
		return t->gearRatios[b3MinInt( v->gear, t->gearCount ) - 1] * t->finalDrive;
	}

	if ( v->gear < 0 )
	{
		return -t->reverseRatio * t->finalDrive;
	}

	return 0.0f;
}

static void b3UpdateGearbox( b3WheeledVehicle* v, float dt, float shiftRpm, bool blockUpshift )
{
	const b3WheeledVehicleTransmission* t = &v->transmission;

	if ( v->shiftTimer > 0.0f )
	{
		v->shiftTimer -= dt;
		if ( v->shiftTimer <= 0.0f )
		{
			v->shiftTimer = 0.0f;
			v->clutchTimer = t->clutchReleaseTime;
		}
	}
	else if ( v->clutchTimer > 0.0f )
	{
		v->clutchTimer = b3MaxFloat( v->clutchTimer - dt, 0.0f );
	}

	v->latencyTimer = b3MaxFloat( v->latencyTimer - dt, 0.0f );

	float forward = v->input.forward;
	float brake = v->input.brake;
	float throttle = 0.0f;
	const float switchSpeed = 1.0f;

	if ( t->mode == b3_wheeledVehicleTransmissionAuto )
	{
		// Without forward input the brake can double as reverse: it brakes while moving forward and
		// selects reverse and drives backward once below the switch speed
		if ( v->assists.brakeReverse && forward == 0.0f && brake > 0.0f )
		{
			forward = -brake;
			brake = 0.0f;
		}

		if ( forward > 0.0f )
		{
			if ( v->gear < 0 && v->speed < -switchSpeed )
			{
				brake = b3MaxFloat( brake, forward );
			}
			else
			{
				if ( v->gear <= 0 )
				{
					b3ShiftTo( v, 1 );
				}

				// Still rolling backward while the gearbox selects first: the clutch is open, so the
				// throttle would do nothing and the car would coast. The brake finishes the stop.
				if ( v->shiftTimer > 0.0f && v->speed < -B3_DIRECTION_STOP_SPEED )
				{
					brake = b3MaxFloat( brake, forward );
				}
				else
				{
					throttle = forward;
				}
			}
		}
		else if ( forward < 0.0f )
		{
			if ( v->gear > 0 && v->speed > switchSpeed )
			{
				brake = b3MaxFloat( brake, -forward );
			}
			else
			{
				if ( v->gear >= 0 )
				{
					b3ShiftTo( v, -1 );
				}

				// The same the other way: a held brake that doubles as reverse let go at the switch
				// speed, and the car rolled on at walking pace for as long as the shift took
				if ( v->shiftTimer > 0.0f && v->speed > B3_DIRECTION_STOP_SPEED )
				{
					brake = b3MaxFloat( brake, -forward );
				}
				else
				{
					throttle = -forward;
				}
			}
		}

		if ( v->gear > 0 && v->shiftTimer <= 0.0f && v->latencyTimer <= 0.0f )
		{
			float rpm = shiftRpm;
			if ( rpm > t->shiftUpRpm && v->gear < t->gearCount && blockUpshift == false && throttle > 0.0f )
			{
				b3ShiftTo( v, v->gear + 1 );
			}
			else if ( rpm < t->shiftDownRpm && v->gear > 1 )
			{
				float current = t->gearRatios[v->gear - 1];
				float lower = t->gearRatios[v->gear - 2];
				float predicted = current > 0.0f ? rpm * lower / current : rpm;
				if ( predicted < 0.9f * t->shiftUpRpm )
				{
					b3ShiftTo( v, v->gear - 1 );
				}
			}
		}
	}
	else
	{
		throttle = b3MaxFloat( forward, 0.0f );
		brake = b3MaxFloat( brake, -forward );
	}

	if ( v->shiftTimer > 0.0f )
	{
		throttle = 0.0f;
	}

	v->throttle = throttle;
	v->brake = brake;
}

typedef struct b3WheelFrame
{
	b3Vec3 forward;
	b3Vec3 lateral;
	b3Vec3 rollOffset;
	float cosAngle;
	float groundScale;
	b3BodyId groundBodyId;
} b3WheelFrame;

static void b3CastWheel( b3World* world, b3WheeledVehicle* v, b3WheeledVehicleWheel* wheel, b3WorldTransform xf, b3Vec3 up,
						 b3Vec3 heading, b3Vec3 axle, b3BodyId anchorId, b3WheelFrame* frame )
{
	const b3WheeledVehicleWheelDef* def = &wheel->def;
	const b3WheeledVehicleSuspension* s = &def->suspension;
	float radius = def->radius;

	b3Vec3 down = b3Neg( up );
	b3Pos attach = b3TransformWorldPoint( xf, def->position );

	b3Vec3 points[2 * B3_VEHICLE_RING_COUNT];
	b3ShapeProxy proxy = { points, 1, 0.0f };
	points[0] = b3Vec3_zero;

	float startLength = s->minLength - 0.5f * radius;
	float endLength = s->maxLength;
	float contactOffset = 0.0f;

	if ( def->castType == b3_wheeledVehicleCastCylinder )
	{
		float rounding = b3MinFloat( 0.05f, 0.5f * b3MinFloat( radius, 0.5f * def->width ) );
		float core = radius - rounding;
		float halfWidth = b3MaxFloat( 0.5f * def->width - rounding, 0.0f );
		int sides = halfWidth > 0.0f ? 2 : 1;
		int count = 0;
		for ( int side = 0; side < sides; ++side )
		{
			b3Vec3 offset = b3MulSV( side == 0 ? halfWidth : -halfWidth, axle );
			for ( int k = 0; k < B3_VEHICLE_RING_COUNT; ++k )
			{
				b3Vec3 p = b3MulAdd( offset, core * b3_ringCos[k], up );
				points[count++] = b3MulAdd( p, core * b3_ringSin[k], heading );
			}
		}
		proxy.count = count;
		proxy.radius = rounding;
	}
	else if ( def->castType == b3_wheeledVehicleCastSphere )
	{
		proxy.radius = radius;
	}
	else
	{
		// The ray shares the shape cast's start and ends one radius below full extension, where the
		// tire bottom is
		endLength = s->maxLength + radius;
		contactOffset = radius;
	}

	float castLength = endLength - startLength;
	b3Pos origin = b3OffsetPos( attach, b3MulSV( startLength, down ) );

	b3WheelCastContext ctx = { 0 };
	ctx.world = world;
	ctx.chassisBodyId = v->chassisId.index1 - 1;
	ctx.up = up;
	ctx.minSlopeCos = b3ComputeCosSin( v->chassis.maxSlopeAngle ).cosine;
	float gravityLength = b3Length( world->gravity );
	ctx.acceptStartInside = gravityLength == 0.0f || b3Dot( up, world->gravity ) < 0.0f;

	b3WorldId worldId = { (uint16_t)( world->worldId + 1 ), world->generation };
	if ( castLength > 0.0f )
	{
		if ( def->castType == b3_wheeledVehicleCastRay )
		{
			b3World_CastRay( worldId, origin, b3MulSV( castLength, down ), v->chassis.castFilter, b3WheelCastCallback,
							 &ctx );
		}
		else
		{
			b3World_CastShape( worldId, origin, &proxy, b3MulSV( castLength, down ), v->chassis.castFilter,
							   b3WheelCastCallback, &ctx );
		}
	}

	// A degenerate hit in front of the accepted one could be a thin obstacle the wheel would sink
	// through, so retry with a ray. The ray is narrower than the wheel and can pass beside what the
	// shape cast hit, so keep the shape hit unless the ray gives a shorter suspension.
	if ( ctx.degenerate && ( ctx.hit == false || ctx.degenerateFraction < ctx.fraction ) )
	{
		b3WheelCastContext shapeHit = ctx;
		float shapeLength = startLength + shapeHit.fraction * castLength - contactOffset;
		float rayLength = s->maxLength + radius - startLength;
		ctx.hit = false;
		ctx.degenerate = false;
		b3World_CastRay( worldId, origin, b3MulSV( rayLength, down ), v->chassis.castFilter, b3WheelCastCallback, &ctx );
		float rayHitLength = startLength + ctx.fraction * rayLength - radius;
		if ( ctx.hit && ( shapeHit.hit == false || rayHitLength < shapeLength ) )
		{
			castLength = rayLength;
			contactOffset = radius;
		}
		else
		{
			ctx = shapeHit;
		}
	}

	frame->groundBodyId = anchorId;
	frame->groundScale = 1.0f;
	frame->cosAngle = 1.0f;

	if ( ctx.hit == false )
	{
		b3ClearWheelContact( wheel );
		return;
	}

	float length = startLength + ctx.fraction * castLength - contactOffset;
	wheel->hasContact = true;
	wheel->suspensionLength = b3MinFloat( length, s->maxLength );
	// Keep the contact on the wheel center plane, the cylinder can touch at either edge
	float sideOffset = b3Dot( b3SubPos( ctx.point, attach ), axle );
	wheel->contactPoint = b3OffsetPos( ctx.point, b3MulSV( -sideOffset, axle ) );
	wheel->contactNormal = ctx.normal;
	wheel->groundShapeId = ctx.shapeId;
	wheel->userMaterialId = ctx.userMaterialId;

	b3Shape* shape = b3Array_Get( world->shapes, ctx.shapeId.index1 - 1 );
	b3Body* groundBody = b3Array_Get( world->bodies, shape->bodyId );
	if ( groundBody->type != b3_staticBody )
	{
		frame->groundBodyId = (b3BodyId){ groundBody->id + 1, world->worldId, groundBody->generation };
	}

	// The material of the hit triangle or compound child, not just the shape's first material
	int materialIndex = b3GetShapeMaterialIndex( shape, ctx.childIndex, ctx.triangleIndex );
	frame->groundScale = b3GetShapeMaterials( shape )[materialIndex].friction / B3_VEHICLE_REFERENCE_FRICTION;
	frame->cosAngle = b3MaxFloat( b3Dot( ctx.normal, up ), 0.1f );
}

static void b3UpdateWheeledVehicle( b3World* world, b3WheeledVehicle* v, float dt )
{
	if ( b3IsBodyIdValidInternal( world, v->chassisId ) == false )
	{
		return;
	}

	b3Body* body = b3GetBodyFullId( world, v->chassisId );
	if ( body->setIndex == b3_disabledSet || body->type != b3_dynamicBody )
	{
		return;
	}

	b3WheeledVehicleInput* input = &v->input;
	bool hasInput = input->forward != 0.0f || input->brake != 0.0f || input->steer != 0.0f || input->handbrake != 0.0f;
	if ( body->setIndex >= b3_firstSleepingSet )
	{
		if ( hasInput == false && v->massDirty == false )
		{
			// The tires of a parked car still cool
			for ( int i = 0; i < v->wheelCount; ++i )
			{
				b3UpdateTireTemperature( v->wheels + i, 0.0f, 0.0f, dt );
			}

			return;
		}

		b3WakeBody( world, body );
	}

	if ( v->massDirty )
	{
		b3ApplyWheeledVehicleMass( world, v );
	}

	b3BodyId anchorId = b3GetWheeledVehicleAnchor( world );
	int wheelCount = v->wheelCount;
	float inv_h = world->inv_h;

	// Read back the solver results of the previous step
	for ( int i = 0; i < wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		wheel->load = 0.0f;
		wheel->longitudinalForce = 0.0f;
		wheel->lateralForce = 0.0f;

		if ( b3IsJointIdValidInternal( world, wheel->jointId ) == false )
		{
			wheel->jointId = b3_nullJointId;
			continue;
		}

		b3Joint* joint = b3GetJointFullId( world, wheel->jointId );
		b3WheeledVehicleWheelJoint* sim = &b3GetJointSim( world, joint )->wheeledVehicleWheelJoint;
		wheel->omega = b3IsValidFloat( sim->omega ) ? sim->omega : 0.0f;
		if ( sim->hasContact )
		{
			wheel->load = inv_h * ( sim->springImpulse + sim->bumpImpulse );
			wheel->longitudinalForce = inv_h * sim->longitudinalImpulse;
			wheel->lateralForce = inv_h * sim->lateralImpulse;
		}
	}

	b3WorldTransform xf = b3Body_GetTransform( v->chassisId );
	b3Pos centerOfMass = b3Body_GetWorldCenter( v->chassisId );
	b3Vec3 linearVelocity = b3Body_GetLinearVelocity( v->chassisId );
	b3Vec3 angularVelocity = b3Body_GetAngularVelocity( v->chassisId );

	b3Vec3 forward = b3RotateVector( xf.q, v->chassis.forward );
	b3Vec3 up = b3RotateVector( xf.q, v->chassis.up );
	b3Vec3 left = b3Cross( up, forward );

	float gravityLength = b3Length( world->gravity );
	b3Vec3 worldUp = gravityLength > 0.0f ? b3MulSV( -1.0f / gravityLength, world->gravity ) : up;

	v->speed = b3Dot( linearVelocity, forward );

	// Shares are needed to know which wheels are driven
	float shares[B3_MAX_VEHICLE_WHEELS];
	b3ComputeTorqueShares( v, shares );

	bool blockUpshift = false;
	for ( int i = 0; i < wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		if ( shares[i] > 0.0f &&
			 ( wheel->hasContact == false || b3AbsFloat( wheel->slipRatio ) > 2.0f * wheel->def.tire.longitudinalPeakSlip ) )
		{
			blockUpshift = true;
		}
	}

	// Shift on the slower of the engine and the road speed, so wheels spinning in the air or in a
	// burnout do not shift up
	float shiftRpm = v->engineSpeed * B3_RADIANS_TO_RPM;
	{
		float radius = 0.0f;
		float count = 0.0f;
		for ( int i = 0; i < wheelCount; ++i )
		{
			if ( shares[i] > 0.0f )
			{
				radius += v->wheels[i].def.radius;
				count += 1.0f;
			}
		}

		if ( count > 0.0f )
		{
			float roadRpm = b3AbsFloat( v->speed * b3GetGearRatio( v ) ) * count / radius * B3_RADIANS_TO_RPM;
			shiftRpm = b3MinFloat( shiftRpm, roadRpm );
		}
	}

	b3UpdateGearbox( v, dt, shiftRpm, blockUpshift );
	float throttle = v->throttle;
	float brake = v->brake;
	float handbrake = input->handbrake;

	// Steering: speed sensitive, rate limited, with counter-steer into rear slides
	{
		const b3WheeledVehicleSteering* st = &v->steering;
		float speed = b3AbsFloat( v->speed );
		float maxAngle = st->maxAngle;
		if ( st->speedReference > 0.0f )
		{
			// Falls off with speed squared like the grip limited angle
			float x = speed / st->speedReference;
			maxAngle /= 1.0f + x * x;
		}
		float target = -input->steer * maxAngle;

		if ( ( v->assists.counterSteer > 0.0f || st->counterSteerLock > 0.0f ) && v->speed > 2.0f )
		{
			float rearOffset = 0.0f;
			float rearPeak = FLT_MAX;
			int rearCount = 0;
			for ( int i = 0; i < wheelCount; ++i )
			{
				if ( v->wheels[i].def.steerFactor == 0.0f )
				{
					rearOffset += b3Dot( v->wheels[i].def.position, v->chassis.forward );
					rearPeak = b3MinFloat( rearPeak, v->wheels[i].def.tire.lateralPeakAngle );
					rearCount += 1;
				}
			}
			rearOffset = rearCount > 0 ? rearOffset / rearCount : 0.0f;
			rearPeak = rearCount > 0 ? rearPeak : 0.0f;
			b3Vec3 rearVelocity = b3Add( linearVelocity, b3Cross( angularVelocity, b3MulSV( rearOffset, forward ) ) );
			float slide = b3Atan2( b3Dot( rearVelocity, left ), b3MaxFloat( b3Dot( rearVelocity, forward ), 0.1f ) );

			// Opposite lock: the input steers the way the rear is sliding. The speed falloff alone
			// leaves less lock than the slide angle, so the driver could not point the wheels where
			// the car is going. Only the slide past the rear tires' peak slip angle counts: under it
			// the rear still grips, and extra lock on every change of direction over-rotates the car in
			// a slalom. The extra shrinks with the slide, so it hands back as the car recovers.
			float excess = b3MaxFloat( b3AbsFloat( slide ) - rearPeak, 0.0f );
			if ( target * slide > 0.0f )
			{
				target += st->counterSteerLock * b3AbsFloat( input->steer ) * ( slide > 0.0f ? excess : -excess );
			}

			target += v->assists.counterSteer * slide;
		}

		target = b3ClampFloat( target, -st->maxAngle, st->maxAngle );
		bool outward = b3AbsFloat( target ) > b3AbsFloat( v->steer ) && target * v->steer >= 0.0f;
		float rate = outward ? st->steerSpeed : st->returnSpeed;
		float step = rate * dt;
		v->steer += b3ClampFloat( target - v->steer, -step, step );
	}

	// Ackermann geometry
	float frontOffset = 0.0f, rearOffset = 0.0f;
	int frontCount = 0, rearCount = 0;
	for ( int i = 0; i < wheelCount; ++i )
	{
		float z = b3Dot( v->wheels[i].def.position, v->chassis.forward );
		if ( v->wheels[i].def.steerFactor != 0.0f )
		{
			frontOffset += z;
			frontCount += 1;
		}
		else
		{
			rearOffset += z;
			rearCount += 1;
		}
	}
	float wheelBase = frontCount > 0 && rearCount > 0 ? frontOffset / frontCount - rearOffset / rearCount : 0.0f;
	b3Vec3 localLeft = b3Cross( v->chassis.up, v->chassis.forward );

	b3WheelFrame frames[B3_MAX_VEHICLE_WHEELS];
	int contactCount = 0;

	for ( int i = 0; i < wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		const b3WheeledVehicleWheelDef* def = &wheel->def;

		float angle = v->steer;
		if ( v->steering.ackermann > 0.0f && wheelBase > 0.0f && b3AbsFloat( angle ) > 1e-4f )
		{
			// Turn center on the rear axle line, offset to the side
			b3CosSin steerCs = b3ComputeCosSin( angle );
			float turnRadius = wheelBase * steerCs.cosine / steerCs.sine;
			float side = b3Dot( def->position, localLeft );
			float ackermann = b3Atan2( wheelBase, turnRadius - side );
			if ( angle < 0.0f )
			{
				ackermann -= B3_PI;
			}
			angle = b3LerpFloat( angle, ackermann, v->steering.ackermann );
		}
		wheel->steerAngle = def->steerFactor * angle;

		b3CosSin cs = b3ComputeCosSin( wheel->steerAngle );
		b3Vec3 heading = b3Add( b3MulSV( cs.cosine, forward ), b3MulSV( cs.sine, left ) );
		b3Vec3 axle = b3Cross( up, heading );

		b3CastWheel( world, v, wheel, xf, up, heading, axle, anchorId, frames + i );

		b3WheelFrame* frame = frames + i;
		if ( wheel->hasContact )
		{
			contactCount += 1;
			b3Vec3 n = wheel->contactNormal;
			b3Vec3 f = b3MulSub( heading, b3Dot( heading, n ), n );
			f = b3LengthSquared( f ) > 1e-6f ? b3Normalize( f ) : b3Perp( n );
			frame->forward = f;
			frame->lateral = b3Cross( n, f );

			b3Vec3 r = b3SubPos( wheel->contactPoint, centerOfMass );
			frame->rollOffset = b3MulSV( -v->assists.rollInfluence * b3Dot( r, up ), up );
		}
		else
		{
			frame->forward = heading;
			frame->lateral = left;
			frame->rollOffset = b3Vec3_zero;
		}
	}

	v->wheelsInContact = contactCount;

	// Anti-roll bars push on the compression difference
	float antiRollForce[B3_MAX_VEHICLE_WHEELS] = { 0 };
	for ( int i = 0; i < v->antiRoll.barCount; ++i )
	{
		const b3WheeledVehicleAntiRollBar* bar = v->antiRoll.bars + i;
		if ( bar->leftWheel < 0 || bar->rightWheel < 0 || bar->leftWheel == bar->rightWheel )
		{
			continue;
		}

		b3WheeledVehicleWheel* wl = v->wheels + bar->leftWheel;
		b3WheeledVehicleWheel* wr = v->wheels + bar->rightWheel;
		float cl = wl->hasContact ? wl->def.suspension.maxLength - wl->suspensionLength : 0.0f;
		float cr = wr->hasContact ? wr->def.suspension.maxLength - wr->suspensionLength : 0.0f;
		float force = bar->stiffness * ( cl - cr );
		antiRollForce[bar->leftWheel] += force;
		antiRollForce[bar->rightWheel] -= force;
	}

	// Slip, friction limits, brakes and sticky tires
	float frictionY[B3_MAX_VEHICLE_WHEELS];
	float gripX[B3_MAX_VEHICLE_WHEELS];
	float gripY[B3_MAX_VEHICLE_WHEELS];
	float peakTorque[B3_MAX_VEHICLE_WHEELS] = { 0 };
	float tractionTorque[B3_MAX_VEHICLE_WHEELS] = { 0 };
	float lateralRoom[B3_MAX_VEHICLE_WHEELS] = { 0 };
	// With ABS, the engine braking a wheel may still take on top of its service brake
	float absRoom[B3_MAX_VEHICLE_WHEELS];

	// Set below wherever an assist cuts a torque this step
	v->absActive = false;
	v->tractionControlActive = false;

	// Brake and steer grip: extra grip on every tire while the car brakes with its steered wheels
	// cornering. It follows the brake times how much of their peak slip angle the steered wheels
	// are at (from the last step), and comes in and fades out over a fixed time, so letting go of
	// the brake mid corner does not drop the grip in one step.
	float gripBoost = 1.0f;
	if ( v->assists.brakeSteerGrip > 0.0f )
	{
		float use = 0.0f;
		for ( int i = 0; i < wheelCount; ++i )
		{
			const b3WheeledVehicleWheel* wheel = v->wheels + i;
			float peakAngle = wheel->def.tire.lateralPeakAngle;
			if ( wheel->def.steerFactor != 0.0f && wheel->hasContact && peakAngle > 0.0f )
			{
				use = b3MaxFloat( use, b3MinFloat( b3AbsFloat( wheel->slipAngle ) / peakAngle, 1.0f ) );
			}
		}

		float step = dt / B3_BRAKE_STEER_GRIP_TIME;
		v->brakeSteerBlend += b3ClampFloat( brake * use - v->brakeSteerBlend, -step, step );
		gripBoost = 1.0f + v->assists.brakeSteerGrip * v->brakeSteerBlend;
	}
	else
	{
		v->brakeSteerBlend = 0.0f;
	}

	b3Vec3 localCenter = b3Body_GetLocalCenter( v->chassisId );
	float gravity = b3GravityLength( world );
	// The speed of the air over the tires, for their cooling
	float airSpeed = b3Length( b3Body_GetLinearVelocity( v->chassisId ) );
	for ( int i = 0; i < wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		const b3WheeledVehicleWheelDef* def = &wheel->def;
		const b3WheeledVehicleTire* tire = &def->tire;
		b3WheelFrame* frame = frames + i;

		float serviceTorque = brake * def->maxBrakeTorque;
		float brakeTorque = serviceTorque + handbrake * def->maxHandBrakeTorque;
		bool driven = shares[i] > 0.0f && throttle > 0.0f;

		frictionY[i] = 0.0f;
		gripX[i] = 0.0f;
		gripY[i] = 0.0f;
		bool wasSticky = wheel->isSticky;
		wheel->isSticky = false;
		absRoom[i] = FLT_MAX;

		if ( wheel->hasContact == false )
		{
			wheel->slipRatio = 0.0f;
			wheel->slipAngle = 0.0f;
			wheel->stickyTimer = 0.0f;
			wheel->brakeTorque = brakeTorque;
			b3UpdateTireTemperature( wheel, 0.0f, airSpeed, dt );
			continue;
		}

		// The load is the previous step's solver result, which is zero on the step a wheel touches
		// down and the first step after creation. The static weight stands in until then, so ABS and
		// traction control do not drop the brake and drive torque to zero on landing.
		float load = wheel->load > 0.0f ? wheel->load : wheel->sprungMass * gravity * frame->cosAngle;

		b3Vec3 vc = b3Body_GetWorldPointVelocity( v->chassisId, wheel->contactPoint );
		b3Vec3 vg = b3Vec3_zero;
		if ( B3_ID_EQUALS( frame->groundBodyId, anchorId ) == false )
		{
			vg = b3Body_GetWorldPointVelocity( frame->groundBodyId, wheel->contactPoint );
		}

		b3Vec3 vr = b3Sub( vc, vg );
		float vLong = b3Dot( vr, frame->forward );
		float vLat = b3Dot( vr, frame->lateral );

		float floor = driven || brakeTorque > 0.0f ? 0.1f : 4.0f;
		float slipSpeed = wheel->omega * def->radius - vLong;
		float relaxation = tire->longitudinalRelaxationLength;
		if ( relaxation > 0.0f )
		{
			// The slip ratio relaxes toward slipSpeed / speed over the relaxation length, so near rest
			// it follows the slip distance rather than jumping with the speed ratio. Implicit, so it
			// settles without overshoot however short the time constant relaxation / speed is.
			// Below the minimum speed it still settles within relaxation / minimum speed, so a slip
			// left from a wheelspin at walking pace does not linger
			float k = dt / relaxation;
			float relaxSpeed = b3MaxFloat( b3AbsFloat( vLong ), B3_RELAXATION_MIN_SPEED );
			float slip = ( wheel->slipRatio + k * slipSpeed ) / ( 1.0f + k * relaxSpeed );
			wheel->slipRatio = b3ClampFloat( slip, -100.0f, 100.0f );
		}
		else
		{
			wheel->slipRatio = slipSpeed / b3MaxFloat( b3AbsFloat( vLong ), floor );
		}
		wheel->slipAngle = b3Atan2( vLat, b3AbsFloat( vLong ) + 1.0f );

		// The ground's friction and the tire's load sensitivity scale every coefficient below, so the
		// lateral force, the longitudinal peak and the ABS and traction control caps all agree. The
		// reference is the static load on level ground, so the coefficients hold for a car at rest.
		float ground = frame->groundScale * b3TireLoadScale( tire, load, wheel->sprungMass * gravity );
		ground *= b3TireTemperatureScale( tire, wheel->temperature );
		ground *= b3TireSpeedScale( tire, vLong, vLat );

		// The work that heats the tire, from the forces of the last step. Across the wheel the
		// contact patch slides at its own sideways speed. Along it the solver holds the patch still
		// on the ground until the force reaches the tire's grip, where a real tire slips to make
		// any force: in proportion to the force, up to its peak slip at its peak force. The heat
		// counts that slip, or the wheel's own when it spins or locks further. Rolling resistance
		// works at the rim speed.
		float peakForce = ground * tire->longitudinalPeakFriction * load;
		float forceShare = peakForce > 0.0f ? b3MinFloat( b3AbsFloat( wheel->longitudinalForce ) / peakForce, 1.0f ) : 0.0f;
		float slideLong = b3MaxFloat( b3AbsFloat( slipSpeed ), forceShare * tire->longitudinalPeakSlip * b3AbsFloat( vLong ) );
		float slidingPower = b3AbsFloat( wheel->longitudinalForce ) * slideLong + b3AbsFloat( wheel->lateralForce * vLat );
		float rollingPower = tire->rollingResistance * load * b3AbsFloat( wheel->omega * def->radius );
		b3UpdateTireTemperature( wheel, slidingPower + rollingPower, airSpeed, dt );

		ground *= gripBoost;
		// The patch slides at the rim speed less the forward speed along the wheel, and at the
		// contact's own sideways speed across it
		ground *= b3TireSlideSpeedScale( tire, slipSpeed, vLat );
		float muY = ground * b3TireCurve( b3AbsFloat( wheel->slipAngle ), tire->lateralPeakAngle, tire->lateralPeakFriction,
										  tire->lateralSlideAngle, tire->lateralSlideFriction, tire->curveRounding );

		float drift = 1.0f;
		if ( def->maxHandBrakeTorque > 0.0f && handbrake > 0.0f )
		{
			drift = b3LerpFloat( 1.0f, v->assists.driftGripScale, handbrake );
		}

		muY *= drift;
		float peakX = ground * b3TireCurve( b3MaxFloat( b3AbsFloat( wheel->slipRatio ), tire->longitudinalPeakSlip ),
											 tire->longitudinalPeakSlip, tire->longitudinalPeakFriction,
											 tire->longitudinalSlideSlip, tire->longitudinalSlideFriction, tire->curveRounding );
		float peakY = drift * ground *
					  b3TireCurve( b3MaxFloat( b3AbsFloat( wheel->slipAngle ), tire->lateralPeakAngle ), tire->lateralPeakAngle,
								   tire->lateralPeakFriction, tire->lateralSlideAngle, tire->lateralSlideFriction, tire->curveRounding );

		// Sticky tire: pure stiction near rest so the car does not creep or jitter. Braking engages it
		// at once, idling after a short delay. It stays engaged up to twice the speed it engaged at.
		b3Vec3 planar = b3MulSub( vr, b3Dot( vr, wheel->contactNormal ), wheel->contactNormal );
		float stickySpeed = wasSticky ? 2.0f * v->assists.stickySpeed : v->assists.stickySpeed;
		bool slow = b3Length( planar ) < stickySpeed && b3AbsFloat( wheel->omega * def->radius ) < stickySpeed;
		bool holding = brake > 0.0f || handbrake > 0.0f;
		if ( v->assists.stickyTire && slow && ( throttle == 0.0f || handbrake > 0.0f ) )
		{
			wheel->stickyTimer += dt;
		}
		else
		{
			wheel->stickyTimer = 0.0f;
		}

		bool engage = wheel->stickyTimer > 0.0f && ( holding || wasSticky || wheel->stickyTimer >= v->assists.stickyTime );
		if ( engage )
		{
			wheel->isSticky = true;
			muY = ground * tire->lateralPeakFriction;
			peakX = ground * tire->longitudinalPeakFriction;
			peakY = muY;
			float holdTorque = b3MaxFloat( def->maxBrakeTorque, 2.0f * load * def->radius + 100.0f );
			brakeTorque = b3MaxFloat( brakeTorque, holdTorque );
		}

		// ABS caps the service brake at the torque the tire can transmit at peak grip, so the wheel
		// settles near the peak slip instead of locking. It also leaves room on the friction ellipse
		// for the cornering force, so braking in a turn keeps the wheel rolling and the car steering.
		// The cornering demand comes from the slip angle, not from last step's lateral force: a wheel
		// braking hard carries little lateral force, which would read as room to brake harder still.
		// At least 30% of the peak is always allowed. Engine braking on a driven wheel shares the cap
		// (see the drivetrain solve below), as engine drag torque control does in a real car, so
		// lifting or braking mid corner does not lock the driven wheels. Rolling resistance acts
		// through the same brake row, so it comes out of the cap too.
		float rolling = tire->rollingResistance * load * def->radius;
		if ( v->assists.abs && wheel->isSticky == false )
		{
			// The share of the side grip in use at this slip angle, on the tire's own curve
			float lateralUse = tire->lateralPeakAngle > 0.0f
								   ? b3TireRise( b3MinFloat( b3AbsFloat( wheel->slipAngle ) / tire->lateralPeakAngle, 1.0f ),
												 tire->curveRounding )
								   : 0.0f;
			// The brake bias hands part of that side grip to the brake instead: at 0 the cornering
			// force keeps all it asks for, at 1 the brake is capped as in a straight line. Only on
			// wheels ahead of the center of mass: a front tire that gives up side grip to brake
			// runs the car wide, while a rear tire that does swings the tail out.
			bool ahead = b3Dot( b3Sub( def->position, localCenter ), v->chassis.forward ) > 0.0f;
			float reserved = ( 1.0f - ( ahead ? v->assists.absBrakeBias : 0.0f ) ) * lateralUse;
			float room = b3MaxFloat( sqrtf( 1.0f - reserved * reserved ), 0.3f );
			float limit = room * ground * tire->longitudinalPeakFriction * load * def->radius;

			// A wheel past its peak slip needs only the sliding torque to stay locked, which is less
			// than the cap above. Release it to half the sliding torque until it grips again.
			float rollSign = vLong < 0.0f ? -1.0f : 1.0f;
			if ( -rollSign * wheel->slipRatio > tire->longitudinalPeakSlip )
			{
				limit = b3MinFloat( limit, 0.5f * peakX * load * def->radius );
			}

			limit = b3MaxFloat( limit - rolling, 0.0f );
			float applied = b3MinFloat( serviceTorque, limit );
			if ( applied < serviceTorque )
			{
				v->absActive = true;
			}
			brakeTorque -= serviceTorque - applied;
			absRoom[i] = limit - applied;
		}

		brakeTorque += rolling;
		wheel->brakeTorque = brakeTorque;
		frictionY[i] = muY;
		gripX[i] = peakX;
		gripY[i] = peakY;
		peakTorque[i] = ground * tire->longitudinalPeakFriction * load * def->radius;

		// On wheels behind the center of mass, traction control leaves room on the friction ellipse
		// for the cornering force the tire carried last step, so full throttle mid corner does not
		// spin the car. Extra drive on the front wheels only widens the line, so they keep the full
		// peak. At least 30% of the peak is always allowed so the car can pull out of a corner.
		lateralRoom[i] = 1.0f;
		if ( b3Dot( b3Sub( def->position, localCenter ), v->chassis.forward ) < 0.0f )
		{
			float lateralCapacity = peakY * load;
			float lateralUse =
				lateralCapacity > 0.0f ? b3MinFloat( b3AbsFloat( wheel->lateralForce ) / lateralCapacity, 1.0f ) : 0.0f;
			lateralRoom[i] = b3MaxFloat( sqrtf( 1.0f - lateralUse * lateralUse ), 0.3f );
		}
		tractionTorque[i] = lateralRoom[i] * peakTorque[i];

		// Past the peak slip the tire only transmits the sliding grip, which is less than the peak
		// torque above, so a wheel that already broke loose (for example from the load moving off it
		// faster than last step's load shows) would keep spinning. Cut its drive until it grips again.
		float driveSign = v->gear < 0 ? -1.0f : 1.0f;
		if ( driveSign * wheel->slipRatio > tire->longitudinalPeakSlip )
		{
			tractionTorque[i] = b3MinFloat( tractionTorque[i], 0.5f * peakX * load * def->radius );
		}
	}

	// Launch control: a slip controller on the driven wheels from a standstill. Traction control
	// caps the drive torque at the tires' peak torque as last step's load gives it, so from rest,
	// as the weight moves back, the tires run below their peak; without traction
	// control nothing stops them spinning up. Launch control sets each driven wheel's cap from its
	// slip every step instead: above the peak torque while the tire slips less than its target,
	// below it while it slips more, so the tire settles just under its peak slip. Like traction
	// control it leaves the rear tires room for the cornering force they carry.
	float launchTorque[B3_MAX_VEHICLE_WHEELS] = { 0 };
	bool launching = false;

	// The driver's own input, not the throttle after the gearbox, which cuts it during a shift. A
	// finished launch stays spent until the driver lifts, so a car still held below the arming
	// speed (on a steep slope, against a wall) does not start a new one every step.
	bool lifted = input->forward <= 0.0f;
	if ( v->assists.launchControl == false || lifted || v->gear <= 0 )
	{
		v->isLaunching = false;
		v->launchSpent = false;
	}
	else if ( v->isLaunching == false && v->launchSpent == false && b3AbsFloat( v->speed ) < B3_LAUNCH_SPEED )
	{
		v->isLaunching = true;
		v->launchTimer = 0.0f;
	}

	if ( v->isLaunching )
	{
		launching = true;
		for ( int i = 0; i < wheelCount; ++i )
		{
			const b3WheeledVehicleWheel* wheel = v->wheels + i;
			if ( shares[i] > 0.0f && wheel->hasContact )
			{
				float slip = wheel->slipRatio / wheel->def.tire.longitudinalPeakSlip;
				float scale = b3MaxFloat( 1.0f + B3_LAUNCH_GAIN * ( B3_LAUNCH_TARGET - slip ), 0.0f );
				tractionTorque[i] = b3MinFloat( scale, B3_LAUNCH_WHEEL_SCALE ) * lateralRoom[i] * peakTorque[i];
				launchTorque[i] = b3MinFloat( scale, B3_LAUNCH_ENGINE_SCALE ) * lateralRoom[i] * peakTorque[i];
			}
		}
	}

	bool limitTraction = v->assists.tractionControl || launching;

	// Implicit engine, clutch and driven wheel solve. The ground reaction from the previous step
	// stands in for the tire load so the engine feels the car's inertia.
	{
		const b3WheeledVehicleEngine* e = &v->engine;
		const b3WheeledVehicleTransmission* t = &v->transmission;
		float ratio = b3GetGearRatio( v );
		float h = dt;

		float A = 0.0f;
		float b = 0.0f;
		float gearSpeed = 0.0f;
		for ( int i = 0; i < wheelCount; ++i )
		{
			if ( shares[i] == 0.0f )
			{
				continue;
			}

			b3WheeledVehicleWheel* wheel = v->wheels + i;
			float g = shares[i] * ratio;
			float invI = 1.0f / wheel->def.inertia;
			float groundTorque = wheel->hasContact ? -wheel->longitudinalForce * wheel->def.radius : 0.0f;
			A += g * g * invI;
			b += g * ( wheel->omega + h * groundTorque * invI );
			gearSpeed += g * wheel->omega;
		}

		float idle = e->idleRpm * B3_RPM_TO_RADIANS;
		float clutch = 1.0f;
		if ( v->gear == 0 || v->shiftTimer > 0.0f || A == 0.0f )
		{
			clutch = 0.0f;
		}
		else if ( v->clutchTimer > 0.0f && t->clutchReleaseTime > 0.0f )
		{
			clutch = 1.0f - v->clutchTimer / t->clutchReleaseTime;
		}

		// Open the clutch when coasting below idle so the engine does not stall or creep
		if ( throttle == 0.0f && gearSpeed < idle )
		{
			clutch = 0.0f;
		}

		// Rev matched shift. With the clutch open the engine goes to the speed of the gear it is
		// going into, most of the way within the shift time. Then the throttle follows the clutch
		// back in, so the engine does not rev up against a clutch that is still slipping.
		if ( t->revMatch && v->gear != 0 && A > 0.0f )
		{
			if ( v->shiftTimer > 0.0f && t->shiftTime > 0.0f )
			{
				float target = b3ClampFloat( gearSpeed, idle, e->maxRpm * B3_RPM_TO_RADIANS );
				float rate = 4.0f * h / t->shiftTime;
				v->engineSpeed += ( target - v->engineSpeed ) * ( rate / ( 1.0f + rate ) );
			}
			else if ( v->clutchTimer > 0.0f && t->clutchReleaseTime > 0.0f )
			{
				throttle *= clutch;
			}
		}

		float k = t->clutchStrength * clutch;
		float rpm = v->engineSpeed * B3_RADIANS_TO_RPM;

		// Forced induction scales the torque curve. A supercharger also costs torque to drive.
		float fullBoost = 0.0f;
		for ( int i = 0; i < B3_MAX_VEHICLE_TURBO_STAGES; ++i )
		{
			fullBoost += v->turbo.stages[i].gain;
		}
		v->boost = b3UpdateTurbo( v, throttle, rpm, dt, fullBoost );
		float boostScale = 1.0f + v->boost;
		float parasiticTorque = fullBoost > 0.0f ? v->turbo.parasiticTorque * v->boost / fullBoost : 0.0f;

		// The pedal asks for a share of the fully boosted torque, as a multiple of the torque curve.
		// The boost that has built so far caps it. Without a turbo this is the throttle itself.
		float requestScale = b3MinFloat( throttle * ( 1.0f + fullBoost ), boostScale );
		float torqueScale = requestScale;

		// Traction control, and launch control while launching, lower the torque until no grounded
		// driven wheel gets more than its tire can transmit
		float clutchCap = FLT_MAX;
		if ( limitTraction && throttle > 0.0f && clutch > 0.0f )
		{
			float limit = FLT_MAX;
			for ( int i = 0; i < wheelCount; ++i )
			{
				float g = b3AbsFloat( shares[i] * ratio );
				if ( g > 0.0f && v->wheels[i].hasContact )
				{
					limit = b3MinFloat( limit, ( launching ? launchTorque[i] : tractionTorque[i] ) / g );
				}
			}

			// The clutch passes no more than the wheels can take, also with the engine on its limiter,
			// where the torque curve is zero and the engine's momentum is all there is to pass
			if ( launching == false )
			{
				clutchCap = limit;
			}

			float curve = b3EngineTorqueAt( e, rpm );
			if ( curve > 0.0f && limit < FLT_MAX )
			{
				// The engine may make the cap itself, as launch control expects
				float engineCap = limit;
				if ( launching == false && k > 0.0f )
				{
					// The engine's friction and the torque that spins it up come out before the clutch,
					// so with the cap on the engine torque alone the tires ran well under their grip,
					// most of all in first gear, where both are largest against the cap. Traction
					// control aims at what the clutch passes instead: the solve below is linear in the
					// engine torque, so this is the engine torque at which the clutch passes its
					// target share of the cap. Where the engine loses less than the margin, the cap
					// itself is the larger of the two and nothing changes.
					float lump = e->inertia + h * e->angularDamping;
					float det = ( lump + h * k ) * ( 1.0f + h * k * A ) - h * k * h * k * A;
					float target = B3_TRACTION_TARGET * limit;
					float needed = ( target * det / k + b * lump - e->inertia * v->engineSpeed ) / h;
					engineCap = b3MaxFloat( engineCap, needed + parasiticTorque );
				}

				// Launch control reports itself (isLaunching); this is traction control alone
				if ( launching == false && engineCap / curve < torqueScale )
				{
					v->tractionControlActive = true;
				}

				torqueScale = b3MinFloat( torqueScale, engineCap / curve );
			}
		}

		// Throttle plate opening against the boost there is, 0 to 1
		float engineThrottle = torqueScale / boostScale;

		// Launch control is done once the engine can no longer overpower the tires
		if ( launching )
		{
			bool heldBack = torqueScale < requestScale || v->shiftTimer > 0.0f;
			v->launchTimer = heldBack ? 0.0f : v->launchTimer + h;
			v->isLaunching = v->launchTimer < B3_LAUNCH_DONE_TIME;
			v->launchSpent = v->isLaunching == false;
		}

		float engineTorque = engineThrottle * boostScale * b3EngineTorqueAt( e, rpm ) - parasiticTorque;

		float rhs = e->inertia * v->engineSpeed + h * engineTorque;
		float a11 = e->inertia + h * k + h * e->angularDamping;
		float a12 = -h * k;
		float a21 = -h * k * A;
		float a22 = 1.0f + h * k * A;
		float det = a11 * a22 - a12 * a21;

		float engineSpeed = det > 0.0f ? ( rhs * a22 - a12 * b ) / det : v->engineSpeed;
		float wheelSpeed = det > 0.0f ? ( a11 * b - a21 * rhs ) / det : b;
		float clutchTorque = k * ( engineSpeed - wheelSpeed );

		// Below the floor the clutch slips. With throttle the floor rises toward a launch rpm, all the
		// way in first and reverse and less in a taller gear, by its ratio against first, so a start
		// in a high gear bogs just above idle instead of slipping the clutch at launch revs. Pulling
		// away in first or reverse it also rises with the road speed, so the revs climb as the car
		// moves and meet the wheels where the clutch locks, B3_CLUTCH_LOCK_RATIO times the launch rpm.
		float firstRatio = t->gearRatios[0] * t->finalDrive;
		float gearShare = 1.0f;
		if ( v->gear > 1 && firstRatio > 0.0f )
		{
			gearShare = b3ClampFloat( ratio / firstRatio, 0.0f, 1.0f );
		}
		float launch = idle + gearShare * 0.35f * ( e->maxRpm - e->idleRpm ) * B3_RPM_TO_RADIANS;
		float slipRise = 0.0f;
		if ( v->gear == 1 || v->gear == -1 )
		{
			// The pedal rather than the throttle after traction control, which would hold the revs
			// flat as it trims the torque. Traction control still caps what the clutch passes.
			slipRise = throttle * ( 1.0f - 1.0f / B3_CLUTCH_LOCK_RATIO ) * b3MaxFloat( gearSpeed, 0.0f );
		}
		float floorSpeed = b3LerpFloat( idle, launch, engineThrottle ) + slipRise;
		if ( engineSpeed < floorSpeed )
		{
			// The engine spins up to the floor as fast as its torque at its current rpm turns its
			// inertia, from where it was last step, rather than jumping there. The idle floor holds
			// at once.
			float revTorque = engineThrottle * boostScale * b3EngineTorqueAt( e, rpm ) - parasiticTorque;
			float rise = h * b3MaxFloat( revTorque, 0.0f ) / e->inertia;
			floorSpeed = b3MinFloat( floorSpeed, v->engineSpeed + rise );
			floorSpeed = b3MaxFloat( floorSpeed, idle );
		}

		if ( engineSpeed < floorSpeed )
		{
			// The clutch passes what the engine makes at the floor. It still does while the engine
			// spins up: the energy to spin the engine up is small next to what a launch puts into
			// the car, and leaving it out keeps the launch as quick as the jump made it.
			float available = engineThrottle * boostScale * b3EngineTorqueAt( e, floorSpeed * B3_RADIANS_TO_RPM );
			available = b3MaxFloat( available - parasiticTorque, 0.0f );

			engineSpeed = floorSpeed;
			wheelSpeed = ( b + h * k * A * floorSpeed ) / ( 1.0f + h * k * A );
			clutchTorque = k * ( floorSpeed - wheelSpeed );
			clutchTorque = b3MinFloat( clutchTorque, available );
		}

		// The clutch slips at the traction control cap: below the floor it would pass all the engine
		// makes there, and an engine still above the wheels after a shift would pass its own momentum
		if ( clutchTorque > clutchCap )
		{
			clutchTorque = clutchCap;
			engineSpeed = ( e->inertia * v->engineSpeed + h * ( engineTorque - clutchTorque ) ) /
						  ( e->inertia + h * e->angularDamping );
			engineSpeed = b3MaxFloat( engineSpeed, floorSpeed );
		}

		// ABS caps engine braking at the room the service brake left each grounded driven wheel.
		// The clutch slips at the cap, so the engine only feels the torque the wheels take.
		if ( clutchTorque < 0.0f )
		{
			float limit = FLT_MAX;
			for ( int i = 0; i < wheelCount; ++i )
			{
				float g = b3AbsFloat( shares[i] * ratio );
				if ( g > 0.0f && v->wheels[i].hasContact )
				{
					limit = b3MinFloat( limit, absRoom[i] / g );
				}
			}

			if ( limit < -clutchTorque )
			{
				clutchTorque = -limit;
				engineSpeed = ( e->inertia * v->engineSpeed + h * ( engineTorque - clutchTorque ) ) /
							  ( e->inertia + h * e->angularDamping );
				engineSpeed = b3MaxFloat( engineSpeed, floorSpeed );
			}
		}

		engineSpeed = b3MinFloat( engineSpeed, 1.05f * e->maxRpm * B3_RPM_TO_RADIANS );
		v->engineSpeed = b3IsValidFloat( engineSpeed ) ? engineSpeed : idle;
		if ( b3IsValidFloat( clutchTorque ) == false )
		{
			clutchTorque = 0.0f;
		}

		float torques[B3_MAX_VEHICLE_WHEELS] = { 0 };
		for ( int i = 0; i < wheelCount; ++i )
		{
			torques[i] = shares[i] * ratio * clutchTorque;
		}

		// Clutch type limited slip, after the engine solve: it only moves torque across an axle
		b3LockDifferentials( v, torques, clutchTorque > 0.0f, h );

		for ( int i = 0; i < wheelCount; ++i )
		{
			b3WheeledVehicleWheel* wheel = v->wheels + i;
			float torque = torques[i];

			// Drive torque has the sign of the gear ratio, so this also caps reverse. Engine braking
			// has the opposite sign and was capped by ABS above.
			if ( limitTraction && wheel->hasContact && torque * ratio > 0.0f )
			{
				if ( launching == false && b3AbsFloat( torque ) > tractionTorque[i] )
				{
					v->tractionControlActive = true;
				}

				torque = b3MinFloat( b3AbsFloat( torque ), tractionTorque[i] ) * ( ratio > 0.0f ? 1.0f : -1.0f );
			}
			wheel->driveTorque = torque;
		}
	}

	// Write the wheel joints, retargeting them when the ground body changes
	// The raw gravity, since b3GravityLength falls back to 9.81 and the bump stop is uncapped in zero gravity
	float bumpStopGravity = b3Length( world->gravity );
	for ( int i = 0; i < wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		const b3WheeledVehicleWheelDef* def = &wheel->def;
		const b3WheeledVehicleSuspension* s = &def->suspension;
		b3WheelFrame* frame = frames + i;

		// Wheel spin damping, implicit
		wheel->omega /= 1.0f + dt * def->angularDamping / def->inertia;

		b3WheeledVehicleWheelJoint carry = { 0 };
		bool valid = B3_IS_NON_NULL( wheel->jointId );
		if ( valid && B3_ID_EQUALS( wheel->groundBodyId, frame->groundBodyId ) == false )
		{
			b3Joint* joint = b3GetJointFullId( world, wheel->jointId );
			carry = b3GetJointSim( world, joint )->wheeledVehicleWheelJoint;
			b3DestroyJointInternal( world, joint, false );
			valid = false;
		}

		if ( valid == false )
		{
			wheel->jointId = b3CreateWheeledVehicleWheelJointInternal( world, v->chassisId, frame->groundBodyId );
			wheel->groundBodyId = frame->groundBodyId;
		}

		b3Joint* joint = b3GetJointFullId( world, wheel->jointId );
		b3JointSim* base = b3GetJointSim( world, joint );
		b3WheeledVehicleWheelJoint* sim = &base->wheeledVehicleWheelJoint;
		if ( valid == false )
		{
			sim->springImpulse = carry.springImpulse;
			sim->bumpImpulse = carry.bumpImpulse;
		}

		sim->omega = wheel->omega;
		sim->radius = def->radius;
		sim->invInertia = 1.0f / def->inertia;
		sim->driveTorque = wheel->driveTorque;
		sim->brakeTorque = wheel->brakeTorque;
		sim->hasContact = wheel->hasContact;

		if ( wheel->hasContact == false )
		{
			wheel->bumpApproach = 0.0f;
			sim->bumpRebound = 0.0f;
			sim->springImpulse = 0.0f;
			sim->bumpImpulse = 0.0f;
			sim->lateralImpulse = 0.0f;
			sim->lateralFriction = 0.0f;
			sim->longitudinalGrip = 0.0f;
			sim->lateralGrip = 0.0f;
			continue;
		}

		base->localFrameA.p = b3Body_GetLocalPoint( v->chassisId, wheel->contactPoint );
		base->localFrameB.p = b3Body_GetLocalPoint( frame->groundBodyId, wheel->contactPoint );

		// The spring and the bump stop push along the ground normal, leaned no further than
		// B3_SUSPENSION_MAX_TILT from the strut. On a kerb face or the edge of a step the wheel
		// cast meets the ground at up to 45 degrees, and along that normal the spring and the bump
		// stop shoved the bottom of the car sideways at ground level, which tripped it over the
		// kerb. Flat ground and slopes the car stands on are well inside the limit and keep their
		// normal, so a chassis that pitches at speed gets no push along the road from its springs.
		b3Vec3 axis = b3SuspensionAxis( wheel->contactNormal, up );
		float cosAngle = b3MaxFloat( b3Dot( axis, up ), 0.1f );
		float springTarget = s->maxLength + s->preload;
		float stiffness = wheel->stiffness;
		float springC = ( wheel->suspensionLength - springTarget ) * cosAngle;
		if ( stiffness > 0.0f )
		{
			springC -= antiRollForce[i] / stiffness;
		}

		sim->normal = axis;
		sim->forward = frame->forward;
		sim->lateral = frame->lateral;
		sim->rollOffset = frame->rollOffset;
		sim->springC = springC;
		sim->bumpC = ( wheel->suspensionLength - s->minLength ) * cosAngle;
		sim->maxBumpForce = bumpStopGravity > 0.0f ? B3_BUMP_STOP_MAX_LOAD * wheel->sprungMass * bumpStopGravity : FLT_MAX;

		// Bump stop restitution: remember the fastest the chassis closed on the stop while the stop is
		// engaged (it will be this step, or it pushed last step), and have the stop push the chassis
		// back out at a share of that speed. The memory clears once the suspension is off the stop.
		sim->bumpRebound = 0.0f;
		if ( s->enableBumpStop && s->bumpStopRestitution > 0.0f )
		{
			b3Vec3 vc = b3Body_GetWorldPointVelocity( v->chassisId, wheel->contactPoint );
			if ( B3_ID_EQUALS( frame->groundBodyId, anchorId ) == false )
			{
				vc = b3Sub( vc, b3Body_GetWorldPointVelocity( frame->groundBodyId, wheel->contactPoint ) );
			}

			float closing = -b3Dot( vc, axis );
			bool engaged = sim->bumpImpulse > 0.0f || sim->bumpC - closing * dt < 0.0f;
			wheel->bumpApproach = engaged ? b3MaxFloat( wheel->bumpApproach, closing ) : 0.0f;
			sim->bumpRebound = wheel->bumpApproach > B3_BUMP_STOP_BOUNCE_SPEED ? s->bumpStopRestitution * wheel->bumpApproach : 0.0f;
		}
		else
		{
			wheel->bumpApproach = 0.0f;
		}
		sim->stiffness = stiffness;
		sim->compressionDamping = wheel->compressionDamping;
		sim->reboundDamping = wheel->reboundDamping;
		sim->lateralFriction = frictionY[i];
		sim->longitudinalGrip = gripX[i];
		sim->lateralGrip = gripY[i];
		sim->enableBumpStop = s->enableBumpStop;
	}

	// Visual spin
	for ( int i = 0; i < wheelCount; ++i )
	{
		b3WheeledVehicleWheel* wheel = v->wheels + i;
		float angle = wheel->rotationAngle + wheel->omega * dt;
		if ( angle > B3_PI || angle < -B3_PI )
		{
			angle = b3UnwindAngle( angle );
		}
		wheel->rotationAngle = angle;
	}

	const b3WheeledVehicleAssists* assists = &v->assists;

	// Aerodynamics
	{
		float speed = b3Length( linearVelocity );
		b3Vec3 force = b3MulSV( -assists->drag * speed, linearVelocity );
		force = b3MulAdd( force, -assists->downforce * v->speed * v->speed, up );
		if ( b3LengthSquared( force ) > 0.0f )
		{
			b3Body_ApplyForceToCenter( v->chassisId, force, false );
		}
	}

	// Angular assists modify the chassis angular velocity directly
	b3Vec3 w = angularVelocity;
	bool modified = false;

	if ( contactCount == 0 && assists->airControl > 0.0f )
	{
		b3Vec3 accel = b3MulSV( input->forward, left );
		if ( handbrake > 0.5f )
		{
			accel = b3MulAdd( accel, input->steer, forward );
		}
		else
		{
			accel = b3MulAdd( accel, -input->steer, up );
		}
		w = b3MulAdd( w, dt * assists->airControl, accel );
		w = b3MulSV( 1.0f / ( 1.0f + dt * assists->airAngularDamping ), w );
		modified = true;
	}

	// Yaw damping: the yaw rate is pulled toward the one the car has had lately. The reference
	// follows the yaw rate first, so a steady turn reads no difference and gets no torque. Both
	// steps are implicit: neither overshoots at any step length or strength. The handbrake is
	// pulled to turn the car, so it takes the damping away and the reference goes with the car.
	{
		float yawRate = b3Dot( w, up );
		if ( assists->yawDamping > 0.0f && contactCount > 0 )
		{
			float free = b3ClampFloat( handbrake, 0.0f, 1.0f );
			float follow = b3MaxFloat( dt / ( assists->yawDampingTime + dt ), free );
			v->yawReference += ( yawRate - v->yawReference ) * follow;
			float k = assists->yawDamping * dt * ( 1.0f - free );
			w = b3MulAdd( w, -( k / ( 1.0f + k ) ) * ( yawRate - v->yawReference ), up );
			modified = true;
		}
		else
		{
			// Off or in the air: nothing to resist when it comes back
			v->yawReference = yawRate;
		}
	}

	// Yaw acceleration limit. It holds the car to a target yaw rate that moves toward the one the
	// car has by at most the limit times the step: the target only clips, so a rotation that is
	// already there is kept, which is what lets a swing carry on. The tires change the yaw rate
	// during the world step, after this runs, so the rate set here is the target less what the
	// last step's tires added over the limit (the rate read now less the one this left), taken
	// to be what the next step's will add. The rate read from step to step then moves by the
	// limit, but for a step at the start of a sudden change, which the next step pays back. A
	// change faster than tires can make (B3_YAW_LIMIT_TIRE_ACCEL) is a hit: the part over that is
	// let through. Below the full speed the limit grows with the square of the speed's shortfall.
	// In the air the target follows the car, and so it does while the handbrake is pulled: the
	// handbrake is pulled to turn the car, as with yaw damping.
	{
		float read = b3Dot( angularVelocity, up );
		if ( assists->yawAccelerationLimit > 0.0f && contactCount > 0 && handbrake <= 0.0f )
		{
			float speed = b3MaxFloat( b3AbsFloat( v->speed ), 0.01f );
			float shortfall = assists->yawAccelerationLimitSpeed / speed;
			float limit = assists->yawAccelerationLimit * b3MaxFloat( shortfall * shortfall, 1.0f );
			float step = limit * dt;
			float tireStep = B3_YAW_LIMIT_TIRE_ACCEL * dt;

			// The target, with any hit passed through to it
			float moved = read - v->yawLimitTarget;
			float hit = moved - b3ClampFloat( moved, -tireStep, tireStep );
			float target = v->yawLimitTarget + hit + b3ClampFloat( moved - hit, -step, step );

			// What the tires will add next step over the limit, judged from the last step
			float added = b3ClampFloat( read - v->yawLimitRate, -tireStep, tireStep );
			float excess = added - b3ClampFloat( added, -step, step );

			float shift = target - excess - read;
			if ( shift != 0.0f )
			{
				w = b3MulAdd( w, shift, up );
				modified = true;
			}
			v->yawLimitTarget = target;
		}
		else
		{
			v->yawLimitTarget = read;
		}
		v->yawLimitRate = b3Dot( w, up );
	}

	// Stuck: on the side or roof and nearly stopped
	float uprightness = b3Dot( up, worldUp );
	if ( uprightness < 0.3f && b3Length( linearVelocity ) < 1.0f )
	{
		v->stuckTimer += dt;
	}
	else
	{
		v->stuckTimer = 0.0f;
	}
	v->stuck = v->stuckTimer > 2.0f;

	if ( assists->selfRighting > 0.0f )
	{
		b3Vec3 u = b3MulSub( worldUp, b3Dot( worldUp, forward ), forward );
		if ( b3LengthSquared( u ) > 0.01f )
		{
			u = b3Normalize( u );
			float roll = b3Atan2( b3Dot( b3Cross( up, u ), forward ), b3Dot( up, u ) );

			// Near the roof the sign of the roll is noise: on a level roof atan2 returns +pi and -pi on
			// alternate steps and the righting torque cancels itself. Pick a side on entering that
			// band, the one the car leans or rolls toward, and hold it until the car leaves it.
			if ( b3AbsFloat( roll ) > B3_PI - 0.3f )
			{
				if ( v->rightingSide == 0.0f )
				{
					float rate = b3Dot( w, forward );
					float lean = b3AbsFloat( rate ) > 0.05f ? rate : roll;
					v->rightingSide = lean < 0.0f ? -1.0f : 1.0f;
				}
				roll = v->rightingSide * b3AbsFloat( roll );
			}
			else
			{
				v->rightingSide = 0.0f;
			}
			bool partial = 0 < contactCount && contactCount < wheelCount && b3AbsFloat( roll ) > 0.3f;
			// Once started, the righting holds while the car is still over: lifting the body off its
			// roof moves it faster than the stuck speed, which would reset the timer mid roll and
			// drop the car back onto its roof
			bool flipped = ( v->stuckTimer > 0.5f || v->righting ) && uprightness < 0.3f;
			v->righting = flipped;
			if ( partial || flipped )
			{
				float stiffness = flipped ? 3.0f * assists->selfRighting : assists->selfRighting;
				float rollRate = b3Dot( w, forward );
				float accel = stiffness * roll - 2.0f * sqrtf( stiffness ) * rollRate;
				w = b3MulAdd( w, dt * accel, forward );
				modified = true;
			}
		}
	}

	if ( assists->maxTiltAngle > 0.0f && uprightness < b3ComputeCosSin( assists->maxTiltAngle ).cosine )
	{
		b3Vec3 axis = b3Cross( up, worldUp );
		if ( b3LengthSquared( axis ) > 1e-6f )
		{
			axis = b3Normalize( axis );
			float rate = b3Dot( w, axis );
			if ( rate < 0.0f )
			{
				w = b3MulSub( w, rate, axis );
				modified = true;
			}
		}
	}

	if ( modified && b3IsValidVec3( w ) )
	{
		b3Body_SetAngularVelocity( v->chassisId, w );
	}

	// Keep the chassis awake while the car is doing anything
	bool spinning = false;
	for ( int i = 0; i < wheelCount; ++i )
	{
		if ( b3AbsFloat( v->wheels[i].omega ) > 0.1745f )
		{
			spinning = true;
		}
	}

	bool revving = v->engineSpeed > 1.05f * v->engine.idleRpm * B3_RPM_TO_RADIANS;
	// A turbo still spinning down after a lift also counts, so the car never sleeps on stale spool
	bool spooled = v->boost > 0.01f;
	for ( int i = 0; i < B3_MAX_VEHICLE_TURBO_STAGES; ++i )
	{
		spooled = spooled || v->turboSpool[i] > 0.01f;
	}

	if ( hasInput || spinning || revving || v->shiftTimer > 0.0f || spooled )
	{
		body = b3GetBodyFullId( world, v->chassisId );
		body->sleepTime = 0.0f;
	}
}

void b3UpdateWheeledVehiclesPreStep( b3World* world, float timeStep )
{
	if ( world->vehicles.count == 0 || timeStep <= 0.0f )
	{
		return;
	}

	for ( int i = 0; i < world->vehicles.count; ++i )
	{
		b3WheeledVehicle* v = world->vehicles.data + i;
		if ( v->id == B3_NULL_INDEX || v->generation == 0 )
		{
			continue;
		}

		b3UpdateWheeledVehicle( world, v, timeStep );
	}
}
