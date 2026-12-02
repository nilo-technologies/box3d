// SPDX-FileCopyrightText: 2026 Nilo Technologies
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "box3d/box3d.h"
#include "box3d/math_functions.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define VEHICLE_DT ( 1.0f / 60.0f )
#define VEHICLE_SUBSTEPS 4
#define KMH ( 1.0f / 3.6f )

static b3WorldId CreateWheeledVehicleWorld( int workerCount )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = (b3Vec3){ 0.0f, -9.81f, 0.0f };
	worldDef.workerCount = workerCount;
	return b3CreateWorld( &worldDef );
}

static b3BodyId CreateGroundBox( b3WorldId worldId, b3Pos position, b3Quat rotation, b3Vec3 halfExtents, float friction )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = position;
	bodyDef.rotation = rotation;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull box = b3MakeBoxHull( halfExtents.x, halfExtents.y, halfExtents.z );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = friction;
	b3CreateHullShape( bodyId, &shapeDef, &box.base );
	return bodyId;
}

static b3BodyId CreateFlatGround( b3WorldId worldId )
{
	return CreateGroundBox( worldId, (b3Pos){ 0.0f, -1.0f, 0.0f }, b3Quat_identity, (b3Vec3){ 2000.0f, 1.0f, 2000.0f },
							0.6f );
}

static b3BodyId CreateChassis( b3WorldId worldId, b3Pos position, b3Quat rotation )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = position;
	bodyDef.rotation = rotation;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull box = b3MakeBoxHull( 0.9f, 0.3f, 2.1f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape( bodyId, &shapeDef, &box.base );
	return bodyId;
}

static b3WheeledVehicleId CreateCar( b3WorldId worldId, b3Pos position, const b3WheeledVehicleDef* base )
{
	b3BodyId chassisId = CreateChassis( worldId, position, b3Quat_identity );
	b3WheeledVehicleDef def = base != NULL ? *base : b3DefaultWheeledVehicleDef();
	def.chassisId = chassisId;
	return b3CreateWheeledVehicle( worldId, &def );
}

static void Step( b3WorldId worldId, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		b3World_Step( worldId, VEHICLE_DT, VEHICLE_SUBSTEPS );
	}
}

static bool IsFiniteTransform( b3WorldTransform xf )
{
	return b3IsValidPosition( xf.p ) && b3IsValidQuat( xf.q );
}

static bool WheeledVehicleIsFinite( b3WheeledVehicleId wheeledVehicleId )
{
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	if ( IsFiniteTransform( b3Body_GetTransform( chassisId ) ) == false )
	{
		return false;
	}

	if ( b3IsValidVec3( b3Body_GetLinearVelocity( chassisId ) ) == false ||
		 b3IsValidVec3( b3Body_GetAngularVelocity( chassisId ) ) == false )
	{
		return false;
	}

	b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
	if ( b3IsValidFloat( state.engineRpm ) == false || b3IsValidFloat( state.speed ) == false )
	{
		return false;
	}

	int count = b3WheeledVehicle_GetWheelCount( wheeledVehicleId );
	for ( int i = 0; i < count; ++i )
	{
		b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, i );
		if ( b3IsValidFloat( ws.angularVelocity ) == false || b3IsValidFloat( ws.load ) == false ||
			 b3IsValidFloat( ws.slipRatio ) == false || b3IsValidFloat( ws.suspensionLength ) == false )
		{
			return false;
		}

		if ( IsFiniteTransform( b3WheeledVehicle_GetWheelTransform( wheeledVehicleId, i ) ) == false )
		{
			return false;
		}
	}

	return true;
}

static float GetRollAngle( b3BodyId chassisId )
{
	b3Quat q = b3Body_GetRotation( chassisId );
	b3Vec3 up = b3RotateVector( q, b3Vec3_axisY );
	b3Vec3 forward = b3RotateVector( q, b3Vec3_axisZ );
	b3Vec3 left = b3Cross( up, forward );
	return asinf( b3ClampFloat( -left.y, -1.0f, 1.0f ) );
}

// Drops the car and checks the resting suspension and the time it takes to settle
static int RideHeightTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 1.0f, 0.0f }, NULL );
	ENSURE( b3WheeledVehicle_IsValid( wheeledVehicleId ) );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );

	// Sprung masses sum to the chassis mass
	float total = 0.0f;
	for ( int i = 0; i < 4; ++i )
	{
		total += b3WheeledVehicle_GetSprungMass( wheeledVehicleId, i );
	}
	ENSURE_SMALL( total - 1300.0f, 1.0f );

	float settleTime = -1.0f;
	for ( int i = 0; i < 300; ++i )
	{
		Step( worldId, 1 );
		float vy = b3Body_GetLinearVelocity( chassisId ).y;
		if ( fabsf( vy ) > 0.02f )
		{
			settleTime = -1.0f;
		}
		else if ( settleTime < 0.0f )
		{
			settleTime = ( i + 1 ) * VEHICLE_DT;
		}
	}

	float height = (float)b3Body_GetPosition( chassisId ).y;
	printf( "    ride height %.3f, settle %.2f s\n", height, settleTime );

	ENSURE( settleTime > 0.0f && settleTime < 2.5f );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
	ENSURE( state.wheelsInContact == 4 );

	for ( int i = 0; i < 4; ++i )
	{
		b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, i );
		printf( "    wheel %d compression %.2f load %.0f\n", i, ws.compression, ws.load );
		ENSURE( ws.hasContact );
		ENSURE( 0.2f < ws.compression && ws.compression < 0.6f );
		ENSURE( ws.load > 2000.0f && ws.load < 5000.0f );
		ENSURE( fabsf( ws.angularVelocity ) < 0.1f );
	}

	b3Vec3 v = b3Body_GetLinearVelocity( chassisId );
	ENSURE( b3Length( v ) < 0.01f );

	b3DestroyWorld( worldId );
	return 0;
}

static float AccelerateTo( b3WorldId worldId, b3WheeledVehicleId wheeledVehicleId, float targetSpeed, float maxTime, int* maxGear,
						   bool* gearsInOrder )
{
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	int lastGear = b3WheeledVehicle_GetState( wheeledVehicleId ).gear;
	*gearsInOrder = true;
	float time = 0.0f;
	while ( time < maxTime )
	{
		Step( worldId, 1 );
		time += VEHICLE_DT;
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		if ( state.gear < lastGear )
		{
			*gearsInOrder = false;
		}
		if ( state.gear > lastGear + 1 )
		{
			*gearsInOrder = false;
		}
		lastGear = state.gear;
		*maxGear = state.gear > *maxGear ? state.gear : *maxGear;
		if ( state.speed >= targetSpeed )
		{
			return time;
		}
	}
	return -1.0f;
}

static int AccelerationTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	Step( worldId, 120 );

	int maxGear = 0;
	bool inOrder = true;
	float time = AccelerateTo( worldId, wheeledVehicleId, 100.0f * KMH, 30.0f, &maxGear, &inOrder );
	printf( "    0-100 km/h %.2f s, gear %d\n", time, maxGear );
	ENSURE( 4.0f < time && time < 11.0f );
	ENSURE( maxGear >= 3 );
	ENSURE( inOrder );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	// Keeps driving straight
	b3Vec3 p = b3ToVec3( b3Body_GetPosition( b3WheeledVehicle_GetChassisBody( wheeledVehicleId ) ) );
	ENSURE( fabsf( p.x ) < 1.0f );

	b3DestroyWorld( worldId );
	return 0;
}

// Pulling away at full throttle, the engine spins up to the launch rpm over a few steps rather
// than jumping there, and the revs climb with the road speed while the clutch slips instead of
// holding flat until it locks.
static int LaunchRevsTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );

	float idle = def.engine.idleRpm;
	float launch = idle + 0.35f * ( def.engine.maxRpm - def.engine.idleRpm );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).engineRpm < idle + 50.0f );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 1 );
	float firstStep = b3WheeledVehicle_GetState( wheeledVehicleId ).engineRpm;

	// The rpm at 0.4 s, once the engine has spun up, and at 0.8 s, both while the wheels in
	// first still turn slower than the engine, so the clutch slips
	Step( worldId, 23 );
	b3WheeledVehicleState early = b3WheeledVehicle_GetState( wheeledVehicleId );
	Step( worldId, 24 );
	b3WheeledVehicleState late = b3WheeledVehicle_GetState( wheeledVehicleId );
	b3WheeledVehicleWheelState wheel = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 2 );
	float wheelRpm = wheel.angularVelocity * def.transmission.gearRatios[0] * def.transmission.finalDrive * 60.0f /
					 ( 2.0f * B3_PI );

	printf( "    launch rpm %.0f: %.0f after one step, %.0f at 0.4 s (%.0f km/h), %.0f at 0.8 s (%.0f km/h, wheels at "
			"%.0f rpm)\n",
			launch, firstStep, early.engineRpm, early.speed / KMH, late.engineRpm, late.speed / KMH, wheelRpm );
	ENSURE( firstStep < idle + 0.5f * ( launch - idle ) );
	ENSURE( early.engineRpm > idle + 0.6f * ( launch - idle ) );
	ENSURE( late.gear == 1 && wheelRpm < late.engineRpm - 100.0f );
	ENSURE( late.engineRpm > early.engineRpm + 150.0f );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	b3DestroyWorld( worldId );
	return 0;
}

// A standing start held in top gear with the manual gearbox. The clutch slips just above idle, so
// the car bogs and creeps away rather than revving to the launch rpm.
static int HighGearStartTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.transmission.mode = b3_wheeledVehicleTransmissionManual;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );
	b3WheeledVehicle_SetGear( wheeledVehicleId, def.transmission.gearCount );
	Step( worldId, 30 );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	float maxRpm = 0.0f;
	for ( int i = 0; i < 120; ++i )
	{
		Step( worldId, 1 );
		maxRpm = b3MaxFloat( maxRpm, b3WheeledVehicle_GetState( wheeledVehicleId ).engineRpm );
	}

	b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
	float idle = def.engine.idleRpm;
	float launch = idle + 0.35f * ( def.engine.maxRpm - def.engine.idleRpm );
	printf( "    top gear start: at most %.0f rpm (launch rpm %.0f), %.1f km/h after 2 s\n", maxRpm, launch,
			state.speed / KMH );
	ENSURE( state.gear == def.transmission.gearCount );
	ENSURE( maxRpm < idle + 0.5f * ( launch - idle ) );
	ENSURE( state.speed > 1.0f * KMH );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	b3DestroyWorld( worldId );
	return 0;
}

// A full throttle launch from rest, with and without traction control. forward is 1 to launch
// forward and -1 to launch in reverse. Returns the largest driven wheel slip in that direction.
// Launch control is off so this measures traction control alone.
static float LaunchSlipWith( bool tractionControl, float forward, float loadSensitivity, float referenceLoad )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.tractionControl = tractionControl;
	def.assists.launchControl = false;
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		def.wheels[i].tire.loadSensitivity = loadSensitivity;
		def.wheels[i].tire.referenceLoad = referenceLoad;
	}
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = forward } );
	float maxSlip = 0.0f;
	for ( int i = 0; i < 120; ++i )
	{
		Step( worldId, 1 );
		for ( int j = 2; j < 4; ++j )
		{
			float sr = b3WheeledVehicle_GetWheelState( wheeledVehicleId, j ).slipRatio;
			maxSlip = b3MaxFloat( maxSlip, forward * sr );
		}
	}

	b3DestroyWorld( worldId );
	return maxSlip;
}

static float LaunchSlip( bool tractionControl, float forward )
{
	return LaunchSlipWith( tractionControl, forward, 0.0f, 0.0f );
}

// Full throttle at full lock from 70 km/h. Returns the largest chassis sideslip angle in degrees.
// Launch control is off so it cannot still be active when the corner starts.
static float PowerOversteer( bool tractionControl )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.tractionControl = tractionControl;
	def.assists.launchControl = false;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	int maxGear = 0;
	bool inOrder;
	float maxSideslip = -1.0f;
	if ( AccelerateTo( worldId, wheeledVehicleId, 70.0f * KMH, 30.0f, &maxGear, &inOrder ) > 0.0f )
	{
		maxSideslip = 0.0f;
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f, .steer = 1.0f } );
		for ( int i = 0; i < 240; ++i )
		{
			Step( worldId, 1 );
			b3Vec3 v = b3Body_GetLinearVelocity( chassisId );
			b3Vec3 forward = b3RotateVector( b3Body_GetRotation( chassisId ), b3Vec3_axisZ );
			float speed = sqrtf( v.x * v.x + v.z * v.z );
			if ( speed > 1.0f )
			{
				float sideslip = atan2f( forward.x * v.z - forward.z * v.x, forward.x * v.x + forward.z * v.z );
				maxSideslip = b3MaxFloat( maxSideslip, fabsf( sideslip ) * 180.0f / B3_PI );
			}
		}
	}

	b3DestroyWorld( worldId );
	return maxSideslip;
}

typedef struct TractionUse
{
	// Mean share of their peak drive force the driven tires carry
	float share;

	// Largest driven wheel slip ratio, either way
	float maxSlip;

	// Seconds from rest to 60 km/h
	float time60;

	int samples;
	bool finite;
} TractionUse;

// Full throttle from rest in first gear with traction control alone (launch control off).
// Measures the driven tires between 20 and 40 km/h, where the engine can overpower them and
// traction control sets the drive.
static TractionUse MeasureTractionUse( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.tractionControl = true;
	def.assists.launchControl = false;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );

	TractionUse result = { 0.0f, 0.0f, -1.0f, 0, false };
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	for ( int i = 0; i < 480; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		if ( result.time60 < 0.0f && state.speed >= 60.0f * KMH )
		{
			result.time60 = ( i + 1 ) * VEHICLE_DT;
		}

		if ( state.gear != 1 || state.speed < 20.0f * KMH || state.speed > 40.0f * KMH )
		{
			continue;
		}

		for ( int j = 2; j < 4; ++j )
		{
			b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, j );
			float peak = def.wheels[j].tire.longitudinalPeakFriction * ws.load;
			if ( ws.hasContact && peak > 0.0f )
			{
				result.share += ws.longitudinalForce / peak;
				result.samples += 1;
			}
			result.maxSlip = b3MaxFloat( result.maxSlip, fabsf( ws.slipRatio ) );
		}
	}

	if ( result.samples > 0 )
	{
		result.share /= (float)result.samples;
	}
	result.finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3DestroyWorld( worldId );
	return result;
}

static int TractionControlTest( void )
{
	float with = LaunchSlip( true, 1.0f );
	float without = LaunchSlip( false, 1.0f );
	printf( "    launch slip ratio %.2f with traction control, %.2f without\n", with, without );
	ENSURE( with < 0.15f );
	ENSURE( without > 1.0f );

	// Reverse drive torque is negative, the cap must still apply. Launching backward moves load off
	// the driven rear wheels faster than the cap sees it, so a wheel can break loose for a step
	// before traction control cuts its drive.
	float reverseWith = LaunchSlip( true, -1.0f );
	float reverseWithout = LaunchSlip( false, -1.0f );
	printf( "    reverse launch slip ratio %.2f with traction control, %.2f without\n", reverseWith, reverseWithout );
	ENSURE( reverseWith < 0.3f );
	ENSURE( reverseWithout > 1.0f );

	float cornerWith = PowerOversteer( true );
	float cornerWithout = PowerOversteer( false );
	printf( "    full throttle at full lock: sideslip %.1f deg with traction control, %.1f deg without\n", cornerWith,
			cornerWithout );
	ENSURE( cornerWith >= 0.0f && cornerWith < 15.0f );
	ENSURE( cornerWithout > 30.0f );

	// The engine makes up its own friction and spin-up, so they do not come out of the tires'
	// share: in first gear the driven tires carry about 92% of their peak (76% when the cap was on
	// the engine torque alone) and still do not slip, and the car reaches 60 km/h in about 3.0 s
	// (3.7 s before)
	TractionUse use = MeasureTractionUse();
	float peakSlip = b3DefaultWheeledVehicleDef().wheels[2].tire.longitudinalPeakSlip;
	printf( "    first gear, 20-40 km/h: the driven tires carry %.0f%% of their peak, slip ratio at most "
			"%.3f (peak %.2f), 0-60 km/h %.2f s\n",
			100.0f * use.share, use.maxSlip, peakSlip, use.time60 );
	ENSURE( use.finite && use.samples > 20 );
	ENSURE( use.share > 0.85f && use.share <= 1.0f );
	ENSURE( use.maxSlip < peakSlip );
	ENSURE( use.time60 > 0.0f && use.time60 < 3.3f );
	return 0;
}

typedef struct LaunchResult
{
	float maxSlip;
	float launchSlip;
	float time60;
	bool sawLaunching;
	bool endedWhileHeld;
	bool clearedOnLift;
	bool finite;
} LaunchResult;

// Full throttle from rest for 8 s, then a lift. Records the largest driven wheel slip ratio over
// the run and while launch control is active, the time to 60 km/h and what the launch control
// state did. Launch control hands back once the tires grip, so a gear change later on can still
// spin them for a moment when traction control is off.
static LaunchResult LaunchRun( bool launchControl, bool tractionControl )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.launchControl = launchControl;
	def.assists.tractionControl = tractionControl;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );

	LaunchResult result = { 0.0f, 0.0f, -1.0f, false, false, false, false };
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	for ( int i = 0; i < 480; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		for ( int j = 2; j < 4; ++j )
		{
			float slip = b3WheeledVehicle_GetWheelState( wheeledVehicleId, j ).slipRatio;
			result.maxSlip = b3MaxFloat( result.maxSlip, slip );
			if ( state.isLaunching )
			{
				result.launchSlip = b3MaxFloat( result.launchSlip, slip );
			}
		}

		result.sawLaunching = result.sawLaunching || state.isLaunching;
		result.endedWhileHeld = result.sawLaunching && state.isLaunching == false;
		if ( result.time60 < 0.0f && state.speed >= 60.0f * KMH )
		{
			result.time60 = ( i + 1 ) * VEHICLE_DT;
		}
	}

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ 0 } );
	Step( worldId, 1 );
	result.clearedOnLift = b3WheeledVehicle_GetState( wheeledVehicleId ).isLaunching == false;
	result.finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3DestroyWorld( worldId );
	return result;
}

// Launch control holds the driven tires near their peak slip from rest, with traction control on
// or off, and hands back once the tires grip
static int LaunchControlTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	ENSURE( def.assists.launchControl );
	float peakSlip = def.wheels[2].tire.longitudinalPeakSlip;

	LaunchResult with = LaunchRun( true, false );
	LaunchResult without = LaunchRun( false, false );
	printf( "    no traction control: launch slip %.2f with launch control, %.2f without (peak %.2f)\n", with.launchSlip,
			without.maxSlip, peakSlip );
	ENSURE( with.launchSlip < 2.0f * peakSlip );
	ENSURE( without.maxSlip > 1.0f );
	ENSURE( with.finite && without.finite );
	ENSURE( with.sawLaunching && with.endedWhileHeld && with.clearedOnLift );
	ENSURE( without.sawLaunching == false );

	// Traction control alone leaves grip unused on a launch; launch control is no slower
	LaunchResult both = LaunchRun( true, true );
	LaunchResult tractionOnly = LaunchRun( false, true );
	printf( "    0-60 km/h %.2f s with launch control, %.2f s with traction control alone\n", both.time60,
			tractionOnly.time60 );
	ENSURE( both.finite && tractionOnly.finite );
	ENSURE( both.time60 > 0.0f && tractionOnly.time60 > 0.0f );
	ENSURE( both.time60 <= tractionOnly.time60 );
	return 0;
}

// The slip ratio builds up over the relaxation length instead of jumping when the car pulls away,
// and at speed it settles at the plain ratio
static int SlipRelaxationTest( void )
{
	float early[2];
	float relaxations[2] = { 0.0f, 0.3f };
	for ( int k = 0; k < 2; ++k )
	{
		b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
		CreateFlatGround( worldId );
		b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
		def.assists.launchControl = false;
		def.assists.tractionControl = false;
		for ( int j = 0; j < def.wheelCount; ++j )
		{
			def.wheels[j].tire.longitudinalRelaxationLength = relaxations[k];
		}
		b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
		Step( worldId, 120 );

		// The largest driven slip over the first 0.1 s of full throttle, which leaves the engine time
		// to spin up to the launch rpm
		early[k] = 0.0f;
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
		for ( int i = 0; i < 6; ++i )
		{
			Step( worldId, 1 );
			for ( int j = 2; j < 4; ++j )
			{
				early[k] = b3MaxFloat( early[k], b3WheeledVehicle_GetWheelState( wheeledVehicleId, j ).slipRatio );
			}
		}

		// Cruise, then compare the reported slip with the plain ratio
		if ( k == 1 )
		{
			b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 0.3f } );
			Step( worldId, 420 );
			float speed = b3WheeledVehicle_GetState( wheeledVehicleId ).speed;
			b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 2 );
			float plain = ( ws.angularVelocity * def.wheels[2].radius - speed ) / speed;
			printf( "    at %.1f m/s: slip %.4f, plain ratio %.4f\n", speed, ws.slipRatio, plain );
			ENSURE( speed > 10.0f );
			ENSURE( fabsf( ws.slipRatio - plain ) < 0.02f );
		}

		ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );
		b3DestroyWorld( worldId );
	}

	printf( "    slip 0.1 s into a full throttle launch: %.2f instant, %.2f relaxed\n", early[0], early[1] );
	ENSURE( early[0] > 1.0f );
	ENSURE( early[1] < 0.5f * early[0] );
	return 0;
}

static float BrakingDistanceWith( bool abs, float loadSensitivity, float referenceLoad )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.abs = abs;
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		def.wheels[i].tire.loadSensitivity = loadSensitivity;
		def.wheels[i].tire.referenceLoad = referenceLoad;
	}
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	int maxGear = 0;
	bool inOrder;
	float time = AccelerateTo( worldId, wheeledVehicleId, 100.0f * KMH, 30.0f, &maxGear, &inOrder );
	if ( time < 0.0f )
	{
		b3DestroyWorld( worldId );
		return -1.0f;
	}

	b3Vec3 start = b3ToVec3( b3Body_GetPosition( chassisId ) );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );
	float elapsed = 0.0f;
	while ( b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 0.05f && elapsed < 20.0f )
	{
		Step( worldId, 1 );
		elapsed += VEHICLE_DT;
	}

	bool finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3Vec3 end = b3ToVec3( b3Body_GetPosition( chassisId ) );
	b3DestroyWorld( worldId );
	return finite ? b3Distance( start, end ) : -1.0f;
}

static float BrakingDistance( bool abs )
{
	return BrakingDistanceWith( abs, 0.0f, 0.0f );
}

static int BrakingTest( void )
{
	float plain = BrakingDistance( false );
	float abs = BrakingDistance( true );
	printf( "    100-0 km/h braking %.1f m, with abs %.1f m\n", plain, abs );
	// v^2 / (2 mu g) is 41 m on the sliding friction and 33 m on the peak friction
	ENSURE( 33.0f < plain && plain < 45.0f );
	ENSURE( 28.0f < abs && abs < plain );
	return 0;
}

// Full brake and full lock from 90 km/h for 1.5 s: the share of steps with a front wheel locked
// and the heading change
static float BrakeTurn( bool abs, float* heading )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.abs = abs;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	int maxGear = 0;
	bool inOrder;
	if ( AccelerateTo( worldId, wheeledVehicleId, 90.0f * KMH, 30.0f, &maxGear, &inOrder ) < 0.0f )
	{
		*heading = 0.0f;
		b3DestroyWorld( worldId );
		return -1.0f;
	}

	b3Vec3 forward = b3RotateVector( b3Body_GetRotation( chassisId ), b3Vec3_axisZ );
	float yaw0 = atan2f( forward.x, forward.z );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f, .steer = 1.0f } );
	int locked = 0;
	int steps = 90;
	for ( int i = 0; i < steps; ++i )
	{
		Step( worldId, 1 );
		for ( int j = 0; j < 2; ++j )
		{
			if ( b3WheeledVehicle_GetWheelState( wheeledVehicleId, j ).slipRatio < -0.5f )
			{
				locked += 1;
				break;
			}
		}
	}

	forward = b3RotateVector( b3Body_GetRotation( chassisId ), b3Vec3_axisZ );
	float turn = atan2f( forward.x, forward.z ) - yaw0;
	*heading = fabsf( atan2f( sinf( turn ), cosf( turn ) ) );
	bool finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3DestroyWorld( worldId );
	return finite ? (float)locked / steps : -1.0f;
}

// ABS leaves room for the cornering force, so braking at full lock keeps the front wheels rolling
// and the car turns. Without ABS the fronts lock and the car slides on.
static int BrakeTurnTest( void )
{
	float plainHeading, absHeading;
	float plain = BrakeTurn( false, &plainHeading );
	float abs = BrakeTurn( true, &absHeading );
	printf( "    brake at full lock: fronts locked %.0f%% of the time, turned %.0f deg; with abs %.0f%%, %.0f deg\n",
			100.0f * plain, plainHeading * B3_RAD_TO_DEG, 100.0f * abs, absHeading * B3_RAD_TO_DEG );
	ENSURE( plain > 0.5f );
	ENSURE( 0.0f <= abs && abs < 0.1f );
	ENSURE( absHeading > 1.2f * plainHeading );
	return 0;
}

static float TurnRadius( const b3WheeledVehicleDef* def, float steer, float speed, float* maxRoll );

typedef struct BrakeSteerResult
{
	// Ground speed lost (m/s), heading change (rad), share of the steps with a front wheel locked
	float speedLost;
	float heading;
	float locked;
	bool finite;
} BrakeSteerResult;

// Full brake from 90 km/h for a second and a half at the given steer input
static BrakeSteerResult BrakeSteer( const b3WheeledVehicleDef* def, float steer )
{
	BrakeSteerResult result = { 0 };
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	int maxGear = 0;
	bool inOrder;
	if ( AccelerateTo( worldId, wheeledVehicleId, 90.0f * KMH, 30.0f, &maxGear, &inOrder ) < 0.0f )
	{
		b3DestroyWorld( worldId );
		return result;
	}

	b3Vec3 forward = b3RotateVector( b3Body_GetRotation( chassisId ), b3Vec3_axisZ );
	float yaw0 = atan2f( forward.x, forward.z );
	b3Vec3 velocity = b3Body_GetLinearVelocity( chassisId );
	float speed0 = sqrtf( velocity.x * velocity.x + velocity.z * velocity.z );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f, .steer = steer } );
	int locked = 0;
	int steps = 90;
	for ( int i = 0; i < steps; ++i )
	{
		Step( worldId, 1 );
		for ( int j = 0; j < 2; ++j )
		{
			if ( b3WheeledVehicle_GetWheelState( wheeledVehicleId, j ).slipRatio < -0.5f )
			{
				locked += 1;
				break;
			}
		}
	}

	forward = b3RotateVector( b3Body_GetRotation( chassisId ), b3Vec3_axisZ );
	float turn = atan2f( forward.x, forward.z ) - yaw0;
	velocity = b3Body_GetLinearVelocity( chassisId );
	result.heading = fabsf( atan2f( sinf( turn ), cosf( turn ) ) );
	result.speedLost = speed0 - sqrtf( velocity.x * velocity.x + velocity.z * velocity.z );
	result.locked = (float)locked / steps;
	result.finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3DestroyWorld( worldId );
	return result;
}

// The ABS brake bias trades steering under braking for stopping: with all the side grip kept free
// the car turns the most and slows the least. With some of it handed to the brake the car slows at
// least as hard as without ABS, turns less than at bias 0, and the fronts still do not lock.
static int AbsBrakeBiasTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.abs = true;
	BrakeSteerResult none = BrakeSteer( &def, 1.0f );
	def.assists.absBrakeBias = 0.2f;
	BrakeSteerResult some = BrakeSteer( &def, 1.0f );
	def.assists.absBrakeBias = 1.0f;
	BrakeSteerResult all = BrakeSteer( &def, 1.0f );
	def.assists.abs = false;
	BrakeSteerResult plain = BrakeSteer( &def, 1.0f );
	printf( "    brake at full lock for 1.5 s, speed lost and turn: bias 0 %.1f m/s %.0f deg, 0.2 %.1f m/s %.0f deg (locked %.0f%%), 1 %.1f m/s "
			"%.0f deg (locked %.0f%%), no abs %.1f m/s %.0f deg\n",
			none.speedLost, none.heading * B3_RAD_TO_DEG, some.speedLost, some.heading * B3_RAD_TO_DEG, 100.0f * some.locked, all.speedLost,
			all.heading * B3_RAD_TO_DEG, 100.0f * all.locked, plain.speedLost, plain.heading * B3_RAD_TO_DEG );
	ENSURE( none.finite && some.finite && all.finite && plain.finite );
	ENSURE( some.speedLost > 1.1f * none.speedLost );
	ENSURE( some.speedLost > 0.95f * plain.speedLost );
	ENSURE( some.heading < none.heading );
	ENSURE( some.locked < 0.1f );
	ENSURE( all.speedLost > 1.1f * none.speedLost );
	ENSURE( all.locked < 0.1f );

	// In a straight line the bias changes nothing: there is no cornering force to give up
	def.assists.abs = true;
	def.assists.absBrakeBias = 0.0f;
	BrakeSteerResult straight = BrakeSteer( &def, 0.0f );
	def.assists.absBrakeBias = 1.0f;
	BrakeSteerResult straightAll = BrakeSteer( &def, 0.0f );
	ENSURE( fabsf( straightAll.speedLost - straight.speedLost ) < 0.01f * straight.speedLost );
	return 0;
}

// The brake and steer grip gives every tire more grip while braking into a corner, and nothing
// while braking in a straight line or cornering off the brake
static int BrakeSteerGripTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.abs = true;
	BrakeSteerResult off = BrakeSteer( &def, 1.0f );
	BrakeSteerResult offStraight = BrakeSteer( &def, 0.0f );
	def.assists.brakeSteerGrip = 0.2f;
	BrakeSteerResult on = BrakeSteer( &def, 1.0f );
	BrakeSteerResult onStraight = BrakeSteer( &def, 0.0f );
	printf( "    brake at full lock for 1.5 s: %.1f m/s lost and %.0f deg, with 20%% brake and steer grip %.1f m/s and %.0f deg; straight %.2f "
			"against %.2f m/s\n",
			off.speedLost, off.heading * B3_RAD_TO_DEG, on.speedLost, on.heading * B3_RAD_TO_DEG, offStraight.speedLost, onStraight.speedLost );
	ENSURE( off.finite && on.finite );
	ENSURE( on.speedLost > off.speedLost );
	ENSURE( on.heading > off.heading );
	ENSURE( on.locked < 0.1f );
	ENSURE( fabsf( onStraight.speedLost - offStraight.speedLost ) < 0.01f * offStraight.speedLost );

	// Cornering off the brake is unchanged
	float roll;
	def.assists.brakeSteerGrip = 0.0f;
	float radius = TurnRadius( &def, 0.5f, 15.0f, &roll );
	def.assists.brakeSteerGrip = 0.2f;
	float radiusOn = TurnRadius( &def, 0.5f, 15.0f, &roll );
	ENSURE( fabsf( radiusOn - radius ) < 0.01f * radius );
	return 0;
}

// A held brake that doubles as reverse keeps braking until the car has stopped. It used to let go
// at the switch speed, and with a slow gearbox the car rolled on while reverse was being selected.
static int DirectionStopTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.transmission.shiftTime = 0.5f;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 180 );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 5.0f );

	// Steps spent rolling forward with neither the brake nor a gear to drive against
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );
	int coasting = 0;
	float minSpeed = FLT_MAX;
	for ( int i = 0; i < 600; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		minSpeed = b3MinFloat( minSpeed, state.speed );
		if ( state.speed > 0.2f && state.brake == 0.0f )
		{
			coasting += 1;
		}
	}

	printf( "    held brake with a 0.5 s shift: %d steps rolling forward off the brake, then reversed to %.1f m/s\n", coasting, minSpeed );
	ENSURE( coasting <= 1 );
	ENSURE( minSpeed < -2.0f );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static float TurnRadius( const b3WheeledVehicleDef* def, float steer, float speed, float* maxRoll )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	// Simple speed controller
	float radius = -1.0f;
	*maxRoll = 0.0f;
	for ( int i = 0; i < 900; ++i )
	{
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		float forward = b3ClampFloat( 0.5f * ( speed - state.speed ), -1.0f, 1.0f );
		bool turning = i > 240;
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = forward, .steer = turning ? steer : 0.0f } );
		Step( worldId, 1 );

		if ( i > 600 )
		{
			b3Vec3 v = b3Body_GetLinearVelocity( chassisId );
			b3Vec3 w = b3Body_GetAngularVelocity( chassisId );
			float vh = sqrtf( v.x * v.x + v.z * v.z );
			radius = fabsf( w.y ) > 1e-3f ? vh / fabsf( w.y ) : FLT_MAX;
			float roll = fabsf( GetRollAngle( chassisId ) );
			*maxRoll = b3MaxFloat( *maxRoll, roll );
		}
	}

	if ( WheeledVehicleIsFinite( wheeledVehicleId ) == false )
	{
		radius = -1.0f;
	}

	b3DestroyWorld( worldId );
	return radius;
}

static int TurningTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	float roll;
	float radius = TurnRadius( &def, 1.0f, 5.0f, &roll );
	printf( "    turning radius at 5 m/s full lock %.2f m\n", radius );

	// Geometric radius is about wheelbase / tan(steer)
	ENSURE( 3.5f < radius && radius < 9.0f );

	float fastRadius = TurnRadius( &def, 0.5f, 15.0f, &roll );
	printf( "    turning radius at 15 m/s half lock %.2f m\n", fastRadius );
	// Grip limited: the lateral acceleration stays below the peak friction
	float lateralAcceleration = 15.0f * 15.0f / fastRadius;
	ENSURE( 15.0f < fastRadius && fastRadius < 60.0f );
	ENSURE( lateralAcceleration < 1.15f * 9.81f );
	return 0;
}

// Steer angle after holding an input for a second in a car sliding sideways at 25 m/s with the tail
// out to the right by `slide` radians, so the car travels to the left of where it points (a positive
// slide, which positive steer angles, to the left, steer into)
static float SlideSteerAngle( float counterSteerLock, float steer, float slide )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.steering.counterSteerLock = counterSteerLock;
	def.assists.counterSteer = 0.0f;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	// The car faces +z with +x to its left
	float angle = 0.0f;
	for ( int i = 0; i < 60; ++i )
	{
		b3Body_SetLinearVelocity( chassisId, (b3Vec3){ 25.0f * sinf( slide ), 0.0f, 25.0f * cosf( slide ) } );
		b3Body_SetAngularVelocity( chassisId, b3Vec3_zero );
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .steer = steer } );
		Step( worldId, 1 );
		angle = b3WheeledVehicle_GetState( wheeledVehicleId ).steerAngle;
	}

	b3DestroyWorld( worldId );
	return angle;
}

// Counter steer lock: opposite lock in a slide reaches past the speed's own lock, toward the slide
// only, in proportion to the input, never past the max angle, and not while the rear still grips
static int CounterSteerLockTest( void )
{
	b3WheeledVehicleSteering st = b3DefaultWheeledVehicleDef().steering;
	float x = 25.0f / st.speedReference;
	float speedLock = st.maxAngle / ( 1.0f + x * x );

	// Negative steer input is left, the way this car is sliding: 20 degrees, with a rear tire that
	// peaks at 7
	float slide = 0.35f;
	float excess = slide - b3DefaultWheeledVehicleDef().wheels[2].tire.lateralPeakAngle;
	float plain = SlideSteerAngle( 0.0f, -1.0f, slide );
	float into = SlideSteerAngle( 1.0f, -1.0f, slide );
	float half = SlideSteerAngle( 1.0f, -0.5f, slide );
	float away = SlideSteerAngle( 1.0f, 1.0f, slide );
	float none = SlideSteerAngle( 1.0f, 0.0f, slide );

	// 4 degrees of slide: the rear is within its grip
	float gripping = SlideSteerAngle( 1.0f, -1.0f, 0.07f );
	float grippingPlain = SlideSteerAngle( 0.0f, -1.0f, 0.07f );
	printf( "    speed lock %.3f rad; into the slide %.3f without and %.3f with, %.3f at half input; away %.3f; no input %.3f\n",
			speedLock, plain, into, half, away, none );
	ENSURE( b3AbsFloat( plain - speedLock ) < 0.02f );
	ENSURE( b3AbsFloat( into - ( plain + excess ) ) < 0.02f );
	ENSURE( into <= st.maxAngle + 1e-4f );
	ENSURE( b3AbsFloat( half - 0.5f * ( plain + excess ) ) < 0.02f );
	ENSURE( b3AbsFloat( gripping - grippingPlain ) < 1e-4f );
	ENSURE( b3AbsFloat( away + speedLock ) < 0.02f );
	ENSURE( b3AbsFloat( none ) < 1e-4f );
	return 0;
}

// Side force of the car, as a share of its weight, held sliding sideways at a slip angle at 20 m/s
static float SideForceShare( float curveRounding, float slipAngle )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		def.wheels[i].tire.curveRounding = curveRounding;
	}
	def.assists.counterSteer = 0.0f;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	float force = 0.0f, load = 0.0f;
	for ( int i = 0; i < 30; ++i )
	{
		b3Body_SetLinearVelocity( chassisId, (b3Vec3){ 20.0f * sinf( slipAngle ), 0.0f, 20.0f * cosf( slipAngle ) } );
		b3Body_SetAngularVelocity( chassisId, b3Vec3_zero );
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ 0 } );
		Step( worldId, 1 );
		force = 0.0f;
		load = 0.0f;
		for ( int j = 0; j < 4; ++j )
		{
			b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, j );
			force += fabsf( ws.lateralForce );
			load += ws.load;
		}
	}

	b3DestroyWorld( worldId );
	return load > 0.0f ? force / load : 0.0f;
}

// Curve rounding: the same peak and slide values, more grip on the way up, no corner at the peak
static int TireCurveRoundingTest( void )
{
	b3WheeledVehicleTire tire = b3DefaultWheeledVehicleDef().wheels[0].tire;
	float peak = tire.lateralPeakAngle;
	float low = SideForceShare( 0.0f, 0.5f * peak );
	float lowRound = SideForceShare( 1.0f, 0.5f * peak );
	float nearPeak = SideForceShare( 0.0f, 0.9f * peak );
	float nearPeakRound = SideForceShare( 1.0f, 0.9f * peak );
	float sliding = SideForceShare( 0.0f, tire.lateralSlideAngle + 0.1f );
	float slidingRound = SideForceShare( 1.0f, tire.lateralSlideAngle + 0.1f );
	printf( "    side force / load at half the peak angle %.3f straight, %.3f rounded; near the peak %.3f, %.3f; sliding %.3f, %.3f\n",
			low, lowRound, nearPeak, nearPeakRound, sliding, slidingRound );

	// At half the peak slip the cubic gives 0.6875 of the peak against 0.5
	ENSURE( lowRound > 1.25f * low && lowRound < 1.5f * low );

	// Level at the peak: just short of it the rounded curve is nearly there, the straight one is not
	ENSURE( nearPeakRound > 1.05f * nearPeak );

	// Fully sliding, the two are the same tire
	ENSURE( b3AbsFloat( slidingRound - sliding ) < 0.02f );
	return 0;
}

typedef struct ShiftResult
{
	// Revs when the 2 to 3 upshift starts, the highest in the half second after, and at the step
	// the clutch starts to close, next to what third gear needs at that road speed (rpm)
	float startRpm, peakRpm, biteRpm, neededRpm;
	bool shifted;
} ShiftResult;

// Full throttle from rest through the upshift into third
static ShiftResult UpshiftRevs( bool revMatch )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.transmission.revMatch = revMatch;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );

	ShiftResult result = { 0 };
	int window = 0;
	bool wasShifting = false;
	float lastRpm = 0.0f;
	for ( int i = 0; i < 1800 && ( result.shifted == false || window > 0 ); ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		if ( result.shifted == false && state.gear == 3 )
		{
			result.shifted = true;
			result.startRpm = lastRpm;
			window = 30;
		}

		if ( window > 0 )
		{
			window -= 1;
			result.peakRpm = b3MaxFloat( result.peakRpm, state.engineRpm );
			if ( wasShifting && state.isShifting == false )
			{
				float ratio = def.transmission.gearRatios[2] * def.transmission.finalDrive;
				result.biteRpm = state.engineRpm;
				result.neededRpm = state.speed / def.wheels[2].radius * ratio * 60.0f / ( 2.0f * B3_PI );
			}
		}

		wasShifting = state.isShifting;
		lastRpm = state.engineRpm;
	}

	b3DestroyWorld( worldId );
	return result;
}

// Rev matching: the revs fall to the next gear during an upshift and do not flare
static int RevMatchTest( void )
{
	ShiftResult plain = UpshiftRevs( false );
	ShiftResult matched = UpshiftRevs( true );
	printf( "    2-3 upshift: plain %.0f rpm, peak %.0f, clutch closes at %.0f needing %.0f; rev matched %.0f, peak %.0f, closes at %.0f needing %.0f\n",
			plain.startRpm, plain.peakRpm, plain.biteRpm, plain.neededRpm, matched.startRpm, matched.peakRpm, matched.biteRpm,
			matched.neededRpm );
	ENSURE( plain.shifted && matched.shifted );

	// Without it the engine is still far above the new gear when the clutch starts to close
	ENSURE( plain.biteRpm > plain.neededRpm + 800.0f );

	// With it the engine is close to the new gear by then, and never goes above where it started
	ENSURE( b3AbsFloat( matched.biteRpm - matched.neededRpm ) < 400.0f );
	ENSURE( matched.peakRpm <= matched.startRpm + 1.0f );
	return 0;
}

typedef struct AssistFlags
{
	// Seen at any step of the run
	bool traction, abs, launching;

	// Still set a second after the driver lets go of everything
	bool tractionAfter, absAfter;
} AssistFlags;

// Full throttle from rest for two seconds, then a full brake from speed, then hands off. On
// slippery ground, so the assists have something to do.
static AssistFlags RunAssists( bool tractionControl, bool abs, bool launchControl )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateGroundBox( worldId, (b3Pos){ 0.0f, -1.0f, 0.0f }, b3Quat_identity, (b3Vec3){ 2000.0f, 1.0f, 2000.0f }, 0.3f );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.tractionControl = tractionControl;
	def.assists.abs = abs;
	def.assists.launchControl = launchControl;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );

	AssistFlags flags = { 0 };
	for ( int i = 0; i < 360; ++i )
	{
		b3WheeledVehicleInput input = { 0 };
		if ( i < 180 )
		{
			input.forward = 1.0f;
		}
		else if ( i < 300 )
		{
			input.brake = 1.0f;
		}

		b3WheeledVehicle_SetInput( wheeledVehicleId, input );
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		flags.traction = flags.traction || state.isTractionControlActive;
		flags.abs = flags.abs || state.isAbsActive;
		flags.launching = flags.launching || state.isLaunching;
		if ( i == 359 )
		{
			flags.tractionAfter = state.isTractionControlActive;
			flags.absAfter = state.isAbsActive;
		}
	}

	b3DestroyWorld( worldId );
	return flags;
}

// The state says when traction control and ABS are intervening, and only then
static int AssistStateTest( void )
{
	AssistFlags on = RunAssists( true, true, false );
	AssistFlags off = RunAssists( false, false, false );
	AssistFlags launch = RunAssists( true, true, true );
	printf( "    assists on: traction %d abs %d, after %d %d; off: %d %d; with launch control: launching %d\n", on.traction, on.abs,
			on.tractionAfter, on.absAfter, off.traction, off.abs, launch.launching );

	// On slippery ground full throttle and a full brake both need the assist
	ENSURE( on.traction && on.abs );

	// Hands off, neither is doing anything
	ENSURE( on.tractionAfter == false && on.absAfter == false );

	// With the assists off the flags never show
	ENSURE( off.traction == false && off.abs == false );

	// Launch control still reports through isLaunching
	ENSURE( launch.launching && on.launching == false );
	return 0;
}

static int AntiRollTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	float rollWith, rollWithout;
	TurnRadius( &def, 0.6f, 15.0f, &rollWith );

	def.antiRoll.barCount = 0;
	TurnRadius( &def, 0.6f, 15.0f, &rollWithout );

	printf( "    body roll %.2f deg with bars, %.2f deg without\n", rollWith * 180.0f / B3_PI,
			rollWithout * 180.0f / B3_PI );
	ENSURE( rollWith < 0.8f * rollWithout );
	return 0;
}

// The default car's mean wheel load at rest on flat ground
static float MeanStaticWheelLoad( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );
	float sum = 0.0f;
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		sum += b3WheeledVehicle_GetWheelState( wheeledVehicleId, i ).load;
	}
	b3DestroyWorld( worldId );
	return sum / (float)def.wheelCount;
}

// The radius at half lock and 15 m/s with the roll stiffness all at one end
static float BarBiasRadius( float loadSensitivity, bool stiffFront )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		def.wheels[i].tire.loadSensitivity = loadSensitivity;
	}
	def.antiRoll.barCount = 2;
	def.antiRoll.bars[0] = (b3WheeledVehicleAntiRollBar){ 0, 1, stiffFront ? 60000.0f : 0.0f };
	def.antiRoll.bars[1] = (b3WheeledVehicleAntiRollBar){ 2, 3, stiffFront ? 0.0f : 60000.0f };
	float roll;
	return TurnRadius( &def, 0.6f, 15.0f, &roll );
}

// With load sensitivity, moving the roll stiffness to the front loads the outside front tire more,
// which then grips less per newton: the front gives up first and the car runs wider than with the
// stiffness at the rear. Without it the grip is proportional to the load, so the bars barely move
// the balance. At rest the reference is the static load, so the car drives as before in a straight
// line.
static int LoadSensitivityTest( void )
{
	float plainFront = BarBiasRadius( 0.0f, true );
	float plainRear = BarBiasRadius( 0.0f, false );
	float loadFront = BarBiasRadius( 0.3f, true );
	float loadRear = BarBiasRadius( 0.3f, false );
	printf( "    radius with the bars at the front / rear: %.2f / %.2f m plain, %.2f / %.2f m load sensitive\n", plainFront,
			plainRear, loadFront, loadRear );
	ENSURE( plainFront > 0.0f && plainRear > 0.0f && loadFront > 0.0f && loadRear > 0.0f );
	float plainShift = plainFront / plainRear;
	float loadShift = loadFront / loadRear;
	ENSURE( loadShift > plainShift + 0.05f );

	// Off by default: the default def is exactly the plain one
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	ENSURE( def.wheels[0].tire.loadSensitivity == 0.0f && def.wheels[0].tire.referenceLoad == 0.0f );

	// 100-0 km/h with ABS: the static load is the reference, so only the weight moving forward under
	// braking changes the grip, and the stop stays close
	float stops[2] = { BrakingDistanceWith( true, 0.0f, 0.0f ), BrakingDistanceWith( true, 0.3f, 0.0f ) };
	printf( "    100-0 km/h braking with abs: %.1f m plain, %.1f m load sensitive\n", stops[0], stops[1] );
	ENSURE( stops[0] > 0.0f && stops[1] > 0.95f * stops[0] && stops[1] < 1.25f * stops[0] );

	// An explicit reference below the static load: every tire already reads 1.67x its reference at
	// rest, so it grips about 20% less per newton and the stop is that much longer
	float referenceLoad = 0.6f * MeanStaticWheelLoad();
	float lowReference = BrakingDistanceWith( true, 0.3f, referenceLoad );
	printf( "    with the reference at 60%% of the static load (%.0f N): %.1f m\n", referenceLoad, lowReference );
	ENSURE( referenceLoad > 0.0f && lowReference > 1.15f * stops[0] );

	// Traction control caps the drive at the scaled peak, so a launch on the less grippy tire still
	// holds near the peak slip. Without the scale in the cap the drive would exceed the grip and spin.
	float launch = LaunchSlipWith( true, 1.0f, 0.3f, referenceLoad );
	float spin = LaunchSlipWith( false, 1.0f, 0.3f, referenceLoad );
	printf( "    launch slip ratio on that tire: %.2f with traction control, %.2f without\n", launch, spin );
	ENSURE( launch < 0.15f );
	ENSURE( spin > 1.0f );
	return 0;
}

// A full stop with ABS from a speed, on tires with this much slide speed grip
static float GripStop( float kmh, float slideSpeedGrip, float speedGrip )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.abs = true;
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		def.wheels[i].tire.slideSpeedGrip = slideSpeedGrip;
		def.wheels[i].tire.speedGrip = speedGrip;
	}
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	int maxGear = 0;
	bool inOrder;
	float time = AccelerateTo( worldId, wheeledVehicleId, kmh * KMH, 30.0f, &maxGear, &inOrder );
	if ( time < 0.0f )
	{
		b3DestroyWorld( worldId );
		return -1.0f;
	}

	b3Vec3 start = b3ToVec3( b3Body_GetPosition( chassisId ) );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );
	float elapsed = 0.0f;
	while ( b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 0.05f && elapsed < 20.0f )
	{
		Step( worldId, 1 );
		elapsed += VEHICLE_DT;
	}

	// A car still moving after 20 s has not stopped: its distance is not a stopping distance
	bool stopped = b3WheeledVehicle_GetState( wheeledVehicleId ).speed <= 0.05f;
	bool finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3Vec3 end = b3ToVec3( b3Body_GetPosition( chassisId ) );
	b3DestroyWorld( worldId );
	return stopped && finite ? b3Distance( start, end ) : -1.0f;
}

static float SlideSpeedStop( float kmh, float slideSpeedGrip )
{
	return GripStop( kmh, slideSpeedGrip, 0.0f );
}

// Grip against the wheel's speed over the ground: off by default. A negative gain takes grip away
// at low speed, so both stops are longer and the one from low speed by the larger share; a
// positive gain shortens both, the slow one more.
static int SpeedGripTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	ENSURE( def.wheels[0].tire.speedGrip == 0.0f && def.wheels[0].tire.speedGripReference == 10.0f );

	float fast[3] = { GripStop( 100.0f, 0.0f, 0.0f ), GripStop( 100.0f, 0.0f, -0.3f ), GripStop( 100.0f, 0.0f, 0.3f ) };
	float slow[3] = { GripStop( 40.0f, 0.0f, 0.0f ), GripStop( 40.0f, 0.0f, -0.3f ), GripStop( 40.0f, 0.0f, 0.3f ) };
	printf( "    braking with abs, plain, with -0.3 and with 0.3 of speed grip: 100-0 km/h %.1f, %.1f and %.1f m, 40-0 km/h %.2f, %.2f and %.2f m\n",
			fast[0], fast[1], fast[2], slow[0], slow[1], slow[2] );
	for ( int i = 0; i < 3; ++i )
	{
		ENSURE( fast[i] > 0.0f && slow[i] > 0.0f );
	}

	// Less grip at low speed: longer stops, the slow one by the larger share, and never by more
	// than the whole loss
	ENSURE( fast[1] > fast[0] );
	ENSURE( slow[1] > slow[0] );
	ENSURE( slow[1] / slow[0] > fast[1] / fast[0] );
	ENSURE( slow[1] < 1.02f * slow[0] / 0.7f );

	// More grip at low speed: shorter stops, the slow one by the larger share
	ENSURE( fast[2] < fast[0] );
	ENSURE( slow[2] < slow[0] );
	ENSURE( slow[2] / slow[0] < fast[2] / fast[0] );
	ENSURE( slow[2] > 0.98f * slow[0] / 1.3f );
	return 0;
}

// Grip that rises as the contact patch slides slower: off by default, and when on it helps a stop
// from low speed more than one from high speed, because the patch slides slower there
static int SlideSpeedGripTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	ENSURE( def.wheels[0].tire.slideSpeedGrip == 0.0f && def.wheels[0].tire.slideSpeedReference == 3.0f );

	float fast[2] = { SlideSpeedStop( 100.0f, 0.0f ), SlideSpeedStop( 100.0f, 0.3f ) };
	float slow[2] = { SlideSpeedStop( 40.0f, 0.0f ), SlideSpeedStop( 40.0f, 0.3f ) };
	printf( "    braking with abs, plain and with 0.3 of slide speed grip: 100-0 km/h %.1f and %.1f m, 40-0 km/h %.2f and %.2f m\n",
			fast[0], fast[1], slow[0], slow[1] );
	ENSURE( fast[0] > 0.0f && fast[1] > 0.0f && slow[0] > 0.0f && slow[1] > 0.0f );

	// More grip, shorter stops
	ENSURE( fast[1] < fast[0] );
	ENSURE( slow[1] < slow[0] );

	// The slower stop gains the larger share
	ENSURE( slow[1] / slow[0] < fast[1] / fast[0] );

	// Never more than the whole gain: 30% more grip cannot shorten a stop by more than 1 / 1.3
	ENSURE( slow[1] > 0.98f * slow[0] / 1.3f );
	ENSURE( fast[1] > 0.98f * fast[0] / 1.3f );
	return 0;
}

typedef struct DifferentialLockResult
{
	// Speed after the run (m/s)
	float speed;

	// Largest difference between the two driven wheels' torques, and the largest it may be (N*m)
	float maxDifference;
	float maxAllowed;

	// Mean torque on the wheel with grip over the mean on the wheel without, while the latter spins
	float bias;

	// Largest speed of the wheel without grip over the wheel with grip, past the first quarter second
	float spin;
} DifferentialLockResult;

// Full throttle from rest for two seconds with the right wheels on friction 0.6 and the left
// wheels on friction 0.05, on a differential that is open but for this locking torque
static DifferentialLockResult SplitGripLaunch( float preloadTorque, float accelerationLock )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );

	// The left wheels are on the +x side
	b3Vec3 vertices[6] = {
		{ -200.0f, 0.0f, -200.0f }, { 0.0f, 0.0f, -200.0f }, { 200.0f, 0.0f, -200.0f },
		{ -200.0f, 0.0f, 200.0f },	{ 0.0f, 0.0f, 200.0f },	 { 200.0f, 0.0f, 200.0f },
	};
	int32_t indices[12] = { 0, 3, 4, 0, 4, 1, 1, 4, 5, 1, 5, 2 };
	uint8_t materialIndices[4] = { 0, 0, 1, 1 };

	b3MeshDef meshDef = { 0 };
	meshDef.vertices = vertices;
	meshDef.indices = indices;
	meshDef.materialIndices = materialIndices;
	meshDef.vertexCount = 6;
	meshDef.triangleCount = 4;
	b3MeshData* mesh = b3CreateMesh( &meshDef, NULL, 0 );

	b3SurfaceMaterial materials[2] = { b3DefaultSurfaceMaterial(), b3DefaultSurfaceMaterial() };
	materials[0].friction = 0.6f;
	materials[1].friction = 0.05f;

	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId groundId = b3CreateBody( worldId, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.materials = materials;
	shapeDef.materialCount = 2;
	b3CreateMeshShape( groundId, &shapeDef, mesh, (b3Vec3){ 1.0f, 1.0f, 1.0f } );

	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.tractionControl = false;
	def.assists.launchControl = false;
	b3WheeledVehicleDifferential* diff = def.drivetrain.differentials;
	diff->limitedSlipRatio = 1.0f;
	diff->preloadTorque = preloadTorque;
	diff->accelerationLock = accelerationLock;
	int slick = diff->leftWheel;
	int grippy = diff->rightWheel;

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );

	DifferentialLockResult result = { 0 };
	float sumGrippy = 0.0f;
	float sumSlick = 0.0f;
	for ( int i = 0; i < 120; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleWheelState a = b3WheeledVehicle_GetWheelState( wheeledVehicleId, grippy );
		b3WheeledVehicleWheelState b = b3WheeledVehicle_GetWheelState( wheeledVehicleId, slick );
		float allowed = preloadTorque + accelerationLock * fabsf( a.driveTorque + b.driveTorque );
		float difference = fabsf( a.driveTorque - b.driveTorque );
		if ( difference - allowed > result.maxDifference - result.maxAllowed || i == 0 )
		{
			result.maxDifference = difference;
			result.maxAllowed = allowed;
		}

		// The two wheels take a few steps to meet from rest, where last step's ground reaction says
		// nothing yet
		if ( i >= 15 && a.angularVelocity > 1.0f )
		{
			result.spin = b3MaxFloat( result.spin, b.angularVelocity / a.angularVelocity );
		}

		if ( b.angularVelocity > 1.05f * a.angularVelocity )
		{
			sumGrippy += a.driveTorque;
			sumSlick += b.driveTorque;
		}
	}

	result.speed = b3WheeledVehicle_GetState( wheeledVehicleId ).speed;
	result.bias = sumSlick > 0.0f ? sumGrippy / sumSlick : 0.0f;
	if ( WheeledVehicleIsFinite( wheeledVehicleId ) == false )
	{
		result.speed = -1.0f;
	}

	b3DestroyWorld( worldId );
	b3DestroyMesh( mesh );
	return result;
}

// Torque on the slower rear wheel less the torque on the faster one, in a steady slow turn with
// both tires gripping, on a differential with this preload and nothing else
static float TurnLockTorque( float preloadTorque )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	b3WheeledVehicleDifferential* diff = def.drivetrain.differentials;
	diff->limitedSlipRatio = 1.0f;
	diff->preloadTorque = preloadTorque;
	int left = diff->leftWheel;
	int right = diff->rightWheel;

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 0.15f, .steer = 0.5f } );
	Step( worldId, 180 );

	float sum = 0.0f;
	for ( int i = 0; i < 60; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleWheelState a = b3WheeledVehicle_GetWheelState( wheeledVehicleId, left );
		b3WheeledVehicleWheelState b = b3WheeledVehicle_GetWheelState( wheeledVehicleId, right );
		sum += a.angularVelocity < b.angularVelocity ? a.driveTorque - b.driveTorque : b.driveTorque - a.driveTorque;
	}

	bool finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3DestroyWorld( worldId );
	return finite ? sum / 60.0f : -1.0f;
}

// Locking torque over the engine braking into the differential, lifting off in a turn from
// 60 km/h with both tires gripping, on a differential with this deceleration lock and nothing else
static float DecelerationLockShare( float decelerationLock )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	b3WheeledVehicleDifferential* diff = def.drivetrain.differentials;
	diff->limitedSlipRatio = 1.0f;
	diff->decelerationLock = decelerationLock;

	// An acceleration lock must not act with the engine braking
	diff->accelerationLock = 0.0f;
	int left = diff->leftWheel;
	int right = diff->rightWheel;

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );

	int maxGear = 0;
	bool inOrder;
	float share = -1.0f;
	if ( AccelerateTo( worldId, wheeledVehicleId, 60.0f * KMH, 30.0f, &maxGear, &inOrder ) > 0.0f )
	{
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .steer = 0.3f } );
		Step( worldId, 30 );

		float lock = 0.0f;
		float braking = 0.0f;
		for ( int i = 0; i < 30; ++i )
		{
			Step( worldId, 1 );
			b3WheeledVehicleWheelState a = b3WheeledVehicle_GetWheelState( wheeledVehicleId, left );
			b3WheeledVehicleWheelState b = b3WheeledVehicle_GetWheelState( wheeledVehicleId, right );
			lock += a.angularVelocity < b.angularVelocity ? a.driveTorque - b.driveTorque : b.driveTorque - a.driveTorque;
			braking -= a.driveTorque + b.driveTorque;
		}

		// Engine braking there must be, or the test says nothing
		if ( braking > 30.0f && WheeledVehicleIsFinite( wheeledVehicleId ) )
		{
			share = lock / braking;
		}
	}

	b3DestroyWorld( worldId );
	return share;
}

// Clutch type limited slip: off by default; with one driven wheel on ice an open differential
// spins the drive away, a locking torque passes that much and no more to the wheel with grip, and
// a full lock holds the two wheels together. In a turn the locking torque goes to the slower wheel.
static int DifferentialLockTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	for ( int i = 0; i < B3_MAX_VEHICLE_DIFFERENTIALS; ++i )
	{
		const b3WheeledVehicleDifferential* diff = def.drivetrain.differentials + i;
		ENSURE( diff->preloadTorque == 0.0f && diff->accelerationLock == 0.0f && diff->decelerationLock == 0.0f );
	}

	DifferentialLockResult open = SplitGripLaunch( 0.0f, 0.0f );
	DifferentialLockResult preload = SplitGripLaunch( 150.0f, 0.0f );
	DifferentialLockResult bias = SplitGripLaunch( 0.0f, 0.3f );
	DifferentialLockResult locked = SplitGripLaunch( 0.0f, 1.0f );
	printf( "    2 s of full throttle with one driven wheel on ice: open %.1f m/s, 150 N*m of preload %.1f m/s, acceleration lock 0.3 "
			"%.1f m/s, acceleration lock 1 %.1f m/s\n",
			open.speed, preload.speed, bias.speed, locked.speed );
	printf( "    torque on the wheel with grip over the wheel on ice: open %.2f, acceleration lock 0.3 %.2f; wheel on ice over wheel "
			"with grip, speed: open %.1f, acceleration lock 1 %.2f\n",
			open.bias, bias.bias, open.spin, locked.spin );
	ENSURE( open.speed > 0.0f && preload.speed > 0.0f && bias.speed > 0.0f && locked.speed > 0.0f );

	// An open differential gives both wheels the same torque
	ENSURE_SMALL( open.maxDifference, 0.01f );
	ENSURE( open.spin > 3.0f );

	// More lock, more drive
	ENSURE( preload.speed > open.speed + 0.5f );
	ENSURE( bias.speed > open.speed + 0.5f );
	ENSURE( locked.speed > bias.speed + 0.5f );

	// Never more than the locking torque between the two wheels
	ENSURE( preload.maxDifference <= preload.maxAllowed + 0.5f );
	ENSURE( bias.maxDifference <= bias.maxAllowed * 1.001f + 0.5f );
	ENSURE( locked.maxDifference <= locked.maxAllowed * 1.001f + 0.5f );

	// With the wheel on ice spinning, 0.3 of the drive is all of it: 65% against 35%
	ENSURE_SMALL( bias.bias - 0.65f / 0.35f, 0.05f );

	// A full lock holds the two wheels together
	ENSURE( locked.spin < 1.1f );

	// Both tires gripping in a turn, the clutch is made to slip and passes its whole torque to the
	// slower wheel
	float turn = TurnLockTorque( 100.0f );
	float openTurn = TurnLockTorque( 0.0f );
	printf( "    slower wheel less faster wheel in a slow turn: %.1f N*m with 100 N*m of preload, %.1f N*m open\n", turn,
			openTurn );
	ENSURE_SMALL( turn - 100.0f, 2.0f );
	ENSURE_SMALL( openTurn, 0.01f );

	// Lifting off in a turn, the deceleration lock does the same with the engine braking
	float coast = DecelerationLockShare( 0.4f );
	float openCoast = DecelerationLockShare( 0.0f );
	printf( "    locking torque over engine braking, lifting off in a turn: %.2f with a deceleration lock of 0.4, %.2f open\n", coast,
			openCoast );
	ENSURE_SMALL( coast - 0.4f, 0.02f );
	ENSURE_SMALL( openCoast, 0.001f );
	return 0;
}

typedef struct YawDampingResult
{
	// Yaw rate 0.25 s after full steer is applied at 15 m/s, and once the turn has settled (rad/s)
	float early;
	float settled;

	// Largest yaw rate on the way
	float peak;
} YawDampingResult;

// A step of half the steer input at 15 m/s, with this much yaw damping
static YawDampingResult StepSteerYaw( float yawDamping )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.yawDamping = yawDamping;
	def.assists.counterSteer = 0.0f;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	YawDampingResult result = { 0 };
	int steerStart = 480;
	for ( int i = 0; i < 900; ++i )
	{
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		float forward = b3ClampFloat( 0.5f * ( 15.0f - state.speed ), -1.0f, 1.0f );
		b3WheeledVehicle_SetInput( wheeledVehicleId,
								   (b3WheeledVehicleInput){ .forward = forward, .steer = i >= steerStart ? 0.5f : 0.0f } );
		Step( worldId, 1 );

		float yawRate = fabsf( b3Body_GetAngularVelocity( chassisId ).y );
		if ( i == steerStart + 15 )
		{
			result.early = yawRate;
		}

		if ( i >= steerStart )
		{
			result.peak = b3MaxFloat( result.peak, yawRate );
		}

		if ( i >= 840 )
		{
			result.settled += yawRate / 60.0f;
		}
	}

	if ( WheeledVehicleIsFinite( wheeledVehicleId ) == false )
	{
		result.settled = -1.0f;
	}

	b3DestroyWorld( worldId );
	return result;
}

// Yaw damping: off by default; with it the car answers a step of steering later and overshoots
// less, and the turn it settles into is the same
static int YawDampingTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	ENSURE( def.assists.yawDamping == 0.0f && def.assists.yawDampingTime == 0.3f );

	YawDampingResult plain = StepSteerYaw( 0.0f );
	YawDampingResult damped = StepSteerYaw( 6.0f );
	printf( "    step steer at 15 m/s, plain and with a yaw damping of 6: yaw rate after 0.25 s %.3f and %.3f rad/s, peak %.3f and "
			"%.3f, settled %.3f and %.3f\n",
			plain.early, damped.early, plain.peak, damped.peak, plain.settled, damped.settled );
	ENSURE( plain.settled > 0.1f && damped.settled > 0.1f );

	// Slower into the turn
	ENSURE( damped.early < 0.9f * plain.early );

	// No more overshoot than without it
	ENSURE( damped.peak / damped.settled <= plain.peak / plain.settled + 0.01f );

	// The same turn once settled
	ENSURE_SMALL( damped.settled - plain.settled, 0.02f * plain.settled );
	return 0;
}

typedef struct YawLimitResult
{
	// Largest change of the yaw rate over three steps, over their time, while the limit holds
	// (rad/s^2). The limit works from the change the last step made, so a sudden one gets through
	// for a step and is taken back over the next: over three steps it holds.
	float peakAcceleration;

	// Yaw rate 1 s after the steer is thrown from one lock to the other, and the largest one after
	float after;
	float peak;

	// Yaw rate in the settled turn before the throw
	float settled;
} YawLimitResult;

// In a turn at 20 m/s on half the steer input, then thrown to half the other way: how the yaw
// rate changes with this yaw acceleration limit, or with this much yaw damping
static YawLimitResult ThrowSteerYaw( float limit, float yawDamping )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.yawAccelerationLimit = limit;
	def.assists.yawAccelerationLimitSpeed = 15.0f;
	def.assists.yawDamping = yawDamping;
	def.assists.counterSteer = 0.0f;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	YawLimitResult result = { 0 };
	int turnStart = 480, throwAt = 720;
	float history[3] = { 0.0f, 0.0f, 0.0f };
	float sense = 0.0f;
	for ( int i = 0; i < 900; ++i )
	{
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		float forward = b3ClampFloat( 0.5f * ( 20.0f - state.speed ), -1.0f, 1.0f );
		float steer = i < turnStart ? 0.0f : ( i < throwAt ? 0.5f : -0.5f );
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = forward, .steer = steer } );
		Step( worldId, 1 );

		float yawRate = b3Body_GetAngularVelocity( chassisId ).y;
		if ( i > turnStart + 3 && state.speed > 15.0f )
		{
			result.peakAcceleration = b3MaxFloat( result.peakAcceleration, fabsf( yawRate - history[i % 3] ) / ( 3.0f * VEHICLE_DT ) );
		}
		history[i % 3] = yawRate;

		if ( throwAt - 30 <= i && i < throwAt )
		{
			result.settled += fabsf( yawRate ) / 30.0f;
			sense = yawRate < 0.0f ? -1.0f : 1.0f;
		}

		// After the throw, the yaw rate the other way round from the first turn
		if ( i == throwAt + 60 )
		{
			result.after = -sense * yawRate;
		}

		if ( i > throwAt )
		{
			result.peak = b3MaxFloat( result.peak, -sense * yawRate );
		}
	}

	if ( WheeledVehicleIsFinite( wheeledVehicleId ) == false )
	{
		result.peakAcceleration = -1.0f;
	}

	b3DestroyWorld( worldId );
	return result;
}

// Yaw acceleration limit: off by default; with it the yaw rate never changes faster than the
// limit above its full speed, and the car still gets to the turn it would make. Yaw damping is
// run beside it for the printout only
static int YawAccelerationLimitTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	ENSURE( def.assists.yawAccelerationLimit == 0.0f && def.assists.yawAccelerationLimitSpeed == 15.0f );

	YawLimitResult plain = ThrowSteerYaw( 0.0f, 0.0f );
	YawLimitResult limited = ThrowSteerYaw( 1.5f, 0.0f );
	YawLimitResult damped = ThrowSteerYaw( 0.0f, 6.0f );
	printf( "    steer thrown lock to lock at 20 m/s, plain, with a limit of 1.5 rad/s^2 and with yaw damping of 6: peak yaw accel %.2f, "
			"%.2f and %.2f rad/s^2; yaw rate 1 s after %.3f, %.3f and %.3f rad/s, peak %.3f, %.3f and %.3f\n",
			plain.peakAcceleration, limited.peakAcceleration, damped.peakAcceleration, plain.after, limited.after, damped.after,
			plain.peak, limited.peak, damped.peak );
	ENSURE( plain.peakAcceleration > 0.0f && limited.peakAcceleration > 0.0f && damped.peakAcceleration > 0.0f );

	// The plain car changes its rotation faster than the limit, and the limited one never does
	ENSURE( plain.peakAcceleration > 2.0f );
	ENSURE( limited.peakAcceleration <= 1.5f * 1.1f );

	// It gets to the new turn all the same
	ENSURE( limited.peak > 0.9f * plain.peak );
	return 0;
}

static float SlopeDrift( float angleDegrees, bool sideways, float handbrake )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	float angle = angleDegrees * B3_PI / 180.0f;
	b3Vec3 axis = sideways ? b3Vec3_axisZ : b3Vec3_axisX;
	b3Quat q = b3MakeQuatFromAxisAngle( axis, angle );
	CreateGroundBox( worldId, (b3Pos){ 0.0f, -1.0f, 0.0f }, q, (b3Vec3){ 100.0f, 1.0f, 100.0f }, 0.6f );

	b3BodyId chassisId = CreateChassis( worldId, (b3Pos){ 0.0f, 0.7f, 0.0f }, q );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.chassisId = chassisId;
	b3WheeledVehicleId wheeledVehicleId = b3CreateWheeledVehicle( worldId, &def );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .handbrake = handbrake } );

	// Settle, then measure the drift
	Step( worldId, 120 );
	b3Vec3 start = b3ToVec3( b3Body_GetPosition( chassisId ) );
	Step( worldId, 300 );
	b3Vec3 end = b3ToVec3( b3Body_GetPosition( chassisId ) );

	float drift = WheeledVehicleIsFinite( wheeledVehicleId ) ? b3Distance( start, end ) : FLT_MAX;
	b3DestroyWorld( worldId );
	return drift;
}

static int SlopeHoldTest( void )
{
	float handbrake = SlopeDrift( 20.0f, false, 1.0f );
	float side = SlopeDrift( 15.0f, true, 0.0f );
	float rest = SlopeDrift( 10.0f, false, 0.0f );
	float steep = SlopeDrift( 20.0f, false, 0.0f );
	printf( "    drift: handbrake 20 deg %.4f m, side 15 deg %.4f m, idle 10 deg %.4f m, idle 20 deg %.4f m\n", handbrake,
			side, rest, steep );
	ENSURE( handbrake < 0.05f );
	ENSURE( side < 0.05f );
	ENSURE( rest < 0.05f );
	ENSURE( steep < 0.05f );
	return 0;
}

// A kinematic platform carries the car, then the car drives onto a dynamic slab and off it
static int DynamicGroundTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_kinematicBody;
	bodyDef.position = (b3Pos){ 0.0f, 0.25f, 0.0f };
	b3BodyId platformId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull box = b3MakeBoxHull( 3.0f, 0.25f, 4.0f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape( platformId, &shapeDef, &box.base );

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 1.1f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 120 );

	b3Body_SetLinearVelocity( platformId, (b3Vec3){ 1.0f, 0.0f, 0.0f } );
	Step( worldId, 120 );
	b3Vec3 v = b3Body_GetLinearVelocity( chassisId );
	printf( "    carried velocity %.3f %.3f %.3f\n", v.x, v.y, v.z );
	ENSURE( fabsf( v.x - 1.0f ) < 0.05f );
	ENSURE( b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).hasContact );
	b3Body_SetLinearVelocity( platformId, b3Vec3_zero );

	// Dynamic slab in front. Its contact force with the ground grows by the car's weight.
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3Vec3 carPosition = b3ToVec3( b3Body_GetPosition( chassisId ) );
	bodyDef.position = (b3Pos){ carPosition.x, 0.1f, 12.0f };
	b3BodyId slabId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull slab = b3MakeBoxHull( 3.0f, 0.1f, 4.0f );
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 50.0f;
	shapeDef.baseMaterial.friction = 0.8f;
	b3CreateHullShape( slabId, &shapeDef, &slab.base );

	float slabMass = b3Body_GetMass( slabId );

	// Drive off the platform onto the slab, stop on it
	bool onSlab = false;
	float slabPush = 0.0f;
	for ( int i = 0; i < 600; ++i )
	{
		b3Vec3 p = b3ToVec3( b3Body_GetPosition( chassisId ) );
		float forward = p.z < 12.0f ? 0.4f : -1.0f;
		if ( onSlab )
		{
			forward = 0.0f;
		}
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = forward, .brake = onSlab ? 1.0f : 0.0f } );
		Step( worldId, 1 );

		if ( fabsf( p.z - 12.0f ) < 1.0f && fabsf( b3WheeledVehicle_GetState( wheeledVehicleId ).speed ) < 0.5f )
		{
			onSlab = true;
		}

		if ( onSlab )
		{
			b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 );
			if ( ws.hasContact && b3Shape_GetBody( ws.groundShapeId ).index1 == slabId.index1 )
			{
				slabPush = b3MaxFloat( slabPush, ws.load );
			}
		}
	}

	printf( "    on slab %d, slab wheel load %.0f N, slab mass %.0f kg\n", onSlab, slabPush, slabMass );
	ENSURE( onSlab );
	ENSURE( slabPush > 1500.0f );

	// The slab sits on the ground, so it should not have been launched
	b3Vec3 slabVelocity = b3Body_GetLinearVelocity( slabId );
	ENSURE( b3Length( slabVelocity ) < 0.5f );

	// Drive off the slab back onto static ground
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 0.5f } );
	Step( worldId, 300 );
	b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 );
	ENSURE( ws.hasContact );
	ENSURE( b3Shape_GetBody( ws.groundShapeId ).index1 != slabId.index1 );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	// Destroying the ground body under a wheel must not break the vehicle
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ 0 } );
	b3DestroyBody( slabId );
	Step( worldId, 60 );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	b3DestroyWorld( worldId );
	return 0;
}

// Hits a ramp: no upshift on landing and the bump stop keeps the wheels out of the ground
static int RampJumpTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3Quat q = b3MakeQuatFromAxisAngle( b3Vec3_axisX, -15.0f * B3_PI / 180.0f );
	CreateGroundBox( worldId, (b3Pos){ 0.0f, -0.4f, 60.0f }, q, (b3Vec3){ 4.0f, 1.0f, 6.0f }, 0.6f );

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	bool airborne = false;
	bool landed = false;
	int gearAtTakeoff = 0;
	int landingTimer = 0;
	bool upshiftOnLanding = false;
	float minLength = FLT_MAX;
	float minHeight = FLT_MAX;
	float maxHeight = 0.0f;

	for ( int i = 0; i < 900; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		float y = (float)b3Body_GetPosition( chassisId ).y;
		maxHeight = b3MaxFloat( maxHeight, y );

		if ( state.wheelsInContact == 0 && airborne == false && state.speed > 10.0f )
		{
			airborne = true;
			gearAtTakeoff = state.gear;
		}

		if ( airborne && landed == false && state.wheelsInContact == 4 )
		{
			landed = true;
			landingTimer = 30;
		}

		if ( landingTimer > 0 )
		{
			landingTimer -= 1;
			if ( state.gear > gearAtTakeoff )
			{
				upshiftOnLanding = true;
			}
		}

		if ( landed )
		{
			minHeight = b3MinFloat( minHeight, y );
			for ( int j = 0; j < 4; ++j )
			{
				b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, j );
				if ( ws.hasContact )
				{
					minLength = b3MinFloat( minLength, ws.suspensionLength );
				}
			}
		}

		if ( landed && landingTimer == 0 )
		{
			break;
		}
	}

	printf( "    airborne %d landed %d, max height %.2f, landing min height %.2f, min length %.3f\n", airborne, landed,
			maxHeight, minHeight, minLength );
	ENSURE( airborne && landed );
	ENSURE( upshiftOnLanding == false );

	// The bump stop's force is capped (see CurbStrikeTest), so a landing from a 4.8 m jump crushes it
	// a little. The wheel must still stay on the right side of the chassis, and the chassis, checked
	// below, must stay off the ground.
	ENSURE( minLength > 0.0f );

	// Chassis bottom stays above the ground
	ENSURE( minHeight > 0.3f );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	b3DestroyWorld( worldId );
	return 0;
}

// A curb struck at speed closes the suspension travel within a few substeps. A rigid bump stop
// stopped that with an enormous impulse along the contact normal that threw the car: 146 km/h into
// a 0.3 m curb lifted the chassis more than 3 m and rolled it onto its roof. The capped bump stop
// lets the wheel bottom out against the chassis instead, so the chassis rises only the curb height.
static int CurbStrikeTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	CreateGroundBox( worldId, (b3Pos){ 0.0f, 0.15f, 60.0f }, b3Quat_identity, (b3Vec3){ 10.0f, 0.15f, 10.0f }, 0.6f );

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );
	float restHeight = (float)b3Body_GetPosition( chassisId ).y;

	// 146 km/h, held by the throttle
	b3Body_SetLinearVelocity( chassisId, (b3Vec3){ 0.0f, 0.0f, 40.5f } );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );

	float maxHeight = restHeight;
	float minUp = 1.0f;
	for ( int i = 0; i < 180; ++i )
	{
		Step( worldId, 1 );
		maxHeight = b3MaxFloat( maxHeight, (float)b3Body_GetPosition( chassisId ).y );
		b3Vec3 up = b3RotateVector( b3Body_GetRotation( chassisId ), b3Vec3_axisY );
		minUp = b3MinFloat( minUp, up.y );
	}

	float z = (float)b3Body_GetPosition( chassisId ).z;
	printf( "    chassis rose %.2f m over the curb, worst up %.2f, ended at z %.1f\n", maxHeight - restHeight, minUp, z );
	ENSURE( z > 80.0f );
	ENSURE( maxHeight - restHeight < 0.8f );
	ENSURE( minUp > 0.9f );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	b3DestroyWorld( worldId );
	return 0;
}

static int RunNanScenario( const b3WheeledVehicleDef* def, b3Pos position, b3Quat rotation, b3WheeledVehicleInput input )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3BodyId chassisId = CreateChassis( worldId, position, rotation );
	b3WheeledVehicleDef copy = *def;
	copy.chassisId = chassisId;
	b3WheeledVehicleId wheeledVehicleId = b3CreateWheeledVehicle( worldId, &copy );
	ENSURE( b3WheeledVehicle_IsValid( wheeledVehicleId ) );
	b3WheeledVehicle_SetInput( wheeledVehicleId, input );

	for ( int i = 0; i < 300; ++i )
	{
		Step( worldId, 1 );
		if ( WheeledVehicleIsFinite( wheeledVehicleId ) == false )
		{
			printf( "    non-finite at step %d\n", i );
			b3DestroyWorld( worldId );
			return 1;
		}
	}

	b3DestroyWorld( worldId );
	return 0;
}

static int RobustnessTest( void )
{
	b3WheeledVehicleInput full = { .forward = 1.0f, .steer = 1.0f, .handbrake = 1.0f };
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();

	// Airborne and upside down
	ENSURE( RunNanScenario( &def, (b3Pos){ 0.0f, 20.0f, 0.0f }, b3Quat_identity, full ) == 0 );
	b3Quat flipped = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, B3_PI );
	ENSURE( RunNanScenario( &def, (b3Pos){ 0.0f, 1.0f, 0.0f }, flipped, full ) == 0 );

	// Zero parameters
	b3WheeledVehicleDef zero = b3DefaultWheeledVehicleDef();
	zero.chassis.mass = 0.0f;
	zero.engine.maxTorque = 0.0f;
	zero.engine.inertia = 0.0f;
	zero.transmission.clutchStrength = 0.0f;
	zero.transmission.gearCount = 0;
	zero.transmission.finalDrive = 0.0f;
	zero.steering.speedReference = 0.0f;
	zero.drivetrain.differentialCount = 0;
	for ( int i = 0; i < zero.wheelCount; ++i )
	{
		b3WheeledVehicleWheelDef* w = zero.wheels + i;
		w->radius = 0.0f;
		w->width = 0.0f;
		w->inertia = 0.0f;
		w->suspension.frequency = 0.0f;
		w->suspension.compressionDamping = 0.0f;
		w->suspension.reboundDamping = 0.0f;
		w->suspension.minLength = 0.0f;
		w->suspension.maxLength = 0.0f;
		w->tire.longitudinalPeakSlip = 0.0f;
		w->tire.lateralPeakAngle = 0.0f;
		w->tire.longitudinalPeakFriction = 0.0f;
		w->tire.lateralPeakFriction = 0.0f;
	}
	ENSURE( RunNanScenario( &zero, (b3Pos){ 0.0f, 1.0f, 0.0f }, b3Quat_identity, full ) == 0 );

	// Extreme parameters
	b3WheeledVehicleDef extreme = b3DefaultWheeledVehicleDef();
	extreme.chassis.mass = 1.0e5f;
	extreme.engine.maxTorque = 1.0e6f;
	extreme.transmission.clutchStrength = 1.0e6f;
	extreme.assists.downforce = 1.0e3f;
	for ( int i = 0; i < extreme.wheelCount; ++i )
	{
		b3WheeledVehicleWheelDef* w = extreme.wheels + i;
		w->suspension.frequency = 50.0f;
		w->suspension.compressionDamping = 10.0f;
		w->maxBrakeTorque = 1.0e7f;
		w->inertia = 1.0e-3f;
		w->tire.lateralPeakFriction = 20.0f;
		w->tire.longitudinalPeakFriction = 20.0f;
	}
	ENSURE( RunNanScenario( &extreme, (b3Pos){ 0.0f, 1.0f, 0.0f }, b3Quat_identity, full ) == 0 );

	// Garbage values are sanitized
	b3WheeledVehicleDef garbage = b3DefaultWheeledVehicleDef();
	garbage.wheels[0].radius = NAN;
	garbage.wheels[1].suspension.frequency = INFINITY;
	garbage.engine.maxRpm = -5.0f;
	garbage.chassis.up = b3Vec3_zero;
	ENSURE( RunNanScenario( &garbage, (b3Pos){ 0.0f, 1.0f, 0.0f }, b3Quat_identity, full ) == 0 );

	return 0;
}

static uint32_t HashBytes( uint32_t hash, const void* data, int size )
{
	const uint8_t* bytes = data;
	for ( int i = 0; i < size; ++i )
	{
		hash = ( hash ^ bytes[i] ) * 16777619u;
	}
	return hash;
}

// A wheel whose cast starts inside a dynamic body, as when a car runs into another, has run into it
// and is not standing on it: it stays on the ground below, and the car is not thrown up
static int WheelInsideBodyTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	b3BodyId groundId = CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.9f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 120 );
	float rideHeight = b3ToVec3( b3Body_GetPosition( chassisId ) ).y;

	// A loose pillar around the front left wheel, from the ground to above the chassis. A filter
	// joint keeps it out of the chassis, so only the wheel meets it.
	b3Vec3 wheel = b3ToVec3( b3WheeledVehicle_GetWheelTransform( wheeledVehicleId, 0 ).p );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ wheel.x, 0.75f, wheel.z };
	b3BodyId pillarId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull box = b3MakeBoxHull( 0.6f, 0.75f, 0.6f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape( pillarId, &shapeDef, &box.base );
	b3FilterJointDef filterDef = b3DefaultFilterJointDef();
	filterDef.base.bodyIdA = chassisId;
	filterDef.base.bodyIdB = pillarId;
	b3CreateFilterJoint( worldId, &filterDef );

	float maxRise = 0.0f;
	for ( int i = 0; i < 30; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 );
		ENSURE( ws.hasContact );
		ENSURE( B3_ID_EQUALS( b3Shape_GetBody( ws.groundShapeId ), groundId ) );
		maxRise = b3MaxFloat( maxRise, b3ToVec3( b3Body_GetPosition( chassisId ) ).y - rideHeight );
	}

	printf( "    rose %.3f m with a wheel inside a loose pillar\n", maxRise );
	ENSURE( maxRise < 0.02f );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static uint32_t DeterminismRun( int workerCount )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( workerCount );
	CreateFlatGround( worldId );

	// Loose boxes to drive through
	for ( int i = 0; i < 20; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ -3.0f + 0.3f * ( i % 5 ), 0.25f + 0.5f * ( i / 5 ), 25.0f };
		b3BodyId boxId = b3CreateBody( worldId, &bodyDef );
		b3BoxHull box = b3MakeCubeHull( 0.25f );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3CreateHullShape( boxId, &shapeDef, &box.base );
	}

	b3WheeledVehicleId vehicles[3];
	for ( int i = 0; i < 3; ++i )
	{
		vehicles[i] = CreateCar( worldId, (b3Pos){ -4.0f + 4.0f * i, 0.6f, 0.0f }, NULL );
	}

	uint32_t hash = 2166136261u;
	for ( int i = 0; i < 600; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			float t = i * VEHICLE_DT;
			b3WheeledVehicleInput input = { .forward = 1.0f, .steer = 0.6f * sinf( 0.7f * t + j ), .handbrake = ( i / 90 ) % 4 == 3 };
			b3WheeledVehicle_SetInput( vehicles[j], input );
		}
		Step( worldId, 1 );
	}

	for ( int j = 0; j < 3; ++j )
	{
		b3WorldTransform xf = b3Body_GetTransform( b3WheeledVehicle_GetChassisBody( vehicles[j] ) );
		hash = HashBytes( hash, &xf, sizeof( xf ) );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( vehicles[j] );
		hash = HashBytes( hash, &state.engineRpm, sizeof( float ) );
	}

	b3DestroyWorld( worldId );
	return hash;
}

static int DeterminismTest( void )
{
	uint32_t reference = DeterminismRun( 1 );
	for ( int workerCount = 2; workerCount <= 5; ++workerCount )
	{
		uint32_t hash = DeterminismRun( workerCount );
		printf( "    workers=%d hash=0x%08X\n", workerCount, hash );
		ENSURE( hash == reference );
	}
	return 0;
}

static int DestroyTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	int groundBodyCount = b3World_GetCounters( worldId ).bodyCount;
	b3WheeledVehicleId a = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	b3WheeledVehicleId b = CreateCar( worldId, (b3Pos){ 5.0f, 0.6f, 0.0f }, NULL );
	Step( worldId, 10 );
	ENSURE( b3World_GetWheeledVehicleCount( worldId ) == 2 );

	// Two chassis bodies and the anchor the wheel joints hold to
	ENSURE( b3World_GetCounters( worldId ).bodyCount == groundBodyCount + 3 );

	b3BodyId chassisA = b3WheeledVehicle_GetChassisBody( a );
	b3DestroyBody( chassisA );
	ENSURE( b3WheeledVehicle_IsValid( a ) == false );
	ENSURE( b3WheeledVehicle_IsValid( b ) );
	ENSURE( b3World_GetWheeledVehicleCount( worldId ) == 1 );
	ENSURE( b3World_GetCounters( worldId ).bodyCount == groundBodyCount + 2 );
	Step( worldId, 10 );

	// The anchor goes with the last vehicle
	b3BodyId chassisB = b3WheeledVehicle_GetChassisBody( b );
	ENSURE( b3Body_GetJointCount( chassisB ) == 4 );
	b3DestroyWheeledVehicle( b );
	ENSURE( b3WheeledVehicle_IsValid( b ) == false );
	ENSURE( b3Body_GetJointCount( chassisB ) == 0 );
	ENSURE( b3World_GetWheeledVehicleCount( worldId ) == 0 );
	ENSURE( b3World_GetCounters( worldId ).bodyCount == groundBodyCount + 1 );
	Step( worldId, 10 );

	// Slots are reused with a new generation, and the next vehicle makes a new anchor
	b3WheeledVehicleId c = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 5.0f }, NULL );
	ENSURE( b3WheeledVehicle_IsValid( c ) );
	ENSURE( b3WheeledVehicle_IsValid( a ) == false );
	ENSURE( b3World_GetCounters( worldId ).bodyCount == groundBodyCount + 3 );
	Step( worldId, 10 );

	// Also when the last vehicle goes with its chassis
	b3DestroyBody( b3WheeledVehicle_GetChassisBody( c ) );
	ENSURE( b3WheeledVehicle_IsValid( c ) == false );
	ENSURE( b3World_GetCounters( worldId ).bodyCount == groundBodyCount + 1 );
	b3DestroyBody( chassisB );
	ENSURE( b3World_GetCounters( worldId ).bodyCount == groundBodyCount );

	// Destroying the world with live vehicles must not leak
	CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	Step( worldId, 10 );
	b3DestroyWorld( worldId );
	return 0;
}

static float RideHeightAt( float dt, int substeps )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.8f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	int steps = (int)( 4.0f / dt );
	for ( int i = 0; i < steps; ++i )
	{
		b3World_Step( worldId, dt, substeps );
	}

	// Drive a little to check the drivetrain too
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f, .steer = 0.3f } );
	for ( int i = 0; i < steps; ++i )
	{
		b3World_Step( worldId, dt, substeps );
	}
	// Brake, then hold with the handbrake near a stop, since the brake selects reverse once stopped
	for ( int i = 0; i < 2 * steps; ++i )
	{
		bool fast = b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 2.0f;
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = fast ? 1.0f : 0.0f, .handbrake = fast ? 0.0f : 1.0f } );
		b3World_Step( worldId, dt, substeps );
	}

	float height = (float)b3Body_GetPosition( chassisId ).y;
	float speed = b3Length( b3Body_GetLinearVelocity( chassisId ) );
	bool finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3DestroyWorld( worldId );
	if ( finite == false || speed > 0.05f )
	{
		return -1.0f;
	}
	return height;
}

static int TimeStepTest( void )
{
	float h30 = RideHeightAt( 1.0f / 30.0f, 4 );
	float h60 = RideHeightAt( 1.0f / 60.0f, 4 );
	float h120 = RideHeightAt( 1.0f / 120.0f, 4 );
	printf( "    ride height at 30 Hz %.3f, 60 Hz %.3f, 120 Hz %.3f\n", h30, h60, h120 );
	ENSURE( h30 > 0.0f && h60 > 0.0f && h120 > 0.0f );
	ENSURE( fabsf( h30 - h60 ) < 0.02f );
	ENSURE( fabsf( h120 - h60 ) < 0.02f );
	return 0;
}

static int LiveSettingsTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 180 );
	float before = (float)b3Body_GetPosition( chassisId ).y;

	// Preload raises the car
	for ( int i = 0; i < 4; ++i )
	{
		b3WheeledVehicleWheelDef wheel = b3WheeledVehicle_GetWheel( wheeledVehicleId, i );
		wheel.suspension.preload = 0.05f;
		b3WheeledVehicle_SetWheel( wheeledVehicleId, i, wheel );
	}
	Step( worldId, 180 );
	float after = (float)b3Body_GetPosition( chassisId ).y;
	printf( "    preload height %.3f -> %.3f\n", before, after );
	ENSURE( after > before + 0.03f );

	// Mass change updates the sprung masses
	b3WheeledVehicleChassis chassis = b3WheeledVehicle_GetChassis( wheeledVehicleId );
	chassis.mass = 2000.0f;
	b3WheeledVehicle_SetChassis( wheeledVehicleId, chassis );
	Step( worldId, 1 );
	ENSURE_SMALL( b3Body_GetMass( chassisId ) - 2000.0f, 0.5f );
	float total = 0.0f;
	for ( int i = 0; i < 4; ++i )
	{
		total += b3WheeledVehicle_GetSprungMass( wheeledVehicleId, i );
	}
	ENSURE_SMALL( total - 2000.0f, 1.0f );

	// Manual gearbox follows b3WheeledVehicle_SetGear
	b3WheeledVehicleTransmission t = b3WheeledVehicle_GetTransmission( wheeledVehicleId );
	t.mode = b3_wheeledVehicleTransmissionManual;
	b3WheeledVehicle_SetTransmission( wheeledVehicleId, t );
	b3WheeledVehicle_SetGear( wheeledVehicleId, 2 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 600 );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).gear == 2 );

	b3WheeledVehicle_SetGear( wheeledVehicleId, -1 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );
	Step( worldId, 300 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 120 );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).speed < -1.0f );

	// Reset puts the car back upright and still
	b3WheeledVehicle_Reset( wheeledVehicleId, (b3Pos){ 0.0f, 0.6f, 0.0f }, b3Quat_identity );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ 0 } );
	ENSURE( b3Length( b3Body_GetLinearVelocity( chassisId ) ) == 0.0f );
	Step( worldId, 120 );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	b3DestroyWorld( worldId );
	return 0;
}

static int SleepTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 300 );
	ENSURE( b3Body_IsAwake( chassisId ) == false );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	ENSURE( b3Body_IsAwake( chassisId ) );
	Step( worldId, 60 );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 1.0f );

	// Brake, then hold with the handbrake near a stop, since the brake selects reverse once stopped
	for ( int i = 0; i < 120; ++i )
	{
		bool fast = b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 2.0f;
		b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = fast ? 1.0f : 0.0f, .handbrake = fast ? 0.0f : 1.0f } );
		Step( worldId, 1 );
	}
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ 0 } );
	Step( worldId, 300 );
	ENSURE( b3Body_IsAwake( chassisId ) == false );

	b3DestroyWorld( worldId );
	return 0;
}

// Reads the bulk wheel data and checks every wheel against the per wheel getters. Returns 0 when
// every check passes, and the number of wheels with each flag set through the counts.
static int CheckWheelData( b3WheeledVehicleId wheeledVehicleId, b3WheeledVehicleWheelData* data, int* contactCount, int* stickyCount )
{
	int count = b3WheeledVehicle_GetWheelData( wheeledVehicleId, data, B3_MAX_VEHICLE_WHEELS );
	ENSURE( count == b3WheeledVehicle_GetWheelCount( wheeledVehicleId ) );

	*contactCount = 0;
	*stickyCount = 0;
	for ( int i = 0; i < count; ++i )
	{
		b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, i );
		b3WorldTransform xf = b3WheeledVehicle_GetWheelTransform( wheeledVehicleId, i );
		const b3WheeledVehicleWheelData* d = data + i;

		ENSURE_SMALL( d->position.x - (float)xf.p.x, 1e-4f );
		ENSURE_SMALL( d->position.y - (float)xf.p.y, 1e-4f );
		ENSURE_SMALL( d->position.z - (float)xf.p.z, 1e-4f );
		ENSURE( d->rotation.v.x == xf.q.v.x && d->rotation.v.y == xf.q.v.y && d->rotation.v.z == xf.q.v.z &&
				d->rotation.s == xf.q.s );
		ENSURE( ( ( d->flags & b3_wheeledVehicleWheelContact ) != 0 ) == ws.hasContact );
		ENSURE( ( ( d->flags & b3_wheeledVehicleWheelSticky ) != 0 ) == ws.isSticky );
		ENSURE( ( d->flags & ~( b3_wheeledVehicleWheelContact | b3_wheeledVehicleWheelSticky ) ) == 0 );
		ENSURE( d->contactPoint.x == (float)ws.contactPoint.x && d->contactPoint.y == (float)ws.contactPoint.y &&
				d->contactPoint.z == (float)ws.contactPoint.z );
		ENSURE( d->contactNormal.x == ws.contactNormal.x && d->contactNormal.y == ws.contactNormal.y &&
				d->contactNormal.z == ws.contactNormal.z );
		ENSURE( d->suspensionLength == ws.suspensionLength && d->compression == ws.compression );
		ENSURE( d->load == ws.load && d->slipRatio == ws.slipRatio && d->slipAngle == ws.slipAngle );
		ENSURE( d->angularVelocity == ws.angularVelocity && d->rotationAngle == ws.rotationAngle );
		ENSURE( d->steerAngle == ws.steerAngle );
		ENSURE( d->longitudinalForce == ws.longitudinalForce && d->lateralForce == ws.lateralForce );
		ENSURE( d->driveTorque == ws.driveTorque && d->brakeTorque == ws.brakeTorque );
		ENSURE( B3_ID_EQUALS( d->groundShapeId, ws.groundShapeId ) );
		ENSURE( d->userMaterialId == ws.userMaterialId );

		*contactCount += ws.hasContact ? 1 : 0;
		*stickyCount += ws.isSticky ? 1 : 0;
	}

	return 0;
}

// The bulk wheel readout matches the per wheel getters parked, driving and airborne
static int WheelDataTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 1.0f, 0.0f }, NULL );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );

	b3WheeledVehicleWheelData data[B3_MAX_VEHICLE_WHEELS];
	int contactCount, stickyCount;

	// Parked: the sticky tires hold the car
	Step( worldId, 180 );
	ENSURE( CheckWheelData( wheeledVehicleId, data, &contactCount, &stickyCount ) == 0 );
	ENSURE( contactCount == 4 && stickyCount == 4 );

	// Driving and turning: the front wheels are steered
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f, .steer = 0.5f } );
	Step( worldId, 60 );
	ENSURE( CheckWheelData( wheeledVehicleId, data, &contactCount, &stickyCount ) == 0 );
	ENSURE( contactCount == 4 && stickyCount == 0 );
	ENSURE( data[0].steerAngle != 0.0f && data[0].load > 0.0f );
	ENSURE( B3_IS_NON_NULL( data[0].groundShapeId ) );

	// Lifted off the ground: no stale contact is reported. Loads and forces are read back from the
	// previous step's solve, so they clear one step after the contact does.
	b3Body_SetTransform( chassisId, (b3Pos){ 0.0f, 50.0f, 0.0f }, b3Quat_identity );
	Step( worldId, 2 );
	ENSURE( CheckWheelData( wheeledVehicleId, data, &contactCount, &stickyCount ) == 0 );
	ENSURE( contactCount == 0 && stickyCount == 0 );
	for ( int i = 0; i < 4; ++i )
	{
		ENSURE( data[i].flags == 0 );
		ENSURE( data[i].contactPoint.x == 0.0f && data[i].contactPoint.y == 0.0f && data[i].contactPoint.z == 0.0f );
		ENSURE( data[i].contactNormal.x == 0.0f && data[i].contactNormal.y == 0.0f && data[i].contactNormal.z == 0.0f );
		ENSURE( B3_IS_NULL( data[i].groundShapeId ) && data[i].userMaterialId == 0 );
		ENSURE( data[i].load == 0.0f );
	}

	// Capacity limits the write, and a negative capacity writes nothing
	b3WheeledVehicleWheelData partial[3] = { 0 };
	partial[2].load = -1.0f;
	ENSURE( b3WheeledVehicle_GetWheelData( wheeledVehicleId, partial, 2 ) == 2 );
	ENSURE( partial[2].load == -1.0f );
	ENSURE( b3WheeledVehicle_GetWheelData( wheeledVehicleId, partial, -1 ) == 0 );

	b3DestroyWorld( worldId );
	return 0;
}

// Speed after one second of full throttle on a flat mesh whose right half (x > 0), where the car
// sits, uses a second material with the given friction. The left half keeps friction 0.6.
static float MeshMaterialLaunchSpeed( float rightFriction )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );

	b3Vec3 vertices[6] = {
		{ -200.0f, 0.0f, -200.0f }, { 0.0f, 0.0f, -200.0f }, { 200.0f, 0.0f, -200.0f },
		{ -200.0f, 0.0f, 200.0f },	{ 0.0f, 0.0f, 200.0f },	 { 200.0f, 0.0f, 200.0f },
	};
	int32_t indices[12] = { 0, 3, 4, 0, 4, 1, 1, 4, 5, 1, 5, 2 };
	uint8_t materialIndices[4] = { 0, 0, 1, 1 };

	b3MeshDef meshDef = { 0 };
	meshDef.vertices = vertices;
	meshDef.indices = indices;
	meshDef.materialIndices = materialIndices;
	meshDef.vertexCount = 6;
	meshDef.triangleCount = 4;
	b3MeshData* mesh = b3CreateMesh( &meshDef, NULL, 0 );

	b3SurfaceMaterial materials[2] = { b3DefaultSurfaceMaterial(), b3DefaultSurfaceMaterial() };
	materials[0].friction = 0.6f;
	materials[1].friction = rightFriction;

	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId groundId = b3CreateBody( worldId, &bodyDef );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.materials = materials;
	shapeDef.materialCount = 2;
	b3CreateMeshShape( groundId, &shapeDef, mesh, (b3Vec3){ 1.0f, 1.0f, 1.0f } );

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 20.0f, 0.6f, 0.0f }, NULL );
	Step( worldId, 120 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 60 );
	float speed = b3WheeledVehicle_GetState( wheeledVehicleId ).speed;

	b3DestroyWorld( worldId );
	b3DestroyMesh( mesh );
	return speed;
}

// Wheels use the friction of the triangle they touch, not the shape's first material
static int MeshMaterialTest( void )
{
	float grip = MeshMaterialLaunchSpeed( 0.6f );
	float ice = MeshMaterialLaunchSpeed( 0.1f );
	printf( "    speed after 1 s: %.2f m/s on friction 0.6, %.2f m/s on friction 0.1\n", grip, ice );
	ENSURE( grip > 3.0f );
	ENSURE( ice < 0.5f * grip );
	return 0;
}

// With ABS on, the service brake holds on the first step a wheel touches down, before the solver
// has reported any load for it
static int TouchdownBrakeTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.abs = true;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 2.0f, 0.0f }, &def );

	// Moving, so the sticky tire does not engage and hold the wheels instead of ABS
	b3Body_SetLinearVelocity( b3WheeledVehicle_GetChassisBody( wheeledVehicleId ), (b3Vec3){ 0.0f, 0.0f, 15.0f } );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );

	bool touched = false;
	for ( int i = 0; i < 120 && touched == false; ++i )
	{
		Step( worldId, 1 );
		for ( int j = 0; j < 4; ++j )
		{
			b3WheeledVehicleWheelState ws = b3WheeledVehicle_GetWheelState( wheeledVehicleId, j );
			if ( ws.hasContact )
			{
				printf( "    wheel %d first contact: load %.0f N, brake %.0f N*m, sticky %d\n", j, ws.load, ws.brakeTorque,
						ws.isSticky );
				ENSURE( ws.isSticky == false );
				ENSURE( ws.brakeTorque > 500.0f );
				touched = true;
			}
		}
	}

	ENSURE( touched );
	b3DestroyWorld( worldId );
	return 0;
}

// With the automatic gearbox and the brake reverse assist, the brake slows the car in a forward
// gear, then selects reverse and drives backward once stopped
static int BrakeReverseTest( void )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	Step( worldId, 60 );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 180 );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 5.0f );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );
	bool reversed = false;
	float minSpeed = FLT_MAX;
	for ( int i = 0; i < 600; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		minSpeed = b3MinFloat( minSpeed, state.speed );
		if ( state.speed > 2.0f )
		{
			// Still braking, not driving
			ENSURE( state.gear > 0 );
			ENSURE( state.brake == 1.0f && state.throttle == 0.0f );
		}
		else if ( state.gear < 0 )
		{
			reversed = true;
		}
	}

	b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
	printf( "    brake reverse: gear %d, speed %.2f m/s, throttle %.2f\n", state.gear, minSpeed, state.throttle );
	ENSURE( reversed );
	ENSURE( state.gear == -1 );
	ENSURE( state.brake == 0.0f && state.throttle == 1.0f );
	ENSURE( minSpeed < -2.0f );

	// With forward input the brake stays a brake
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f, .brake = 1.0f } );
	Step( worldId, 1 );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).brake == 1.0f );

	// With the assist off the brake holds the car still
	b3WheeledVehicleAssists assists = b3WheeledVehicle_GetAssists( wheeledVehicleId );
	ENSURE( assists.brakeReverse );
	assists.brakeReverse = false;
	b3WheeledVehicle_SetAssists( wheeledVehicleId, assists );
	b3WheeledVehicle_Reset( wheeledVehicleId, (b3Pos){ 0.0f, 0.6f, 0.0f }, b3Quat_identity );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );
	Step( worldId, 180 );
	state = b3WheeledVehicle_GetState( wheeledVehicleId );
	printf( "    brake reverse off: gear %d, speed %.3f m/s\n", state.gear, state.speed );
	ENSURE( state.gear > 0 );
	ENSURE( state.brake == 1.0f && state.throttle == 0.0f );
	ENSURE( fabsf( state.speed ) < 0.05f );

	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );
	b3DestroyWorld( worldId );
	return 0;
}

static b3WheeledVehicleTurbo SingleTurbo( void )
{
	b3WheeledVehicleTurbo turbo = { 0 };
	turbo.stages[0] = (b3WheeledVehicleTurboStage){
		.gain = 0.5f,
		.spoolRpm = 2000.0f,
		.fullBoostRpm = 3500.0f,
		.spoolTime = 0.8f,
		.bleedTime = 0.15f,
	};
	return turbo;
}

// Full throttle to 100 km/h. Returns the time, and the lowest boost seen after the boost first
// came within 90% of the full gain, which is where the shifts cut the throttle.
static float TurboLaunch( const b3WheeledVehicleTurbo* turbo, float* peakBoost, float* minBoostAfterPeak )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	if ( turbo != NULL )
	{
		def.turbo = *turbo;
	}
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 120 );

	float gain = turbo != NULL ? turbo->stages[0].gain + turbo->stages[1].gain : 0.0f;
	*peakBoost = 0.0f;
	*minBoostAfterPeak = FLT_MAX;
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	float time = -1.0f;
	for ( int i = 0; i < 30 * 60; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		*peakBoost = b3MaxFloat( *peakBoost, state.boost );
		if ( gain > 0.0f && *peakBoost > 0.9f * gain )
		{
			*minBoostAfterPeak = b3MinFloat( *minBoostAfterPeak, state.boost );
		}
		if ( state.speed >= 100.0f * KMH )
		{
			time = ( i + 1 ) * VEHICLE_DT;
			break;
		}
	}

	if ( WheeledVehicleIsFinite( wheeledVehicleId ) == false )
	{
		time = -1.0f;
	}

	b3DestroyWorld( worldId );
	return time;
}

// Revs the engine in neutral to the full boost rpm, holds full throttle for the given time, then
// lifts for the given time and returns the boost
static float RevBoost( const b3WheeledVehicleTurbo* turbo, float throttleTime, float liftTime )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.turbo = *turbo;
	def.transmission.mode = b3_wheeledVehicleTransmissionManual;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );
	b3WheeledVehicle_SetGear( wheeledVehicleId, 0 );
	Step( worldId, 30 );

	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	for ( int i = 0; i < 120 && b3WheeledVehicle_GetState( wheeledVehicleId ).engineRpm < turbo->stages[0].fullBoostRpm; ++i )
	{
		Step( worldId, 1 );
	}
	Step( worldId, (int)( throttleTime / VEHICLE_DT + 0.5f ) );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .handbrake = 1.0f } );
	Step( worldId, (int)( liftTime / VEHICLE_DT + 0.5f ) );
	float boost = b3WheeledVehicle_GetState( wheeledVehicleId ).boost;

	b3DestroyWorld( worldId );
	return boost;
}

// Revs the engine in neutral with the pedal held at the given position and returns the boost
// after the given time
static float NeutralBoost( const b3WheeledVehicleTurbo* turbo, float pedal, float time )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.turbo = *turbo;
	def.transmission.mode = b3_wheeledVehicleTransmissionManual;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );
	b3WheeledVehicle_SetGear( wheeledVehicleId, 0 );
	Step( worldId, 30 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = pedal } );
	Step( worldId, (int)( time / VEHICLE_DT + 0.5f ) );
	float boost = b3WheeledVehicle_GetState( wheeledVehicleId ).boost;
	b3DestroyWorld( worldId );
	return boost;
}

// Spools the turbo fully in neutral, eases the pedal below the boost gate for the given time so
// the engine keeps revving with no boost asked for, then opens it again for one step. Returns
// the boost while eased and after reopening.
static void LiftAndReopen( const b3WheeledVehicleTurbo* turbo, float liftTime, float* eased, float* reopened )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.turbo = *turbo;
	def.transmission.mode = b3_wheeledVehicleTransmissionManual;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );
	b3WheeledVehicle_SetGear( wheeledVehicleId, 0 );
	Step( worldId, 30 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 180 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 0.5f } );
	Step( worldId, (int)( liftTime / VEHICLE_DT + 0.5f ) );
	*eased = b3WheeledVehicle_GetState( wheeledVehicleId ).boost;
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 1 );
	*reopened = b3WheeledVehicle_GetState( wheeledVehicleId ).boost;
	b3DestroyWorld( worldId );
}

// Time from full throttle in neutral until the boost reaches 80% of the gain, for an engine with
// the given rev limit
static float SpoolTimeAt( const b3WheeledVehicleTurbo* turbo, float maxRpm )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.turbo = *turbo;
	def.engine.maxRpm = maxRpm;
	def.transmission.mode = b3_wheeledVehicleTransmissionManual;
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 60 );
	b3WheeledVehicle_SetGear( wheeledVehicleId, 0 );
	Step( worldId, 30 );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	float time = -1.0f;
	for ( int i = 0; i < 600; ++i )
	{
		Step( worldId, 1 );
		if ( b3WheeledVehicle_GetState( wheeledVehicleId ).boost >= 0.8f * turbo->stages[0].gain )
		{
			time = ( i + 1 ) * VEHICLE_DT;
			break;
		}
	}
	b3DestroyWorld( worldId );
	return time;
}

// A full stop with ABS from 100 km/h on tires that lose this much grip off their best temperature,
// set to a temperature as the brake goes on. Returns the distance, and the front left tire's
// temperature at the end.
static float TemperatureStop( float temperatureGrip, float temperature, float* endTemperature )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	def.assists.abs = true;
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		def.wheels[i].tire.temperatureGrip = temperatureGrip;
	}
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );
	Step( worldId, 60 );

	// The same run up for every case: the tires are at their best temperature until the brake
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		b3WheeledVehicle_SetTireTemperature( wheeledVehicleId, i, def.wheels[i].tire.optimalTemperature );
	}

	int maxGear = 0;
	bool inOrder;
	float time = AccelerateTo( worldId, wheeledVehicleId, 100.0f * KMH, 30.0f, &maxGear, &inOrder );
	if ( time < 0.0f )
	{
		b3DestroyWorld( worldId );
		return -1.0f;
	}

	for ( int i = 0; i < def.wheelCount; ++i )
	{
		b3WheeledVehicle_SetTireTemperature( wheeledVehicleId, i, temperature );
	}

	b3Vec3 start = b3ToVec3( b3Body_GetPosition( chassisId ) );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .brake = 1.0f } );
	float elapsed = 0.0f;
	while ( b3WheeledVehicle_GetState( wheeledVehicleId ).speed > 0.05f && elapsed < 20.0f )
	{
		Step( worldId, 1 );
		elapsed += VEHICLE_DT;
	}

	bool finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3Vec3 end = b3ToVec3( b3Body_GetPosition( chassisId ) );
	*endTemperature = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).temperature;
	b3DestroyWorld( worldId );
	return finite ? b3Distance( start, end ) : -1.0f;
}

// Tire temperature: the tires warm with the work they do and cool toward the ambient temperature.
// The grip does not depend on it by default; with temperatureGrip a cold tire and an overheated
// one both take longer to stop than one at its best temperature.
static int TireTemperatureTest( void )
{
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	const b3WheeledVehicleTire* tire = &def.wheels[0].tire;
	ENSURE( tire->temperatureGrip == 0.0f && tire->optimalTemperature == 85.0f && tire->ambientTemperature == 20.0f );
	ENSURE( tire->heatCapacity > 0.0f );

	// Off: the temperature is tracked, and the stop is the same whatever it is
	float offEnd[2];
	float off[2] = { TemperatureStop( 0.0f, 20.0f, offEnd ), TemperatureStop( 0.0f, 200.0f, offEnd + 1 ) };
	printf( "    stop from 100 km/h, temperature grip off: %.2f m cold (tire ends at %.1f C), %.2f m hot\n", off[0], offEnd[0],
			off[1] );
	ENSURE( off[0] > 0.0f && off[0] == off[1] );

	// Braking is work: the tire ends the stop warmer than it began, by degrees and not by hundreds
	ENSURE( 20.5f < offEnd[0] && offEnd[0] < 60.0f );

	// On: the best temperature stops shortest, and nearly as the tire without it does (it warms a
	// little past its optimum on the way)
	float end[3];
	float best = TemperatureStop( 0.3f, 85.0f, end );
	float cold = TemperatureStop( 0.3f, 20.0f, end + 1 );
	float hot = TemperatureStop( 0.3f, 200.0f, end + 2 );
	printf( "    with 30%% temperature grip: %.2f m at 85 C, %.2f m at 20 C, %.2f m at 200 C\n", best, cold, hot );
	ENSURE( best > 0.0f && cold > 0.0f && hot > 0.0f );
	ENSURE( fabsf( best - off[0] ) < 0.02f * off[0] );
	ENSURE( cold > 1.1f * best && cold < 1.5f * best );
	ENSURE( hot > 1.1f * best && hot < 1.5f * best );

	// A parked car's tires cool toward the ambient temperature, asleep or not: 100 C falls by
	// 1 - exp( -0.003 * 60 ), a sixth of the 80 degrees over the air, in a minute
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	ENSURE( b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).temperature == 20.0f );
	Step( worldId, 120 );
	b3WheeledVehicle_SetTireTemperature( wheeledVehicleId, 0, 100.0f );
	ENSURE( b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).temperature == 100.0f );
	Step( worldId, (int)( 60.0f / VEHICLE_DT ) );
	float cooled = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).temperature;
	float untouched = b3WheeledVehicle_GetWheelState( wheeledVehicleId, 1 ).temperature;
	printf( "    parked for a minute: 100 C tire at %.1f C, a tire at ambient at %.2f C\n", cooled, untouched );
	ENSURE( 85.0f < cooled && cooled < 88.5f );
	ENSURE( fabsf( untouched - 20.0f ) < 0.01f );

	// A value that is not a number falls back to ambient, and a reset returns the tire there
	b3WheeledVehicle_SetTireTemperature( wheeledVehicleId, 0, NAN );
	ENSURE( b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).temperature == 20.0f );
	b3WheeledVehicle_SetTireTemperature( wheeledVehicleId, 0, 150.0f );
	b3WheeledVehicle_Reset( wheeledVehicleId, (b3Pos){ 0.0f, 0.6f, 0.0f }, b3Quat_identity );
	ENSURE( b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).temperature == 20.0f );

	// No heat capacity: the tire holds the ambient temperature
	b3WheeledVehicleWheelDef wheelDef = b3WheeledVehicle_GetWheel( wheeledVehicleId, 0 );
	wheelDef.tire.heatCapacity = 0.0f;
	wheelDef.tire.ambientTemperature = 35.0f;
	b3WheeledVehicle_SetWheel( wheeledVehicleId, 0, wheelDef );
	b3WheeledVehicle_SetTireTemperature( wheeledVehicleId, 0, 150.0f );
	Step( worldId, 2 );
	ENSURE( b3WheeledVehicle_GetWheelState( wheeledVehicleId, 0 ).temperature == 35.0f );

	b3DestroyWorld( worldId );
	return 0;
}

static int TurboTest( void )
{
	// Naturally aspirated by default
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	ENSURE( def.turbo.stages[0].gain == 0.0f && def.turbo.stages[1].gain == 0.0f );
	float naPeak, naMin;
	float naTime = TurboLaunch( NULL, &naPeak, &naMin );
	ENSURE( naTime > 0.0f );
	ENSURE( naPeak == 0.0f );

	// The same engine with a turbo is quicker, and its boost reaches the full gain. Traction control
	// holds both cars to the tire grip in first gear, so the gain shows from second gear on.
	b3WheeledVehicleTurbo turbo = SingleTurbo();
	float turboPeak, turboMin;
	float turboTime = TurboLaunch( &turbo, &turboPeak, &turboMin );
	printf( "    0-100 km/h: na %.2f s, turbo %.2f s, peak boost %.2f\n", naTime, turboTime, turboPeak );
	ENSURE( turboTime > 0.0f && turboTime < 0.98f * naTime );
	ENSURE( turboPeak > 0.45f && turboPeak <= 0.5f + 1e-4f );

	// Shifts cut the throttle and the boost bleeds off. Anti-lag holds it through the shifts.
	b3WheeledVehicleTurbo antiLag = turbo;
	antiLag.antiLag = true;
	float antiLagPeak, antiLagMin;
	TurboLaunch( &antiLag, &antiLagPeak, &antiLagMin );
	printf( "    boost through shifts: %.2f, with anti-lag %.2f\n", turboMin, antiLagMin );
	ENSURE( turboMin < 0.8f * 0.5f );
	ENSURE( antiLagMin > 0.9f * 0.5f );

	// Lag: the turbo is still spooling a quarter second after the engine reached full boost rpm,
	// while a supercharger is there at once
	float lagged = RevBoost( &turbo, 0.25f, 0.0f );
	float spooled = RevBoost( &turbo, 2.0f, 0.0f );
	b3WheeledVehicleTurbo supercharger = turbo;
	supercharger.instantFraction = 1.0f;
	float instant = RevBoost( &supercharger, 0.25f, 0.0f );
	printf( "    boost after 0.25 s: turbo %.2f, supercharger %.2f, after 2 s turbo %.2f\n", lagged, instant, spooled );
	ENSURE( lagged < 0.5f * 0.5f );
	ENSURE( spooled > 0.9f * 0.5f );
	ENSURE( instant > 0.9f * 0.5f );

	// Lifting dumps the boost through the blow-off valve
	float bled = RevBoost( &turbo, 2.0f, 0.5f );
	ENSURE( bled < 0.05f );

	// but the shaft keeps spinning: with a long bleed time the boost is back the moment the pedal
	// opens again after a short lift, with a short one the turbo has to spool up again
	b3WheeledVehicleTurbo slowBleed = turbo;
	slowBleed.stages[0].bleedTime = 1.5f;
	float easedSlow, reopenedSlow, easedFast, reopenedFast;
	LiftAndReopen( &slowBleed, 0.3f, &easedSlow, &reopenedSlow );
	LiftAndReopen( &turbo, 0.3f, &easedFast, &reopenedFast );
	printf( "    after a 0.3 s lift: boost %.2f, reopened %.2f with a 1.5 s bleed, %.2f with 0.15 s\n", easedSlow,
			reopenedSlow, reopenedFast );
	ENSURE( easedSlow < 0.05f && easedFast < 0.05f );
	ENSURE( reopenedSlow > 0.7f * 0.5f );
	ENSURE( reopenedFast < 0.3f * 0.5f );

	// Part pedal: the engine makes the first 1 / 1.5 of the pedal without boost. At 80% the pedal
	// asks for 0.4 of the full boost, and spools toward it slower than at full load.
	float partBoost = NeutralBoost( &turbo, 0.6f, 2.0f );
	float moreBoost = NeutralBoost( &turbo, 0.8f, 2.0f );
	printf( "    boost at 60%% pedal %.2f, at 80%% %.2f\n", partBoost, moreBoost );
	ENSURE( partBoost == 0.0f );
	ENSURE( moreBoost > 0.05f && moreBoost <= 0.4f * 0.5f + 1e-4f );

	// Exhaust energy drives the shaft, so the same turbo spools faster on an engine revving higher.
	// Both times include the free engine revving up from idle, which takes the higher revving one a
	// little longer.
	float lowRev = SpoolTimeAt( &turbo, 4500.0f );
	float highRev = SpoolTimeAt( &turbo, 9000.0f );
	printf( "    time to 80%% boost: %.2f s on a 4500 rpm engine, %.2f s on a 9000 rpm one\n", lowRev, highRev );
	ENSURE( lowRev > 0.0f && highRev > 0.0f && highRev < 0.85f * lowRev );

	// A sequential twin sums its stages
	b3WheeledVehicleTurbo twin = turbo;
	twin.stages[0].gain = 0.25f;
	twin.stages[1] = (b3WheeledVehicleTurboStage){
		.gain = 0.25f, .spoolRpm = 4000.0f, .fullBoostRpm = 5000.0f, .spoolTime = 1.0f, .bleedTime = 0.2f
	};
	float twinPeak, twinMin;
	ENSURE( TurboLaunch( &twin, &twinPeak, &twinMin ) > 0.0f );
	ENSURE( twinPeak > 0.45f && twinPeak <= 0.5f + 1e-4f );

	// Live settings round-trip and are sanitized
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, 0.6f, 0.0f }, NULL );
	b3WheeledVehicleTurbo bad = turbo;
	bad.stages[0].fullBoostRpm = 1000.0f;
	bad.stages[1].gain = NAN;
	bad.instantFraction = 2.0f;
	b3WheeledVehicle_SetTurbo( wheeledVehicleId, bad );
	b3WheeledVehicleTurbo got = b3WheeledVehicle_GetTurbo( wheeledVehicleId );
	ENSURE( got.stages[0].gain == 0.5f );
	ENSURE( got.stages[0].fullBoostRpm == got.stages[0].spoolRpm );
	ENSURE( got.stages[1].gain == 0.0f );
	ENSURE( got.instantFraction == 1.0f );
	b3WheeledVehicle_SetInput( wheeledVehicleId, (b3WheeledVehicleInput){ .forward = 1.0f } );
	Step( worldId, 120 );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).boost > 0.0f );
	ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

	// Reset clears the boost
	b3WheeledVehicle_Reset( wheeledVehicleId, (b3Pos){ 0.0f, 0.6f, 0.0f }, b3Quat_identity );
	ENSURE( b3WheeledVehicle_GetState( wheeledVehicleId ).boost == 0.0f );

	b3DestroyWorld( worldId );
	return 0;
}

// A car on its roof must right itself: dropped tilted, dropped dead level, and placed level at
// rest. Level, the roll from upright is about pi and its sign, which picks the side to roll toward,
// flips from step to step. At rest, the car must not fall asleep before the stuck timer fires.
typedef struct DropResult
{
	// How far the chassis sank below its ride height on landing, and rose above it afterwards (m)
	float sink;
	float rebound;

	// Time with no wheel on the ground after the first touchdown (s)
	float airTime;
	bool finite;
} DropResult;

// Drops the default car flat from a height above its ride height, with the bump stop restitution
// on every wheel
static DropResult DropCar( float height, float restitution )
{
	b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
	CreateFlatGround( worldId );
	b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
	for ( int i = 0; i < def.wheelCount; ++i )
	{
		def.wheels[i].suspension.bumpStopRestitution = restitution;
	}

	// Ride height, from a car left to settle out of the way
	b3WheeledVehicleId parkedId = CreateCar( worldId, (b3Pos){ 30.0f, 0.6f, 0.0f }, &def );
	Step( worldId, 180 );
	float ride = (float)b3Body_GetPosition( b3WheeledVehicle_GetChassisBody( parkedId ) ).y;

	b3WheeledVehicleId wheeledVehicleId = CreateCar( worldId, (b3Pos){ 0.0f, ride + height, 0.0f }, &def );
	b3BodyId chassisId = b3WheeledVehicle_GetChassisBody( wheeledVehicleId );

	DropResult result = { 0 };
	bool touched = false;
	float lowest = FLT_MAX;
	for ( int i = 0; i < 480; ++i )
	{
		Step( worldId, 1 );
		b3WheeledVehicleState state = b3WheeledVehicle_GetState( wheeledVehicleId );
		float y = (float)b3Body_GetPosition( chassisId ).y - ride;
		touched = touched || state.wheelsInContact > 0;
		if ( touched == false )
		{
			continue;
		}

		if ( y < lowest )
		{
			// Sinking: whatever height came before this was the fall, not the rebound
			lowest = y;
			result.rebound = 0.0f;
		}
		else
		{
			result.rebound = b3MaxFloat( result.rebound, y );
		}

		if ( state.wheelsInContact == 0 )
		{
			result.airTime += VEHICLE_DT;
		}
	}

	result.sink = -lowest;
	result.finite = WheeledVehicleIsFinite( wheeledVehicleId );
	b3DestroyWorld( worldId );
	return result;
}

// Bump stop restitution: a hard landing bounces the car, a soft one and a car without it do not
static int BumpStopRestitutionTest( void )
{
	// From 3 m the default car reaches its bump stops at about 5 m/s
	DropResult dead = DropCar( 3.0f, 0.0f );
	DropResult half = DropCar( 3.0f, 0.5f );
	DropResult full = DropCar( 3.0f, 1.0f );
	DropResult soft = DropCar( 0.05f, 1.0f );
	DropResult softDead = DropCar( 0.05f, 0.0f );
	printf( "    3 m drop: restitution 0 sinks %.3f rebounds %.3f air %.2f s, 0.5 rebounds %.3f air %.2f s, 1 rebounds %.3f air "
			"%.2f s; 5 cm drop: rebounds %.3f against %.3f\n",
			dead.sink, dead.rebound, dead.airTime, half.rebound, half.airTime, full.rebound, full.airTime, soft.rebound,
			softDead.rebound );
	ENSURE( dead.finite && half.finite && full.finite && soft.finite );

	// Without restitution the stop takes the landing and the car stays down
	ENSURE( dead.airTime == 0.0f );
	ENSURE( dead.rebound < 0.05f );

	// With it the car comes back up, the more the higher the restitution, and never higher than it fell
	ENSURE( half.rebound > dead.rebound + 0.05f );
	ENSURE( full.rebound > half.rebound + 0.05f );
	ENSURE( full.rebound < 3.0f );
	ENSURE( half.airTime > 0.0f );

	// A drop too small to reach the stop at speed is the same with and without
	ENSURE( b3AbsFloat( soft.rebound - softDead.rebound ) < 0.005f );
	ENSURE( soft.airTime == 0.0f );

	return 0;
}

static int LevelRoofTest( void )
{
	for ( int scenario = 0; scenario < 3; ++scenario )
	{
		b3WorldId worldId = CreateWheeledVehicleWorld( 1 );
		CreateFlatGround( worldId );
		float angle = scenario == 0 ? B3_PI - 0.1f : B3_PI;
		float height = scenario == 2 ? 0.3f : 0.35f;
		b3Quat rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, angle );
		b3BodyId chassisId = CreateChassis( worldId, (b3Pos){ 0.0f, height, 0.0f }, rotation );
		b3WheeledVehicleDef def = b3DefaultWheeledVehicleDef();
		def.chassisId = chassisId;
		def.assists.selfRighting = 6.0f;
		b3WheeledVehicleId wheeledVehicleId = b3CreateWheeledVehicle( worldId, &def );
		ENSURE( b3WheeledVehicle_IsValid( wheeledVehicleId ) );

		Step( worldId, 360 );
		b3Vec3 up = b3RotateVector( b3Body_GetRotation( chassisId ), b3Vec3_axisY );
		ENSURE( up.y > 0.8f );
		ENSURE( WheeledVehicleIsFinite( wheeledVehicleId ) );

		b3DestroyWorld( worldId );
	}
	return 0;
}

int WheeledVehicleTest( void )
{
	RUN_SUBTEST( RideHeightTest );
	RUN_SUBTEST( AccelerationTest );
	RUN_SUBTEST( LaunchRevsTest );
	RUN_SUBTEST( HighGearStartTest );
	RUN_SUBTEST( TractionControlTest );
	RUN_SUBTEST( LaunchControlTest );
	RUN_SUBTEST( SlipRelaxationTest );
	RUN_SUBTEST( BrakingTest );
	RUN_SUBTEST( BrakeTurnTest );
	RUN_SUBTEST( BrakeReverseTest );
	RUN_SUBTEST( DirectionStopTest );
	RUN_SUBTEST( TurningTest );
	RUN_SUBTEST( AntiRollTest );
	RUN_SUBTEST( CounterSteerLockTest );
	RUN_SUBTEST( TireCurveRoundingTest );
	RUN_SUBTEST( RevMatchTest );
	RUN_SUBTEST( AssistStateTest );
	RUN_SUBTEST( AbsBrakeBiasTest );
	RUN_SUBTEST( BrakeSteerGripTest );
	RUN_SUBTEST( LoadSensitivityTest );
	RUN_SUBTEST( SlideSpeedGripTest );
	RUN_SUBTEST( SpeedGripTest );
	RUN_SUBTEST( DifferentialLockTest );
	RUN_SUBTEST( YawDampingTest );
	RUN_SUBTEST( YawAccelerationLimitTest );
	RUN_SUBTEST( SlopeHoldTest );
	RUN_SUBTEST( DynamicGroundTest );
	RUN_SUBTEST( WheelInsideBodyTest );
	RUN_SUBTEST( RampJumpTest );
	RUN_SUBTEST( CurbStrikeTest );
	RUN_SUBTEST( RobustnessTest );
	RUN_SUBTEST( DeterminismTest );
	RUN_SUBTEST( DestroyTest );
	RUN_SUBTEST( TimeStepTest );
	RUN_SUBTEST( LiveSettingsTest );
	RUN_SUBTEST( SleepTest );
	RUN_SUBTEST( WheelDataTest );
	RUN_SUBTEST( MeshMaterialTest );
	RUN_SUBTEST( TouchdownBrakeTest );
	RUN_SUBTEST( TireTemperatureTest );
	RUN_SUBTEST( TurboTest );
	RUN_SUBTEST( BumpStopRestitutionTest );
	RUN_SUBTEST( LevelRoofTest );
	return 0;
}
