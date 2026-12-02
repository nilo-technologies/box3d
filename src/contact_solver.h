// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "math_internal.h"
#include "solver.h"

typedef struct b3ManifoldConstraintPoint
{
	b3Vec3 rA, rB;
	float baseSeparation;
	float relativeVelocity;
	float normalImpulse;
	float totalNormalImpulse;
	float restitutionImpulse;
	float normalMass;
	float leverArm;
} b3ManifoldConstraintPoint;

typedef struct b3ManifoldConstraint
{
	b3ManifoldConstraintPoint points[B3_MAX_MANIFOLD_POINTS];
	int pointCount;
	b3Vec3 normal;
	b3Vec3 tangent1;
	b3Vec3 tangent2;
	// Friction centers
	b3Vec3 centerA, centerB;
	float twistMass;
	float twistImpulse;
	b3Matrix2 tangentMass;
	b3Vec2 frictionImpulse;
	b3Vec3 rollingImpulse;
	float tangentVelocity1;
	float tangentVelocity2;
	// Normal center: see b3ContactManifoldWide. Unused below two points.
	b3Vec3 normalCenterA, normalCenterB;
	float normalCenterBaseSeparation;
	float normalCenterMass;
} b3ManifoldConstraint;

typedef struct b3ContactConstraint
{
	b3ManifoldConstraint* constraints;
	struct b3Contact* contact;
	int indexA;
	int indexB;
	float invMassA, invMassB;
	b3Matrix3 invIA, invIB;
	b3Softness softness;
	b3Matrix3 rollingMass;
	float friction;
	float restitution;
	float rollingResistance;
	// Crush zone, see b3ShapeCrush: the most normal impulse the contact takes in a sub-step (zero
	// for a rigid contact), the overlap past which a point is rigid again, and the speed the
	// shapes are pushed apart with once the approach has stopped.
	float crushImpulse;
	float crushDepth;
	float crushRebound;
	// A crush zone between two moving bodies: the zone's impulse caps each manifold's total, and its
	// points still share it as a rigid contact would, so the two bodies do not turn against each
	// other across the face (see b3LevelCrushPoints)
	bool crushLevel;
	int manifoldCount;
} b3ContactConstraint;

int b3GetWideContactConstraintByteCount( int simdWidth );

// Overflow contacts don't fit into the constraint graph coloring
void b3PrepareContacts_Overflow( b3StepContext* context );
void b3WarmStartContacts_Overflow( b3StepContext* context );
void b3PushContacts_Overflow( b3StepContext* context );
void b3SolveContacts_Overflow( b3StepContext* context );
void b3ApplyRestitution_Overflow( b3StepContext* context );
void b3StoreImpulses_Overflow( b3StepContext* context );

// The normal impulse an awake body takes at the center of its contact points with static bodies,
// solved before its contacts so that those, solved one after another, do not tip a body that lands
// flat on several shapes. Each point has a weight (see b3PrepareBodyCenters); the center is their
// weighted mean: of the normals (from the static body to the awake one), of anchor × normal, of
// anchor * normal^T (for the separation as the body turns), and of the separation at no motion less
// normal · anchor.
typedef struct b3BodyCenter
{
	b3Vec3 normal;
	b3Vec3 torqueAxis;
	b3Vec3 angularChange;
	b3Matrix3 anchorNormal;
	float baseSeparation;
	float invMass;
	float mass;
	int bodyIndex;
	int pointStart;
	int pointCount;
} b3BodyCenter;

// A contact point between an awake body and a static body, as b3PrepareBodyCenters records them.
typedef struct b3StaticPoint
{
	float* normalImpulse;
	b3Vec3 normal;
	b3Vec3 anchor;
	float baseSeparation;
	int bodyIndex;
} b3StaticPoint;

// An awake body's contact points with static bodies: their count, their manifolds' and the sum of
// their normals.
typedef struct b3BodyContactSum
{
	b3Vec3 normal;
	int pointCount;
	int manifoldCount;
} b3BodyContactSum;

// A contact point between an awake body and a static body, as b3PrepareBodyCenters gathers them:
// the normal points from the static body to the awake one, the anchor is the awake body's, and the
// base separation is the point's separation at no motion less normal · anchor. firstOfManifold
// marks the first point visited of each manifold.
typedef void b3StaticPointFcn( void* context, int bodyIndex, b3Vec3 normal, b3Vec3 anchor, float baseSeparation,
							   float* normalImpulse, bool firstOfManifold );

// Upper bound on the contact points b3PrepareBodyCenters may gather; sizes context->staticPoints,
// bodyCenterImpulses, bodyCenterWeights and bodyCenterOrder.
int b3GetBodyCenterPointBound( int wideContactCount, int meshSlotCount, int overflowManifoldCount, int simdWidth );
void b3PrepareBodyCenters( b3StepContext* context );
void b3SolveBodyCenters( b3StepContext* context, bool useBias );
void b3VisitStaticPoints_Wide( b3StepContext* context, b3StaticPointFcn* fcn, void* fcnContext );
void b3VisitStaticPointsW4( b3StepContext* context, b3StaticPointFcn* fcn, void* fcnContext );
void b3VisitStaticPointsW8( b3StepContext* context, b3StaticPointFcn* fcn, void* fcnContext );

void b3PrepareContacts_Mesh( b3SolverBlock block, b3StepContext* context );
void b3WarmStartContacts_Mesh( b3SolverBlock block, b3StepContext* context );
void b3PushContacts_Mesh( b3SolverBlock block, b3StepContext* context );
void b3SolveContacts_Mesh( b3SolverBlock block, b3StepContext* context );
void b3ApplyRestitution_Mesh( b3SolverBlock block, b3StepContext* context );
void b3StoreImpulses_Mesh( b3SolverBlock block, b3StepContext* context, int workerIndex );

void b3PrepareContacts_Convex( b3SolverBlock block, b3StepContext* context );
void b3WarmStartContacts_Convex( b3SolverBlock block, b3StepContext* context );
void b3PushContacts_Convex( b3SolverBlock block, b3StepContext* context );
void b3SolveContacts_Convex( b3SolverBlock block, b3StepContext* context );
void b3ApplyRestitution_Convex( b3SolverBlock block, b3StepContext* context );
void b3StoreImpulses_Convex( b3SolverBlock block, b3StepContext* context, int workerIndex );

void b3PrepareContacts_ConvexW4( b3SolverBlock block, b3StepContext* context );
void b3WarmStartContacts_ConvexW4( b3SolverBlock block, b3StepContext* context );
void b3PushContacts_ConvexW4( b3SolverBlock block, b3StepContext* context );
void b3SolveContacts_ConvexW4( b3SolverBlock block, b3StepContext* context );
void b3ApplyRestitution_ConvexW4( b3SolverBlock block, b3StepContext* context );
void b3StoreImpulses_ConvexW4( b3SolverBlock block, b3StepContext* context, int workerIndex );
int b3GetWideContactConstraintByteCountW4( void );

void b3PrepareContacts_ConvexW8( b3SolverBlock block, b3StepContext* context );
void b3WarmStartContacts_ConvexW8( b3SolverBlock block, b3StepContext* context );
void b3PushContacts_ConvexW8( b3SolverBlock block, b3StepContext* context );
void b3SolveContacts_ConvexW8( b3SolverBlock block, b3StepContext* context );
void b3ApplyRestitution_ConvexW8( b3SolverBlock block, b3StepContext* context );
void b3StoreImpulses_ConvexW8( b3SolverBlock block, b3StepContext* context, int workerIndex );
int b3GetWideContactConstraintByteCountW8( void );

void b3PrepareContacts_MeshWide( b3SolverBlock block, b3StepContext* context );
void b3WarmStartContacts_MeshWide( b3SolverBlock block, b3StepContext* context );
void b3PushContacts_MeshWide( b3SolverBlock block, b3StepContext* context );
void b3SolveContacts_MeshWide( b3SolverBlock block, b3StepContext* context );
void b3ApplyRestitution_MeshWide( b3SolverBlock block, b3StepContext* context );
void b3StoreImpulses_MeshWide( b3SolverBlock block, b3StepContext* context, int workerIndex );
int b3GetWideMeshConstraintByteCount( int simdWidth );
int b3GetWideMeshManifoldByteCount( int simdWidth );

void b3PrepareContacts_MeshWideW4( b3SolverBlock block, b3StepContext* context );
void b3WarmStartContacts_MeshWideW4( b3SolverBlock block, b3StepContext* context );
void b3PushContacts_MeshWideW4( b3SolverBlock block, b3StepContext* context );
void b3SolveContacts_MeshWideW4( b3SolverBlock block, b3StepContext* context );
void b3ApplyRestitution_MeshWideW4( b3SolverBlock block, b3StepContext* context );
void b3StoreImpulses_MeshWideW4( b3SolverBlock block, b3StepContext* context, int workerIndex );
int b3GetWideMeshConstraintByteCountW4( void );
int b3GetWideMeshManifoldByteCountW4( void );

void b3PrepareContacts_MeshWideW8( b3SolverBlock block, b3StepContext* context );
void b3WarmStartContacts_MeshWideW8( b3SolverBlock block, b3StepContext* context );
void b3PushContacts_MeshWideW8( b3SolverBlock block, b3StepContext* context );
void b3SolveContacts_MeshWideW8( b3SolverBlock block, b3StepContext* context );
void b3ApplyRestitution_MeshWideW8( b3SolverBlock block, b3StepContext* context );
void b3StoreImpulses_MeshWideW8( b3SolverBlock block, b3StepContext* context, int workerIndex );
int b3GetWideMeshConstraintByteCountW8( void );
int b3GetWideMeshManifoldByteCountW8( void );
