// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "contact_solver.h"

#include <float.h>
#include <string.h>

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "core.h"
#include "math_internal.h"
#include "physics_world.h"
#include "platform.h"
#include "shape.h"
#include "simd.h"
#include "solver_set.h"

// todo clean this file up because it is only used for overflow now

// contact separation for sub-stepping
// s = s0 + dot(cB + rB - cA - rA, normal)
// normal is held constant
// body positions c can translation and anchors r can rotate
// s(t) = s0 + dot(cB(t) + rB(t) - cA(t) - rA(t), normal)
// s(t) = s0 + dot(cB0 + dpB + rot(dqB, rB0) - cA0 - dpA - rot(dqA, rA0), normal)
// s(t) = s0 + dot(cB0 - cA0, normal) + dot(dpB - dpA + rot(dqB, rB0) - rot(dqA, rA0), normal)
// s_base = s0 + dot(cB0 - cA0, normal)

// Prepare overflow constraints
void b3PrepareContacts_Mesh( b3SolverBlock block, b3StepContext* context )
{
	b3TracyCZoneNC( prepare_contact, "Prepare Contact", b3_colorYellow, true );

	b3World* world = context->world;
	b3BodySim* bodySims = context->sims;
	b3BodyState* states = context->states;

	float warmStartScale = world->enableWarmStarting ? 1.0f : 0.0f;
	bool anyRestitution = false;

	// Used for friction center weighting.
	float invTau = 1.0f / B3_SPECULATIVE_DISTANCE;

	B3_ASSERT( block.blockType == b3_overflowBlock );
	b3GraphColor* overflow = world->constraintGraph.colors + B3_OVERFLOW_INDEX;
	b3ContactPrepareSpan* spans = context->overflowSpans;
	b3ManifoldConstraint* manifoldBase = overflow->manifoldConstraints;
	b3ContactConstraint* base = overflow->contactConstraints;

	int index = block.startIndex;
	int endIndex = block.startIndex + block.count;

	// Find color for start index. Linear search but fast.
	int colorIndex = 0;
	while ( spans[colorIndex + 1].start <= index )
	{
		colorIndex += 1;
	}

	// Loop over block
	while ( index < endIndex )
	{
		int colorStart = spans[colorIndex].start;
		int colorEndIndex = b3MinInt( spans[colorIndex + 1].start, endIndex );
		b3ContactSpec* specs = spans[colorIndex].contacts;

		// Loop over color
		for ( ; index < colorEndIndex; ++index )
		{
			b3ContactConstraint* contactConstraint = base + index;

			int localIndex = index - colorStart;
			B3_ASSERT( 0 <= localIndex && localIndex < spans[colorIndex].count );
			int contactId = specs[localIndex].contactId;
			b3Contact* contact = b3Array_Get( world->contacts, contactId );
			B3_ASSERT( contact->contactId == contactId );

			int indexA = b3DecodeAwakeIndex( contact->encodedBodySimA );
			int indexB = b3DecodeAwakeIndex( contact->encodedBodySimB );

#if B3_ENABLE_VALIDATION
			{
				b3Body* bodyA = b3Array_Get( world->bodies, contact->edges[0].bodyId );
				b3Body* bodyB = b3Array_Get( world->bodies, contact->edges[1].bodyId );
				B3_ASSERT( contact->encodedBodySimA == b3EncodeBodySimIndex( bodyA ) );
				B3_ASSERT( contact->encodedBodySimB == b3EncodeBodySimIndex( bodyB ) );
			}
#endif

			// Body A data
			float mA;
			b3Matrix3 iA;

			if ( indexA == B3_NULL_INDEX )
			{
				mA = 0.0f;
				iA = b3Mat3_zero;
			}
			else
			{
				b3BodySim* simA = bodySims + indexA;
				mA = simA->invMass;
				iA = simA->invInertiaWorld;
			}

			// Body B data
			float mB;
			b3Matrix3 iB;

			if ( indexB == B3_NULL_INDEX )
			{
				mB = 0.0f;
				iB = b3Mat3_zero;
			}
			else
			{
				b3BodySim* simB = bodySims + indexB;
				mB = simB->invMass;
				iB = simB->invInertiaWorld;
			}

			int manifoldCount = contact->manifoldCount;
			contactConstraint->contact = contact;
			contactConstraint->manifoldCount = manifoldCount;
			contactConstraint->indexA = indexA;
			contactConstraint->indexB = indexB;
			contactConstraint->invIA = iA;
			contactConstraint->invMassA = mA;
			contactConstraint->invIB = iB;
			contactConstraint->invMassB = mB;
			contactConstraint->rollingMass = b3InvertMatrix( b3AddMM( iA, iB ) );
			contactConstraint->softness =
				( contact->flags & b3_contactStaticFlag ) != 0 ? context->staticSoftness : context->contactSoftness;
			contactConstraint->friction = contact->friction;
			contactConstraint->restitution = contact->restitution;
			contactConstraint->rollingResistance = contact->rollingResistance;

			// Crush zone: the weaker of the two shapes gives way, over the depth of both
			{
				const b3ShapeCrush crushA = b3Array_Get( world->shapes, contact->shapeIdA )->crush;
				const b3ShapeCrush crushB = b3Array_Get( world->shapes, contact->shapeIdB )->crush;
				bool againstStatic = ( contact->flags & b3_contactStaticFlag ) != 0;
				float force = 0.0f;
				float depth = 0.0f;
				float rebound = 0.0f;
				if ( crushA.force > 0.0f )
				{
					force = crushA.force;
					depth = crushA.depth;
					rebound = crushA.reboundSpeed;
				}

				if ( crushB.force > 0.0f )
				{
					force = force > 0.0f ? b3MinFloat( force, crushB.force ) : crushB.force;
					depth += crushB.depth;
					rebound = b3MaxFloat( rebound, crushB.reboundSpeed );
				}

				contactConstraint->crushImpulse = force * context->h;
				contactConstraint->crushDepth = depth;
				contactConstraint->crushRebound = rebound;
				contactConstraint->crushLevel = force > 0.0f && againstStatic == false;

				// What a crush zone gives back is its rebound speed, not a share of the speed it was hit with
				if ( force > 0.0f )
				{
					contactConstraint->restitution = 0.0f;
				}
			}

			// Only sample contact point normal velocity if needed.
			bool haveRestitution = contactConstraint->restitution > 0.0f;
			bool hitEvents = ( contact->flags & b3_simEnableHitEvent ) != 0;
			bool sampleVelocity = haveRestitution || hitEvents;
			anyRestitution = anyRestitution || haveRestitution;

			b3Vec3 vA = b3Vec3_zero;
			b3Vec3 wA = b3Vec3_zero;
			b3Vec3 vB = b3Vec3_zero;
			b3Vec3 wB = b3Vec3_zero;

			if ( sampleVelocity )
			{
				if ( indexA != B3_NULL_INDEX )
				{
					vA = states[indexA].linearVelocity;
					wA = states[indexA].angularVelocity;
				}

				if ( indexB != B3_NULL_INDEX )
				{
					vB = states[indexB].linearVelocity;
					wB = states[indexB].angularVelocity;
				}
			}

			b3ManifoldConstraint* manifoldConstraints = manifoldBase + specs[localIndex].manifoldStart;
			contactConstraint->constraints = manifoldConstraints;

			for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
			{
				b3Manifold* manifold = contact->manifolds + manifoldIndex;
				b3ManifoldConstraint* constraint = manifoldConstraints + manifoldIndex;
				int pointCount = manifold->pointCount;
				b3Vec3 normal = manifold->normal;
				b3Vec3 tangent1 = b3Perp( normal );
				b3Vec3 tangent2 = b3Cross( tangent1, normal );

				constraint->pointCount = pointCount;
				constraint->normal = normal;
				constraint->tangent1 = tangent1;
				constraint->tangent2 = tangent2;

				// Stiffer for static contacts to avoid bodies getting pushed through the ground
				constraint->tangentVelocity1 = b3Dot( contact->tangentVelocity, constraint->tangent1 );
				constraint->tangentVelocity2 = b3Dot( contact->tangentVelocity, constraint->tangent2 );

				b3Vec3 centerA = b3Vec3_zero;
				b3Vec3 centerB = b3Vec3_zero;
				float totalFrictionWeight = 0.0f;

				for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
				{
					b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

					// Copy data from manifold point
					b3ManifoldPoint* mp = manifold->points + pointIndex;
					cp->rA = mp->anchorA;
					cp->rB = mp->anchorB;

					float s = mp->separation;
					cp->baseSeparation = s - b3Dot( b3Sub( cp->rB, cp->rA ), normal );
					cp->normalImpulse = warmStartScale * mp->normalImpulse;
					cp->totalNormalImpulse = 0.0f;
					cp->restitutionImpulse = 0.0f;

					b3Vec3 rA = cp->rA;
					b3Vec3 rB = cp->rB;

					b3Vec3 rnA = b3Cross( rA, normal );
					b3Vec3 rnB = b3Cross( rB, normal );
					float kNormal = mA + mB + b3Dot( rnA, b3MulMV( iA, rnA ) ) + b3Dot( rnB, b3MulMV( iB, rnB ) );
					cp->normalMass = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;

					// Only compute the normal velocity terms if needed.
					if ( sampleVelocity )
					{
						b3Vec3 vrA = b3Add( vA, b3Cross( wA, rA ) );
						b3Vec3 vrB = b3Add( vB, b3Cross( wB, rB ) );
						float vn = b3Dot( normal, b3Sub( vrB, vrA ) );

						cp->relativeVelocity = vn;
						mp->normalVelocity = hitEvents ? vn : 0.0f;
					}
					else
					{
						cp->relativeVelocity = 0.0f;
						mp->normalVelocity = 0.0f;
					}

					// C0 friction center decay. Needed to prevent spinning top drift (GyroscopicPrecession sample).
					// Contacts with separation greater than twice the speculative distance only matter for CCD and
					// should not contribute to the friction center. They are not important for jitter reduction. Closer
					// points may begin to touch on and off, so the friction center needs to move smoothly.
					// Epsilon to avoid a branch below (or divide by zero). Small enough to get washed out normally.
					// 
					// Dirk suggested to weight the points by their normal impulse. This would use the total impulse from
					// the previous time step. I suspect this could jump around if the active point set jitters, leading
					// to a limit cycle.
					float weight = b3ClampFloat( 2.0f - s * invTau, B3_MIN_FRICTION_WEIGHT, 1.0f );
					centerA = b3MulAdd( centerA, weight, rA );
					centerB = b3MulAdd( centerB, weight, rB );
					totalFrictionWeight += weight;
				}

				float invWeight = 1.0f / totalFrictionWeight;
				centerA = b3MulSV( invWeight, centerA );
				centerB = b3MulSV( invWeight, centerB );
				constraint->centerA = centerA;
				constraint->centerB = centerB;

				for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
				{
					b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
					cp->leverArm = b3Distance( cp->rA, centerA );
				}

				{
					b3Vec3 sumA = b3Vec3_zero;
					b3Vec3 sumB = b3Vec3_zero;
					float sumBase = 0.0f;
					float minSeparation = FLT_MAX, maxSeparation = -FLT_MAX;
					for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
					{
						b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
						sumA = b3Add( sumA, cp->rA );
						sumB = b3Add( sumB, cp->rB );
						sumBase += cp->baseSeparation;
						float separation = cp->baseSeparation + b3Dot( b3Sub( cp->rB, cp->rA ), normal );
						minSeparation = b3MinFloat( minSeparation, separation );
						maxSeparation = b3MaxFloat( maxSeparation, separation );
					}

					// See b3PrepareConstraintW: only a manifold whose points lie about level with each other.
					b3Vec3 meanA = b3MulSV( 1.0f / pointCount, sumA );
					float reach = 0.0f;
					for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
					{
						reach = b3MaxFloat( reach, b3Distance( constraint->points[pointIndex].rA, meanA ) );
					}
					bool level = maxSeparation - minSeparation < b3MaxFloat( B3_LINEAR_SLOP, 0.1f * reach );

					float invCount = pointCount > 1 ? 1.0f / pointCount : 0.0f;
					constraint->normalCenterA = b3MulSV( invCount, sumA );
					constraint->normalCenterB = b3MulSV( invCount, sumB );
					constraint->normalCenterBaseSeparation = invCount * sumBase;

					b3Vec3 unA = b3Cross( constraint->normalCenterA, normal );
					b3Vec3 unB = b3Cross( constraint->normalCenterB, normal );
					float k = mA + mB + b3Dot( unA, b3MulMV( iA, unA ) ) + b3Dot( unB, b3MulMV( iB, unB ) );
					constraint->normalCenterMass = pointCount > 1 && level && k > 0.0f ? 1.0f / k : 0.0f;
				}

				b3Vec3 rtA1 = b3Cross( centerA, tangent1 );
				b3Vec3 rtA2 = b3Cross( centerA, tangent2 );
				b3Vec3 rtB1 = b3Cross( centerB, tangent1 );
				b3Vec3 rtB2 = b3Cross( centerB, tangent2 );

				{
					b3Matrix2 k;
					k.cx.x = mA + mB + b3Dot( rtA1, b3MulMV( iA, rtA1 ) ) + b3Dot( rtB1, b3MulMV( iB, rtB1 ) );
					k.cy.y = mA + mB + b3Dot( rtA2, b3MulMV( iA, rtA2 ) ) + b3Dot( rtB2, b3MulMV( iB, rtB2 ) );
					k.cx.y = k.cy.x = b3Dot( rtA1, b3MulMV( iA, rtA2 ) ) + b3Dot( rtB1, b3MulMV( iB, rtB2 ) );

					constraint->tangentMass = b3Invert2( k );
					constraint->frictionImpulse.x = warmStartScale * b3Dot( manifold->frictionImpulse, tangent1 );
					constraint->frictionImpulse.y = warmStartScale * b3Dot( manifold->frictionImpulse, tangent2 );
				}

				{
					float k = b3Dot( normal, b3MulMV( b3AddMM( iA, iB ), normal ) );
					constraint->twistMass = k > 0.0f ? 1.0f / k : 0.0f;
					constraint->twistImpulse = warmStartScale * manifold->twistImpulse;
				}

				{
					constraint->rollingImpulse = b3MulSV( warmStartScale, manifold->rollingImpulse );
				}
			}
		}

		// Advance to next color
		colorIndex += 1;
	}

	if ( anyRestitution )
	{
		b3AtomicStoreInt( &context->anyRestitution, 1 );
	}

	b3TracyCZoneEnd( prepare_contact );
}

void b3WarmStartContacts_Mesh( b3SolverBlock block, b3StepContext* context )
{
	b3World* world = context->world;
	b3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	b3SolverSet* awakeSet = b3Array_Get( world->solverSets, b3_awakeSet );
	b3BodyState* states = awakeSet->bodyStates.data;
	b3ContactConstraint* constraints = color->contactConstraints;

	// This is a dummy state to represent a static body because static bodies don't have a solver body.
	b3BodyState dummyState = b3_identityBodyState;

	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	for ( int constraintIndex = startIndex; constraintIndex < endIndex; ++constraintIndex )
	{
		const b3ContactConstraint* contactConstraint = constraints + constraintIndex;

		b3Vec3 linearImpulse = b3Vec3_zero;
		b3Vec3 angularImpulseA = b3Vec3_zero;
		b3Vec3 angularImpulseB = b3Vec3_zero;

		int manifoldCount = contactConstraint->manifoldCount;
		for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
		{
			b3ManifoldConstraint* constraint = contactConstraint->constraints + manifoldIndex;

			// Normal impulses
			b3Vec3 normal = constraint->normal;
			float totalNormalImpulse = 0.0f;
			b3Vec3 momentA = b3Vec3_zero;
			b3Vec3 momentB = b3Vec3_zero;

			int pointCount = constraint->pointCount;
			for ( int j = 0; j < pointCount; ++j )
			{
				const b3ManifoldConstraintPoint* cp = constraint->points + j;

				// fixed anchors
				totalNormalImpulse += cp->normalImpulse;
				momentA = b3MulAdd( momentA, cp->normalImpulse, cp->rA );
				momentB = b3MulAdd( momentB, cp->normalImpulse, cp->rB );
			}

			// Central friction
			b3Vec3 frictionImpulse = b3MulSV( constraint->frictionImpulse.x, constraint->tangent1 );
			frictionImpulse = b3MulAdd( frictionImpulse, constraint->frictionImpulse.y, constraint->tangent2 );

			linearImpulse = b3Add( linearImpulse, b3MulAdd( frictionImpulse, totalNormalImpulse, normal ) );

			// Central twist friction
			b3Vec3 twistImpulse = b3MulSV( constraint->twistImpulse, normal );

			b3Vec3 angularA =
				b3Add( b3Add( b3Cross( momentA, normal ), b3Cross( constraint->centerA, frictionImpulse ) ), twistImpulse );
			b3Vec3 angularB =
				b3Add( b3Add( b3Cross( momentB, normal ), b3Cross( constraint->centerB, frictionImpulse ) ), twistImpulse );

			// Rolling resistance
			angularImpulseA = b3Add( angularImpulseA, b3Add( angularA, constraint->rollingImpulse ) );
			angularImpulseB = b3Add( angularImpulseB, b3Add( angularB, constraint->rollingImpulse ) );
		}

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		b3BodyState* stateA = indexA == B3_NULL_INDEX ? &dummyState : states + indexA;
		b3BodyState* stateB = indexB == B3_NULL_INDEX ? &dummyState : states + indexB;

		if ( stateA->flags & b3_dynamicFlag )
		{
			stateA->linearVelocity = b3MulSub( stateA->linearVelocity, contactConstraint->invMassA, linearImpulse );
			stateA->angularVelocity = b3Sub( stateA->angularVelocity, b3MulMV( contactConstraint->invIA, angularImpulseA ) );
		}

		if ( stateB->flags & b3_dynamicFlag )
		{
			stateB->linearVelocity = b3MulAdd( stateB->linearVelocity, contactConstraint->invMassB, linearImpulse );
			stateB->angularVelocity = b3Add( stateB->angularVelocity, b3MulMV( contactConstraint->invIB, angularImpulseB ) );
		}
	}
}

// The most normal impulse a point of a contact with a crush zone may hold in this pass (see
// b3ShapeCrush): the zone's impulse shared by the points that push, those that overlap or would by
// the end of the sub-step. FLT_MAX for a rigid contact. A point about to go deeper than the zone
// takes what stops it there instead (see the callers).
static float b3CrushPointImpulse( const b3ContactConstraint* contactConstraint, b3Vec3 dp, b3Quat dqA, b3Quat dqB, b3Vec3 vA,
								  b3Vec3 wA, b3Vec3 vB, b3Vec3 wB, float inv_h )
{
	if ( contactConstraint->crushImpulse == 0.0f )
	{
		return FLT_MAX;
	}

	int pushing = 0;
	for ( int j = 0; j < contactConstraint->manifoldCount; ++j )
	{
		const b3ManifoldConstraint* constraint = contactConstraint->constraints + j;
		b3Vec3 normal = constraint->normal;
		for ( int pointIndex = 0; pointIndex < constraint->pointCount; ++pointIndex )
		{
			const b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
			b3Vec3 ds = b3Add( dp, b3Sub( b3RotateVector( dqB, cp->rB ), b3RotateVector( dqA, cp->rA ) ) );
			float s = b3Dot( ds, normal ) + cp->baseSeparation;
			b3Vec3 vrA = b3Add( vA, b3Cross( wA, cp->rA ) );
			b3Vec3 vrB = b3Add( vB, b3Cross( wB, cp->rB ) );
			float vn = b3Dot( b3Sub( vrB, vrA ), normal );
			if ( cp->normalMass > 0.0f && ( s <= 0.0f || vn + s * inv_h < 0.0f || cp->normalImpulse > 0.0f ) )
			{
				pushing += 1;
			}
		}
	}

	return contactConstraint->crushImpulse / (float)b3MaxInt( pushing, 1 );
}

// See b3SolveNormalCenterW: the normal impulse at the manifold's normal center, shared alike by its
// points and added to their accumulated impulses, solved before the points.
static void b3SolveNormalCenter( b3ManifoldConstraint* constraint, const b3ContactConstraint* contactConstraint, b3Vec3 dp,
								 b3Quat dqA, b3Quat dqB, float inv_h, bool soft, b3Softness softness, float contactSpeed,
								 float crushPoint, b3Vec3* vA, b3Vec3* wA, b3Vec3* vB, b3Vec3* wB )
{
	int pointCount = constraint->pointCount;
	if ( pointCount < 2 || constraint->normalCenterMass == 0.0f )
	{
		return;
	}

	float totalImpulse = 0.0f;
	float minImpulse = FLT_MAX;
	float maxImpulse = 0.0f;
	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		float impulse = constraint->points[pointIndex].normalImpulse;
		totalImpulse += impulse;
		minImpulse = b3MinFloat( minImpulse, impulse );
		maxImpulse = b3MaxFloat( maxImpulse, impulse );
	}

	b3Vec3 normal = constraint->normal;
	b3Vec3 rA = constraint->normalCenterA;
	b3Vec3 rB = constraint->normalCenterB;
	b3Vec3 ds = b3Add( dp, b3Sub( b3RotateVector( dqB, rB ), b3RotateVector( dqA, rA ) ) );
	float s = b3Dot( ds, normal ) + constraint->normalCenterBaseSeparation;

	float velocityBias, massScale = 1.0f, impulseScale = 0.0f;
	if ( s > 0.0f )
	{
		velocityBias = s * inv_h;
	}
	else if ( soft )
	{
		velocityBias = b3MaxFloat( softness.massScale * softness.biasRate * s, -contactSpeed );
		massScale = softness.massScale;
		impulseScale = softness.impulseScale;
	}
	else
	{
		velocityBias = 0.0f;

		// A crush zone keeps the speed it pushes the shapes apart with, see b3SolveContacts_Mesh
		if ( contactConstraint->crushRebound > 0.0f && s < -B3_LINEAR_SLOP )
		{
			velocityBias =
				b3MaxFloat( softness.massScale * softness.biasRate * ( s + B3_LINEAR_SLOP ), -contactConstraint->crushRebound );
		}
	}

	b3Vec3 vrA = b3Add( *vA, b3Cross( *wA, rA ) );
	b3Vec3 vrB = b3Add( *vB, b3Cross( *wB, rB ) );
	float vn = b3Dot( b3Sub( vrB, vrA ), normal );
	float centerImpulse = -constraint->normalCenterMass * ( massScale * vn + velocityBias ) - impulseScale * totalImpulse;
	float share = b3MaxFloat( centerImpulse / pointCount, -minImpulse );

	// A crush zone holds each point to its share of the zone's impulse, or the center to what keeps
	// it from ending the sub-step deeper than the zone, if that is more: as for the points, but
	// shared alike, so the stop at the end of the zone does not turn the body
	if ( crushPoint < FLT_MAX )
	{
		// Leveled points differ to hold the faces level (see b3LevelCrushPoints): the zone caps
		// their mean, not the largest
		float held = contactConstraint->crushLevel ? totalImpulse / pointCount : maxImpulse;
		float room = b3MaxFloat( s + contactConstraint->crushDepth, 0.0f );
		float rigidShare = -constraint->normalCenterMass * ( vn + room * inv_h ) / pointCount;
		share = b3MinFloat( share, b3MaxFloat( crushPoint - held, rigidShare ) );
		share = b3MaxFloat( share, -minImpulse );
	}

	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		constraint->points[pointIndex].normalImpulse += share;
	}

	b3Vec3 P = b3MulSV( share * pointCount, normal );
	*vA = b3MulSub( *vA, contactConstraint->invMassA, P );
	*wA = b3Sub( *wA, b3MulMV( contactConstraint->invIA, b3Cross( rA, P ) ) );
	*vB = b3MulAdd( *vB, contactConstraint->invMassB, P );
	*wB = b3Add( *wB, b3MulMV( contactConstraint->invIB, b3Cross( rB, P ) ) );
}

// Merged normal and friction loops. This is much more stable for the Jenga stack.
// Solve the non-penetration constraints with the soft bias. No friction and no restitution.
static void b3LevelCrushPoints( b3ManifoldConstraint* constraint, const b3ContactConstraint* contactConstraint, b3Vec3 dp,
								b3Quat dqA, b3Quat dqB, float inv_h, bool soft, b3Softness softness, float pushSpeed,
								float crushPoint, b3Vec3* vA, b3Vec3* wA, b3Vec3* vB, b3Vec3* wB, float* totalNormalImpulse,
								float* totalTwistLimit );

void b3PushContacts_Mesh( b3SolverBlock block, b3StepContext* context )
{
	b3World* world = context->world;
	b3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	b3ContactConstraint* contactConstraints = color->contactConstraints;
	b3BodyState* states = context->states;

	// This is a dummy state to represent a static body because static bodies have no solver body.
	b3BodyState dummyState = b3_identityBodyState;

	// The last block might not be full
	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	float inv_h = context->inv_h;
	const float contactSpeed = context->world->contactSpeed;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		b3ContactConstraint* contactConstraint = contactConstraints + i;
		int manifoldCount = contactConstraint->manifoldCount;

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		float mA = contactConstraint->invMassA;
		b3Matrix3 iA = contactConstraint->invIA;
		float mB = contactConstraint->invMassB;
		b3Matrix3 iB = contactConstraint->invIB;

		b3BodyState* stateA = indexA == B3_NULL_INDEX ? &dummyState : states + indexA;
		b3Vec3 vA = stateA->linearVelocity;
		b3Vec3 wA = stateA->angularVelocity;
		b3Quat dqA = stateA->deltaRotation;

		b3BodyState* stateB = indexB == B3_NULL_INDEX ? &dummyState : states + indexB;
		b3Vec3 vB = stateB->linearVelocity;
		b3Vec3 wB = stateB->angularVelocity;
		b3Quat dqB = stateB->deltaRotation;

		b3Vec3 dp = b3Sub( stateB->deltaPosition, stateA->deltaPosition );
		b3Softness softness = contactConstraint->softness;

		// Crush zone: the points share its force, and push apart no faster than its rebound speed
		float crushPoint = b3CrushPointImpulse( contactConstraint, dp, dqA, dqB, vA, wA, vB, wB, inv_h );
		float crushDepth = contactConstraint->crushDepth;
		float pushSpeed = contactConstraint->crushRebound > 0.0f ? b3MinFloat( contactSpeed, contactConstraint->crushRebound )
																 : contactSpeed;

		for ( int j = 0; j < manifoldCount; ++j )
		{
			b3ManifoldConstraint* constraint = contactConstraint->constraints + j;

			int pointCount = constraint->pointCount;
			b3Vec3 normal = constraint->normal;

			b3SolveNormalCenter( constraint, contactConstraint, dp, dqA, dqB, inv_h, true, softness, pushSpeed, crushPoint, &vA,
								 &wA, &vB, &wB );

			if ( contactConstraint->crushLevel && pointCount >= 2 )
			{
				float unusedTotal = 0.0f, unusedTwist = 0.0f;
				b3LevelCrushPoints( constraint, contactConstraint, dp, dqA, dqB, inv_h, true, softness, pushSpeed, crushPoint, &vA,
									&wA, &vB, &wB, &unusedTotal, &unusedTwist );
				continue;
			}

			for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
			{
				b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

				// Fixed anchor points for applying impulses
				b3Vec3 rA = cp->rA;
				b3Vec3 rB = cp->rB;

				// compute current separation
				// this is subject to round-off error if the anchor is far from the body center of mass
				b3Vec3 ds = b3Add( dp, b3Sub( b3RotateVector( dqB, rB ), b3RotateVector( dqA, rA ) ) );
				float s = b3Dot( ds, normal ) + cp->baseSeparation;

				float velocityBias;
				float massScale;
				float impulseScale;
				if ( s > 0.0f )
				{
					// speculative bias is positive
					velocityBias = s * inv_h;
					massScale = 1.0f;
					impulseScale = 0.0f;
				}
				else
				{
					// overlap bias is negative
					velocityBias = b3MaxFloat( softness.massScale * softness.biasRate * s, -pushSpeed );
					massScale = softness.massScale;
					impulseScale = softness.impulseScale;
				}

				// relative normal velocity at contact
				b3Vec3 vrA = b3Add( vA, b3Cross( wA, rA ) );
				b3Vec3 vrB = b3Add( vB, b3Cross( wB, rB ) );
				float vn = b3Dot( b3Sub( vrB, vrA ), normal );

				// incremental normal impulse
				float deltaImpulse = -cp->normalMass * ( massScale * vn + velocityBias ) - impulseScale * cp->normalImpulse;

				// clamp the accumulated impulse: a crush zone holds it to its share, or to what keeps
				// the point from ending the sub-step deeper than the zone, if that is more
				float maxImpulse = FLT_MAX;
				if ( crushPoint < FLT_MAX )
				{
					float room = b3MaxFloat( s + crushDepth, 0.0f );
					float rigidImpulse = cp->normalImpulse - cp->normalMass * ( vn + room * inv_h );
					maxImpulse = b3MaxFloat( crushPoint, rigidImpulse );
				}
				float newImpulse = b3ClampFloat( cp->normalImpulse + deltaImpulse, 0.0f, maxImpulse );
				deltaImpulse = newImpulse - cp->normalImpulse;
				cp->normalImpulse = newImpulse;

				// apply normal impulse
				b3Vec3 P = b3MulSV( deltaImpulse, normal );
				vA = b3MulSub( vA, mA, P );
				wA = b3Sub( wA, b3MulMV( iA, b3Cross( rA, P ) ) );

				vB = b3MulAdd( vB, mB, P );
				wB = b3Add( wB, b3MulMV( iB, b3Cross( rB, P ) ) );
			}
		}

		if ( stateA->flags & b3_dynamicFlag )
		{
			stateA->linearVelocity = vA;
			stateA->angularVelocity = wA;
		}

		if ( stateB->flags & b3_dynamicFlag )
		{
			stateB->linearVelocity = vB;
			stateB->angularVelocity = wB;
		}
	}
}

// The points of a manifold of a crush zone between two moving bodies (see crushLevel): each takes
// the change a rigid point would, less the mean of the changes, so they move impulse between them
// and leave the total, which the center holds to the zone's force (see b3SolveNormalCenter), as it
// was. A crushing face pushes harder where it is pushed in further: the two bodies do not turn
// against each other across it, as they would if the points shared the force alike, which puts it
// at their middle, at bumper height, well above a car's center of mass. Changes are found for all
// points first and then applied (Jacobi), so that they sum to zero. `soft` is the pushing pass,
// with the contact softness, and otherwise the relax pass, whose totals are kept for friction.
static void b3LevelCrushPoints( b3ManifoldConstraint* constraint, const b3ContactConstraint* contactConstraint, b3Vec3 dp,
								b3Quat dqA, b3Quat dqB, float inv_h, bool soft, b3Softness softness, float pushSpeed,
								float crushPoint, b3Vec3* vA, b3Vec3* wA, b3Vec3* vB, b3Vec3* wB, float* totalNormalImpulse,
								float* totalTwistLimit )
{
	int pointCount = constraint->pointCount;
	B3_ASSERT( 2 <= pointCount && pointCount <= B3_MAX_MANIFOLD_POINTS );
	b3Vec3 normal = constraint->normal;
	float mA = contactConstraint->invMassA;
	b3Matrix3 iA = contactConstraint->invIA;
	float mB = contactConstraint->invMassB;
	b3Matrix3 iB = contactConstraint->invIB;
	float crushRebound = contactConstraint->crushRebound;
	float pushRate = softness.massScale * softness.biasRate;

	float change[B3_MAX_MANIFOLD_POINTS];
	float error[B3_MAX_MANIFOLD_POINTS];
	float relax[B3_MAX_MANIFOLD_POINTS];
	bool overlap[B3_MAX_MANIFOLD_POINTS];
	float meanChange = 0.0f;
	float meanError = 0.0f;
	float meanHeld = 0.0f;
	float meanRigid = 0.0f;
	int overlapCount = 0;
	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		const b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
		b3Vec3 ds = b3Add( dp, b3Sub( b3RotateVector( dqB, cp->rB ), b3RotateVector( dqA, cp->rA ) ) );
		float s = b3Dot( ds, normal ) + cp->baseSeparation;
		overlap[pointIndex] = s <= 0.0f;

		float velocityBias, massScale = 1.0f, impulseScale = 0.0f;
		if ( s > 0.0f )
		{
			velocityBias = s * inv_h;
		}
		else if ( soft )
		{
			velocityBias = b3MaxFloat( pushRate * s, -pushSpeed );
			massScale = softness.massScale;
			impulseScale = softness.impulseScale;
		}
		else
		{
			velocityBias = 0.0f;
			if ( crushRebound > 0.0f && s < -B3_LINEAR_SLOP )
			{
				velocityBias = b3MaxFloat( pushRate * ( s + B3_LINEAR_SLOP ), -crushRebound );
			}
		}

		b3Vec3 vrA = b3Add( *vA, b3Cross( *wA, cp->rA ) );
		b3Vec3 vrB = b3Add( *vB, b3Cross( *wB, cp->rB ) );
		float vn = b3Dot( b3Sub( vrB, vrA ), normal );
		error[pointIndex] = massScale * vn + velocityBias;
		relax[pointIndex] = impulseScale * cp->normalImpulse;
		change[pointIndex] = -cp->normalMass * error[pointIndex] - relax[pointIndex];
		if ( overlap[pointIndex] )
		{
			meanChange += change[pointIndex];
			meanError += error[pointIndex];
			meanHeld += cp->normalImpulse;
			// what keeps the point from ending the sub-step deeper than the zone
			float room = b3MaxFloat( s + contactConstraint->crushDepth, 0.0f );
			meanRigid += -cp->normalMass * ( vn + room * inv_h );
			overlapCount += 1;
		}
	}
	float invOverlap = overlapCount > 0 ? 1.0f / overlapCount : 0.0f;
	meanChange *= invOverlap;
	meanError *= invOverlap;
	meanHeld *= invOverlap;
	meanRigid *= invOverlap;

	// What the points add to their mean, on top of moving impulse between them. Where the center
	// solves the manifold (see b3SolveNormalCenter) it does the adding, held to the zone's force,
	// and the points only give up what a rigid contact would not push, as when the approach has
	// stopped and the impulse warm started from the last step is too much: the center alone can
	// take away no more than its weakest point holds, and what stays would throw the bodies apart.
	// A manifold too tilted for the center adds here, held to the zone's force the same way, or to
	// what stops it at the end of the zone, if that is more. A change made at every point at once
	// moves the bodies up to as many times as far as one point's mass expects, so it is shared out:
	// half where it is only given up, a point's share where it adds.
	float meanAdded = 0.5f * b3MinFloat( meanChange, 0.0f );
	if ( constraint->normalCenterMass == 0.0f )
	{
		meanAdded = b3MinFloat( meanChange * invOverlap, b3MaxFloat( crushPoint - meanHeld, meanRigid * invOverlap ) );
	}

	// Only the points that overlap level against each other. One that does not yet is held off as
	// any point is: leveled with the others, its bias would turn the bodies to pull it in.
	// The impulse they move between them answers how much faster one point closes than the mean:
	// a turn of one body against the other. Points that close alike move none, whatever their
	// masses, which differ with their lever arms. Found together, the changes over-correct the
	// turn: each point's mass counts the other points as still, and a pair of opposite changes
	// turns the bodies up to twice as much as either alone, as at a corner far from the center of
	// mass. Half of each is never more than the turn.
	float meanTurn = 0.0f;
	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		if ( overlap[pointIndex] )
		{
			const b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
			change[pointIndex] = -cp->normalMass * ( error[pointIndex] - meanError ) - relax[pointIndex];
			meanTurn += change[pointIndex];
		}
	}
	meanTurn *= invOverlap;

	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		if ( overlap[pointIndex] )
		{
			change[pointIndex] = 0.5f * ( change[pointIndex] - meanTurn ) + meanAdded;
		}
	}

	// Past the mean they add, the overlapping points' changes sum to zero. One that would go below
	// zero is held at zero, and what that adds is taken back from the overlapping points that push.
	float added = 0.0f;
	int pushing = 0;
	float impulse[B3_MAX_MANIFOLD_POINTS];
	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		float oldImpulse = constraint->points[pointIndex].normalImpulse;
		float wanted = oldImpulse + change[pointIndex];
		if ( overlap[pointIndex] )
		{
			impulse[pointIndex] = b3MaxFloat( wanted, 0.0f );
			added += impulse[pointIndex] - wanted;
			pushing += impulse[pointIndex] > 0.0f ? 1 : 0;
		}
		else
		{
			// A point about to touch is capped by the zone as any crush point is (see
			// b3CrushPointImpulse): it would otherwise stop the whole approach at once
			impulse[pointIndex] = b3ClampFloat( wanted, 0.0f, crushPoint );
		}
	}

	float takeBack = pushing > 0 ? added / pushing : 0.0f;
	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
		float newImpulse = impulse[pointIndex];
		if ( overlap[pointIndex] && newImpulse > 0.0f )
		{
			newImpulse = b3MaxFloat( newImpulse - takeBack, 0.0f );
		}
		float deltaImpulse = newImpulse - cp->normalImpulse;
		cp->normalImpulse = newImpulse;
		if ( soft == false )
		{
			cp->totalNormalImpulse += newImpulse;
			*totalNormalImpulse += newImpulse;
			*totalTwistLimit += cp->leverArm * newImpulse;
		}

		b3Vec3 P = b3MulSV( deltaImpulse, normal );
		*vA = b3MulSub( *vA, mA, P );
		*wA = b3Sub( *wA, b3MulMV( iA, b3Cross( cp->rA, P ) ) );
		*vB = b3MulAdd( *vB, mB, P );
		*wB = b3Add( *wB, b3MulMV( iB, b3Cross( cp->rB, P ) ) );
	}
}

// Solve contacts: normal, friction and rolling resistance.
void b3SolveContacts_Mesh( b3SolverBlock block, b3StepContext* context )
{
	b3World* world = context->world;
	b3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	b3ContactConstraint* contactConstraints = color->contactConstraints;
	b3BodyState* states = context->states;

	// This is a dummy state to represent a static body because static bodies have no solver body.
	b3BodyState dummyState = b3_identityBodyState;

	// The last block might not be full
	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	float inv_h = context->inv_h;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		b3ContactConstraint* contactConstraint = contactConstraints + i;
		int manifoldCount = contactConstraint->manifoldCount;

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		float mA = contactConstraint->invMassA;
		b3Matrix3 iA = contactConstraint->invIA;
		float mB = contactConstraint->invMassB;
		b3Matrix3 iB = contactConstraint->invIB;

		b3BodyState* stateA = indexA == B3_NULL_INDEX ? &dummyState : states + indexA;
		b3Vec3 vA = stateA->linearVelocity;
		b3Vec3 wA = stateA->angularVelocity;
		b3Quat dqA = stateA->deltaRotation;

		b3BodyState* stateB = indexB == B3_NULL_INDEX ? &dummyState : states + indexB;
		b3Vec3 vB = stateB->linearVelocity;
		b3Vec3 wB = stateB->angularVelocity;
		b3Quat dqB = stateB->deltaRotation;

		b3Vec3 dp = b3Sub( stateB->deltaPosition, stateA->deltaPosition );
		float friction = contactConstraint->friction;
		float rollingResistance = contactConstraint->rollingResistance;

		// Crush zone: the points share its force. Once the approach has stopped, the shapes keep the
		// speed they are pushed apart with, up to the rebound speed, where a rigid contact gives it up.
		float crushPoint = b3CrushPointImpulse( contactConstraint, dp, dqA, dqB, vA, wA, vB, wB, inv_h );
		float crushDepth = contactConstraint->crushDepth;
		float crushRebound = contactConstraint->crushRebound;
		float pushRate = contactConstraint->softness.massScale * contactConstraint->softness.biasRate;

		for ( int j = 0; j < manifoldCount; ++j )
		{
			b3ManifoldConstraint* constraint = contactConstraint->constraints + j;

			int pointCount = constraint->pointCount;
			b3Vec3 normal = constraint->normal;

			b3SolveNormalCenter( constraint, contactConstraint, dp, dqA, dqB, inv_h, false, contactConstraint->softness, 0.0f,
								 crushPoint, &vA, &wA, &vB, &wB );

			float totalNormalImpulse = 0.0f;
			float totalTwistLimit = 0.0f;

			// A crush zone between two moving bodies levels its points instead (see b3LevelCrushPoints)
			int scalarPoints = pointCount;
			if ( contactConstraint->crushLevel && pointCount >= 2 )
			{
				b3LevelCrushPoints( constraint, contactConstraint, dp, dqA, dqB, inv_h, false, contactConstraint->softness, 0.0f,
									crushPoint, &vA, &wA, &vB, &wB, &totalNormalImpulse, &totalTwistLimit );
				scalarPoints = 0;
			}

			for ( int pointIndex = 0; pointIndex < scalarPoints; ++pointIndex )
			{
				b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

				// Fixed anchor points for applying impulses
				b3Vec3 rA = cp->rA;
				b3Vec3 rB = cp->rB;

				// compute current separation
				// this is subject to round-off error if the anchor is far from the body center of mass
				b3Vec3 ds = b3Add( dp, b3Sub( b3RotateVector( dqB, rB ), b3RotateVector( dqA, rA ) ) );
				float s = b3Dot( ds, normal ) + cp->baseSeparation;

				// speculative bias, zero when overlapped
				float velocityBias = s > 0.0f ? s * inv_h : 0.0f;
				if ( crushRebound > 0.0f && s < -B3_LINEAR_SLOP )
				{
					velocityBias = b3MaxFloat( pushRate * ( s + B3_LINEAR_SLOP ), -crushRebound );
				}

				// relative normal velocity at contact
				b3Vec3 vrA = b3Add( vA, b3Cross( wA, rA ) );
				b3Vec3 vrB = b3Add( vB, b3Cross( wB, rB ) );
				float vn = b3Dot( b3Sub( vrB, vrA ), normal );

				// incremental normal impulse
				float deltaImpulse = -cp->normalMass * ( vn + velocityBias );

				// clamp the accumulated impulse: a crush zone holds it to its share, or to what keeps
				// the point from ending the sub-step deeper than the zone, if that is more
				float maxImpulse = FLT_MAX;
				if ( crushPoint < FLT_MAX )
				{
					float room = b3MaxFloat( s + crushDepth, 0.0f );
					float rigidImpulse = cp->normalImpulse - cp->normalMass * ( vn + room * inv_h );
					maxImpulse = b3MaxFloat( crushPoint, rigidImpulse );
				}
				float newImpulse = b3ClampFloat( cp->normalImpulse + deltaImpulse, 0.0f, maxImpulse );
				deltaImpulse = newImpulse - cp->normalImpulse;
				cp->normalImpulse = newImpulse;
				cp->totalNormalImpulse += newImpulse;
				totalNormalImpulse += newImpulse;
				totalTwistLimit += cp->leverArm * newImpulse;

				// apply normal impulse
				b3Vec3 P = b3MulSV( deltaImpulse, normal );
				vA = b3MulSub( vA, mA, P );
				wA = b3Sub( wA, b3MulMV( iA, b3Cross( rA, P ) ) );

				vB = b3MulAdd( vB, mB, P );
				wB = b3Add( wB, b3MulMV( iB, b3Cross( rB, P ) ) );
			}

			// Central twist friction
			{
				float twistSpeed = b3Dot( constraint->normal, b3Sub( wB, wA ) );
				float maxImpulse = friction * totalTwistLimit;
				float deltaImpulse = -constraint->twistMass * twistSpeed;
				float oldImpulse = constraint->twistImpulse;
				constraint->twistImpulse = b3ClampFloat( oldImpulse + deltaImpulse, -maxImpulse, maxImpulse );
				deltaImpulse = constraint->twistImpulse - oldImpulse;

				wA = b3Sub( wA, b3MulMV( iA, b3MulSV( deltaImpulse, constraint->normal ) ) );
				wB = b3Add( wB, b3MulMV( iB, b3MulSV( deltaImpulse, constraint->normal ) ) );
			}

			// Rolling resistance
			if ( rollingResistance > 0.0f )
			{
				b3Vec3 deltaImpulse = b3Neg( b3MulMV( contactConstraint->rollingMass, b3Sub( wB, wA ) ) );
				b3Vec3 oldImpulse = constraint->rollingImpulse;
				constraint->rollingImpulse = b3Add( oldImpulse, deltaImpulse );

				float maxImpulse = rollingResistance * totalNormalImpulse;
				float magSqr = b3Dot( constraint->rollingImpulse, constraint->rollingImpulse );
				if ( magSqr > maxImpulse * maxImpulse + FLT_EPSILON )
				{
					constraint->rollingImpulse = b3MulSV( maxImpulse / sqrtf( magSqr ), constraint->rollingImpulse );
				}

				deltaImpulse = b3Sub( constraint->rollingImpulse, oldImpulse );

				wA = b3Sub( wA, b3MulMV( iA, deltaImpulse ) );
				wB = b3Add( wB, b3MulMV( iB, deltaImpulse ) );
			}

			// Central friction
			{
				b3Vec3 tangent1 = constraint->tangent1;
				b3Vec3 tangent2 = constraint->tangent2;

				// Fixed anchor points for applying impulses
				b3Vec3 rA = constraint->centerA;
				b3Vec3 rB = constraint->centerB;

				// Relative tangent velocity at contact
				b3Vec3 vrA = b3Add( vA, b3Cross( wA, rA ) );
				b3Vec3 vrB = b3Add( vB, b3Cross( wB, rB ) );
				b3Vec3 vr = b3Sub( vrB, vrA );
				b3Vec2 vt = {
					b3Dot( vr, tangent1 ) - constraint->tangentVelocity1,
					b3Dot( vr, tangent2 ) - constraint->tangentVelocity2,
				};

				// Incremental tangent impulse
				b3Vec2 tm = b3MulMV2( constraint->tangentMass, vt );
				b3Vec2 deltaImpulse = { -tm.x, -tm.y };
				b3Vec2 newImpulse = {
					constraint->frictionImpulse.x + deltaImpulse.x,
					constraint->frictionImpulse.y + deltaImpulse.y,
				};

				float maxImpulse = friction * totalNormalImpulse;

				// Clamp the accumulated impulse
				float lengthSquared = b3Dot2( newImpulse, newImpulse );
				if ( lengthSquared > maxImpulse * maxImpulse )
				{
					float scale = maxImpulse / sqrtf( lengthSquared );
					newImpulse.x *= scale;
					newImpulse.y *= scale;
				}
				deltaImpulse = b3Sub2( newImpulse, constraint->frictionImpulse );
				constraint->frictionImpulse = newImpulse;

				// Apply delta impulse
				b3Vec3 P = b3Blend2( deltaImpulse.x, tangent1, deltaImpulse.y, tangent2 );
				vA = b3MulSub( vA, mA, P );
				wA = b3Sub( wA, b3MulMV( iA, b3Cross( rA, P ) ) );
				vB = b3MulAdd( vB, mB, P );
				wB = b3Add( wB, b3MulMV( iB, b3Cross( rB, P ) ) );
			}
		}

		if ( stateA->flags & b3_dynamicFlag )
		{
			stateA->linearVelocity = vA;
			stateA->angularVelocity = wA;
		}

		if ( stateB->flags & b3_dynamicFlag )
		{
			stateB->linearVelocity = vB;
			stateB->angularVelocity = wB;
		}
	}
}

// See b3ApplyRestitutionCenterW: the restitution impulse at the manifold's normal center, shared
// alike by its points, before them, when the manifold lands as a whole.
static void b3ApplyRestitutionCenter( b3ManifoldConstraint* constraint, const b3ContactConstraint* contactConstraint,
									  float restitution, float threshold, b3Vec3* vA, b3Vec3* wA, b3Vec3* vB, b3Vec3* wB )
{
	int pointCount = constraint->pointCount;
	if ( restitution == 0.0f || pointCount < 2 || constraint->normalCenterMass == 0.0f )
	{
		return;
	}

	float totalCompression = 0.0f, totalRestitution = 0.0f, sumRelativeVelocity = 0.0f;
	float minRelativeVelocity = FLT_MAX, maxRelativeVelocity = -FLT_MAX, minImpulse = FLT_MAX;
	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		const b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
		totalCompression += cp->totalNormalImpulse - cp->restitutionImpulse;
		totalRestitution += cp->restitutionImpulse;
		sumRelativeVelocity += cp->relativeVelocity;
		minRelativeVelocity = b3MinFloat( minRelativeVelocity, cp->relativeVelocity );
		maxRelativeVelocity = b3MaxFloat( maxRelativeVelocity, cp->relativeVelocity );
		minImpulse = b3MinFloat( minImpulse, cp->normalImpulse );
	}

	float relativeVelocity = sumRelativeVelocity / pointCount;
	bool together = maxRelativeVelocity - minRelativeVelocity < -0.01f * relativeVelocity;
	if ( relativeVelocity >= -threshold || totalCompression <= 0.0f || together == false )
	{
		return;
	}

	b3Vec3 normal = constraint->normal;
	b3Vec3 rA = constraint->normalCenterA;
	b3Vec3 rB = constraint->normalCenterB;
	b3Vec3 vrA = b3Add( *vA, b3Cross( *wA, rA ) );
	b3Vec3 vrB = b3Add( *vB, b3Cross( *wB, rB ) );
	float vn = b3Dot( b3Sub( vrB, vrA ), normal );

	float impulse = -constraint->normalCenterMass * ( vn + restitution * relativeVelocity );
	impulse = b3MaxFloat( impulse, -minImpulse * pointCount );
	float approachImpulse = b3MinFloat( b3MaxFloat( -constraint->normalCenterMass * vn, 0.0f ), b3MaxFloat( impulse, 0.0f ) );
	float allowance = restitution * ( totalCompression + approachImpulse ) - totalRestitution;
	impulse = b3MinFloat( impulse, approachImpulse + b3MaxFloat( allowance, 0.0f ) );

	float share = impulse / pointCount;
	float restitutionShare = ( impulse - approachImpulse ) / pointCount;
	for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
	{
		b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
		cp->normalImpulse += share;
		cp->restitutionImpulse += restitutionShare;
		cp->totalNormalImpulse += share;
	}

	b3Vec3 P = b3MulSV( impulse, normal );
	*vA = b3MulSub( *vA, contactConstraint->invMassA, P );
	*wA = b3Sub( *wA, b3MulMV( contactConstraint->invIA, b3Cross( rA, P ) ) );
	*vB = b3MulAdd( *vB, contactConstraint->invMassB, P );
	*wB = b3Add( *wB, b3MulMV( contactConstraint->invIB, b3Cross( rB, P ) ) );
}

void b3ApplyRestitution_Mesh( b3SolverBlock block, b3StepContext* context )
{
	b3TracyCZoneNC( restitution_mesh, "Restitution Mesh", b3_colorViolet, true );

	b3World* world = context->world;
	b3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	b3ContactConstraint* contactConstraints = color->contactConstraints;
	b3BodyState* states = context->states;

	float threshold = world->restitutionThreshold;
	float inv_h = context->inv_h;
	bool propagate = world->enableRestitutionPropagation;

	b3BodyState dummyState = b3_identityBodyState;

	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		b3ContactConstraint* contactConstraint = contactConstraints + i;
		float restitution = contactConstraint->restitution;
		if ( propagate == false && restitution == 0.0f )
		{
			continue;
		}

		// A crush zone has no restitution, and propagating the approach would stop it rigidly, past
		// the zone's force (see b3ShapeCrush)
		if ( contactConstraint->crushImpulse > 0.0f )
		{
			continue;
		}

		int manifoldCount = contactConstraint->manifoldCount;

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		float mA = contactConstraint->invMassA;
		b3Matrix3 iA = contactConstraint->invIA;
		float mB = contactConstraint->invMassB;
		b3Matrix3 iB = contactConstraint->invIB;

		b3BodyState* stateA = indexA == B3_NULL_INDEX ? &dummyState : states + indexA;
		b3Vec3 vA = stateA->linearVelocity;
		b3Vec3 wA = stateA->angularVelocity;
		b3Quat dqA = stateA->deltaRotation;

		b3BodyState* stateB = indexB == B3_NULL_INDEX ? &dummyState : states + indexB;
		b3Vec3 vB = stateB->linearVelocity;
		b3Vec3 wB = stateB->angularVelocity;
		b3Quat dqB = stateB->deltaRotation;

		b3Vec3 dp = b3Sub( stateB->deltaPosition, stateA->deltaPosition );

		for ( int j = 0; j < manifoldCount; ++j )
		{
			b3ManifoldConstraint* constraint = contactConstraint->constraints + j;

			int pointCount = constraint->pointCount;
			b3Vec3 normal = constraint->normal;

			b3ApplyRestitutionCenter( constraint, contactConstraint, restitution, threshold, &vA, &wA, &vB, &wB );

			// See b3ApplyRestitutionW: a manifold with a normal center bounces within its pooled
			// Poisson allowance.
			bool pooled = constraint->normalCenterMass > 0.0f;
			float pooledCompression = 0.0f, pooledRestitution = 0.0f;
			for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
			{
				pooledCompression += constraint->points[pointIndex].totalNormalImpulse - constraint->points[pointIndex].restitutionImpulse;
				pooledRestitution += constraint->points[pointIndex].restitutionImpulse;
			}

			for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
			{
				b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

				b3Vec3 rA = cp->rA;
				b3Vec3 rB = cp->rB;

				// The total normal impulse is 0 for speculative points.
				float compressionImpulse = pooled ? pooledCompression : cp->totalNormalImpulse - cp->restitutionImpulse;
				float restitutionImpulse = pooled ? pooledRestitution : cp->restitutionImpulse;
				bool armed = restitution > 0.0f && cp->relativeVelocity < -threshold && compressionImpulse > 0.0f;

				float velocityBias;
				if ( armed )
				{
					velocityBias = restitution * cp->relativeVelocity;
				}
				else
				{
					b3Vec3 ds = b3Add( dp, b3Sub( b3RotateVector( dqB, rB ), b3RotateVector( dqA, rA ) ) );
					float s = b3Dot( ds, normal ) + cp->baseSeparation;

					velocityBias = s > 0.0f ? s * inv_h : 0.0f;
				}

				b3Vec3 vrA = b3Add( vA, b3Cross( wA, rA ) );
				b3Vec3 vrB = b3Add( vB, b3Cross( wB, rB ) );
				float vn = b3Dot( b3Sub( vrB, vrA ), normal );

				float impulse = -cp->normalMass * ( vn + velocityBias );

				float newImpulse = b3MaxFloat( cp->normalImpulse + impulse, 0.0f );
				impulse = newImpulse - cp->normalImpulse;

				float approachImpulse = b3MinFloat( b3MaxFloat( -cp->normalMass * vn, 0.0f ), b3MaxFloat( impulse, 0.0f ) );

				if ( armed )
				{
					// Poisson kinetic restitution guarantees no energy gain.
					float allowance = restitution * ( compressionImpulse + approachImpulse ) - restitutionImpulse;
					impulse = b3MinFloat( impulse, approachImpulse + b3MaxFloat( allowance, 0.0f ) );
				}

				cp->normalImpulse += impulse;
				cp->restitutionImpulse += impulse - approachImpulse;
				cp->totalNormalImpulse += impulse;
				pooledRestitution += impulse - approachImpulse;
				pooledCompression += approachImpulse;

				b3Vec3 P = b3MulSV( impulse, normal );
				vA = b3MulSub( vA, mA, P );
				wA = b3Sub( wA, b3MulMV( iA, b3Cross( rA, P ) ) );

				vB = b3MulAdd( vB, mB, P );
				wB = b3Add( wB, b3MulMV( iB, b3Cross( rB, P ) ) );
			}
		}

		if ( stateA->flags & b3_dynamicFlag )
		{
			stateA->linearVelocity = vA;
			stateA->angularVelocity = wA;
		}

		if ( stateB->flags & b3_dynamicFlag )
		{
			stateB->linearVelocity = vB;
			stateB->angularVelocity = wB;
		}
	}

	b3TracyCZoneEnd( restitution_mesh );
}

// Don't need to use spans for colors for this because the constraint to contact association
// is already linked by pointer.
void b3StoreImpulses_Mesh( b3SolverBlock block, b3StepContext* context, int workerIndex )
{
	b3World* world = context->world;

	B3_ASSERT( block.blockType == b3_overflowBlock );
	b3GraphColor* overflow = world->constraintGraph.colors + B3_OVERFLOW_INDEX;
	b3ContactPrepareSpan* spans = context->overflowSpans;
	b3ContactConstraint* base = overflow->contactConstraints;

	b3TaskContext* taskContext = world->taskContexts.data + workerIndex;
	b3BitSet* hitEventBitSet = &taskContext->hitEventBitSet;
	bool hasHitEvents = taskContext->hasHitEvents;
	float negHitThreshold = -world->hitEventThreshold;

	int index = block.startIndex;
	int endIndex = block.startIndex + block.count;

	// Find color for start index. Linear search but fast.
	int colorIndex = 0;
	while ( spans[colorIndex + 1].start <= index )
	{
		colorIndex += 1;
	}

	// Loop over block
	while ( index < endIndex )
	{
		int colorStart = spans[colorIndex].start;
		int colorEndIndex = b3MinInt( spans[colorIndex + 1].start, endIndex );

		// Loop over color
		for ( ; index < colorEndIndex; ++index )
		{
			b3ContactConstraint* contactConstraint = base + index;

			int localIndex = index - colorStart;
			B3_UNUSED( localIndex );
			B3_ASSERT( 0 <= localIndex && localIndex < spans[colorIndex].count );

			// Having this contact pointer simplifies impulse storage
			b3Contact* contact = contactConstraint->contact;
			B3_ASSERT( contact != NULL );

			// Catches the wrong-(base, spans) pairing: the contact pointer stashed by
			// b3PrepareContacts_Mesh at this flat slot must reference the same contact
			// the span at this slot describes.
			B3_VALIDATE( contact->contactId == spans[colorIndex].contacts[localIndex].contactId );

			int manifoldCount = contactConstraint->manifoldCount;
			B3_ASSERT( manifoldCount == contact->manifoldCount );

			bool checkHitEvents = ( contact->flags & b3_simEnableHitEvent ) != 0;
			bool flagged = false;

			for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
			{
				b3Manifold* manifold = contact->manifolds + manifoldIndex;
				b3ManifoldConstraint* constraint = contactConstraint->constraints + manifoldIndex;
				manifold->twistImpulse = constraint->twistImpulse;
				manifold->frictionImpulse = b3Blend2( constraint->frictionImpulse.x, constraint->tangent1,
													  constraint->frictionImpulse.y, constraint->tangent2 );
				manifold->rollingImpulse = constraint->rollingImpulse;

				int count = constraint->pointCount;
				B3_ASSERT( count == manifold->pointCount );
				for ( int pointIndex = 0; pointIndex < count; ++pointIndex )
				{
					b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
					b3ManifoldPoint* mp = manifold->points + pointIndex;
					mp->normalImpulse = cp->normalImpulse;
					mp->totalNormalImpulse = cp->totalNormalImpulse;

					if ( checkHitEvents && flagged == false && mp->normalVelocity < negHitThreshold &&
						 mp->totalNormalImpulse > 0.0f )
					{
						b3SetBit( hitEventBitSet, contact->contactId );
						hasHitEvents = true;
						flagged = true;
					}
				}
			}
		}

		// Advance to next color
		colorIndex += 1;
	}

	taskContext->hasHitEvents = hasHitEvents;
}

void b3PrepareContacts_Overflow( b3StepContext* context )
{
	b3ConstraintGraph* graph = context->graph;
	b3GraphColor* color = graph->colors + B3_OVERFLOW_INDEX;

	B3_ASSERT( color->contacts.count <= UINT16_MAX );
	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	b3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = b3_overflowBlock,
		.colorIndex = B3_OVERFLOW_INDEX,
	};

	b3PrepareContacts_Mesh( block, context );
}

void b3WarmStartContacts_Overflow( b3StepContext* context )
{
	b3ConstraintGraph* graph = context->graph;
	b3GraphColor* color = graph->colors + B3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	b3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = b3_overflowBlock,
		.colorIndex = B3_OVERFLOW_INDEX,
	};

	b3WarmStartContacts_Mesh( block, context );
}

void b3PushContacts_Overflow( b3StepContext* context )
{
	b3ConstraintGraph* graph = context->graph;
	b3GraphColor* color = graph->colors + B3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	b3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = b3_overflowBlock,
		.colorIndex = B3_OVERFLOW_INDEX,
	};

	b3PushContacts_Mesh( block, context );
}

void b3SolveContacts_Overflow( b3StepContext* context )
{
	b3ConstraintGraph* graph = context->graph;
	b3GraphColor* color = graph->colors + B3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	b3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = b3_overflowBlock,
		.colorIndex = B3_OVERFLOW_INDEX,
	};

	b3SolveContacts_Mesh( block, context );
}

void b3ApplyRestitution_Overflow( b3StepContext* context )
{
	b3ConstraintGraph* graph = context->graph;
	b3GraphColor* color = graph->colors + B3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	b3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = b3_overflowBlock,
		.colorIndex = B3_OVERFLOW_INDEX,
	};

	b3ApplyRestitution_Mesh( block, context );
}

void b3StoreImpulses_Overflow( b3StepContext* context )
{
	b3ConstraintGraph* graph = context->graph;
	b3GraphColor* color = graph->colors + B3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	b3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = b3_overflowBlock,
		.colorIndex = B3_OVERFLOW_INDEX,
	};

	b3StoreImpulses_Mesh( block, context, 0 );
}

void b3PrepareContacts_Convex( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3PrepareContacts_ConvexW8( block, context );
		return;
	}
#endif

	b3PrepareContacts_ConvexW4( block, context );
}

void b3WarmStartContacts_Convex( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3WarmStartContacts_ConvexW8( block, context );
		return;
	}
#endif

	b3WarmStartContacts_ConvexW4( block, context );
}

void b3PushContacts_Convex( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3PushContacts_ConvexW8( block, context );
		return;
	}
#endif

	b3PushContacts_ConvexW4( block, context );
}

void b3SolveContacts_Convex( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3SolveContacts_ConvexW8( block, context );
		return;
	}
#endif

	b3SolveContacts_ConvexW4( block, context );
}

void b3ApplyRestitution_Convex( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3ApplyRestitution_ConvexW8( block, context );
		return;
	}
#endif

	b3ApplyRestitution_ConvexW4( block, context );
}

void b3StoreImpulses_Convex( b3SolverBlock block, b3StepContext* context, int workerIndex )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3StoreImpulses_ConvexW8( block, context, workerIndex );
		return;
	}
#endif

	b3StoreImpulses_ConvexW4( block, context, workerIndex );
}

int b3GetWideContactConstraintByteCount( int simdWidth )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( simdWidth == 8 )
	{
		return b3GetWideContactConstraintByteCountW8();
	}
#else
	B3_UNUSED( simdWidth );
#endif

	return b3GetWideContactConstraintByteCountW4();
}

void b3PrepareContacts_MeshWide( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3PrepareContacts_MeshWideW8( block, context );
		return;
	}
#endif

	b3PrepareContacts_MeshWideW4( block, context );
}

void b3WarmStartContacts_MeshWide( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3WarmStartContacts_MeshWideW8( block, context );
		return;
	}
#endif

	b3WarmStartContacts_MeshWideW4( block, context );
}

void b3PushContacts_MeshWide( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3PushContacts_MeshWideW8( block, context );
		return;
	}
#endif

	b3PushContacts_MeshWideW4( block, context );
}

void b3SolveContacts_MeshWide( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3SolveContacts_MeshWideW8( block, context );
		return;
	}
#endif

	b3SolveContacts_MeshWideW4( block, context );
}

void b3ApplyRestitution_MeshWide( b3SolverBlock block, b3StepContext* context )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3ApplyRestitution_MeshWideW8( block, context );
		return;
	}
#endif

	b3ApplyRestitution_MeshWideW4( block, context );
}

void b3StoreImpulses_MeshWide( b3SolverBlock block, b3StepContext* context, int workerIndex )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3StoreImpulses_MeshWideW8( block, context, workerIndex );
		return;
	}
#endif

	b3StoreImpulses_MeshWideW4( block, context, workerIndex );
}

int b3GetWideMeshConstraintByteCount( int simdWidth )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( simdWidth == 8 )
	{
		return b3GetWideMeshConstraintByteCountW8();
	}
#else
	B3_UNUSED( simdWidth );
#endif

	return b3GetWideMeshConstraintByteCountW4();
}

int b3GetWideMeshManifoldByteCount( int simdWidth )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( simdWidth == 8 )
	{
		return b3GetWideMeshManifoldByteCountW8();
	}
#else
	B3_UNUSED( simdWidth );
#endif

	return b3GetWideMeshManifoldByteCountW4();
}

void b3VisitStaticPoints_Wide( b3StepContext* context, b3StaticPointFcn* fcn, void* fcnContext )
{
#if defined( B3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		b3VisitStaticPointsW8( context, fcn, fcnContext );
		return;
	}
#endif

	b3VisitStaticPointsW4( context, fcn, fcnContext );
}

int b3GetBodyCenterPointBound( int wideContactCount, int meshSlotCount, int overflowManifoldCount, int simdWidth )
{
	return ( ( wideContactCount + meshSlotCount ) * simdWidth + overflowManifoldCount ) * B3_MAX_MANIFOLD_POINTS;
}

// Calls fcn for every contact point between an awake body with mass and a static body, in the
// overflow constraints.
static void b3VisitStaticPoints_Overflow( b3StepContext* context, b3StaticPointFcn* fcn, void* fcnContext )
{
	b3GraphColor* color = context->graph->colors + B3_OVERFLOW_INDEX;
	b3ContactConstraint* contactConstraints = color->contactConstraints;
	int count = color->contacts.count;
	for ( int i = 0; i < count; ++i )
	{
		b3ContactConstraint* contactConstraint = contactConstraints + i;
		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;
		if ( ( indexA == B3_NULL_INDEX ) == ( indexB == B3_NULL_INDEX ) )
		{
			continue;
		}

		bool bodyIsA = indexB == B3_NULL_INDEX;
		if ( ( bodyIsA ? contactConstraint->invMassA : contactConstraint->invMassB ) == 0.0f )
		{
			continue;
		}

		// A body center stops the approach at once, which is what a crush zone does not do
		if ( contactConstraint->crushImpulse > 0.0f )
		{
			continue;
		}

		int bodyIndex = bodyIsA ? indexA : indexB;
		for ( int manifoldIndex = 0; manifoldIndex < contactConstraint->manifoldCount; ++manifoldIndex )
		{
			b3ManifoldConstraint* constraint = contactConstraint->constraints + manifoldIndex;
			b3Vec3 bodyNormal = bodyIsA ? b3Neg( constraint->normal ) : constraint->normal;
			bool firstOfManifold = true;
			for ( int pointIndex = 0; pointIndex < constraint->pointCount; ++pointIndex )
			{
				b3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
				if ( cp->normalMass <= 0.0f )
				{
					continue;
				}

				b3Vec3 anchor = bodyIsA ? cp->rA : cp->rB;
				b3Vec3 staticAnchor = bodyIsA ? cp->rB : cp->rA;
				fcn( fcnContext, bodyIndex, bodyNormal, anchor, cp->baseSeparation - b3Dot( bodyNormal, staticAnchor ),
					 &cp->normalImpulse, firstOfManifold );
				firstOfManifold = false;
			}
		}
	}
}

static void b3VisitStaticPoints( b3StepContext* context, b3StaticPointFcn* fcn, void* fcnContext )
{
	b3VisitStaticPoints_Wide( context, fcn, fcnContext );
	b3VisitStaticPoints_Overflow( context, fcn, fcnContext );
}

// The anchor's projection on the plane through the center of mass along the normal.
static inline b3Vec3 b3PlaneAnchor( b3Vec3 anchor, b3Vec3 normal )
{
	return b3MulSub( anchor, b3Dot( anchor, normal ), normal );
}

static inline b3Matrix3 b3AddOuter( b3Matrix3 m, float s, b3Vec3 a, b3Vec3 b )
{
	m.cx = b3MulAdd( m.cx, s * b.x, a );
	m.cy = b3MulAdd( m.cy, s * b.y, a );
	m.cz = b3MulAdd( m.cz, s * b.z, a );
	return m;
}

// Records each static contact point, and counts each awake body's points and manifolds and sums
// its normals.
static void b3RecordStaticPoint( void* fcnContext, int bodyIndex, b3Vec3 normal, b3Vec3 anchor, float baseSeparation,
								 float* normalImpulse, bool firstOfManifold )
{
	b3StepContext* context = fcnContext;
	b3StaticPoint* point = context->staticPoints + context->staticPointCount;
	context->staticPointCount += 1;
	point->normalImpulse = normalImpulse;
	point->normal = normal;
	point->anchor = anchor;
	point->baseSeparation = baseSeparation;
	point->bodyIndex = bodyIndex;

	b3BodyContactSum* sum = context->bodyContactSums + bodyIndex;
	sum->normal = b3Add( sum->normal, normal );
	sum->pointCount += 1;
	sum->manifoldCount += firstOfManifold ? 1 : 0;
}

// Makes a center's weights and weighted means from its points, listed in order.
static bool b3MakeBodyCenter( b3StepContext* context, b3BodyCenter* center, const int* order )
{
	const b3StaticPoint* points = context->staticPoints;
	int pointCount = center->pointCount;
	float invCount = 1.0f / (float)pointCount;
	b3Vec3 normal = center->normal;

	// Weights w = 1/n + (q - mean q) · g, q the anchors on the plane through the center of mass,
	// put the weighted center under the center of mass: (sum (q - mean q)(q - mean q)^T) g = -mean q.
	b3Vec3 planeMean = b3Vec3_zero;
	b3Matrix3 planeMoment = { 0 };
	for ( int i = 0; i < pointCount; ++i )
	{
		const b3StaticPoint* point = points + order[i];
		b3Vec3 q = b3PlaneAnchor( point->anchor, point->normal );
		planeMean = b3Add( planeMean, q );
		planeMoment = b3AddOuter( planeMoment, 1.0f, q, q );
	}
	planeMean = b3MulSV( invCount, planeMean );

	b3Vec3 slope = b3Vec3_zero;
	b3Matrix3 spread = b3AddOuter( planeMoment, -(float)pointCount, planeMean, planeMean );
	float scale = spread.cx.x + spread.cy.y + spread.cz.z;
	if ( scale > FLT_EPSILON )
	{
		// The normal's own direction only makes the matrix invertible: the plane mean has none of it.
		b3Vec3 unit = b3Normalize( normal );
		spread = b3AddOuter( spread, scale, unit, unit );
		slope = b3Neg( b3MulMV( b3InvertMatrix( spread ), planeMean ) );
	}

	float* weights = context->bodyCenterWeights + center->pointStart;
	float** impulses = context->bodyCenterImpulses + center->pointStart;
	float minWeight = FLT_MAX;
	for ( int i = 0; i < pointCount; ++i )
	{
		const b3StaticPoint* point = points + order[i];
		b3Vec3 offset = b3Sub( b3PlaneAnchor( point->anchor, point->normal ), planeMean );
		weights[i] = invCount + b3Dot( offset, slope );
		impulses[i] = point->normalImpulse;
		minWeight = b3MinFloat( minWeight, weights[i] );
	}

	if ( minWeight < 0.0f )
	{
		// The center of mass is not over the points: every point weighs alike.
		for ( int i = 0; i < pointCount; ++i )
		{
			weights[i] = invCount;
		}
	}

	b3Vec3 weightedNormal = b3Vec3_zero;
	b3Vec3 torqueAxis = b3Vec3_zero;
	b3Matrix3 anchorNormal = { 0 };
	float baseSeparation = 0.0f;
	for ( int i = 0; i < pointCount; ++i )
	{
		const b3StaticPoint* point = points + order[i];
		float weight = weights[i];
		weightedNormal = b3MulAdd( weightedNormal, weight, point->normal );
		torqueAxis = b3MulAdd( torqueAxis, weight, b3Cross( point->anchor, point->normal ) );
		anchorNormal = b3AddOuter( anchorNormal, weight, point->anchor, point->normal );
		baseSeparation += weight * point->baseSeparation;
	}

	const b3BodySim* sim = context->sims + center->bodyIndex;
	center->normal = weightedNormal;
	center->torqueAxis = torqueAxis;
	center->anchorNormal = anchorNormal;
	center->baseSeparation = baseSeparation;
	center->invMass = sim->invMass;
	center->angularChange = b3MulMV( sim->invInertiaWorld, torqueAxis );
	float k = center->invMass * b3Dot( weightedNormal, weightedNormal ) + b3Dot( torqueAxis, center->angularChange );
	if ( k < FLT_EPSILON )
	{
		return false;
	}

	center->mass = 1.0f / k;
	return true;
}

// Gathers, for each awake body touching static bodies through two or more manifolds that share a
// normal, as on a floor, the weights of its points and the weighted means its center impulse needs
// (see b3BodyCenter). The weights put the center under the center of mass when the points surround
// it, so the impulse stops the body without turning it; otherwise every point weighs alike. In a
// corner, or wedged, the points each stop the body their own way and are left to do so. Run on one
// thread after the contact constraints are prepared.
void b3PrepareBodyCenters( b3StepContext* context )
{
	int capacity = context->bodyCenterCapacity;
	memset( context->bodyContactSums, 0, capacity * sizeof( b3BodyContactSum ) );
	context->staticPointCount = 0;
	context->bodyCenterCount = 0;
	b3VisitStaticPoints( context, b3RecordStaticPoint, context );

	// Pick the bodies, in body order, and place their points.
	b3BodyCenter* centers = context->bodyCenters;
	int* centerIndices = context->bodyCenterIndices;
	int centerCount = 0;
	int pointStart = 0;
	for ( int bodyIndex = 0; bodyIndex < capacity; ++bodyIndex )
	{
		const b3BodyContactSum* sum = context->bodyContactSums + bodyIndex;
		centerIndices[bodyIndex] = B3_NULL_INDEX;
		if ( sum->manifoldCount < 2 )
		{
			continue;
		}

		b3Vec3 normal = b3MulSV( 1.0f / (float)sum->pointCount, sum->normal );
		if ( b3Dot( normal, normal ) < 0.999f )
		{
			continue;
		}

		b3BodyCenter* center = centers + centerCount;
		center->normal = normal;
		center->bodyIndex = bodyIndex;
		center->pointStart = pointStart;
		center->pointCount = sum->pointCount;
		centerIndices[bodyIndex] = centerCount;
		centerCount += 1;
		pointStart += sum->pointCount;
	}

	if ( centerCount == 0 )
	{
		return;
	}

	// Each center's points in order: the slots past each center's start fill as its points come.
	int* order = context->bodyCenterOrder;
	int* filled = context->bodyCenterFilled;
	memset( filled, 0, centerCount * sizeof( int ) );
	for ( int pointIndex = 0; pointIndex < context->staticPointCount; ++pointIndex )
	{
		int centerIndex = centerIndices[context->staticPoints[pointIndex].bodyIndex];
		if ( centerIndex != B3_NULL_INDEX )
		{
			order[centers[centerIndex].pointStart + filled[centerIndex]] = pointIndex;
			filled[centerIndex] += 1;
		}
	}

	int keptCount = 0;
	for ( int centerIndex = 0; centerIndex < centerCount; ++centerIndex )
	{
		b3BodyCenter center = centers[centerIndex];
		if ( b3MakeBodyCenter( context, &center, order + center.pointStart ) )
		{
			centers[keptCount] = center;
			keptCount += 1;
		}
	}

	context->bodyCenterCount = keptCount;
}

// Each body center takes the normal impulse that stops the approach at its center, shared by its
// points by their weights and added to their accumulated impulses, which it keeps non-negative.
// Its separation and velocity are its points' weighted means. Solving the points one after
// another, the first points of a body that lands flat on several shapes take the whole impact, or
// the whole push out of an overlap, and tip it; after this the points correct only what is left.
// The soft pass pushes out of overlap; the other is the relax pass's rigid solve. Run on one
// thread before the contacts of each pass.
void b3SolveBodyCenters( b3StepContext* context, bool useBias )
{
	int centerCount = context->bodyCenterCount;
	if ( centerCount == 0 )
	{
		return;
	}

	b3BodyState* states = context->states;
	float inv_h = context->inv_h;
	float contactSpeed = context->world->contactSpeed;
	b3Softness softness = context->staticSoftness;

	for ( int centerIndex = 0; centerIndex < centerCount; ++centerIndex )
	{
		const b3BodyCenter* center = context->bodyCenters + centerIndex;
		b3BodyState* state = states + center->bodyIndex;
		float** points = context->bodyCenterImpulses + center->pointStart;
		const float* weights = context->bodyCenterWeights + center->pointStart;
		int pointCount = center->pointCount;

		// The least impulse that keeps every point's accumulated impulse non-negative.
		float totalImpulse = 0.0f;
		float minImpulse = -FLT_MAX;
		for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
		{
			float impulse = *points[pointIndex];
			totalImpulse += impulse;
			if ( weights[pointIndex] > 0.0f )
			{
				minImpulse = b3MaxFloat( minImpulse, -impulse / weights[pointIndex] );
			}
		}

		// The weighted mean of normal · rotated anchor: the trace of the rotation times anchorNormal.
		b3Quat q = state->deltaRotation;
		const b3Matrix3* an = &center->anchorNormal;
		float turned = b3RotateVector( q, an->cx ).x + b3RotateVector( q, an->cy ).y + b3RotateVector( q, an->cz ).z;
		float s = b3Dot( center->normal, state->deltaPosition ) + turned + center->baseSeparation;

		float velocityBias, massScale = 1.0f, impulseScale = 0.0f;
		if ( s > 0.0f )
		{
			velocityBias = s * inv_h;
		}
		else if ( useBias )
		{
			velocityBias = b3MaxFloat( softness.massScale * softness.biasRate * s, -contactSpeed );
			massScale = softness.massScale;
			impulseScale = softness.impulseScale;
		}
		else
		{
			velocityBias = 0.0f;
		}

		float vn = b3Dot( center->normal, state->linearVelocity ) + b3Dot( center->torqueAxis, state->angularVelocity );
		float impulse = -center->mass * ( massScale * vn + velocityBias ) - impulseScale * totalImpulse;
		impulse = b3MaxFloat( impulse, minImpulse );
		if ( impulse == 0.0f )
		{
			continue;
		}

		for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
		{
			*points[pointIndex] += weights[pointIndex] * impulse;
		}

		state->linearVelocity = b3MulAdd( state->linearVelocity, center->invMass * impulse, center->normal );
		state->angularVelocity = b3MulAdd( state->angularVelocity, impulse, center->angularChange );
	}
}
