// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "box3d/math_functions.h"

// Reach into internals to observe body extents and the dirty mass flag.
#include "body.h"
#include "physics_world.h"

#include <float.h>

// b3UpdateBodyMassData shifts each shape's inertia to the body center of mass with the parallel
// axis theorem. When shapes sit far from the body origin the shift term dwarfs the central inertia,
// so any error in the per shape framing blows up the tensor. Spheres make a clean oracle: the
// central inertia is isotropic and independent of placement, so the shift is the only thing tested.

static b3MassData SphereBodyMass( const b3Vec3* centers, int count, float radius, float density )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = density;

	for ( int i = 0; i < count; ++i )
	{
		b3Sphere sphere = { centers[i], radius };
		b3CreateSphereShape( bodyId, &shapeDef, &sphere );
	}

	b3Body_UpdateMassFromShapes( bodyId );
	b3MassData massData = b3Body_GetMassData( bodyId );

	b3DestroyWorld( worldId );
	return massData;
}

// One sphere far from the body origin. The center of mass lands on the sphere and the inertia about
// it must be the bare central inertia, with no trace of the offset.
static int FarSingleSphereMass( void )
{
	float radius = 0.5f;
	float density = 1.0f;
	b3Vec3 center = { 100.0f, -50.0f, 75.0f };
	b3MassData md = SphereBodyMass( &center, 1, radius, density );

	float mass = density * ( 4.0f / 3.0f ) * B3_PI * radius * radius * radius;
	float central = 0.4f * mass * radius * radius;

	ENSURE_SMALL( md.mass - mass, 1e-4f );

	ENSURE_SMALL( md.center.x - center.x, 1e-3f );
	ENSURE_SMALL( md.center.y - center.y, 1e-3f );
	ENSURE_SMALL( md.center.z - center.z, 1e-3f );

	ENSURE_SMALL( md.inertia.cx.x - central, 1e-3f );
	ENSURE_SMALL( md.inertia.cy.y - central, 1e-3f );
	ENSURE_SMALL( md.inertia.cz.z - central, 1e-3f );

	ENSURE_SMALL( md.inertia.cy.x, 1e-3f );
	ENSURE_SMALL( md.inertia.cz.x, 1e-3f );
	ENSURE_SMALL( md.inertia.cz.y, 1e-3f );

	return 0;
}

// Eight equal spheres on the corners of a cube, the whole cube parked far from the body origin.
// The center of mass is the cube center and the products of inertia cancel by symmetry, so the
// tensor stays diagonal no matter how far out the cube sits.
static int FarCubeSphereMass( void )
{
	float radius = 0.5f;
	float density = 1.0f;
	float h = 1.0f;
	b3Vec3 p = { 100.0f, 100.0f, 100.0f };

	b3Vec3 centers[8];
	int k = 0;
	for ( int sx = -1; sx <= 1; sx += 2 )
	{
		for ( int sy = -1; sy <= 1; sy += 2 )
		{
			for ( int sz = -1; sz <= 1; sz += 2 )
			{
				centers[k++] = (b3Vec3){ p.x + sx * h, p.y + sy * h, p.z + sz * h };
			}
		}
	}

	b3MassData md = SphereBodyMass( centers, 8, radius, density );

	float mass = density * ( 4.0f / 3.0f ) * B3_PI * radius * radius * radius;
	float totalMass = 8.0f * mass;

	// Per sphere central inertia summed, plus the parallel axis term for each corner offset
	// (dy^2 + dz^2) = (h^2 + h^2) about every axis.
	float diag = 8.0f * 0.4f * mass * radius * radius + 16.0f * mass * h * h;

	ENSURE_SMALL( md.mass - totalMass, 1e-3f );

	ENSURE_SMALL( md.center.x - p.x, 1e-2f );
	ENSURE_SMALL( md.center.y - p.y, 1e-2f );
	ENSURE_SMALL( md.center.z - p.z, 1e-2f );

	ENSURE_SMALL( md.inertia.cx.x - diag, 1e-2f );
	ENSURE_SMALL( md.inertia.cy.y - diag, 1e-2f );
	ENSURE_SMALL( md.inertia.cz.z - diag, 1e-2f );

	ENSURE_SMALL( md.inertia.cy.x, 1e-2f );
	ENSURE_SMALL( md.inertia.cz.x, 1e-2f );
	ENSURE_SMALL( md.inertia.cz.y, 1e-2f );

	return 0;
}

// Shapes added with updateBodyMass = false defer the mass update, which is also the only place
// body extents are computed. A body that reaches the solver with minExtent == B3_HUGE never passes
// the continuous collision gate. The dirty mass flag must track the deferral, and both
// ApplyMassFromShapes and SetMassData must leave finite extents behind.
static int DeferredMassExtents( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.updateBodyMass = false;

	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	// Deferred create leaves mass and extents untouched but marks the body dirty.
	b3BodyId applyId = b3CreateBody( worldId, &bodyDef );
	b3CreateSphereShape( applyId, &shapeDef, &sphere );

	b3World* world = b3GetWorld( applyId.world0 );
	b3Body* applyBody = b3GetBodyFullId( world, applyId );
	b3BodySim* applySim = b3GetBodySim( world, applyBody );

	ENSURE( ( applyBody->flags & b3_dirtyMass ) != 0 );
	ENSURE( applySim->minExtent == B3_HUGE );

	// ApplyMassFromShapes computes extents and clears the flag.
	b3Body_UpdateMassFromShapes( applyId );
	ENSURE( ( applyBody->flags & b3_dirtyMass ) == 0 );
	ENSURE( applySim->minExtent < B3_HUGE );

	// SetMassData alone must also produce finite extents and clear the flag (the issue #35 repro).
	b3BodyId massId = b3CreateBody( worldId, &bodyDef );
	b3CreateSphereShape( massId, &shapeDef, &sphere );

	b3Body* massBody = b3GetBodyFullId( world, massId );
	b3BodySim* massSim = b3GetBodySim( world, massBody );
	ENSURE( ( massBody->flags & b3_dirtyMass ) != 0 );

	b3Matrix3 inertia = { { 0.2f, 0.0f, 0.0f }, { 0.0f, 0.2f, 0.0f }, { 0.0f, 0.0f, 0.2f } };
	b3MassData massData = { 2.0f, { 0.0f, 0.0f, 0.0f }, inertia };
	b3Body_SetMassData( massId, massData );

	ENSURE( ( massBody->flags & b3_dirtyMass ) == 0 );
	ENSURE( massSim->minExtent < B3_HUGE );

	b3DestroyWorld( worldId );
	return 0;
}

// b3Body_SetMassData overrides the mass properties directly, bypassing the shapes. It must derive
// everything the solver reads from the supplied tensor: the inverse mass, the local inverse inertia,
// and the world inverse inertia rotated by the body orientation. Fixed rotation zeros the angular part.
// These tests drive it through the public getters, no shapes required.

// Diagonal inertia with inverses that are exact in float, so tolerances stay tight.
static const b3Matrix3 kDiagInertia = { { 2.0f, 0.0f, 0.0f }, { 0.0f, 4.0f, 0.0f }, { 0.0f, 0.0f, 8.0f } };

static bool HasGyroscopicTorque( b3BodyId bodyId )
{
	b3World* world = b3GetWorld( bodyId.world0 );
	b3Body* body = b3GetBodyFullId( world, bodyId );
	return ( body->flags & b3_enableGyroscopicTorque ) != 0;
}

static int SetMassDataRoundTrip( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 5.0f, -3.0f, 2.0f };
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3Vec3 center = { 0.1f, 0.2f, 0.3f };
	b3MassData massData = { 3.0f, center, kDiagInertia };
	b3Body_SetMassData( bodyId, massData );

	ENSURE_SMALL( b3Body_GetMass( bodyId ) - 3.0f, 1e-6f );
	ENSURE_SMALL( b3Body_GetInverseMass( bodyId ) - 1.0f / 3.0f, 1e-6f );

	b3MassData md = b3Body_GetMassData( bodyId );
	ENSURE_SMALL( md.mass - 3.0f, 1e-6f );
	ENSURE_SMALL( md.center.x - center.x, 1e-6f );
	ENSURE_SMALL( md.center.y - center.y, 1e-6f );
	ENSURE_SMALL( md.center.z - center.z, 1e-6f );
	ENSURE_SMALL( md.inertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cz.z - 8.0f, 1e-6f );

	b3Vec3 localCenter = b3Body_GetLocalCenter( bodyId );
	ENSURE_SMALL( localCenter.x - center.x, 1e-6f );
	ENSURE_SMALL( localCenter.y - center.y, 1e-6f );
	ENSURE_SMALL( localCenter.z - center.z, 1e-6f );

	b3Matrix3 localInertia = b3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z - 8.0f, 1e-6f );

	// Identity rotation, so the world inverse inertia is just the local inverse: diag(1/2, 1/4, 1/8).
	b3Matrix3 invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x - 0.5f, 1e-5f );
	ENSURE_SMALL( invWorld.cy.y - 0.25f, 1e-5f );
	ENSURE_SMALL( invWorld.cz.z - 0.125f, 1e-5f );
	ENSURE_SMALL( invWorld.cy.x, 1e-5f );
	ENSURE_SMALL( invWorld.cz.x, 1e-5f );
	ENSURE_SMALL( invWorld.cx.y, 1e-5f );
	ENSURE_SMALL( invWorld.cz.y, 1e-5f );
	ENSURE_SMALL( invWorld.cx.z, 1e-5f );
	ENSURE_SMALL( invWorld.cy.z, 1e-5f );

	// World center of mass is the body origin plus the local center under identity rotation.
	b3Pos worldCenter = b3Body_GetWorldCenter( bodyId );
	ENSURE_SMALL( worldCenter.x - ( 5.0f + center.x ), 1e-5f );
	ENSURE_SMALL( worldCenter.y - ( -3.0f + center.y ), 1e-5f );
	ENSURE_SMALL( worldCenter.z - ( 2.0f + center.z ), 1e-5f );

	b3DestroyWorld( worldId );
	return 0;
}

// The world inverse inertia must be the local inverse rotated into world space. A 90 degree turn about
// z swaps the x and y principal moments, so diag(1/2, 1/4, 1/8) becomes diag(1/4, 1/2, 1/8). This is the
// regression guard: before SetMassData rotated the tensor it left the world inverse inertia stale.
static int SetMassDataWorldInertiaRotated( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, 0.5f * B3_PI );
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3MassData massData = { 1.0f, { 0.0f, 0.0f, 0.0f }, kDiagInertia };
	b3Body_SetMassData( bodyId, massData );

	// The local inertia is stored untouched by the world transform.
	b3Matrix3 localInertia = b3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z - 8.0f, 1e-6f );

	b3Matrix3 invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x - 0.25f, 1e-4f );
	ENSURE_SMALL( invWorld.cy.y - 0.5f, 1e-4f );
	ENSURE_SMALL( invWorld.cz.z - 0.125f, 1e-4f );
	ENSURE_SMALL( invWorld.cy.x, 1e-4f );
	ENSURE_SMALL( invWorld.cz.x, 1e-4f );
	ENSURE_SMALL( invWorld.cx.y, 1e-4f );
	ENSURE_SMALL( invWorld.cz.y, 1e-4f );
	ENSURE_SMALL( invWorld.cx.z, 1e-4f );
	ENSURE_SMALL( invWorld.cy.z, 1e-4f );

	b3DestroyWorld( worldId );
	return 0;
}

// Fixed rotation zeroes only the inverse inertia. The caller's tensor survives so unlocking restores it
// without recomputing mass from the shapes.
static int SetMassDataFixedRotation( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.isRotationFixed = true;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3MassData massData = { 5.0f, { 0.0f, 0.0f, 0.0f }, kDiagInertia };
	b3Body_SetMassData( bodyId, massData );

	ENSURE_SMALL( b3Body_GetMass( bodyId ) - 5.0f, 1e-6f );
	ENSURE_SMALL( b3Body_GetInverseMass( bodyId ) - 0.2f, 1e-6f );

	b3Matrix3 localInertia = b3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z - 8.0f, 1e-6f );

	b3Matrix3 invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x, 1e-6f );
	ENSURE_SMALL( invWorld.cy.y, 1e-6f );
	ENSURE_SMALL( invWorld.cz.z, 1e-6f );

	b3MassData md = b3Body_GetMassData( bodyId );
	ENSURE_SMALL( md.inertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cz.z - 8.0f, 1e-6f );

	// The tensor is anisotropic but the body cannot rotate
	ENSURE( HasGyroscopicTorque( bodyId ) == false );

	b3Body_SetRotationFixed( bodyId, false );
	ENSURE( b3Body_IsRotationFixed( bodyId ) == false );

	ENSURE_SMALL( b3Body_GetMass( bodyId ) - 5.0f, 1e-6f );

	invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x - 0.5f, 1e-6f );
	ENSURE_SMALL( invWorld.cy.y - 0.25f, 1e-6f );
	ENSURE_SMALL( invWorld.cz.z - 0.125f, 1e-6f );

	md = b3Body_GetMassData( bodyId );
	ENSURE_SMALL( md.inertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cz.z - 8.0f, 1e-6f );

	ENSURE( HasGyroscopicTorque( bodyId ) );

	b3Body_SetRotationFixed( bodyId, true );
	ENSURE( b3Body_IsRotationFixed( bodyId ) );

	invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x, 1e-6f );
	ENSURE_SMALL( invWorld.cy.y, 1e-6f );
	ENSURE_SMALL( invWorld.cz.z, 1e-6f );
	ENSURE( HasGyroscopicTorque( bodyId ) == false );

	b3DestroyWorld( worldId );
	return 0;
}

// Zero inverse inertia only stops impulses from changing the spin, so every path that writes angular
// velocity directly has to drop it or the body spins forever.
static int FixedRotationRejectsSpin( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeCubeHull( 0.5f );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.isRotationFixed = true;
	bodyDef.angularVelocity = (b3Vec3){ 0.0f, 5.0f, 0.0f };
	b3BodyId dynamicId = b3CreateBody( worldId, &bodyDef );
	b3CreateHullShape( dynamicId, &shapeDef, &box.base );

	ENSURE( b3Length( b3Body_GetAngularVelocity( dynamicId ) ) == 0.0f );

	bodyDef.type = b3_kinematicBody;
	bodyDef.angularVelocity = b3Vec3_zero;
	bodyDef.position = (b3Pos){ 4.0f, 0.0f, 0.0f };
	b3BodyId kinematicId = b3CreateBody( worldId, &bodyDef );
	b3CreateHullShape( kinematicId, &shapeDef, &box.base );

	b3WorldTransform target = {
		.p = { 4.0f, 1.0f, 0.0f },
		.q = b3MakeQuatFromAxisAngle( b3Vec3_axisY, 1.0f ),
	};
	b3Body_SetTargetTransform( kinematicId, target, 1.0f / 60.0f, true );
	ENSURE( b3Length( b3Body_GetAngularVelocity( kinematicId ) ) == 0.0f );
	ENSURE( b3Length( b3Body_GetLinearVelocity( kinematicId ) ) > 0.0f );

	b3Body_SetType( kinematicId, b3_dynamicBody );
	ENSURE( b3Length( b3Body_GetAngularVelocity( kinematicId ) ) == 0.0f );

	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	ENSURE( b3Length( b3Body_GetRotation( dynamicId ).v ) == 0.0f );
	ENSURE( b3Length( b3Body_GetRotation( kinematicId ).v ) == 0.0f );

	b3DestroyWorld( worldId );
	return 0;
}

// Zero mass and a zero tensor have zero determinant, so the inverses must collapse to zero rather than
// divide by it.
static int SetMassDataZeroMass( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3MassData massData = { 0.0f, { 0.0f, 0.0f, 0.0f }, b3Mat3_zero };
	b3Body_SetMassData( bodyId, massData );

	ENSURE_SMALL( b3Body_GetInverseMass( bodyId ), 1e-6f );

	b3Matrix3 localInertia = b3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z, 1e-6f );

	b3Matrix3 invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x, 1e-6f );
	ENSURE_SMALL( invWorld.cy.y, 1e-6f );
	ENSURE_SMALL( invWorld.cz.z, 1e-6f );

	b3DestroyWorld( worldId );
	return 0;
}

// The stored linear velocity tracks the center of mass. Moving the center picks a different material
// point, so a spinning body must have its velocity re-referenced by omega x (newCenter - oldCenter),
// otherwise the mass edit silently injects or drains kinetic energy. Under identity rotation the world
// shift equals the supplied local center, keeping the expected values exact in float.
static int SetMassDataConsistentVelocity( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 7.0f, 1.0f, -4.0f };
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	// Spin about the origin center, then shift the center of mass off the origin.
	b3Vec3 omega = { 1.0f, 2.0f, 4.0f };
	b3Body_SetLinearVelocity( bodyId, (b3Vec3){ 1.0f, -2.0f, 3.0f } );
	b3Body_SetAngularVelocity( bodyId, omega );

	b3Vec3 center = { 0.5f, 0.25f, 0.125f };
	b3MassData massData = { 3.0f, center, kDiagInertia };
	b3Body_SetMassData( bodyId, massData );

	// omega x center = ( 2*0.125 - 4*0.25, 4*0.5 - 1*0.125, 1*0.25 - 2*0.5 ) = ( -0.75, 1.875, -0.75 )
	b3Vec3 v = b3Body_GetLinearVelocity( bodyId );
	ENSURE_SMALL( v.x - ( 1.0f - 0.75f ), 1e-6f );
	ENSURE_SMALL( v.y - ( -2.0f + 1.875f ), 1e-6f );
	ENSURE_SMALL( v.z - ( 3.0f - 0.75f ), 1e-6f );

	// Only the reference point moved, the angular velocity is untouched.
	b3Vec3 w = b3Body_GetAngularVelocity( bodyId );
	ENSURE_SMALL( w.x - omega.x, 1e-6f );
	ENSURE_SMALL( w.y - omega.y, 1e-6f );
	ENSURE_SMALL( w.z - omega.z, 1e-6f );

	b3DestroyWorld( worldId );
	return 0;
}

// Extents bound the shapes about the center of mass, per axis. An offset shape must count its
// offset, not just its own size.
static int ShapeExtents( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;

	// Kinematic bodies measure from the body origin
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_kinematicBody;

	b3BodyId capsuleId = b3CreateBody( worldId, &bodyDef );
	b3Capsule capsule = { { -2.0f, 0.0f, 0.0f }, { -1.0f, 0.0f, 0.0f }, 0.2f };
	b3CreateCapsuleShape( capsuleId, &shapeDef, &capsule );

	b3Vec3 maxExtent = b3Body_GetMaxExtent( capsuleId );
	ENSURE_SMALL( maxExtent.x - 2.2f, 1e-5f );
	ENSURE_SMALL( maxExtent.y - 0.2f, 1e-5f );
	ENSURE_SMALL( maxExtent.z - 0.2f, 1e-5f );
	ENSURE_SMALL( b3Body_GetMinExtent( capsuleId ) - 0.2f, 1e-5f );

	b3BodyId sphereId = b3CreateBody( worldId, &bodyDef );
	b3Sphere sphere = { { 1.0f, 2.0f, 3.0f }, 0.5f };
	b3CreateSphereShape( sphereId, &shapeDef, &sphere );

	maxExtent = b3Body_GetMaxExtent( sphereId );
	ENSURE_SMALL( maxExtent.x - 1.5f, 1e-5f );
	ENSURE_SMALL( maxExtent.y - 2.5f, 1e-5f );
	ENSURE_SMALL( maxExtent.z - 3.5f, 1e-5f );
	ENSURE_SMALL( b3Body_GetMinExtent( sphereId ) - 0.5f, 1e-5f );

	// Dynamic bodies measure from the center of mass. A light sphere hung off a cube pulls the
	// center toward it, so the far side of the sphere is the widest point.
	bodyDef.type = b3_dynamicBody;
	b3BodyId cubeId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull cube = b3MakeCubeHull( 0.5f );
	b3CreateHullShape( cubeId, &shapeDef, &cube.base );
	b3Sphere offsetSphere = { { 1.0f, 0.0f, 0.0f }, 0.2f };
	b3CreateSphereShape( cubeId, &shapeDef, &offsetSphere );

	b3Vec3 localCenter = b3Body_GetLocalCenter( cubeId );
	ENSURE( 0.0f < localCenter.x && localCenter.x < 0.5f );

	maxExtent = b3Body_GetMaxExtent( cubeId );
	ENSURE_SMALL( maxExtent.x - ( 1.2f - localCenter.x ), 1e-5f );
	ENSURE_SMALL( maxExtent.y - 0.5f, 1e-5f );
	ENSURE_SMALL( maxExtent.z - 0.5f, 1e-5f );
	ENSURE_SMALL( b3Body_GetMinExtent( cubeId ) - 0.2f, 1e-5f );

	b3Vec3 originExtent = b3Body_GetMaxExtentFromOrigin( cubeId );
	ENSURE_SMALL( originExtent.x - 1.2f, 1e-5f );
	ENSURE_SMALL( originExtent.y - 0.5f, 1e-5f );
	ENSURE_SMALL( originExtent.z - 0.5f, 1e-5f );

	// A mesh has no mass, so the sphere alone places the center at x = 1 and the far edge of the
	// mesh at x = -3 is four units out.
	b3Vec3 vertices[6] = {
		{ -3.0f, 0.0f, -1.0f }, { -2.0f, 0.0f, 1.0f }, { -1.0f, 0.0f, -1.0f },
		{ 1.0f, 0.0f, -1.0f },	{ 2.0f, 0.0f, 1.0f },	{ 3.0f, 0.0f, -1.0f },
	};
	int32_t indices[6] = { 0, 1, 2, 3, 4, 5 };
	b3MeshDef meshDef = { 0 };
	meshDef.vertices = vertices;
	meshDef.stride = sizeof( b3Vec3 );
	meshDef.indices = indices;
	meshDef.vertexCount = 6;
	meshDef.triangleCount = 2;
	b3MeshData* mesh = b3CreateMesh( &meshDef, NULL, 0 );

	b3BodyId meshId = b3CreateBody( worldId, &bodyDef );
	b3CreateSphereShape( meshId, &shapeDef, &offsetSphere );
	b3CreateMeshShape( meshId, &shapeDef, mesh, (b3Vec3){ 1.0f, 1.0f, 1.0f } );

	localCenter = b3Body_GetLocalCenter( meshId );
	ENSURE_SMALL( localCenter.x - 1.0f, 1e-5f );

	maxExtent = b3Body_GetMaxExtent( meshId );
	ENSURE_SMALL( maxExtent.x - 4.0f, 1e-4f );
	ENSURE_SMALL( maxExtent.y - 0.2f, 1e-4f );
	ENSURE_SMALL( maxExtent.z - 1.0f, 1e-4f );
	ENSURE_SMALL( b3Body_GetMinExtent( meshId ) - 0.2f, 1e-5f );

	b3DestroyWorld( worldId );
	b3DestroyMesh( mesh );
	return 0;
}

static int CompoundInertiaConsistency( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 0.3f, -0.8f, 0.5f } ), 1.3f );
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull boxA = b3MakeOffsetBoxHull( 0.5f, 0.25f, 0.5f, (b3Vec3){ 1.0f, 1.0f, 0.0f } );
	b3BoxHull boxB = b3MakeOffsetBoxHull( 0.3f, 0.6f, 0.2f, (b3Vec3){ -0.8f, -0.4f, 0.3f } );
	b3CreateHullShape( bodyId, &shapeDef, &boxA.base );
	b3CreateHullShape( bodyId, &shapeDef, &boxB.base );
	b3Body_UpdateMassFromShapes( bodyId );

	b3Matrix3 local = b3Body_GetLocalRotationalInertia( bodyId );
	ENSURE( b3AbsFloat( local.cy.x ) > 0.1f );

	b3Matrix3 r = b3MakeMatrixFromQuat( bodyDef.rotation );
	b3Matrix3 world = b3MulMM( b3MulMM( r, local ), b3Transpose( r ) );
	b3Matrix3 invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	b3Matrix3 product = b3MulMM( invWorld, world );

	ENSURE_SMALL( product.cx.x - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cy.y - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cz.z - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cx.y, 1.0e-4f );
	ENSURE_SMALL( product.cx.z, 1.0e-4f );
	ENSURE_SMALL( product.cy.x, 1.0e-4f );
	ENSURE_SMALL( product.cy.z, 1.0e-4f );
	ENSURE_SMALL( product.cz.x, 1.0e-4f );
	ENSURE_SMALL( product.cz.y, 1.0e-4f );

	b3Quat q2 = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ -1.0f, 0.2f, 0.4f } ), -2.1f );
	b3Body_SetTransform( bodyId, (b3WorldTransform){ b3Body_GetPosition( bodyId ), q2 } );
	r = b3MakeMatrixFromQuat( q2 );
	world = b3MulMM( b3MulMM( r, local ), b3Transpose( r ) );
	invWorld = b3Body_GetWorldInverseRotationalInertia( bodyId );
	product = b3MulMM( invWorld, world );
	ENSURE_SMALL( product.cx.x - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cy.y - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cz.z - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cy.x, 1.0e-4f );
	ENSURE_SMALL( product.cz.y, 1.0e-4f );

	b3DestroyWorld( worldId );
	return 0;
}

static b3BodyId CreateSpinningHullBody( b3WorldId worldId, float x, const b3HullData* hull )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position.x = x;
	bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 0.3f, -0.8f, 0.5f } ), 1.3f );
	bodyDef.angularVelocity = (b3Vec3){ 1.0f, -2.0f, 3.0f };
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape( bodyId, &shapeDef, hull );
	return bodyId;
}

// Bodies within the isotropic tolerance skip the gyroscopic solve, so in free flight the world
// angular velocity is untouched. Anisotropic bodies precess.
static int IsotropicInertiaTolerance( void )
{
	b3Vec3 w0 = { 1.0f, -2.0f, 3.0f };

	b3HullData* rock = b3CreateRock( 0.5f );
	b3HullData* complex = b3CreateComplexHull( 0.5f );
	b3BoxHull cube = b3MakeCubeHull( 0.5f );
	b3Transform cubeTransform = { b3Vec3_zero, b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 1.0f, 2.0f, 3.0f } ), 0.7f ) };
	b3BoxHull rotatedCube = b3MakeTransformedBoxHull( 0.5f, 0.5f, 0.5f, cubeTransform );
	b3BoxHull plank = b3MakeBoxHull( 0.5f, 1.0f, 0.25f );

	{
		b3WorldDef worldDef = b3DefaultWorldDef();
		worldDef.gravity = b3Vec3_zero;
		b3WorldId worldId = b3CreateWorld( &worldDef );

		b3BodyId rockId = CreateSpinningHullBody( worldId, 0.0f, rock );
		b3BodyId complexId = CreateSpinningHullBody( worldId, 5.0f, complex );
		b3BodyId cubeId = CreateSpinningHullBody( worldId, 10.0f, &cube.base );
		b3BodyId rotatedCubeId = CreateSpinningHullBody( worldId, 15.0f, &rotatedCube.base );
		b3BodyId plankId = CreateSpinningHullBody( worldId, 20.0f, &plank.base );

		ENSURE( HasGyroscopicTorque( rockId ) == false );
		ENSURE( HasGyroscopicTorque( complexId ) == false );
		ENSURE( HasGyroscopicTorque( cubeId ) == false );
		ENSURE( HasGyroscopicTorque( rotatedCubeId ) == false );
		ENSURE( HasGyroscopicTorque( plankId ) );

		for ( int i = 0; i < 10; ++i )
		{
			b3World_Step( worldId, 1.0f / 60.0f, 4 );
		}

		b3Vec3 w = b3Body_GetAngularVelocity( rockId );
		ENSURE( w.x == w0.x && w.y == w0.y && w.z == w0.z );
		w = b3Body_GetAngularVelocity( complexId );
		ENSURE( w.x == w0.x && w.y == w0.y && w.z == w0.z );
		w = b3Body_GetAngularVelocity( rotatedCubeId );
		ENSURE( w.x == w0.x && w.y == w0.y && w.z == w0.z );
		w = b3Body_GetAngularVelocity( plankId );
		ENSURE( b3Length( b3Sub( w, w0 ) ) > 0.01f );

		b3Body_SetRotationFixed( plankId, true );
		ENSURE( HasGyroscopicTorque( plankId ) == false );

		// Gyroscopic torque stays off until a mass update proves the body anisotropic
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position.x = 25.0f;
		bodyDef.angularVelocity = w0;
		b3BodyId emptyId = b3CreateBody( worldId, &bodyDef );
		ENSURE( HasGyroscopicTorque( emptyId ) == false );

		bodyDef.position.x = 30.0f;
		b3BodyId deferredId = b3CreateBody( worldId, &bodyDef );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.updateBodyMass = false;
		b3CreateHullShape( deferredId, &shapeDef, &plank.base );
		ENSURE( HasGyroscopicTorque( deferredId ) == false );

		b3Body_UpdateMassFromShapes( deferredId );
		ENSURE( HasGyroscopicTorque( deferredId ) );

		b3DestroyWorld( worldId );
	}

	{
		b3WorldDef worldDef = b3DefaultWorldDef();
		worldDef.gravity = b3Vec3_zero;
		worldDef.isotropicInertiaTolerance = 0.0f;
		b3WorldId worldId = b3CreateWorld( &worldDef );

		b3BodyId rockId = CreateSpinningHullBody( worldId, 0.0f, rock );
		b3BodyId cubeId = CreateSpinningHullBody( worldId, 10.0f, &cube.base );

		ENSURE( HasGyroscopicTorque( rockId ) );
		ENSURE( HasGyroscopicTorque( cubeId ) == false );

		for ( int i = 0; i < 10; ++i )
		{
			b3World_Step( worldId, 1.0f / 60.0f, 4 );
		}

		b3Vec3 w = b3Body_GetAngularVelocity( rockId );
		ENSURE( b3Length( b3Sub( w, w0 ) ) > 0.001f );

		b3DestroyWorld( worldId );
	}

	b3DestroyHull( rock );
	b3DestroyHull( complex );
	return 0;
}

// A body move index is only valid until the next step clears the move events. A body that leaves
// the awake set keeps its index, so putting it to sleep later must not touch another body's event.
static int StaleMoveIndexSleep( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	enum
	{
		e_count = 16
	};

	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3BodyId bodyIds[e_count];
	for ( int i = 0; i < e_count; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 2.0f * i, 10.0f, 0.0f };
		bodyIds[i] = b3CreateBody( worldId, &bodyDef );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3CreateSphereShape( bodyIds[i], &shapeDef, &sphere );
	}

	b3World_Step( worldId, 1.0f / 60.0f, 4 );

	// Disable/enable leaves an index that now belongs to another body
	b3Body_SetEnabled( bodyIds[0], false );
	b3World_Step( worldId, 1.0f / 60.0f, 4 );
	b3Body_SetEnabled( bodyIds[0], true );
	b3Body_SetAwake( bodyIds[0], false );
	ENSURE( b3Body_IsAwake( bodyIds[0] ) == false );

	b3BodyEvents events = b3World_GetBodyEvents( worldId );
	ENSURE( events.moveCount == e_count - 1 );
	for ( int i = 0; i < events.moveCount; ++i )
	{
		ENSURE( events.moveEvents[i].fellAsleep == false );
	}

	// Disable/enable leaves an index past the end of the events
	b3Body_SetEnabled( bodyIds[15], false );
	b3World_Step( worldId, 1.0f / 60.0f, 4 );
	b3Body_SetEnabled( bodyIds[15], true );
	b3Body_SetAwake( bodyIds[15], false );
	ENSURE( b3Body_IsAwake( bodyIds[15] ) == false );

	// A zero time step clears the events without assigning new indices
	b3World_Step( worldId, 1.0f / 60.0f, 4 );
	b3World_Step( worldId, 0.0f, 4 );
	b3Body_SetAwake( bodyIds[1], false );
	ENSURE( b3Body_IsAwake( bodyIds[1] ) == false );
	ENSURE( b3World_GetBodyEvents( worldId ).moveCount == 0 );

	b3DestroyWorld( worldId );
	return 0;
}

int BodyTest( void )
{
	RUN_SUBTEST( StaleMoveIndexSleep );
	RUN_SUBTEST( FarSingleSphereMass );
	RUN_SUBTEST( FarCubeSphereMass );
	RUN_SUBTEST( DeferredMassExtents );
	RUN_SUBTEST( SetMassDataRoundTrip );
	RUN_SUBTEST( SetMassDataWorldInertiaRotated );
	RUN_SUBTEST( SetMassDataFixedRotation );
	RUN_SUBTEST( FixedRotationRejectsSpin );
	RUN_SUBTEST( SetMassDataZeroMass );
	RUN_SUBTEST( SetMassDataConsistentVelocity );
	RUN_SUBTEST( ShapeExtents );
	RUN_SUBTEST( CompoundInertiaConsistency );
	RUN_SUBTEST( IsotropicInertiaTolerance );
	return 0;
}
