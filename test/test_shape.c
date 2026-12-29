// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "physics_world.h"
#include "shape.h"
#include "test_macros.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "box3d/math_functions.h"

#include <float.h>
#include <math.h>
#include <string.h>

static b3Capsule capsule = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 1.0f };
static b3Sphere sphere = { { 1.0f, 0.0f, 0.0f }, 1.0f };
static b3BoxHull box = { 0 };

#define N 4

static int ShapeMassTest( void )
{
	// Sphere
	{
		b3MassData md = b3ComputeSphereMass( &sphere, 1.0f );
		float mass = 4.0f / 3.0f * B3_PI;
		ENSURE_SMALL( md.mass - mass, FLT_EPSILON );
		ENSURE( md.center.x == 1.0f && md.center.y == 0.0f );

		// Inertia is now about the shape center of mass, so the offset does not appear.
		float inertia = 2.0f / 5.0f * mass;
		ENSURE_SMALL( md.inertia.cx.x - inertia, FLT_EPSILON );
		ENSURE_SMALL( md.inertia.cy.y - inertia, FLT_EPSILON );
		ENSURE_SMALL( md.inertia.cz.z - inertia, FLT_EPSILON );
	}

	// Analytic box hull
	{
		b3MassData md = b3ComputeHullMass( &box.base, 1.0f );
		float mass = 2.0f * 2.0f * 2.0f;
		ENSURE_SMALL( md.mass - mass, FLT_EPSILON );
		ENSURE_SMALL( md.center.x, FLT_EPSILON );
		ENSURE_SMALL( md.center.y, FLT_EPSILON );
		ENSURE_SMALL( md.center.z, FLT_EPSILON );
		float inertia = ( 1.0f / 12.0f ) * mass * ( 2.0f * 2.0f + 2.0f * 2.0f );
		ENSURE_SMALL( md.inertia.cx.x - inertia, 2.0f * FLT_EPSILON );
		ENSURE_SMALL( md.inertia.cy.y - inertia, 2.0f * FLT_EPSILON );
		ENSURE_SMALL( md.inertia.cz.z - inertia, 2.0f * FLT_EPSILON );
	}

	// Translated box
	{
		b3Vec3 offset = { 0.4f, -0.7f, 0.1f };
		b3Transform transform = {
			.p = offset,
			.q = b3Quat_identity,
		};
		b3Vec3 h = { 0.25f, 0.5f, 0.3f };
		b3BoxHull b1 = b3MakeBoxHull( h.x, h.y, h.z );
		b3BoxHull b2 = b3MakeTransformedBoxHull( h.x, h.y, h.z, transform );

		b3MassData m1 = b3ComputeHullMass( &b1.base, 1.0f );
		b3MassData m2 = b3ComputeHullMass( &b2.base, 1.0f );

		ENSURE_SMALL( m1.mass - m2.mass, FLT_EPSILON );

		b3Matrix3 d = b3SubMM( b1.base.centralInertia, b2.base.centralInertia );
		ENSURE_SMALL( d.cx.x, FLT_EPSILON );
		ENSURE_SMALL( d.cx.y, FLT_EPSILON );
		ENSURE_SMALL( d.cx.z, FLT_EPSILON );
		ENSURE_SMALL( d.cy.x, FLT_EPSILON );
		ENSURE_SMALL( d.cy.y, FLT_EPSILON );
		ENSURE_SMALL( d.cy.z, FLT_EPSILON );
		ENSURE_SMALL( d.cz.x, FLT_EPSILON );
		ENSURE_SMALL( d.cz.y, FLT_EPSILON );
		ENSURE_SMALL( d.cz.z, FLT_EPSILON );

		ENSURE_SMALL( m2.center.x - offset.x, FLT_EPSILON );
		ENSURE_SMALL( m2.center.y - offset.y, FLT_EPSILON );
		ENSURE_SMALL( m2.center.z - offset.z, FLT_EPSILON );
	}

	// Rotated box
	{
		b3Vec3 h1 = { 0.25f, 0.5f, 0.3f };
		b3Vec3 h2 = { 0.25f, 0.3f, 0.5f };
		b3Quat q = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisY, b3Vec3_axisZ );
		b3Transform transform = {
			.p = b3Vec3_zero,
			.q = q,
		};
		b3BoxHull b1 = b3MakeTransformedBoxHull( h1.x, h1.y, h1.z, transform );
		b3BoxHull b2 = b3MakeBoxHull( h2.x, h2.y, h2.z );

		b3MassData m1 = b3ComputeHullMass( &b1.base, 1.0f );
		b3MassData m2 = b3ComputeHullMass( &b2.base, 1.0f );

		ENSURE_SMALL( m1.mass - m2.mass, FLT_EPSILON );

		b3Matrix3 d = b3SubMM( b1.base.centralInertia, b2.base.centralInertia );
		ENSURE_SMALL( d.cx.x, FLT_EPSILON );
		ENSURE_SMALL( d.cx.y, FLT_EPSILON );
		ENSURE_SMALL( d.cx.z, FLT_EPSILON );
		ENSURE_SMALL( d.cy.x, FLT_EPSILON );
		ENSURE_SMALL( d.cy.y, FLT_EPSILON );
		ENSURE_SMALL( d.cy.z, FLT_EPSILON );
		ENSURE_SMALL( d.cz.x, FLT_EPSILON );
		ENSURE_SMALL( d.cz.y, FLT_EPSILON );
		ENSURE_SMALL( d.cz.z, FLT_EPSILON );

		ENSURE_SMALL( m1.center.x - m2.center.x, FLT_EPSILON );
		ENSURE_SMALL( m1.center.y - m2.center.y, FLT_EPSILON );
		ENSURE_SMALL( m1.center.z - m2.center.z, FLT_EPSILON );
	}

	// Transformed box
	{
		b3Vec3 offset = { 0.4f, -0.7f, 0.1f };
		b3Vec3 h1 = { 0.25f, 0.5f, 0.3f };
		b3Vec3 h2 = { 0.25f, 0.3f, 0.5f };
		b3Quat q = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisY, b3Vec3_axisZ );
		b3Transform transform = {
			.p = offset,
			.q = q,
		};
		b3BoxHull b1 = b3MakeTransformedBoxHull( h1.x, h1.y, h1.z, transform );
		b3BoxHull b2 = b3MakeBoxHull( h2.x, h2.y, h2.z );

		b3MassData m1 = b3ComputeHullMass( &b1.base, 1.0f );
		b3MassData m2 = b3ComputeHullMass( &b2.base, 1.0f );

		ENSURE_SMALL( m1.mass - m2.mass, FLT_EPSILON );

		b3Matrix3 d = b3SubMM( b1.base.centralInertia, b2.base.centralInertia );
		ENSURE_SMALL( d.cx.x, FLT_EPSILON );
		ENSURE_SMALL( d.cx.y, FLT_EPSILON );
		ENSURE_SMALL( d.cx.z, FLT_EPSILON );
		ENSURE_SMALL( d.cy.x, FLT_EPSILON );
		ENSURE_SMALL( d.cy.y, FLT_EPSILON );
		ENSURE_SMALL( d.cy.z, FLT_EPSILON );
		ENSURE_SMALL( d.cz.x, FLT_EPSILON );
		ENSURE_SMALL( d.cz.y, FLT_EPSILON );
		ENSURE_SMALL( d.cz.z, FLT_EPSILON );

		ENSURE_SMALL( m1.center.x - offset.x, FLT_EPSILON );
		ENSURE_SMALL( m1.center.y - offset.y, FLT_EPSILON );
		ENSURE_SMALL( m1.center.z - offset.z, FLT_EPSILON );
	}

	// Capsule
	{
		float radius = capsule.radius;
		float length = b3Distance( capsule.center1, capsule.center2 );

		// Capsule along x-axis
		b3MassData md = b3ComputeCapsuleMass( &capsule, 1.0f );

		// Box that fully contains capsule. Upper bound on capsule mass.
		b3BoxHull r = b3MakeBoxHull( radius + 0.5f * length, radius, radius );
		b3MassData mdUpper = b3ComputeHullMass( &r.base, 1.0f );

		// Approximate capsule using convex hull. This should be a lower bound on the
		// capsule mass.
		b3Vec3 points[2 * N * N];
		float d = B3_PI / ( N - 1.0f );
		float angle1 = -0.5f * B3_PI;
		int index = 0;
		for ( int i = 0; i < N; ++i )
		{
			float s1 = sinf( angle1 );
			float c1 = cosf( angle1 );
			float angle2 = -0.5f * B3_PI;
			for ( int j = 0; j < N; ++j )
			{
				points[index].x = 1.0f + radius * c1;
				points[index].y = radius * s1 * cosf( angle2 );
				points[index].z = radius * s1 * sinf( angle2 );
				angle2 += d;
				index += 1;
			}

			angle1 += d;
		}

		angle1 = 0.5f * B3_PI;
		for ( int i = 0; i < N; ++i )
		{
			float s1 = sinf( angle1 );
			float c1 = cosf( angle1 );
			float angle2 = -0.5f * B3_PI;
			for ( int j = 0; j < N; ++j )
			{
				points[index].x = -1.0f + radius * c1;
				points[index].y = radius * s1 * cosf( angle2 );
				points[index].z = radius * s1 * sinf( angle2 );
				angle2 += d;
				index += 1;
			}

			angle1 += d;
		}

		ENSURE( index == 2 * N * N );

		b3HullData* hull = b3CreateHull( points, 2 * N * N, 2 * N * N );
		b3MassData mdLower = b3ComputeHullMass( hull, 1.0f );

		ENSURE( mdLower.mass < md.mass && md.mass < mdUpper.mass );
		ENSURE( mdLower.inertia.cx.x < md.inertia.cx.x && md.inertia.cx.x < mdUpper.inertia.cx.x );
		ENSURE( mdLower.inertia.cy.y < md.inertia.cy.y && md.inertia.cy.y < mdUpper.inertia.cy.y );
		ENSURE( mdLower.inertia.cz.z < md.inertia.cz.z && md.inertia.cz.z < mdUpper.inertia.cz.z );

		b3DestroyHull( hull );
	}

	return 0;
}

static int ShapeAABBTest( void )
{
	{
		b3AABB b = b3ComputeSphereBounds( &sphere, b3Transform_identity );
		ENSURE_SMALL( b.lowerBound.x, FLT_EPSILON );
		ENSURE_SMALL( b.lowerBound.y + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.lowerBound.z + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.x - 2.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.y - 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.z - 1.0f, FLT_EPSILON );
	}

	{
		b3AABB b = b3ComputeCapsuleBounds( &capsule, b3Transform_identity );
		ENSURE_SMALL( b.lowerBound.x + 2.0f, FLT_EPSILON );
		ENSURE_SMALL( b.lowerBound.y + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.lowerBound.z + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.x - 2.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.y - 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.z - 1.0f, FLT_EPSILON );
	}
	{
		b3AABB b = b3ComputeHullBounds( &box.base, b3Transform_identity );
		ENSURE_SMALL( b.lowerBound.x + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.lowerBound.y + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.lowerBound.z + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.x - 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.y - 1.0f, FLT_EPSILON );
		ENSURE_SMALL( b.upperBound.z - 1.0f, FLT_EPSILON );
	}

	return 0;
}

#if 0
static int PointInShapeTest( void )
{
	b3Vec2 p1 = { 0.5f, 0.5f };
	b3Vec2 p2 = { 4.0f, -4.0f };

	{
		bool hit;
		hit = b3PointInSphere( p1, &sphere );
		ENSURE( hit == true );
		hit = b3PointInSphere( p2, &sphere );
		ENSURE( hit == false );
	}

	{
		bool hit;
		hit = b3PointInPolygon( p1, &box );
		ENSURE( hit == true );
		hit = b3PointInPolygon( p2, &box );
		ENSURE( hit == false );
	}

	return 0;
}
#endif

// Shared assertions for a surface hit. The normal points outward toward the ray,
// the point sits on the surface, and the point lies on the ray at the reported fraction.
static int CheckCastHit( b3CastOutput out, b3Vec3 origin, b3Vec3 translation, b3Vec3 point, b3Vec3 normal, float fraction,
						 float tol )
{
	ENSURE( out.hit );
	ENSURE_SMALL( out.fraction - fraction, tol );
	ENSURE_SMALL( out.point.x - point.x, tol );
	ENSURE_SMALL( out.point.y - point.y, tol );
	ENSURE_SMALL( out.point.z - point.z, tol );
	ENSURE_SMALL( out.normal.x - normal.x, tol );
	ENSURE_SMALL( out.normal.y - normal.y, tol );
	ENSURE_SMALL( out.normal.z - normal.z, tol );

	b3Vec3 onRay = b3MulAdd( origin, out.fraction, translation );
	ENSURE_SMALL( b3Distance( out.point, onRay ), tol );
	return 0;
}

// The shared initial overlap convention: a ray starting inside a solid reports the origin
// with zero fraction and no normal.
static int CheckInitialOverlap( b3CastOutput out, b3Vec3 origin )
{
	ENSURE( out.hit );
	ENSURE( out.fraction == 0.0f );
	ENSURE_SMALL( b3Distance( out.point, origin ), FLT_EPSILON );
	ENSURE( out.normal.x == 0.0f && out.normal.y == 0.0f && out.normal.z == 0.0f );
	return 0;
}

static int RayCastSphereHitTest( void )
{
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 1.0f };

	// Hit along each principal axis. Surface at distance 3 over a length 8 ray.
	{
		b3RayCastInput input = { { -4.0f, 0.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRaySphere( &s, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ -1.0f, 0.0f, 0.0f }, (b3Vec3){ -1.0f, 0.0f, 0.0f },
						   3.0f / 8.0f, 1e-5f ) )
			return 1;
	}
	{
		b3RayCastInput input = { { 0.0f, 4.0f, 0.0f }, { 0.0f, -8.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRaySphere( &s, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ 0.0f, 1.0f, 0.0f }, (b3Vec3){ 0.0f, 1.0f, 0.0f },
						   3.0f / 8.0f, 1e-5f ) )
			return 1;
	}
	{
		b3RayCastInput input = { { 0.0f, 0.0f, -4.0f }, { 0.0f, 0.0f, 8.0f }, 1.0f };
		b3CastOutput out = b3CastRaySphere( &s, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ 0.0f, 0.0f, -1.0f }, (b3Vec3){ 0.0f, 0.0f, -1.0f },
						   3.0f / 8.0f, 1e-5f ) )
			return 1;
	}

	// Offset center, hit partway along the ray.
	{
		b3Sphere s2 = { { 5.0f, 0.0f, 0.0f }, 2.0f };
		b3RayCastInput input = { { 0.0f, 0.0f, 0.0f }, { 10.0f, 0.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRaySphere( &s2, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ 3.0f, 0.0f, 0.0f }, (b3Vec3){ -1.0f, 0.0f, 0.0f },
						   0.3f, 1e-5f ) )
			return 1;
	}

	// Diagonal ray straight through the center.
	{
		float k = 0.70710678f;
		b3RayCastInput input = { { -3.0f, -3.0f, 0.0f }, { 6.0f, 6.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRaySphere( &s, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ -k, -k, 0.0f }, (b3Vec3){ -k, -k, 0.0f }, 0.382149f,
						   1e-4f ) )
			return 1;
	}

	return 0;
}

static int RayCastSphereMissTest( void )
{
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 1.0f };

	// Pointing away.
	{
		b3RayCastInput input = { { -4.0f, 0.0f, 0.0f }, { -8.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRaySphere( &s, &input ).hit == false );
	}
	// Passes wide of the sphere.
	{
		b3RayCastInput input = { { -4.0f, 3.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRaySphere( &s, &input ).hit == false );
	}
	// Aimed at the sphere but the translation stops short.
	{
		b3RayCastInput input = { { -4.0f, 0.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 0.3f };
		ENSURE( b3CastRaySphere( &s, &input ).hit == false );
	}
	return 0;
}

static int RayCastSphereClipTest( void )
{
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 1.0f };

	// The surface is reached at fraction 3/8. Straddle it with maxFraction.
	{
		b3RayCastInput input = { { -4.0f, 0.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 0.374f };
		ENSURE( b3CastRaySphere( &s, &input ).hit == false );
	}
	{
		b3RayCastInput input = { { -4.0f, 0.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 0.376f };
		b3CastOutput out = b3CastRaySphere( &s, &input );
		ENSURE( out.hit );
		ENSURE_SMALL( out.fraction - 3.0f / 8.0f, 1e-5f );
	}
	return 0;
}

static int RayCastSphereInteriorTest( void )
{
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 1.0f };

	// Origin inside reports the origin with zero fraction.
	{
		b3RayCastInput input = { { 0.3f, 0.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRaySphere( &s, &input );
		ENSURE( out.hit );
		ENSURE( out.fraction == 0.0f );
		ENSURE_SMALL( b3Distance( out.point, input.origin ), FLT_EPSILON );
	}
	// Zero length ray inside.
	{
		b3RayCastInput input = { { 0.5f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRaySphere( &s, &input );
		ENSURE( out.hit );
		ENSURE_SMALL( b3Distance( out.point, input.origin ), FLT_EPSILON );
	}
	// Zero length ray outside.
	{
		b3RayCastInput input = { { 3.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRaySphere( &s, &input ).hit == false );
	}
	return 0;
}

static int RayCastSphereGrazeTest( void )
{
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 1.0f };

	// Just inside the radius grazes a hit, just outside misses.
	{
		b3RayCastInput input = { { -4.0f, 0.999f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRaySphere( &s, &input ).hit );
	}
	{
		b3RayCastInput input = { { -4.0f, 1.001f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRaySphere( &s, &input ).hit == false );
	}
	return 0;
}

// Capsule along x from -2 to 2, radius 1. Reused by the capsule ray cast subtests.
static const b3Capsule rayCapsule = { { -2.0f, 0.0f, 0.0f }, { 2.0f, 0.0f, 0.0f }, 1.0f };

static int RayCastCapsuleSideTest( void )
{
	// Perpendicular hit on the cylindrical side. Surface at distance 2 over a length 6 ray.
	{
		b3RayCastInput input = { { 0.0f, 3.0f, 0.0f }, { 0.0f, -6.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ 0.0f, 1.0f, 0.0f }, (b3Vec3){ 0.0f, 1.0f, 0.0f },
						   1.0f / 3.0f, 1e-5f ) )
			return 1;
	}
	// Same from +z to exercise the other transverse direction.
	{
		b3RayCastInput input = { { 0.0f, 0.0f, 3.0f }, { 0.0f, 0.0f, -6.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ 0.0f, 0.0f, 1.0f }, (b3Vec3){ 0.0f, 0.0f, 1.0f },
						   1.0f / 3.0f, 1e-5f ) )
			return 1;
	}
	// Side hit nearer the c1 end.
	{
		b3RayCastInput input = { { -1.0f, 3.0f, 0.0f }, { 0.0f, -6.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ -1.0f, 1.0f, 0.0f }, (b3Vec3){ 0.0f, 1.0f, 0.0f },
						   1.0f / 3.0f, 1e-5f ) )
			return 1;
	}
	return 0;
}

static int RayCastCapsuleObliqueTest( void )
{
	// Oblique ray in the z=0 plane. It crosses y=1 inside the cylinder span, so the
	// normal stays transverse. Exercises the non perpendicular ray/axis solve where
	// dot(axis, rayAxis) != 0.
	b3RayCastInput input = { { -3.0f, 3.0f, 0.0f }, { 4.0f, -4.0f, 0.0f }, 1.0f };
	b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
	return CheckCastHit( out, input.origin, input.translation, (b3Vec3){ -1.0f, 1.0f, 0.0f }, (b3Vec3){ 0.0f, 1.0f, 0.0f }, 0.5f,
						 1e-4f );
}

static int RayCastCapsuleCapTest( void )
{
	float k = 0.70710678f;

	// Collinear ray hits the c2 hemisphere from beyond the end.
	{
		b3RayCastInput input = { { 5.0f, 0.0f, 0.0f }, { -8.0f, 0.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ 3.0f, 0.0f, 0.0f }, (b3Vec3){ 1.0f, 0.0f, 0.0f },
						   1.0f / 4.0f, 1e-5f ) )
			return 1;
	}
	// Off-axis ray through the c2 cap center, approaching from outside the cylinder.
	{
		b3RayCastInput input = { { 4.0f, 2.0f, 0.0f }, { -4.0f, -4.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ 2.0f + k, k, 0.0f }, (b3Vec3){ k, k, 0.0f }, 0.323223f,
						   1e-4f ) )
			return 1;
	}
	// Mirror through the c1 cap center.
	{
		b3RayCastInput input = { { -4.0f, 2.0f, 0.0f }, { 4.0f, -4.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		if ( CheckCastHit( out, input.origin, input.translation, (b3Vec3){ -2.0f - k, k, 0.0f }, (b3Vec3){ -k, k, 0.0f },
						   0.323223f, 1e-4f ) )
			return 1;
	}
	return 0;
}

static int RayCastCapsuleMissTest( void )
{
	// Pointing away.
	{
		b3RayCastInput input = { { 0.0f, 3.0f, 0.0f }, { 0.0f, 4.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}
	// Crosses above the axis more than a radius away.
	{
		b3RayCastInput input = { { 0.0f, 4.0f, 2.0f }, { 0.0f, -8.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}
	// Aimed at the side but the translation stops short.
	{
		b3RayCastInput input = { { 0.0f, 5.0f, 0.0f }, { 0.0f, -1.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}
	// Parallel to the axis and outside the cylinder.
	{
		b3RayCastInput input = { { 0.0f, 3.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}
	// Descends past the rounded c2 end, beyond cap reach.
	{
		b3RayCastInput input = { { 4.0f, 3.0f, 0.0f }, { 0.0f, -6.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}
	return 0;
}

static int RayCastCapsuleInteriorTest( void )
{
	// Origin on the axis between the caps.
	{
		b3RayCastInput input = { { 0.0f, 0.0f, 0.0f }, { 0.0f, -5.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		ENSURE( out.hit );
		ENSURE( out.fraction == 0.0f );
		ENSURE_SMALL( b3Distance( out.point, input.origin ), FLT_EPSILON );
	}
	// Origin inside the c2 hemisphere, past the cylinder end.
	{
		b3RayCastInput input = { { 2.5f, 0.0f, 0.0f }, { 0.0f, 0.0f, 5.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		ENSURE( out.hit );
		ENSURE( out.fraction == 0.0f );
		ENSURE_SMALL( b3Distance( out.point, input.origin ), FLT_EPSILON );
	}
	// Zero length ray inside.
	{
		b3RayCastInput input = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		ENSURE( out.hit );
		ENSURE_SMALL( b3Distance( out.point, input.origin ), FLT_EPSILON );
	}
	// Zero length ray outside.
	{
		b3RayCastInput input = { { 0.0f, 3.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}
	return 0;
}

static int RayCastCapsuleDegenerateTest( void )
{
	// Coincident centers collapse to a sphere.
	b3Capsule c = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 1.0f };
	b3RayCastInput input = { { -4.0f, 0.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
	b3CastOutput out = b3CastRayCapsule( &c, &input );
	return CheckCastHit( out, input.origin, input.translation, (b3Vec3){ -1.0f, 0.0f, 0.0f }, (b3Vec3){ -1.0f, 0.0f, 0.0f },
						 3.0f / 8.0f, 1e-5f );
}

static int RayCastCapsuleClipTest( void )
{
	// The side hit occurs at fraction 1/3. Straddle it with maxFraction.
	{
		b3RayCastInput input = { { 0.0f, 3.0f, 0.0f }, { 0.0f, -6.0f, 0.0f }, 0.3f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}
	{
		b3RayCastInput input = { { 0.0f, 3.0f, 0.0f }, { 0.0f, -6.0f, 0.0f }, 0.5f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		ENSURE( out.hit );
		ENSURE_SMALL( out.fraction - 1.0f / 3.0f, 1e-5f );
	}
	return 0;
}

// A ray within a hair of the capsule axis must still hit when it slowly converges onto the
// surface. The closest point solver is ill conditioned in this band, so this guards the near
// parallel fallback that intersects the infinite cylinder directly.
static int RayCastCapsuleParallelTest( void )
{
	// Capsule along y. A long ray almost parallel to the axis drifts inward from just outside the
	// cylinder and dips through the far endcap. The naive solve loses this hit to a determinant of zero.
	b3Capsule axisY = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 10.0f, 0.0f }, 1.0f };
	{
		b3RayCastInput input = { { 1.0001f, 100.0f, 0.0f }, { -0.001f, -200.0f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &axisY, &input );
		ENSURE( out.hit );

		// The hit lands on the capsule surface and on the ray.
		b3Vec3 onSeg = b3PointToSegmentDistance( axisY.center1, axisY.center2, out.point );
		ENSURE_SMALL( b3Distance( out.point, onSeg ) - axisY.radius, 1e-3f );
		b3Vec3 onRay = b3MulAdd( input.origin, out.fraction, input.translation );
		ENSURE_SMALL( b3Distance( out.point, onRay ), 1e-3f );
	}

	// Near parallel ray converging onto the x-axis capsule from far away.
	{
		b3RayCastInput input = { { -1000.0f, 1.0001f, 0.0f }, { 2000.0f, -0.001f, 0.0f }, 1.0f };
		b3CastOutput out = b3CastRayCapsule( &rayCapsule, &input );
		ENSURE( out.hit );
		b3Vec3 onSeg = b3PointToSegmentDistance( rayCapsule.center1, rayCapsule.center2, out.point );
		ENSURE_SMALL( b3Distance( out.point, onSeg ) - rayCapsule.radius, 1e-3f );
	}

	// Exactly parallel and outside the cylinder still misses.
	{
		b3RayCastInput input = { { 0.0f, 3.0f, 0.0f }, { 8.0f, 0.0f, 0.0f }, 1.0f };
		ENSURE( b3CastRayCapsule( &rayCapsule, &input ).hit == false );
	}

	return 0;
}

// Zero length rays and initial overlap behave the same across the solid shapes. A moving ray
// and a zero length ray that both start inside report the origin with zero fraction, and a zero
// length ray that starts outside misses.
static int RayCastOverlapConventionTest( void )
{
	b3Vec3 zero = { 0.0f, 0.0f, 0.0f };
	b3Vec3 ray = { 8.0f, 0.0f, 0.0f };

	// Sphere
	{
		b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 1.0f };
		b3Vec3 inside = { 0.2f, 0.0f, 0.0f };
		b3Vec3 outside = { 3.0f, 0.0f, 0.0f };
		b3RayCastInput moving = { inside, ray, 1.0f };
		b3RayCastInput pointInside = { inside, zero, 1.0f };
		b3RayCastInput pointOutside = { outside, zero, 1.0f };
		if ( CheckInitialOverlap( b3CastRaySphere( &s, &moving ), inside ) )
			return 1;
		if ( CheckInitialOverlap( b3CastRaySphere( &s, &pointInside ), inside ) )
			return 1;
		ENSURE( b3CastRaySphere( &s, &pointOutside ).hit == false );
	}

	// Capsule
	{
		b3Vec3 inside = { 0.0f, 0.0f, 0.0f };
		b3Vec3 outside = { 0.0f, 3.0f, 0.0f };
		b3RayCastInput moving = { inside, ray, 1.0f };
		b3RayCastInput pointInside = { inside, zero, 1.0f };
		b3RayCastInput pointOutside = { outside, zero, 1.0f };
		if ( CheckInitialOverlap( b3CastRayCapsule( &rayCapsule, &moving ), inside ) )
			return 1;
		if ( CheckInitialOverlap( b3CastRayCapsule( &rayCapsule, &pointInside ), inside ) )
			return 1;
		ENSURE( b3CastRayCapsule( &rayCapsule, &pointOutside ).hit == false );
	}

	// Hull
	{
		b3Vec3 inside = { 0.3f, 0.2f, 0.1f };
		b3Vec3 outside = { 3.0f, 0.0f, 0.0f };
		b3RayCastInput moving = { inside, ray, 1.0f };
		b3RayCastInput pointInside = { inside, zero, 1.0f };
		b3RayCastInput pointOutside = { outside, zero, 1.0f };
		if ( CheckInitialOverlap( b3CastRayHull( &box.base, &moving ), inside ) )
			return 1;
		if ( CheckInitialOverlap( b3CastRayHull( &box.base, &pointInside ), inside ) )
			return 1;
		ENSURE( b3CastRayHull( &box.base, &pointOutside ).hit == false );
	}

	return 0;
}

// Distance, in double precision, from a single precision hit point to the analytic first
// ray/sphere intersection of the same float ray. Isolates the single precision method error:
// the reference carries no float rounding, so what remains is purely what the method lost.
static double SphereHitError( b3Sphere shape, b3RayCastInput input, b3Vec3 point )
{
	double r = shape.radius;
	double sx = (double)input.origin.x - shape.center.x;
	double sy = (double)input.origin.y - shape.center.y;
	double sz = (double)input.origin.z - shape.center.z;
	double tx = input.translation.x, ty = input.translation.y, tz = input.translation.z;
	double len = sqrt( tx * tx + ty * ty + tz * tz );
	double dx = tx / len, dy = ty / len, dz = tz / len;
	double b = sx * dx + sy * dy + sz * dz;
	double c = sx * sx + sy * sy + sz * sz - r * r;
	double t = -b - sqrt( b * b - c );
	double ex = point.x - ( input.origin.x + t * dx );
	double ey = point.y - ( input.origin.y + t * dy );
	double ez = point.z - ( input.origin.z + t * dz );
	return sqrt( ex * ex + ey * ey + ez * ez );
}

// Same idea for the ray/infinite-cylinder intersection, used where the hit lands on the side.
static double CapsuleHitError( b3Capsule shape, b3RayCastInput input, b3Vec3 point )
{
	double ax = (double)shape.center2.x - shape.center1.x;
	double ay = (double)shape.center2.y - shape.center1.y;
	double az = (double)shape.center2.z - shape.center1.z;
	double alen = sqrt( ax * ax + ay * ay + az * az );
	ax /= alen, ay /= alen, az /= alen;

	double sx = (double)input.origin.x - shape.center1.x;
	double sy = (double)input.origin.y - shape.center1.y;
	double sz = (double)input.origin.z - shape.center1.z;
	double tx = input.translation.x, ty = input.translation.y, tz = input.translation.z;
	double tlen = sqrt( tx * tx + ty * ty + tz * tz );
	double dx = tx / tlen, dy = ty / tlen, dz = tz / tlen;

	double sa = sx * ax + sy * ay + sz * az;
	double da = dx * ax + dy * ay + dz * az;
	double spx = sx - sa * ax, spy = sy - sa * ay, spz = sz - sa * az;
	double dpx = dx - da * ax, dpy = dy - da * ay, dpz = dz - da * az;
	double A = dpx * dpx + dpy * dpy + dpz * dpz;
	double B = 2.0 * ( spx * dpx + spy * dpy + spz * dpz );
	double r = shape.radius;
	double C = spx * spx + spy * spy + spz * spz - r * r;
	double tau = ( -B - sqrt( B * B - 4.0 * A * C ) ) / ( 2.0 * A );
	double ex = point.x - ( input.origin.x + tau * dx );
	double ey = point.y - ( input.origin.y + tau * dy );
	double ez = point.z - ( input.origin.z + tau * dz );
	return sqrt( ex * ex + ey * ey + ez * ez );
}

// A miss is the worst possible outcome, so fold it into the error as a large sentinel.
#define RAY_MISS 1.0e30

static int RayCastFarOriginTest( void )
{
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 1.0f };
	b3Capsule c = { { -2.0f, 0.0f, 0.0f }, { 2.0f, 0.0f, 0.0f }, 1.0f };

	// (0,0,1) lies on the unit sphere and on the capsule side. The ray dives in from a far origin
	// along H + D*u for a fan of directions u skewed off the surface normal, so the capsule solve
	// sees a real perpendicular gap rather than a free exact cancellation.
	b3Vec3 h = { 0.0f, 0.0f, 1.0f };
	float offsets[] = { -0.7f, 0.0f, 0.7f };
	float distances[] = { 1e1f, 1e2f, 1e3f, 1e4f, 1e5f, 1e6f, 1e7f };

	double worstSphere[ARRAY_COUNT( distances )];
	double worstCapsule[ARRAY_COUNT( distances )];

	printf( "    worst hit point error over a fan of skew rays, by origin distance:\n" );
	printf( "    %-9s %-13s %-13s\n", "distance", "sphere", "capsule" );
	for ( int i = 0; i < ARRAY_COUNT( distances ); ++i )
	{
		float d = distances[i];
		double maxS = 0.0, maxC = 0.0;

		for ( int ia = 0; ia < ARRAY_COUNT( offsets ); ++ia )
		{
			for ( int ib = 0; ib < ARRAY_COUNT( offsets ); ++ib )
			{
				b3Vec3 u = b3Normalize( (b3Vec3){ offsets[ia], offsets[ib], 1.0f } );
				b3Vec3 origin = b3MulAdd( h, d, u );
				b3Vec3 translation = b3MulSV( -2.0f * d, u );
				b3RayCastInput input = { origin, translation, 1.0f };

				b3CastOutput os = b3CastRaySphere( &s, &input );
				b3CastOutput oc = b3CastRayCapsule( &c, &input );

				double errS = os.hit ? SphereHitError( s, input, os.point ) : RAY_MISS;
				double errC = oc.hit ? CapsuleHitError( c, input, oc.point ) : RAY_MISS;

				maxS = errS > maxS ? errS : maxS;
				maxC = errC > maxC ? errC : maxC;
			}
		}

		worstSphere[i] = maxS;
		worstCapsule[i] = maxC;
		printf( "    %-9.0e %-13.3e %-13.3e\n", d, maxS, maxC );
	}

	// The closest point formulation keeps the error at the single precision floor: it grows only
	// linearly with origin distance, error ~ distance * FLT_EPSILON, with no catastrophic loss. This
	// holds out to a million units. At ten million the origin coordinates carry a meter sized ULP,
	// larger than the unit radius, so the ray genuinely drops the hit. That row is printed for insight
	// but left unasserted rather than baking in the breakdown.
	for ( int i = 0; i < ARRAY_COUNT( distances ); ++i )
	{
		if ( distances[i] < 1.0e7f )
		{
			double floor = 16.0 * distances[i] * FLT_EPSILON + 2.0e-6;
			ENSURE( worstSphere[i] < floor );
			ENSURE( worstCapsule[i] < floor );
		}
	}

	// Still a clean sub-meter hit at a million units out.
	ENSURE( worstSphere[5] < 0.5 && worstCapsule[5] < 0.5 );

	return 0;
}

static int RayCastShapeTest( void )
{
	b3RayCastInput input = {
		.origin = { -4.0f, 0.0f, 0.0f },
		.translation = { 8.0f, 0.0f, 0.0f },
		.maxFraction = 1.0f,
	};

	{
		b3CastOutput output = b3CastRaySphere( &sphere, &input );
		ENSURE( output.hit );
		ENSURE_SMALL( output.normal.x + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( output.normal.y, FLT_EPSILON );
		ENSURE_SMALL( output.normal.z, FLT_EPSILON );
		ENSURE_SMALL( output.fraction - 0.5f, FLT_EPSILON );
	}

	{
		b3CastOutput output = b3CastRayCapsule( &capsule, &input );
		ENSURE( output.hit );
		ENSURE_SMALL( output.normal.x + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( output.normal.y, FLT_EPSILON );
		ENSURE_SMALL( output.normal.z, FLT_EPSILON );
		ENSURE_SMALL( output.fraction - 1.0f / 4.0f, FLT_EPSILON );
	}

	{
		b3CastOutput output = b3CastRayHull( &box.base, &input );
		ENSURE( output.hit );
		ENSURE_SMALL( output.normal.x + 1.0f, FLT_EPSILON );
		ENSURE_SMALL( output.normal.y, FLT_EPSILON );
		ENSURE_SMALL( output.normal.z, FLT_EPSILON );
		ENSURE_SMALL( output.fraction - 3.0f / 8.0f, FLT_EPSILON );
	}

	return 0;
}

static int CheckShapeName( b3ShapeId shapeId, const char* expected )
{
	const char* got = b3Shape_GetName( shapeId );
	ENSURE( got != NULL || expected == NULL );
	if ( got == NULL )
	{
		return 0;
	}

	int srcLen = expected != NULL ? (int)strlen( expected ) : 0;
	ENSURE( (int)strlen( got ) == srcLen );
	if ( srcLen > 0 )
	{
		ENSURE( strncmp( got, expected, (size_t)srcLen ) == 0 );
	}
	return 0;
}

// Cover the def path, the setter, over-length truncation, and the NULL clear. A zero cap collapses every
// case to the empty string, which the length-derived check handles without a special branch.
static int ShapeNameTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	// Default def leaves the name empty.
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	b3ShapeId shapeId = b3CreateSphereShape( bodyId, &shapeDef, &s );
	if ( CheckShapeName( shapeId, NULL ) )
		return 1;

	// Name carried on the def.
	shapeDef.name = "box";
	b3ShapeId namedId = b3CreateSphereShape( bodyId, &shapeDef, &s );
	if ( CheckShapeName( namedId, "box" ) )
		return 1;

	// Setter overwrites.
	b3Shape_SetName( shapeId, "wheel" );
	if ( CheckShapeName( shapeId, "wheel" ) )
		return 1;

	// Over-length name truncates to the cap.
	b3Shape_SetName( shapeId, "abcdefghijklmnopqrstuvwxyz" );
	if ( CheckShapeName( shapeId, "abcdefghijklmnopqrstuvwxyz" ) )
		return 1;

	// NULL clears the name.
	b3Shape_SetName( shapeId, NULL );
	if ( CheckShapeName( shapeId, NULL ) )
		return 1;

	b3DestroyWorld( worldId );
	return 0;
}

// The event enables moved from separate bools to a shared bit field. Each accessor must touch only its own
// bit, so start with all set and flip them one at a time, checking the rest hold.
static int ShapeFlagsTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.enableSensorEvents = true;
	shapeDef.enableContactEvents = true;
	shapeDef.enableHitEvents = true;
	shapeDef.enablePreSolveEvents = true;
	b3ShapeId shapeId = b3CreateSphereShape( bodyId, &shapeDef, &s );

	// The def carries every enable through to the shape.
	ENSURE( b3Shape_AreSensorEventsEnabled( shapeId ) );
	ENSURE( b3Shape_AreContactEventsEnabled( shapeId ) );
	ENSURE( b3Shape_AreHitEventsEnabled( shapeId ) );
	ENSURE( b3Shape_ArePreSolveEventsEnabled( shapeId ) );

	// Clearing one leaves the rest set.
	b3Shape_EnableSensorEvents( shapeId, false );
	ENSURE( b3Shape_AreSensorEventsEnabled( shapeId ) == false );
	ENSURE( b3Shape_AreContactEventsEnabled( shapeId ) );
	ENSURE( b3Shape_AreHitEventsEnabled( shapeId ) );
	ENSURE( b3Shape_ArePreSolveEventsEnabled( shapeId ) );

	// Setting it back does not disturb the others.
	b3Shape_EnableSensorEvents( shapeId, true );
	b3Shape_EnableHitEvents( shapeId, false );
	ENSURE( b3Shape_AreSensorEventsEnabled( shapeId ) );
	ENSURE( b3Shape_AreContactEventsEnabled( shapeId ) );
	ENSURE( b3Shape_AreHitEventsEnabled( shapeId ) == false );
	ENSURE( b3Shape_ArePreSolveEventsEnabled( shapeId ) );

	// Clear two more and confirm only the remaining bit stays set.
	b3Shape_EnableContactEvents( shapeId, false );
	b3Shape_EnablePreSolveEvents( shapeId, false );
	ENSURE( b3Shape_AreSensorEventsEnabled( shapeId ) );
	ENSURE( b3Shape_AreContactEventsEnabled( shapeId ) == false );
	ENSURE( b3Shape_AreHitEventsEnabled( shapeId ) == false );
	ENSURE( b3Shape_ArePreSolveEventsEnabled( shapeId ) == false );

	b3DestroyWorld( worldId );
	return 0;
}

// Issue 167
static int ShapeApplyWindWakeTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.isAwake = false;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3BoxHull boxHull = b3MakeBoxHull( 0.25f, 0.25f, 0.25f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3ShapeId shapeId = b3CreateHullShape( bodyId, &shapeDef, &boxHull.base );

	// Wind needs a prior step
	b3World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( b3Body_IsAwake( bodyId ) == false );

	b3Shape_ApplyWind( shapeId, (b3Vec3){ 20.0f, 0.0f, 0.0f }, 1.0f, 0.0f, false );
	ENSURE( b3Body_IsAwake( bodyId ) == false );

	b3Shape_ApplyWind( shapeId, (b3Vec3){ 20.0f, 0.0f, 0.0f }, 1.0f, 0.0f, true );
	ENSURE( b3Body_IsAwake( bodyId ) );

	b3World_Step( worldId, 1.0f / 60.0f, 4 );

	b3Vec3 v = b3Body_GetLinearVelocity( bodyId );
	ENSURE( v.x > 0.0f );

	b3DestroyWorld( worldId );
	return 0;
}

// Wind on a light body must not push it past the wind speed
static int ShapeWindStabilityTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.linearDamping = 0.0f;
	bodyDef.angularDamping = 0.0f;

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;

	bodyDef.position = (b3Pos){ 0.0f, 0.0f, 0.0f };
	b3BodyId sphereBodyId = b3CreateBody( worldId, &bodyDef );
	b3Sphere lightSphere = { { 0.0f, 0.0f, 0.0f }, 0.1f };
	b3ShapeId sphereShapeId = b3CreateSphereShape( sphereBodyId, &shapeDef, &lightSphere );

	bodyDef.position = (b3Pos){ 0.0f, 2.0f, 0.0f };
	b3BodyId boxBodyId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull thinBox = b3MakeBoxHull( 0.025f, 0.125f, 0.125f );
	b3ShapeId boxShapeId = b3CreateHullShape( boxBodyId, &shapeDef, &thinBox.base );

	bodyDef.position = (b3Pos){ 0.0f, 4.0f, 0.0f };
	bodyDef.angularVelocity = (b3Vec3){ 100.0f, 10.0f, 50.0f };
	b3BodyId spinBodyId = b3CreateBody( worldId, &bodyDef );
	b3ShapeDef lightShapeDef = shapeDef;
	lightShapeDef.density = 0.05f;
	b3ShapeId spinShapeId = b3CreateHullShape( spinBodyId, &lightShapeDef, &thinBox.base );

	// Wind needs a prior step
	b3World_Step( worldId, 1.0f / 60.0f, 1 );

	float initialSpinSpeed = b3Length( b3Body_GetAngularVelocity( spinBodyId ) );
	b3Vec3 wind = { 20.0f, 0.0f, 0.0f };
	b3BodyId bodyIds[] = { sphereBodyId, boxBodyId };
	for ( int i = 0; i < 120; ++i )
	{
		b3Shape_ApplyWind( sphereShapeId, wind, 1.0f, 0.0f, true );
		b3Shape_ApplyWind( boxShapeId, wind, 1.0f, 0.0f, true );
		b3Shape_ApplyWind( spinShapeId, b3Vec3_zero, 1.0f, 0.0f, true );
		b3World_Step( worldId, 1.0f / 60.0f, 1 );

		for ( int j = 0; j < 2; ++j )
		{
			b3Vec3 v = b3Body_GetLinearVelocity( bodyIds[j] );
			ENSURE( v.x <= 1.0001f * wind.x );
			ENSURE_SMALL( v.y, 0.001f );
			ENSURE_SMALL( v.z, 0.001f );
		}

		b3Vec3 w = b3Body_GetAngularVelocity( spinBodyId );
		ENSURE( b3IsValidVec3( w ) );
		ENSURE( b3Length( w ) <= 1.001f * initialSpinSpeed );
	}

	ENSURE( b3Body_GetLinearVelocity( sphereBodyId ).x > 19.0f );
	ENSURE( b3Body_GetLinearVelocity( boxBodyId ).x > 19.0f );
	ENSURE( b3Length( b3Body_GetAngularVelocity( spinBodyId ) ) < 0.9f * initialSpinSpeed );

	b3DestroyWorld( worldId );
	return 0;
}

// Slicing quadrature against a 120 point per interval reference from .claude/buoyancy_capsule_proto.py
static int SubmergedCapsuleTest( void )
{
	float halfLength = 0.5f;
	float radius = 0.25f;
	b3Capsule shape = { { 0.0f, -halfLength, 0.0f }, { 0.0f, halfLength, 0.0f }, radius };
	float fullVolume = B3_PI * radius * radius * ( 2.0f * halfLength + ( 4.0f / 3.0f ) * radius );

	// tilt, offset, volume, lateral centroid, axial centroid
	float cases[][5] = {
		{ 0.000000000f, 0.300000000f, 1.898045562e-01f, 0.000000000e+00f, -1.851293103e-01f },
		{ 0.000000000f, -0.600000000f, 1.413716694e-02f, 0.000000000e+00f, -6.531250000e-01f },
		{ 1.570796327f, 0.100000000f, 1.981201318e-01f, -5.140447395e-02f, 0.0f },
		{ 1.570796327f, -0.200000000f, 1.205141501e-02f, -2.196926931e-01f, 0.0f },
		{ 0.300000000f, 0.200000000f, 1.720055332e-01f, -5.517448830e-03f, -2.297866233e-01f },
		{ 1.000000000f, -0.100000000f, 9.458951532e-02f, -5.043551771e-02f, -3.901813099e-01f },
		{ 2.200000000f, 0.350000000f, 2.381893628e-01f, -1.087323115e-02f, 5.545628075e-02f },
		{ 0.001000000f, 0.500000000f, 2.290745134e-01f, -1.339285538e-05f, -8.482129656e-02f },
		{ 1.569796327f, 0.000000000f, 1.308996939e-01f, -1.030145336e-01f, -8.759009424e-04f },
		{ 0.700000000f, 0.000000000f, 1.308996939e-01f, -1.974113392e-02f, -3.276236361e-01f },
	};

	int caseCount = sizeof( cases ) / sizeof( cases[0] );
	for ( int i = 0; i < caseCount; ++i )
	{
		float tilt = cases[i][0];
		b3Plane plane = { { sinf( tilt ), cosf( tilt ), 0.0f }, cases[i][1] };
		b3SubmergedVolume result = b3ComputeSubmergedCapsule( &shape, plane );

		ENSURE_SMALL( result.volume - cases[i][2], 0.0005f * fullVolume );
		ENSURE_SMALL( result.center.x - cases[i][3], 0.01f * radius );
		ENSURE_SMALL( result.center.y - cases[i][4], 0.01f * radius );
		ENSURE_SMALL( result.center.z, 0.01f * radius );
	}

	// Dry and fully wet
	b3Plane low = { { 0.0f, 1.0f, 0.0f }, -1.0f };
	ENSURE( b3ComputeSubmergedCapsule( &shape, low ).volume == 0.0f );

	b3Plane high = { { 0.0f, 1.0f, 0.0f }, 1.0f };
	b3SubmergedVolume full = b3ComputeSubmergedCapsule( &shape, high );
	ENSURE_SMALL( full.volume - fullVolume, FLT_EPSILON * fullVolume );
	ENSURE_SMALL( full.center.x, 1.0e-6f );
	ENSURE_SMALL( full.center.y, 1.0e-6f );
	ENSURE_SMALL( full.center.z, 1.0e-6f );

	// Shallow submersion across angles with a non-power-of-two radius
	{
		float testRadius = 0.3f;
		b3Capsule capsule = { { 0.0f, -halfLength, 0.0f }, { 0.0f, halfLength, 0.0f }, testRadius };
		float tilts[] = { 0.0f, 1.0e-4f, 0.5f, 1.0f, 0.5f * B3_PI - 1.0e-4f, 0.5f * B3_PI };
		float depths[] = { 1.0e-7f, 1.0e-6f, 1.0e-5f, 1.0e-4f, 5.0e-4f, 1.0e-3f };

		int tiltCount = sizeof( tilts ) / sizeof( tilts[0] );
		int depthCount = sizeof( depths ) / sizeof( depths[0] );
		for ( int i = 0; i < tiltCount; ++i )
		{
			float tilt = tilts[i];
			float s = sinf( tilt );
			float c = cosf( tilt );
			float reach = b3AbsFloat( c ) * halfLength + testRadius;

			for ( int j = 0; j < depthCount; ++j )
			{
				float depth = depths[j] * testRadius;
				b3Plane plane = { { s, c, 0.0f }, -reach + depth };
				b3SubmergedVolume result = b3ComputeSubmergedCapsule( &capsule, plane );

				ENSURE( result.volume >= 0.0f );
				if ( result.volume > 0.0f )
				{
					float clampedY = b3ClampFloat( result.center.y, -halfLength, halfLength );
					float dx = result.center.x;
					float dy = result.center.y - clampedY;
					float dz = result.center.z;
					float dist = sqrtf( dx * dx + dy * dy + dz * dz );
					ENSURE( dist <= 1.001f * testRadius );

					float phi = b3Dot( plane.normal, result.center ) - plane.offset;
					ENSURE( phi <= 1.0e-4f * testRadius );
				}
			}
		}

		// Vertical cap tip against exact spherical cap closed form
		float capDepths[] = { 1.0e-4f, 5.0e-4f, 1.0e-3f, 1.0e-2f };
		int capDepthCount = sizeof( capDepths ) / sizeof( capDepths[0] );
		for ( int i = 0; i < capDepthCount; ++i )
		{
			float d = capDepths[i] * testRadius;
			b3Plane plane = { { 0.0f, 1.0f, 0.0f }, -halfLength - testRadius + d };
			b3SubmergedVolume result = b3ComputeSubmergedCapsule( &capsule, plane );

			float a = 2.0f * testRadius - d;
			float b = 3.0f * testRadius - d;
			float expectedVolume = ( B3_PI / 3.0f ) * d * d * b;
			float expectedY = -halfLength - 0.75f * a * a / b;

			ENSURE_SMALL( result.volume - expectedVolume, 0.01f * expectedVolume );
			ENSURE_SMALL( result.center.x, 1.0e-6f );
			ENSURE_SMALL( result.center.y - expectedY, 1.0e-4f * testRadius );
			ENSURE_SMALL( result.center.z, 1.0e-6f );
		}
	}

	// Degenerate capsule matches sphere; non-positive radius returns zero
	{
		b3Capsule degenerate = { { 1.0f, 2.0f, 3.0f }, { 1.0f, 2.0f, 3.0f }, 0.4f };
		b3Sphere sphere = { { 1.0f, 2.0f, 3.0f }, 0.4f };
		b3Vec3 normal = b3Normalize( (b3Vec3){ 0.3f, 0.9f, -0.2f } );
		b3Plane plane = { normal, b3Dot( normal, sphere.center ) - 0.1f };

		b3SubmergedVolume capResult = b3ComputeSubmergedCapsule( &degenerate, plane );
		b3SubmergedVolume sphereResult = b3ComputeSubmergedSphere( &sphere, plane );
		ENSURE_SMALL( capResult.volume - sphereResult.volume, 1.0e-6f );
		ENSURE_SMALL( b3Length( b3Sub( capResult.center, sphereResult.center ) ), 1.0e-6f );

		b3Capsule zeroRadius = { { 0.0f, -halfLength, 0.0f }, { 0.0f, halfLength, 0.0f }, 0.0f };
		b3Capsule negativeRadius = { { 0.0f, -halfLength, 0.0f }, { 0.0f, halfLength, 0.0f }, -0.25f };
		ENSURE( b3ComputeSubmergedCapsule( &zeroRadius, high ).volume == 0.0f );
		ENSURE( b3ComputeSubmergedCapsule( &negativeRadius, high ).volume == 0.0f );

		b3Capsule tinyCapsule = { { 0.0f, -1.0e-12f, 0.0f }, { 0.0f, 1.0e-12f, 0.0f }, 1.0e-15f };
		b3Plane tinyCut = { { 1.0f, 0.0f, 0.0f }, 0.0f };
		b3SubmergedVolume tinyResult = b3ComputeSubmergedCapsule( &tinyCapsule, tinyCut );
		ENSURE( tinyResult.volume == 0.0f );
		ENSURE( b3IsValidVec3( tinyResult.center ) );
	}

	// Rigid transform invariance on an offset, arbitrarily rotated capsule
	{
		b3Quat rotation = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 1.0f, -2.0f, 3.0f } ), 1.1f );
		b3Transform xf = { { 3.5f, -2.2f, 1.7f }, rotation };
		b3Capsule moved = {
			b3TransformPoint( xf, shape.center1 ),
			b3TransformPoint( xf, shape.center2 ),
			shape.radius,
		};

		b3Plane localPlane = { { sinf( 1.0f ), cosf( 1.0f ), 0.0f }, -0.1f };
		b3Vec3 movedNormal = b3RotateVector( xf.q, localPlane.normal );
		b3Plane movedPlane = { movedNormal, localPlane.offset + b3Dot( movedNormal, xf.p ) };

		b3SubmergedVolume expected = b3ComputeSubmergedCapsule( &shape, localPlane );
		b3SubmergedVolume actual = b3ComputeSubmergedCapsule( &moved, movedPlane );
		b3Vec3 expectedCenter = b3TransformPoint( xf, expected.center );

		ENSURE_SMALL( actual.volume - expected.volume, 1.0e-5f * fullVolume );
		ENSURE_SMALL( b3Length( b3Sub( actual.center, expectedCenter ) ), 1.0e-4f * radius );

		b3Plane movedHigh = { movedNormal, 10.0f + b3Dot( movedNormal, xf.p ) };
		b3SubmergedVolume movedFull = b3ComputeSubmergedCapsule( &moved, movedHigh );
		ENSURE_SMALL( movedFull.volume - fullVolume, 1.0e-5f * fullVolume );
		ENSURE_SMALL( b3Length( b3Sub( movedFull.center, xf.p ) ), 1.0e-5f );
	}

	return 0;
}

static int SubmergedHullTest( void )
{
	b3BoxHull cube = b3MakeBoxHull( 1.0f, 1.0f, 1.0f );

	// Axis aligned cut
	{
		b3Plane plane = { { 0.0f, 1.0f, 0.0f }, 0.3f };
		b3SubmergedVolume result = b3ComputeSubmergedHull( &cube.base, plane );
		ENSURE_SMALL( result.volume - 5.2f, 1.0e-5f );
		ENSURE_SMALL( result.center.x, 1.0e-5f );
		ENSURE_SMALL( result.center.y + 0.35f, 1.0e-5f );
		ENSURE_SMALL( result.center.z, 1.0e-5f );
	}

	// Through two opposite edges, a triangular prism
	{
		float k = sqrtf( 0.5f );
		b3Plane plane = { { k, k, 0.0f }, 0.0f };
		b3SubmergedVolume result = b3ComputeSubmergedHull( &cube.base, plane );
		ENSURE_SMALL( result.volume - 4.0f, 1.0e-5f );
		ENSURE_SMALL( result.center.x + 1.0f / 3.0f, 1.0e-5f );
		ENSURE_SMALL( result.center.y + 1.0f / 3.0f, 1.0e-5f );
		ENSURE_SMALL( result.center.z, 1.0e-5f );
	}

	// Corner tetrahedron
	{
		float k = sqrtf( 1.0f / 3.0f );
		b3Plane plane = { { k, k, k }, -2.0f * k };
		b3SubmergedVolume result = b3ComputeSubmergedHull( &cube.base, plane );
		ENSURE_SMALL( result.volume - 1.0f / 6.0f, 1.0e-5f );
		ENSURE_SMALL( result.center.x + 0.75f, 1.0e-5f );
		ENSURE_SMALL( result.center.y + 0.75f, 1.0e-5f );
		ENSURE_SMALL( result.center.z + 0.75f, 1.0e-5f );
	}

	// Sphere cap against the closed form for a half
	{
		b3Sphere ball = { { 1.0f, 2.0f, 3.0f }, 0.5f };
		b3Plane plane = { { 0.0f, 1.0f, 0.0f }, 2.0f };
		b3SubmergedVolume result = b3ComputeSubmergedSphere( &ball, plane );
		ENSURE_SMALL( result.volume - ( 2.0f / 3.0f ) * B3_PI * 0.125f, 1.0e-6f );
		ENSURE_SMALL( result.center.y - ( 2.0f - 0.375f * 0.5f ), 1.0e-6f );
	}

	return 0;
}

// Half density bodies settle half submerged
static int ShapeApplyBuoyancyTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;

	bodyDef.position = (b3Pos){ -4.0f, 2.0f, 0.0f };
	b3BodyId sphereBodyId = b3CreateBody( worldId, &bodyDef );
	b3Sphere ball = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3ShapeId sphereShapeId = b3CreateSphereShape( sphereBodyId, &shapeDef, &ball );

	bodyDef.position = (b3Pos){ 0.0f, 2.0f, 0.0f };
	b3BodyId boxBodyId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull plate = b3MakeBoxHull( 1.0f, 0.25f, 1.0f );
	b3ShapeId boxShapeId = b3CreateHullShape( boxBodyId, &shapeDef, &plate.base );

	bodyDef.position = (b3Pos){ 4.0f, 2.0f, 0.0f };
	b3BodyId capsuleBodyId = b3CreateBody( worldId, &bodyDef );
	b3Capsule log = { { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.25f };
	b3ShapeId capsuleShapeId = b3CreateCapsuleShape( capsuleBodyId, &shapeDef, &log );

	bodyDef.position = (b3Pos){ 8.0f, 2.0f, 0.0f };
	b3BodyId cylinderBodyId = b3CreateBody( worldId, &bodyDef );
	b3HullData* cylinder = b3CreateCylinder( 0.5f, 1.0f, -0.25f, 32 );
	b3ShapeId cylinderShapeId = b3CreateHullShape( cylinderBodyId, &shapeDef, cylinder );
	b3DestroyHull( cylinder );

	b3Vec3 up = { 0.0f, 1.0f, 0.0f };
	b3Pos waterPosition = { 0.0f, 0.0f, 0.0f };
	b3ShapeId shapeIds[] = { sphereShapeId, boxShapeId, capsuleShapeId, cylinderShapeId };
	b3BodyId bodyIds[] = { sphereBodyId, boxBodyId, capsuleBodyId, cylinderBodyId };

	for ( int i = 0; i < 600; ++i )
	{
		for ( int j = 0; j < 4; ++j )
		{
			b3Shape_ApplyBuoyancy( shapeIds[j], up, waterPosition, 2.0f, b3Vec3_zero, 2.0f, 1.0f, true );
		}

		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	for ( int j = 0; j < 4; ++j )
	{
		b3Pos p = b3Body_GetPosition( bodyIds[j] );
		ENSURE_SMALL( (float)p.y, 0.002f );
		ENSURE_SMALL( b3Length( b3Body_GetLinearVelocity( bodyIds[j] ) ), 0.01f );
	}

	// Out of the water, a sleeping body stays asleep
	b3Body_SetAwake( boxBodyId, false );
	b3Pos lowPosition = { 0.0f, -10.0f, 0.0f };
	b3Shape_ApplyBuoyancy( boxShapeId, up, lowPosition, 2.0f, b3Vec3_zero, 2.0f, 1.0f, true );
	ENSURE( b3Body_IsAwake( boxBodyId ) == false );

	b3Shape_ApplyBuoyancy( boxShapeId, up, waterPosition, 2.0f, b3Vec3_zero, 2.0f, 1.0f, false );
	ENSURE( b3Body_IsAwake( boxBodyId ) == false );

	b3Shape_ApplyBuoyancy( boxShapeId, up, waterPosition, 2.0f, b3Vec3_zero, 2.0f, 1.0f, true );
	ENSURE( b3Body_IsAwake( boxBodyId ) );

	// A disabled body is ignored rather than woken
	b3Body_SetEnabled( boxBodyId, false );
	b3Shape_ApplyBuoyancy( boxShapeId, up, waterPosition, 2.0f, b3Vec3_zero, 2.0f, 1.0f, true );
	b3Shape_ApplyWind( boxShapeId, (b3Vec3){ 10.0f, 0.0f, 0.0f }, 1.0f, 1.0f, true );
	ENSURE( b3Body_IsEnabled( boxBodyId ) == false );

	b3DestroyWorld( worldId );
	return 0;
}

// Drag on a body much lighter than the water it displaces must not overshoot
static int ShapeBuoyancyDragStabilityTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.linearVelocity = (b3Vec3){ 5.0f, 0.0f, 0.0f };
	bodyDef.angularVelocity = (b3Vec3){ 0.0f, 6.0f, 8.0f };
	bodyDef.linearDamping = 0.0f;
	bodyDef.angularDamping = 0.0f;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 0.01f;
	b3BoxHull cube = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3ShapeId shapeId = b3CreateHullShape( bodyId, &shapeDef, &cube.base );

	// Buoyancy needs a prior step
	b3World_Step( worldId, 1.0f / 60.0f, 1 );

	b3Vec3 up = { 0.0f, 1.0f, 0.0f };
	b3Pos waterPosition = { 0.0f, 10.0f, 0.0f };

	for ( int i = 0; i < 120; ++i )
	{
		b3Shape_ApplyBuoyancy( shapeId, up, waterPosition, 2.0f, b3Vec3_zero, 5.0f, 5.0f, true );
		b3World_Step( worldId, 1.0f / 60.0f, 1 );

		ENSURE( b3Length( b3Body_GetLinearVelocity( bodyId ) ) <= 5.0f );
		ENSURE( b3Length( b3Body_GetAngularVelocity( bodyId ) ) <= 10.0f );
	}

	ENSURE_SMALL( b3Length( b3Body_GetLinearVelocity( bodyId ) ), 0.001f );
	ENSURE_SMALL( b3Length( b3Body_GetAngularVelocity( bodyId ) ), 0.001f );

	b3DestroyWorld( worldId );
	return 0;
}

// Buoyancy just past full submersion must match the clipped result just short of it
static int ShapeBuoyancyContinuityTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	// Buoyancy needs a prior step
	b3World_Step( worldId, 1.0f / 60.0f, 1 );

	b3Capsule tiltedCapsule = { { -0.5f, 0.1f, 0.2f }, { 0.4f, -0.2f, -0.1f }, 0.3f };
	b3Quat boxRotation = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 1.0f, 2.0f, 3.0f } ), 0.4f );
	b3Transform boxTransform = { { 0.1f, 0.2f, -0.1f }, boxRotation };
	b3BoxHull offsetBox = b3MakeTransformedBoxHull( 0.6f, 0.2f, 0.3f, boxTransform );
	b3Quat rotation = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 0.3f, -1.0f, 0.5f } ), 0.7f );
	b3Vec3 angularVelocity = { 2.0f, -1.0f, 0.5f };

	for ( int type = 0; type < 2; ++type )
	{
		float velocities[2];
		b3Vec3 angularDeltas[2];
		for ( int pass = 0; pass < 2; ++pass )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.gravityScale = 0.0f;
			bodyDef.position = (b3Pos){ 3.0f * type, 0.0f, 0.0f };
			bodyDef.rotation = rotation;
			bodyDef.angularVelocity = angularVelocity;
			b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.density = 1.0f;
			b3ShapeId shapeId;
			b3Transform xf = { { 3.0f * type, 0.0f, 0.0f }, rotation };
			float top = -FLT_MAX;
			if ( type == 0 )
			{
				shapeId = b3CreateCapsuleShape( bodyId, &shapeDef, &tiltedCapsule );
				top = b3MaxFloat( b3TransformPoint( xf, tiltedCapsule.center1 ).y,
								  b3TransformPoint( xf, tiltedCapsule.center2 ).y ) +
					  tiltedCapsule.radius;
			}
			else
			{
				shapeId = b3CreateHullShape( bodyId, &shapeDef, &offsetBox.base );
				const b3Vec3* points = b3GetHullPoints( &offsetBox.base );
				for ( int i = 0; i < offsetBox.base.vertexCount; ++i )
				{
					top = b3MaxFloat( top, b3TransformPoint( xf, points[i] ).y );
				}
			}

			float offset = pass == 0 ? top + 0.01f : top - 0.0001f;
			b3Pos waterPosition = { 0.0f, offset, 0.0f };
			b3Shape_ApplyBuoyancy( shapeId, (b3Vec3){ 0.0f, 1.0f, 0.0f }, waterPosition, 2.0f, b3Vec3_zero, 0.0f, 1.0f,
								   true );

			b3World_Step( worldId, 1.0f / 60.0f, 1 );
			velocities[pass] = b3Body_GetLinearVelocity( bodyId ).y;
			angularDeltas[pass] = b3Sub( b3Body_GetAngularVelocity( bodyId ), angularVelocity );
			b3DestroyBody( bodyId );
		}

		ENSURE( velocities[0] > 0.0f );
		ENSURE_SMALL( velocities[1] / velocities[0] - 1.0f, 0.0001f );

		float angularScale = b3Length( angularDeltas[0] );
		ENSURE( angularScale > 0.0f );
		ENSURE_SMALL( b3Length( b3Sub( angularDeltas[1], angularDeltas[0] ) ) / angularScale, 0.0001f );
	}

	b3DestroyWorld( worldId );
	return 0;
}

// Floating bodies roll onto their broad side, which checks the lever of the center of buoyancy
static int ShapeBuoyancyRightingTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3Capsule log = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.25f };
	b3BoxHull plate = b3MakeBoxHull( 1.0f, 0.1f, 0.6f );

	b3Vec3 axes[] = { { 1.0f, 2.0f, 0.5f }, { -0.3f, 0.2f, 1.0f }, { 0.0f, 1.0f, 0.0f }, { 1.0f, -1.0f, 1.0f } };
	float angles[] = { 1.2f, 0.9f, 2.0f, 2.5f };
	int count = sizeof( angles ) / sizeof( angles[0] );

	b3BodyId bodyIds[2 * 4];
	b3ShapeId shapeIds[2 * 4];
	for ( int i = 0; i < count; ++i )
	{
		for ( int type = 0; type < 2; ++type )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = (b3Pos){ 4.0f * i, 1.0f, 4.0f * type };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Normalize( axes[i] ), angles[i] );
			bodyDef.enableSleep = false;
			b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.density = type == 0 ? 1.0f : 0.6f;
			b3ShapeId shapeId = type == 0 ? b3CreateCapsuleShape( bodyId, &shapeDef, &log )
										  : b3CreateHullShape( bodyId, &shapeDef, &plate.base );
			bodyIds[2 * i + type] = bodyId;
			shapeIds[2 * i + type] = shapeId;
		}
	}

	b3Vec3 up = { 0.0f, 1.0f, 0.0f };
	b3Pos waterPosition = { 0.0f, 0.0f, 0.0f };

	for ( int step = 0; step < 1200; ++step )
	{
		for ( int i = 0; i < 2 * count; ++i )
		{
			b3Shape_ApplyBuoyancy( shapeIds[i], up, waterPosition, 2.0f, b3Vec3_zero, 1.0f, 1.0f, true );
		}

		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	for ( int i = 0; i < count; ++i )
	{
		b3Quat q = b3Body_GetRotation( bodyIds[2 * i] );
		b3Vec3 axis = b3RotateVector( q, b3Vec3_axisX );
		ENSURE_SMALL( b3Dot( axis, up ), 0.02f );

		q = b3Body_GetRotation( bodyIds[2 * i + 1] );
		b3Vec3 thin = b3RotateVector( q, b3Vec3_axisY );
		ENSURE( b3AbsFloat( b3Dot( thin, up ) ) > 0.999f );
	}

	b3DestroyWorld( worldId );
	return 0;
}

static int CheckShapeCentroid( b3ShapeId shapeId, b3Vec3 expected )
{
	b3World* world = b3GetWorld( shapeId.world0 );
	b3Shape* shape = b3Array_Get( world->shapes, shapeId.index1 - 1 );
	ENSURE( b3Distance( shape->localCentroid, b3GetShapeCentroid( shape ) ) < FLT_EPSILON );
	ENSURE( b3Distance( shape->localCentroid, expected ) < 1.0e-5f );
	return 0;
}

// Issue 206
static int ShapeSetGeometryCentroidTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3BoxHull boxHull = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3ShapeId shapeId = b3CreateHullShape( bodyId, &shapeDef, &boxHull.base );
	ENSURE( CheckShapeCentroid( shapeId, b3Vec3_zero ) == 0 );

	b3Vec3 offset = { 2.0f, -1.0f, 3.0f };
	b3BoxHull offsetHull = b3MakeOffsetBoxHull( 0.5f, 0.5f, 0.5f, offset );
	b3Shape_SetHull( shapeId, &offsetHull.base );
	ENSURE( CheckShapeCentroid( shapeId, offset ) == 0 );

	b3Sphere movedSphere = { { -3.0f, 1.0f, 0.5f }, 0.5f };
	b3Shape_SetSphere( shapeId, &movedSphere );
	ENSURE( CheckShapeCentroid( shapeId, movedSphere.center ) == 0 );

	b3Capsule movedCapsule = { { 1.0f, 2.0f, 0.0f }, { 3.0f, 2.0f, 0.0f }, 0.25f };
	b3Shape_SetCapsule( shapeId, &movedCapsule );
	ENSURE( CheckShapeCentroid( shapeId, (b3Vec3){ 2.0f, 2.0f, 0.0f } ) == 0 );

	b3World_Step( worldId, 1.0f / 60.0f, 4 );

	b3DestroyWorld( worldId );
	return 0;
}

// Issue 209
static int ShapeMaterialRecycleTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId groundId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull groundHull = b3MakeBoxHull( 10.0f, 0.5f, 10.0f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3ShapeId groundShapeId = b3CreateHullShape( groundId, &shapeDef, &groundHull.base );

	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 0.0f, 1.0f, 0.0f };
	bodyDef.enableSleep = false;
	b3BodyId crateId = b3CreateBody( worldId, &bodyDef );
	b3BoxHull crateHull = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3CreateHullShape( crateId, &shapeDef, &crateHull.base );

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 60; ++i )
	{
		b3World_Step( worldId, timeStep, 4 );
	}

	ENSURE( b3World_GetCounters( worldId ).recycledContactCount > 0 );

	b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial( groundShapeId );
	material.tangentVelocity = (b3Vec3){ 1.0f, 0.0f, 0.0f };
	b3Shape_SetSurfaceMaterial( groundShapeId, &material );

	b3Shape_SetUserMaterial( groundShapeId, 12345u );
	ENSURE( b3Shape_GetUserMaterial( groundShapeId ) == 12345u );

	for ( int i = 0; i < 60; ++i )
	{
		b3World_Step( worldId, timeStep, 4 );
	}

	b3Vec3 v = b3Body_GetLinearVelocity( crateId );
	ENSURE( v.x > 0.9f );

	b3DestroyWorld( worldId );
	return 0;
}

int ShapeTest( void )
{
	box = b3MakeBoxHull( 1.0f, 1.0f, 1.0f );

	RUN_SUBTEST( ShapeMassTest );
	RUN_SUBTEST( ShapeAABBTest );
	RUN_SUBTEST( ShapeNameTest );
	RUN_SUBTEST( ShapeFlagsTest );
	RUN_SUBTEST( ShapeApplyWindWakeTest );
	RUN_SUBTEST( ShapeWindStabilityTest );
	RUN_SUBTEST( SubmergedCapsuleTest );
	RUN_SUBTEST( SubmergedHullTest );
	RUN_SUBTEST( ShapeApplyBuoyancyTest );
	RUN_SUBTEST( ShapeBuoyancyDragStabilityTest );
	RUN_SUBTEST( ShapeBuoyancyContinuityTest );
	RUN_SUBTEST( ShapeBuoyancyRightingTest );
	RUN_SUBTEST( ShapeSetGeometryCentroidTest );
	RUN_SUBTEST( ShapeMaterialRecycleTest );
	// RUN_SUBTEST( PointInShapeTest );
	RUN_SUBTEST( RayCastShapeTest );

	RUN_SUBTEST( RayCastSphereHitTest );
	RUN_SUBTEST( RayCastSphereMissTest );
	RUN_SUBTEST( RayCastSphereClipTest );
	RUN_SUBTEST( RayCastSphereInteriorTest );
	RUN_SUBTEST( RayCastSphereGrazeTest );

	RUN_SUBTEST( RayCastCapsuleSideTest );
	RUN_SUBTEST( RayCastCapsuleObliqueTest );
	RUN_SUBTEST( RayCastCapsuleCapTest );
	RUN_SUBTEST( RayCastCapsuleMissTest );
	RUN_SUBTEST( RayCastCapsuleInteriorTest );
	RUN_SUBTEST( RayCastCapsuleDegenerateTest );
	RUN_SUBTEST( RayCastCapsuleClipTest );
	RUN_SUBTEST( RayCastCapsuleParallelTest );

	RUN_SUBTEST( RayCastOverlapConventionTest );
	RUN_SUBTEST( RayCastFarOriginTest );

	return 0;
}
