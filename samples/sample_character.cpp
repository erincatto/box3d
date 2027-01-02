// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "dynamic_mover.h"
#include "geometric_mover.h"
#include "gfx/debug_adapter.h"
#include "gfx/debug_shapes.h"
#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "mesh_loader.h"
#include "sample.h"

#include "box3d/box3d.h"

#include <imgui.h>

#include <ImGuizmo.h>

#include <float.h>
#include <math.h>
#include <vector>

class CapsulePlane : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new CapsulePlane( context );
	}

	explicit CapsulePlane( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );
		}

		m_transform = { { 0.0f, 1.0f, 0.4f }, b3Quat_identity };
		m_capsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.25f };

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = { 0.0f, 1.0f, 1.0f };
		b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		b3CreateHullShape( body, &shapeDef, &box.base );

		m_baseTranslation = b3Pos_zero;
		m_baseX = 0;
		m_baseY = 0;
		m_origin = b3Pos_zero;
		m_tracking = false;
		m_planeCount = 0;
	}

	void Solve()
	{
		b3PlaneSolverResult result = b3SolvePlanes( b3Vec3_zero, m_planes, m_planeCount );
		m_transform.p = m_transform.p + result.delta;
	}

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 10 );
		DrawLine( b3Pos_zero, b3OffsetPos( b3Pos_zero, 2.0f * b3Vec3_axisX ),
				  MakeColor( b3_colorRed ) );
		DrawLine( b3Pos_zero, b3OffsetPos( b3Pos_zero, 2.0f * b3Vec3_axisY ),
				  MakeColor( b3_colorGreen ) );
		DrawLine( b3Pos_zero, b3OffsetPos( b3Pos_zero, 2.0f * b3Vec3_axisZ ),
				  MakeColor( b3_colorBlue ) );
	}

	bool DrawControls() override
	{
		if ( ImGui::Button( "Solve" ) )
		{
			Solve();
		}

		return true;
	}

	static bool PlaneResultFcn( b3ShapeId shape, const b3PlaneResult* results, int planeCount,
								void* context )
	{
		CapsulePlane* self = static_cast<CapsulePlane*>( context );
		for ( int i = 0; i < planeCount && self->m_planeCount < 3; ++i )
		{
			self->m_planes[self->m_planeCount] = { results[i].plane, FLT_MAX, 0.0f, true };
			self->m_planeCount += 1;
		}
		return true;
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 && ( modifiers & MOD_ALT ) == 0 )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			m_origin = pickRay.origin + 10.0f * b3Normalize( pickRay.translation );
			m_baseTranslation = m_transform.p;
			m_tracking = true;
		}
	}

	void MouseUp( b3Vec2 p, int button ) override
	{
		m_tracking = false;
	}

	void MouseMove( b3Vec2 p ) override
	{
		if ( m_tracking )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			b3Pos origin = pickRay.origin + 10.0f * b3Normalize( pickRay.translation );
			m_transform.p = m_baseTranslation + b3SubPos( origin, m_origin );
		}
	}

	void Step() override
	{
		m_planeCount = 0;

		DrawSolidCapsule( m_transform, m_capsule, MakeColor( b3_colorGreen ) );
		b3QueryFilter filter = b3DefaultQueryFilter();

		b3Capsule capsule = { m_capsule.center1, m_capsule.center2, m_capsule.radius };
		b3World_CollideMover( m_worldId, m_transform.p, &capsule, filter, PlaneResultFcn, this );

		for ( int i = 0; i < m_planeCount; ++i )
		{
			b3Plane plane = m_planes[i].plane;
			b3Pos p1 = m_transform.p + ( plane.offset - m_capsule.radius ) * plane.normal;
			b3Pos p2 = p1 + 0.1f * plane.normal;
			DrawPoint( p1, 5.0f, MakeColor( b3_colorYellow ) );
			DrawLine( p1, p2, MakeColor( b3_colorYellow ) );
		}
	}

	static constexpr int m_planeCapacity = 3;

	b3WorldTransform m_transform;
	b3Capsule m_capsule;
	b3CollisionPlane m_planes[m_planeCapacity] = {};
	int m_planeCount;

	b3Pos m_baseTranslation;
	b3Pos m_origin;
	int m_baseX;
	int m_baseY;
	bool m_tracking;
};

static int sampleCapsulePlane = RegisterSample( "Character", "CapsulePlane", CapsulePlane::Create );

// Exercises the deep-overlap path of b3World_CollideMover against each primitive
// shape type: drag the mover capsule (yellow) into the static sphere, capsule,
// and box hull and watch the returned planes (lime arrows) and the solved
// push-out position (cyan). The HUD reports the count of planes and the count
// of degenerate (zero) normals; the latter must stay at 0 even when the mover
// is buried inside a shape.
class MoverOverlap : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new MoverOverlap( context );
	}

	explicit MoverOverlap( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 25.0f, 10.0f, { 0.0f, 1.0f, 0.0f } );
		}

		m_capsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.35f };
		m_transform = { { 0.0f, 3.5f, 0.0f }, b3Quat_identity };

		b3ShapeDef shapeDef = b3DefaultShapeDef();

		// Static sphere
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -3.0f, 1.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			b3Sphere sphere = { b3Vec3_zero, 0.6f };
			b3CreateSphereShape( body, &shapeDef, &sphere );
		}

		// Static capsule
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			b3Capsule capsule = { { 0.0f, 0.0f, -0.7f }, { 0.0f, 0.0f, 0.7f }, 0.4f };
			b3CreateCapsuleShape( body, &shapeDef, &capsule );
		}

		// Static box hull
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 3.0f, 1.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			b3BoxHull box = b3MakeBoxHull( 0.6f, 0.6f, 0.6f );
			b3CreateHullShape( body, &shapeDef, &box.base );
		}

		m_baseTranslation = b3Pos_zero;
		m_origin = b3Pos_zero;
		m_tracking = false;
		m_planeCount = 0;
		m_zeroNormalCount = 0;
	}

	void Render() override
	{
		Sample::Render();
		DrawGroundGrid( 12 );
	}

	static bool PlaneResultFcn( b3ShapeId /*shape*/, const b3PlaneResult* results, int planeCount,
								void* context )
	{
		MoverOverlap* self = static_cast<MoverOverlap*>( context );
		for ( int i = 0; i < planeCount && self->m_planeCount < m_planeCapacity; ++i )
		{
			self->m_results[self->m_planeCount] = results[i];
			self->m_planeCount += 1;
		}
		return true;
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 && ( modifiers & MOD_ALT ) == 0 )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			m_origin = pickRay.origin + 10.0f * b3Normalize( pickRay.translation );
			m_baseTranslation = m_transform.p;
			m_tracking = true;
		}
	}

	void MouseUp( b3Vec2 /*p*/, int /*button*/ ) override
	{
		m_tracking = false;
	}

	void MouseMove( b3Vec2 p ) override
	{
		if ( m_tracking )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			b3Pos origin = pickRay.origin + 10.0f * b3Normalize( pickRay.translation );
			m_transform.p = m_baseTranslation + b3SubPos( origin, m_origin );
		}
	}

	void Step() override
	{
		// Query overlapping shapes. The mover capsule is relative to the body origin.
		b3Capsule mover = { m_capsule.center1, m_capsule.center2, m_capsule.radius };

		m_planeCount = 0;
		m_zeroNormalCount = 0;
		b3QueryFilter filter = b3DefaultQueryFilter();
		b3World_CollideMover( m_worldId, m_transform.p, &mover, filter, PlaneResultFcn, this );

		// Mover at the queried position.
		DrawSolidCapsule( m_transform, m_capsule, MakeColor( b3_colorYellow ) );

		// One arrow per returned plane, drawn from the contact point along the
		// normal. A degenerate (zero) normal is drawn red to surface the bug.
		b3CollisionPlane solverPlanes[m_planeCapacity];
		for ( int i = 0; i < m_planeCount; ++i )
		{
			b3PlaneResult r = m_results[i];
			bool valid = b3IsNormalized( r.plane.normal );
			b3HexColor color = valid ? b3_colorLimeGreen : b3_colorRed;
			b3Pos rp = b3OffsetPos( m_transform.p, r.point );
			DrawPoint( rp, 6.0f, MakeColor( color ) );
			DrawArrow( rp, b3OffsetPos( rp, 0.5f * r.plane.normal ), MakeColor( color ) );
			if ( valid == false )
			{
				m_zeroNormalCount += 1;
			}
			solverPlanes[i] = { r.plane, FLT_MAX, 0.0f, true };
		}

		// Solve the planes and show the pushed-out capsule pose.
		b3PlaneSolverResult solved = b3SolvePlanes( b3Vec3_zero, solverPlanes, m_planeCount );
		b3WorldTransform pushed = { m_transform.p + solved.delta, m_transform.q };
		DrawSolidCapsule( pushed, m_capsule, MakeColor( b3_colorCyan ) );

		DrawTextLine( "drag the capsule with the left mouse to push it into the shapes" );
		DrawTextLine( "yellow = queried pose, cyan = solved push-out, lime = valid plane normals" );
		DrawTextLine( "planes: %d   degenerate normals: %d", m_planeCount, m_zeroNormalCount );
	}

	bool DrawControls() override
	{
		ImGui::Text( "planes: %d", m_planeCount );
		ImGui::Text( "degenerate normals: %d", m_zeroNormalCount );
		return true;
	}

	static constexpr int m_planeCapacity = 32;

	b3WorldTransform m_transform;
	b3Capsule m_capsule;
	b3PlaneResult m_results[m_planeCapacity] = {};
	int m_planeCount;
	int m_zeroNormalCount;

	b3Pos m_baseTranslation;
	b3Pos m_origin;
	bool m_tracking;
};

static int sampleMoverOverlap = RegisterSample( "Character", "MoverOverlap", MoverOverlap::Create );

struct CapsuleDepenetration
{
	static constexpr int planeCapacity = 64;
	static constexpr int maxPassCapacity = 8;

	b3Vec3 delta;
	b3Pos resolvedPosition;

	// Planes from the first pass, relative to startPosition.
	// Each plane normal is the outward depenetration direction and offset is the depth.
	b3ShapeId initialShapeIds[planeCapacity];
	b3PlaneResult initialPlanes[planeCapacity];
	int initialPlaneCount;

	// Trajectory across outer passes, passPositions[0] is startPosition.
	b3Pos passPositions[maxPassCapacity + 1];
	int passCount;
	int totalSolverIterations;
};

struct DepenetrateGatherContext
{
	b3ShapeId shapeIds[CapsuleDepenetration::planeCapacity];
	b3PlaneResult planes[CapsuleDepenetration::planeCapacity];
	b3CollisionPlane collisionPlanes[CapsuleDepenetration::planeCapacity];
	int count;
};

static bool DepenetratePlaneFcn( b3ShapeId shapeId, const b3PlaneResult* results, int planeCount, void* context )
{
	DepenetrateGatherContext* gather = static_cast<DepenetrateGatherContext*>( context );
	for ( int i = 0; i < planeCount && gather->count < CapsuleDepenetration::planeCapacity; ++i )
	{
		int index = gather->count;
		gather->shapeIds[index] = shapeId;
		gather->planes[index] = results[i];
		gather->collisionPlanes[index] = {
			.plane = results[i].plane,
			.pushLimit = FLT_MAX,
			.push = 0.0f,
			.clipVelocity = true,
		};
		gather->count += 1;
	}
	return gather->count < CapsuleDepenetration::planeCapacity;
}

// Depenetrate a capsule from all overlapping shapes using the mover API.
// Inflating the query radius by skin (> B3_LINEAR_SLOP) leaves the original capsule strictly
// separated because b3SolvePlanes retains B3_LINEAR_SLOP of margin.
static CapsuleDepenetration DepenetrateCapsule( b3WorldId worldId, b3Pos startPosition, const b3Capsule* capsule,
												b3QueryFilter filter, float skin, int maxPasses, bool useCast )
{
	CapsuleDepenetration result = {};
	result.resolvedPosition = startPosition;
	result.passPositions[0] = startPosition;

	int clampedPasses = b3ClampInt( maxPasses, 1, CapsuleDepenetration::maxPassCapacity );
	b3Capsule queryCapsule = { capsule->center1, capsule->center2, capsule->radius + skin };
	b3Pos position = startPosition;
	const float tolerance = 1.0e-4f;

	for ( int pass = 0; pass < clampedPasses; ++pass )
	{
		DepenetrateGatherContext gather = {};
		b3World_CollideMover( worldId, position, &queryCapsule, filter, DepenetratePlaneFcn, &gather );

		if ( pass == 0 )
		{
			result.initialPlaneCount = gather.count;
			for ( int i = 0; i < gather.count; ++i )
			{
				result.initialShapeIds[i] = gather.shapeIds[i];
				result.initialPlanes[i] = gather.planes[i];
			}
		}

		if ( gather.count == 0 )
		{
			break;
		}

		b3PlaneSolverResult solved = b3SolvePlanes( b3Vec3_zero, gather.collisionPlanes, gather.count );
		result.totalSolverIterations += solved.iterationCount;

		if ( b3LengthSquared( solved.delta ) < tolerance * tolerance )
		{
			break;
		}

		b3Vec3 stepDelta = solved.delta;
		if ( useCast )
		{
			// b3World_CastMover ignores initially overlapping shapes, so the capsule can exit
			// current overlaps while still stopping before a non-overlapping wall across the gap.
			float fraction =
				b3World_CastMover( worldId, position, &queryCapsule, solved.delta, filter, nullptr, nullptr );
			stepDelta = fraction * solved.delta;
		}

		if ( b3LengthSquared( stepDelta ) < tolerance * tolerance )
		{
			break;
		}

		position = b3OffsetPos( position, stepDelta );
		result.passCount += 1;
		result.passPositions[result.passCount] = position;
	}

	result.resolvedPosition = position;
	result.delta = b3SubPos( position, startPosition );
	return result;
}

static bool CountOverlapFcn( b3ShapeId, void* context )
{
	*static_cast<int*>( context ) += 1;
	return true;
}

static int CountCapsuleOverlaps( b3WorldId worldId, b3Pos origin, const b3Capsule* capsule, b3QueryFilter filter )
{
	int count = 0;
	b3ShapeProxy proxy = { &capsule->center1, 2, capsule->radius };
	b3World_OverlapShape( worldId, origin, &proxy, filter, CountOverlapFcn, &count );
	return count;
}

static const char* GetShapeTypeLabel( b3ShapeType type )
{
	switch ( type )
	{
		case b3_sphereShape:
			return "sphere";
		case b3_capsuleShape:
			return "capsule";
		case b3_hullShape:
			return "hull";
		case b3_meshShape:
			return "mesh";
		case b3_heightShape:
			return "heightfield";
		case b3_compoundShape:
			return "compound";
		default:
			return "shape";
	}
}

static void DrawMoverGizmo( const Camera* camera, b3WorldTransform* transform, bool local )
{
	ImGuizmo::BeginFrame();
	ImGuizmo::SetDrawlist( ImGui::GetBackgroundDrawList() );

	ImGuiViewport* viewport = ImGui::GetMainViewport();
	ImGuizmo::SetRect( viewport->Pos.x, viewport->Pos.y, viewport->Size.x, viewport->Size.y );
	ImGuizmo::SetOrthographic( false );
	ImGuizmo::Enable( ImGui::GetIO().KeyAlt == false );

	ImGuizmo::OPERATION operation = ImGuizmo::TRANSLATE | ImGuizmo::ROTATE;

	b3Pos origin = GetDrawOrigin();
	b3Vec3 offset = b3SubPos( transform->p, origin );
	b3Matrix3 r = b3MakeMatrixFromQuat( transform->q );
	Mat4 matrix = {
		{ r.cx.x, r.cx.y, r.cx.z, 0.0f },
		{ r.cy.x, r.cy.y, r.cy.z, 0.0f },
		{ r.cz.x, r.cz.y, r.cz.z, 0.0f },
		{ offset.x, offset.y, offset.z, 1.0f },
	};

	Mat4 view = camera->View();
	Mat4 proj = camera->Proj();
	ImGuizmo::MODE space = local ? ImGuizmo::LOCAL : ImGuizmo::WORLD;
	if ( ImGuizmo::Manipulate( &view.cx.x, &proj.cx.x, operation, space, &matrix.cx.x ) )
	{
		b3Matrix3 m = {
			{ matrix.cx.x, matrix.cx.y, matrix.cx.z },
			{ matrix.cy.x, matrix.cy.y, matrix.cy.z },
			{ matrix.cz.x, matrix.cz.y, matrix.cz.z },
		};
		transform->q = b3NormalizeQuat( b3MakeQuatFromMatrix( &m ) );
		transform->p = b3OffsetPos( origin, { matrix.cw.x, matrix.cw.y, matrix.cw.z } );
	}
}

static b3MeshData* CreateDepenetrationLevelMesh()
{
	std::vector<b3Vec3> vertices;
	std::vector<int32_t> indices;

	auto addTriangle = [&]( b3Vec3 a, b3Vec3 b, b3Vec3 c, b3Vec3 outwardNormal ) {
		b3Vec3 n = b3Cross( b3Sub( b, a ), b3Sub( c, a ) );
		int32_t base = static_cast<int32_t>( vertices.size() );
		vertices.push_back( a );
		if ( b3Dot( n, outwardNormal ) >= 0.0f )
		{
			vertices.push_back( b );
			vertices.push_back( c );
		}
		else
		{
			vertices.push_back( c );
			vertices.push_back( b );
		}
		indices.push_back( base + 0 );
		indices.push_back( base + 1 );
		indices.push_back( base + 2 );
	};

	auto addQuad = [&]( b3Vec3 a, b3Vec3 b, b3Vec3 c, b3Vec3 d, b3Vec3 outwardNormal ) {
		addTriangle( a, b, c, outwardNormal );
		addTriangle( a, c, d, outwardNormal );
	};

	auto addGrid = [&]( b3Vec3 origin, b3Vec3 axisU, b3Vec3 axisV, int countU, int countV, b3Vec3 outwardNormal ) {
		for ( int i = 0; i < countU; ++i )
		{
			float u0 = static_cast<float>( i ) / countU;
			float u1 = static_cast<float>( i + 1 ) / countU;
			for ( int j = 0; j < countV; ++j )
			{
				float v0 = static_cast<float>( j ) / countV;
				float v1 = static_cast<float>( j + 1 ) / countV;
				b3Vec3 p00 = origin + u0 * axisU + v0 * axisV;
				b3Vec3 p10 = origin + u1 * axisU + v0 * axisV;
				b3Vec3 p11 = origin + u1 * axisU + v1 * axisV;
				b3Vec3 p01 = origin + u0 * axisU + v1 * axisV;
				addQuad( p00, p10, p11, p01, outwardNormal );
			}
		}
	};

	// Floor
	addGrid( { -6.0f, 0.0f, -5.0f }, { 12.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 10.0f }, 6, 5, b3Vec3_axisY );

	// Back wall
	addGrid( { -6.0f, 0.0f, -5.0f }, { 12.0f, 0.0f, 0.0f }, { 0.0f, 3.0f, 0.0f }, 6, 2, b3Vec3_axisZ );

	// Left wall
	addGrid( { -6.0f, 0.0f, -5.0f }, { 0.0f, 0.0f, 10.0f }, { 0.0f, 3.0f, 0.0f }, 5, 2, b3Vec3_axisX );

	// Partition wall protruding from the back wall
	addQuad( { -1.5f, 0.0f, -5.0f }, { -1.5f, 0.0f, -1.5f }, { -1.5f, 2.5f, -1.5f }, { -1.5f, 2.5f, -5.0f },
			 b3Vec3_axisX );
	addQuad( { -2.0f, 0.0f, -1.5f }, { -2.0f, 0.0f, -5.0f }, { -2.0f, 2.5f, -5.0f }, { -2.0f, 2.5f, -1.5f },
			 b3Neg( b3Vec3_axisX ) );
	addQuad( { -2.0f, 0.0f, -1.5f }, { -1.5f, 0.0f, -1.5f }, { -1.5f, 2.5f, -1.5f }, { -2.0f, 2.5f, -1.5f },
			 b3Vec3_axisZ );
	addQuad( { -2.0f, 2.5f, -5.0f }, { -1.5f, 2.5f, -5.0f }, { -1.5f, 2.5f, -1.5f }, { -2.0f, 2.5f, -1.5f },
			 b3Vec3_axisY );

	// Sloped ramp and top landing on the right
	b3Vec3 rampNormal = b3Normalize( { -1.4f, 3.5f, 0.0f } );
	addQuad( { 2.0f, 0.0f, -5.0f }, { 5.5f, 1.4f, -5.0f }, { 5.5f, 1.4f, -1.5f }, { 2.0f, 0.0f, -1.5f }, rampNormal );
	addQuad( { 5.5f, 1.4f, -5.0f }, { 6.0f, 1.4f, -5.0f }, { 6.0f, 1.4f, -1.5f }, { 5.5f, 1.4f, -1.5f }, b3Vec3_axisY );
	addTriangle( { 2.0f, 0.0f, -1.5f }, { 5.5f, 0.0f, -1.5f }, { 5.5f, 1.4f, -1.5f }, b3Vec3_axisZ );
	addQuad( { 5.5f, 0.0f, -1.5f }, { 6.0f, 0.0f, -1.5f }, { 6.0f, 1.4f, -1.5f }, { 5.5f, 1.4f, -1.5f }, b3Vec3_axisZ );
	addQuad( { 6.0f, 0.0f, -5.0f }, { 6.0f, 0.0f, -1.5f }, { 6.0f, 1.4f, -1.5f }, { 6.0f, 1.4f, -5.0f }, b3Vec3_axisX );

	b3MeshDef def = {};
	def.vertices = vertices.data();
	def.indices = indices.data();
	def.vertexCount = static_cast<int>( vertices.size() );
	def.triangleCount = static_cast<int>( indices.size() / 3 );
	def.weldVertices = true;
	def.weldTolerance = 1.0e-4f;
	def.identifyEdges = true;
	return b3CreateMesh( &def, nullptr, 0 );
}

// Demonstrates capsule depenetration across meshes, compounds, height fields, and primitives
// using b3World_CollideMover, b3SolvePlanes, and b3World_CastMover.
class MoverDepenetration : public Sample
{
public:
	struct Preset
	{
		const char* name;
		b3Pos position;
		b3Quat rotation;
		b3Pos cameraPivot;
		float cameraYaw;
		float cameraPitch;
		float cameraRadius;
	};

	static Sample* Create( SampleContext* context )
	{
		return new MoverDepenetration( context );
	}

	explicit MoverDepenetration( SampleContext* context )
		: Sample( context )
	{
		m_capsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.35f };
		m_presetIndex = 0;
		m_maxPasses = 4;
		m_skin = 0.01f;
		m_useCast = true;
		m_showGizmo = true;
		m_gizmoLocal = false;
		m_showPlanes = true;
		m_showPath = true;
		m_initialOverlapCount = 0;
		m_resolvedOverlapCount = 0;
		m_result = {};

		// Large concave level mesh (floor, walls, partition, ramp)
		{
			m_levelMesh = CreateDepenetrationLevelMesh();
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.name = "level_mesh";
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.name = "level_mesh";
			shapeDef.baseMaterial.customColor = b3_colorSlateGray;
			b3CreateMeshShape( body, &shapeDef, m_levelMesh, b3Vec3_one );
		}

		// Corner props beside the partition wall (box hull + sphere)
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -0.90f, 0.40f, -4.60f };
			bodyDef.name = "crate";
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.name = "crate_hull";
			shapeDef.baseMaterial.customColor = b3_colorPeru;
			b3BoxHull box = b3MakeBoxHull( 0.40f, 0.40f, 0.35f );
			b3CreateHullShape( body, &shapeDef, &box.base );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -0.90f, 1.15f, -4.45f };
			bodyDef.name = "boulder";
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.name = "boulder_sphere";
			shapeDef.baseMaterial.customColor = b3_colorIndianRed;
			b3Sphere sphere = { b3Vec3_zero, 0.35f };
			b3CreateSphereShape( body, &shapeDef, &sphere );
		}

		// Baked compound archway (3 hulls, 1 capsule handrail, 1 sphere bollard)
		{
			b3BoxHull pillarHull = b3MakeBoxHull( 0.25f, 1.10f, 0.35f );
			b3BoxHull lintelHull = b3MakeBoxHull( 1.20f, 0.20f, 0.40f );

			b3SurfaceMaterial pillarMat = b3DefaultSurfaceMaterial();
			pillarMat.customColor = b3_colorSteelBlue;
			b3SurfaceMaterial trimMat = b3DefaultSurfaceMaterial();
			trimMat.customColor = b3_colorCadetBlue;

			b3CompoundHullDef hulls[3] = {
				{ &pillarHull.base, { { -0.90f, 1.10f, 0.0f }, b3Quat_identity }, pillarMat },
				{ &pillarHull.base, { { 0.90f, 1.10f, 0.0f }, b3Quat_identity }, pillarMat },
				{ &lintelHull.base, { { 0.0f, 2.40f, 0.0f }, b3Quat_identity }, trimMat },
			};

			b3CompoundCapsuleDef capsules[1] = {
				{ { { -1.35f, 0.60f, -0.50f }, { -1.35f, 1.10f, 0.50f }, 0.15f }, trimMat },
			};

			b3CompoundSphereDef spheres[1] = {
				{ { { 1.35f, 0.35f, 0.35f }, 0.35f }, trimMat },
			};

			b3CompoundDef compoundDef = {};
			compoundDef.hulls = hulls;
			compoundDef.hullCount = 3;
			compoundDef.capsules = capsules;
			compoundDef.capsuleCount = 1;
			compoundDef.spheres = spheres;
			compoundDef.sphereCount = 1;
			m_compound = b3CreateCompound( &compoundDef );

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -3.50f, 0.0f, 1.50f };
			bodyDef.name = "archway";
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.name = "archway";
			b3CreateBakedCompoundShape( body, &shapeDef, m_compound );
		}

		// Non-convex torus mesh lying flat on the floor
		{
			m_torusMesh = b3CreateTorusMesh( 16, 12, 1.35f, 0.40f );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 3.20f, 0.40f, 2.40f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisX, 0.5f * B3_PI );
			bodyDef.name = "torus";
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.name = "torus_mesh";
			shapeDef.baseMaterial.customColor = b3_colorChocolate;
			b3CreateMeshShape( body, &shapeDef, m_torusMesh, b3Vec3_one );
		}

		// Undulating height field and capsule log along the front edge
		{
			m_heightField = b3CreateWave( 11, 11, { 0.5f, 0.35f, 0.5f }, 0.125f, 0.125f, false );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -2.50f, 0.0f, 5.20f };
			bodyDef.name = "terrain";
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.name = "heightfield";
			shapeDef.baseMaterial.customColor = b3_colorOliveDrab;
			b3CreateHeightFieldShape( body, &shapeDef, m_heightField );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -1.10f, 0.55f, 6.20f };
			bodyDef.name = "log";
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.name = "log_capsule";
			shapeDef.baseMaterial.customColor = b3_colorSaddleBrown;
			b3Capsule log = { { 0.0f, 0.0f, -0.60f }, { 0.0f, 0.0f, 0.60f }, 0.25f };
			b3CreateCapsuleShape( body, &shapeDef, &log );
		}

		ApplyPreset( 0, m_context->restart == false );
	}

	~MoverDepenetration() override
	{
		DestroyMeshData( m_levelMesh );
		DestroyMeshData( m_torusMesh );
		b3DestroyCompound( m_compound );
		b3DestroyHeightField( m_heightField );
	}

	static const Preset* GetPresets( int* count )
	{
		static const Preset presets[] = {
			{
				"Mesh Corner + Props",
				{ -1.32f, 0.68f, -4.15f },
				b3Quat_identity,
				{ -1.0f, 1.0f, -4.0f },
				30.0f,
				28.0f,
				6.5f,
			},
			{
				"Concave Mesh Corner",
				{ -5.80f, 0.68f, -4.80f },
				b3Quat_identity,
				{ -5.0f, 1.0f, -4.0f },
				35.0f,
				28.0f,
				6.5f,
			},
			{
				"Mesh Ramp + Wall",
				{ 3.50f, 1.25f, -4.80f },
				b3Quat_identity,
				{ 3.5f, 1.2f, -3.8f },
				-25.0f,
				25.0f,
				7.0f,
			},
			{
				"Compound Archway",
				{ -3.98f, 1.50f, 1.50f },
				b3Quat_identity,
				{ -3.5f, 1.3f, 1.5f },
				25.0f,
				22.0f,
				6.5f,
			},
			{
				"Inside Torus Mesh",
				{ 3.95f, 0.72f, 2.40f },
				b3Quat_identity,
				{ 3.2f, 0.8f, 2.4f },
				-30.0f,
				32.0f,
				6.5f,
			},
			{
				"Height Field + Capsule",
				{ -1.50f, 1.00f, 6.20f },
				b3Quat_identity,
				{ -1.2f, 0.8f, 6.2f },
				30.0f,
				28.0f,
				6.5f,
			},
		};
		*count = static_cast<int>( sizeof( presets ) / sizeof( presets[0] ) );
		return presets;
	}

	void ApplyPreset( int index, bool updateCamera )
	{
		int count = 0;
		const Preset* presets = GetPresets( &count );
		m_presetIndex = b3ClampInt( index, 0, count - 1 );

		const Preset& preset = presets[m_presetIndex];
		m_transform = { preset.position, preset.rotation };
		if ( updateCamera )
		{
			m_camera->SetView( preset.cameraYaw, preset.cameraPitch, preset.cameraRadius, preset.cameraPivot );
		}
	}

	b3Capsule GetWorldCapsule() const
	{
		return {
			b3RotateVector( m_transform.q, m_capsule.center1 ),
			b3RotateVector( m_transform.q, m_capsule.center2 ),
			m_capsule.radius,
		};
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool HasProfile() const override
	{
		return false;
	}

	void DrawSampleWindows() override
	{
		if ( m_showGizmo )
		{
			DrawMoverGizmo( m_camera, &m_transform, m_gizmoLocal );
		}
	}

	void MouseDown( b3Vec2, int, int ) override
	{
	}

	void Keyboard( int key, int action, int modifiers ) override
	{
		if ( action != ACTION_PRESS || modifiers != 0 )
		{
			return;
		}

		if ( key == KEY_G )
		{
			m_showGizmo = !m_showGizmo;
		}
		else if ( key == KEY_SPACE )
		{
			m_transform.p = m_result.resolvedPosition;
		}
		else if ( key >= SAPP_KEYCODE_1 && key <= SAPP_KEYCODE_6 )
		{
			ApplyPreset( key - SAPP_KEYCODE_1, true );
		}
	}

	void Step() override
	{
		Sample::Step();

		b3Capsule worldCapsule = GetWorldCapsule();
		b3QueryFilter filter = b3DefaultQueryFilter();

		m_initialOverlapCount = CountCapsuleOverlaps( m_worldId, m_transform.p, &worldCapsule, filter );
		m_result =
			DepenetrateCapsule( m_worldId, m_transform.p, &worldCapsule, filter, m_skin, m_maxPasses, m_useCast );
		m_resolvedOverlapCount = CountCapsuleOverlaps( m_worldId, m_result.resolvedPosition, &worldCapsule, filter );

		// Queried pose: orange translucent + yellow wireframe when clipping, solid green when clear
		if ( m_initialOverlapCount > 0 || m_result.initialPlaneCount > 0 )
		{
			DrawSolidCapsule( m_transform, m_capsule, MakeColorAlpha( b3_colorOrangeRed, 0.45f ) );
			DrawWireCapsule( m_transform, &m_capsule, 16, MakeColor( b3_colorYellow ) );
		}
		else
		{
			DrawSolidCapsule( m_transform, m_capsule, MakeColor( b3_colorLimeGreen ) );
		}

		// Resolved pose in cyan whenever depenetration moved the capsule
		if ( m_result.passCount > 0 )
		{
			b3WorldTransform resolvedTransform = { m_result.resolvedPosition, m_transform.q };
			DrawSolidCapsule( resolvedTransform, m_capsule, MakeColor( b3_colorCyan ) );
		}

		// Per-overlap depenetration vectors from b3World_CollideMover on the first pass
		if ( m_showPlanes )
		{
			for ( int i = 0; i < m_result.initialPlaneCount; ++i )
			{
				b3PlaneResult r = m_result.initialPlanes[i];
				b3Pos point = b3OffsetPos( m_transform.p, r.point );
				float arrowLength = b3MaxFloat( r.plane.offset, 0.12f );
				DrawPoint( point, 6.0f, MakeColor( b3_colorLimeGreen ) );
				DrawArrow( point, b3OffsetPos( point, arrowLength * r.plane.normal ), MakeColor( b3_colorLimeGreen ) );
			}
		}

		// Combined depenetration vector and per-pass path
		if ( m_showPath && m_result.passCount > 0 )
		{
			for ( int i = 0; i < m_result.passCount; ++i )
			{
				b3Pos a = m_result.passPositions[i];
				b3Pos b = m_result.passPositions[i + 1];
				DrawPoint( a, 6.0f, MakeColor( b3_colorYellow ) );
				DrawArrow( a, b, MakeColor( b3_colorWhite ) );
			}
			DrawPoint( m_result.resolvedPosition, 6.0f, MakeColor( b3_colorCyan ) );
		}

		float dist = b3Length( m_result.delta );
		DrawTextLine( "Gizmo (G), Presets (1-6), Apply (Space)" );
		DrawTextLine( "orange = clipped, cyan = resolved, lime = planes" );
		DrawTextLine( "overlaps: %d -> %d | planes: %d | passes: %d | dist: %.3f m", m_initialOverlapCount,
					  m_resolvedOverlapCount, m_result.initialPlaneCount, m_result.passCount, dist );
	}

	bool DrawControls() override
	{
		int presetCount = 0;
		const Preset* presets = GetPresets( &presetCount );

		ImGui::TextUnformatted( "Preset" );
		ImGui::SetNextItemWidth( -FLT_MIN );
		if ( ImGui::BeginCombo( "##Preset", presets[m_presetIndex].name ) )
		{
			for ( int i = 0; i < presetCount; ++i )
			{
				bool selected = ( i == m_presetIndex );
				if ( ImGui::Selectable( presets[i].name, selected ) )
				{
					ApplyPreset( i, true );
				}
				if ( selected )
				{
					ImGui::SetItemDefaultFocus();
				}
			}
			ImGui::EndCombo();
		}

		if ( ImGui::Button( "Apply (Space)" ) )
		{
			m_transform.p = m_result.resolvedPosition;
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Reset Preset" ) )
		{
			ApplyPreset( m_presetIndex, false );
		}

		ImGui::Separator();
		ImGui::SliderInt( "Max Passes", &m_maxPasses, 1, CapsuleDepenetration::maxPassCapacity );
		ImGui::SliderFloat( "Skin Margin", &m_skin, 0.0f, 0.05f, "%.3f m" );
		ImGui::Checkbox( "Use Cast Mover", &m_useCast );
		ImGui::Checkbox( "Show Planes", &m_showPlanes );
		ImGui::Checkbox( "Show Pass Path", &m_showPath );
		ImGui::Checkbox( "Gizmo (G)", &m_showGizmo );
		ImGui::Checkbox( "Local Axes", &m_gizmoLocal );

		ImGui::Separator();
		ImGui::Text( "Initial overlaps: %d", m_initialOverlapCount );
		ImGui::Text( "Resolved overlaps: %d", m_resolvedOverlapCount );
		ImGui::Text( "Initial planes: %d", m_result.initialPlaneCount );
		ImGui::Text( "Passes: %d (solver iters: %d)", m_result.passCount, m_result.totalSolverIterations );
		ImGui::Text( "Delta: (%.3f, %.3f, %.3f)", m_result.delta.x, m_result.delta.y, m_result.delta.z );
		ImGui::Text( "Distance: %.4f m", b3Length( m_result.delta ) );

		if ( m_result.initialPlaneCount > 0 && ImGui::CollapsingHeader( "Initial Planes", ImGuiTreeNodeFlags_DefaultOpen ) )
		{
			int showCount = b3MinInt( m_result.initialPlaneCount, 12 );
			for ( int i = 0; i < showCount; ++i )
			{
				b3ShapeId id = m_result.initialShapeIds[i];
				b3PlaneResult r = m_result.initialPlanes[i];
				b3ShapeType type = b3Shape_GetType( id );
				const char* name = b3Shape_GetName( id );
				if ( name == nullptr || name[0] == '\0' )
				{
					name = GetShapeTypeLabel( type );
				}

				if ( type == b3_meshShape || type == b3_heightShape )
				{
					ImGui::Text( "%s [t%d] %.3f", name, r.triangleIndex, r.plane.offset );
				}
				else if ( type == b3_compoundShape )
				{
					ImGui::Text( "%s [c%d] %.3f", name, r.childIndex, r.plane.offset );
				}
				else
				{
					ImGui::Text( "%s %.3f", name, r.plane.offset );
				}
			}

			if ( m_result.initialPlaneCount > showCount )
			{
				ImGui::Text( "... +%d more", m_result.initialPlaneCount - showCount );
			}
		}

		return true;
	}

	b3MeshData* m_levelMesh;
	b3MeshData* m_torusMesh;
	b3CompoundData* m_compound;
	b3HeightFieldData* m_heightField;

	b3WorldTransform m_transform;
	b3Capsule m_capsule;
	CapsuleDepenetration m_result;

	int m_presetIndex;
	int m_maxPasses;
	float m_skin;
	bool m_useCast;
	bool m_showGizmo;
	bool m_gizmoLocal;
	bool m_showPlanes;
	bool m_showPath;

	int m_initialOverlapCount;
	int m_resolvedOverlapCount;
};

static int sampleMoverDepenetration = RegisterSample( "Character", "Mover Depenetration", MoverDepenetration::Create );

// What the mover was last struck with. Stays on screen until the next hit.
struct MoverImpact
{
	b3Pos point;
	b3Vec3 normal;
	float speed;
	bool valid;
};

class GeometricMoverSample : public Sample
{
public:
	explicit GeometricMoverSample( SampleContext* context )
		: Sample( context )
	{
		b3Pos moverPosition = { 7.5f, 0.75f, 9.0f };

		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 5.0f, moverPosition );
		}

		GeometricMoverDef moverDef;
		moverDef.position = moverPosition;
		m_mover.Create( m_worldId, &moverDef );
		m_mover.m_ignoreShapeIds = &m_ignoreShapeId;
		m_mover.m_ignoreCount = 1;

		{
			m_levelMesh =
				CreateMeshData( "data/meshes/test_map01.obj", 1.0f, false, false, true, true );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();

			if ( m_levelMesh != nullptr )
			{
				b3CreateMeshShape( body, &shapeDef, m_levelMesh, b3Vec3_one );
			}

			// b3Transform transform = { { 0.0f, 1.0f, 14.0f }, b3MakeQuatFromAxisAngle(
			// b3Vec3_axisY, 0.75f * B3_PI ) }; b3BoxHull box =
			// b3MakeTransformedBoxHull( 5.0f, 1.0f, 0.5f, transform ); b3CreateHullShape( body,
			// &shapeDef, &box.base );

			{
				b3Transform transform = { { 4.0f, 1.0f, 14.0f }, b3Quat_identity };
				b3BoxHull box = b3MakeTransformedBoxHull( 1.0f, 1.0f, 1.0f, transform );
				b3CreateHullShape( body, &shapeDef, &box.base );
			}
			{
				b3Transform transform = { { 4.0f, 1.0f, 13.95f }, b3Quat_identity };
				b3BoxHull box = b3MakeTransformedBoxHull( 1.0f, 1.0f, 1.0f, transform );
				b3CreateHullShape( body, &shapeDef, &box.base );
			}
			{
				b3Transform transform = { { 5.8f, 1.0f, 13.7f },
										  b3MakeQuatFromAxisAngle( b3Vec3_axisY, 0.1f * B3_PI ) };
				b3BoxHull box = b3MakeTransformedBoxHull( 1.0f, 1.0f, 1.0f, transform );
				b3CreateHullShape( body, &shapeDef, &box.base );
			}
		}

		{
			m_stairs = CreateMeshData( "data/meshes/stairs.obj", 1.0f, false, false, true, true );

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -10.0f, 0.0f, 0.0f };

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			if ( m_stairs != nullptr )
			{
				b3CreateMeshShape( body, &shapeDef, m_stairs, { 0.75f, 0.75f, -1.5f } );
			}
		}

		{
			m_torus = b3CreateTorusMesh( 10, 12, 2.0f, 1.0f );

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -10.0f, 1.0f, -8.0f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisY, 0.5f * B3_PI );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			b3CreateMeshShape( body, &shapeDef, m_torus, { -0.75f, 1.5f, 0.5f } );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 20.0f, 0.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			m_heightField = b3CreateWave( 50.0f, 50.0f, b3Vec3_one, 0.02f, 0.04f, true );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHeightFieldShape( body, &shapeDef, m_heightField );
		}

		// The tree is longer than the height field is wide, so topple it along the diagonal.
		{
			b3Vec3 axis = { 1.0f, 0.0f, -1.0f };
			m_treeSpin = 0.5f * b3Normalize( axis );
			m_treeSpawn = { 22.0f, 1.5f, 2.0f };
			m_treeTimer = 0.0f;
			m_treeShapeUserData.maxPush = 10.0f;
			m_treeShapeUserData.clipVelocity = true;
			m_treeShapeUserData.canMoverPush = false;
			m_treeImpact = {};
			CreateFallingTree();
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.4f, 6.0f };

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			m_enemyShape.maxPush = 1.0f;
			m_enemyShape.clipVelocity = true;
			m_enemyShape.canMoverPush = false;

			b3Capsule capsule = {
				{ 0.0f, -0.5f, 0.0f },
				{ 0.0f, 0.5f, 0.0f },
				0.3f,
			};

			// shapeDef.filter = { 2u, ~0u, 0 };
			shapeDef.userData = &m_enemyShape;
			shapeDef.baseMaterial.customColor = b3_colorMediumVioletRed;
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			b3CreateCapsuleShape( body, &shapeDef, &capsule );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.4f, 5.0f };

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			m_friendlyShape.maxPush = 0.01f;
			m_friendlyShape.clipVelocity = false;
			m_friendlyShape.canMoverPush = false;

			b3Capsule capsule = {
				{ 0.0f, -0.5f, 0.0f },
				{ 0.0f, 0.5f, 0.0f },
				0.3f,
			};

			shapeDef.filter = { 2u, ~0u, 0 };
			shapeDef.userData = &m_friendlyShape;
			shapeDef.baseMaterial.customColor = b3_colorLimeGreen;
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			b3CreateCapsuleShape( body, &shapeDef, &capsule );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { 7.0f, 5.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3Sphere sphere = { b3Vec3_zero, 0.5f };
			b3CreateSphereShape( body, &shapeDef, &sphere );
		}

		// Falls through the mover start position on a loop to feed the mover time of impact.
		{
			m_fallingExtent = { 1.0f, 0.1, 1.0f };
			m_fallingSpawn = { 10.5f, 30.0f, 0.0f };
			m_fallingSpin = { 0.0f, 0.0f, 0.0f };

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = m_fallingSpawn;
			bodyDef.angularVelocity = m_fallingSpin;
			m_fallingBoxId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorGold;
			b3BoxHull box =
				b3MakeBoxHull( m_fallingExtent.x, m_fallingExtent.y, m_fallingExtent.z );
			b3CreateHullShape( m_fallingBoxId, &shapeDef, &box.base );

			m_respawnTimer = 0.0f;
			m_impactTransform = { b3Pos_zero, b3Quat_identity };
			m_boxImpact = {};
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 7.0f, 2.0f, -3.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorFloralWhite;
			b3BoxHull box = b3MakeBoxHull( 0.5f, 0.25f, 0.5f );
			m_ignoreShapeId = b3CreateHullShape( body, &shapeDef, &box.base );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );

			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { -2.0f, 1.6f, 0.0f };
			bodyDef.gravityScale = 2.0f;
			b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.density = 1000.0f;

			b3BoxHull box = b3MakeBoxHull( 0.75f, 1.5f, 0.1f );
			b3CreateHullShape( bodyId, &shapeDef, &box.base );

			b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisZ, b3Vec3_axisY );
			b3Vec3 offset = { -0.75f, 0.0f, 0.0f };

			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = b3ToVec3( bodyDef.position + offset );
			jointDef.base.localFrameA.q = axisQuat;
			jointDef.base.localFrameB.p = offset;
			jointDef.base.localFrameB.q = axisQuat;

			jointDef.enableLimit = true;
			jointDef.lowerAngle = B3_DEG_TO_RAD * -90.0f;
			jointDef.upperAngle = B3_DEG_TO_RAD * 90.0f;
			jointDef.enableSpring = true;
			jointDef.hertz = 1.0f;
			jointDef.dampingRatio = 0.5f;
			jointDef.enableMotor = false;
			jointDef.maxMotorTorque = 100.0f;
			jointDef.base.drawScale = 2.0f;

			b3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		//{
		//	b3BodyDef BodyDef = b3DefaultBodyDef();
		//	BodyDef.type = b3_dynamicBody;
		//	BodyDef.position = { 25.0f, 5.0f, 10.0f };
		//	b3BodyId Body = b3CreateBody(m_worldId, &bodyDef );

		//	b3ShapeDef ShapeDef = b3DefaultShapeDef();
		//	b3Sphere Sphere = { b3Vec3_zero, 0.5f };
		//	Body->AddSphere( &ShapeDef, Sphere );
		//}

		m_camera->m_thirdPerson = false;
		// sapp_lock_mouse( true );

		// m_haveMouseLast = false;
		// m_mouseLast = { 0.0f, 0.0f };
		// m_mouseDelta = { 0.0f, 0.0f };
	}

	~GeometricMoverSample() override
	{
		m_camera->m_thirdPerson = false;
		sapp_lock_mouse( false );
		DestroyMeshData( m_levelMesh );
		DestroyMeshData( m_stairs );
		DestroyMeshData( m_torus );
		b3DestroyHeightField( m_heightField );
	}

	void Render() override
	{
		Sample::Render();
		DrawAxes( { { 0.0f, 0.0f, 0.02f }, b3Quat_identity }, 2.0f );
	}

	bool DrawControls() override
	{
		bool thirdPerson = m_camera->m_thirdPerson;
		if ( ImGui::Checkbox( "Third Person (T)", &thirdPerson ) )
		{
			ToggleThirdPerson();
		}

		ImGui::Checkbox( "Clip Velocity", &m_mover.m_clipVelocity );

		return true;
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == KEY_T && action == ACTION_PRESS )
		{
			ToggleThirdPerson();
		}
	}

	void CreateFallingTree()
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = m_treeSpawn;
		bodyDef.sleepThreshold = 0.2f;
		m_treeId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.9f;
		shapeDef.baseMaterial.rollingResistance = 0.05f;
		shapeDef.updateBodyMass = false;
		shapeDef.userData = &m_treeShapeUserData;

		float y = 1.0f;
		float r = 0.75f;
		float l = 1.5f;
		for ( int i = 0; i < 22; ++i )
		{
			b3HullData* hull = b3CreateCylinder( l + 2.0f * r, r, y - r, 6 );
			b3CreateHullShape( m_treeId, &shapeDef, hull );
			b3DestroyHull( hull );

			y += l + 2.0f * r;
			r = 0.95f * r;
		}

		b3Body_UpdateMassFromShapes( m_treeId );

		b3Pos center = b3Body_GetWorldCenter( m_treeId );
		b3Body_SetAngularVelocity( m_treeId, m_treeSpin );
		b3Body_SetLinearVelocity( m_treeId,
								  b3Cross( m_treeSpin, b3SubPos( center, m_treeSpawn ) ) );
	}

	// Spin about the base so the trunk sweeps down through anything standing in the fall line.
	void ResetFallingTree()
	{
		b3DestroyBody( m_treeId );
		CreateFallingTree();
	}

	// The normal points from the body to the mover, so approach gives a positive speed.
	MoverImpact MakeImpact( b3BodyId bodyId, const b3BodyTOIResult* toi )
	{
		b3Vec3 pointVelocity = b3Body_GetWorldPointVelocity( bodyId, toi->point );
		float speed = b3Dot( toi->normal, b3Sub( pointVelocity, m_mover.m_velocity ) );

		return { toi->point, toi->normal, speed, true };
	}

	void DrawImpact( const MoverImpact* impact, b3HexColor hexColor )
	{
		if ( impact->valid == false )
		{
			return;
		}

		Vec4 color = MakeColor( hexColor );
		b3Pos tip = impact->point + 0.5f * impact->normal;

		DrawPoint( impact->point, 6.0f, color );
		DrawArrow( impact->point, tip, color );
		DrawString3D( tip, color, " %.1f m/s", impact->speed );
	}

	// True once the body has held still for a second.
	bool SettledForOneSecond( b3BodyId bodyId, float* timer )
	{
		if ( b3Body_IsAwake( bodyId ) )
		{
			*timer = 0.0f;
			return false;
		}

		*timer += m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		if ( *timer < 1.0f )
		{
			return false;
		}

		*timer = 0.0f;
		return true;
	}

	// Same sweep as the box, but the tree reports what the character was struck with.
	void UpdateFallingTree( b3Pos moverStart, b3WorldTransform treeStart )
	{
		b3WorldTransform treeEnd = b3Body_GetTransform( m_treeId );
		b3Vec3 moverTranslation = b3SubPos( m_mover.m_position, moverStart );

		b3BodyTOIResult toi =
			b3Body_TimeOfImpactMover( m_treeId, moverStart, &m_mover.m_capsule, moverTranslation,
									  b3DefaultQueryFilter(), treeStart, treeEnd );

		if ( toi.fraction < 1.0f )
		{
			m_treeImpact = MakeImpact( m_treeId, &toi );
		}

		if ( SettledForOneSecond( m_treeId, &m_treeTimer ) )
		{
			ResetFallingTree();
		}
	}

	// Sweep the mover capsule against the box motion from this step and keep the box pose at first
	// touch. Both sweeps cover the same interval, so the mover translation comes from this step
	// too.
	void UpdateFallingBox( b3Pos moverStart, b3WorldTransform boxStart )
	{
		b3WorldTransform boxEnd = b3Body_GetTransform( m_fallingBoxId );
		b3Vec3 moverTranslation = b3SubPos( m_mover.m_position, moverStart );

		b3BodyTOIResult toi =
			b3Body_TimeOfImpactMover( m_fallingBoxId, moverStart, &m_mover.m_capsule,
									  moverTranslation, b3DefaultQueryFilter(), boxStart, boxEnd );

		if ( toi.fraction < 1.0f )
		{
			m_impactTransform.p = boxStart.p + toi.fraction * b3SubPos( boxEnd.p, boxStart.p );
			m_impactTransform.q = b3NLerp( boxStart.q, boxEnd.q, toi.fraction );
			m_boxImpact = MakeImpact( m_fallingBoxId, &toi );
		}

		if ( SettledForOneSecond( m_fallingBoxId, &m_respawnTimer ) )
		{
			RespawnFallingBox();
		}
	}

	void RespawnFallingBox()
	{
		b3Body_SetTransform( m_fallingBoxId, { m_fallingSpawn, b3Quat_identity } );
		b3Body_SetLinearVelocity( m_fallingBoxId, b3Vec3_zero );
		b3Body_SetAngularVelocity( m_fallingBoxId, m_fallingSpin );
		b3Body_SetAwake( m_fallingBoxId, true );
	}

	void Step() override
	{
		b3Pos moverStart = m_mover.m_position;
		b3WorldTransform boxStart = b3Body_GetTransform( m_fallingBoxId );
		b3WorldTransform treeStart = b3Body_GetTransform( m_treeId );

		MoverInput input = GetMoverInput();
		if ( input.jump )
		{
			m_mover.Jump();
		}

		float speedScale = 1.0f;
		if ( input.walk )
		{
			speedScale = 0.25f;
		}
		else if ( m_mover.m_onGround && input.sprint )
		{
			speedScale = 1.5f;
		}
		float timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		m_mover.Update( timeStep, input.forward, input.right, input.throttle, speedScale );

		if ( m_camera->m_thirdPerson )
		{
			m_camera->m_pivot = m_mover.m_position;
			m_camera->UpdateTransform();
		}

		SetDrawOrigin( m_camera->DrawOrigin() );
		m_mover.Draw();

		DrawTextLine( "third person (T) = %d", m_camera->m_thirdPerson );
		DrawTextLine( "deltaX = %g, deltaY = %g", m_mouseDelta.x, m_mouseDelta.y );

		Sample::Step();

		if ( m_didStep )
		{
			UpdateFallingBox( moverStart, boxStart );
			UpdateFallingTree( moverStart, treeStart );
		}

		if ( m_boxImpact.valid )
		{
			DrawCube( m_impactTransform, 2.0f * m_fallingExtent,
					  MakeColorAlpha( b3_colorYellow, 0.4f ) );
		}

		DrawImpact( &m_boxImpact, b3_colorYellow );
		DrawImpact( &m_treeImpact, b3_colorCyan );
	}

	static Sample* Create( SampleContext* context )
	{
		return new GeometricMoverSample( context );
	}

	GeometricMover m_mover;
	MoverShapeUserData m_enemyShape;
	MoverShapeUserData m_friendlyShape;
	MoverShapeUserData m_treeShapeUserData;
	b3MeshData* m_levelMesh;
	b3MeshData* m_stairs;
	b3MeshData* m_torus;
	b3HeightFieldData* m_heightField;
	b3ShapeId m_ignoreShapeId;
	b3BodyId m_fallingBoxId;
	b3BodyId m_treeId;
	b3WorldTransform m_impactTransform;
	MoverImpact m_boxImpact;
	MoverImpact m_treeImpact;
	b3Pos m_treeSpawn;
	b3Vec3 m_treeSpin;
	float m_treeTimer;
	b3Pos m_fallingSpawn;
	b3Vec3 m_fallingExtent;
	b3Vec3 m_fallingSpin;
	float m_respawnTimer;
};

static int sampleMover =
	RegisterSample( "Character", "Geometric Mover", GeometricMoverSample::Create );

class DynamicMoverSample : public Sample
{
public:
	explicit DynamicMoverSample( SampleContext* context )
		: Sample( context )
	{
		b3Pos startPosition = { 0.0f, 1.5f, 0.0f };

		if ( m_context->restart == false )
		{
			m_camera->SetView( 180.0f, 20.0f, 6.0f, startPosition );
		}

		b3BodyId groundId = AddGroundBox( 80.0f );

		{
			DynamicMoverDef def;
			def.position = startPosition;
			def.filter = { MoverBit, AllBits & ~DebrisBit, 0 };
			def.platformMaterialId = m_platformMaterial;
			def.enableSensorEvents = true;
			m_mover.Create( m_worldId, &def );
		}

		// Stairs up to the bridge
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			b3BodyId stairsId = b3CreateBody( m_worldId, &bodyDef );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorOliveDrab;

			for ( int i = 0; i < 10; ++i )
			{
				float halfHeight = 0.1f * ( i + 1 );
				b3Transform transform = { { -6.0f, halfHeight, 3.3f + 0.6f * i }, b3Quat_identity };
				b3BoxHull box = b3MakeTransformedBoxHull( 1.5f, halfHeight, 0.3f, transform );
				b3CreateHullShape( stairsId, &shapeDef, &box.base );
			}
		}

		// Platforms next to the bridge
		b3BodyId towerIds[2];
		for ( int i = 0; i < 2; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { i == 0 ? -6.0f : 6.0f, 1.0f, 11.0f };
			towerIds[i] = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorSlateGray;
			b3BoxHull box = b3MakeBoxHull( 1.5f, 1.0f, 2.0f );
			b3CreateHullShape( towerIds[i], &shapeDef, &box.base );
		}

		// Suspension bridge
		{
			int plankCount = 18;
			float plankLength = 9.0f / plankCount;
			float xBase = -4.5f;
			float y = 1.95f;
			float z = 11.0f;

			b3ShapeDef plankShapeDef = b3DefaultShapeDef();
			plankShapeDef.density = 300.0f;
			plankShapeDef.baseMaterial.customColor = b3_colorBurlywood;
			b3BoxHull plank = b3MakeBoxHull( 0.5f * plankLength - 0.01f, 0.05f, 0.75f );

			// The hinge is the local z-axis, across the bridge
			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.enableMotor = true;
			jointDef.maxMotorTorque = 50.0f;

			b3BodyId prevId = towerIds[0];
			for ( int i = 0; i < plankCount; ++i )
			{
				b3BodyDef bodyDef = b3DefaultBodyDef();
				bodyDef.type = b3_dynamicBody;
				bodyDef.position = { xBase + plankLength * ( i + 0.5f ), y, z };
				bodyDef.angularDamping = 0.5f;
				b3BodyId plankId = b3CreateBody( m_worldId, &bodyDef );
				b3CreateHullShape( plankId, &plankShapeDef, &plank.base );

				b3Pos pivot = { xBase + plankLength * i, y, z };
				jointDef.base.bodyIdA = prevId;
				jointDef.base.bodyIdB = plankId;
				jointDef.base.localFrameA.p = b3Body_GetLocalPoint( prevId, pivot );
				jointDef.base.localFrameB.p = b3Body_GetLocalPoint( plankId, pivot );
				b3CreateRevoluteJoint( m_worldId, &jointDef );

				prevId = plankId;
			}

			b3Pos pivot = { xBase + plankLength * plankCount, y, z };
			jointDef.base.bodyIdA = prevId;
			jointDef.base.bodyIdB = towerIds[1];
			jointDef.base.localFrameA.p = b3Body_GetLocalPoint( prevId, pivot );
			jointDef.base.localFrameB.p = b3Body_GetLocalPoint( towerIds[1], pivot );
			b3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Ramp to bridge.
		AddRamp( { 6.0f, 2.0f, 9.0f }, { 6.0f, 0.0f, 3.5f }, 1.5f, b3_colorOliveDrab );

		// Wall
		AddRamp( { 20.0f, 3.0f, -40.0f }, { 20.0f, -0.5f, -40.0f }, 5.0f, b3_colorLightSteelBlue );

		// Ramp
		AddRamp( { 35.0f, 3.0f, -46.0f }, { 35.0f, -0.5f, -39.5f }, 5.0f, b3_colorLightSteelBlue );

		// Steep
		AddRamp( { 50.0f, 3.0f, -42.5f }, { 50.0f, -0.5f, -39.5f }, 5.0f, b3_colorLightSteelBlue );

		// Curb
		AddRamp( { 65.0f, 0.25f, -40.0f }, { 65.0f, -0.5f, -40.0f }, 5.0f, b3_colorLightSteelBlue );

		// Ledges
		for ( int i = 0; i < 2; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { i == 0 ? 18.0f : 32.0f, 2.0f, 0.0f };
			b3BodyId ledgeId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorDarkSlateGray;
			b3BoxHull box = b3MakeBoxHull( 2.0f, 2.0f, 2.0f );
			b3CreateHullShape( ledgeId, &shapeDef, &box.base );
		}

		// Moving platforms
		for ( int i = 0; i < m_platformCount; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_kinematicBody;
			bodyDef.position = GetPlatformPosition( i, 0.0f );
			m_platformIds[i] = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef platformShapeDef = b3DefaultShapeDef();
			platformShapeDef.filter.categoryBits = DynamicBit;
			platformShapeDef.baseMaterial.userMaterial = m_platformMaterial;
			platformShapeDef.baseMaterial.customColor = b3_colorGoldenRod;
			b3BoxHull box = b3MakeBoxHull( 1.5f, 0.1f, 1.5f );
			b3CreateHullShape( m_platformIds[i], &platformShapeDef, &box.base );
		}

		// Seesaw
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -14.0f, 0.4f, 0.0f };
			b3BodyId fulcrumId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorSlateGray;
			b3BoxHull fulcrum = b3MakeBoxHull( 0.25f, 0.4f, 0.75f );
			b3CreateHullShape( fulcrumId, &shapeDef, &fulcrum.base );

			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { -14.0f, 0.9f, 0.0f };
			b3BodyId plankId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef plankShapeDef = b3DefaultShapeDef();
			plankShapeDef.filter.categoryBits = DynamicBit;
			plankShapeDef.density = 200.0f;
			plankShapeDef.baseMaterial.customColor = b3_colorBurlywood;
			b3BoxHull plank = b3MakeBoxHull( 3.5f, 0.1f, 0.8f );
			b3CreateHullShape( plankId, &plankShapeDef, &plank.base );

			b3Pos pivot = { -14.0f, 0.8f, 0.0f };
			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = fulcrumId;
			jointDef.base.bodyIdB = plankId;
			jointDef.base.localFrameA.p = b3Body_GetLocalPoint( fulcrumId, pivot );
			jointDef.base.localFrameB.p = b3Body_GetLocalPoint( plankId, pivot );
			jointDef.enableLimit = true;
			jointDef.lowerAngle = -0.3f;
			jointDef.upperAngle = 0.3f;
			b3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Large pyramid past the seesaw, standing in the yz plane
		{
			int baseCount = m_isDebug ? 20 : 100;

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;

			b3ShapeDef boxShapeDef = b3DefaultShapeDef();
			boxShapeDef.filter.categoryBits = DynamicBit;
			boxShapeDef.density = 50.0f;

			float h = 0.25f;
			b3BoxHull box = b3MakeCubeHull( h );

			for ( int i = 0; i < baseCount; ++i )
			{
				float y = ( 2.0f * i + 1.0f ) * h;

				for ( int j = i; j < baseCount; ++j )
				{
					float z = ( i + 1.0f ) * h + 2.0f * ( j - i ) * h - h * baseCount;

					bodyDef.position = { -50.0f, y, z };
					b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );
					b3CreateHullShape( bodyId, &boxShapeDef, &box.base );
				}
			}
		}

		// Door
		{
			b3Pos doorPosition = { -10.0f, 1.6f, -8.0f };
			float doorHalfWidth = 0.75f;
			float doorHalfHeight = 1.5f;

			// The door fits the frame tightly. The joint keeps the two from colliding.
			b3BodyDef frameDef = b3DefaultBodyDef();
			frameDef.position = doorPosition;
			b3BodyId frameId = b3CreateBody( m_worldId, &frameDef );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorSlateGray;

			float frameHalfWidth = 0.3f;
			float postBottom = -doorPosition.y;
			float postHalfHeight = 0.5f * ( doorHalfHeight - postBottom );
			float postOffset = doorHalfWidth + frameHalfWidth;

			for ( float side : { -1.0f, 1.0f } )
			{
				b3Transform transform = { { side * postOffset, postBottom + postHalfHeight, 0.0f },
										  b3Quat_identity };
				b3BoxHull post =
					b3MakeTransformedBoxHull( frameHalfWidth, postHalfHeight, 0.2f, transform );
				b3CreateHullShape( frameId, &shapeDef, &post.base );
			}

			b3Transform transform = { { 0.0f, doorHalfHeight + frameHalfWidth, 0.0f },
									  b3Quat_identity };
			b3BoxHull lintel = b3MakeTransformedBoxHull( postOffset + frameHalfWidth,
														 frameHalfWidth, 0.2f, transform );
			b3CreateHullShape( frameId, &shapeDef, &lintel.base );

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = doorPosition;
			bodyDef.gravityScale = 2.0f;
			b3BodyId doorId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef doorShapeDef = b3DefaultShapeDef();
			doorShapeDef.filter.categoryBits = DynamicBit;
			doorShapeDef.density = 100.0f;
			doorShapeDef.baseMaterial.customColor = b3_colorPeru;
			b3BoxHull box = b3MakeBoxHull( doorHalfWidth, doorHalfHeight, 0.1f );
			b3CreateHullShape( doorId, &doorShapeDef, &box.base );

			b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisZ, b3Vec3_axisY );
			b3Vec3 offset = { -doorHalfWidth, 0.0f, 0.0f };

			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = frameId;
			jointDef.base.bodyIdB = doorId;
			jointDef.base.localFrameA = { offset, axisQuat };
			jointDef.base.localFrameB = { offset, axisQuat };
			jointDef.enableLimit = true;
			jointDef.lowerAngle = B3_DEG_TO_RAD * -90.0f;
			jointDef.upperAngle = B3_DEG_TO_RAD * 90.0f;
			jointDef.enableSpring = true;
			jointDef.hertz = 1.0f;
			jointDef.dampingRatio = 0.5f;
			jointDef.base.drawScale = 2.0f;
			b3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Ball pit
		{
			b3ShapeDef sphereShapeDef = b3DefaultShapeDef();
			sphereShapeDef.density = 100.0f;
			sphereShapeDef.baseMaterial.friction = 0.2f;
			sphereShapeDef.baseMaterial.customColor = b3_colorLightSeaGreen;
			sphereShapeDef.filter.categoryBits = DynamicBit;
			b3Sphere sphere = { b3Vec3_zero, 0.35f };

			b3WeldJointDef jointDef = b3DefaultWeldJointDef();
			jointDef.linearHertz = 0.5f;
			jointDef.linearDampingRatio = 0.2f;
			jointDef.base.bodyIdA = groundId;
			jointDef.base.enableCollision = true;

			int gridCount = 20;
			for ( int i = 0; i < gridCount; ++i )
			{
				for ( int j = 0; j < gridCount; ++j )
				{
					b3Pos position = { -9.5f + 1.0f * i, 1.3f, 17.0f + 1.0f * j };

					b3BodyDef bodyDef = b3DefaultBodyDef();
					bodyDef.type = b3_dynamicBody;
					bodyDef.position = position;
					bodyDef.gravityScale = 0.0f;
					b3BodyId sphereId = b3CreateBody( m_worldId, &bodyDef );
					b3CreateSphereShape( sphereId, &sphereShapeDef, &sphere );

					jointDef.base.bodyIdB = sphereId;
					jointDef.base.localFrameA.p = b3Body_GetLocalPoint( groundId, position );
					jointDef.base.localFrameB.p = b3Vec3_zero;
					b3CreateWeldJoint( m_worldId, &jointDef );
				}
			}
		}

		// Pressure plate
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = m_plateCenter;
			b3BodyId plateId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef plateShapeDef = b3DefaultShapeDef();
			plateShapeDef.density = 20.0f;
			plateShapeDef.baseMaterial.customColor = b3_colorFireBrick;
			// Only allow the mover to press this.
			plateShapeDef.filter = { DynamicBit, MoverBit, 0 };
			plateShapeDef.explosionScale = 0.0f;

			b3BoxHull plate = b3MakeBoxHull( 1.5f, 0.1f, 1.5f );
			b3CreateHullShape( plateId, &plateShapeDef, &plate.base );

			// The motor force works like a preloaded spring. The plate holds its own weight but
			// sinks under the mover.
			float gravity = b3Length( b3World_GetGravity( m_worldId ) );
			float plateWeight = gravity * b3Body_GetMass( plateId );
			float moverWeight =
				m_mover.m_gravityScale * gravity * b3Body_GetMass( m_mover.GetBodyId() );

			// The prismatic axis is the local x-axis, so turn it upright
			b3Quat upright = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, 0.5f * B3_PI );

			b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = plateId;
			jointDef.base.localFrameA = { b3Body_GetLocalPoint( groundId, m_plateCenter ),
										  upright };
			jointDef.base.localFrameB = { b3Vec3_zero, upright };
			jointDef.enableLimit = true;
			jointDef.lowerTranslation = -m_plateTravel;
			jointDef.upperTranslation = 0.0f;
			jointDef.enableMotor = true;
			jointDef.motorVelocity = 0.5f;
			jointDef.maxMotorForce = plateWeight + 0.5f * moverWeight;
			m_plateJointId = b3CreatePrismaticJoint( m_worldId, &jointDef );
			m_plateArmed = true;
		}

		// Skittles
		if constexpr ( m_isDebug == false )
		{
			b3ShapeDef boxShapeDef = b3DefaultShapeDef();

			// Debris doesn't collide with the mover or other debris.
			boxShapeDef.filter.categoryBits = DebrisBit;
			boxShapeDef.filter.maskBits = DebrisBit | ProjectileBit | DynamicBit | StaticBit;
			boxShapeDef.density = 100.0f;
			boxShapeDef.explosionScale = 0.05f;

			b3HexColor colors[5] = { b3_colorCrimson, b3_colorDarkOrange, b3_colorGold,
									 b3_colorLimeGreen, b3_colorRebeccaPurple };

			constexpr int sides = 6;
			float radius = 0.1f;
			float halfHeight = 0.05f;
			float bulge = 1.3f;
			b3Vec3 points[3 * sides];
			for ( int i = 0; i < sides; ++i )
			{
				b3CosSin cs = b3ComputeCosSin( 2.0f * B3_PI * i / sides );
				b3Vec3 rim = { radius * cs.cosine, 0.0f, radius * cs.sine };
				points[3 * i + 0] = { rim.x, -halfHeight, rim.z };
				points[3 * i + 1] = { bulge * rim.x, 0.0f, bulge * rim.z };
				points[3 * i + 2] = { rim.x, halfHeight, rim.z };
			}

			b3HullData* skittle = b3CreateHull( points, 3 * sides, 3 * sides );

			int gridCount = 32;
			int layerCount = 3;
			float spacing = 0.5f;
			float offset = -0.5f * spacing * ( gridCount - 1 );

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.isAwake = false;

			for ( int layer = 0; layer < layerCount; ++layer )
			{
				for ( int i = 0; i < gridCount; ++i )
				{
					for ( int j = 0; j < gridCount; ++j )
					{
						bodyDef.position = { m_plateCenter.x + offset + spacing * i,
											 8.0f + spacing * layer,
											 m_plateCenter.z + offset + spacing * j };
						b3BodyId boxId = b3CreateBody( m_worldId, &bodyDef );
						boxShapeDef.baseMaterial.customColor = colors[( i + 3 * j ) % 5];
						b3CreateHullShape( boxId, &boxShapeDef, skittle );
					}
				}
			}

			b3DestroyHull( skittle );
		}

		// Big sphere
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { 6.0f, 1.0f, -6.0f };
			b3BodyId ballId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef ballShapeDef = b3DefaultShapeDef();
			ballShapeDef.filter.categoryBits = DynamicBit;
			ballShapeDef.density = 30.0f;
			ballShapeDef.baseMaterial.rollingResistance = 0.05f;
			ballShapeDef.baseMaterial.customColor = b3_colorTomato;
			b3Sphere sphere = { b3Vec3_zero, 1.0f };
			b3CreateSphereShape( ballId, &ballShapeDef, &sphere );
		}

		// Sweeper
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = m_sweeperCenter;
			b3BodyId sweeperId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.filter.categoryBits = DynamicBit;
			shapeDef.baseMaterial.customColor = b3_colorCrimson;

			b3BoxHull post = b3MakeTransformedBoxHull( 0.3f, 0.6f, 0.3f,
													   { { 0.0f, 0.6f, 0.0f }, b3Quat_identity } );
			b3CreateHullShape( sweeperId, &shapeDef, &post.base );

			b3BoxHull armX = b3MakeTransformedBoxHull( 5.0f, 0.25f, 0.1f,
													   { { 0.0f, 1.0f, 0.0f }, b3Quat_identity } );
			b3CreateHullShape( sweeperId, &shapeDef, &armX.base );

			b3BoxHull armZ = b3MakeTransformedBoxHull( 0.1f, 0.25f, 5.0f,
													   { { 0.0f, 1.0f, 0.0f }, b3Quat_identity } );
			b3CreateHullShape( sweeperId, &shapeDef, &armZ.base );

			b3Quat upright = b3MakeQuatFromAxisAngle( b3Vec3_axisX, -0.5f * B3_PI );

			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = sweeperId;
			jointDef.base.localFrameA = { b3Body_GetLocalPoint( groundId, m_sweeperCenter ),
										  upright };
			jointDef.base.localFrameB = { b3Vec3_zero, upright };
			jointDef.enableMotor = true;
			jointDef.motorVelocity = 1.0f;
			jointDef.maxMotorTorque = 3000.0f;

			b3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Jump puzzle
		for ( int i = 0; i < m_pillarCount; ++i )
		{
			b3Pos top = GetPillarTop( i );

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { top.x, 0.0f, top.z };
			b3BodyId pillarId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = b3_colorMediumPurple;
			b3HullData* pillar = b3CreateCylinder( (float)top.y, 0.75f, 0.0f, 12 );
			b3CreateHullShape( pillarId, &shapeDef, pillar );
			b3DestroyHull( pillar );
		}

		SpawnGems();

		m_camera->m_thirdPerson = true;
		sapp_lock_mouse( true );

		m_jumpReleased = true;
		m_drawProbes = true;
		m_useBox = false;

		for ( b3BodyId& id : m_ballIds )
		{
			id = b3_nullBodyId;
		}

		m_ballIndex = 0;
		m_ballSpeed = 50.0f;
		m_aiming = false;
		m_aimBlend = 0.0f;
		m_shootRequested = false;

		// Flat ended so the muzzle sits at the front face
		float launcherLength = m_launcherBack + m_launcherFront + m_launcherRadius;
		m_launcherHull = b3CreateCylinder( launcherLength, m_launcherRadius, -m_launcherBack, 5 );
		m_launcherMesh = FindOrAddHull( m_launcherHull );
		m_time = 0.0f;
	}

	~DynamicMoverSample() override
	{
		ReleaseMeshReference( m_launcherMesh );
		b3DestroyHull( m_launcherHull );

		m_camera->m_thirdPerson = false;
		sapp_lock_mouse( false );
	}

	void AddRamp( b3Vec3 high, b3Vec3 low, float halfWidth, b3HexColor color )
	{
		b3Vec3 axis = b3Sub( high, low );
		float length = b3Length( axis );
		axis = b3MulSV( 1.0f / length, axis );

		b3Quat rotation = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisZ, axis );
		b3Vec3 normal = b3RotateVector( rotation, b3Vec3_axisY );

		float halfThickness = 0.1f;
		b3Vec3 center = b3MulAdd( b3Lerp( low, high, 0.5f ), -halfThickness, normal );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		b3BodyId rampId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.customColor = color;
		b3BoxHull box = b3MakeTransformedBoxHull( halfWidth, halfThickness, 0.5f * length,
												  { center, rotation } );
		b3CreateHullShape( rampId, &shapeDef, &box.base );
	}

	b3Pos GetPlatformPosition( int index, float time ) const
	{
		if ( index == 0 )
		{
			// Vertical
			float y = 1.95f - 1.95f * cosf( 0.6f * time );
			return { 14.0f, y, 0.0f };
		}

		// Horizontal
		float x = 25.0f - 3.5f * cosf( 0.5f * time );
		return { x, 3.9f, 0.0f };
	}

	b3Pos GetPillarTop( int index ) const
	{
		return { -20.0f, 0.5f + 0.6f * index, -3.0f - 5.0f * index };
	}

	void SpawnGems()
	{
		b3Pos positions[m_gemCount] = {
			{ 0.0f, 1.2f, 5.0f },	{ -6.0f, 2.2f, 6.0f },	 { -6.0f, 3.2f, 11.0f },
			{ 0.0f, 3.2f, 11.0f },	{ 6.0f, 3.2f, 11.0f },	 { 6.0f, 2.2f, 6.0f },
			{ 18.0f, 5.2f, 0.0f },	{ 25.0f, 5.2f, 0.0f },	 { 32.0f, 5.2f, 0.0f },
			{ -17.0f, 2.2f, 0.0f }, { -10.0f, 4.4f, -8.0f }, { 6.0f, 1.2f, -9.5f },
			{ 3.0f, 1.2f, -16.0f }, { -3.0f, 1.2f, -16.0f }, { 0.0f, 1.2f, -19.0f },
			{ 0.0f, 1.2f, -13.0f }, { -20.0f, 0.0f, 0.0f },
		};

		positions[m_gemCount - 1] = GetPillarTop( m_pillarCount - 1 );
		positions[m_gemCount - 1].y += 1.2f;

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.isSensor = true;
		shapeDef.enableSensorEvents = true;
		shapeDef.filter = { GemBit, MoverBit, 0 };
		shapeDef.baseMaterial.customColor = b3_colorGold;

		b3Quat tilt = b3MakeQuatFromAxisAngle( b3Normalize( { 1.0f, 0.0f, -1.0f } ), 0.9553f );
		b3BoxHull gem = b3MakeTransformedBoxHull( 0.2f, 0.2f, 0.2f, { b3Vec3_zero, tilt } );

		for ( int i = 0; i < m_gemCount; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_kinematicBody;
			bodyDef.position = positions[i];
			bodyDef.angularVelocity = { 0.0f, 2.0f, 0.0f };
			m_gemIds[i] = b3CreateBody( m_worldId, &bodyDef );
			b3CreateHullShape( m_gemIds[i], &shapeDef, &gem.base );
		}
	}

	void UpdatePressurePlate()
	{
		float translation = b3PrismaticJoint_GetTranslation( m_plateJointId );

		if ( m_plateArmed && translation < -m_plateTravel + 0.01f )
		{
			b3Explosion def = b3DefaultExplosion();
			def.position = b3OffsetPos( m_plateCenter, b3Vec3{ 0.0f, -0.1f, 0.0f } );
			def.radius = 10.0f;
			def.falloff = 10.0f;
			def.impulsePerArea = 3000.0f;
			b3World_Explode( m_worldId, &def );

			m_mover.Launch();
			m_plateArmed = false;
		}
		else if ( m_plateArmed == false && translation > -0.01f )
		{
			m_plateArmed = true;
		}
	}

	void CollectGems()
	{
		b3SensorEvents events = b3World_GetSensorEvents( m_worldId );
		for ( int i = 0; i < events.beginCount; ++i )
		{
			b3SensorBeginTouchEvent* event = events.beginEvents + i;
			if ( b3Shape_IsValid( event->visitorShapeId ) == false ||
				 b3Shape_IsValid( event->sensorShapeId ) == false )
			{
				continue;
			}

			b3BodyId visitorId = b3Shape_GetBody( event->visitorShapeId );
			if ( B3_ID_EQUALS( visitorId, m_mover.GetBodyId() ) == false )
			{
				continue;
			}

			b3BodyId gemId = b3Shape_GetBody( event->sensorShapeId );
			for ( b3BodyId& id : m_gemIds )
			{
				if ( B3_ID_EQUALS( id, gemId ) )
				{
					b3DestroyBody( id );
					id = b3_nullBodyId;
					break;
				}
			}
		}
	}

	void SwapMoverShape()
	{
		b3BodyId bodyId = m_mover.GetBodyId();

		b3ShapeId shapeId;
		b3Body_GetShapes( bodyId, &shapeId, 1 );
		float density = b3Shape_GetDensity( shapeId );
		b3DestroyShape( shapeId, false );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 0.0f;
		shapeDef.filter = { MoverBit, AllBits, 0 };
		shapeDef.enableSensorEvents = true;

		b3Capsule capsule = m_mover.m_capsule;
		if ( m_useBox )
		{
			float r = capsule.radius;
			float hy = 0.5f * b3Length( capsule.center2 - capsule.center1 ) + r;
			b3Vec3 c = b3Lerp( capsule.center1, capsule.center2, 0.5f );
			b3BoxHull box = b3MakeOffsetBoxHull( r, hy, r, c );
			shapeDef.density = density;
			b3CreateHullShape( bodyId, &shapeDef, &box.base );
		}
		else
		{
			shapeDef.density = density;
			b3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
		}
	}

	struct Aim
	{
		b3Pos shoulder;
		b3Pos muzzle;
		b3Vec3 direction;
		b3Vec3 right;
		b3Vec3 velocity;
	};

	Aim ComputeAim() const
	{
		const b3Capsule& capsule = m_mover.m_capsule;

		b3Vec3 right = m_camera->GetRight();
		right.y = 0.0f;
		right = b3Normalize( right );

		Aim aim = {};
		aim.right = right;

		b3Vec3 shoulderOffset = capsule.center2 + ( capsule.radius + m_launcherRadius ) * right;
		aim.shoulder = b3Body_GetPosition( m_mover.GetBodyId() ) + shoulderOffset;
		aim.direction = -m_camera->GetForward();
		aim.muzzle = aim.shoulder + ( m_launcherFront + m_launcherRadius ) * aim.direction;
		aim.velocity = m_ballSpeed * aim.direction;

		return aim;
	}

	void ShootBall( const Aim& aim, float leadTime )
	{
		b3BodyId& ballId = m_ballIds[m_ballIndex];
		if ( b3Body_IsValid( ballId ) )
		{
			b3DestroyBody( ballId );
		}

		// Back up the spawn point so we see it drawn at the muzzle.
		float backDistance =
			b3MinFloat( m_ballSpeed * leadTime, m_launcherFront + m_launcherRadius );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = aim.muzzle - backDistance * aim.direction;
		bodyDef.linearVelocity = aim.velocity;

		// This is good use case for the bullet setting because this is a fast projectile.
		bodyDef.isBullet = true;
		bodyDef.name = "ball";
		ballId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 4000.0f;
		shapeDef.baseMaterial.friction = 0.2f;
		shapeDef.baseMaterial.restitution = 0.5f;
		shapeDef.baseMaterial.rollingResistance = 0.1f;
		shapeDef.baseMaterial.customColor = b3_colorOrangeRed;
		shapeDef.filter = { ProjectileBit, AllBits & ~MoverBit, 0 };
		b3Sphere sphere = { b3Vec3_zero, m_ballRadius };
		b3CreateSphereShape( ballId, &shapeDef, &sphere );

		m_ballIndex = ( m_ballIndex + 1 ) % m_ballCapacity;
	}

	void DrawWeapon( const Aim& aim ) const
	{
		// The cylinder axis is local y. Roll with the camera to keep it steady.
		b3Matrix3 basis = { aim.right, aim.direction, b3Cross( aim.right, aim.direction ) };
		b3WorldTransform launcherTransform = { aim.shoulder, b3MakeQuatFromMatrix( &basis ) };
		b3Transform relative = b3ToRelativeTransform( launcherTransform, GetDrawOrigin() );
		AppendMesh( m_launcherMesh, relative, b3Vec3_one, MakeColor( b3_colorDimGray ), 0.6f, 0.35f,
					MESH_MATERIAL_MODE_SOLID, 0.0f, TRANSPARENT_SHADOW_FULL );
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		if ( m_camera->m_thirdPerson )
		{
			if ( button == 1 )
			{
				m_aiming = true;
			}
			else if ( button == 0 && m_aiming )
			{
				m_shootRequested = true;
			}

			return;
		}

		Sample::MouseDown( p, button, modifiers );
	}

	void MouseUp( b3Vec2 p, int button ) override
	{
		if ( button == 1 )
		{
			m_aiming = false;
		}

		Sample::MouseUp( p, button );
	}

	// Pull the boom in when the view to the mover is blocked
	void FollowMover( b3Pos position )
	{
		if ( m_camera->m_thirdPerson == false )
		{
			m_aiming = false;
			m_aimBlend = 0.0f;
			SetBodyAlpha( b3_nullBodyId, 1.0f );
			return;
		}

		// Frame time so the blend still runs while paused
		float blendTime = 0.2f;
		float blendStep = ImGui::GetIO().DeltaTime / blendTime;
		m_aimBlend = b3ClampFloat( m_aimBlend + ( m_aiming ? blendStep : -blendStep ), 0.0f, 1.0f );
		float blend = m_aimBlend * m_aimBlend * ( 3.0f - 2.0f * m_aimBlend );

		// The zoomed camera sits right behind the mover, so fade it to see past
		SetBodyAlpha( m_mover.GetBodyId(), 1.0f - 0.7f * blend );

		// The wheel zoom stays in the camera radius, aiming only overrides it for this frame
		float savedRadius = m_camera->m_radius;
		float aimRadius = b3MinFloat( savedRadius, 0.8f );
		m_camera->m_radius = savedRadius + blend * ( aimRadius - savedRadius );

		m_camera->m_pivot = position;
		m_camera->UpdateTransform();

		// Over the shoulder so the mover and launcher sit low and left of the crosshair
		if ( blend > 0.0f )
		{
			b3Vec3 shoulder = 0.75f * b3Vec3_axisY + 0.6f * m_camera->GetRight();
			m_camera->m_pivot = position + blend * shoulder;
			m_camera->UpdateTransform();
		}

		b3Vec3 translation = b3SubPos( m_camera->m_worldEye, position );
		float distance = b3Length( translation );
		if ( distance > 0.01f )
		{
			b3QueryFilter filter = { StaticBit, StaticBit, 0, "camera" };
			b3RayResult result = b3World_CastRayClosest( m_worldId, position, translation, filter );
			if ( result.hit )
			{
				m_camera->m_radius = b3MaxFloat( 0.1f, result.fraction * distance - 0.15f );
				m_camera->UpdateTransform();
			}
		}

		m_camera->m_radius = savedRadius;
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == KEY_T && action == ACTION_PRESS )
		{
			ToggleThirdPerson();
		}

		// Align movement for video
		if ( key == KEY_K && action == ACTION_PRESS )
		{
			float quarterTurn = 0.5f * B3_PI;
			m_camera->m_yaw = quarterTurn * roundf( m_camera->m_yaw / quarterTurn );
			m_camera->m_pitch = 15.0f * B3_DEG_TO_RAD;

			b3BodyId bodyId = m_mover.GetBodyId();
			b3Pos position = b3Body_GetPosition( bodyId );
			position.x = roundf( position.x );
			position.z = roundf( position.z );
			b3Body_SetTransform( bodyId, { position, b3Body_GetRotation( bodyId ) } );
			b3Body_SetLinearVelocity( bodyId, b3Vec3_zero );
		}
	}

	bool DrawControls() override
	{
		bool thirdPerson = m_camera->m_thirdPerson;
		if ( ImGui::Checkbox( "Third Person (T)", &thirdPerson ) )
		{
			ToggleThirdPerson();
		}

		ImGui::Checkbox( "Skirt Pogo", &m_mover.m_enableSkirtPogo );
		ImGui::Checkbox( "Draw Probes", &m_drawProbes );

		if ( ImGui::Checkbox( "Box Mover", &m_useBox ) )
		{
			SwapMoverShape();
		}

		ImGui::Separator();

		ImGui::SliderFloat( "Jump Speed", &m_mover.m_jumpSpeed, 0.0f, 20.0f, "%.1f" );
		ImGui::SliderFloat( "Max Speed", &m_mover.m_maxSpeed, 0.0f, 20.0f, "%.0f" );
		ImGui::SliderFloat( "Accelerate", &m_mover.m_accelerate, 0.0f, 100.0f, "%.0f" );
		ImGui::SliderFloat( "Friction", &m_mover.m_friction, 0.0f, 20.0f, "%.1f" );
		ImGui::SliderFloat( "Air Steer", &m_mover.m_airSteer, 0.0f, 1.0f, "%.2f" );

		float gravityScale = m_mover.m_gravityScale;
		if ( ImGui::SliderFloat( "Gravity Scale", &gravityScale, 0.0f, 4.0f, "%.1f" ) )
		{
			m_mover.SetGravityScale( gravityScale );
		}

		ImGui::SliderFloat( "Pogo Hertz", &m_mover.m_pogoHertz, 0.0f, 30.0f, "%.0f" );
		ImGui::SliderFloat( "Pogo Damping", &m_mover.m_pogoDampingRatio, 0.0f, 4.0f, "%.1f" );
		ImGui::SliderFloat( "Ground Force", &m_mover.m_maxGroundForce, 0.0f, 20000.0f, "%.0f" );

		ImGui::Separator();

		ImGui::SliderFloat( "Ball Speed", &m_ballSpeed, 10.0f, 200.0f, "%.0f" );

		return true;
	}

	void Step() override
	{
		bool pause = m_context->pause && m_context->singleStep == 0;
		float timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;

		if ( pause == false && timeStep > 0.0f )
		{
			m_time += timeStep;

			for ( int i = 0; i < m_platformCount; ++i )
			{
				b3WorldTransform target = { GetPlatformPosition( i, m_time ), b3Quat_identity };
				b3Body_SetTargetTransform( m_platformIds[i], target, timeStep, true );
			}

			MoverInput input = GetMoverInput();

			// Jumping again needs a fresh press
			if ( input.jump )
			{
				if ( m_jumpReleased && m_mover.Jump() )
				{
					m_jumpReleased = false;
				}
			}
			else
			{
				m_jumpReleased = true;
			}

			float speedScale = 1.0f;
			if ( input.walk || m_aiming )
			{
				speedScale = 0.25f;
			}
			else if ( input.sprint )
			{
				speedScale = 1.5f;
			}
			m_mover.Update( timeStep, input.forward, input.right, input.throttle, speedScale );
		}

		// The base step draws the world, so the camera has to be placed before it. Otherwise the
		// world renders from the previous eye and the overlay from the new one.
		FollowMover( b3Body_GetPosition( m_mover.GetBodyId() ) );

		// Shoot before the step so the ball is in the world when it is drawn
		if ( m_aiming && m_shootRequested )
		{
			float leadTime = pause == false ? timeStep : 0.0f;
			ShootBall( ComputeAim(), leadTime );
		}

		m_shootRequested = false;

		Sample::Step();

		if ( m_didStep )
		{
			CollectGems();
			UpdatePressurePlate();
		}

		if ( m_drawProbes )
		{
			m_mover.Draw();
		}

		if ( m_aiming )
		{
			Aim aim = ComputeAim();
			DrawWeapon( aim );
		}

		DrawTextLine( "WASD = move, Space = jump, Shift = sprint, Ctrl = walk" );
		DrawTextLine( "T = camera, RMB = aim, LMB = shoot" );

		float normalY = m_mover.m_castResult.hit ? m_mover.m_castResult.normal.y : 0.0f;
		DrawTextLine( "on ground %d, walkable %d, normal y %.2f", (int)m_mover.m_onGround,
					  (int)m_mover.m_walkable, normalY );
		DrawTextLine( "pogo length %.2f / %.2f", m_mover.m_pogoLength, m_mover.m_pogoRestLength );

		DrawTextLine( "time sliding %.2f", m_mover.m_timeSliding );
	}

	static Sample* Create( SampleContext* context )
	{
		return new DynamicMoverSample( context );
	}

	static constexpr uint64_t StaticBit = 0x1;
	static constexpr uint64_t MoverBit = 0x2;
	static constexpr uint64_t GemBit = 0x4;
	static constexpr uint64_t DynamicBit = 0x10;
	static constexpr uint64_t ProjectileBit = 0x20;
	static constexpr uint64_t DebrisBit = 0x40;
	static constexpr uint64_t AllBits = ~0ull;

	static constexpr int m_ballCapacity = 50;

	static constexpr float m_launcherRadius = 0.03f;
	static constexpr float m_launcherBack = 0.05f;
	static constexpr float m_launcherFront = 0.55f;
	static constexpr float m_ballRadius = 0.1f;

	static constexpr uint64_t m_platformMaterial = 7;
	static constexpr int m_platformCount = 2;
	static constexpr int m_pillarCount = 6;
	static constexpr int m_gemCount = 17;
	static constexpr b3Pos m_sweeperCenter = { 0.0f, 0.0f, -16.0f };
	static constexpr b3Pos m_plateCenter = { 0.0f, 0.05f, 26.5f };
	static constexpr float m_plateTravel = 0.1f;

	DynamicMover m_mover;
	b3JointId m_plateJointId;
	bool m_plateArmed;
	b3BodyId m_platformIds[m_platformCount];
	b3BodyId m_gemIds[m_gemCount];
	float m_time;
	bool m_jumpReleased;
	bool m_drawProbes;
	bool m_useBox;

	b3BodyId m_ballIds[m_ballCapacity];
	int m_ballIndex;
	float m_ballSpeed;
	bool m_aiming;
	float m_aimBlend;
	bool m_shootRequested;
	b3HullData* m_launcherHull;
	MeshHandle m_launcherMesh;
};

static int sampleDynamicMover =
	RegisterSample( "Character", "Dynamic Mover", DynamicMoverSample::Create );

struct ClosestShapeCastContext
{
	b3ShapeId ignoreShapes[16];
	int ignoreCount;
	float closestFraction;
	b3Vec3 closestNormal;
	b3Pos closestPoint;
	b3ShapeId closestShape;
	bool hit;
	bool startedSolid;
};

static float ClosestShapeCastCallback( b3ShapeId shapeId, b3Pos point, b3Vec3 normal,
									   float fraction, uint64_t userMaterialId, int triangleIndex,
									   int childIndex, void* context )
{
	auto* ctx = static_cast<ClosestShapeCastContext*>( context );

	for ( int i = 0; i < ctx->ignoreCount; ++i )
	{
		if ( B3_ID_EQUALS( shapeId, ctx->ignoreShapes[i] ) )
		{
			return -1.0f;
		}
	}

	if ( fraction == 0.0f )
	{
		ctx->startedSolid = true;
		return -1.0f;
	}

	if ( fraction < ctx->closestFraction )
	{
		ctx->closestFraction = fraction;
		ctx->closestNormal = normal;
		ctx->closestPoint = point;
		ctx->closestShape = shapeId;
		ctx->hit = true;
	}

	return ctx->closestFraction;
}

// --- Trace result matching s&box's SceneTraceResult ---

struct TraceResult
{
	b3Pos endPosition;
	b3Vec3 normal;
	b3Pos hitPoint;
	float fraction;
	bool hit;
	bool startedSolid;
};

// --- RigidbodyCharacter ---

struct RigidbodyCharacter
{
	// s&box unit conversion: 1 unit = 1 inch = 0.0254m (40 units per meter)
	static constexpr float SRC = 0.0254f;

	// Tuning — s&box defaults (converted to meters)
	static constexpr float m_walkSpeed = 230.0f * SRC;
	static constexpr float m_runSpeed = 350.0f * SRC;
	static constexpr float m_jumpSpeed = 300.0f * SRC;
	static constexpr float m_maxSlopeAngle = 45.0f;
	static constexpr float m_characterGravity = 15.0f;
	static constexpr float m_characterMass = 500.0f;
	static constexpr float m_jumpCooldownTime = 0.2f;

	// s&box PlayerController parameters
	static constexpr float m_stepUpHeight = 18.0f * SRC;
	static constexpr float m_stepDownHeight = 18.0f * SRC;
	static constexpr float m_skin = 0.095f * SRC;
	static constexpr float m_brakePower = 0.2f;
	static constexpr float m_surfaceFriction = 0.6f;
	static constexpr float m_airFriction = 0.1f;

	// Character dimensions (radius=16, height=72 in s&box units)
	static constexpr float m_bodyRadius = 16.0f * SRC;
	static constexpr float m_totalHeight = 72.0f * SRC;
	static constexpr float m_feetHeight = m_totalHeight * 0.5f;

	// Physics handles
	b3BodyId m_bodyId;
	b3ShapeId m_bodyCapsuleId;
	b3ShapeId m_feetBoxId;

	// All shapes on this body (for ignore list in traces)
	b3ShapeId m_ownShapes[4];
	int m_ownShapeCount;

	// State
	b3Vec3 m_groundNormal;
	b3Vec3 m_groundVelocity;
	float m_jumpCooldown;
	bool m_onGround;
	bool m_sprint;

	// Step-up state: position to restore after physics step
	bool m_didStep;
	b3Pos m_stepPosition;

	// Debug readouts
	b3Vec3 m_lastWishVelocity;
	b3Pos m_massCenterWorld;

	Sample* m_sample;

	void Initialize( Sample* sample, b3Pos position )
	{
		m_sample = sample;
		m_onGround = false;
		m_sprint = false;
		m_jumpCooldown = 0.0f;
		m_groundNormal = b3Vec3_axisY;
		m_groundVelocity = b3Vec3_zero;
		m_lastWishVelocity = b3Vec3_zero;
		m_didStep = false;
		m_stepPosition = b3Pos_zero;

		// Create dynamic body with all rotation locked
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = position;
		m_massCenterWorld = bodyDef.position;
		bodyDef.isRotationFixed = true;
		bodyDef.enableSleep = false;
		bodyDef.enableContactRecycling = false;
		bodyDef.name = "character";

		bodyDef.gravityScale = m_characterGravity / 10.0f;

		m_bodyId = b3CreateBody( sample->m_worldId, &bodyDef );

		// --- Feet box (lower half): dynamic friction for braking/sliding ---
		// s&box BodyBox: half-extent = BodyRadius * 0.5 (box width = BodyRadius)
		{
			float halfExtX = m_bodyRadius * 0.5f;
			float halfExtY = m_feetHeight * 0.5f;
			float halfExtZ = m_bodyRadius * 0.5f;

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			shapeDef.baseMaterial.friction = 0.0f;
			shapeDef.baseMaterial.restitution = 0.0f;
			shapeDef.baseMaterial.customColor = b3_colorLimeGreen;

			float feetVolume = 8.0f * halfExtX * halfExtY * halfExtZ;
			shapeDef.density = ( m_characterMass * 0.4f ) / feetVolume;

			b3Transform feetTransform = { { 0.0f, -m_totalHeight * 0.5f + halfExtY, 0.0f },
										  b3Quat_identity };
			b3BoxHull feetBox =
				b3MakeTransformedBoxHull( halfExtX, halfExtY, halfExtZ, feetTransform );
			m_feetBoxId = b3CreateHullShape( m_bodyId, &shapeDef, &feetBox.base );
		}

		// --- Body capsule (upper half): zero friction so we slide on walls ---
		{
			float capsuleRadius = m_bodyRadius * 0.707f;
			float capsuleBottom = -m_totalHeight * 0.5f + m_feetHeight * 0.5f + capsuleRadius;
			float capsuleTop = m_totalHeight * 0.5f - capsuleRadius;

			if ( capsuleTop > capsuleBottom )
			{
				b3Capsule capsule = {
					{ 0.0f, capsuleBottom, 0.0f },
					{ 0.0f, capsuleTop, 0.0f },
					capsuleRadius,
				};

				b3ShapeDef shapeDef = b3DefaultShapeDef();
				shapeDef.baseMaterial.friction = 0.0f;
				shapeDef.baseMaterial.restitution = 0.0f;
				shapeDef.baseMaterial.customColor = b3_colorCornflowerBlue;

				float h = capsuleTop - capsuleBottom;
				float r = capsuleRadius;
				float capsuleVolume = B3_PI * r * r * ( h + 4.0f * r / 3.0f );
				shapeDef.density = ( m_characterMass * 0.6f ) / capsuleVolume;

				m_bodyCapsuleId = b3CreateCapsuleShape( m_bodyId, &shapeDef, &capsule );
			}
		}

		// Cache own shapes for ignore list
		m_ownShapeCount = b3Body_GetShapes( m_bodyId, m_ownShapes, 4 );

		UpdateMassCenter( 0.0f );
	}

	// --- TraceBody: box shape cast matching s&box's TraceBody ---
	// Casts a box from `from` to `to` with given radius and height scale.
	TraceResult TraceBody( b3Pos from, b3Pos to, float radiusScale = 1.0f,
						   float heightScale = 1.0f ) const
	{
		TraceResult result = {};
		result.endPosition = to;
		result.normal = b3Vec3_axisY;
		result.hitPoint = to;
		result.fraction = 1.0f;
		result.hit = false;
		result.startedSolid = false;

		b3Vec3 translation = to - from;
		float translationLen = b3Length( translation );
		if ( translationLen < 1e-6f )
		{
			return result;
		}

		// Build box half extents matching s&box's BodyBox
		float halfW = m_bodyRadius * 0.5f * radiusScale;
		float halfH = m_totalHeight * heightScale * 0.5f;
		float halfD = m_bodyRadius * 0.5f * radiusScale;

		// 8 corners of the box centered at `from`, with box bottom at from.y
		// s&box BodyBox: min=(−r*0.5*s, −r*0.5*s, 0), max=(r*0.5*s, r*0.5*s, height*hScale)
		// In box3d Y is up, so min.y=0 (feet), max.y=height*hScale (top)
		float boxMinY = 0.0f;
		float boxMaxY = m_totalHeight * heightScale;
		float boxCenterY = ( boxMinY + boxMaxY ) * 0.5f;

		b3Vec3 points[8];
		for ( int i = 0; i < 8; ++i )
		{
			float sx = ( i & 1 ) ? halfW : -halfW;
			float sy = ( i & 2 ) ? halfH : -halfH;
			float sz = ( i & 4 ) ? halfD : -halfD;
			points[i] = { sx, boxCenterY + sy, sz };
		}

		b3ShapeProxy proxy;
		proxy.points = points;
		proxy.count = 8;
		proxy.radius = 0.0f;

		ClosestShapeCastContext ctx = {};
		for ( int i = 0; i < m_ownShapeCount; ++i )
		{
			ctx.ignoreShapes[i] = m_ownShapes[i];
		}
		ctx.ignoreCount = m_ownShapeCount;
		ctx.closestFraction = 1.0f;
		ctx.hit = false;
		ctx.startedSolid = false;
		ctx.closestShape = b3_nullShapeId;

		b3QueryFilter filter = b3DefaultQueryFilter();
		b3World_CastShape( m_sample->m_worldId, from, &proxy, translation, filter,
						   ClosestShapeCastCallback, &ctx );

		result.startedSolid = ctx.startedSolid;
		if ( ctx.hit )
		{
			result.hit = true;
			result.fraction = ctx.closestFraction;
			result.normal = ctx.closestNormal;
			result.hitPoint = ctx.closestPoint;
			result.endPosition = from + ctx.closestFraction * translation;
		}

		return result;
	}

	bool IsStandableSurface( b3Vec3 normal ) const
	{
		float maxSlopeCos = cosf( m_maxSlopeAngle * B3_PI / 180.0f );
		return b3Dot( normal, b3Vec3_axisY ) >= maxSlopeCos;
	}

	// Get feet position from body center position
	b3Pos GetFeetPosition() const
	{
		b3Pos pos = b3Body_GetPosition( m_bodyId );
		return { pos.x, pos.y - m_totalHeight * 0.5f, pos.z };
	}

	// --- CategorizeGround: s&box-style box cast with radius shrinking ---
	void CategorizeGround()
	{
		b3Pos feet = GetFeetPosition();

		// s&box: from = WorldPosition + Up*4, to = WorldPosition + Down*2 (Source units)
		b3Pos from = { feet.x, feet.y + 4.0f * SRC, feet.z };
		b3Pos to = { feet.x, feet.y - 2.0f * SRC, feet.z };

		float radiusScale = 1.0f;
		TraceResult tr = TraceBody( from, to, radiusScale, 0.5f );

		// Shrink radius if started solid or hit non-standable surface
		while ( tr.startedSolid || ( tr.hit && !IsStandableSurface( tr.normal ) ) )
		{
			radiusScale -= 0.1f;
			if ( radiusScale < 0.7f )
			{
				UpdateGround( false, b3Vec3_axisY );
				DrawLine( from, to, MakeColor( b3_colorRed ) );
				return;
			}
			tr = TraceBody( from, to, radiusScale, 0.5f );
		}

		if ( !tr.startedSolid && tr.hit && IsStandableSurface( tr.normal ) &&
			 m_jumpCooldown <= 0.0f )
		{
			UpdateGround( true, tr.normal );
			DrawLine( from, tr.hitPoint, MakeColor( b3_colorGreen ) );
			DrawPoint( tr.hitPoint, 5.0f, MakeColor( b3_colorGreen ) );
		}
		else
		{
			UpdateGround( false, b3Vec3_axisY );
			DrawLine( from, to, MakeColor( b3_colorGray ) );
		}
	}

	void UpdateGround( bool onGround, b3Vec3 normal )
	{
		m_onGround = onGround;
		m_groundNormal = normal;
		if ( !onGround )
		{
			m_groundVelocity = b3Vec3_zero;
		}
	}

	// --- Reground / StickToGround: snap character to surface when on ground ---
	void Reground( float stepSize )
	{
		if ( !m_onGround )
		{
			return;
		}

		b3Pos pos = b3Body_GetPosition( m_bodyId );

		b3Pos from = { pos.x, pos.y + 0.05f, pos.z };
		b3Pos to = { pos.x, pos.y - stepSize, pos.z };

		float radiusScale = 1.0f;
		TraceResult tr = TraceBody( from, to, radiusScale, 0.5f );

		while ( tr.startedSolid )
		{
			radiusScale -= 0.1f;
			if ( radiusScale < 0.7f )
			{
				return;
			}
			tr = TraceBody( from, to, radiusScale, 0.5f );
		}

		if ( tr.hit )
		{
			b3Pos targetPos = { tr.endPosition.x, tr.endPosition.y + 0.01f, tr.endPosition.z };
			float deltaY = targetPos.y - pos.y;

			b3Quat rot = b3Body_GetRotation( m_bodyId );
			b3Body_SetTransform( m_bodyId, { targetPos, rot } );

			// If we moved upward, kill vertical velocity to prevent bouncing
			if ( deltaY > 0.01f )
			{
				b3Vec3 vel = b3Body_GetLinearVelocity( m_bodyId );
				vel.y = 0.0f;
				b3Body_SetLinearVelocity( m_bodyId, vel );
			}

			DrawLine( from, tr.endPosition, MakeColor( b3_colorCyan ) );
		}
	}

	// --- TryStep: 4-phase trace-based step-up algorithm ---
	// Returns true if a step was taken and m_stepPosition was set.
	bool TryStep( float maxStepHeight )
	{
		b3Pos pos = b3Body_GetPosition( m_bodyId );
		b3Vec3 vel = b3Body_GetLinearVelocity( m_bodyId );

		// Only step when on ground and moving
		if ( !m_onGround )
		{
			return false;
		}

		// Horizontal velocity direction
		b3Vec3 hVel = { vel.x, 0.0f, vel.z };
		float hSpeed = b3Length( hVel );
		if ( hSpeed < 0.01f )
		{
			return false;
		}
		b3Vec3 moveDir = { hVel.x / hSpeed, 0.0f, hVel.z / hSpeed };

		// Phase 1 — FORWARD: trace body forward in velocity direction
		// Start slightly behind (offset by skin)
		float forwardDist =
			hSpeed * ( 1.0f / 60.0f ) + m_bodyRadius; // one frame of movement + radius
		b3Pos forwardFrom = pos - m_skin * moveDir;
		b3Pos forwardTo = pos + forwardDist * moveDir;

		float radiusScale = 1.0f;
		TraceResult trForward = TraceBody( forwardFrom, forwardTo, radiusScale );

		while ( trForward.startedSolid )
		{
			radiusScale -= 0.1f;
			if ( radiusScale < 0.6f )
			{
				DrawLine( forwardFrom, forwardTo, MakeColor( b3_colorRed ) );
				return false;
			}
			trForward = TraceBody( forwardFrom, forwardTo, radiusScale );
		}

		if ( !trForward.hit )
		{
			// No obstacle ahead, no step needed
			return false;
		}

		DrawLine( forwardFrom, trForward.endPosition, MakeColor( b3_colorYellow ) );

		// Remaining velocity direction after hit
		b3Pos hitPos = trForward.endPosition;

		// Phase 2 — UP: trace straight up from hit position
		b3Pos upFrom = hitPos;
		b3Pos upTo = { hitPos.x, hitPos.y + maxStepHeight, hitPos.z };
		TraceResult trUp = TraceBody( upFrom, upTo, radiusScale );

		if ( trUp.startedSolid )
		{
			DrawLine( upFrom, upTo, MakeColor( b3_colorRed ) );
			return false;
		}

		b3Pos topPos = trUp.hit ? trUp.endPosition : upTo;
		float upDistance = topPos.y - upFrom.y;
		if ( upDistance < 0.005f )
		{
			// Too tight to step up
			DrawLine( upFrom, topPos, MakeColor( b3_colorRed ) );
			return false;
		}

		DrawLine( upFrom, topPos, MakeColor( b3_colorYellow ) );

		// Phase 3 — ACROSS: from top position, trace in move direction
		float acrossDist = forwardDist * ( 1.0f - trForward.fraction ) + m_bodyRadius * 0.5f;
		b3Pos acrossFrom = topPos;
		b3Pos acrossTo = topPos + acrossDist * moveDir;
		TraceResult trAcross = TraceBody( acrossFrom, acrossTo, radiusScale );

		if ( trAcross.startedSolid )
		{
			DrawLine( acrossFrom, acrossTo, MakeColor( b3_colorRed ) );
			return false;
		}

		b3Pos acrossPos = trAcross.hit ? trAcross.endPosition : acrossTo;
		DrawLine( acrossFrom, acrossPos, MakeColor( b3_colorYellow ) );

		// Phase 4 — DOWN: from across position, trace straight down
		b3Pos downFrom = acrossPos;
		b3Pos downTo = { acrossPos.x, acrossPos.y - maxStepHeight, acrossPos.z };
		TraceResult trDown = TraceBody( downFrom, downTo, radiusScale );

		if ( !trDown.hit )
		{
			DrawLine( downFrom, downTo, MakeColor( b3_colorRed ) );
			return false;
		}

		if ( !IsStandableSurface( trDown.normal ) )
		{
			DrawLine( downFrom, trDown.endPosition, MakeColor( b3_colorRed ) );
			return false;
		}

		// Check we actually stepped up (not just laterally)
		float stepHeight = trDown.endPosition.y - pos.y;
		if ( stepHeight < 0.01f )
		{
			return false;
		}

		DrawLine( downFrom, trDown.endPosition, MakeColor( b3_colorYellow ) );
		DrawPoint( trDown.endPosition, 8.0f, MakeColor( b3_colorYellow ) );

		// Teleport body to step position
		b3Pos stepPos = { trDown.endPosition.x, trDown.endPosition.y + 0.01f,
						  trDown.endPosition.z };
		b3Quat rot = b3Body_GetRotation( m_bodyId );
		b3Body_SetTransform( m_bodyId, { stepPos, rot } );

		// Kill vertical velocity, scale horizontal by 0.9
		b3Vec3 newVel = b3Body_GetLinearVelocity( m_bodyId );
		newVel.x *= 0.9f;
		newVel.y = 0.0f;
		newVel.z *= 0.9f;
		b3Body_SetLinearVelocity( m_bodyId, newVel );

		m_stepPosition = stepPos;
		return true;
	}

	void RestoreStep()
	{
		if ( !m_didStep )
		{
			return;
		}

		// After physics, restore to step position to prevent double-velocity
		b3Quat rot = b3Body_GetRotation( m_bodyId );
		b3Body_SetTransform( m_bodyId, { m_stepPosition, rot } );
		m_didStep = false;
	}

	// --- AddClamped: add vector but cap the addition's magnitude ---
	static b3Vec3 AddClamped( b3Vec3 current, b3Vec3 add, float maxAddLength )
	{
		float addLen = b3Length( add );
		if ( addLen > maxAddLength && addLen > 0.0f )
		{
			add = ( maxAddLength / addLen ) * add;
		}
		return current + add;
	}

	// --- UpdateMassCenter: s&box formula ---
	void UpdateMassCenter( float wishSpeed )
	{
		b3MassData massData = b3Body_GetMassData( m_bodyId );
		float halfHeight = m_totalHeight * 0.5f;

		if ( m_onGround )
		{
			// s&box: massCenter = clamp(WishSpeed, 0, halfHeight)
			float centerOffset = b3ClampFloat( wishSpeed, 0.0f, halfHeight );
			massData.center = { 0.0f, centerOffset - halfHeight, 0.0f };
		}
		else
		{
			massData.center = { 0.0f, 0.0f, 0.0f };
		}

		b3Body_SetMassData( m_bodyId, massData );
	}

	// --- UpdateBody: set friction, gravity, damping per s&box ---
	void UpdateBody( b3Vec3 wishVelocity )
	{
		float wishLen = b3Length( wishVelocity );
		b3Vec3 vel = b3Body_GetLinearVelocity( m_bodyId );
		float velLen = b3Length( vel );

		// Feet friction — s&box: wantsBrakes when wish < 5 Source/s or wish < vel * 0.9
		float feetFriction = 0.0f;
		if ( m_onGround )
		{
			bool wantsBrakes = wishLen < ( 5.0f * SRC ) || wishLen < velLen * 0.9f;
			if ( wantsBrakes )
			{
				// s&box: 1 + 100 * BrakePower * GroundFriction = 1 + 100 * 0.2 * 0.6 = 13.0
				feetFriction = 1.0f + 100.0f * m_brakePower * m_surfaceFriction;
			}
		}
		b3Shape_SetFriction( m_feetBoxId, feetFriction );

		// Mass center
		UpdateMassCenter( wishLen );

		// Gravity: s&box disables gravity when stationary on stable ground
		// s&box: wantsGravity if !onGround || velocity > 1 Source/s || groundVel > 1 Source/s
		bool wantsGravity = false;
		if ( !m_onGround )
			wantsGravity = true;
		if ( velLen > ( 1.0f * SRC ) )
			wantsGravity = true;
		if ( b3Length( m_groundVelocity ) > ( 1.0f * SRC ) )
			wantsGravity = true;
		b3Body_SetGravityScale( m_bodyId, wantsGravity ? ( m_characterGravity / 10.0f ) : 0.0f );

		// Linear damping — s&box: brakes when wish < 1 unit/s && groundVel < 1 unit/s
		bool wantsDamping =
			m_onGround && wishLen < ( 1.0f * SRC ) && b3Length( m_groundVelocity ) < ( 1.0f * SRC );
		b3Body_SetLinearDamping( m_bodyId, wantsDamping ? 10.0f * m_brakePower : m_airFriction );
	}

	// --- AddVelocity: s&box's MoveMode.Walk velocity model ---
	void AddVelocity( b3Vec3 wishVelocity )
	{
		// Walk mode strips vertical component
		b3Vec3 wish = { wishVelocity.x, 0.0f, wishVelocity.z };
		float wishLen = b3Length( wish );
		if ( wishLen < 0.001f )
		{
			return;
		}

		float groundFrictionFactor = 0.25f + m_surfaceFriction * 10.0f;
		b3Vec3 vel = b3Body_GetLinearVelocity( m_bodyId );
		float savedY = vel.y;

		b3Vec3 velocity = vel - m_groundVelocity;
		float speed = b3Length( velocity );
		float maxSpeed = b3MaxFloat( wishLen, speed );

		if ( m_onGround )
		{
			float amount = 1.0f * groundFrictionFactor;
			velocity = AddClamped( velocity, amount * wish, wishLen * amount );
		}
		else
		{
			float amount = 0.05f;
			velocity = AddClamped( velocity, amount * wish, wishLen );
		}

		// Cap at max speed
		float newSpeed = b3Length( velocity );
		if ( newSpeed > maxSpeed && newSpeed > 0.0f )
		{
			velocity = ( maxSpeed / newSpeed ) * velocity;
		}

		velocity = velocity + m_groundVelocity;
		if ( m_onGround )
		{
			velocity.y = savedY;
		}

		b3Body_SetLinearVelocity( m_bodyId, velocity );
	}

	// --- PreStep: UpdateBody + AddVelocity + TryStep ---
	void PreStep( float timeStep, b3Vec3 forward, b3Vec3 right, b3Vec2 throttle )
	{
		if ( m_jumpCooldown > 0.0f )
		{
			m_jumpCooldown -= timeStep;
		}

		// Compute wish velocity from input
		float maxSpeed = m_sprint ? m_runSpeed : m_walkSpeed;
		b3Vec3 wishVelocity = maxSpeed * throttle.x * forward + maxSpeed * throttle.y * right;
		float wishSpeed = b3Length( wishVelocity );
		if ( wishSpeed > maxSpeed )
		{
			wishVelocity = ( maxSpeed / wishSpeed ) * wishVelocity;
		}
		m_lastWishVelocity = wishVelocity;

		// 1. UpdateBody — set friction, mass center, gravity, damping
		UpdateBody( wishVelocity );

		// 2. AddVelocity — apply wish velocity (s&box model)
		AddVelocity( wishVelocity );

		// 3. TryStep — 4-phase step-up
		m_didStep = TryStep( m_stepUpHeight );

		m_massCenterWorld = b3Body_GetWorldCenter( m_bodyId );
	}

	// --- PostStep: RestoreStep + Reground + CategorizeGround ---
	void PostStep( float timeStep )
	{
		// 1. RestoreStep — teleport back to step position if we stepped
		RestoreStep();

		// 2. Reground / StickToGround
		Reground( m_stepDownHeight );

		// 3. CategorizeGround
		CategorizeGround();
	}

	void Jump()
	{
		if ( m_onGround && m_jumpCooldown <= 0.0f )
		{
			b3Vec3 velocity = b3Body_GetLinearVelocity( m_bodyId );
			velocity.y = m_jumpSpeed;
			b3Body_SetLinearVelocity( m_bodyId, velocity );
			m_onGround = false;
			m_jumpCooldown = m_jumpCooldownTime;
		}
	}

	void Step( float timeStep, b3Vec3 forward, b3Vec3 right, b3Vec2 throttle )
	{
		PreStep( timeStep, forward, right, throttle );
	}

	void LateStep( float timeStep )
	{
		PostStep( timeStep );
	}

	void DrawDebug() const
	{
		b3Pos pos = b3Body_GetPosition( m_bodyId );
		b3Vec3 vel = b3Body_GetLinearVelocity( m_bodyId );

		// Draw velocity vector (purple)
		DrawLine( pos, b3OffsetPos( pos, vel ), MakeColor( b3_colorPurple ) );

		// Draw wish velocity (orange)
		DrawLine( pos, b3OffsetPos( pos, m_lastWishVelocity ), MakeColor( b3_colorOrange ) );

		// Draw mass center (yellow dot)
		DrawPoint( m_massCenterWorld, 8.0f, MakeColor( b3_colorYellow ) );

		// Draw ground indicator
		if ( m_onGround )
		{
			b3Pos bottom = { pos.x, pos.y - m_totalHeight * 0.5f, pos.z };
			DrawLine( bottom, b3OffsetPos( bottom, 0.3f * m_groundNormal ),
					  MakeColor( b3_colorGreen ) );
		}
	}
};

class RigidBodyCharacter : public Sample
{
public:
	explicit RigidBodyCharacter( SampleContext* context )
		: Sample( context )
	{
		b3Pos startPosition = { 7.5f, 2.0f, 9.0f };

		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 5.0f, startPosition );
		}

		m_character.Initialize( this, startPosition );

		// --- Main level mesh (test_map01) ---
		{
			m_levelMesh =
				CreateMeshData( "data/meshes/test_map01.obj", 1.0f, false, false, true, true );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();

			if ( m_levelMesh != nullptr )
			{
				b3CreateMeshShape( body, &shapeDef, m_levelMesh, b3Vec3_one );
			}
		}

		// --- Stairs mesh ---
		{
			m_stairs = CreateMeshData( "data/meshes/stairs.obj", 1.0f, false, false, true, true );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -10.0f, 0.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			if ( m_stairs != nullptr )
			{
				b3CreateMeshShape( body, &shapeDef, m_stairs, { 0.75f, 0.75f, -1.5f } );
			}
		}

		// --- High-poly building mesh ---
		{
			m_building =
				CreateMeshData( "data/meshes/building.obj", 1.0f, false, false, true, true );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -5.0f, 0.0f, -10.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			if ( m_building != nullptr )
			{
				b3CreateMeshShape( body, &shapeDef, m_building, b3Vec3_one );
			}
		}

		// --- Voxel meshes (dense tri terrain) ---
		{
			m_voxel01 =
				CreateMeshData( "data/meshes/voxel_mesh_01.obj", 1.0f, false, false, true, true );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 10.0f, 0.0f, -10.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			if ( m_voxel01 != nullptr )
			{
				b3CreateMeshShape( body, &shapeDef, m_voxel01, b3Vec3_one );
			}
		}
		{
			m_voxel02 =
				CreateMeshData( "data/meshes/voxel_mesh_02.obj", 1.0f, false, false, true, true );
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 10.0f, 0.0f, 10.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			if ( m_voxel02 != nullptr )
			{
				b3CreateMeshShape( body, &shapeDef, m_voxel02, b3Vec3_one );
			}
		}

		// --- Height field terrain ---
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 20.0f, 0.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );

			m_heightField = b3CreateWave( 50.0f, 50.0f, b3Vec3_one, 0.02f, 0.04f, true );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHeightFieldShape( body, &shapeDef, m_heightField );
		}

		// --- Hull obstacles on top of mesh level ---
		b3ShapeDef hullShapeDef = b3DefaultShapeDef();
		hullShapeDef.baseMaterial.friction = 0.6f;

		// Ramp (tilted box)
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 6.0f, 1.0f, 4.0f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, -20.0f * B3_DEG_TO_RAD );
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = b3_colorOliveDrab;
			b3BoxHull box = b3MakeBoxHull( 3.0f, 0.15f, 1.5f );
			b3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Steep ramp (too steep to stand on)
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 6.0f, 2.0f, -4.0f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, -50.0f * B3_DEG_TO_RAD );
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = b3_colorIndianRed;
			b3BoxHull box = b3MakeBoxHull( 2.5f, 0.15f, 1.5f );
			b3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Elevated platforms with gaps
		for ( int i = 0; i < 3; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -4.0f + 3.5f * i, 1.2f, -5.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = b3_colorSlateGray;
			b3BoxHull box = b3MakeBoxHull( 1.2f, 0.15f, 1.2f );
			b3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Step-height test (increasing lip heights)
		for ( int i = 0; i < 5; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			float lipHeight = 0.05f + 0.08f * i;
			bodyDef.position = { -8.0f, lipHeight, -1.0f + 2.0f * i };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = b3_colorCornflowerBlue;
			b3BoxHull box = b3MakeBoxHull( 1.0f, lipHeight, 0.6f );
			b3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Wall
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.5f, 10.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = b3_colorDarkSlateGray;
			b3BoxHull box = b3MakeBoxHull( 4.0f, 1.5f, 0.2f );
			b3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Dynamic boxes to push around
		for ( int i = 0; i < 3; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { 3.0f + 1.5f * i, 0.5f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = b3_colorGold;
			b3BoxHull box = b3MakeBoxHull( 0.4f, 0.4f, 0.4f );
			b3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Dynamic sphere
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { -3.0f, 1.0f, 0.0f };
			b3BodyId body = b3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = b3_colorOrange;
			b3Sphere sphere = { b3Vec3_zero, 0.5f };
			b3CreateSphereShape( body, &hullShapeDef, &sphere );
		}

		m_camera->m_thirdPerson = true;
		m_showDebug = true;
		sapp_lock_mouse( true );
	}

	~RigidBodyCharacter() override
	{
		m_camera->m_thirdPerson = false;
		sapp_lock_mouse( false );
		DestroyMeshData( m_levelMesh );
		DestroyMeshData( m_stairs );
		DestroyMeshData( m_building );
		DestroyMeshData( m_voxel01 );
		DestroyMeshData( m_voxel02 );
		b3DestroyHeightField( m_heightField );
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == KEY_T && action == ACTION_PRESS )
		{
			ToggleThirdPerson();
		}

		if ( key == KEY_V && action == ACTION_PRESS )
		{
			m_showDebug = !m_showDebug;
		}
	}

	void Step() override
	{
		float hertz = m_context->hertz;
		float timeStep = hertz > 0.0f ? 1.0f / hertz : 0.0f;

		// Read input
		b3Vec2 throttle = { 0.0f, 0.0f };
		b3Vec3 forward = -m_camera->GetForward();
		b3Vec3 right = m_camera->GetRight();
		forward.y = 0.0f;

		// Normalize forward to horizontal plane
		float forwardLen = b3Length( forward );
		if ( forwardLen > 0.001f )
		{
			forward *= 1.0f / forwardLen;
		}

		if ( m_camera->m_thirdPerson )
		{
			if ( IsKeyDown( KEY_W ) )
			{
				throttle.x += 1.0f;
			}
			if ( IsKeyDown( KEY_S ) )
			{
				throttle.x -= 1.0f;
			}
			if ( IsKeyDown( KEY_A ) )
			{
				throttle.y -= 1.0f;
			}
			if ( IsKeyDown( KEY_D ) )
			{
				throttle.y += 1.0f;
			}

			if ( IsKeyDown( KEY_SPACE ) )
			{
				m_character.Jump();
			}

			m_character.m_sprint = m_character.m_onGround && IsKeyDown( KEY_LEFT_SHIFT );
		}

		// Pre-step: manipulate velocity before physics
		m_character.Step( timeStep, forward, right, throttle );

		// Run physics
		Sample::Step();

		// Post-step: re-categorize ground and apply corrections
		m_character.LateStep( timeStep );

		// Follow the character with the camera.
		b3Pos charPos = b3Body_GetPosition( m_character.m_bodyId );
		b3Pos pos = charPos;
		if ( m_camera->m_thirdPerson )
		{
			m_camera->m_pivot = charPos;
			m_camera->UpdateTransform();

			// Keep the eye from clipping through geometry. Cast from the character toward the eye
			// and, on a hit, shorten the boom for this frame only. Restoring the radius lets the
			// next frame start from the user's chosen distance instead of ratcheting inward.
			float cameraRadius = 0.15f;
			b3Vec3 translation = b3SubPos( m_camera->m_worldEye, charPos );
			float desiredDist = b3Length( translation );

			if ( desiredDist > 0.01f )
			{
				b3QueryFilter filter = b3DefaultQueryFilter();
				b3RayResult rayResult =
					b3World_CastRayClosest( m_worldId, charPos, translation, filter );

				if ( rayResult.hit )
				{
					float clampedDist = rayResult.fraction * desiredDist - cameraRadius;
					if ( clampedDist < 0.1f )
						clampedDist = 0.1f;

					float savedRadius = m_camera->m_radius;
					m_camera->m_radius = b3MinFloat( savedRadius, clampedDist );
					m_camera->UpdateTransform();
					m_camera->m_radius = savedRadius;
				}
			}
		}

		// Latch the draw origin to the followed eye so the debug overlays demote against the same
		// point the view renders from.
		SetDrawOrigin( m_camera->DrawOrigin() );

		// Debug visualization
		if ( m_showDebug )
		{
			m_character.DrawDebug();
		}

		// HUD text
		b3Vec3 vel = b3Body_GetLinearVelocity( m_character.m_bodyId );
		float speed = sqrtf( vel.x * vel.x + vel.z * vel.z );
		DrawTextLine( "Rigid Body Character (s&box-style)" );
		DrawTextLine( "position: %.2f %.2f %.2f", pos.x, pos.y, pos.z );
		DrawTextLine( "velocity: %.2f %.2f %.2f (horizontal: %.2f)", vel.x, vel.y, vel.z, speed );
		DrawTextLine( "on ground: %s | sprint: %s", m_character.m_onGround ? "yes" : "no",
					  m_character.m_sprint ? "yes" : "no" );
		DrawTextLine( "WASD=move Space=jump Shift=sprint T=camera V=debug" );
	}

	void Render() override
	{
		Sample::Render();
		DrawAxes( { { 0.0f, 0.0f, 0.02f }, b3Quat_identity }, 2.0f );
	}

	bool DrawControls() override
	{
		bool thirdPerson = m_camera->m_thirdPerson;
		if ( ImGui::Checkbox( "Third Person (T)", &thirdPerson ) )
		{
			ToggleThirdPerson();
		}

		ImGui::Checkbox( "Debug (V)", &m_showDebug );

		ImGui::Separator();
		ImGui::Text( "Ground: %s", m_character.m_onGround ? "YES" : "NO" );

		b3Vec3 vel = b3Body_GetLinearVelocity( m_character.m_bodyId );
		float hSpeed = sqrtf( vel.x * vel.x + vel.z * vel.z );
		ImGui::Text( "Speed: %.2f m/s", hSpeed );
		ImGui::Text( "Vertical: %.2f m/s", vel.y );

		b3Pos mc = m_character.m_massCenterWorld;
		b3Pos pos = b3Body_GetPosition( m_character.m_bodyId );
		ImGui::Text( "Mass center offset: %.2f", mc.y - pos.y );

		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new RigidBodyCharacter( context );
	}

	RigidbodyCharacter m_character;
	b3MeshData* m_levelMesh;
	b3MeshData* m_stairs;
	b3MeshData* m_building;
	b3MeshData* m_voxel01;
	b3MeshData* m_voxel02;
	b3HeightFieldData* m_heightField;
	bool m_showDebug;
};

static int sampleRBCharacter =
	RegisterSample( "Character", "Rigid Body", RigidBodyCharacter::Create );
