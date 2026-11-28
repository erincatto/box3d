// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"
#include "overflow_color.h"
#include "sample.h"

#include "box3d/box3d.h"
#include "box3d/constants.h"

#include <imgui.h>
#include <stdlib.h>

// Pyramid with heavy box on top
class HighMassRatio1 : public Sample
{
public:
	explicit HighMassRatio1( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 30.0f, 15.0f, 70.0f, b3Pos_zero );
		}

		AddGroundBox( 50.0f );

		float extent = 1.0f;

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			b3BoxHull box = b3MakeBoxHull( extent, extent, extent );
			b3ShapeDef shapeDef = b3DefaultShapeDef();

			for ( int j = 0; j < 3; ++j )
			{
				int count = 10;
				float offset = -20.0f * extent + 2.0f * ( count + 1.0f ) * extent * j;
				float y = extent;
				while ( count > 0 )
				{
					for ( int i = 0; i < count; ++i )
					{
						float coeff = i - 0.5f * count;

						float yy = count == 1 ? y + 2.0f : y;
						bodyDef.position = { 2.0f * coeff * extent + offset, yy, 0.0f };
						b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

						shapeDef.density = count == 1 ? ( j + 1.0f ) * 100.0f : 1.0f;
						b3CreateHullShape( bodyId, &shapeDef, &box.base );
					}

					--count;
					y += 2.0f * extent;
				}
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new HighMassRatio1( context );
	}
};

static int sampleHighMassRatio1 = RegisterSample( "Robustness", "HighMassRatio1", HighMassRatio1::Create );

// A pyramid of 5cm boxes. Stacking tiny objects is challenging for physics engines due to rotational effects.
// This is also challenging for Box3D because of the AABB margin and linear slop are close to the shape size. This
// leads to many collision pairs and some shape overlap.
class TinyPyramid : public Sample
{
public:
	explicit TinyPyramid( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( -30.0f, 20.0f, 10.0f, { 0.0f, 0.5f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		{
			m_extent = 0.025f;
			int baseCount = 30;

			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;

			b3ShapeDef shapeDef = b3DefaultShapeDef();

			b3BoxHull box = b3MakeBoxHull( m_extent, m_extent, m_extent );

			for ( int i = 0; i < baseCount; ++i )
			{
				float y = ( 2.0f * i + 1.0f ) * m_extent;

				for ( int j = i; j < baseCount; ++j )
				{
					float x = ( i + 1.0f ) * m_extent + 2.0f * ( j - i ) * m_extent - baseCount * m_extent;
					bodyDef.position = { x, y, 0.0f };

					b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );
					b3CreateHullShape( bodyId, &shapeDef, &box.base );
				}
			}
		}
	}

	void Step() override
	{
		DrawTextLine( "%.1fcm boxes", 200.0f * m_extent );
		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new TinyPyramid( context );
	}

	float m_extent;
};

static int sampleTinyPyramid = RegisterSample( "Robustness", "Tiny Pyramid", TinyPyramid::Create );

class OverlapRecovery : public Sample
{
public:
	explicit OverlapRecovery( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 20.0f, 15.0f, b3Pos_zero );
		}

		m_bodyIds = nullptr;
		m_bodyCount = 0;
		m_baseCount = 4;
		m_overlap = 0.25f;
		m_extent = 0.5f;
		m_speed = 3.0f;
		m_hertz = 30.0f;
		m_dampingRatio = 10.0f;

		AddGroundBox( 20.0f );

		CreateScene();
	}

	~OverlapRecovery() override
	{
		free( m_bodyIds );
	}

	void CreateScene()
	{
		for ( int i = 0; i < m_bodyCount; ++i )
		{
			b3DestroyBody( m_bodyIds[i] );
		}

		b3World_SetContactTuning( m_worldId, m_hertz, m_dampingRatio, m_speed );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;

		b3BoxHull box = b3MakeBoxHull( m_extent, m_extent, m_extent );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;

		m_bodyCount = m_baseCount * ( m_baseCount + 1 ) / 2;
		m_bodyIds = (b3BodyId*)realloc( m_bodyIds, m_bodyCount * sizeof( b3BodyId ) );

		int bodyIndex = 0;
		float fraction = 1.0f - m_overlap;
		float y = m_extent;
		for ( int i = 0; i < m_baseCount; ++i )
		{
			float x = fraction * m_extent * ( i - m_baseCount );
			for ( int j = i; j < m_baseCount; ++j )
			{
				bodyDef.position = { x, y };
				b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

				b3CreateHullShape( bodyId, &shapeDef, &box.base );

				m_bodyIds[bodyIndex++] = bodyId;

				x += 2.0f * fraction * m_extent;
			}

			y += 2.0f * fraction * m_extent;
		}

		assert( bodyIndex == m_bodyCount );
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );

		bool changed = false;
		changed = changed || ImGui::SliderFloat( "Extent", &m_extent, 0.1f, 1.0f, "%.1f" );
		changed = changed || ImGui::SliderInt( "Base Count", &m_baseCount, 1, 10 );
		changed = changed || ImGui::SliderFloat( "Overlap", &m_overlap, 0.0f, 1.0f, "%.2f" );
		changed = changed || ImGui::SliderFloat( "Speed", &m_speed, 0.0f, 10.0f, "%.1f" );
		changed = changed || ImGui::SliderFloat( "Hertz", &m_hertz, 0.0f, 240.0f, "%.f" );
		changed = changed || ImGui::SliderFloat( "Damping Ratio", &m_dampingRatio, 0.0f, 20.0f, "%.1f" );
		changed = changed || ImGui::Button( "Reset Scene" );

		if ( changed )
		{
			CreateScene();
		}

		ImGui::PopItemWidth();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new OverlapRecovery( context );
	}

	b3BodyId* m_bodyIds;
	int m_bodyCount;
	int m_baseCount;
	float m_overlap;
	float m_extent;
	float m_speed;
	float m_hertz;
	float m_dampingRatio;
};

static int sampleOverlapRecovery = RegisterSample( "Robustness", "Overlap Recovery", OverlapRecovery::Create );

// This forces a constraint graph color overflow
class OverflowColorPile : public Sample
{
public:
	explicit OverflowColorPile( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 30.0f, 35.0f, 15.0f, b3Pos_zero );
		}

		m_data = CreateOverflowColorPile( m_worldId );

		SetGroundShape( m_data.groundShapeId );
	}

	void Step() override
	{
		Sample::Step();

		b3Counters counters = b3World_GetCounters( m_worldId );
		int overflowContacts = counters.colorCounts[B3_GRAPH_COLOR_COUNT - 1];

		DrawTextLine( "neighbors = %d", m_data.neighborCount );
		DrawTextLine( "overflow contacts = %d", overflowContacts );
		DrawTextLine( "total contacts = %d", counters.contactCount );
	}

	static Sample* Create( SampleContext* context )
	{
		return new OverflowColorPile( context );
	}

	OverflowColorPileData m_data;
};

static int sampleOverflowColorPile = RegisterSample( "Robustness", "Overflow Color Pile", OverflowColorPile::Create );

// Motorized hinges test scene from APE, following HingeJointMotors in PEEL. Zero gravity. Each box is 50%
// longer than the previous and the boxes are joined edge to edge with all hinge axes along x.
// This sample shows how to tune Box3D to get stiffer joints.
class HingeJointMotors : public Sample
{
public:
	enum
	{
		e_maxCount = 10
	};

	explicit HingeJointMotors( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 22.0f, 31.0f, { 4.5f, 1.0f, 13.0f } );

			// Using 16 substeps allows a joint stiffness of 240Hz.
			m_context->subStepCount = 16;
		}

		b3World_SetGravity( m_worldId, b3Vec3_zero );

		m_count = 5;
		m_motorSpeed = 1.0f;
		m_motorTorque = 1000000.0f;

		for ( int i = 0; i < e_maxCount; ++i )
		{
			m_bodyIds[i] = b3_nullBodyId;
			m_jointIds[i] = b3_nullJointId;
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.0f, 0.0f };
			m_groundId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3BoxHull box = b3MakeBoxHull( 1.0f, 1.0f, 1.0f );
			b3CreateHullShape( m_groundId, &shapeDef, &box.base );
		}

		CreateChain();
	}

	void CreateChain()
	{
		for ( int i = 0; i < e_maxCount; ++i )
		{
			if ( b3Body_IsValid( m_bodyIds[i] ) )
			{
				b3DestroyBody( m_bodyIds[i] );
				m_bodyIds[i] = b3_nullBodyId;
			}
			m_jointIds[i] = b3_nullJointId;
		}

		b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisZ, b3Vec3_axisX );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;

		b3ShapeDef shapeDef = b3DefaultShapeDef();

		float ex = 1.0f;
		float ey = 1.0f;
		float ez = 1.0f;
		float x = 0.0f;
		float y = 1.0f;
		float z = 0.0f;

		b3BodyId prevId = m_groundId;

		for ( int i = 0; i < m_count; ++i )
		{
			x += 2.0f * ex;
			z += ez;

			b3Vec3 anchorA = { ex, 0.0f, ez };

			ez *= 1.5f;
			z += ez;

			bodyDef.position = { x, y, z };
			m_bodyIds[i] = b3CreateBody( m_worldId, &bodyDef );

			// PEEL assigns mass i + 1
			shapeDef.density = 100.0f * ( i + 1.0f ) / ( 8.0f * ex * ey * ez );
			b3BoxHull box = b3MakeBoxHull( ex, ey, ez );
			b3CreateHullShape( m_bodyIds[i], &shapeDef, &box.base );

			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = prevId;
			jointDef.base.bodyIdB = m_bodyIds[i];
			jointDef.base.localFrameA.p = anchorA;
			jointDef.base.localFrameA.q = axisQuat;
			jointDef.base.localFrameB.p = { -ex, 0.0f, -ez };
			jointDef.base.localFrameB.q = axisQuat;
			jointDef.base.drawScale = 2.0f;

			// Make it stiffer. Internally this is clamped to maintain stability. By using 16 sub-steps at 60Hz this
			// is not clamped. The clamping rule is:
			// final_hz = min(hz, 0.25 * subStepCount / timeStep)
			//          = min(240, 0.25 * 16 / (1/60))
			//          = min(240, 240)
			//          = 240
			jointDef.base.constraintHertz = 240.0f;

			jointDef.enableMotor = true;
			jointDef.maxMotorTorque = m_motorTorque;
			jointDef.motorSpeed = m_motorSpeed;
			m_jointIds[i] = b3CreateRevoluteJoint( m_worldId, &jointDef );

			prevId = m_bodyIds[i];
		}
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 8.0f * ImGui::GetFontSize() );

		if ( ImGui::SliderInt( "Count", &m_count, 1, e_maxCount ) )
		{
			CreateChain();
		}

		bool changed = false;
		changed = ImGui::SliderFloat( "Speed", &m_motorSpeed, -5.0f, 5.0f, "%.1f" ) || changed;
		changed = ImGui::SliderFloat( "Torque", &m_motorTorque, 0.0f, 10000000.0f, "%.0f" ) || changed;

		if ( changed )
		{
			for ( int i = 0; i < m_count; ++i )
			{
				b3RevoluteJoint_SetMotorSpeed( m_jointIds[i], m_motorSpeed );
				b3RevoluteJoint_SetMaxMotorTorque( m_jointIds[i], m_motorTorque );
				b3Joint_WakeBodies( m_jointIds[i] );
			}
		}

		if ( ImGui::Button( "Reset" ) )
		{
			CreateChain();
		}

		ImGui::PopItemWidth();
		return true;
	}

	void Step() override
	{
		Sample::Step();

		for ( int i = 0; i < m_count; ++i )
		{
			b3Vec3 w = b3Body_GetAngularVelocity( m_bodyIds[i] );
			DrawTextLine( "w%d = (%.2f, %.2f, %.2f)", i, w.x, w.y, w.z );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new HingeJointMotors( context );
	}

	b3BodyId m_groundId;
	b3BodyId m_bodyIds[e_maxCount];
	b3JointId m_jointIds[e_maxCount];
	int m_count;
	float m_motorSpeed;
	float m_motorTorque;
};

static int sampleHingeJointMotors = RegisterSample( "Robustness", "Hinge Joint Motors", HingeJointMotors::Create );

// Bricard linkage: six bars in a closed loop joined by six hinges. Mobility counting gives zero degrees of
// freedom, yet the loop moves with one, so the joint constraints are redundant. This is the orthogonal Bricard
// built on a cube: the bars run along a skew hexagon of cube edges and each hinge axis is perpendicular to
// both of its bars. One bar is static.
class BricardLinkage : public Sample
{
public:
	explicit BricardLinkage( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 35.0f, 25.0f, 12.0f, { 0.0f, 3.0f, 0.0f } );
			m_context->subStepCount = 16;
		}

		AddGroundBox( 20.0f );

		float a = 2.0f;
		float h = 0.1f;
		b3Vec3 origin = { -0.5f * a, 4.0f, -0.5f * a };

		b3Vec3 vertices[6] = {
			{ 0.0f, 0.0f, 0.0f }, { a, 0.0f, 0.0f }, { a, a, 0.0f }, { a, a, a }, { 0.0f, a, a }, { 0.0f, 0.0f, a },
		};

		b3Vec3 axes[6] = {
			b3Vec3_axisY, b3Vec3_axisZ, b3Vec3_axisX, b3Vec3_axisY, b3Vec3_axisZ, b3Vec3_axisX,
		};

		b3BodyDef bodyDef = b3DefaultBodyDef();
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.filter.groupIndex = -1;

		b3Vec3 centers[6];
		for ( int i = 0; i < 6; ++i )
		{
			b3Vec3 p1 = vertices[i];
			b3Vec3 p2 = vertices[( i + 1 ) % 6];
			centers[i] = b3MulSV( 0.5f, b3Add( p1, p2 ) );

			b3Vec3 d = b3Sub( p2, p1 );
			b3Vec3 extents = {
				d.x != 0.0f ? 0.5f * a + h : h,
				d.y != 0.0f ? 0.5f * a + h : h,
				d.z != 0.0f ? 0.5f * a + h : h,
			};

			bodyDef.type = i == 0 ? b3_staticBody : b3_dynamicBody;
			b3Vec3 c = b3Add( origin, centers[i] );
			bodyDef.position = { c.x, c.y, c.z };
			m_bodyIds[i] = b3CreateBody( m_worldId, &bodyDef );

			b3BoxHull box = b3MakeBoxHull( extents.x, extents.y, extents.z );
			b3CreateHullShape( m_bodyIds[i], &shapeDef, &box.base );
		}

		// Hinge i sits at vertex i between the bar ending there and the bar starting there
		for ( int i = 0; i < 6; ++i )
		{
			int prev = ( i + 5 ) % 6;
			b3Quat q = b3ComputeQuatBetweenUnitVectors( b3Vec3_axisZ, axes[i] );

			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = m_bodyIds[prev];
			jointDef.base.bodyIdB = m_bodyIds[i];
			jointDef.base.localFrameA.p = b3Sub( vertices[i], centers[prev] );
			jointDef.base.localFrameA.q = q;
			jointDef.base.localFrameB.p = b3Sub( vertices[i], centers[i] );
			jointDef.base.localFrameB.q = q;
			jointDef.base.drawScale = 0.5f;
			jointDef.base.constraintHertz = 240.0f;
			jointDef.enableMotor = false;
			jointDef.maxMotorTorque = 1000.0f;
			m_jointIds[i] = b3CreateRevoluteJoint( m_worldId, &jointDef );
		}
	}

	void Step() override
	{
		Sample::Step();

		float linear = 0.0f;
		float angular = 0.0f;
		for ( int i = 0; i < 6; ++i )
		{
			linear = b3MaxFloat( linear, b3Joint_GetLinearSeparation( m_jointIds[i] ) );
			angular = b3MaxFloat( angular, b3Joint_GetAngularSeparation( m_jointIds[i] ) );
		}

		DrawTextLine( "driven angle = %.1f deg", B3_RAD_TO_DEG * b3RevoluteJoint_GetAngle( m_jointIds[1] ) );
		DrawTextLine( "max separation: linear = %.4f, angular = %.4f", linear, angular );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BricardLinkage( context );
	}

	b3BodyId m_bodyIds[6];
	b3JointId m_jointIds[6];
};

static int sampleBricardLinkage = RegisterSample( "Robustness", "Bricard Linkage", BricardLinkage::Create );
