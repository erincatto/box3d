// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "human.h"
#include "imgui.h"
#include "sample.h"
#include "utils.h"

#include "box3d/box3d.h"

class RagdollOnBox : public Sample
{
public:
	explicit RagdollOnBox( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 6.0f, b3Pos_zero );
		}

		AddGroundBox( 20.0f );

		m_jointFrictionTorque = 5.0f;
		m_jointHertz = 1.0f;
		m_jointDampingRatio = 0.7f;

		m_human = {};

		Spawn();
	}

	void Spawn()
	{
		CreateHuman( &m_human, m_worldId, { 0.0f, 2.0f, 0.0f }, m_jointFrictionTorque, m_jointHertz, m_jointDampingRatio, 1,
					 nullptr, false );
		// Human_ApplyRandomAngularImpulse( &m_human, 10.0f );
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );

		if ( ImGui::SliderFloat( "Joint Friction", &m_jointFrictionTorque, 0.0f, 20.0f, "%3.0f" ) )
		{
			Human_SetJointFrictionTorque( &m_human, m_jointFrictionTorque );
		}

		if ( ImGui::SliderFloat( "Hertz", &m_jointHertz, 0.0f, 20.0f, "%3.1f" ) )
		{
			Human_SetJointSpringHertz( &m_human, m_jointHertz );
		}

		if ( ImGui::SliderFloat( "Damping", &m_jointDampingRatio, 0.0f, 4.0f, "%3.1f" ) )
		{
			Human_SetJointDampingRatio( &m_human, m_jointDampingRatio );
		}

		if ( ImGui::Button( "Respawn" ) )
		{
			DestroyHuman( &m_human );
			Spawn();
		}
		ImGui::PopItemWidth();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollOnBox( context );
	}

	Human m_human;
	float m_jointFrictionTorque;
	float m_jointHertz;
	float m_jointDampingRatio;
};

static int sampleRagdollOnBox = RegisterSample( "Ragdoll", "Box", RagdollOnBox::Create );

class RagdollOnMesh : public Sample
{
public:
	explicit RagdollOnMesh( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 6.0f, b3Pos_zero );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			m_groundId = b3CreateBody( m_worldId, &bodyDef );

			b3ShapeDef shapeDef = b3DefaultShapeDef();
			m_groundMesh = b3CreateGridMesh( 20, 20, 2.0f, 2, true );
			b3CreateMeshShape( m_groundId, &shapeDef, m_groundMesh, b3Vec3_one );
		}

		{
			b3Transform transform;
			transform.p = { 0.0f, 5.0f, -20.0f };
			transform.q = b3Quat_identity;
			b3BoxHull wallBox = b3MakeTransformedBoxHull( 20.0f, 5.0f, 0.1f, transform );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			b3Transform transform;
			transform.p = { 0.0f, 5.0f, 20.0f };
			transform.q = b3Quat_identity;
			b3BoxHull wallBox = b3MakeTransformedBoxHull( 20.0f, 5.0f, 0.1f, transform );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			b3Transform transform;
			transform.p = { -20.0f, 5.0f, 0.0f };
			transform.q = b3Quat_identity;
			b3BoxHull wallBox = b3MakeTransformedBoxHull( 0.1f, 5.0f, 20.0f, transform );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			b3Transform transform;
			transform.p = { 20.0f, 5.0f, 0.0f };
			transform.q = b3Quat_identity;
			b3BoxHull wallBox = b3MakeTransformedBoxHull( 0.1f, 5.0f, 20.0f, transform );
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		m_jointFrictionTorque = 5.0f;
		m_jointHertz = 2.0f;
		m_jointDampingRatio = 0.7f;

		m_human = {};

		Spawn();
	}

	~RagdollOnMesh() override
	{
		b3DestroyMesh( m_groundMesh );
	}

	void Spawn()
	{
		CreateHuman( &m_human, m_worldId, { 0.0f, 1.0f, 0.0f }, m_jointFrictionTorque, m_jointHertz, m_jointDampingRatio, 1,
					 nullptr, false );
		// Human_AlignSpring( &m_human, m_worldId, m_groundId, 25.0f, 1.0f );
		//  Human_ApplyRandomAngularImpulse( &m_human, 10.0f );
		// b3Body_SetType( m_human.bones[bone_thigh_l].bodyId, b3_kinematicBody );
		// b3Body_SetType( m_human.bones[bone_thigh_r].bodyId, b3_kinematicBody );
		// b3Body_SetType( m_human.bones[bone_pelvis].bodyId, b3_kinematicBody );
		// Human_CreateMotorAnchors( &m_human, m_worldId );
		Human_CreateParallelAnchors( &m_human, m_worldId );
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );

		if ( ImGui::SliderFloat( "Joint Friction", &m_jointFrictionTorque, 0.0f, 20.0f, "%3.0f" ) )
		{
			Human_SetJointFrictionTorque( &m_human, m_jointFrictionTorque );
		}

		if ( ImGui::SliderFloat( "Hertz", &m_jointHertz, 0.0f, 20.0f, "%3.1f" ) )
		{
			Human_SetJointSpringHertz( &m_human, m_jointHertz );
		}

		if ( ImGui::SliderFloat( "Damping", &m_jointDampingRatio, 0.0f, 4.0f, "%3.1f" ) )
		{
			Human_SetJointDampingRatio( &m_human, m_jointDampingRatio );
		}

		if ( ImGui::Button( "Respawn" ) )
		{
			DestroyHuman( &m_human );
			Spawn();
		}
		ImGui::PopItemWidth();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollOnMesh( context );
	}

	b3MeshData* m_groundMesh;
	b3BodyId m_groundId;
	Human m_human;
	float m_jointFrictionTorque;
	float m_jointHertz;
	float m_jointDampingRatio;
};

static int sampleRagdollMesh = RegisterSample( "Ragdoll", "Mesh", RagdollOnMesh::Create );

class RagdollPile : public Sample
{
public:
	explicit RagdollPile( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 180.0f, 30.0f, 20.0f, b3Pos_zero );
		}

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = { 0.0f, -1.0f, 0.0f };
		b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		m_groundMesh = b3CreateGridMesh( 20, 20, 1.0f, 1, true );
		b3CreateMeshShape( groundId, &shapeDef, m_groundMesh, b3Vec3_one );

		g_randomSeed = 42;
		float a = 0.1f * m_count;
		b3Vec3 lower = { -a, -a, -a };
		b3Vec3 upper = { a, a, a };
		for ( int i = 0; i < m_count; ++i )
		{
			b3Vec3 offset = RandomVec3( lower, upper );
			b3Pos position = { offset.x, 2.0f, offset.z };
			float torque = 10.0f;
			float hertz = 0.5f;
			float damping = 0.7f;
			int groupIndex = i;
			void* userData = nullptr;
			bool colorize = false;
			CreateHuman( m_humans + i, m_worldId, position, torque, hertz, damping, groupIndex, userData, colorize );
		}
	}

	~RagdollPile() override
	{
		b3DestroyMesh( m_groundMesh );
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollPile( context );
	}

	static constexpr int m_count = m_isDebug ? 8 : 20;
	b3MeshData* m_groundMesh;
	Human m_humans[m_count] = {};
};

static int sampleRagdollPile = RegisterSample( "Ragdoll", "Pile", RagdollPile::Create );

class RagdollBuoyancy : public Sample
{
public:
	explicit RagdollBuoyancy( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 20.0f, 30.0f, 26.0f, { 0.0f, 2.0f, 0.0f } );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );
			b3ShapeDef shapeDef = b3DefaultShapeDef();

			float thickness = 0.25f;
			float outer = m_halfWidth + thickness;
			float halfHeight = 0.5f * m_height;

			b3BoxHull floor = b3MakeOffsetBoxHull( outer, thickness, outer, { 0.0f, -thickness, 0.0f } );
			b3ShapeId floorId = b3CreateHullShape( groundId, &shapeDef, &floor.base );
			SetGroundShape( floorId );

			b3BoxHull wall = b3MakeOffsetBoxHull( thickness, halfHeight, outer, { outer, halfHeight, 0.0f } );
			b3CreateHullShape( groundId, &shapeDef, &wall.base );
			wall = b3MakeOffsetBoxHull( thickness, halfHeight, outer, { -outer, halfHeight, 0.0f } );
			b3CreateHullShape( groundId, &shapeDef, &wall.base );
			wall = b3MakeOffsetBoxHull( outer, halfHeight, thickness, { 0.0f, halfHeight, outer } );
			b3CreateHullShape( groundId, &shapeDef, &wall.base );
			wall = b3MakeOffsetBoxHull( outer, halfHeight, thickness, { 0.0f, halfHeight, -outer } );
			b3CreateHullShape( groundId, &shapeDef, &wall.base );
		}

		// Human tissue is close to the density of water
		m_waterLevel = 3.0f;
		m_waterDensity = 1200.0f;
		m_current = 0.0f;
		m_linearDrag = 4.0f;
		m_angularDrag = 4.0f;
		m_spin = 10.0f;
		m_wake = true;

		Spawn();
	}

	void Spawn()
	{
		float spacing = 2.0f * m_halfWidth / m_gridSize;
		float start = -m_halfWidth + 0.5f * spacing;
		float jitter = 0.25f * spacing;

		for ( int i = 0; i < m_gridSize; ++i )
		{
			for ( int j = 0; j < m_gridSize; ++j )
			{
				int index = m_gridSize * i + j;
				b3Pos position = {
					start + spacing * i + RandomFloatRange( -jitter, jitter ),
					m_waterLevel + RandomFloatRange( 1.0f, 4.0f ),
					start + spacing * j + RandomFloatRange( -jitter, jitter ),
				};

				float frictionTorque = 5.0f;
				float hertz = 1.0f;
				float dampingRatio = 0.7f;
				int groupIndex = index + 1;
				CreateHuman( m_humans + index, m_worldId, position, frictionTorque, hertz, dampingRatio, groupIndex, nullptr,
							 false );
				Human_ApplyRandomAngularImpulse( m_humans + index, m_spin );
			}
		}

		m_wake = true;
	}

	void Despawn()
	{
		for ( int i = 0; i < m_count; ++i )
		{
			DestroyHuman( m_humans + i );
		}
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 8.0f * ImGui::GetFontSize() );

		// Calm water lets ragdolls sleep, so changing the water wakes them
		if ( ImGui::SliderFloat( "Level", &m_waterLevel, 0.0f, 0.75f * m_height, "%.1f" ) )
		{
			m_wake = true;
		}

		if ( ImGui::SliderFloat( "Density", &m_waterDensity, 0.0f, 2000.0f, "%.0f" ) )
		{
			m_wake = true;
		}

		if ( ImGui::SliderFloat( "Current", &m_current, -5.0f, 5.0f, "%.1f" ) )
		{
			m_wake = true;
		}

		ImGui::SliderFloat( "Linear Drag", &m_linearDrag, 0.0f, 5.0f, "%.2f" );
		ImGui::SliderFloat( "Angular Drag", &m_angularDrag, 0.0f, 5.0f, "%.2f" );
		ImGui::SliderFloat( "Spin", &m_spin, 0.0f, 50.0f, "%.0f" );

		if ( ImGui::Button( "Respawn" ) )
		{
			Despawn();
			Spawn();
		}

		ImGui::PopItemWidth();
		return true;
	}

	void Step() override
	{
		if ( m_context->pause == false || m_context->singleStep > 0 )
		{
			b3Pos waterPosition = { 0.0f, m_waterLevel, 0.0f };
			b3Vec3 current = { m_current, 0.0f, 0.0f };

			for ( int i = 0; i < m_count; ++i )
			{
				for ( int j = 0; j < bone_count; ++j )
				{
					b3ShapeId shapeIds[4];
					int count = b3Body_GetShapes( m_humans[i].bones[j].bodyId, shapeIds, 4 );
					for ( int k = 0; k < count; ++k )
					{
						b3Shape_ApplyBuoyancy( shapeIds[k], b3Vec3_axisY, waterPosition, m_waterDensity, current,
											   m_linearDrag, m_angularDrag, m_wake );
					}
				}
			}

			m_wake = false;
		}

		Sample::Step();
	}

	void Render() override
	{
		Sample::Render();

		b3Pos center = { 0.0f, m_waterLevel, 0.0f };
		DrawGrid( center, b3Vec3_axisY, m_halfWidth, 20, MakeColorAlpha( b3_colorDodgerBlue, 0.6f ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollBuoyancy( context );
	}

	static constexpr int m_gridSize = m_isDebug ? 3 : 6;
	static constexpr int m_count = m_gridSize * m_gridSize;
	static constexpr float m_halfWidth = 12.0f;
	static constexpr float m_height = 4.0f;

	Human m_humans[m_count] = {};
	float m_waterLevel;
	float m_waterDensity;
	float m_current;
	float m_linearDrag;
	float m_angularDrag;
	float m_spin;
	bool m_wake;
};

static int sampleRagdollBuoyancy = RegisterSample( "Ragdoll", "Buoyancy", RagdollBuoyancy::Create );

class RagdollIncline : public Sample
{
public:
	explicit RagdollIncline( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( -20.0f, 30.0f, 25.0f, b3Pos_zero );
		}

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		m_groundMesh = b3CreateGridMesh( 4, 4, 2.0f, 1, true );

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { -10.0f, 2.0f, 0.0f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, -0.2f * B3_PI );
			b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );
			b3CreateMeshShape( groundId, &shapeDef, m_groundMesh, b3Vec3_one );
		}

		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.position = { 0.0f, 0.0f, 0.0f };
			b3BodyId groundId = b3CreateBody( m_worldId, &bodyDef );
			b3Vec3 scale = { 4.0f, 4.0f, 4.0f };
			b3CreateMeshShape( groundId, &shapeDef, m_groundMesh, scale );
		}

		m_human = {};
		b3Pos position = { -12.0f, 6.0f, 0.0f };
		float torque = 10.0f;
		float hertz = 2.0f;
		float damping = 0.7f;
		int groupIndex = 1;
		void* userData = nullptr;
		bool colorize = false;
		CreateHuman( &m_human, m_worldId, position, torque, hertz, damping, groupIndex, userData, colorize );
		m_time = 0.0f;
		m_motorized = true;
	}

	~RagdollIncline() override
	{
		b3DestroyMesh( m_groundMesh );
	}

	void Step() override
	{
		if ( m_time > 2.0f && m_motorized == true )
		{
			Human_SetJointFrictionTorque( &m_human, 0.5f );
			Human_SetJointSpringHertz( &m_human, 0.5f );
			m_motorized = false;
		}

		m_time += m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollIncline( context );
	}

	b3MeshData* m_groundMesh;
	Human m_human;
	float m_time;
	bool m_motorized;
};

static int sampleRagdollIncline = RegisterSample( "Ragdoll", "Incline", RagdollIncline::Create );

#if 0
class RagdollPose : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new RagdollPose( context );
	}

	explicit RagdollPose( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 6.0f, b3Vec3_zero );
		}

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = { 0.0f, 0.0f, 0.0f };
		// bodyDef.rotation = b3Rotation(B3_VEC3_AXIS_Y, 0.25f * B3_PI);
		b3BodyId groundId = m_worldId->CreateBody( &bodyDef );
		m_ground = b3CreateGrid( 4, 2.0f, 0.0f );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		groundId->AddMesh( &shapeDef, m_ground );

		b3HullData* Hull = b3CreateOffsetBox( { { -3.0f, 0.5f, 0.0f }, b3Quat_identity }, { 0.25f, 0.5f, 3.0f } );
		groundId->AddHull( &shapeDef, Hull );
		b3DestroyHull( Hull );

		m_motorized = false;
		m_motorHertz = 1.0f;
		m_human.Spawn( m_worldId, { 0.0f, 0.1f, 0.0f }, m_motorHertz, m_motorized );

		m_poseControl = true;
		m_poseHertz = 2.0f;
		m_human.EnablePoseControl( m_worldId, m_poseHertz, m_poseControl );

		m_time = 0.0f;

		{
			b3HullData* Cylinder = b3CreateCylinder( 0.5f, 0.5f, 0.0f, 16 );
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { 3.0f, 0.5f, 0.0f };
			bodyDef.rotation = b3MakeQuatFromAxisAngle( B3_VEC3_AXIS_Z, 0.5f * B3_PI );
			b3BodyId Body = m_worldId->CreateBody( &bodyDef );
			Body->AddHull( &shapeDef, Cylinder );
			b3DestroyHull( Cylinder );
		}

		m_angle = 0.0f;
		m_angularVelocity = 0.0f;
	}

	~RagdollPose() override
	{
		b3DestroyMesh( m_ground );
	}

	void OnRenderUI( GLFWwindow* ) override
	{
		ImGui::SetNextWindowPos( ImVec2( 10.0f, 600.0f ) );
		ImGui::SetNextWindowSize( ImVec2( 260.0f, 160.0f ) );
		ImGui::Begin( "Pose", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize );

		if ( ImGui::Checkbox( "motors", &m_motorized ) )
		{
			m_human.EnableMotors( m_motorized );
			m_human.AdjustMotors( m_motorHertz );
		}

		if ( ImGui::SliderFloat( "motor hertz", &m_motorHertz, 0.01f, 20.0f, "%.2f" ) )
		{
			m_human.AdjustMotors( m_motorHertz );
		}

		if ( ImGui::Checkbox( "pose", &m_poseControl ) )
		{
			m_human.EnablePoseControl( m_worldId, m_poseHertz, m_poseControl );
		}

		if ( ImGui::SliderFloat( "pose hertz", &m_poseHertz, 0.01f, 8.0f, "%.2f" ) )
		{
			m_human.AdjustPoseControl( m_poseHertz );
		}

		ImGui::SliderFloat( "omega", &m_angularVelocity, 0.0f, 8.0f, "%.1f" );

		ImGui::End();
	}

	void OnUpdate() override
	{
		float timeStep = 1.0f / m_context->Settings.Frequency;
		m_time += timeStep;

		if ( m_poseControl )
		{
			b3Transform transform = m_human.m_rootBody->GetTransform();
			transform.p.x = 4.0f * sinf( 0.5f * m_time );
			transform.p.y = 0.5f * ( cosf( 1.0f * m_time + B3_PI ) + 1.0f );
			m_angle += m_angularVelocity * timeStep;
			transform.q = b3MakeQuatFromAxisAngle( B3_VEC3_AXIS_Y, m_angle );
			m_human.DriveBase( transform, timeStep );
		}

		// transform = mHuman.m_bones[0].poseJoint->GetRelativeTransform();
		// transform.Translation.Y = 0.5f * ( cosf( 1.0f * mTime + B3_PI ) + 1.0f );
		// mHuman.m_bones[0].poseJoint->SetRelativeTransform( transform );

		Sample::OnUpdate();
	}

	b3MeshData* m_ground;
	Human m_human;
	float m_time;
	float m_motorHertz;
	float m_poseHertz;
	float m_angle;
	float m_angularVelocity;
	bool m_motorized;
	bool m_poseControl;
};

static int sampleRagodllPose = RegisterSample( "Ragdoll", "Pose", RagdollPose::Create );
#endif
