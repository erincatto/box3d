// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( _MSC_VER ) && !defined( _CRT_SECURE_NO_WARNINGS )
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "physics_world.h"
#include "recording.h"
#include "scheduler.h"
#include "simd.h"
#include "test_macros.h"
#include "wagon.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static const char* s_recPath = "recording_allops_test.b3rec";

// Sphere round-trip: record/step/stop, then replay and validate.
static int SphereRoundTrip( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_StartRecording( worldId, rec );

	// Set a non-default gravity so the setter op appears in the stream.
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	// Static ground
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );

	b3BoxHull groundBox = b3MakeBoxHull( 50.0f, 1.0f, 50.0f );
	b3ShapeDef groundShapeDef = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );

	// Dynamic body with a sphere shape
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 0.0f, 5.0f, 0.0f };
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3Sphere sphere;
	sphere.center = (b3Vec3){ 0.0f, 0.0f, 0.0f };
	sphere.radius = 0.5f;
	b3ShapeDef sphereDef = b3DefaultShapeDef();
	sphereDef.density = 1.0f;
	b3CreateSphereShape( bodyId, &sphereDef, &sphere );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	for ( int i = 0; i < 30; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );

	b3DestroyRecording( rec );
	return 0;
}

// Hull dedup: three bodies sharing the same hull should produce one registry entry.
static int HullDedup( void )
{
	// Build a small convex hull
	b3Vec3 pts[8] = {
		{ -1.0f, -1.0f, -1.0f }, { 1.0f, -1.0f, -1.0f }, { 1.0f, 1.0f, -1.0f },
		{ -1.0f, 1.0f, -1.0f },	 { -1.0f, -1.0f, 1.0f }, { 1.0f, -1.0f, 1.0f },
		{ 1.0f, 1.0f, 1.0f },	 { -1.0f, 1.0f, 1.0f },
	};
	b3HullData* hull = b3CreateHull( pts, 8, 8 );
	ENSURE( hull != NULL );

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_StartRecording( worldId, rec );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;

	for ( int i = 0; i < 3; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ (float)( i * 3 ), 5.0f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateHullShape( bodyId, &shapeDef, hull );
	}

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 5; ++i )
	{
		b3World_Step( worldId, timeStep, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	b3DestroyHull( hull );

	// Validate the replay
	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );

	// Confirm the registry was deduped to 1 hull entry.
	// Parse registryOffset from the header and count entries.
	const uint8_t* bytes = b3Recording_GetData( rec );
	int sz = b3Recording_GetSize( rec );
	ENSURE( sz >= 48 );

	uint64_t regOff = 0;
	memcpy( &regOff, bytes + 32, 8 ); // registryOffset at offset 32 in b3RecHeader
	ENSURE( regOff != 0 && (int)regOff + 4 <= sz );

	// entryCount is a little-endian u32 at the start of the registry block
	const uint8_t* rp = bytes + (int)regOff;
	uint32_t entryCount = (uint32_t)rp[0] | ( (uint32_t)rp[1] << 8 ) | ( (uint32_t)rp[2] << 16 ) |
						  ( (uint32_t)rp[3] << 24 );
	ENSURE( entryCount == 1 );

	b3DestroyRecording( rec );
	return 0;
}

static int ValidateReplayAtWidth( const b3Recording* rec, int width )
{
	b3SetSIMDWidth( width );
	bool valid = b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 );
	b3SetSIMDWidth( 0 );
	return valid ? 0 : 1;
}

// A recording made at the native SIMD width must replay at width 4 and vice versa.
static int CrossWidthReplay( void )
{
	b3SetSIMDWidth( 0 );
	int nativeWidth = b3GetSIMDWidth();
	if ( nativeWidth == 4 )
	{
		printf( "  subtest skipped: CrossWidthReplay, native SIMD width is 4\n" );
		return 0;
	}

	enum
	{
		hullCount = 6
	};

	b3HullData* hulls[hullCount] = { 0 };
	hulls[0] = b3CreateRock( 0.5f );
	hulls[1] = b3CreateComplexHull( 0.5f );
	hulls[2] = b3CreateCylinder( 0.8f, 0.4f, 0.0f, 8 );
	hulls[3] = b3CreateCone( 0.8f, 0.5f, 0.2f, 7 );

	uint32_t seed = 12345u;
	for ( int hullIndex = 4; hullIndex < hullCount; ++hullIndex )
	{
		b3Vec3 points[20];
		for ( int i = 0; i < 20; ++i )
		{
			float v[3];
			for ( int k = 0; k < 3; ++k )
			{
				seed = seed * 1664525u + 1013904223u;
				v[k] =
					( (float)( seed >> 8 ) / (float)( 1 << 24 ) - 0.5f ) * ( k == 1 ? 0.6f : 1.0f );
			}
			points[i] = (b3Vec3){ v[0], v[1], v[2] };
		}
		hulls[hullIndex] = b3CreateHull( points, 20, 20 );
	}

	b3Recording* rec = b3CreateRecording( 0 );

	b3SetSIMDWidth( nativeWidth );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_StartRecording( worldId, rec );

	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShape, &groundBox.base );

	b3ShapeDef dynamicShape = b3DefaultShapeDef();
	dynamicShape.density = 1.0f;

	for ( int i = 0; i < 18; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 0.4f * (float)( i % 3 ) - 0.4f, 1.5f + 0.9f * (float)i,
									0.3f * (float)( i % 2 ) };
		bodyDef.rotation =
			b3MakeQuatFromAxisAngle( (b3Vec3){ 0.0f, 1.0f, 0.0f }, 0.37f * (float)i );
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateHullShape( bodyId, &dynamicShape, hulls[i % hullCount] );
	}

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 120; ++i )
	{
		b3World_Step( worldId, timeStep, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	b3SetSIMDWidth( 0 );

	int narrowStatus = ValidateReplayAtWidth( rec, 4 );
	int nativeStatus = ValidateReplayAtWidth( rec, nativeWidth );

	b3DestroyRecording( rec );
	for ( int i = 0; i < hullCount; ++i )
	{
		b3DestroyHull( hulls[i] );
	}

	ENSURE( narrowStatus == 0 );
	ENSURE( nativeStatus == 0 );
	return 0;
}

// Mid-stream snapshot with only dynamic bodies floating in air (no contacts).
static int MidStreamNoContacts( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	b3Sphere sphere;
	sphere.center = (b3Vec3){ 0.0f, 0.0f, 0.0f };
	sphere.radius = 0.5f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;

	// A few dynamic bodies well apart from each other so no contacts form
	for ( int i = 0; i < 4; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ (float)( i * 10 ), 50.0f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateSphereShape( bodyId, &shapeDef, &sphere );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	// Start recording mid-stream, with a snapshot of the current world
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );
	b3World_StartRecording( worldId, rec );

	for ( int i = 0; i < 30; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );

	b3DestroyRecording( rec );
	return 0;
}

// Mid-stream snapshot with contacts: bodies touching ground with warm-start manifolds.
static int MidStreamContacts( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	// Static ground using a box hull
	{
		b3BodyDef groundDef = b3DefaultBodyDef();
		groundDef.type = b3_staticBody;
		b3BodyId groundId = b3CreateBody( worldId, &groundDef );

		b3BoxHull groundBox = b3MakeBoxHull( 50.0f, 1.0f, 50.0f );
		b3ShapeDef groundShape = b3DefaultShapeDef();
		b3CreateHullShape( groundId, &groundShape, &groundBox.base );
	}

	b3ShapeDef dynamicShape = b3DefaultShapeDef();
	dynamicShape.density = 1.0f;

	// A few dynamic boxes dropped onto the ground
	for ( int i = 0; i < 3; ++i )
	{
		b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );

		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ (float)( i * 2 ) - 2.0f, 5.0f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateHullShape( bodyId, &dynamicShape, &box.base );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	// Let the scene settle: bodies hit ground, build manifolds, islands, graph colors
	for ( int i = 0; i < 60; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	// Start recording with snapshot of the settled world (contacts, islands, warm starts)
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );
	b3World_StartRecording( worldId, rec );

	for ( int i = 0; i < 30; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );

	b3DestroyRecording( rec );
	return 0;
}

// Record a scene with hull boxes settling on a ground plane, create a player, step to
// the end recording per-frame world hashes, then seek backward to several frames and
// verify each reproduces the recorded hash exactly.
static int ScrubBackward( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	b3World_StartRecording( worldId, rec );

	// Static ground
	{
		b3BodyDef groundDef = b3DefaultBodyDef();
		groundDef.type = b3_staticBody;
		b3BodyId groundId = b3CreateBody( worldId, &groundDef );
		b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
		b3ShapeDef groundShape = b3DefaultShapeDef();
		b3CreateHullShape( groundId, &groundShape, &groundBox.base );
	}

	// A small stack of dynamic hull boxes
	b3ShapeDef boxShape = b3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < 4; ++i )
	{
		b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 0.0f, 2.0f + (float)i * 1.5f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateHullShape( bodyId, &boxShape, &box.base );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	int totalFrames = 80;
	for ( int i = 0; i < totalFrames; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	const uint8_t* data = b3Recording_GetData( rec );
	int sz = b3Recording_GetSize( rec );

	// Create the player
	b3RecPlayer* player = b3CreatePlayer( data, sz, 1 );
	ENSURE( player != NULL );
	ENSURE( b3RecPlayer_GetFrameCount( player ) == totalFrames );

	// Forward pass: record per-frame hashes
	uint64_t* hashes = (uint64_t*)b3Alloc( (size_t)( totalFrames + 1 ) * sizeof( uint64_t ) );
	hashes[0] = 0; // frame 0 before any step

	while ( !b3RecPlayer_IsAtEnd( player ) )
	{
		b3RecPlayer_StepFrame( player );
		int f = b3RecPlayer_GetFrame( player );
		if ( f <= totalFrames )
		{
			b3WorldId wid = b3RecPlayer_GetWorldId( player );
			b3World* w = b3GetWorldFromId( wid );
			hashes[f] = b3HashWorldState( w );
		}
	}
	ENSURE( b3RecPlayer_GetFrame( player ) == totalFrames );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );

	// Backward seek to several interesting frames and verify hash matches
	int seekTargets[] = { totalFrames, totalFrames / 2, 5, totalFrames - 1, 0, 1 };
	int seekCount = (int)( sizeof( seekTargets ) / sizeof( seekTargets[0] ) );
	for ( int k = 0; k < seekCount; ++k )
	{
		int target = seekTargets[k];
		b3RecPlayer_SeekFrame( player, target );
		ENSURE( b3RecPlayer_GetFrame( player ) == target );
		ENSURE( !b3RecPlayer_HasDiverged( player ) );

		if ( target > 0 )
		{
			b3WorldId wid = b3RecPlayer_GetWorldId( player );
			b3World* w = b3GetWorldFromId( wid );
			uint64_t got = b3HashWorldState( w );
			ENSURE( got == hashes[target] );
		}
	}

	b3Free( hashes, (size_t)( totalFrames + 1 ) * sizeof( uint64_t ) );
	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	return 0;
}

// Record a scene that includes a mesh shape, create a player, seek backward, verify
// it works and no divergence is reported. Also checks the keyframe-by-geometry-id
// invariant: keyframeRec registry count should not grow beyond initial slot count.
static int SeekWithHull( void )
{
	b3Vec3 pts[8] = {
		{ -1.0f, -1.0f, -1.0f }, { 1.0f, -1.0f, -1.0f }, { 1.0f, 1.0f, -1.0f },
		{ -1.0f, 1.0f, -1.0f },	 { -1.0f, -1.0f, 1.0f }, { 1.0f, -1.0f, 1.0f },
		{ 1.0f, 1.0f, 1.0f },	 { -1.0f, 1.0f, 1.0f },
	};
	b3HullData* hull = b3CreateHull( pts, 8, 8 );
	ENSURE( hull != NULL );

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );
	b3World_StartRecording( worldId, rec );

	// Static ground
	{
		b3BodyDef groundDef = b3DefaultBodyDef();
		groundDef.type = b3_staticBody;
		b3BodyId groundId = b3CreateBody( worldId, &groundDef );
		b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
		b3ShapeDef gs = b3DefaultShapeDef();
		b3CreateHullShape( groundId, &gs, &groundBox.base );
	}

	// Dynamic bodies using the custom hull
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = 1.0f;
	for ( int i = 0; i < 3; ++i )
	{
		b3BodyDef bd = b3DefaultBodyDef();
		bd.type = b3_dynamicBody;
		bd.position = (b3Pos){ (float)( i * 4 ) - 4.0f, 5.0f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bd );
		b3CreateHullShape( bodyId, &sd, hull );
	}

	float timeStep = 1.0f / 60.0f;
	int totalFrames = 40;
	for ( int i = 0; i < totalFrames; ++i )
	{
		b3World_Step( worldId, timeStep, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	b3DestroyHull( hull );

	const uint8_t* data = b3Recording_GetData( rec );
	int sz = b3Recording_GetSize( rec );

	b3RecPlayer* player = b3CreatePlayer( data, sz, 1 );
	ENSURE( player != NULL );

	// Step to end
	while ( !b3RecPlayer_IsAtEnd( player ) )
	{
		b3RecPlayer_StepFrame( player );
	}
	ENSURE( !b3RecPlayer_HasDiverged( player ) );

	int midFrame = totalFrames / 2;
	b3RecPlayer_SeekFrame( player, midFrame );
	ENSURE( b3RecPlayer_GetFrame( player ) == midFrame );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );

	b3RecPlayer_SeekFrame( player, 0 );
	ENSURE( b3RecPlayer_GetFrame( player ) == 0 );

	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	return 0;
}

// Host debug-shape callbacks just count create/destroy so the test can prove the player
// wires them into every world it builds. The returned token is opaque to the engine.
typedef struct
{
	int created;
	int destroyed;
} DebugShapeCounters;

static void* RecTestCreateDebugShape( const b3DebugShape* debugShape, void* userContext )
{
	(void)debugShape;
	DebugShapeCounters* counters = (DebugShapeCounters*)userContext;
	counters->created += 1;
	return userContext; // any non-NULL token; engine stores and hands it back to destroy
}

static void RecTestDestroyDebugShape( void* userShape, void* userContext )
{
	(void)userShape;
	DebugShapeCounters* counters = (DebugShapeCounters*)userContext;
	counters->destroyed += 1;
}

static void RecTestDrawShape( void* userShape, b3WorldTransform transform, b3HexColor color,
							  void* context )
{
	(void)userShape;
	(void)transform;
	(void)color;
	(void)context;
}

// b3World_Draw lazily fires createDebugShape for shapes entering the draw set, the same way the
// sample renderer does. Drive a draw so the player's wired callbacks actually run.
static void RecTestDrawWorld( b3WorldId worldId )
{
	b3DebugDraw draw = b3DefaultDebugDraw();
	draw.DrawShapeFcn = RecTestDrawShape;
	draw.drawShapes = true;
	float big = 1.0e6f;
	draw.drawingBounds = (b3AABB){ { -big, -big, -big }, { big, big, big } };
	b3World_Draw( worldId, &draw, B3_DEFAULT_MASK_BITS );
}

// The 3D sample renderer builds per-shape GPU meshes through createDebugShape, so the replay
// world must carry the host callbacks. Verify b3RecPlayer_SetDebugShapeCallbacks rewinds, fires
// the callbacks for every replayed shape, keeps them across a backward-seek world rebuild, and
// balances create/destroy at teardown.
static int DebugShapeCallbacks( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_StartRecording( worldId, rec );
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShape, &groundBox.base );

	// Four dynamic boxes sharing one hull: ground + 4 boxes = 5 shapes total.
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3ShapeDef boxShape = b3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < 4; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 0.0f, 1.0f + 1.1f * (float)i, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateHullShape( bodyId, &boxShape, &box.base );
	}

	int totalFrames = 30;
	for ( int i = 0; i < totalFrames; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}
	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	// Round-trip through a file, mirroring the replay sample's Generate/Load path exactly.
	const char* path = "replay_test.b3rec";
	ENSURE( b3SaveRecordingToFile( rec, path ) );
	b3Recording* loaded = b3LoadRecordingFromFile( path );
	ENSURE( loaded != NULL );

	b3RecPlayer* player =
		b3CreatePlayer( b3Recording_GetData( loaded ), b3Recording_GetSize( loaded ), 1 );
	ENSURE( player != NULL );

	// Wiring the callbacks rebuilds the world and rewinds to frame 0.
	DebugShapeCounters counters = { 0, 0 };
	b3RecPlayer_SetDebugShapeCallbacks( player, RecTestCreateDebugShape, RecTestDestroyDebugShape,
										&counters );
	ENSURE( b3RecPlayer_GetFrame( player ) == 0 );

	// Replay to the end, then draw: createDebugShape fires once per shape (ground + 4 boxes = 5).
	while ( !b3RecPlayer_IsAtEnd( player ) )
	{
		b3RecPlayer_StepFrame( player );
	}
	RecTestDrawWorld( b3RecPlayer_GetWorldId( player ) );
	ENSURE( counters.created >= 5 );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );

	// A backward seek restores the empty seed in place, releasing the live debug shapes, then
	// forward stepping recreates them through the callbacks, so more creates fire.
	int createdBefore = counters.created;
	b3RecPlayer_SeekFrame( player, 0 );
	b3RecPlayer_SeekFrame( player, totalFrames );
	RecTestDrawWorld( b3RecPlayer_GetWorldId( player ) );
	ENSURE( counters.created > createdBefore );

	// Teardown destroys the final world; every live shape is released, so the counts balance.
	b3DestroyPlayer( player );
	ENSURE( counters.created == counters.destroyed );

	b3DestroyRecording( loaded );
	b3DestroyRecording( rec );
	remove( path );
	return 0;
}

// Exercise the viewer-facing player accessors: recording info, creation-ordinal body tracking
// (seeded from a snapshot), divergence frame, and keyframe policy. Recording starts after the
// bodies exist, so the snapshot seeds the outliner list and ordinals are stable from frame 0.
static int PlayerAccessors( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	// Static ground (creation ordinal 0)
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShape, &groundBox.base );

	// Four dynamic boxes (ordinals 1..4)
	const int dynamicCount = 4;
	b3ShapeDef boxShape = b3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < dynamicCount; ++i )
	{
		b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 0.0f, 2.0f + (float)i * 1.5f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateHullShape( bodyId, &boxShape, &box.base );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	// Settle, then record with a snapshot of the populated world.
	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );
	b3World_StartRecording( worldId, rec );

	int totalFrames = 80;
	for ( int i = 0; i < totalFrames; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}
	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	b3RecPlayer* player =
		b3CreatePlayer( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );

	// Info reflects the recorded tuning and a non-degenerate bounds.
	b3RecPlayerInfo info = b3RecPlayer_GetInfo( player );
	ENSURE( info.frameCount == totalFrames );
	ENSURE( info.subStepCount == subStepCount );
	ENSURE( info.timeStep > 0.0f );
	b3Vec3 extent = b3Sub( info.bounds.upperBound, info.bounds.lowerBound );
	ENSURE( extent.x > 0.0f && extent.y > 0.0f && extent.z > 0.0f );

	// Body ordinals: ground + 4 dynamic, seeded from the snapshot and present at frame 0.
	ENSURE( b3RecPlayer_GetBodyCount( player ) == 1 + dynamicCount );
	b3BodyId ground = b3RecPlayer_GetBodyId( player, 0 );
	ENSURE( b3Body_IsValid( ground ) );
	ENSURE( b3Body_GetType( ground ) == b3_staticBody );
	for ( int i = 1; i <= dynamicCount; ++i )
	{
		b3BodyId id = b3RecPlayer_GetBodyId( player, i );
		ENSURE( b3Body_IsValid( id ) );
		ENSURE( b3Body_GetType( id ) == b3_dynamicBody );
	}
	ENSURE( B3_IS_NULL( b3RecPlayer_GetBodyId( player, 1 + dynamicCount ) ) );

	// No divergence on a clean serial replay.
	b3RecPlayer_SeekFrame( player, totalFrames );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );
	ENSURE( b3RecPlayer_GetDivergeFrame( player ) == -1 );

	// Ordinals survive a backward seek that restores from a keyframe.
	b3BodyId before = b3RecPlayer_GetBodyId( player, 2 );
	b3RecPlayer_SeekFrame( player, totalFrames / 2 );
	b3RecPlayer_SeekFrame( player, totalFrames );
	b3BodyId after = b3RecPlayer_GetBodyId( player, 2 );
	ENSURE( B3_ID_EQUALS( before, after ) );

	// Keyframe policy: defaults present, setter takes effect and clears the ring.
	ENSURE( b3RecPlayer_GetKeyframeMinInterval( player ) == 16 );
	b3RecPlayer_SetKeyframePolicy( player, (size_t)256 * 1024 * 1024, 8 );
	ENSURE( b3RecPlayer_GetKeyframeMinInterval( player ) == 8 );
	ENSURE( b3RecPlayer_GetKeyframeInterval( player ) == 8 );
	ENSURE( b3RecPlayer_GetKeyframeBudget( player ) == (size_t)256 * 1024 * 1024 );
	ENSURE( b3RecPlayer_GetKeyframeBytes( player ) == 0 );

	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	return 0;
}

// A keyframe restore is a deterministic replay state, so shapes that persist must keep their
// renderer handle rather than being torn down and rebuilt every seek. Record a snapshot-seeded
// session (shapes exist at frame 0), replay with handle callbacks, scrub backward across keyframes
// repeatedly, and verify no new handles are built per restore and the create/destroy counts still
// balance at teardown.
static int KeyframeHandleReuse( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShape, &groundBox.base );

	const int dynamicCount = 5;
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3ShapeDef boxShape = b3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < dynamicCount; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 0.0f, 1.0f + 1.1f * (float)i, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3CreateHullShape( bodyId, &boxShape, &box.base );
	}
	int shapeCount = 1 + dynamicCount;

	// Settle, then record with a snapshot of the populated world so shapes exist at frame 0.
	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );
	b3World_StartRecording( worldId, rec );

	int totalFrames = 80;
	for ( int i = 0; i < totalFrames; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}
	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	b3RecPlayer* player =
		b3CreatePlayer( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );

	DebugShapeCounters counters = { 0, 0 };
	b3RecPlayer_SetDebugShapeCallbacks( player, RecTestCreateDebugShape, RecTestDestroyDebugShape,
										&counters );

	// Replay to the end and draw: one handle per shape.
	b3RecPlayer_SeekFrame( player, totalFrames );
	RecTestDrawWorld( b3RecPlayer_GetWorldId( player ) );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );
	ENSURE( counters.created == shapeCount );

	// Scrub backward and forward across keyframes. Each restore keeps the persistent shapes'
	// handles, so drawing builds no new ones.
	int createdAfterFirstDraw = counters.created;
	int seekTargets[] = { 40, 70, 20, 60, 8, 75 };
	for ( int k = 0; k < (int)( sizeof( seekTargets ) / sizeof( seekTargets[0] ) ); ++k )
	{
		b3RecPlayer_SeekFrame( player, seekTargets[k] );
		RecTestDrawWorld( b3RecPlayer_GetWorldId( player ) );
	}
	ENSURE( counters.created == createdAfterFirstDraw );

	// Teardown releases exactly the live handles, so the leak-free invariant holds.
	b3DestroyPlayer( player );
	ENSURE( counters.created == counters.destroyed );

	b3DestroyRecording( rec );
	return 0;
}

static bool QueryReplayOverlapFcn( b3ShapeId shapeId, void* context )
{
	(void)shapeId;
	(void)context;
	return true;
}

static float QueryReplayCastFcn( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
								 uint64_t userMaterialId, int triangleIndex, int childIndex,
								 void* context )
{
	(void)shapeId;
	(void)point;
	(void)normal;
	(void)userMaterialId;
	(void)triangleIndex;
	(void)childIndex;
	(void)context;
	// Return the fraction to keep the closest hit, exercising the recorded user-return path.
	return fraction;
}

static float CompoundHitCastFcn( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
								 uint64_t userMaterialId, int triangleIndex, int childIndex,
								 void* context )
{
	(void)point;
	(void)normal;
	(void)fraction;
	(void)userMaterialId;
	(void)triangleIndex;
	(void)childIndex;
	if ( b3Shape_GetType( shapeId ) == b3_compoundShape )
	{
		*(bool*)context = true;
	}
	return 1.0f;
}

static bool QueryReplayPlaneFcn( b3ShapeId shapeId, const b3PlaneResult* planes, int planeCount,
								 void* context )
{
	(void)shapeId;
	(void)planes;
	(void)planeCount;
	(void)context;
	return true;
}

static bool QueryReplayMoverFilterFcn( b3ShapeId shapeId, void* context )
{
	(void)shapeId;
	(void)context;
	return true;
}

// Issue all seven world queries each frame, then replay. Every query is re-issued against the
// replay world and compared to what was recorded, so a clean (non-diverged) replay proves the
// queries reproduce. Also opens a player and confirms the per-frame query store surfaces all seven.
static int QueryReplay( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShape, &groundBox.base );

	// A few dynamic spheres for the queries to find.
	for ( int i = 0; i < 4; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ (float)i - 1.5f, 3.0f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
		b3ShapeDef sphereDef = b3DefaultShapeDef();
		sphereDef.density = 1.0f;
		b3CreateSphereShape( bodyId, &sphereDef, &sphere );
	}

	b3World_StartRecording( worldId, rec );

	b3QueryFilter filter = b3DefaultQueryFilter();

	const int totalFrames = 30;
	for ( int i = 0; i < totalFrames; ++i )
	{
		b3Pos origin = { 0.0f, 6.0f, 0.0f };
		b3Vec3 translation = { 0.0f, -8.0f, 0.0f };
		b3AABB aabb = { { -5.0f, -1.0f, -5.0f }, { 5.0f, 6.0f, 5.0f } };

		b3Vec3 proxyPts = { 0.0f, 0.0f, 0.0f };
		b3ShapeProxy proxy = { &proxyPts, 1, 0.5f };
		b3Capsule mover = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.3f };

		b3World_OverlapAABB( worldId, aabb, filter, QueryReplayOverlapFcn, NULL );
		b3World_OverlapShape( worldId, origin, &proxy, filter, QueryReplayOverlapFcn, NULL );
		b3World_CastRay( worldId, origin, translation, filter, QueryReplayCastFcn, NULL );
		b3World_CastRayClosest( worldId, origin, translation, filter );
		b3World_CastShape( worldId, origin, &proxy, translation, filter, QueryReplayCastFcn, NULL );
		b3World_CastMover( worldId, origin, &mover, translation, filter, QueryReplayMoverFilterFcn,
						   NULL );
		b3World_CollideMover( worldId, origin, &mover, filter, QueryReplayPlaneFcn, NULL );

		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	// Headless validation: re-issues every recorded query and compares the results.
	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );

	// Player path: seek to a mid frame and confirm the per-frame store holds all seven queries.
	b3RecPlayer* player =
		b3CreatePlayer( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );

	b3RecPlayer_SeekFrame( player, 15 );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );
	ENSURE( b3RecPlayer_GetFrameQueryCount( player ) == 7 );

	b3RecQueryInfo first = b3RecPlayer_GetFrameQuery( player, 0 );
	ENSURE( first.type == b3_recQueryOverlapAABB );

	// The ray cast should find at least the ground, so its recorded hit list is non-empty.
	bool sawCastRay = false;
	for ( int qi = 0; qi < b3RecPlayer_GetFrameQueryCount( player ); ++qi )
	{
		b3RecQueryInfo info = b3RecPlayer_GetFrameQuery( player, qi );
		if ( info.type == b3_recQueryCastRay )
		{
			sawCastRay = true;
			ENSURE( info.hitCount > 0 );
		}
	}
	ENSURE( sawCastRay );

	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	return 0;
}

// Tagged queries: the caller (id, label) is hashed into a key that rides the QueryTag op, with the
// id and label interned in the trailing tag table. The same label under two entity ids is two
// distinct keys. All survive a file round-trip and resolve back through b3RecQueryInfo; untagged
// queries report key 0 / id 0 / name NULL.
static int TaggedQuery( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShape, &groundBox.base );

	b3World_StartRecording( worldId, rec );

	// Same label, different entity ids: distinct logical queries with distinct keys.
	b3QueryFilter bullet53 = b3DefaultQueryFilter();
	bullet53.id = 53;
	bullet53.name = "bullet";

	b3QueryFilter bullet54 = b3DefaultQueryFilter();
	bullet54.id = 54;
	bullet54.name = "bullet";

	b3QueryFilter untagged = b3DefaultQueryFilter();

	uint64_t key53 = b3HashQueryTag( 53, "bullet" );
	uint64_t key54 = b3HashQueryTag( 54, "bullet" );
	ENSURE( key53 != 0 && key54 != 0 && key53 != key54 );

	const int totalFrames = 10;
	for ( int i = 0; i < totalFrames; ++i )
	{
		b3Pos origin = { 0.0f, 6.0f, 0.0f };
		b3Vec3 translation = { 0.0f, -8.0f, 0.0f };
		b3AABB aabb = { { -5.0f, -1.0f, -5.0f }, { 5.0f, 6.0f, 5.0f } };

		// Two tagged rays sharing the label "bullet" plus one untagged overlap, every frame.
		b3World_CastRay( worldId, origin, translation, bullet53, QueryReplayCastFcn, NULL );
		b3World_CastRay( worldId, origin, translation, bullet54, QueryReplayCastFcn, NULL );
		b3World_OverlapAABB( worldId, aabb, untagged, QueryReplayOverlapFcn, NULL );

		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );

	// Round-trip through a file so the interned tag table is exercised on the persisted bytes.
	const char* path = "tagged_query_test.b3rec";
	ENSURE( b3SaveRecordingToFile( rec, path ) );
	b3Recording* loaded = b3LoadRecordingFromFile( path );
	ENSURE( loaded != NULL );

	b3RecPlayer* player =
		b3CreatePlayer( b3Recording_GetData( loaded ), b3Recording_GetSize( loaded ), 1 );
	ENSURE( player != NULL );

	b3RecPlayer_SeekFrame( player, 5 );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );
	ENSURE( b3RecPlayer_GetFrameQueryCount( player ) == 3 );

	bool saw53 = false, saw54 = false, sawUntagged = false;
	for ( int qi = 0; qi < b3RecPlayer_GetFrameQueryCount( player ); ++qi )
	{
		b3RecQueryInfo info = b3RecPlayer_GetFrameQuery( player, qi );
		if ( info.key == key53 )
		{
			saw53 = true;
			ENSURE( info.id == 53 && info.name != NULL && strcmp( info.name, "bullet" ) == 0 );
		}
		else if ( info.key == key54 )
		{
			saw54 = true;
			ENSURE( info.id == 54 && info.name != NULL && strcmp( info.name, "bullet" ) == 0 );
		}
		else
		{
			sawUntagged = true;
			ENSURE( info.key == 0 && info.id == 0 && info.name == NULL );
		}
	}
	ENSURE( saw53 && saw54 && sawUntagged );

	b3DestroyPlayer( player );
	b3DestroyRecording( loaded );
	b3DestroyRecording( rec );
	return 0;
}

// Empty world: recording starts with no bodies and none are ever created. The empty world is still
// seed-serialized like any other, so replay validates and Restart restores in place with a stable
// world id rather than tearing down and rebuilding the world.
static int EmptyWorldRoundTrip( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_StartRecording( worldId, rec );
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	const uint8_t* data = b3Recording_GetData( rec );
	int size = b3Recording_GetSize( rec );

	// The seed snapshot is written even with no bodies.
	b3RecHeader hdr;
	memcpy( &hdr, data, sizeof( hdr ) );
	ENSURE( hdr.snapshotSize > 0 );

	ENSURE( b3ValidateReplay( data, size, 1 ) );

	// Restart restores in place, so the replay world id survives a rewind.
	b3RecPlayer* player = b3CreatePlayer( data, size, 1 );
	ENSURE( player != NULL );

	uint32_t worldKey = b3StoreWorldId( b3RecPlayer_GetWorldId( player ) );
	while ( !b3RecPlayer_IsAtEnd( player ) )
	{
		b3RecPlayer_StepFrame( player );
	}
	b3RecPlayer_Restart( player );
	ENSURE( b3StoreWorldId( b3RecPlayer_GetWorldId( player ) ) == worldKey );
	ENSURE( b3RecPlayer_GetFrame( player ) == 0 );
	ENSURE( !b3RecPlayer_HasDiverged( player ) );

	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	return 0;
}

// Safety factor of the named body in a replay world, or -1 if the body is not in the list
static float ReplaySafetyFactor( b3RecPlayer* player, const char* name )
{
	int count = b3RecPlayer_GetBodyCount( player );
	for ( int i = 0; i < count; ++i )
	{
		b3BodyId bodyId = b3RecPlayer_GetBodyId( player, i );
		if ( b3Body_IsValid( bodyId ) && strcmp( b3Body_GetName( bodyId ), name ) == 0 )
		{
			return b3Body_GetSafetyFactor( bodyId );
		}
	}

	return -1.0f;
}

// Exercise every recorded op in a single session, then validate replay at two worker
// counts, round-trip through a file, and drive the incremental player.
static int AllOps( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.workerCount = 1;
	b3WorldId worldId = b3CreateWorld( &worldDef );
	ENSURE( b3World_IsValid( worldId ) );

	b3World_StartRecording( worldId, rec );

	// Static ground with a box-hull shape
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.type = b3_staticBody;
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	ENSURE( b3Body_IsValid( groundId ) );
	b3BoxHull groundBox = b3MakeBoxHull( 50.0f, 1.0f, 50.0f );
	b3ShapeDef groundShapeDef = b3DefaultShapeDef();
	b3ShapeId groundShapeId = b3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );
	ENSURE( b3Shape_IsValid( groundShapeId ) );

	// Dynamic body with a sphere shape.
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 0.0f, 5.0f, 0.0f };
	bodyDef.name = "testBodyWithVeryLongNameThatIsAVeryLongNameLength";
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
	ENSURE( b3Body_IsValid( bodyId ) );

	b3ShapeDef sphereShapeDef = b3DefaultShapeDef();
	sphereShapeDef.density = 1.0f;
	// Over-length shape name so replay exercises the clamp in the shape def reader, like the body
	// above.
	sphereShapeDef.name = "sphereNameThatExceedsTheLimit";
	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3ShapeId sphereShapeId = b3CreateSphereShape( bodyId, &sphereShapeDef, &sphere );
	ENSURE( b3Shape_IsValid( sphereShapeId ) );

	// Capsule shape on a second dynamic body
	b3BodyDef capsuleBodyDef = b3DefaultBodyDef();
	capsuleBodyDef.type = b3_dynamicBody;
	capsuleBodyDef.position = (b3Pos){ 3.0f, 5.0f, 0.0f };
	b3BodyId capsuleBodyId = b3CreateBody( worldId, &capsuleBodyDef );
	ENSURE( b3Body_IsValid( capsuleBodyId ) );

	b3ShapeDef capsuleShapeDef = b3DefaultShapeDef();
	capsuleShapeDef.density = 1.0f;
	b3Capsule capsule = { { 0.0f, -0.4f, 0.0f }, { 0.0f, 0.4f, 0.0f }, 0.25f };
	b3ShapeId capsuleShapeId = b3CreateCapsuleShape( capsuleBodyId, &capsuleShapeDef, &capsule );
	ENSURE( b3Shape_IsValid( capsuleShapeId ) );

	// Custom hull shape on a third dynamic body
	b3Vec3 hullPts[8] = {
		{ -0.5f, -0.5f, -0.5f }, { 0.5f, -0.5f, -0.5f }, { 0.5f, 0.5f, -0.5f },
		{ -0.5f, 0.5f, -0.5f },	 { -0.5f, -0.5f, 0.5f }, { 0.5f, -0.5f, 0.5f },
		{ 0.5f, 0.5f, 0.5f },	 { -0.5f, 0.5f, 0.5f },
	};
	b3HullData* customHull = b3CreateHull( hullPts, 8, 8 );
	ENSURE( customHull != NULL );

	b3BodyDef hullBodyDef = b3DefaultBodyDef();
	hullBodyDef.type = b3_dynamicBody;
	hullBodyDef.position = (b3Pos){ -3.0f, 5.0f, 0.0f };
	b3BodyId hullBodyId = b3CreateBody( worldId, &hullBodyDef );
	ENSURE( b3Body_IsValid( hullBodyId ) );

	b3ShapeDef hullShapeDef = b3DefaultShapeDef();
	hullShapeDef.density = 1.0f;
	b3ShapeId hullShapeId = b3CreateHullShape( hullBodyId, &hullShapeDef, customHull );
	ENSURE( b3Shape_IsValid( hullShapeId ) );

	// Box hull shape on a fourth dynamic body (b3MakeBoxHull path)
	b3BodyDef boxBodyDef = b3DefaultBodyDef();
	boxBodyDef.type = b3_dynamicBody;
	boxBodyDef.position = (b3Pos){ 6.0f, 5.0f, 0.0f };
	b3BodyId boxBodyId = b3CreateBody( worldId, &boxBodyDef );
	ENSURE( b3Body_IsValid( boxBodyId ) );

	b3ShapeDef boxShapeDef = b3DefaultShapeDef();
	boxShapeDef.density = 2.0f;
	b3BoxHull boxHull = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3ShapeId boxShapeId = b3CreateHullShape( boxBodyId, &boxShapeDef, &boxHull.base );
	ENSURE( b3Shape_IsValid( boxShapeId ) );

	// Transformed hull shape on a fifth dynamic body (b3CreateTransformedHullShape path)
	b3BodyDef xformBodyDef = b3DefaultBodyDef();
	xformBodyDef.type = b3_dynamicBody;
	xformBodyDef.position = (b3Pos){ 12.0f, 5.0f, 0.0f };
	b3BodyId xformBodyId = b3CreateBody( worldId, &xformBodyDef );
	ENSURE( b3Body_IsValid( xformBodyId ) );
	b3ShapeDef xformShapeDef = b3DefaultShapeDef();
	xformShapeDef.density = 1.0f;
	b3Transform xformXf = { (b3Vec3){ 0.1f, 0.2f, -0.1f },
							b3MakeQuatFromAxisAngle( (b3Vec3){ 0.0f, 1.0f, 0.0f }, 0.4f ) };
	b3ShapeId xformShapeId = b3CreateTransformedHullShape(
		xformBodyId, &xformShapeDef, customHull, xformXf, (b3Vec3){ 1.25f, 0.75f, 1.5f } );
	ENSURE( b3Shape_IsValid( xformShapeId ) );

	// Mesh, height field, and compound static shapes (3D-only)
	b3BodyDef meshBodyDef = b3DefaultBodyDef();
	meshBodyDef.type = b3_staticBody;
	meshBodyDef.position = (b3Pos){ 20.0f, 0.0f, 0.0f };
	b3BodyId meshBodyId = b3CreateBody( worldId, &meshBodyDef );
	b3MeshData* meshData = b3CreateGridMesh( 3, 3, 2.0f, 0, false );
	ENSURE( meshData != NULL );
	b3MeshData* swapMeshData = b3CreateGridMesh( 4, 4, 1.5f, 0, false );
	ENSURE( swapMeshData != NULL );
	b3ShapeDef meshShapeDef = b3DefaultShapeDef();
	b3ShapeId meshShapeId =
		b3CreateMeshShape( meshBodyId, &meshShapeDef, meshData, (b3Vec3){ 1.0f, 1.0f, 1.0f } );
	ENSURE( b3Shape_IsValid( meshShapeId ) );

	b3BodyDef hfBodyDef = b3DefaultBodyDef();
	hfBodyDef.type = b3_staticBody;
	hfBodyDef.position = (b3Pos){ -20.0f, 0.0f, 0.0f };
	b3BodyId hfBodyId = b3CreateBody( worldId, &hfBodyDef );
	b3HeightFieldData* hf = b3CreateGrid( 4, 4, (b3Vec3){ 2.0f, 1.0f, 2.0f }, false );
	ENSURE( hf != NULL );
	b3ShapeDef hfShapeDef = b3DefaultShapeDef();
	b3CreateHeightFieldShape( hfBodyId, &hfShapeDef, hf );

	b3BodyDef compoundBodyDef = b3DefaultBodyDef();
	compoundBodyDef.type = b3_staticBody;
	compoundBodyDef.position = (b3Pos){ 30.0f, 0.0f, 0.0f };
	b3BodyId compoundBodyId = b3CreateBody( worldId, &compoundBodyDef );
	b3CompoundSphereDef compSphere;
	compSphere.sphere = (b3Sphere){ { 0.0f, 0.0f, 0.0f }, 1.0f };
	compSphere.material = b3DefaultSurfaceMaterial();

	// Mesh child with five materials so the compound material map is recorded
	b3MeshData* compoundMeshData = b3CreateGridMesh( 1, 5, 1.0f, 5, false );
	ENSURE( compoundMeshData != NULL );
	ENSURE( compoundMeshData->materialCount == 5 );
	b3SurfaceMaterial compoundMeshMaterials[5];
	for ( int i = 0; i < 5; ++i )
	{
		compoundMeshMaterials[i] = b3DefaultSurfaceMaterial();
	}
	b3CompoundMeshDef compMesh;
	memset( &compMesh, 0, sizeof( compMesh ) );
	compMesh.meshData = compoundMeshData;
	compMesh.transform = b3Transform_identity;
	compMesh.scale = (b3Vec3){ 1.0f, 1.0f, 1.0f };
	compMesh.materials = compoundMeshMaterials;
	compMesh.materialCount = 5;

	b3CompoundDef compoundDef;
	memset( &compoundDef, 0, sizeof( compoundDef ) );
	compoundDef.spheres = &compSphere;
	compoundDef.sphereCount = 1;
	compoundDef.meshes = &compMesh;
	compoundDef.meshCount = 1;
	b3CompoundData* compound = b3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );
	b3ShapeDef compoundShapeDef = b3DefaultShapeDef();
	b3CreateBakedCompoundShape( compoundBodyId, &compoundShapeDef, compound );

	// Throwaway shape to exercise DestroyShape
	b3Sphere tmpSphere = { { 0.0f, 0.0f, 0.0f }, 0.1f };
	b3ShapeId tmpShapeId = b3CreateSphereShape( capsuleBodyId, &capsuleShapeDef, &tmpSphere );
	b3DestroyShape( tmpShapeId, true );

	// Shape mutators: SetFriction, SetRestitution, SetDensity, SetSurfaceMaterial, SetMeshMaterial,
	// SetFilter, EnableSensorEvents, EnableContactEvents, EnableHitEvents, EnablePreSolveEvents,
	// SetSphere, SetCapsule, SetHull, SetMesh, SetName
	b3Shape_SetFriction( boxShapeId, 0.3f );
	b3Shape_SetRestitution( capsuleShapeId, 0.5f );
	b3Shape_SetDensity( boxShapeId, 3.0f, true );
	b3SurfaceMaterial surfMat = b3DefaultSurfaceMaterial();
	surfMat.friction = 0.7f;
	surfMat.restitution = 0.1f;
	b3Shape_SetSurfaceMaterial( capsuleShapeId, surfMat );
	b3Filter shapeFilter = b3DefaultFilter();
	shapeFilter.categoryBits = 0x2;
	b3Shape_SetFilter( boxShapeId, shapeFilter, false );
	b3Shape_EnableSensorEvents( capsuleShapeId, true );
	b3Shape_EnableContactEvents( capsuleShapeId, true );
	b3Shape_EnableHitEvents( boxShapeId, true );
	b3Shape_EnablePreSolveEvents( boxShapeId, true );
	b3Sphere newSphere = { { 0.0f, 0.0f, 0.0f }, 0.45f };
	b3Shape_SetSphere( sphereShapeId, &newSphere );
	b3Capsule newCapsule = { { 0.0f, -0.3f, 0.0f }, { 0.0f, 0.3f, 0.0f }, 0.3f };
	b3Shape_SetCapsule( capsuleShapeId, &newCapsule );
	b3Shape_SetName( boxShapeId, "box" );

	// Geometry swaps intern into the registry at the record site. The repeated SetHull takes the
	// shared hull short circuit, which changes nothing and so must leave the stream alone.
	b3BoxHull swapHull = b3MakeBoxHull( 0.3f, 0.7f, 0.4f );
	b3Shape_SetHull( boxShapeId, &swapHull.base );
	b3Shape_SetHull( boxShapeId, &swapHull.base );
	b3Shape_SetMesh( meshShapeId, swapMeshData, (b3Vec3){ 1.0f, 1.0f, 1.0f } );
	b3Shape_SetMeshMaterial( meshShapeId, surfMat, 0 );

	// Body mutators: SetTransform, SetLinearVelocity/AngularVelocity (Vec3), SetName,
	// damping, gravity scale, sleep threshold, SetAwake, EnableSleep, SetBullet, SetFixedRotation,
	// SetMassData, ApplyMassFromShapes, SetType, SetTargetTransform, Disable/Enable,
	// EnableContactRecycling, EnableHitEvents, all force/impulse/torque variants
	b3Body_SetTransform( bodyId, (b3Pos){ 1.0f, 6.0f, 0.0f }, b3Quat_identity );
	b3Body_SetLinearVelocity( bodyId, (b3Vec3){ 0.5f, 0.0f, 0.0f } );
	b3Body_SetAngularVelocity( bodyId, (b3Vec3){ 0.0f, 0.25f, 0.0f } );
	b3Body_SetName( bodyId, "renamedBody" );
	b3Body_SetLinearDamping( bodyId, 0.1f );
	b3Body_SetAngularDamping( bodyId, 0.05f );
	b3Body_SetGravityScale( bodyId, 0.9f );
	b3Body_SetSleepThreshold( bodyId, 0.02f );
	b3Body_EnableSleep( bodyId, false );
	b3Body_SetBullet( bodyId, true );
	b3Body_EnableContactRecycling( bodyId, false );
	b3Body_EnableHitEvents( bodyId, true );
	b3Body_SetFixedRotation( bodyId, true );
	b3MassData massData;
	massData.mass = 2.0f;
	massData.center = (b3Vec3){ 0.0f, 0.0f, 0.0f };
	massData.inertia = b3Mat3_identity;
	b3Body_SetMassData( bodyId, massData );
	b3Body_ApplyMassFromShapes( bodyId );
	b3Body_SetType( capsuleBodyId, b3_kinematicBody );
	b3Body_SetType( capsuleBodyId, b3_dynamicBody );
	b3Body_SetAwake( bodyId, true );

	// Kinematic body to exercise SetTargetTransform
	b3BodyDef kinematicDef = b3DefaultBodyDef();
	kinematicDef.type = b3_kinematicBody;
	kinematicDef.position = (b3Pos){ -6.0f, 5.0f, 0.0f };
	b3BodyId kinematicId = b3CreateBody( worldId, &kinematicDef );
	b3BoxHull kinBox = b3MakeBoxHull( 0.4f, 0.4f, 0.4f );
	b3ShapeDef kinShapeDef = b3DefaultShapeDef();
	b3CreateHullShape( kinematicId, &kinShapeDef, &kinBox.base );
	b3WorldTransform kinTarget;
	kinTarget.p = (b3Pos){ -5.0f, 5.0f, 0.0f };
	kinTarget.q = b3Quat_identity;
	b3Body_SetTargetTransform( kinematicId, kinTarget, 1.0f / 60.0f, true );

	// Body to exercise Disable/Enable
	b3BodyDef disableDef = b3DefaultBodyDef();
	disableDef.type = b3_dynamicBody;
	disableDef.position = (b3Pos){ 9.0f, 5.0f, 0.0f };
	disableDef.name = "dropBody";
	b3BodyId disableId = b3CreateBody( worldId, &disableDef );
	b3Sphere disableSphere = { { 0.0f, 0.0f, 0.0f }, 0.3f };
	b3CreateSphereShape( disableId, &sphereShapeDef, &disableSphere );
	b3Body_Disable( disableId );
	b3Body_Enable( disableId );
	b3Body_SetSafetyFactor( disableId, 0.25f );

	// A body that falls fast enough to stay on the continuous path for the whole session. The
	// non-default factor is what proves the widened body def payload round-trips, since every
	// other body records the default. Named so the replay check can find it.
	b3BodyDef fastDef = b3DefaultBodyDef();
	fastDef.type = b3_dynamicBody;
	fastDef.position = (b3Pos){ -14.0f, 30.0f, 0.0f };
	fastDef.linearVelocity = (b3Vec3){ 0.0f, -8.0f, 0.0f };
	fastDef.safetyFactor = 0.1f;
	fastDef.name = "fastBody";
	b3BodyId fastId = b3CreateBody( worldId, &fastDef );
	ENSURE( b3Body_GetSafetyFactor( fastId ) == 0.1f );
	b3BoxHull fastBox = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3CreateHullShape( fastId, &sphereShapeDef, &fastBox.base );

	// Force/impulse/torque (Vec3 args in 3D)
	b3Body_ApplyForce( bodyId, (b3Vec3){ 0.0f, 50.0f, 0.0f }, (b3Pos){ 1.0f, 6.0f, 0.0f }, true );
	b3Body_ApplyForceToCenter( bodyId, (b3Vec3){ 5.0f, 0.0f, 0.0f }, true );
	b3Body_ApplyTorque( bodyId, (b3Vec3){ 0.0f, 1.0f, 0.0f }, true );
	b3Body_ApplyLinearImpulse( bodyId, (b3Vec3){ 0.1f, 0.0f, 0.0f }, (b3Pos){ 1.0f, 6.0f, 0.0f },
							   true );
	b3Body_ApplyLinearImpulseToCenter( bodyId, (b3Vec3){ 0.0f, 0.1f, 0.0f }, true );
	b3Body_ApplyAngularImpulse( bodyId, (b3Vec3){ 0.0f, 0.05f, 0.0f }, true );

	// Joint bodies: a row of dynamic bodies connected by each joint type
	b3BodyId jb[9];
	for ( int i = 0; i < 9; ++i )
	{
		b3BodyDef jbd = b3DefaultBodyDef();
		jbd.type = b3_dynamicBody;
		jbd.position = (b3Pos){ -8.0f + (float)i * 2.0f, 10.0f, 0.0f };
		jb[i] = b3CreateBody( worldId, &jbd );
		b3Sphere js = { { 0.0f, 0.0f, 0.0f }, 0.25f };
		b3ShapeDef jsd = b3DefaultShapeDef();
		jsd.density = 1.0f;
		b3CreateSphereShape( jb[i], &jsd, &js );
	}

	// Revolute joint with full setter coverage and the generic joint mutators
	b3RevoluteJointDef revDef = b3DefaultRevoluteJointDef();
	revDef.base.bodyIdA = jb[0];
	revDef.base.bodyIdB = jb[1];
	revDef.base.localFrameA.p = (b3Vec3){ 1.0f, 0.0f, 0.0f };
	revDef.base.localFrameB.p = (b3Vec3){ -1.0f, 0.0f, 0.0f };
	revDef.maxSpringTorque = 20.0f;
	b3JointId revId = b3CreateRevoluteJoint( worldId, &revDef );
	ENSURE( b3Joint_IsValid( revId ) );
	b3RevoluteJoint_EnableLimit( revId, true );
	b3RevoluteJoint_SetLimits( revId, -1.0f, 1.0f );
	b3RevoluteJoint_EnableMotor( revId, true );
	b3RevoluteJoint_SetMotorSpeed( revId, 0.5f );
	b3RevoluteJoint_SetMaxMotorTorque( revId, 10.0f );
	b3RevoluteJoint_EnableSpring( revId, true );
	b3RevoluteJoint_SetSpringHertz( revId, 2.0f );
	b3RevoluteJoint_SetSpringDampingRatio( revId, 0.5f );
	b3RevoluteJoint_SetTargetAngle( revId, 0.25f );
	b3RevoluteJoint_SetMaxSpringTorque( revId, 5.0f );
	b3Joint_SetLocalFrameA( revId, (b3Transform){ (b3Vec3){ 1.0f, 0.0f, 0.0f }, b3Quat_identity } );
	b3Joint_SetLocalFrameB( revId,
							(b3Transform){ (b3Vec3){ -1.0f, 0.0f, 0.0f }, b3Quat_identity } );
	b3Joint_SetConstraintTuning( revId, 60.0f, 2.0f );
	b3Joint_SetForceThreshold( revId, 100.0f );
	b3Joint_SetTorqueThreshold( revId, 50.0f );
	b3Joint_SetCollideConnected( revId, false );
	b3Joint_WakeBodies( revId );

	// Distance joint
	b3DistanceJointDef distDef = b3DefaultDistanceJointDef();
	distDef.base.bodyIdA = jb[1];
	distDef.base.bodyIdB = jb[2];
	distDef.length = 2.0f;
	b3JointId distId = b3CreateDistanceJoint( worldId, &distDef );
	b3DistanceJoint_SetLength( distId, 2.2f );
	b3DistanceJoint_EnableSpring( distId, true );
	b3DistanceJoint_SetSpringHertz( distId, 3.0f );
	b3DistanceJoint_SetSpringDampingRatio( distId, 0.4f );
	b3DistanceJoint_SetSpringForceRange( distId, -50.0f, 50.0f );
	b3DistanceJoint_EnableLimit( distId, true );
	b3DistanceJoint_SetLengthRange( distId, 1.0f, 4.0f );
	b3DistanceJoint_EnableMotor( distId, true );
	b3DistanceJoint_SetMotorSpeed( distId, 0.3f );
	b3DistanceJoint_SetMaxMotorForce( distId, 5.0f );

	// Filter joint (plus a throwaway to exercise DestroyJoint)
	b3FilterJointDef filterDef = b3DefaultFilterJointDef();
	filterDef.base.bodyIdA = jb[2];
	filterDef.base.bodyIdB = jb[3];
	b3JointId filterId = b3CreateFilterJoint( worldId, &filterDef );
	ENSURE( b3Joint_IsValid( filterId ) );

	b3DistanceJointDef tmpJointDef = b3DefaultDistanceJointDef();
	tmpJointDef.base.bodyIdA = jb[0];
	tmpJointDef.base.bodyIdB = jb[8];
	tmpJointDef.length = 5.0f;
	b3JointId tmpJointId = b3CreateDistanceJoint( worldId, &tmpJointDef );
	b3DestroyJoint( tmpJointId, true );

	// Motor joint (Vec3 velocities in 3D)
	b3MotorJointDef motorDef = b3DefaultMotorJointDef();
	motorDef.base.bodyIdA = jb[3];
	motorDef.base.bodyIdB = jb[4];
	b3JointId motorId = b3CreateMotorJoint( worldId, &motorDef );
	b3MotorJoint_SetLinearVelocity( motorId, (b3Vec3){ 0.1f, 0.0f, 0.0f } );
	b3MotorJoint_SetAngularVelocity( motorId, (b3Vec3){ 0.0f, 0.2f, 0.0f } );
	b3MotorJoint_SetMaxVelocityForce( motorId, 10.0f );
	b3MotorJoint_SetMaxVelocityTorque( motorId, 10.0f );
	b3MotorJoint_SetLinearHertz( motorId, 2.0f );
	b3MotorJoint_SetLinearDampingRatio( motorId, 0.5f );
	b3MotorJoint_SetAngularHertz( motorId, 2.0f );
	b3MotorJoint_SetAngularDampingRatio( motorId, 0.5f );
	b3MotorJoint_SetMaxSpringForce( motorId, 20.0f );
	b3MotorJoint_SetMaxSpringTorque( motorId, 20.0f );

	// Prismatic joint
	b3PrismaticJointDef prisDef = b3DefaultPrismaticJointDef();
	prisDef.base.bodyIdA = jb[4];
	prisDef.base.bodyIdB = jb[5];
	b3JointId prisId = b3CreatePrismaticJoint( worldId, &prisDef );
	b3PrismaticJoint_EnableSpring( prisId, true );
	b3PrismaticJoint_SetSpringHertz( prisId, 2.0f );
	b3PrismaticJoint_SetSpringDampingRatio( prisId, 0.5f );
	b3PrismaticJoint_SetTargetTranslation( prisId, 0.1f );
	b3PrismaticJoint_EnableLimit( prisId, true );
	b3PrismaticJoint_SetLimits( prisId, -1.0f, 1.0f );
	b3PrismaticJoint_EnableMotor( prisId, true );
	b3PrismaticJoint_SetMotorSpeed( prisId, 0.2f );
	b3PrismaticJoint_SetMaxMotorForce( prisId, 8.0f );

	// Spherical joint (3D-only)
	b3SphericalJointDef sphDef = b3DefaultSphericalJointDef();
	sphDef.base.bodyIdA = jb[5];
	sphDef.base.bodyIdB = jb[6];
	b3JointId sphId = b3CreateSphericalJoint( worldId, &sphDef );
	b3SphericalJoint_EnableConeLimit( sphId, true );
	b3SphericalJoint_SetConeLimit( sphId, 0.5f );
	b3SphericalJoint_EnableTwistLimit( sphId, true );
	b3SphericalJoint_SetTwistLimits( sphId, -0.3f, 0.3f );
	b3SphericalJoint_EnableSpring( sphId, true );
	b3SphericalJoint_SetSpringHertz( sphId, 3.0f );
	b3SphericalJoint_SetSpringDampingRatio( sphId, 0.5f );
	b3SphericalJoint_SetTargetRotation( sphId, b3Quat_identity );
	b3SphericalJoint_EnableMotor( sphId, true );
	b3SphericalJoint_SetMotorVelocity( sphId, (b3Vec3){ 0.0f, 0.1f, 0.0f } );
	b3SphericalJoint_SetMaxMotorTorque( sphId, 5.0f );

	// Weld joint
	b3WeldJointDef weldDef = b3DefaultWeldJointDef();
	weldDef.base.bodyIdA = jb[6];
	weldDef.base.bodyIdB = jb[7];
	b3JointId weldId = b3CreateWeldJoint( worldId, &weldDef );
	b3WeldJoint_SetLinearHertz( weldId, 5.0f );
	b3WeldJoint_SetLinearDampingRatio( weldId, 0.6f );
	b3WeldJoint_SetAngularHertz( weldId, 5.0f );
	b3WeldJoint_SetAngularDampingRatio( weldId, 0.6f );

	// Wheel joint (Box3D uses Suspension/Spin/Steering naming)
	b3WheelJointDef wheelDef = b3DefaultWheelJointDef();
	wheelDef.base.bodyIdA = jb[7];
	wheelDef.base.bodyIdB = jb[8];
	b3JointId wheelId = b3CreateWheelJoint( worldId, &wheelDef );
	b3WheelJoint_EnableSuspension( wheelId, true );
	b3WheelJoint_SetSuspensionHertz( wheelId, 4.0f );
	b3WheelJoint_SetSuspensionDampingRatio( wheelId, 0.7f );
	b3WheelJoint_EnableSuspensionLimit( wheelId, true );
	b3WheelJoint_SetSuspensionLimits( wheelId, -0.5f, 0.5f );
	b3WheelJoint_EnableSpinMotor( wheelId, true );
	b3WheelJoint_SetSpinMotorSpeed( wheelId, 1.0f );
	b3WheelJoint_SetMaxSpinTorque( wheelId, 6.0f );
	b3WheelJoint_EnableSteering( wheelId, true );
	b3WheelJoint_SetSteeringHertz( wheelId, 2.0f );
	b3WheelJoint_SetSteeringDampingRatio( wheelId, 0.5f );
	b3WheelJoint_SetMaxSteeringTorque( wheelId, 3.0f );
	b3WheelJoint_EnableSteeringLimit( wheelId, true );
	b3WheelJoint_SetSteeringLimits( wheelId, -0.5f, 0.5f );
	b3WheelJoint_SetTargetSteeringAngle( wheelId, 0.1f );

	// Parallel joint (3D-only)
	b3ParallelJointDef parallelDef = b3DefaultParallelJointDef();
	parallelDef.base.bodyIdA = groundId;
	parallelDef.base.bodyIdB = bodyId;
	b3JointId parallelId = b3CreateParallelJoint( worldId, &parallelDef );
	b3ParallelJoint_SetSpringHertz( parallelId, 2.0f );
	b3ParallelJoint_SetSpringDampingRatio( parallelId, 0.5f );
	b3ParallelJoint_SetMaxTorque( parallelId, 20.0f );

	b3MotionLockJointDef motionLockDef = b3DefaultMotionLockJointDef();
	motionLockDef.base.bodyIdA = groundId;
	motionLockDef.base.bodyIdB = jb[0];
	motionLockDef.lockLinearZ = true;
	motionLockDef.lockAngularXY = true;
	b3JointId motionLockId = b3CreateMotionLockJoint( worldId, &motionLockDef );
	b3MotionLockJoint_EnableLinearLock( motionLockId, 0, true );
	b3MotionLockJoint_EnableAngularLock( motionLockId, false );
	b3MotionLockJoint_EnableAngularLock( motionLockId, true );

	// Dynamic mover: a rotation locked capsule driven by a mover joint and held up by a pogo joint
	b3BodyDef moverBodyDef = b3DefaultBodyDef();
	moverBodyDef.type = b3_dynamicBody;
	moverBodyDef.position = (b3Pos){ -20.0f, 3.0f, 0.0f };
	moverBodyDef.fixedRotation = true;
	b3BodyId moverBodyId = b3CreateBody( worldId, &moverBodyDef );
	b3ShapeDef moverShapeDef = b3DefaultShapeDef();
	moverShapeDef.density = 1.0f;
	moverShapeDef.baseMaterial.friction = 0.0f;
	b3Capsule moverCapsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.3f };
	b3CreateCapsuleShape( moverBodyId, &moverShapeDef, &moverCapsule );

	b3MoverJointDef moverDef = b3DefaultMoverJointDef();
	moverDef.base.bodyIdA = groundId;
	moverDef.base.bodyIdB = moverBodyId;
	moverDef.base.collideConnected = true;
	moverDef.linearVelocity = (b3Vec3){ 1.0f, 0.0f, 0.5f };
	moverDef.maxForce = 0.5f;
	b3JointId moverJointId = b3CreateMoverJoint( worldId, &moverDef );

	b3PogoJointDef pogoDef = b3DefaultPogoJointDef();
	pogoDef.base.bodyIdA = groundId;
	pogoDef.base.bodyIdB = moverBodyId;
	pogoDef.base.localFrameA.p = (b3Vec3){ -20.0f, 1.0f, 0.0f };
	pogoDef.base.localFrameB.p = moverCapsule.center1;
	pogoDef.base.collideConnected = true;
	pogoDef.restLength = 1.0f;
	pogoDef.hertz = 5.0f;
	pogoDef.dampingRatio = 0.8f;
	pogoDef.maxCompressionForce = 1000.0f;
	pogoDef.maxTensionForce = 1000.0f;
	b3JointId pogoJointId = b3CreatePogoJoint( worldId, &pogoDef );
	b3PogoJoint_SetRestLength( pogoJointId, 0.9f );
	b3PogoJoint_SetSpringHertz( pogoJointId, 4.0f );
	b3PogoJoint_SetSpringDampingRatio( pogoJointId, 0.7f );
	b3PogoJoint_SetNormal( pogoJointId, b3Normalize( (b3Vec3){ 0.2f, 1.0f, 0.0f } ) );
	b3PogoJoint_SetMaxTensionForce( pogoJointId, 800.0f );
	b3PogoJoint_SetMaxCompressionForce( pogoJointId, 900.0f );

	// World config mutators
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -9.8f, 0.0f } );
	b3World_EnableSleeping( worldId, true );
	b3World_EnableContinuous( worldId, false );
	b3World_EnableWarmStarting( worldId, true );
	b3World_EnableSpeculative( worldId, true );
	b3World_SetRestitutionThreshold( worldId, 1.5f );
	b3World_SetRestitutionIterations( worldId, 3 );
	b3World_EnableRestitutionPropagation( worldId, true );
	b3World_SetHitEventThreshold( worldId, 2.0f );
	b3World_SetContactTuning( worldId, 30.0f, 10.0f, 3.0f );
	b3World_SetContactRecycleDistance( worldId, 0.05f );
	b3World_SetMaximumLinearSpeed( worldId, 100.0f );
	b3World_RebuildStaticTree( worldId );

	// The tolerance only reaches bodies whose mass is computed afterwards. A free spinning rod made
	// after the change loses its gyroscopic torque, so replay diverges if the op goes missing.
	b3World_SetIsotropicInertiaTolerance( worldId, 1.0f );
	{
		b3BodyDef rodDef = b3DefaultBodyDef();
		rodDef.type = b3_dynamicBody;
		rodDef.position = (b3Pos){ 40.0f, 10.0f, 0.0f };
		rodDef.gravityScale = 0.0f;
		rodDef.angularVelocity = (b3Vec3){ 1.0f, 5.0f, 0.5f };
		b3BodyId rodId = b3CreateBody( worldId, &rodDef );
		b3BoxHull rod = b3MakeBoxHull( 0.1f, 1.0f, 0.1f );
		b3ShapeDef rodShapeDef = b3DefaultShapeDef();
		b3CreateHullShape( rodId, &rodShapeDef, &rod.base );
	}

	b3ExplosionDef explosion = b3DefaultExplosionDef();
	explosion.position = (b3Pos){ 0.0f, 5.0f, 0.0f };
	explosion.radius = 3.0f;
	explosion.falloff = 1.0f;
	explosion.impulsePerArea = 2.0f;
	b3World_Explode( worldId, &explosion );

	// Pre-step queries
	b3QueryFilter qfilter = b3DefaultQueryFilter();
	b3AABB qaabb = { { -10.0f, -5.0f, -10.0f }, { 10.0f, 15.0f, 10.0f } };
	b3World_OverlapAABB( worldId, qaabb, qfilter, QueryReplayOverlapFcn, NULL );
	b3Pos qorigin = { 0.0f, 15.0f, 0.0f };
	b3Vec3 proxyPts = { 0.0f, 0.0f, 0.0f };
	b3ShapeProxy proxy = { &proxyPts, 1, 0.5f };
	b3World_OverlapShape( worldId, qorigin, &proxy, qfilter, QueryReplayOverlapFcn, NULL );
	b3Vec3 qTranslation = { 0.0f, -20.0f, 0.0f };
	b3World_CastRay( worldId, qorigin, qTranslation, qfilter, QueryReplayCastFcn, NULL );
	b3World_CastRayClosest( worldId, qorigin, qTranslation, qfilter );
	b3World_CastShape( worldId, qorigin, &proxy, qTranslation, qfilter, QueryReplayCastFcn, NULL );
	b3Capsule mover = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.3f };
	b3World_CastMover( worldId, qorigin, &mover, qTranslation, qfilter, QueryReplayMoverFilterFcn,
					   NULL );
	b3World_CollideMover( worldId, qorigin, &mover, qfilter, QueryReplayPlaneFcn, NULL );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	for ( int i = 0; i < 12; ++i )
	{
		// Inject mutators mid-simulation
		if ( i == 6 )
		{
			b3Body_ApplyLinearImpulseToCenter( capsuleBodyId, (b3Vec3){ 2.0f, 0.0f, 0.0f }, true );
			b3Body_SetGravityScale( bodyId, 1.0f );
			b3Body_SetSafetyFactor( fastId, 0.4f );
			b3MoverJoint_SetMaxVelocityForce( moverJointId, 60.0f );
			b3Shape_ApplyWind( capsuleShapeId, (b3Vec3){ 1.0f, 0.0f, 0.0f }, 0.1f, 0.0f, true );
			b3Shape_ApplyBuoyancy( capsuleShapeId, (b3Vec3){ 0.0f, 1.0f, 0.0f }, (b3Pos){ 0.0f, 100.0f, 0.0f }, 2.0f,
								   (b3Vec3){ 0.5f, 0.0f, 0.0f }, 1.0f, 0.5f, true );
		}

		// The dynamic mover rebuilds its pogo every step, warm started from the old one
		if ( i >= 6 )
		{
			pogoDef.impulse = b3PogoJoint_GetImpulse( pogoJointId );
			pogoDef.velocity = b3PogoJoint_GetCurrentSpeed( pogoJointId );
			pogoDef.base.localFrameA.p =
				b3Body_GetLocalPoint( groundId, b3Body_GetPosition( moverBodyId ) );
			pogoDef.base.localFrameA.p.y = 1.0f;
			b3DestroyJoint( pogoJointId, false );
			pogoJointId = b3CreatePogoJoint( worldId, &pogoDef );
			b3MoverJoint_SetLinearVelocity( moverJointId, (b3Vec3){ -0.5f, 0.0f, 1.0f } );
		}
		// Issue queries mid-loop to exercise recording across steps
		if ( i == 3 )
		{
			b3World_OverlapAABB( worldId, qaabb, qfilter, QueryReplayOverlapFcn, NULL );
			b3World_CastRay( worldId, qorigin, qTranslation, qfilter, QueryReplayCastFcn, NULL );
		}

		b3World_Step( worldId, timeStep, subStepCount );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	// Free geometry allocated for this subtest
	b3DestroyHull( customHull );
	b3DestroyMesh( meshData );
	b3DestroyMesh( swapMeshData );
	b3DestroyHeightField( hf );
	b3DestroyCompound( compound );
	b3DestroyMesh( compoundMeshData );

	const uint8_t* recData = b3Recording_GetData( rec );
	int recSize = b3Recording_GetSize( rec );
	ENSURE( recSize > 0 );

	// Replay headless at worker count 1 and 4, a cross-thread determinism check matching Box2D.
	ENSURE( b3ValidateReplay( recData, recSize, 1 ) );
	ENSURE( b3ValidateReplay( recData, recSize, 4 ) );

	// File round-trip
	ENSURE( b3SaveRecordingToFile( rec, s_recPath ) );
	b3Recording* loaded = b3LoadRecordingFromFile( s_recPath );
	ENSURE( loaded != NULL );
	ENSURE( b3ValidateReplay( b3Recording_GetData( loaded ), b3Recording_GetSize( loaded ), 1 ) );
	b3DestroyRecording( loaded );

	// Drive the incremental player. Exercises per-frame stepping, restart, getters, and the
	// draw path beyond what b3ValidateReplay covers.
	{
		b3RecPlayer* player = b3CreatePlayer( recData, recSize, 1 );
		ENSURE( player != NULL );

		// Capture keyframes while every geometry kind is live. The default interval is longer
		// than this recording.
		b3RecPlayer_SetKeyframePolicy( player, b3RecPlayer_GetKeyframeBudget( player ), 4 );

		b3RecPlayerInfo info = b3RecPlayer_GetInfo( player );
		b3Vec3 recExtents = b3Sub( info.bounds.upperBound, info.bounds.lowerBound );
		ENSURE( recExtents.x > 0.0f && recExtents.y > 0.0f );

		// Build a no-op b3DebugDraw to exercise the draw path headlessly
		b3DebugDraw dd = b3DefaultDebugDraw();
		dd.DrawShapeFcn = RecTestDrawShape;
		dd.drawShapes = true;
		dd.drawingBounds = (b3AABB){ { -1.0e6f, -1.0e6f, -1.0e6f }, { 1.0e6f, 1.0e6f, 1.0e6f } };

		int frames = 0;
		while ( b3RecPlayer_StepFrame( player ) )
		{
			if ( frames % 2 == 0 )
			{
				b3RecPlayer_DrawFrameQueries( player, &dd, -1, -1 );
			}
			frames += 1;
		}
		ENSURE( frames == 12 );
		ENSURE( b3RecPlayer_GetFrame( player ) == 12 );
		ENSURE( b3RecPlayer_IsAtEnd( player ) );
		ENSURE( b3RecPlayer_HasDiverged( player ) == false );
		ENSURE( b3RecPlayer_GetKeyframeBytes( player ) > 0 );

		// Seek back onto the frame 4 keyframe, then skip forward onto the frame 8 keyframe. Each
		// restore rebuilds the compound from the registry, so a ray must still reach its tree and
		// the state hashes must hold through the re-stepped frames.
		int seekTargets[] = { 6, 9 };
		for ( int k = 0; k < 2; ++k )
		{
			b3RecPlayer_SeekFrame( player, seekTargets[k] );
			ENSURE( b3RecPlayer_GetFrame( player ) == seekTargets[k] );

			bool hitCompound = false;
			b3World_CastRay( b3RecPlayer_GetWorldId( player ), (b3Pos){ 30.0f, 10.0f, 0.0f },
							 (b3Vec3){ 0.0f, -20.0f, 0.0f }, b3DefaultQueryFilter(),
							 CompoundHitCastFcn, &hitCompound );
			ENSURE( hitCompound );
		}
		while ( b3RecPlayer_StepFrame( player ) )
		{
		}
		ENSURE( b3RecPlayer_GetFrame( player ) == 12 );
		ENSURE( b3RecPlayer_HasDiverged( player ) == false );

		// The trailing DestroyWorld is an end marker; the world stays valid after end
		ENSURE( b3World_IsValid( b3RecPlayer_GetWorldId( player ) ) );

		// Restart reproduces the same run without reloading the file
		b3RecPlayer_Restart( player );
		ENSURE( b3RecPlayer_GetFrame( player ) == 0 );
		ENSURE( b3RecPlayer_IsAtEnd( player ) == false );

		int frames2 = 0;
		while ( b3RecPlayer_StepFrame( player ) )
		{
			frames2 += 1;
		}
		ENSURE( frames2 == 12 );
		ENSURE( b3RecPlayer_HasDiverged( player ) == false );

		b3DestroyPlayer( player );
	}

	// The state hash only proves the op stream stayed aligned. Read the safety factor back out of
	// the replay world so a value that is written but never restored is caught too.
	{
		b3RecPlayer* player = b3CreatePlayer( recData, recSize, 1 );
		ENSURE( player != NULL );

		// Frame 0 replays the pre-step creates, so the def value is in place
		ENSURE( b3RecPlayer_StepFrame( player ) );
		ENSURE( ReplaySafetyFactor( player, "fastBody" ) == 0.1f );
		ENSURE( ReplaySafetyFactor( player, "dropBody" ) == 0.25f );

		// The setter is injected at frame 6
		while ( b3RecPlayer_StepFrame( player ) )
		{
		}
		ENSURE( ReplaySafetyFactor( player, "fastBody" ) == 0.4f );

		b3DestroyPlayer( player );
	}

	b3DestroyRecording( rec );
	remove( s_recPath );
	return 0;
}

// A transformed hull bakes its transform and non-uniform scale into fresh hull data at create time.
// It must be recorded like any other shape create, else its shape id allocation is invisible to the
// player and every later id drifts. A plain hull created after it would then mismatch on replay.
static int TransformedHullRoundTrip( void )
{
	b3Vec3 pts[8] = {
		{ -1.0f, -1.0f, -1.0f }, { 1.0f, -1.0f, -1.0f }, { 1.0f, 1.0f, -1.0f },
		{ -1.0f, 1.0f, -1.0f },	 { -1.0f, -1.0f, 1.0f }, { 1.0f, -1.0f, 1.0f },
		{ 1.0f, 1.0f, 1.0f },	 { -1.0f, 1.0f, 1.0f },
	};
	b3HullData* hull = b3CreateHull( pts, 8, 8 );
	ENSURE( hull != NULL );

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3World_StartRecording( worldId, rec );

	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;

	// Baked transform with a rotation and non-uniform scale, the path Unreal uses for instanced
	// hulls.
	b3Transform xf = { (b3Vec3){ 0.25f, 0.0f, -0.5f },
					   b3MakeQuatFromAxisAngle( (b3Vec3){ 0.0f, 0.0f, 1.0f }, 0.3f ) };
	b3Vec3 scl = { 1.5f, 0.5f, 2.0f };
	for ( int i = 0; i < 3; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ (float)( i * 3 ), 5.0f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3ShapeId sid = b3CreateTransformedHullShape( bodyId, &shapeDef, hull, xf, scl );
		ENSURE( b3Shape_IsValid( sid ) );
	}

	// A plain hull after the transformed ones: if the transformed creates desynced the id pool,
	// this shape's recorded id would not match what replay allocates and b3ValidateReplay would
	// fail.
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 0.0f, 10.0f, 0.0f };
		b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
		b3ShapeId sid = b3CreateHullShape( bodyId, &shapeDef, hull );
		ENSURE( b3Shape_IsValid( sid ) );
	}

	// Step past the keyframe interval so replay captures a keyframe. That path re-serializes the
	// live world and interns the baked hull, which must already be in the pre-seeded registry.
	for ( int i = 0; i < 20; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	b3DestroyHull( hull );

	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );
	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 4 ) );

	b3DestroyRecording( rec );
	return 0;
}

// Patch the reserved header bytes to nonzero and confirm b3ValidateReplay ignores them.
// Guards a future change that starts validating them or shrinks the header.
static int ReservedHeaderBytes( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_StartRecording( worldId, rec );
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = (b3Pos){ 0.0f, 5.0f, 0.0f };
	b3BodyId bodyId = b3CreateBody( worldId, &bd );
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = 1.0f;
	b3CreateSphereShape( bodyId, &sd, &s );

	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	const uint8_t* recData = b3Recording_GetData( rec );
	int recSize = b3Recording_GetSize( rec );
	ENSURE( recSize >= (int)sizeof( b3RecHeader ) );

	// Patch reserved fields at their byte offsets in b3RecHeader:
	//   byte 11 : reserved  (uint8_t at offset 11)
	//   bytes 16-19 : reserved2 (uint32_t at offset 16)
	//   bytes 20-23 : reserved3 (uint32_t at offset 20)
	uint8_t* patched = (uint8_t*)b3Alloc( (size_t)recSize );
	memcpy( patched, recData, (size_t)recSize );
	patched[11] = 0xAB;
	patched[16] = 0xCD;
	patched[17] = 0xEF;
	patched[18] = 0x12;
	patched[19] = 0x34;
	patched[20] = 0x56;
	patched[21] = 0x78;
	patched[22] = 0x9A;
	patched[23] = 0xBC;
	ENSURE( b3ValidateReplay( patched, recSize, 1 ) );
	b3Free( patched, (size_t)recSize );

	b3DestroyRecording( rec );
	return 0;
}

// A corrupt compound in the geometry registry must fail the replay cleanly. A stale version or a
// wrong kind is rejected when the shape is created and a truncated entry is rejected at load.
static int CorruptCompound( void )
{
	b3CompoundSphereDef sphereDef;
	sphereDef.sphere = (b3Sphere){ { 0.0f, 0.0f, 0.0f }, 1.0f };
	sphereDef.material = b3DefaultSurfaceMaterial();
	b3CompoundDef compoundDef;
	memset( &compoundDef, 0, sizeof( compoundDef ) );
	compoundDef.spheres = &sphereDef;
	compoundDef.sphereCount = 1;
	b3CompoundData* compound = b3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );
	int compoundByteCount = compound->byteCount;

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_StartRecording( worldId, rec );

	b3BodyDef bd = b3DefaultBodyDef();
	b3BodyId groundId = b3CreateBody( worldId, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3CreateBakedCompoundShape( groundId, &sd, compound );

	bd.type = b3_dynamicBody;
	bd.position = (b3Pos){ 0.0f, 3.0f, 0.0f };
	b3BodyId bodyId = b3CreateBody( worldId, &bd );
	b3Sphere s = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3CreateSphereShape( bodyId, &sd, &s );

	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	b3DestroyCompound( compound );

	const uint8_t* recData = b3Recording_GetData( rec );
	int recSize = b3Recording_GetSize( rec );
	ENSURE( b3ValidateReplay( recData, recSize, 1 ) );

	// The registry entry is a kind byte and a 4 byte length, then the blob, which leads with its
	// version
	uint64_t version = B3_COMPOUND_VERSION;
	int blobOffset = -1;
	for ( int i = 5; i + (int)sizeof( version ) <= recSize; ++i )
	{
		if ( memcmp( recData + i, &version, sizeof( version ) ) == 0 )
		{
			blobOffset = i;
			break;
		}
	}
	ENSURE( blobOffset > 0 );
	ENSURE( recData[blobOffset - 5] == (uint8_t)b3_geometryCompound );
	int32_t storedByteCount;
	memcpy( &storedByteCount, recData + blobOffset - 4, sizeof( storedByteCount ) );
	ENSURE( storedByteCount == compoundByteCount );

	uint8_t* patched = (uint8_t*)b3Alloc( (size_t)recSize );

	memcpy( patched, recData, (size_t)recSize );
	patched[blobOffset] ^= 0xFF;
	ENSURE( b3ValidateReplay( patched, recSize, 1 ) == false );

	memcpy( patched, recData, (size_t)recSize );
	int32_t shortByteCount = 8;
	memcpy( patched + blobOffset - 4, &shortByteCount, sizeof( shortByteCount ) );
	ENSURE( b3CreatePlayer( patched, recSize, 1 ) == NULL );

	memcpy( patched, recData, (size_t)recSize );
	int32_t zeroByteCount = 0;
	memcpy( patched + blobOffset - 4, &zeroByteCount, sizeof( zeroByteCount ) );
	ENSURE( b3CreatePlayer( patched, recSize, 1 ) == NULL );

	memcpy( patched, recData, (size_t)recSize );
	patched[blobOffset - 5] = (uint8_t)b3_geometryMesh;
	ENSURE( b3ValidateReplay( patched, recSize, 1 ) == false );

	b3Free( patched, (size_t)recSize );
	b3DestroyRecording( rec );
	return 0;
}

// Geometry that shares a content hash but differs in bytes must dedup exactly. Mirrors the keyframe
// flow that crashed: the seed appends every slot 1:1 (even byte-identical duplicates a hash
// collision left in an already-recorded file), then capture must resolve a live blob back to an
// existing slot without growing the registry. Forces the collision by handing the same hash to
// distinct blobs.
static int GeometryHashCollision( void )
{
	enum
	{
		n = 16
	};
	const uint64_t sharedHash = 0xABCD1234ull;

	b3GeometryRegistry reg = { 0 };

	uint8_t blobA[n];
	uint8_t blobB[n];
	memset( blobA, 0xAA, (size_t)n );
	memset( blobB, 0xBB, (size_t)n );

	// Distinct blobs colliding on the hash must become two entries, not a false dedup.
	uint32_t idA = b3InternGeometry( &reg, b3_geometryHull, sharedHash, blobA, n );
	uint32_t idB = b3InternGeometry( &reg, b3_geometryHull, sharedHash, blobB, n );
	ENSURE( idA != idB );
	ENSURE( reg.entries.count == 2 );

	// Re-interning either blob must find it through the hash chain and never grow the registry,
	// including the one shadowed behind the bucket head. The old single-entry lookup missed the
	// shadowed blob and appended a duplicate, which is exactly what tripped the keyframe assert.
	uint8_t blobA2[n];
	memset( blobA2, 0xAA, (size_t)n );
	ENSURE( b3InternGeometry( &reg, b3_geometryHull, sharedHash, blobA2, n ) == idA );
	ENSURE( reg.entries.count == 2 );

	uint8_t blobB2[n];
	memset( blobB2, 0xBB, (size_t)n );
	ENSURE( b3InternGeometry( &reg, b3_geometryHull, sharedHash, blobB2, n ) == idB );
	ENSURE( reg.entries.count == 2 );

	b3FreeRegistry( &reg );

	// Seed-then-capture: appending byte-identical duplicate slots keeps id == slot index, and a
	// later exact intern still resolves to one of them without appending a new entry.
	b3GeometryRegistry seeded = { 0 };
	uint8_t slot0[n];
	uint8_t slot1[n];
	uint8_t slot2[n];
	memset( slot0, 0xAA, (size_t)n );
	memset( slot1, 0xBB, (size_t)n );
	memset( slot2, 0xAA, (size_t)n ); // duplicate of slot0
	ENSURE( b3AppendGeometry( &seeded, b3_geometryHull, sharedHash, slot0, n ) == 0 );
	ENSURE( b3AppendGeometry( &seeded, b3_geometryHull, sharedHash, slot1, n ) == 1 );
	ENSURE( b3AppendGeometry( &seeded, b3_geometryHull, sharedHash, slot2, n ) == 2 );

	uint8_t live[n];
	memset( live, 0xAA, (size_t)n );
	uint32_t resolved = b3InternGeometry( &seeded, b3_geometryHull, sharedHash, live, n );
	ENSURE( seeded.entries.count == 3 );	  // no growth
	ENSURE( resolved == 0 || resolved == 2 ); // a valid slot index for that content
	ENSURE( seeded.entries.data[resolved].byteCount == n );
	ENSURE( memcmp( seeded.entries.data[resolved].bytes, slot0, (size_t)n ) == 0 );

	b3FreeRegistry( &seeded );
	return 0;
}

// Staged stepping must reveal a mid-stream body at its creation transform. A body created and given
// an impulse in one recorded step is first placed by CreateBody, then displaced by the following
// Step. Atomic replay fuses the two, so the body is only ever seen already moved. Staged replay
// parks between them so the pre-integration pose is drawable. Verify the parked pose is the
// creation transform, that atomic replay does not show it, and that the extra park does not perturb
// the end state.
static int StagedStepCreationPose( void )
{
	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_SetGravity( worldId, (b3Vec3){ 0.0f, -10.0f, 0.0f } );

	b3World_StartRecording( worldId, rec );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	// A few empty steps so the creation lands inside the stream, not at frame 0.
	const int leadFrames = 3;
	for ( int i = 0; i < leadFrames; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	// The creation transform under test. No ground, so the body is the only create and stays
	// ballistic. Components are exact in float so the round-trip pose compares tight.
	const b3Pos spawn = { 1.0, 20.0, -2.0 };
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = spawn;
	b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );

	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	b3CreateSphereShape( bodyId, &shapeDef, &sphere );

	// Impulse along +x so the first integrated step moves the body a visible distance off the
	// spawn.
	b3Body_ApplyLinearImpulseToCenter( bodyId, (b3Vec3){ 5.0f, 0.0f, 0.0f }, true );

	const int creationFrame = leadFrames + 1;
	b3World_Step( worldId, timeStep, subStepCount ); // advances to creationFrame

	const int totalFrames = creationFrame + 3;
	for ( int i = creationFrame; i < totalFrames; ++i )
	{
		b3World_Step( worldId, timeStep, subStepCount );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	const uint8_t* data = b3Recording_GetData( rec );
	int sz = b3Recording_GetSize( rec );

	// Atomic replay fuses the create and its step, so at the creation frame the body is already
	// integrated and displaced along +x. Capture that pose and the final state hash.
	b3RecPlayer* atomic = b3CreatePlayer( data, sz, 1 );
	ENSURE( atomic != NULL );
	b3Pos atomicPose = { 0.0, 0.0, 0.0 };
	while ( !b3RecPlayer_IsAtEnd( atomic ) )
	{
		b3RecPlayer_StepFrame( atomic );
		if ( b3RecPlayer_GetFrame( atomic ) == creationFrame )
		{
			b3BodyId id = b3RecPlayer_GetBodyId( atomic, 0 );
			ENSURE( b3Body_IsValid( id ) );
			atomicPose = b3Body_GetPosition( id );
		}
	}
	ENSURE( b3RecPlayer_GetFrame( atomic ) == totalFrames );
	ENSURE( !b3RecPlayer_HasDiverged( atomic ) );
	ENSURE( atomicPose.x - spawn.x > 0.01 ); // the impulse moved it before it was ever seen
	uint64_t atomicHash = b3HashWorldState( b3GetWorldFromId( b3RecPlayer_GetWorldId( atomic ) ) );
	b3DestroyPlayer( atomic );

	// Staged replay: step forward until the first pre-step park. It must sit at the creation
	// frame's pre-integration state with the new body at exactly its spawn transform.
	b3RecPlayer* staged = b3CreatePlayer( data, sz, 1 );
	ENSURE( staged != NULL );
	while ( !b3RecPlayer_IsAtEnd( staged ) )
	{
		b3RecPlayer_SubStepFrame( staged );
		if ( b3RecPlayer_IsAtPreStep( staged ) )
		{
			break;
		}
	}
	ENSURE( b3RecPlayer_IsAtPreStep( staged ) );
	ENSURE( b3RecPlayer_GetFrame( staged ) ==
			creationFrame - 1 ); // parked before the step, frame not advanced

	b3BodyId stagedId = b3RecPlayer_GetBodyId( staged, 0 );
	ENSURE( b3Body_IsValid( stagedId ) );
	b3Pos parkPose = b3Body_GetPosition( stagedId );
	ENSURE_SMALL( parkPose.x - spawn.x, 1.0e-4 );
	ENSURE_SMALL( parkPose.y - spawn.y, 1.0e-4 );
	ENSURE_SMALL( parkPose.z - spawn.z, 1.0e-4 );

	// Finishing the frame integrates the body, so it leaves the spawn pose on the next advance.
	b3RecPlayer_SubStepFrame( staged );
	ENSURE( b3RecPlayer_GetFrame( staged ) == creationFrame );
	ENSURE( !b3RecPlayer_IsAtPreStep( staged ) );

	// Run staged to the end: the same op stream, so it must land on the atomic end state bit for
	// bit.
	while ( !b3RecPlayer_IsAtEnd( staged ) )
	{
		b3RecPlayer_SubStepFrame( staged );
	}
	ENSURE( b3RecPlayer_GetFrame( staged ) == totalFrames );
	ENSURE( !b3RecPlayer_HasDiverged( staged ) );
	uint64_t stagedHash = b3HashWorldState( b3GetWorldFromId( b3RecPlayer_GetWorldId( staged ) ) );
	ENSURE( stagedHash == atomicHash );
	b3DestroyPlayer( staged );

	b3DestroyRecording( rec );
	return 0;
}

// Shape names are debug only and do not feed the determinism hash, so b3ValidateReplay cannot catch
// a broken name round-trip. Replay through the player and read the names back to prove the def
// field and the ShapeSetName op survive serialization.
static int ShapeNameReplay( void )
{
	const char* names[3] = {
		"def",
		"set",
		"abcdefghijklmnopqrstuvwxyz",
	};

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );

	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_StartRecording( worldId, rec );

	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	// One shape per body so read-back never depends on per-body shape ordering.
	for ( int i = 0; i < 3; ++i )
	{
		b3BodyDef bd = b3DefaultBodyDef();
		bd.type = b3_dynamicBody;
		bd.position = (b3Pos){ 3.0f * (float)i, 5.0f, 0.0f };
		b3BodyId body = b3CreateBody( worldId, &bd );

		b3ShapeDef sd = b3DefaultShapeDef();
		sd.density = 1.0f;
		if ( i != 1 )
		{
			sd.name = names[i];
		}
		b3ShapeId shape = b3CreateSphereShape( body, &sd, &sphere );
		if ( i == 1 )
		{
			b3Shape_SetName( shape, names[i] );
		}
	}

	for ( int i = 0; i < 4; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	const uint8_t* data = b3Recording_GetData( rec );
	int sz = b3Recording_GetSize( rec );

	b3RecPlayer* player = b3CreatePlayer( data, sz, 1 );
	ENSURE( player != NULL );
	while ( b3RecPlayer_StepFrame( player ) )
	{
	}
	ENSURE( b3RecPlayer_HasDiverged( player ) == false );

	// Body ordinals follow creation order in the replayed world.
	for ( int i = 0; i < 3; ++i )
	{
		b3BodyId body = b3RecPlayer_GetBodyId( player, i );
		ENSURE( b3Body_IsValid( body ) );

		b3ShapeId shape;
		ENSURE( b3Body_GetShapes( body, &shape, 1 ) == 1 );
		const char* got = b3Shape_GetName( shape );
		ENSURE( got != NULL );

		int srcLen = (int)strlen( names[i] );
		ENSURE( (int)strlen( got ) == srcLen );
		if ( srcLen > 0 )
		{
			ENSURE( strncmp( got, names[i], (size_t)srcLen ) == 0 );
		}
	}

	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	return 0;
}

// A box sliding across a mesh floor, with the option to swap both geometries and retune a
// per-triangle material part way through. Returns the final state hash so the caller can prove the
// mutations move the simulation. Recording is optional so the same scene serves as the control.
static uint64_t RunGeometryMutatorScene( b3Recording* rec, bool mutate, const b3MeshData* meshA,
										 const b3MeshData* meshB, const b3HullData* swapHull,
										 float swapFriction )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.workerCount = 1;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	if ( rec != NULL )
	{
		b3World_StartRecording( worldId, rec );
	}

	// The mesh body is created first so its ordinal is stable for the read back after replay.
	b3SurfaceMaterial meshMaterials[2] = { b3DefaultSurfaceMaterial(), b3DefaultSurfaceMaterial() };
	meshMaterials[1].friction = 0.05f;

	b3BodyDef meshBodyDef = b3DefaultBodyDef();
	meshBodyDef.type = b3_staticBody;
	b3BodyId meshBodyId = b3CreateBody( worldId, &meshBodyDef );

	b3ShapeDef meshShapeDef = b3DefaultShapeDef();
	meshShapeDef.materials = meshMaterials;
	meshShapeDef.materialCount = 2;
	b3ShapeId meshShapeId =
		b3CreateMeshShape( meshBodyId, &meshShapeDef, meshA, (b3Vec3){ 1.0f, 1.0f, 1.0f } );

	b3BodyDef boxBodyDef = b3DefaultBodyDef();
	boxBodyDef.type = b3_dynamicBody;
	boxBodyDef.position = (b3Pos){ -2.0f, 2.0f, 0.0f };
	boxBodyDef.linearVelocity = (b3Vec3){ 4.0f, 0.0f, 0.0f };
	b3BodyId boxBodyId = b3CreateBody( worldId, &boxBodyDef );

	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3ShapeDef boxShapeDef = b3DefaultShapeDef();
	boxShapeDef.density = 1.0f;
	b3ShapeId boxShapeId = b3CreateHullShape( boxBodyId, &boxShapeDef, &box.base );

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 10; ++i )
	{
		b3World_Step( worldId, timeStep, 4 );
	}

	if ( mutate )
	{
		b3Shape_SetHull( boxShapeId, swapHull );
		b3Shape_SetMesh( meshShapeId, meshB, (b3Vec3){ 1.0f, 1.0f, 1.0f } );

		b3SurfaceMaterial grippy = b3DefaultSurfaceMaterial();
		grippy.friction = swapFriction;
		b3Shape_SetMeshMaterial( meshShapeId, grippy, 1 );
	}

	for ( int i = 0; i < 30; ++i )
	{
		b3World_Step( worldId, timeStep, 4 );
	}

	uint64_t hash = b3HashWorldState( b3GetWorldFromId( worldId ) );

	if ( rec != NULL )
	{
		b3World_StopRecording( worldId );
	}
	b3DestroyWorld( worldId );

	return hash;
}

// Swapping a shape's hull or mesh, or retuning one of its per-triangle materials, is a world
// mutation like any other and has to ride the stream. The geometry pair interns into the registry
// at the record site so replay rebuilds the same shape instead of running on the geometry it was
// created with. The control run proves the mutations move the simulation, so the state hash gate
// has teeth, and the read back covers each op on its own where dynamics alone would not.
static int GeometryMutatorReplay( void )
{
	// Two flat floors with different triangulations, both carrying two material slots so the
	// material index stays live across the swap.
	b3MeshData* meshA = b3CreateGridMesh( 8, 8, 2.0f, 2, false );
	ENSURE( meshA != NULL );
	b3MeshData* meshB = b3CreateGridMesh( 12, 12, 1.5f, 2, false );
	ENSURE( meshB != NULL );
	ENSURE( meshA->triangleCount != meshB->triangleCount );

	b3BoxHull swapHull = b3MakeBoxHull( 0.25f, 1.5f, 0.25f );
	const float swapFriction = 0.95f;

	uint64_t controlHash =
		RunGeometryMutatorScene( NULL, false, meshA, meshB, &swapHull.base, swapFriction );

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );
	uint64_t mutatedHash =
		RunGeometryMutatorScene( rec, true, meshA, meshB, &swapHull.base, swapFriction );

	// Without this the replay gate below could pass on a recording that never carried the ops.
	ENSURE( mutatedHash != controlHash );

	const uint8_t* data = b3Recording_GetData( rec );
	int size = b3Recording_GetSize( rec );
	ENSURE( size > 0 );

	ENSURE( b3ValidateReplay( data, size, 1 ) );
	ENSURE( b3ValidateReplay( data, size, 4 ) );

	b3RecPlayer* player = b3CreatePlayer( data, size, 1 );
	ENSURE( player != NULL );
	while ( b3RecPlayer_StepFrame( player ) )
	{
	}
	ENSURE( b3RecPlayer_HasDiverged( player ) == false );

	// Body ordinals follow creation order in the replayed world.
	b3BodyId replayMeshBody = b3RecPlayer_GetBodyId( player, 0 );
	b3BodyId replayBoxBody = b3RecPlayer_GetBodyId( player, 1 );
	ENSURE( b3Body_IsValid( replayMeshBody ) && b3Body_IsValid( replayBoxBody ) );

	b3ShapeId replayMeshShape;
	ENSURE( b3Body_GetShapes( replayMeshBody, &replayMeshShape, 1 ) == 1 );
	b3ShapeId replayBoxShape;
	ENSURE( b3Body_GetShapes( replayBoxBody, &replayBoxShape, 1 ) == 1 );

	const b3HullData* replayHull = b3Shape_GetHull( replayBoxShape );
	ENSURE( replayHull != NULL );
	ENSURE( replayHull->hash == swapHull.base.hash );

	b3Mesh replayMesh = b3Shape_GetMesh( replayMeshShape );
	ENSURE( replayMesh.data != NULL );
	ENSURE( replayMesh.data->hash == meshB->hash );
	ENSURE( replayMesh.data->triangleCount == meshB->triangleCount );

	b3SurfaceMaterial replayMaterial = b3Shape_GetMeshSurfaceMaterial( replayMeshShape, 1 );
	ENSURE( replayMaterial.friction == swapFriction );

	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	b3DestroyMesh( meshA );
	b3DestroyMesh( meshB );
	return 0;
}

// The snapshot restores into a fresh world with no move events, so a body put to sleep before the
// first replayed step must not use the move index it had when recording started. Issue #197.
static int SleepAfterRestore( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );

	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3BodyId bodyIds[16];
	for ( int i = 0; i < 16; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 2.0f * i, 10.0f, 0.0f };
		bodyIds[i] = b3CreateBody( worldId, &bodyDef );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3CreateSphereShape( bodyIds[i], &shapeDef, &sphere );
	}

	b3World_Step( worldId, 1.0f / 60.0f, 4 );

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );
	b3World_StartRecording( worldId, rec );
	b3Body_SetAwake( bodyIds[15], false );
	b3World_Step( worldId, 1.0f / 60.0f, 4 );
	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );

	ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );

	b3DestroyRecording( rec );
	return 0;
}

// A wagon drives across two ground bodies while steering and then brakes. The tire joints are
// created as the wheels land, moved each step, rebuilt where the ground body changes and given a
// new brake force, so every tire joint op and its state in the keyframes is replayed.
static int TireJointReplay( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.workerCount = 1;
	b3WorldId worldId = b3CreateWorld( &worldDef );

	for ( int i = 0; i < 2; ++i )
	{
		b3BodyDef groundDef = b3DefaultBodyDef();
		groundDef.position = (b3Pos){ i == 0 ? -45.0f : 55.0f, -1.0f, 0.0f };
		b3BodyId groundId = b3CreateBody( worldId, &groundDef );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3BoxHull box = b3MakeBoxHull( 50.0f, 1.0f, 50.0f );
		b3CreateHullShape( groundId, &shapeDef, &box.base );
	}

	WagonDef wagonDef = GetDefaultWagonDef();
	wagonDef.position = (b3Pos){ 1.0f, 0.1f, 0.0f };
	Wagon wagon = CreateWagon( worldId, &wagonDef );

	b3Recording* rec = b3CreateRecording( 0 );
	ENSURE( rec != NULL );
	b3World_StartRecording( worldId, rec );

	float timeStep = 1.0f / 60.0f;
	int stepCount = 300;
	b3BodyId firstGround = b3_nullBodyId;
	bool groundChanged = false;
	WagonInput input = { e_wagonTrot, 0.0f, false };
	for ( int i = 0; i < stepCount; ++i )
	{
		input.steer = i < 120 ? 0.1f : -0.1f;
		if ( i >= 240 )
		{
			input.gait = e_wagonHalt;
			input.brake = true;
		}

		UpdateWagon( &wagon, input, timeStep );
		b3World_Step( worldId, timeStep, 4 );
		UpdateWagonResults( &wagon, timeStep );

		b3BodyId groundId = wagon.wheels[e_wagonRearLeft].groundId;
		if ( B3_IS_NULL( firstGround ) )
		{
			firstGround = groundId;
		}
		groundChanged = groundChanged || ( B3_IS_NON_NULL( groundId ) && B3_ID_EQUALS( groundId, firstGround ) == false );
	}

	ENSURE( B3_IS_NON_NULL( firstGround ) );
	ENSURE( groundChanged );
	ENSURE( b3TireJoint_GetBrakeForce( wagon.wheels[e_wagonRearLeft].jointId ) > 0.0f );

	b3World_StopRecording( worldId );
	DestroyWagon( &wagon );
	b3DestroyWorld( worldId );

	const uint8_t* data = b3Recording_GetData( rec );
	int size = b3Recording_GetSize( rec );
	ENSURE( size > 0 );

	ENSURE( b3ValidateReplay( data, size, 1 ) );
	ENSURE( b3ValidateReplay( data, size, 4 ) );

	// Keyframes hold the tire joints mid drive, so a seek restores them from the snapshot
	b3RecPlayer* player = b3CreatePlayer( data, size, 1 );
	ENSURE( player != NULL );
	b3RecPlayer_SetKeyframePolicy( player, b3RecPlayer_GetKeyframeBudget( player ), 30 );
	while ( b3RecPlayer_StepFrame( player ) )
	{
	}
	ENSURE( b3RecPlayer_GetFrame( player ) == stepCount );
	ENSURE( b3RecPlayer_HasDiverged( player ) == false );

	int seekTargets[] = { 95, 200, 250 };
	for ( int k = 0; k < 3; ++k )
	{
		b3RecPlayer_SeekFrame( player, seekTargets[k] );
		ENSURE( b3RecPlayer_GetFrame( player ) == seekTargets[k] );
		while ( b3RecPlayer_StepFrame( player ) )
		{
		}
		ENSURE( b3RecPlayer_HasDiverged( player ) == false );
	}

	b3DestroyPlayer( player );
	b3DestroyRecording( rec );
	return 0;
}

// Buoyancy is the expensive per shape call users want to spread across threads. Each task owns a
// disjoint set of bodies, so the force sums stay in program order per body and the run matches a
// serial one bit for bit. The recording then holds the calls in whatever order the threads won the
// lock, and replay must still reproduce every state hash.
#define THREADED_BUOYANCY_BODY_COUNT 96
#define THREADED_BUOYANCY_TASK_COUNT 4
#define THREADED_BUOYANCY_STEP_COUNT 90

typedef struct ThreadedBuoyancyTask
{
	const b3BodyId* bodyIds;
	int taskIndex;
} ThreadedBuoyancyTask;

static void ApplyBuoyancyToBody( b3BodyId bodyId )
{
	b3ShapeId shapeIds[2];
	int shapeCount = b3Body_GetShapes( bodyId, shapeIds, 2 );
	for ( int i = 0; i < shapeCount; ++i )
	{
		b3Shape_ApplyBuoyancy( shapeIds[i], (b3Vec3){ 0.0f, 1.0f, 0.0f }, (b3Pos){ 0.0f, 2.0f, 0.0f }, 2.0f,
							   (b3Vec3){ 0.5f, 0.0f, 0.0f }, 2.0f, 2.0f, false );
	}
}

static void ThreadedBuoyancyTaskFcn( void* context )
{
	ThreadedBuoyancyTask* task = context;
	for ( int i = task->taskIndex; i < THREADED_BUOYANCY_BODY_COUNT; i += THREADED_BUOYANCY_TASK_COUNT )
	{
		ApplyBuoyancyToBody( task->bodyIds[i] );
	}
}

static int RunThreadedBuoyancy( b3Scheduler* scheduler, b3Recording* rec, b3WorldTransform* transforms )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld( &worldDef );
	b3World_StartRecording( worldId, rec );

	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Pos){ 0.0f, -4.0f, 0.0f };
	b3BodyId groundId = b3CreateBody( worldId, &groundDef );
	b3BoxHull groundBox = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3ShapeDef groundShapeDef = b3DefaultShapeDef();
	b3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );

	b3Sphere sphere = { b3Vec3_zero, 0.4f };
	b3Capsule capsule = { { -0.4f, 0.0f, 0.0f }, { 0.4f, 0.0f, 0.0f }, 0.25f };
	b3BoxHull box = b3MakeBoxHull( 0.4f, 0.3f, 0.5f );
	b3BoxHull cabin = b3MakeOffsetBoxHull( 0.2f, 0.2f, 0.2f, (b3Vec3){ 0.0f, 0.5f, 0.0f } );
	float densities[] = { 0.5f, 1.0f, 1.5f, 3.0f };

	b3BodyId bodyIds[THREADED_BUOYANCY_BODY_COUNT];
	for ( int i = 0; i < THREADED_BUOYANCY_BODY_COUNT; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ -7.5f + 1.5f * ( i % 11 ), 1.0f + 1.2f * ( i / 11 ), -0.3f * ( i % 5 ) };
		bodyDef.rotation = b3MakeQuatFromAxisAngle( b3Normalize( (b3Vec3){ 1.0f, 2.0f, 3.0f } ), 0.37f * i );
		bodyIds[i] = b3CreateBody( worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = densities[i % 4];

		switch ( i % 3 )
		{
			case 0:
				b3CreateSphereShape( bodyIds[i], &shapeDef, &sphere );
				break;
			case 1:
				b3CreateCapsuleShape( bodyIds[i], &shapeDef, &capsule );
				break;
			default:
				b3CreateHullShape( bodyIds[i], &shapeDef, &box.base );
				break;
		}

		if ( i % 7 == 0 )
		{
			b3CreateHullShape( bodyIds[i], &shapeDef, &cabin.base );
		}
	}

	ThreadedBuoyancyTask tasks[THREADED_BUOYANCY_TASK_COUNT];
	for ( int i = 0; i < THREADED_BUOYANCY_TASK_COUNT; ++i )
	{
		tasks[i] = (ThreadedBuoyancyTask){ bodyIds, i };
	}

	for ( int step = 0; step < THREADED_BUOYANCY_STEP_COUNT; ++step )
	{
		if ( scheduler != NULL )
		{
			b3ResetScheduler( scheduler );
			void* userTasks[THREADED_BUOYANCY_TASK_COUNT];
			for ( int i = 0; i < THREADED_BUOYANCY_TASK_COUNT; ++i )
			{
				userTasks[i] = b3SchedulerEnqueueTask( ThreadedBuoyancyTaskFcn, tasks + i, scheduler, b3_taskSolver );
			}
			for ( int i = 0; i < THREADED_BUOYANCY_TASK_COUNT; ++i )
			{
				b3SchedulerFinishTask( userTasks[i], scheduler );
			}
		}
		else
		{
			for ( int i = 0; i < THREADED_BUOYANCY_TASK_COUNT; ++i )
			{
				ThreadedBuoyancyTaskFcn( tasks + i );
			}
		}

		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	for ( int i = 0; i < THREADED_BUOYANCY_BODY_COUNT; ++i )
	{
		transforms[i] = b3Body_GetTransform( bodyIds[i] );
	}

	b3World_StopRecording( worldId );
	b3DestroyWorld( worldId );
	return 0;
}

static int ThreadedBuoyancy( void )
{
	b3WorldTransform serial[THREADED_BUOYANCY_BODY_COUNT];
	b3Recording* serialRec = b3CreateRecording( 0 );
	ENSURE( RunThreadedBuoyancy( NULL, serialRec, serial ) == 0 );
	ENSURE( b3ValidateReplay( b3Recording_GetData( serialRec ), b3Recording_GetSize( serialRec ), 1 ) );
	b3DestroyRecording( serialRec );

	b3Scheduler* scheduler = b3CreateScheduler( THREADED_BUOYANCY_TASK_COUNT );

	for ( int repeat = 0; repeat < 4; ++repeat )
	{
		b3WorldTransform threaded[THREADED_BUOYANCY_BODY_COUNT];
		b3Recording* rec = b3CreateRecording( 0 );
		ENSURE( RunThreadedBuoyancy( scheduler, rec, threaded ) == 0 );

		for ( int i = 0; i < THREADED_BUOYANCY_BODY_COUNT; ++i )
		{
			ENSURE( memcmp( &threaded[i].p, &serial[i].p, sizeof( b3Pos ) ) == 0 );
			ENSURE( memcmp( &threaded[i].q, &serial[i].q, sizeof( b3Quat ) ) == 0 );
		}

		ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 1 ) );
		ENSURE( b3ValidateReplay( b3Recording_GetData( rec ), b3Recording_GetSize( rec ), 4 ) );
		b3DestroyRecording( rec );
	}

	b3DestroyScheduler( scheduler );
	return 0;
}

int RecordingTest( void )
{
	RUN_SUBTEST( SleepAfterRestore );
	RUN_SUBTEST( GeometryHashCollision );
	RUN_SUBTEST( ShapeNameReplay );
	RUN_SUBTEST( SphereRoundTrip );
	RUN_SUBTEST( EmptyWorldRoundTrip );
	RUN_SUBTEST( HullDedup );
	RUN_SUBTEST( MidStreamNoContacts );
	RUN_SUBTEST( MidStreamContacts );
	RUN_SUBTEST( CrossWidthReplay );
	RUN_SUBTEST( StagedStepCreationPose );
	RUN_SUBTEST( ScrubBackward );
	RUN_SUBTEST( SeekWithHull );
	RUN_SUBTEST( DebugShapeCallbacks );
	RUN_SUBTEST( PlayerAccessors );
	RUN_SUBTEST( KeyframeHandleReuse );
	RUN_SUBTEST( QueryReplay );
	RUN_SUBTEST( TaggedQuery );
	RUN_SUBTEST( TransformedHullRoundTrip );
	RUN_SUBTEST( GeometryMutatorReplay );
	RUN_SUBTEST( AllOps );
	RUN_SUBTEST( TireJointReplay );
	RUN_SUBTEST( ReservedHeaderBytes );
	RUN_SUBTEST( CorruptCompound );
	RUN_SUBTEST( ThreadedBuoyancy );
	return 0;
}
