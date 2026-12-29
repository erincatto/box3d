// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( _MSC_VER ) && !defined( _CRT_SECURE_NO_WARNINGS )
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "benchmarks.h"
#include "mesh_benchmark.h"
#include "utils.h"

#ifdef BOX3D_INTERNAL_BENCHMARKS
#include "sat_benchmark.h"
#endif

#include "box3d/box3d.h"
#include "box3d/constants.h"
#include "box3d/math_functions.h"

#include <assert.h>
#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef TRACY_ENABLE
#include <tracy/TracyC.h>
#endif

#define ARRAY_COUNT( A ) (int)( sizeof( A ) / sizeof( A[0] ) )
#define MAYBE_UNUSED( x ) ( (void)( x ) )

typedef void CapacityFcn( b3Capacity* capacity );
typedef void CreateFcn( b3WorldId worldId );
typedef void DestroyFcn( void );
typedef void StepFcn( b3WorldId worldId, int stepCount );

typedef struct Benchmark
{
	const char* name;
	CapacityFcn* capacityFcn;
	CreateFcn* createFcn;
	DestroyFcn* destroyFcn;
	StepFcn* stepFcn;
	int totalStepCount;
} Benchmark;

static void MinProfile( b3Profile* p1, const b3Profile* p2 )
{
	p1->step = b3MinFloat( p1->step, p2->step );
	p1->pairs = b3MinFloat( p1->pairs, p2->pairs );
	p1->collide = b3MinFloat( p1->collide, p2->collide );
	p1->constraints = b3MinFloat( p1->constraints, p2->constraints );
	p1->transforms = b3MinFloat( p1->transforms, p2->transforms );
	p1->refit = b3MinFloat( p1->refit, p2->refit );
	p1->sleepIslands = b3MinFloat( p1->sleepIslands, p2->sleepIslands );
}

// Match a name=value option in either its short or long spelling. Returns the value or NULL.
static const char* MatchValue( const char* arg, const char* shortName, const char* longName )
{
	size_t n = strlen( shortName );
	if ( strncmp( arg, shortName, n ) == 0 )
	{
		return arg + n;
	}
	n = strlen( longName );
	if ( strncmp( arg, longName, n ) == 0 )
	{
		return arg + n;
	}
	return NULL;
}

// Distinguish a numeric benchmark index from a name. Empty string is not numeric.
static bool IsAllDigits( const char* s )
{
	if ( *s == 0 )
	{
		return false;
	}
	for ( ; *s != 0; ++s )
	{
		if ( isdigit( (unsigned char)*s ) == 0 )
		{
			return false;
		}
	}
	return true;
}

static bool EqualsIgnoreCase( const char* a, const char* b )
{
	while ( *a != 0 && *b != 0 )
	{
		if ( tolower( (unsigned char)*a ) != tolower( (unsigned char)*b ) )
		{
			return false;
		}
		++a;
		++b;
	}
	return *a == *b;
}

static int FindBenchmark( const Benchmark* benchmarks, int count, const char* name )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( EqualsIgnoreCase( benchmarks[i].name, name ) )
		{
			return i;
		}
	}
	return -1;
}

#ifdef BOX3D_INTERNAL_BENCHMARKS
// GJK versus SAT on hull pairs held inside the speculative margin. Reports the min time per query over the runs.
static void RunSatBenchmarks( int runCount )
{
#ifdef NDEBUG
	int repeatCount = 20;
#else
	int repeatCount = 1;
#endif

	printf( "benchmark: sat, pairs = %d, repeats = %d, simd width = %d\n", SAT_PAIR_COUNT, repeatCount, GetSimdWidth() );
	printf( "time per query (us), sat full has the inscribed sphere bound disabled\n" );
	printf( "%-20s %10s %10s %10s %10s\n", "pair", "gjk cold", "gjk warm", "sat", "sat full" );

	for ( int typeA = 0; typeA < satHull_count; ++typeA )
	{
		for ( int typeB = typeA; typeB < satHull_count; ++typeB )
		{
			SatBenchmarkData* data = CreateSatBenchmark( (SatHullType)typeA, (SatHullType)typeB );

			float coldMs = FLT_MAX;
			float warmMs = FLT_MAX;
			float satMs = FLT_MAX;
			float fullMs = FLT_MAX;
			int queryCount = 0;
			int earlyReturnCount = 0;

			for ( int runIndex = 0; runIndex < runCount; ++runIndex )
			{
				EnableSatInscribedSphere( data, true );
				SatBenchmarkResult cold = RunSatBenchmark( data, repeatCount, false );
				SatBenchmarkResult warm = RunSatBenchmark( data, repeatCount, true );

				EnableSatInscribedSphere( data, false );
				SatBenchmarkResult full = RunSatBenchmark( data, repeatCount, false );

				coldMs = b3MinFloat( coldMs, cold.distanceMs );
				warmMs = b3MinFloat( warmMs, warm.distanceMs );
				satMs = b3MinFloat( satMs, b3MinFloat( cold.satMs, warm.satMs ) );
				fullMs = b3MinFloat( fullMs, full.satMs );
				queryCount = cold.queryCount;
				earlyReturnCount += cold.earlyReturnCount + full.earlyReturnCount;
			}

			char name[32];
			snprintf( name, sizeof( name ), "%s/%s", GetSatHullName( (SatHullType)typeA ), GetSatHullName( (SatHullType)typeB ) );

			float scale = 1000.0f / queryCount;
			printf( "%-20s %10.3f %10.3f %10.3f %10.3f\n", name, scale * coldMs, scale * warmMs, scale * satMs,
					scale * fullMs );

			if ( earlyReturnCount > 0 || data->maxPlacementError > 0.01f * data->targetDistance )
			{
				printf( "  warning: early returns = %d, max placement error = %g\n", earlyReturnCount,
						data->maxPlacementError );
			}

			DestroySatBenchmark( data );
		}
	}

	printf( "\n" );
}
#endif

static void PrintBenchmarks( const Benchmark* benchmarks, int count )
{
	printf( "Registered benchmarks:\n" );
	for ( int i = 0; i < count; ++i )
	{
		printf( "  %2d  %s\n", i, benchmarks[i].name );
	}
}

// Benchmark application. On Windows use CPU affinity to avoid SMT siblings, cross-CCD
// traffic, efficiency cores, and OS/DPC noise on CCD0 (0x5555 = CCD0 physical cores,
// 0x55550000 = CCD1 physical cores on a 16-core dual-CCD CPU).
// For repeatable timings pin clocks to base frequency on the active power plan: set Min and
// Max processor state to 100% (prevents downclocking) and disable boost directly:
//   powercfg /setacvalueindex SCHEME_CURRENT SUB_PROCESSOR PERFBOOSTMODE 0
//   powercfg /setactive SCHEME_CURRENT

// Run all benchmarks with 1 to 8 threads.
// start /affinity 0x55550000 .\build\bin\Release\benchmark.exe -t=8

// Run all benchmarks with 4 workers only.
// start /affinity 0x55550000 .\build\bin\Release\benchmark.exe -t=4 -w=4

// List the registered benchmarks.
// .\build\bin\Release\benchmark.exe -l

// Run a single benchmark by name with 4 workers.
// start /affinity 0x55550000 .\build\bin\Release\benchmark.exe -t=4 -w=4 --benchmark=many_pyramids -r=5

// Run benchmark 3 with 4 workers and repeat 20 times. Record the step times.
// start /affinity 0x55550000 .\build\bin\Release\benchmark.exe -t=4 -w=4 -b=3 -r=20 -s

// Run benchmark 3 with 4 workers and run once. Disable continuous collision. Record the step times.
// start /affinity 0x55550000 .\build\bin\Release\benchmark.exe -t=4 -w=4 -b=3 -r=1 -nc -s

// Compare GJK and SAT on hull pairs in the speculative regime. Static Box3D only.
// start /affinity 0x55550000 .\build\bin\Release\benchmark.exe --sat -r=5

// Time mesh creation.
// start /affinity 0x55550000 .\build\bin\Release\benchmark.exe --mesh -r=5

int main( int argc, char** argv )
{
#ifdef TRACY_ENABLE
	___tracy_startup_profiler();
#endif

	Benchmark benchmarks[] = {
		{ "buoyancy", GetBuoyancyCapacity, CreateBuoyancy, NULL, StepBuoyancy, 600 },
		{ "convex_pile", GetConvexPileCapacity, CreateConvexPile, NULL, NULL, 500 },
		{ "joint_grid", NULL, CreateJointGrid, NULL, NULL, 100 },
		{ "junkyard", GetJunkyardCapacity, CreateJunkyard, NULL, StepJunkyard, 500 },
		{ "large_pyramid", NULL, CreateLargePyramid, NULL, NULL, 200 },
		{ "large_world", GetLargeWorldCapacity, CreateLargeWorld, NULL, StepLargeWorld, 500 },
		{ "many_pyramids", NULL, CreateManyPyramids, NULL, NULL, 100 },
		{ "mesh_drop", NULL, CreateMeshDropBenchmark, DestroyMeshDropBenchmark, NULL, 170 },
		{ "rain", GetRainCapacity, CreateRain, DestroyRain, StepRain, 400 },
		{ "sleep", GetSleepCapacity, CreateSleep, NULL, StepSleep, 300 },
		{ "spinner", GetSpinnerCapacity, CreateSpinner, DestroySpinner, NULL, 800 },
		{ "trees100", NULL, CreateTrees100, DestroyTrees, NULL, 500 },
		{ "trees50", NULL, CreateTrees50, DestroyTrees, NULL, 500 },
		{ "trees25", NULL, CreateTrees25, DestroyTrees, NULL, 500 },
		{ "trees100hf", NULL, CreateTrees100HeightField, DestroyTrees, NULL, 500 },
		{ "trees50hf", NULL, CreateTrees50HeightField, DestroyTrees, NULL, 500 },
		{ "trees25hf", NULL, CreateTrees25HeightField, DestroyTrees, NULL, 500 },
		{ "village", GetVillageCapacity, CreateVillage, DestroyVillage, StepVillage, VILLAGE_STEP_COUNT },
		{ "washer", GetWasherCapacity, CreateWasher, NULL, NULL, 1000 },
		//{ "smash", CreateSmash, NULL, 300 },
		//{ "tumbler", CreateTumbler, NULL, 750 },
	};

	int benchmarkCount = ARRAY_COUNT( benchmarks );

	int maxSteps = benchmarks[0].totalStepCount;
	for ( int i = 1; i < benchmarkCount; ++i )
	{
		maxSteps = b3MaxInt( maxSteps, benchmarks[i].totalStepCount );
	}

	b3Profile maxProfile = {
		.step = FLT_MAX,
		.pairs = FLT_MAX,
		.collide = FLT_MAX,
		.solve = FLT_MAX,
		.solverSetup = FLT_MAX,
		.constraints = FLT_MAX,
		.prepareConstraints = FLT_MAX,
		.integrateVelocities = FLT_MAX,
		.warmStart = FLT_MAX,
		.solveImpulses = FLT_MAX,
		.integratePositions = FLT_MAX,
		.relaxImpulses = FLT_MAX,
		.restitution = FLT_MAX,
		.storeImpulses = FLT_MAX,
		.splitIslands = FLT_MAX,
		.transforms = FLT_MAX,
		.hitEvents = FLT_MAX,
		.refit = FLT_MAX,
		.bullets = FLT_MAX,
		.sleepIslands = FLT_MAX,
	};

	b3Profile* profiles = malloc( maxSteps * sizeof( b3Profile ) );
	for ( int i = 0; i < maxSteps; ++i )
	{
		profiles[i] = maxProfile;
	}

	int maxThreadCount = GetNumberOfCores();
	int runCount = 4;
	int singleBenchmark = -1;
	int singleWorkerCount = -1;
	b3Counters counters = { 0 };
	bool enableContinuous = true;
	bool recordStepTimes = false;
	bool runSat = false;
	bool runMesh = false;
	const char* meshCase = NULL;
	int simdWidth = 0;

	assert( maxThreadCount <= B3_MAX_WORKERS );

	for ( int i = 1; i < argc; ++i )
	{
		const char* arg = argv[i];
		const char* value;
		if ( ( value = MatchValue( arg, "-t=", "--threads=" ) ) != NULL )
		{
			int threadCount = atoi( value );
			maxThreadCount = b3ClampInt( threadCount, 1, maxThreadCount );
		}
		else if ( ( value = MatchValue( arg, "-b=", "--benchmark=" ) ) != NULL )
		{
			// Accept an index for backward compatibility, otherwise an exact name
			if ( IsAllDigits( value ) )
			{
				singleBenchmark = b3ClampInt( atoi( value ), 0, benchmarkCount - 1 );
			}
			else
			{
				singleBenchmark = FindBenchmark( benchmarks, benchmarkCount, value );
				if ( singleBenchmark == -1 )
				{
					printf( "No benchmark named \"%s\"\n", value );
					PrintBenchmarks( benchmarks, benchmarkCount );
					exit( 1 );
				}
			}
		}
		else if ( ( value = MatchValue( arg, "-w=", "--workers=" ) ) != NULL )
		{
			singleWorkerCount = atoi( value );
		}
		else if ( ( value = MatchValue( arg, "-r=", "--repeats=" ) ) != NULL )
		{
			runCount = b3ClampInt( atoi( value ), 1, 1000 );
		}
		else if ( strcmp( arg, "-nc" ) == 0 || strcmp( arg, "--no-continuous" ) == 0 )
		{
			enableContinuous = false;
			printf( "Continuous disabled\n" );
		}
		else if ( strcmp( arg, "-s" ) == 0 || strcmp( arg, "--record-steps" ) == 0 )
		{
			recordStepTimes = true;
		}
		else if ( strcmp( arg, "-sat" ) == 0 || strcmp( arg, "--sat" ) == 0 )
		{
#ifdef BOX3D_INTERNAL_BENCHMARKS
			runSat = true;
#else
			printf( "The SAT benchmark requires static linkage\n" );
			exit( 1 );
#endif
		}
		else if ( ( value = MatchValue( arg, "-mesh=", "--mesh=" ) ) != NULL )
		{
			runMesh = true;
			meshCase = value;
		}
		else if ( strcmp( arg, "-mesh" ) == 0 || strcmp( arg, "--mesh" ) == 0 )
		{
			runMesh = true;
		}
		else if ( ( value = MatchValue( arg, "-simd=", "--simd-width=" ) ) != NULL )
		{
			simdWidth = atoi( value );
			if ( simdWidth != 4 && simdWidth != 8 )
			{
				printf( "The SIMD width must be 4 or 8\n" );
				exit( 1 );
			}

#ifndef BOX3D_INTERNAL_BENCHMARKS
			printf( "Forcing the SIMD width requires static linkage\n" );
			exit( 1 );
#endif
		}
		else if ( strcmp( arg, "-l" ) == 0 || strcmp( arg, "--list" ) == 0 )
		{
			PrintBenchmarks( benchmarks, benchmarkCount );
			exit( 0 );
		}
		else if ( strcmp( arg, "-h" ) == 0 || strcmp( arg, "--help" ) == 0 )
		{
			printf( "Usage\n"
					"-t, --threads=<integer>: the maximum number of threads to use\n"
					"-b, --benchmark=<index|name>: run a single benchmark by index or name\n"
					"-w, --workers=<integer>: run a single worker count\n"
					"-r, --repeats=<integer>: number of repeats (default is 4)\n"
					"-nc, --no-continuous: disable continuous collision\n"
					"-s, --record-steps: record step times\n"
					"-sat, --sat: compare GJK and SAT on hull pairs, then exit\n"
					"-mesh, --mesh[=<case>]: time b3CreateMesh on several meshes, or one case, then exit\n"
					"-simd, --simd-width=<4|8>: force the SIMD width (static Box3D only)\n"
					"-l, --list: list the registered benchmarks\n"
					"-h, --help: print this help\n" );
			exit( 0 );
		}
		else
		{
			printf( "Unknown option \"%s\", use -h for help\n", arg );
		}
	}

	if ( singleWorkerCount != -1 )
	{
		singleWorkerCount = b3ClampInt( singleWorkerCount, 1, maxThreadCount );
	}

#ifdef BOX3D_INTERNAL_BENCHMARKS
	if ( simdWidth != 0 )
	{
		SetSimdWidth( simdWidth );
	}

	if ( runSat )
	{
		RunSatBenchmarks( runCount );
		free( profiles );
		return 0;
	}
#endif

	if ( runMesh )
	{
		RunMeshBenchmarks( runCount, meshCase );
		free( profiles );
		return 0;
	}

	printf( "Starting benchmarks\n" );
	printf( "======================================\n" );
#ifdef BOX3D_INTERNAL_BENCHMARKS
	printf( "simd width = %d\n", GetSimdWidth() );
#endif

	for ( int benchmarkIndex = 0; benchmarkIndex < benchmarkCount; ++benchmarkIndex )
	{
		if ( singleBenchmark != -1 && benchmarkIndex != singleBenchmark )
		{
			continue;
		}

#ifdef NDEBUG
		int stepCount = benchmarks[benchmarkIndex].totalStepCount;
#else
		int stepCount = 10;
#endif

		Benchmark* benchmark = benchmarks + benchmarkIndex;

		bool countersAcquired = false;

		printf( "benchmark: %s, steps = %d\n", benchmarks[benchmarkIndex].name, stepCount );

		float minTime[B3_MAX_WORKERS] = { 0 };

		for ( int threadCount = 1; threadCount <= maxThreadCount; ++threadCount )
		{
			if ( singleWorkerCount != -1 && singleWorkerCount != threadCount )
			{
				continue;
			}

			printf( "thread count: %d\n", threadCount );

			for ( int runIndex = 0; runIndex < runCount; ++runIndex )
			{
				b3WorldDef worldDef = b3DefaultWorldDef();
				worldDef.enableContinuous = enableContinuous;
				worldDef.workerCount = threadCount;

				if (benchmark->capacityFcn != NULL)
				{
					benchmark->capacityFcn( &worldDef.capacity );
				}

				b3WorldId worldId = b3CreateWorld( &worldDef );

				benchmark->createFcn( worldId );

				float timeStep = 1.0f / 60.0f;
				int subStepCount = 4;

				// Initial step can be expensive and skew benchmark
				if ( benchmark->stepFcn != NULL )
				{
					benchmark->stepFcn( worldId, 0 );
				}

				assert( stepCount <= maxSteps );

				b3World_Step( worldId, timeStep, subStepCount );
\
				b3Profile profile = b3World_GetProfile( worldId );
				MinProfile( profiles + 0, &profile );

				uint64_t ticks = b3GetTicks();

				for ( int stepIndex = 1; stepIndex < stepCount; ++stepIndex )
				{
					if ( benchmark->stepFcn != NULL )
					{
						benchmark->stepFcn( worldId, stepIndex );
					}

					b3World_Step( worldId, timeStep, subStepCount );
\
					profile = b3World_GetProfile( worldId );
					MinProfile( profiles + stepIndex, &profile );
				}

				float ms = b3GetMilliseconds( ticks );
				printf( "run %d : %g (ms)\n", runIndex, ms );

				if ( runIndex == 0 )
				{
					minTime[threadCount - 1] = ms;
				}
				else
				{
					minTime[threadCount - 1] = b3MinFloat( minTime[threadCount - 1], ms );
				}

				if ( countersAcquired == false )
				{
					counters = b3World_GetCounters( worldId );
					countersAcquired = true;
				}

				if ( benchmark->destroyFcn != NULL )
				{
					benchmark->destroyFcn();
				}

				b3DestroyWorld( worldId );
			}

			if ( recordStepTimes )
			{
				char fileName[64] = { 0 };
				snprintf( fileName, 64, "%s_t%d.dat", benchmarks[benchmarkIndex].name, threadCount );
				FILE* file = fopen( fileName, "w" );
				if ( file == NULL )
				{
					continue;
				}

				for ( int stepIndex = 0; stepIndex < stepCount; ++stepIndex )
				{
					b3Profile p = profiles[stepIndex];
					fprintf( file, "%g %g %g %g %g %g %g\n", p.step, p.pairs, p.collide, p.constraints, p.transforms,
							 p.refit, p.sleepIslands );
				}

				fclose( file );
			}
		}

		printf( "body %d / shape %d / contact %d / joint %d / stack %d\n\n", counters.bodyCount, counters.shapeCount,
				counters.contactCount, counters.jointCount, counters.stackUsed );

		char fileName[64] = { 0 };
		snprintf( fileName, 64, "%s.csv", benchmarks[benchmarkIndex].name );
		FILE* file = fopen( fileName, "w" );
		if ( file == NULL )
		{
			continue;
		}

		fprintf( file, "threads,ms\n" );
		for ( int threadIndex = 1; threadIndex <= maxThreadCount; ++threadIndex )
		{
			fprintf( file, "%d,%g\n", threadIndex, minTime[threadIndex - 1] );
		}

		fclose( file );
	}

	printf( "======================================\n" );
	printf( "All benchmarks complete!\n" );

	free( profiles );

#ifdef TRACY_ENABLE
	___tracy_shutdown_profiler();
#endif

	return 0;
}
