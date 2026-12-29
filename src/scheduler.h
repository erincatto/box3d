// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once
#include "box3d/types.h"

typedef void b3TaskFcn( void* taskContext );
typedef struct b3Scheduler b3Scheduler;

b3Scheduler* b3CreateScheduler( int workerCount );
void b3DestroyScheduler( b3Scheduler* scheduler );
void b3ResetScheduler( b3Scheduler* scheduler );

// See b3EnqueueTaskFcn and b3FinishTaskFcn
void* b3SchedulerEnqueueTask( b3TaskFcn* task, void* taskContext, void* userContext, b3TaskType taskType );
void b3SchedulerFinishTask( void* userTask, void* userContext );
