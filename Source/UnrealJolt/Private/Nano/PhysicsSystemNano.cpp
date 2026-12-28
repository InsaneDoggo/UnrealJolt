#include "UnrealJolt/Public/Nano/PhysicsSystemNano.h"
#include "JoltSettings.h"
#include "UnrealJolt/Helpers.h"
// Jolt headers START
// PACKING needed to fix memory alignment issues
PRAGMA_PUSH_PLATFORM_DEFAULT_PACKING
#include <Jolt/Jolt.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
PRAGMA_POP_PLATFORM_DEFAULT_PACKING
// Jolt headers END

PhysicsSystemNano::PhysicsSystemNano()
{
}

PhysicsSystemNano::~PhysicsSystemNano()
{
	Shutdown();
}

bool PhysicsSystemNano::Initialize()
{
	if (System)
	{
		return true;
	}

	const UJoltSettings* Settings = GetDefault<UJoltSettings>();
	if (Settings == nullptr)
	{
		return false;
	}

	LayerTable = FJoltLayerTable::BuildFromSettings(*Settings);
	BroadPhaseLayerInterface = MakeUnique<BPLayerInterfaceImpl>(LayerTable);
	ObjectVsBroadphaseLayerFilter = MakeUnique<ObjectVsBroadPhaseLayerFilterImpl>(LayerTable);
	ObjectVsObjectLayerFilter = MakeUnique<ObjectLayerPairFilterImpl>(LayerTable);

	System = MakeUnique<JPH::PhysicsSystem>();
	System->SetGravity(JoltHelpers::ToJoltVec3(Settings->DefaultGravity));
	System->Init(
		Settings->MaxBodies,
		Settings->NumBodyMutexes,
		Settings->MaxBodyPairs,
		Settings->MaxContactConstraints,
		*BroadPhaseLayerInterface,
		*ObjectVsBroadphaseLayerFilter,
		*ObjectVsObjectLayerFilter);

	TempAllocator = MakeUnique<JPH::TempAllocatorImpl>(Settings->PreAllocatedMemory * 1024 * 1024);
	JobSystem = MakeUnique<JPH::JobSystemSingleThreaded>(Settings->MaxPhysicsJobs);
	return true;
}

void PhysicsSystemNano::Shutdown()
{
	// PhysicsSystem holds references to these filters, so destroy it first.
	System.Reset();
	JobSystem.Reset();
	TempAllocator.Reset();
	ObjectVsObjectLayerFilter.Reset();
	ObjectVsBroadphaseLayerFilter.Reset();
	BroadPhaseLayerInterface.Reset();
	LayerTable = FJoltLayerTable();
}

bool PhysicsSystemNano::AdvanceSimulation(float DeltaTime)
{
	if (!System || DeltaTime <= 0.0f)
	{
		return false;
	}

	System->Update(DeltaTime, 1, TempAllocator.Get(), JobSystem.Get());
	return true;
}
