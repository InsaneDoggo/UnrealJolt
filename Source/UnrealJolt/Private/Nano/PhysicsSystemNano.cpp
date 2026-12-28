#include "UnrealJolt/Public/Nano/PhysicsSystemNano.h"
#include "JoltSettings.h"
#include "UnrealJolt/Helpers.h"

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
	return true;
}

void PhysicsSystemNano::Shutdown()
{
	// PhysicsSystem holds references to these filters, so destroy it first.
	System.Reset();
	ObjectVsObjectLayerFilter.Reset();
	ObjectVsBroadphaseLayerFilter.Reset();
	BroadPhaseLayerInterface.Reset();
	LayerTable = FJoltLayerTable();
}
