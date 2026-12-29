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

PhysicsSystemNano::PhysicsSystemNano() {}

PhysicsSystemNano::~PhysicsSystemNano()
{
	PhysicsSystemNano::Shutdown();
}

bool PhysicsSystemNano::Initialize()
{
	if (mPhysicsSystem)
	{
		return true;
	}

	// TODO: make separate DataAsset for Nano Jolt Settings?
	//  combine both so DataAsset can override Base properties?
	const UJoltSettings* Settings = GetDefault<UJoltSettings>();
	if (Settings == nullptr)
	{
		return false;
	}

	mFixedDeltaTime = Settings->FixedDeltaTime;
	mCollisionSteps = Settings->InCollisionSteps;
	
	mLayerTable = FJoltLayerTable::BuildFromSettings(*Settings);
	mBroadPhaseLayerInterface = MakeUnique<BPLayerInterfaceImpl>(mLayerTable);
	mObjectVsBroadphaseLayerFilter = MakeUnique<ObjectVsBroadPhaseLayerFilterImpl>(mLayerTable);
	mObjectVsObjectLayerFilter = MakeUnique<ObjectLayerPairFilterImpl>(mLayerTable);

	mPhysicsSystem = MakeUnique<JPH::PhysicsSystem>();
	mPhysicsSystem->SetGravity(JoltHelpers::ToJoltVec3(Settings->DefaultGravity));
	mPhysicsSystem->Init(
		Settings->MaxBodies,
		Settings->NumBodyMutexes,
		Settings->MaxBodyPairs,
		Settings->MaxContactConstraints,
		*mBroadPhaseLayerInterface,
		*mObjectVsBroadphaseLayerFilter,
		*mObjectVsObjectLayerFilter);

	mTempAllocator = MakeUnique<JPH::TempAllocatorImpl>(Settings->PreAllocatedMemory * 1024 * 1024);
	mJobSystem = MakeUnique<JPH::JobSystemSingleThreaded>(Settings->MaxPhysicsJobs);

	mBodyInterfaceNoLock = &mPhysicsSystem->GetBodyInterfaceNoLock();

	return true;
}

void PhysicsSystemNano::Shutdown()
{
	// PhysicsSystem holds references to these filters, so destroy it first.
	mPhysicsSystem.Reset();
	mJobSystem.Reset();
	mTempAllocator.Reset();
	mObjectVsObjectLayerFilter.Reset();
	mObjectVsBroadphaseLayerFilter.Reset();
	mBroadPhaseLayerInterface.Reset();
	mLayerTable = FJoltLayerTable();
}

void PhysicsSystemNano::AdvanceSimulation()
{
	if (!mPhysicsSystem)
	{
		return;
	}

	PreSimulationStep();
	mPhysicsSystem->Update(mFixedDeltaTime, mCollisionSteps, mTempAllocator.Get(), mJobSystem.Get());
	PostSimulationStep();
}

void PhysicsSystemNano::AddEntitiesToSimulation(TArray<FJoltLandscapeBodyData> LandscapeBodyCache, TArray<FJoltStaticBodyData> StaticBodyCache)
{
	checkf(mPhysicsSystem, TEXT("PhysicsSystem is NULL"));
	checkf(mBodyInterfaceNoLock, TEXT("BodyInterfaceNoLock is NULL"));

	for (const FJoltLandscapeBodyData& BodyData : LandscapeBodyCache)
	{
		JPH::Body* Body = mBodyInterfaceNoLock->CreateBody(BodyData.BodySettings);
		if (Body == nullptr)
		{
			UE_LOG(LogTemp, Error, TEXT("[PhysicsSystemNano::AddEntities | LandscapeBodyCache] failed to create %s body"),
				*JoltHelpers::EMotionTypeToString(BodyData.BodySettings.mMotionType));
			continue;
		}

		mBodyInterfaceNoLock->AddBody(Body->GetID(), JPH::EActivation::DontActivate);
	}

	for (const FJoltStaticBodyData& BodyData : StaticBodyCache)
	{
		JPH::Body* Body = mBodyInterfaceNoLock->CreateBody(BodyData.BodySettings);
		if (Body == nullptr)
		{
			UE_LOG(LogTemp, Error, TEXT("[PhysicsSystemNano::AddEntities | StaticBodyCache] failed to create %s body"),
				*JoltHelpers::EMotionTypeToString(BodyData.BodySettings.mMotionType));
			continue;
		}

		Body->SetFriction(BodyData.Friction);
		Body->SetRestitution(BodyData.Restitution);
		mBodyInterfaceNoLock->AddBody(Body->GetID(), JPH::EActivation::Activate);
	}
}

void PhysicsSystemNano::PreSimulationStep()
{
	mPreSimulationStepCallbacks.Execute(mFixedDeltaTime);	
}

void PhysicsSystemNano::PostSimulationStep()
{
	mPostSimulationStepCallbacks.Execute(mFixedDeltaTime);
}