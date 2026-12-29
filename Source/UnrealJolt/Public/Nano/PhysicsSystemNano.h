#pragma once

#include "IPhysicsSystemNano.h"
#include "JoltFilters.h"

/**
 * Minimal impl of JPH::PhysicsSystem
 * - Isolated for Single(few) Dynamic Body
 * - Resources reuse is maximized (we do our best)
 */
class PhysicsSystemNano: public IPhysicsSystemNano
{
public:
	PhysicsSystemNano();
	virtual ~PhysicsSystemNano() override;

	virtual bool Initialize() override;
	virtual void Shutdown() override;

	virtual void AdvanceSimulation() override;
	virtual void AddEntitiesToSimulation(TArray<FJoltLandscapeBodyData> LandscapeBodyCache, TArray<FJoltStaticBodyData> StaticBodyCache) override;

	virtual JPH::PhysicsSystem* GetPhysicsSystem() override { return mPhysicsSystem.Get(); }
	virtual JPH::BodyInterface* GetBodyInterfaceNoLock() override { return mBodyInterfaceNoLock; }
	
protected:
	void PreSimulationStep();
	void PostSimulationStep();
	
private:
	float mFixedDeltaTime = 0.f;
	int mCollisionSteps = 1;
	
	FJoltLayerTable mLayerTable;
	TUniquePtr<BPLayerInterfaceImpl> mBroadPhaseLayerInterface;
	TUniquePtr<ObjectVsBroadPhaseLayerFilterImpl> mObjectVsBroadphaseLayerFilter;
	TUniquePtr<ObjectLayerPairFilterImpl> mObjectVsObjectLayerFilter;
	TUniquePtr<JPH::TempAllocatorImpl> mTempAllocator;
	TUniquePtr<JPH::JobSystemSingleThreaded> mJobSystem;
	TUniquePtr<JPH::PhysicsSystem> mPhysicsSystem;
	JPH::BodyInterface* mBodyInterfaceNoLock = nullptr;
};
