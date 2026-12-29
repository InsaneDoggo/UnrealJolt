#pragma once

#include "Core/BodyDataTypes.h"
#include "JoltCallbackOrder.h"

namespace JPH
{
	class PhysicsSystem;
	class BodyInterface;
}

class IPhysicsSystemNano
{
public:
	virtual ~IPhysicsSystemNano() {}
	
	virtual bool Initialize() = 0;
	virtual void Shutdown() = 0;

	virtual void AdvanceSimulation() = 0;

	// TODO: make polymorphic base class to pass info as single Array of BodyData
	virtual void AddEntitiesToSimulation(TArray<FJoltLandscapeBodyData> LandscapeBodyCache, TArray<FJoltStaticBodyData> StaticBodyCache) = 0;
	
	virtual JPH::PhysicsSystem* GetPhysicsSystem() = 0;
	virtual JPH::BodyInterface* GetBodyInterfaceNoLock() = 0;
	
	uint16 AddPreSimulationStepCallback(const TDelegate<void(float)>& callback, int32 order = JoltCallbackOrder::Default) { return mPreSimulationStepCallbacks.Add(callback, order); }
	uint16 AddPostSimulationStepCallback(const TDelegate<void(float)>& callback, int32 order = JoltCallbackOrder::Default) { return mPostSimulationStepCallbacks.Add(callback, order); }
	
protected:
	FJoltOrderedCallbacks mPreSimulationStepCallbacks;
	FJoltOrderedCallbacks mPostSimulationStepCallbacks;
};
