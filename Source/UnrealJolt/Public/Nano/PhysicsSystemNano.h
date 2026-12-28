#pragma once

#include "JoltFilters.h"

/**
 * Minimal impl of JPH::PhysicsSystem
 * - Isolated for Single(few) Dynamic Body
 * - Resources reuse is maximized (we do our best)
 */
class PhysicsSystemNano
{
public:
	PhysicsSystemNano();
	~PhysicsSystemNano();

	PhysicsSystemNano(const PhysicsSystemNano&) = delete;
	PhysicsSystemNano& operator=(const PhysicsSystemNano&) = delete;

	// Uses the plugin's configured collision layers and capacity settings.
	bool Initialize();
	void Shutdown();

	// Advances the simulation by DeltaTime seconds. Returns false if uninitialized.
	bool AdvanceSimulation(float DeltaTime);

	JPH::PhysicsSystem* GetPhysicsSystem() const { return System.Get(); }
	JPH::BodyInterface* GetBodyInterface() const { return System ? &System->GetBodyInterface() : nullptr; }

private:
	FJoltLayerTable LayerTable;
	TUniquePtr<BPLayerInterfaceImpl> BroadPhaseLayerInterface;
	TUniquePtr<ObjectVsBroadPhaseLayerFilterImpl> ObjectVsBroadphaseLayerFilter;
	TUniquePtr<ObjectLayerPairFilterImpl> ObjectVsObjectLayerFilter;
	TUniquePtr<JPH::TempAllocatorImpl> TempAllocator;
	TUniquePtr<JPH::JobSystemSingleThreaded> JobSystem;
	TUniquePtr<JPH::PhysicsSystem> System;
};
