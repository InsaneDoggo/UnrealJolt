#pragma once
#include "Nano/IPhysicsSystemNano.h"
// Jolt headers START
// PACKING needed to fix memory alignment issues
PRAGMA_PUSH_PLATFORM_DEFAULT_PACKING
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
PRAGMA_POP_PLATFORM_DEFAULT_PACKING
// Jolt headers END
#include "IBaseJoltVehicle.h"

class UJoltSubsystem;

namespace JPH
{	
	class BodyInterface;
}

class UNREALJOLT_API BaseJoltVehicle : public IBaseJoltVehicle
{
public:
	virtual ~BaseJoltVehicle() override
	{
	}

	virtual void Initialize(USceneComponent* InRootComponent, IVehicleInputProvider* InVehicleInputProvider) override;
	virtual void Deinitialize() override;

	// TODO: Expose as configurable parameters
	static inline float sInitialRollAngle = 0;
	static inline float sMaxRollAngle = JPH::DegreesToRadians(60.0f);
	static inline float sMaxSteeringAngle = JPH::DegreesToRadians(30.0f);
	static inline int sCollisionMode = 2;
	static inline bool sFourWheelDrive = false;
	static inline bool sAntiRollbar = true;
	static inline bool sLimitedSlipDifferentials = true;
	static inline bool sOverrideGravity = false; ///< If true, gravity is overridden to always oppose the ground normal
	static inline float sMaxEngineTorque = 500.0f;
	static inline float sClutchStrength = 10.0f;
	static inline float sFrontCasterAngle = 0.0f;
	static inline float sFrontKingPinAngle = 0.0f;
	static inline float sFrontCamber = 0.0f;
	static inline float sFrontToe = 0.0f;
	static inline float sFrontSuspensionForwardAngle = 0.0f;
	static inline float sFrontSuspensionSidewaysAngle = 0.0f;
	static inline float sFrontSuspensionMinLength = 0.3f;
	static inline float sFrontSuspensionMaxLength = 0.5f;
	static inline float sFrontSuspensionFrequency = 1.5f;
	static inline float sFrontSuspensionDamping = 0.5f;
	static inline float sRearSuspensionForwardAngle = 0.0f;
	static inline float sRearSuspensionSidewaysAngle = 0.0f;
	static inline float sRearCasterAngle = 0.0f;
	static inline float sRearKingPinAngle = 0.0f;
	static inline float sRearCamber = 0.0f;
	static inline float sRearToe = 0.0f;
	static inline float sRearSuspensionMinLength = 0.3f;
	static inline float sRearSuspensionMaxLength = 0.5f;
	static inline float sRearSuspensionFrequency = 1.5f;
	static inline float sRearSuspensionDamping = 0.5f;

	// TODO: Save ID only?
	JPH::Body* mCarBody;
	JPH::Ref<JPH::VehicleConstraint> mVehicleConstraint;
	JPH::Ref<JPH::VehicleCollisionTester> mTesters[3];
	
	IPhysicsSystemNano* mPhysicsSystemNano = nullptr;
	JPH::PhysicsSystem* mPhysicsSystem = nullptr;
	JPH::BodyInterface* mBodyInterface = nullptr;
	// JPH::DebugRenderer *	mDebugRenderer = nullptr;

	void OnPostSimulationStep(float FixedTickDeltaTime);
	void OnPreSimulationStep(float FixedTickDeltaTime);

	TDelegate<void(float)> mPreSimulationStepCallback;
	TDelegate<void(float)> mPostSimulationStepCallback;

	UJoltSubsystem* mJoltSubSystem = nullptr;
	USceneComponent* mRootComponent = nullptr;
	IVehicleInputProvider* mVehicleInputProvider = nullptr;
};
