#include "Vehicle/BaseJoltVehicle.h"
// Jolt headers START
// PACKING needed to fix memory alignment issues
PRAGMA_PUSH_PLATFORM_DEFAULT_PACKING
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/PhysicsSystem.h>
PRAGMA_POP_PLATFORM_DEFAULT_PACKING
// Jolt headers END
#include "JoltSettings.h"
#include "JoltSubsystem.h"
#include "Vehicle/VehicleInputProvider.h"


#define WHEEL_INDEX_FRONT_RIGHT 0
#define WHEEL_INDEX_FRONT_LEFT 1
#define WHEEL_INDEX_REAR_RIGHT 2
#define WHEEL_INDEX_REAR_LEFT 3
#define DIFFERENTIAL_INDEX_FRONT 0
#define DIFFERENTIAL_INDEX_REAR 1
#define ANTI_ROLL_BAR_INDEX_FRONT 0
#define ANTI_ROLL_BAR_INDEX_REAR 1


void BaseJoltVehicle::Initialize(USceneComponent* InRootComponent, IVehicleInputProvider* InVehicleInputProvider)
{
	checkf(InRootComponent, TEXT("InRootComponent is NULL"));
	checkf(InVehicleInputProvider, TEXT("InVehicleInputProvider is NULL"));

	mRootComponent = InRootComponent;
	mVehicleInputProvider = InVehicleInputProvider;

	// TODO: Expose as configurable parameters
	const float WheelRadius_Meters = 0.3f;
	const float WheelWidth_Meters = 0.2f;
	const float HalfVehicleLength_Meters = 2.5f;
	const float HalfVehicleWidth_Meters = 1.0f;
	const float HalfVehicleHeight_Meters = 0.25f;

	// UE Layers
	const auto* JoltSettings = GetDefault<UJoltSettings>();
	mJoltSubSystem = mRootComponent->GetWorld()->GetSubsystem<UJoltSubsystem>();
	checkf(mJoltSubSystem, TEXT("UJoltSubsystem is NULL"));

	mPhysicsSystemNano = mJoltSubSystem->Vehicle01_PhysicsSystem.Get();
	mPhysicsSystem = mPhysicsSystemNano->GetPhysicsSystem();
	mBodyInterface = mPhysicsSystemNano->GetBodyInterfaceNoLock();

	JPH::ObjectLayer LayerMoving = mJoltSubSystem->ResolveObjectLayer(JoltSettings->DefaultDynamicLayer);

	// Create collision testers	
	mTesters[0] = new JPH::VehicleCollisionTesterRay(LayerMoving);
	mTesters[1] = new JPH::VehicleCollisionTesterCastSphere(LayerMoving, 0.5f * WheelWidth_Meters);
	mTesters[2] = new JPH::VehicleCollisionTesterCastCylinder(LayerMoving);

	// Create vehicle body
	const FTransform InitialTransform = mRootComponent->GetComponentTransform();

	JPH::RMat44               JoltTransform = JoltHelpers::ToJoltTransform(InitialTransform);
	JPH::RefConst<JPH::Shape> CarShape = JPH::OffsetCenterOfMassShapeSettings(
		JPH::Vec3(0, -HalfVehicleHeight_Meters, 0),
		new JPH::BoxShape(JPH::Vec3(HalfVehicleWidth_Meters, HalfVehicleHeight_Meters, HalfVehicleLength_Meters))
		).Create().Get();

	JPH::BodyCreationSettings car_body_settings(
		CarShape, JoltTransform.GetTranslation(),
		JoltTransform.GetQuaternion(),
		JPH::EMotionType::Dynamic,
		LayerMoving
		);
	car_body_settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
	car_body_settings.mMassPropertiesOverride.mMass = 1500.0f;
	mCarBody = mBodyInterface->CreateBody(car_body_settings);
	mBodyInterface->AddBody(mCarBody->GetID(), JPH::EActivation::Activate);

	// Create vehicle constraint
	JPH::VehicleConstraintSettings vehicle;
	vehicle.mDrawConstraintSize = 0.1f;
	vehicle.mMaxPitchRollAngle = sMaxRollAngle;
	vehicle.mUp = JPH::Vec3::sAxisY();
	vehicle.mForward = JPH::Vec3::sAxisZ();

	// Suspension direction
	JPH::Vec3 front_suspension_dir = JPH::Vec3(JPH::Tan(sFrontSuspensionSidewaysAngle), -1, JPH::Tan(sFrontSuspensionForwardAngle)).Normalized();
	JPH::Vec3 front_steering_axis = JPH::Vec3(-JPH::Tan(sFrontKingPinAngle), 1, -JPH::Tan(sFrontCasterAngle)).Normalized();
	JPH::Vec3 front_wheel_up = JPH::Vec3(JPH::Sin(sFrontCamber), JPH::Cos(sFrontCamber), 0);
	JPH::Vec3 front_wheel_forward = JPH::Vec3(-JPH::Sin(sFrontToe), 0, JPH::Cos(sFrontToe));
	JPH::Vec3 rear_suspension_dir = JPH::Vec3(JPH::Tan(sRearSuspensionSidewaysAngle), -1, JPH::Tan(sRearSuspensionForwardAngle)).Normalized();
	JPH::Vec3 rear_steering_axis = JPH::Vec3(-JPH::Tan(sRearKingPinAngle), 1, -JPH::Tan(sRearCasterAngle)).Normalized();
	JPH::Vec3 rear_wheel_up = JPH::Vec3(JPH::Sin(sRearCamber), JPH::Cos(sRearCamber), 0);
	JPH::Vec3 rear_wheel_forward = JPH::Vec3(-JPH::Sin(sRearToe), 0, JPH::Cos(sRearToe));
	JPH::Vec3 flip_x(-1, 1, 1);

	// Front Right
	JPH::WheelSettingsWV* WheelFrontRight = new JPH::WheelSettingsWV;
	WheelFrontRight->mPosition = JPH::Vec3(-HalfVehicleWidth_Meters, -0.9f * HalfVehicleHeight_Meters, HalfVehicleLength_Meters - 2.0f * WheelRadius_Meters);
	WheelFrontRight->mSuspensionDirection = front_suspension_dir;
	WheelFrontRight->mSteeringAxis = front_steering_axis;
	WheelFrontRight->mWheelUp = front_wheel_up;
	WheelFrontRight->mWheelForward = front_wheel_forward;
	WheelFrontRight->mSuspensionMinLength = sFrontSuspensionMinLength;
	WheelFrontRight->mSuspensionMaxLength = sFrontSuspensionMaxLength;
	WheelFrontRight->mSuspensionSpring.mFrequency = sFrontSuspensionFrequency;
	WheelFrontRight->mSuspensionSpring.mDamping = sFrontSuspensionDamping;
	WheelFrontRight->mMaxSteerAngle = sMaxSteeringAngle;
	WheelFrontRight->mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

	// Front Left
	JPH::WheelSettingsWV* WheelFrontLeft = new JPH::WheelSettingsWV;
	WheelFrontLeft->mPosition = JPH::Vec3(HalfVehicleWidth_Meters, -0.9f * HalfVehicleHeight_Meters, HalfVehicleLength_Meters - 2.0f * WheelRadius_Meters);
	WheelFrontLeft->mSuspensionDirection = flip_x * front_suspension_dir;
	WheelFrontLeft->mSteeringAxis = flip_x * front_steering_axis;
	WheelFrontLeft->mWheelUp = flip_x * front_wheel_up;
	WheelFrontLeft->mWheelForward = flip_x * front_wheel_forward;
	WheelFrontLeft->mSuspensionMinLength = sFrontSuspensionMinLength;
	WheelFrontLeft->mSuspensionMaxLength = sFrontSuspensionMaxLength;
	WheelFrontLeft->mSuspensionSpring.mFrequency = sFrontSuspensionFrequency;
	WheelFrontLeft->mSuspensionSpring.mDamping = sFrontSuspensionDamping;
	WheelFrontLeft->mMaxSteerAngle = sMaxSteeringAngle;
	WheelFrontLeft->mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

	// Rear Right
	JPH::WheelSettingsWV* WheelRearRight = new JPH::WheelSettingsWV;
	WheelRearRight->mPosition = JPH::Vec3(-HalfVehicleWidth_Meters, -0.9f * HalfVehicleHeight_Meters, -HalfVehicleLength_Meters + 2.0f * WheelRadius_Meters);
	WheelRearRight->mSuspensionDirection = rear_suspension_dir;
	WheelRearRight->mSteeringAxis = rear_steering_axis;
	WheelRearRight->mWheelUp = rear_wheel_up;
	WheelRearRight->mWheelForward = rear_wheel_forward;
	WheelRearRight->mSuspensionMinLength = sRearSuspensionMinLength;
	WheelRearRight->mSuspensionMaxLength = sRearSuspensionMaxLength;
	WheelRearRight->mSuspensionSpring.mFrequency = sRearSuspensionFrequency;
	WheelRearRight->mSuspensionSpring.mDamping = sRearSuspensionDamping;
	WheelRearRight->mMaxSteerAngle = 0.0f;

	// Rear Left
	JPH::WheelSettingsWV* WheelRearLeft = new JPH::WheelSettingsWV;
	WheelRearLeft->mPosition = JPH::Vec3(HalfVehicleWidth_Meters, -0.9f * HalfVehicleHeight_Meters, -HalfVehicleLength_Meters + 2.0f * WheelRadius_Meters);
	WheelRearLeft->mSuspensionDirection = flip_x * rear_suspension_dir;
	WheelRearLeft->mSteeringAxis = flip_x * rear_steering_axis;
	WheelRearLeft->mWheelUp = flip_x * rear_wheel_up;
	WheelRearLeft->mWheelForward = flip_x * rear_wheel_forward;
	WheelRearLeft->mSuspensionMinLength = sRearSuspensionMinLength;
	WheelRearLeft->mSuspensionMaxLength = sRearSuspensionMaxLength;
	WheelRearLeft->mSuspensionSpring.mFrequency = sRearSuspensionFrequency;
	WheelRearLeft->mSuspensionSpring.mDamping = sRearSuspensionDamping;
	WheelRearLeft->mMaxSteerAngle = 0.0f;

	vehicle.mWheels = {};
	vehicle.mWheels.push_back(WheelFrontRight);
	vehicle.mWheels.push_back(WheelFrontLeft);
	vehicle.mWheels.push_back(WheelRearRight);
	vehicle.mWheels.push_back(WheelRearLeft);

	checkf(vehicle.mWheels[WHEEL_INDEX_FRONT_RIGHT].GetPtr() == WheelFrontRight, TEXT("Wheel Index Mismatch FRONT_RIGHT"));
	checkf(vehicle.mWheels[WHEEL_INDEX_FRONT_LEFT].GetPtr() == WheelFrontLeft, TEXT("Wheel Index Mismatch FRONT_LEFT"));
	checkf(vehicle.mWheels[WHEEL_INDEX_REAR_RIGHT].GetPtr() == WheelRearRight, TEXT("Wheel Index Mismatch REAR_RIGHT"));
	checkf(vehicle.mWheels[WHEEL_INDEX_REAR_LEFT].GetPtr() == WheelRearLeft, TEXT("Wheel Index Mismatch REAR_LEFT"));

	for (JPH::WheelSettings* w : vehicle.mWheels)
	{
		w->mRadius = WheelRadius_Meters;
		w->mWidth = WheelWidth_Meters;
	}

	JPH::WheeledVehicleControllerSettings* controller = new JPH::WheeledVehicleControllerSettings;
	vehicle.mController = controller;

	// Differential
	controller->mDifferentials.resize(sFourWheelDrive ? 2 : 1);
	controller->mDifferentials[DIFFERENTIAL_INDEX_FRONT].mLeftWheel = WHEEL_INDEX_FRONT_LEFT;
	controller->mDifferentials[DIFFERENTIAL_INDEX_FRONT].mRightWheel = WHEEL_INDEX_FRONT_RIGHT;
	if (sFourWheelDrive)
	{
		controller->mDifferentials[DIFFERENTIAL_INDEX_REAR].mLeftWheel = WHEEL_INDEX_REAR_LEFT;
		controller->mDifferentials[DIFFERENTIAL_INDEX_REAR].mRightWheel = WHEEL_INDEX_REAR_RIGHT;

		// Split engine torque
		controller->mDifferentials[DIFFERENTIAL_INDEX_FRONT].mEngineTorqueRatio = controller->mDifferentials[DIFFERENTIAL_INDEX_REAR].mEngineTorqueRatio = 0.5f;
	}

	// Anti rollbars
	if (sAntiRollbar)
	{
		vehicle.mAntiRollBars.resize(2);
		vehicle.mAntiRollBars[ANTI_ROLL_BAR_INDEX_FRONT].mLeftWheel = WHEEL_INDEX_FRONT_LEFT;
		vehicle.mAntiRollBars[ANTI_ROLL_BAR_INDEX_FRONT].mRightWheel = WHEEL_INDEX_FRONT_RIGHT;
		vehicle.mAntiRollBars[ANTI_ROLL_BAR_INDEX_REAR].mLeftWheel = WHEEL_INDEX_REAR_LEFT;
		vehicle.mAntiRollBars[ANTI_ROLL_BAR_INDEX_REAR].mRightWheel = WHEEL_INDEX_REAR_RIGHT;
	}

	mVehicleConstraint = new JPH::VehicleConstraint(*mCarBody, vehicle);

	// The vehicle settings were tweaked with a buggy implementation of the longitudinal tire impulses, this meant that PhysicsSettings::mNumVelocitySteps times more impulse
	// could be applied than intended. To keep the behavior of the vehicle the same we increase the max longitudinal impulse by the same factor. In a future version the vehicle
	// will be retweaked.
	static_cast<JPH::WheeledVehicleController*>(mVehicleConstraint->GetController())->SetTireMaxImpulseCallback(
		[](uint, float& outLongitudinalImpulse, float& outLateralImpulse, float inSuspensionImpulse, float inLongitudinalFriction, float inLateralFriction, float, float, float) {
			outLongitudinalImpulse = 10.0f * inLongitudinalFriction * inSuspensionImpulse;
			outLateralImpulse = inLateralFriction * inSuspensionImpulse;
		});

	mPhysicsSystem->AddConstraint(mVehicleConstraint);
	mPhysicsSystem->AddStepListener(mVehicleConstraint);

	mPreSimulationStepCallback.BindRaw(this, &BaseJoltVehicle::OnPreSimulationStep);
	mPhysicsSystemNano->AddPreSimulationStepCallback(mPreSimulationStepCallback);

	mPostSimulationStepCallback.BindRaw(this, &BaseJoltVehicle::OnPostSimulationStep);
	mPhysicsSystemNano->AddPostSimulationStepCallback(mPostSimulationStepCallback);
}

void BaseJoltVehicle::Deinitialize()
{
	if (mVehicleConstraint)
	{
		mPhysicsSystem->RemoveStepListener(mVehicleConstraint);
		mPhysicsSystem->RemoveConstraint(mVehicleConstraint);
		mVehicleConstraint = nullptr;
	}

	mPostSimulationStepCallback.Unbind();
	mPreSimulationStepCallback.Unbind();

	mVehicleConstraint = nullptr;
	mTesters[2] = nullptr;
	mTesters[1] = nullptr;
	mTesters[0] = nullptr;
}

void BaseJoltVehicle::OnPostSimulationStep(float FixedTickDeltaTime)
{
	check(IsInGameThread());

	// from Jolt
	JPH::RMat44 JoltTransform = mBodyInterface->GetWorldTransform(mCarBody->GetID());

	// to Unreal
	FTransform UETransform = JoltHelpers::ToUETransform(JoltTransform);
	mRootComponent->SetWorldTransform(UETransform, false, nullptr, ETeleportType::TeleportPhysics);
}

void BaseJoltVehicle::OnPreSimulationStep(float FixedTickDeltaTime)
{
	// read cached inputs from Pawn (interface)
	FVehicleInput Inputs = mVehicleInputProvider->GetCachedInputs();

	// On user input, assure that the car is active
	if (Inputs.Forward != 0.0f || Inputs.Right != 0.0f || Inputs.Brake != 0.0f || Inputs.HandBrake != 0.0f)
		mBodyInterface->ActivateBody(mCarBody->GetID());

	JPH::WheeledVehicleController* controller = static_cast<JPH::WheeledVehicleController*>(mVehicleConstraint->GetController());

	// Update vehicle statistics
	controller->GetEngine().mMaxTorque = sMaxEngineTorque;
	controller->GetTransmission().mClutchStrength = sClutchStrength;

	// Set slip ratios to the same for everything
	float limited_slip_ratio = sLimitedSlipDifferentials ? 1.4f : FLT_MAX;
	controller->SetDifferentialLimitedSlipRatio(limited_slip_ratio);
	for (JPH::VehicleDifferentialSettings& DifferentialSettings : controller->GetDifferentials())
	{
		DifferentialSettings.mLimitedSlipRatio = limited_slip_ratio;
	}

	// Negate `Right` to match Jolt WheeledVehicleController internal convention 
	controller->SetDriverInput(Inputs.Forward, Inputs.Right, Inputs.Brake, Inputs.HandBrake);

	// Set the collision tester
	mVehicleConstraint->SetVehicleCollisionTester(mTesters[sCollisionMode]);

	auto Lambda_WheelIndexToName = [](int Index) {
		switch (Index)
		{
			case WHEEL_INDEX_FRONT_RIGHT:
				return TEXT("Front Right");
			case WHEEL_INDEX_FRONT_LEFT:
				return TEXT("Front Left");
			case WHEEL_INDEX_REAR_RIGHT:
				return TEXT("Rear Right");
			case WHEEL_INDEX_REAR_LEFT:
				return TEXT("Rear Left");
			default:
				return TEXT("Unknown");
		}
	};

	auto Lambda_WheelIndexToColor = [](int Index) {
		switch (Index)
		{
			case WHEEL_INDEX_FRONT_RIGHT:
				return FColor::Blue;
			case WHEEL_INDEX_FRONT_LEFT:
				return FColor::Cyan;
			case WHEEL_INDEX_REAR_RIGHT:
				return FColor::Red;
			case WHEEL_INDEX_REAR_LEFT:
				return FColor::Orange;
			default:
				return FColor::Green;
		}
	};

	auto World = mRootComponent->GetWorld();
	for (uint32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
	{
		const JPH::WheelSettings* Settings = mVehicleConstraint->GetWheels()[WheelIndex]->GetSettings();
		const JPH::RMat44         Jolt_WheelTransform = mVehicleConstraint->GetWheelWorldTransform(WheelIndex, JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX());
		const FVector             UE_Position = JoltHelpers::ToUEPos(Jolt_WheelTransform.GetTranslation());
		const FVector             WheelAxis = JoltHelpers::ToUESize(Jolt_WheelTransform.GetColumn3(1)).GetSafeNormal();
		auto                      UE_Width = JoltHelpers::ToUESize(Settings->mWidth);
		auto                      UE_Radius = JoltHelpers::ToUESize(Settings->mRadius);

		// TODO: Adjust wheels Unreal representation
		GEngine->AddOnScreenDebugMessage(
			static_cast<int32>(810 + WheelIndex),
			0.0f,
			FColor::Green,
			FString::Printf(
				TEXT("Wheel %u %12s | Location: X=%.1f Y=%.1f Z=%.1f | Radius: %.2f | Width: %.2f"),
				WheelIndex,
				Lambda_WheelIndexToName(WheelIndex),
				UE_Position.X,
				UE_Position.Y,
				UE_Position.Z,
				UE_Radius,
				UE_Width
				)
			);

		DrawDebugCylinder(
			World,
			UE_Position - WheelAxis * UE_Width * 0.5f,
			UE_Position + WheelAxis * UE_Width * 0.5f,
			UE_Radius,
			16,
			Lambda_WheelIndexToColor(WheelIndex),
			false,
			0.0f,
			0,
			3.0f
			);
	}
}