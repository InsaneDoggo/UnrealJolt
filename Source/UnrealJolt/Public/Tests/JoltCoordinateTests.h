#pragma once

#include "CoreMinimal.h"
#include "UnrealJolt/JoltMain.h"
#include "UnrealJolt/Helpers.h"

#define JOLT_TEST_ASSERT(Condition, Format, ...) \
    ([&]() -> bool \
    { \
        const bool bResult = !!(Condition); \
        if (!bResult) \
        { \
            UE_LOG(LogTemp, Error, Format, ##__VA_ARGS__); \
        } \
        return bResult; \
    }())

namespace JoltCoordinateTests
{
	inline bool NearlyEqual(
		const FVector& A,
		const FVector& B,
		double         Tolerance = 1.e-4)
	{
		return A.Equals(B, Tolerance);
	}

	inline bool NearlyEqual(
		const FQuat& A,
		const FQuat& B,
		double       Tolerance = 1.e-4)
	{
		// Q and -Q represent the same rotation.
		return FMath::Abs(A | B) >= 1.0 - Tolerance;
	}

	inline void TestBasisVectors()
	{
		// UE -> Jolt -> UE

		const FVector Axes[] =
		{
			FVector::ForwardVector, // UE +X
			FVector::RightVector,   // UE +Y
			FVector::UpVector       // UE +Z
		};

		const JPH::Vec3 ExpectedJolt[] =
		{
			JPH::Vec3(0, 0, 1),
			JPH::Vec3(-1, 0, 0),
			JPH::Vec3(0, 1, 0)
		};

		for (int32 i = 0; i < 3; ++i)
		{
			const JPH::Vec3 Actual =
				JoltHelpers::ToJoltVec3(Axes[i], false);

			JOLT_TEST_ASSERT(
				Actual.IsClose(ExpectedJolt[i]),
				TEXT("Basis conversion failed: axis %d"),
				i);

			const FVector Back =
				JoltHelpers::ToUESize(Actual, false);

			JOLT_TEST_ASSERT(
				NearlyEqual(Back, Axes[i]),
				TEXT("Basis round-trip failed: axis %d"),
				i);
		}
	}

	inline void TestVectorRoundTrip()
	{
		const FVector V(123.4, -567.8, 90.12);

		const JPH::Vec3 Jolt =
			JoltHelpers::ToJoltVec3(V);

		const FVector Back =
			JoltHelpers::ToUESize(Jolt);

		JOLT_TEST_ASSERT(
			NearlyEqual(V, Back),
			TEXT("Vector round-trip failed. Original: %s, Result: %s"),
			*V.ToString(),
			*Back.ToString());
	}

	inline void TestPositionRoundTrip()
	{
		const FVector WorldOrigin(10000, -20000, 5000);
		const FVector Position(12345, -6789, 3210);

		const JPH::RVec3 Jolt =
			JoltHelpers::ToJoltPos(Position, WorldOrigin);

		const FVector Back =
			JoltHelpers::ToUEPos(Jolt, WorldOrigin);

		JOLT_TEST_ASSERT(
			NearlyEqual(Position, Back, 1.e-3),
			TEXT("Position round-trip failed. Original: %s, Result: %s"),
			*Position.ToString(),
			*Back.ToString());
	}

	inline void TestQuaternionRoundTrip()
	{
		const FQuat Rotations[] =
		{
			FQuat::Identity,
			FQuat(FVector::ForwardVector, FMath::DegreesToRadians(90.f)),
			FQuat(FVector::RightVector, FMath::DegreesToRadians(90.f)),
			FQuat(FVector::UpVector, FMath::DegreesToRadians(90.f)),
			FQuat(FVector(1, 2, 3).GetSafeNormal(), FMath::DegreesToRadians(123.f))
		};

		for (int32 i = 0; i < UE_ARRAY_COUNT(Rotations); ++i)
		{
			const JPH::Quat Jolt =
				JoltHelpers::ToJoltRot(Rotations[i]);

			const FQuat Back =
				JoltHelpers::ToUERot(Jolt);

			JOLT_TEST_ASSERT(
				NearlyEqual(Rotations[i], Back),
				TEXT("Quaternion round-trip failed: rotation %d"),
				i);
		}
	}

	inline void TestQuaternionVectorEquivalence()
	{
		const FVector TestVector(1, 2, 3);

		const FQuat Rotations[] =
		{
			FQuat(FVector::ForwardVector, FMath::DegreesToRadians(90.f)),
			FQuat(FVector::RightVector, FMath::DegreesToRadians(90.f)),
			FQuat(FVector::UpVector, FMath::DegreesToRadians(90.f)),
			FQuat(FVector(1, 2, 3).GetSafeNormal(), FMath::DegreesToRadians(123.f))
		};

		for (int32 i = 0; i < UE_ARRAY_COUNT(Rotations); ++i)
		{
			// Unreal reference result
			const FVector UEExpected =
				Rotations[i].RotateVector(TestVector);

			// Convert vector and rotation to Jolt
			const JPH::Vec3 JoltVector =
				JoltHelpers::ToJoltVec3(TestVector, false);

			const JPH::Quat JoltRotation =
				JoltHelpers::ToJoltRot(Rotations[i]);

			// Rotate in Jolt
			const JPH::Vec3 JoltResult =
				JoltRotation * JoltVector;

			// Convert result back to Unreal
			const FVector UEActual =
				JoltHelpers::ToUESize(JoltResult, false);

			JOLT_TEST_ASSERT(
				NearlyEqual(UEExpected, UEActual),
				TEXT("Quaternion-vector equivalence failed: rotation %d. Expected: %s, Actual: %s"),
				i,
				*UEExpected.ToString(),
				*UEActual.ToString());
		}
	}

	inline void TestTransformRoundTrip()
	{
		const FTransform Original(
			FQuat(
				FVector(1, 2, 3).GetSafeNormal(),
				FMath::DegreesToRadians(73.f)),
			FVector(1234, -5678, 9012));

		const JPH::RMat44 Jolt =
			JoltHelpers::ToJoltTransform(Original);

		const FTransform Back =
			JoltHelpers::ToUETransform(Jolt);

		JOLT_TEST_ASSERT(
			NearlyEqual(Original.GetLocation(), Back.GetLocation()),
			TEXT("Transform position round-trip failed"));

		JOLT_TEST_ASSERT(
			NearlyEqual(Original.GetRotation(), Back.GetRotation()),
			TEXT("Transform rotation round-trip failed"));
	}

	inline void RunAll()
	{
		UE_LOG(LogTemp, Warning, TEXT("=== Jolt Coordinate Tests START ==="));

		TestBasisVectors();
		TestVectorRoundTrip();
		TestPositionRoundTrip();
		TestQuaternionRoundTrip();
		TestQuaternionVectorEquivalence();
		TestTransformRoundTrip();

		UE_LOG(LogTemp, Warning, TEXT("=== Jolt Coordinate Tests PASSED ==="));
	}
}