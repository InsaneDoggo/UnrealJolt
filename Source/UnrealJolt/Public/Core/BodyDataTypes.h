#pragma once

// Jolt headers START
// PACKING needed to fix memory alignment issues
PRAGMA_PUSH_PLATFORM_DEFAULT_PACKING
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
PRAGMA_POP_PLATFORM_DEFAULT_PACKING
// Jolt headers END

struct FJoltLandscapeBodyData
{
	JPH::RefConst<JPH::Shape> Shape;
	JPH::BodyCreationSettings BodySettings;
};

// Reusable description of a static body, independent of its owning PhysicsSystem.
struct FJoltStaticBodyData
{
	JPH::RefConst<JPH::Shape> Shape;
	JPH::BodyCreationSettings BodySettings;
	float Friction = 0.0f;
	float Restitution = 0.0f;
};