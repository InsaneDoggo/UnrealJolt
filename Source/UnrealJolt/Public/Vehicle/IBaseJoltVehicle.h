#pragma once

#include "VehicleInputProvider.h"

class UNREALJOLT_API IBaseJoltVehicle
{
public:
	virtual ~IBaseJoltVehicle() {}
	
	virtual void Initialize(USceneComponent* InRootCollisionComponent, IVehicleInputProvider* InVehicleInputProvider) = 0;
	virtual void Deinitialize() = 0;
};
