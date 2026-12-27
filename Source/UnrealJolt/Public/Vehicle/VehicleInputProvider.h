#pragma once

struct UNREALJOLT_API FVehicleInput
{	
	float Forward = 0.0f;	
	float Right = 0.0f;	
	float Brake = 0.0f;	
	float HandBrake = 0.0f;
};

class UNREALJOLT_API IVehicleInputProvider
{
public:
	virtual FVehicleInput GetCachedInputs() = 0;
};
