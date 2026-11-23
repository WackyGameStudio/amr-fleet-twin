#pragma once

#include "CoreMinimal.h"
#include "TwinScan2D.h"

class FJsonObject;
class FTwinJsonReader;

enum class ETwinSafetyMode : uint8
{
	/** No scanner: robots only follow their paths. */
	Off,
	/** Field set chosen by the current speed (small fields when slow). */
	SpeedLinked,
	/** Always the largest field set (simple configuration, more stops). */
	FixedLarge
};

enum class ETwinSafetyState : uint8
{
	Clear,
	/** Something in the warning field: speed capped. */
	Warning,
	/** Something in the protective field: stop; restarts automatically once the field stays clear. */
	Protective
};

TWINFLEET_API const TCHAR* LexToString(ETwinSafetyMode Mode);
TWINFLEET_API const TCHAR* LexToString(ETwinSafetyState State);
TWINFLEET_API bool ParseSafetyMode(const FString& Text, ETwinSafetyMode& OutMode);

/**
 * Safety scanner and field configuration of a robot type ("safety" block of robots/*.json, all keys optional).
 *
 * Protective field length for speed v (ahead of the front bumper):
 *   v * (reaction_s + scan period) + v^2 / (2 * max_decel) + margin
 * Warning field: protective length + v * warning_s, at least warning_min. Both are as wide as the robot plus
 * lateral_margin per side and start at base_link, so they also cover the sides of the front half.
 * One field set per speed band (band_speeds = upper speed of each band). While rotating in place the robot uses a
 * rotation field instead: a square around base_link covering the swept circle of the footprint plus margin.
 * Concepts follow the usual practice for industrial mobile robot safety fields; no standard compliance is claimed.
 */
struct TWINFLEET_API FTwinSafetyParams
{
	FTwinScan2DParams Scanner;
	double ReactionSeconds = 0.1;
	double Margin = 0.1;
	double LateralMargin = 0.1;
	double WarningSeconds = 1.0;
	double WarningMin = 0.5;
	double WarningSpeed = 0.3;
	double RestartDelaySeconds = 1.0;
	TArray<double> BandSpeeds = {0.2, 0.4, 0.6, 0.8, 1.0, 1.2};

	void ReadJson(FTwinJsonReader& Reader, const TSharedPtr<FJsonObject>& Object, const FString& Where);
};

/** Field pair for one speed band, as rectangles in the robot frame (x forward from base_link, y left). */
struct TWINFLEET_API FTwinSafetyField
{
	double MaxSpeed = 0.0;
	FBox2D Protective = FBox2D(ForceInit);
	FBox2D Warning = FBox2D(ForceInit);
};

/** All field sets of a robot type. Band index NumBands() is the rotation field. */
class TWINFLEET_API FTwinSafetyFieldSet
{
public:
	void Build(const FTwinSafetyParams& InParams, double RobotLength, double RobotWidth, double MaxDecel);

	/** Field set for the current motion: the rotation field when turning on the spot, else by speed (or the largest). */
	int32 SelectBand(double Speed, double YawRate, ETwinSafetyMode Mode) const;
	int32 NumBands() const { return Fields.Num() - 1; }
	bool IsRotationBand(int32 Band) const { return Band == Fields.Num() - 1; }
	const FTwinSafetyField& GetField(int32 Band) const { return Fields[Band]; }
	const TArray<FTwinSafetyField>& GetFields() const { return Fields; }
	/** Distance from the scanner to the farthest warning-field corner of a band (how far the scan must look). */
	double EvalRange(int32 Band) const { return EvalRanges[Band]; }
	const FTwinSafetyParams& GetParams() const { return Params; }

private:
	FTwinSafetyParams Params;
	TArray<FTwinSafetyField> Fields;
	TArray<double> EvalRanges;
};

/**
 * Safety state of one robot: evaluates scans against the active field and runs the field state machine
 * (clear -> warning -> protective stop -> automatic restart after RestartDelaySeconds without intrusion).
 * Pure logic, deterministic.
 */
struct TWINFLEET_API FTwinSafetyMonitor
{
	ETwinSafetyState State = ETwinSafetyState::Clear;
	int32 Band = 0;
	bool bProtectiveHit = false;
	bool bWarningHit = false;
	/** Ids (robots, workers) with scan points in the protective field at the last scan (sorted, unique). */
	TArray<int32> Intruders;
	/** Time the protective field has been clear while stopped. */
	double ClearSeconds = 0.0;
	/** Continuous time in the protective state. */
	double ProtectiveSeconds = 0.0;
	double TimeToScan = 0.0;
	FTwinLaserScan LastScan;

	/** Check the scan points of Scan (taken at base pose Position / Yaw) against Field. */
	void Evaluate(const FTwinLaserScan& Scan, const FVector2D& Position, double Yaw, const FTwinSafetyField& Field);

	/** Advance the state machine. Returns the speed cap (0 in a protective stop, +inf when clear). */
	double Step(double Seconds, const FTwinSafetyParams& Params);

	void Reset();
};
