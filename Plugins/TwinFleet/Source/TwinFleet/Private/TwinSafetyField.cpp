#include "TwinSafetyField.h"

#include "TwinJson.h"

const TCHAR* LexToString(ETwinSafetyMode Mode)
{
	switch (Mode)
	{
	case ETwinSafetyMode::SpeedLinked: return TEXT("speed_linked");
	case ETwinSafetyMode::FixedLarge: return TEXT("fixed_large");
	default: return TEXT("off");
	}
}

const TCHAR* LexToString(ETwinSafetyState State)
{
	switch (State)
	{
	case ETwinSafetyState::Warning: return TEXT("warning");
	case ETwinSafetyState::Protective: return TEXT("protective");
	default: return TEXT("clear");
	}
}

bool ParseSafetyMode(const FString& Text, ETwinSafetyMode& OutMode)
{
	if (Text == TEXT("off"))
	{
		OutMode = ETwinSafetyMode::Off;
	}
	else if (Text == TEXT("speed_linked"))
	{
		OutMode = ETwinSafetyMode::SpeedLinked;
	}
	else if (Text == TEXT("fixed_large"))
	{
		OutMode = ETwinSafetyMode::FixedLarge;
	}
	else
	{
		return false;
	}
	return true;
}

void FTwinSafetyParams::ReadJson(FTwinJsonReader& Reader, const TSharedPtr<FJsonObject>& Object, const FString& Where)
{
	if (Reader.Has(Object, TEXT("scanner")))
	{
		Scanner.ReadJson(Reader, Reader.Object(Object, TEXT("scanner"), Where), FTwinJsonReader::Join(Where, TEXT("scanner")));
	}
	ReactionSeconds = Reader.Number(Object, TEXT("reaction_s"), Where, ReactionSeconds);
	Margin = Reader.Number(Object, TEXT("margin"), Where, Margin);
	LateralMargin = Reader.Number(Object, TEXT("lateral_margin"), Where, LateralMargin);
	WarningSeconds = Reader.Number(Object, TEXT("warning_s"), Where, WarningSeconds);
	WarningMin = Reader.Number(Object, TEXT("warning_min"), Where, WarningMin);
	WarningSpeed = Reader.Positive(Object, TEXT("warning_speed"), Where, WarningSpeed);
	RestartDelaySeconds = Reader.Number(Object, TEXT("restart_delay_s"), Where, RestartDelaySeconds);
	if (Reader.Has(Object, TEXT("band_speeds")))
	{
		BandSpeeds = Reader.Numbers(Object, TEXT("band_speeds"), Where);
	}
	for (int32 Index = 0; Index < BandSpeeds.Num(); ++Index)
	{
		if (BandSpeeds[Index] <= 0.0 || (Index > 0 && BandSpeeds[Index] <= BandSpeeds[Index - 1]))
		{
			Reader.Error(FTwinJsonReader::Join(Where, TEXT("band_speeds")), TEXT("must be positive and increasing"));
			break;
		}
	}
	if (BandSpeeds.Num() == 0)
	{
		Reader.Error(FTwinJsonReader::Join(Where, TEXT("band_speeds")), TEXT("needs at least one band"));
	}
	for (const double Value : {ReactionSeconds, Margin, LateralMargin, WarningSeconds, WarningMin, RestartDelaySeconds})
	{
		if (Value < 0.0)
		{
			Reader.Error(Where, TEXT("times and margins must be >= 0"));
			break;
		}
	}
}

void FTwinSafetyFieldSet::Build(const FTwinSafetyParams& InParams, double RobotLength, double RobotWidth, double MaxDecel)
{
	Params = InParams;
	Fields.Reset();
	EvalRanges.Reset();
	const double Front = 0.5 * RobotLength;
	const double HalfWidth = 0.5 * RobotWidth + Params.LateralMargin;
	const double Reaction = Params.ReactionSeconds + 1.0 / Params.Scanner.RateHz;
	for (const double Speed : Params.BandSpeeds)
	{
		FTwinSafetyField Field;
		Field.MaxSpeed = Speed;
		const double Protective = Speed * Reaction + Speed * Speed / (2.0 * MaxDecel) + Params.Margin;
		const double Warning = FMath::Max(Protective + Speed * Params.WarningSeconds, Params.WarningMin);
		Field.Protective = FBox2D(FVector2D(0.0, -HalfWidth), FVector2D(Front + Protective, HalfWidth));
		Field.Warning = FBox2D(FVector2D(0.0, -HalfWidth), FVector2D(Front + Warning, HalfWidth));
		Fields.Add(Field);
		double Range = 0.0;
		for (const FVector2D Corner : {Field.Warning.Min, Field.Warning.Max, FVector2D(Field.Warning.Min.X, Field.Warning.Max.Y), FVector2D(Field.Warning.Max.X, Field.Warning.Min.Y)})
		{
			Range = FMath::Max(Range, FVector2D::Distance(Corner, Params.Scanner.MountPosition));
		}
		EvalRanges.Add(Range + 0.05);
	}

	// Rotation field: the footprint sweeps a circle of its half diagonal; protect it plus the lateral margin.
	FTwinSafetyField Rotation;
	const double Reach = 0.5 * FMath::Sqrt(RobotLength * RobotLength + RobotWidth * RobotWidth) + Params.LateralMargin;
	Rotation.MaxSpeed = 0.0;
	Rotation.Protective = FBox2D(FVector2D(-Reach, -Reach), FVector2D(Reach, Reach));
	Rotation.Warning = Rotation.Protective;
	Fields.Add(Rotation);
	EvalRanges.Add(FVector2D::Distance(FVector2D(-Reach, Reach), Params.Scanner.MountPosition) + 0.05);
}

int32 FTwinSafetyFieldSet::SelectBand(double Speed, double YawRate, ETwinSafetyMode Mode) const
{
	const int32 Bands = NumBands();
	if (FMath::Abs(Speed) < 0.05 && FMath::Abs(YawRate) > 0.05)
	{
		return Bands; // rotation field
	}
	if (Mode == ETwinSafetyMode::FixedLarge)
	{
		return Bands - 1;
	}
	const double Abs = FMath::Abs(Speed);
	for (int32 Band = 0; Band < Bands; ++Band)
	{
		if (Abs <= Fields[Band].MaxSpeed + 1e-9)
		{
			return Band;
		}
	}
	return Bands - 1;
}

void FTwinSafetyMonitor::Evaluate(const FTwinLaserScan& Scan, const FVector2D& Position, double Yaw, const FTwinSafetyField& Field)
{
	bProtectiveHit = false;
	bWarningHit = false;
	Intruders.Reset();
	const double Cos = FMath::Cos(Yaw);
	const double Sin = FMath::Sin(Yaw);
	for (int32 Beam = 0; Beam < Scan.Ranges.Num(); ++Beam)
	{
		FVector2D World;
		if (!Scan.Point(Beam, World))
		{
			continue;
		}
		const FVector2D Rel = World - Position;
		const FVector2D Local(Rel.X * Cos + Rel.Y * Sin, -Rel.X * Sin + Rel.Y * Cos);
		if (Field.Protective.IsInsideOrOn(Local))
		{
			bProtectiveHit = true;
			if (Scan.HitIds[Beam] != INDEX_NONE)
			{
				Intruders.AddUnique(Scan.HitIds[Beam]);
			}
		}
		if (Field.Warning.IsInsideOrOn(Local))
		{
			bWarningHit = true;
		}
	}
	Intruders.Sort();
}

double FTwinSafetyMonitor::Step(double Seconds, const FTwinSafetyParams& Params)
{
	if (bProtectiveHit)
	{
		State = ETwinSafetyState::Protective;
		ClearSeconds = 0.0;
	}
	else if (State == ETwinSafetyState::Protective)
	{
		ClearSeconds += Seconds;
		if (ClearSeconds >= Params.RestartDelaySeconds)
		{
			State = bWarningHit ? ETwinSafetyState::Warning : ETwinSafetyState::Clear;
		}
	}
	else
	{
		State = bWarningHit ? ETwinSafetyState::Warning : ETwinSafetyState::Clear;
	}
	ProtectiveSeconds = State == ETwinSafetyState::Protective ? ProtectiveSeconds + Seconds : 0.0;
	switch (State)
	{
	case ETwinSafetyState::Protective: return 0.0;
	case ETwinSafetyState::Warning: return Params.WarningSpeed;
	default: return TNumericLimits<double>::Max();
	}
}

void FTwinSafetyMonitor::Reset()
{
	State = ETwinSafetyState::Clear;
	bProtectiveHit = false;
	bWarningHit = false;
	Intruders.Reset();
	ClearSeconds = 0.0;
	ProtectiveSeconds = 0.0;
	TimeToScan = 0.0;
	LastScan = FTwinLaserScan();
}
