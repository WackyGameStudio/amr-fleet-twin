#include "TwinFleetSubsystem.h"

#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "TwinAmrActor.h"
#include "TwinWorkerActor.h"
#include "TwinFleetModule.h"
#include "TwinFrames.h"

void UTwinFleetSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	FParse::Value(FCommandLine::Get(), TEXT("AmrTimeScale="), TimeScale);
	TimeScale = FMath::Max(TimeScale, 0.0);
}

TStatId UTwinFleetSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UTwinFleetSubsystem, STATGROUP_Tickables);
}

FLinearColor UTwinFleetSubsystem::RobotColor(int32 RobotId)
{
	// Golden-ratio hue steps: neighbours in id order get clearly different colours.
	const float Hue = FMath::Fmod(0.08f + 0.618034f * static_cast<float>(FMath::Max(RobotId, 0)), 1.0f) * 360.0f;
	return FLinearColor::MakeFromHSV8(static_cast<uint8>(Hue / 360.0f * 255.0f), 200, 240);
}

bool UTwinFleetSubsystem::Setup(const FString& LayoutPath, const FString& RobotSpecPath, const FTwinFleetConfig& Config, FString& OutError)
{
	Visuals.Reset();
	TimeAccumulator = 0.0;
	return Sim.Setup(LayoutPath, RobotSpecPath, Config, OutError);
}

bool UTwinFleetSubsystem::SetupScenario(const FTwinScenario& Scenario, TSubclassOf<AActor> VisualClass, FString& OutError)
{
	Visuals.Reset();
	TimeAccumulator = 0.0;
	if (!Scenario.Instantiate(Sim, OutError))
	{
		return false;
	}
	for (const FTwinFleetRobot& Robot : Sim.GetRobots())
	{
		SpawnVisual(Robot.Id, VisualClass);
	}
	WorkerVisuals.Reset();
	if (UWorld* World = GetWorld())
	{
		FActorSpawnParameters Params;
		Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		for (const FTwinWorker& Worker : Sim.GetWorkers().GetWorkers())
		{
			ATwinWorkerActor* Visual = World->SpawnActor<ATwinWorkerActor>(ATwinWorkerActor::StaticClass(), FTransform::Identity, Params);
			Visual->SetRadius(Sim.GetWorkers().GetParams().Radius);
			WorkerVisuals.Add(Visual);
		}
	}
	ApplyVisuals();
	return true;
}

int32 UTwinFleetSubsystem::AddRobot(int32 StartNode, TSubclassOf<AActor> VisualClass)
{
	const int32 Id = Sim.AddRobot(StartNode);
	if (Id != INDEX_NONE)
	{
		SpawnVisual(Id, VisualClass);
	}
	return Id;
}

void UTwinFleetSubsystem::SpawnVisual(int32 RobotId, TSubclassOf<AActor> VisualClass)
{
	Visuals.SetNum(FMath::Max(Visuals.Num(), RobotId + 1));
	if (!VisualClass || !GetWorld())
	{
		return;
	}
	FActorSpawnParameters Params;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	AActor* Visual = GetWorld()->SpawnActor<AActor>(VisualClass, RobotWorldTransform(Sim.GetRobots()[RobotId]), Params);
	if (ATwinAmrActor* Amr = Cast<ATwinAmrActor>(Visual))
	{
		Amr->SetAccentColor(RobotColor(RobotId));
	}
	Visuals[RobotId] = Visual;
}

void UTwinFleetSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	const double StepSeconds = Sim.GetStepSeconds();
	TimeAccumulator += DeltaTime * TimeScale;
	const int32 Steps = FMath::Min(FMath::FloorToInt(TimeAccumulator / StepSeconds), MaxStepsPerTick);
	if (Steps > 0)
	{
		StepFixed(Steps);
		TimeAccumulator -= Steps * StepSeconds;
		TimeAccumulator = FMath::Min(TimeAccumulator, StepSeconds); // drop backlog beyond one step
	}
	if (bDrawPaths)
	{
		DrawDebug();
	}
}

void UTwinFleetSubsystem::StepFixed(int32 NumSteps)
{
	Sim.StepN(NumSteps);
	ApplyVisuals();
}

FTransform UTwinFleetSubsystem::RobotWorldTransform(const FTwinFleetRobot& Robot) const
{
	return TwinFrames::RosPlanarToUeTransform(Robot.State.X, Robot.State.Y, Robot.State.Yaw) * FrameToWorld;
}

FVector UTwinFleetSubsystem::LayoutToWorld(const FVector2D& Position, double ZMeters) const
{
	return FrameToWorld.TransformPosition(TwinFrames::RosToUePosition(FVector(Position.X, Position.Y, ZMeters)));
}

void UTwinFleetSubsystem::ApplyVisuals() const
{
	const TArray<FTwinFleetRobot>& Robots = Sim.GetRobots();
	for (int32 Index = 0; Index < Robots.Num() && Index < Visuals.Num(); ++Index)
	{
		if (AActor* Visual = Visuals[Index].Get())
		{
			const FTransform World = RobotWorldTransform(Robots[Index]);
			Visual->SetActorLocationAndRotation(World.GetLocation(), World.GetRotation(), false, nullptr, ETeleportType::TeleportPhysics);
		}
	}
	const TArray<FTwinWorker>& Workers = Sim.GetWorkers().GetWorkers();
	for (int32 Index = 0; Index < Workers.Num() && Index < WorkerVisuals.Num(); ++Index)
	{
		if (AActor* Visual = WorkerVisuals[Index].Get())
		{
			const FTransform World = TwinFrames::RosPlanarToUeTransform(Workers[Index].Position.X, Workers[Index].Position.Y, Workers[Index].Yaw) * FrameToWorld;
			Visual->SetActorLocationAndRotation(World.GetLocation(), World.GetRotation(), false, nullptr, ETeleportType::TeleportPhysics);
		}
	}
}

void UTwinFleetSubsystem::DrawDebug() const
{
	const UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	const FTwinTrafficController& Traffic = Sim.GetTraffic();
	const TArray<FVector2D>& Positions = Sim.GetGraph().GetPositions();
	for (const FTwinFleetRobot& Robot : Sim.GetRobots())
	{
		const FColor Color = RobotColor(Robot.Id).ToFColor(true);
		const TArray<FVector2D>& Points = Robot.Follower.GetPoints();
		if (Robot.Follower.IsActive() && Points.Num() >= 2)
		{
			FVector Prev = LayoutToWorld(FVector2D(Robot.State.X, Robot.State.Y), 0.05);
			for (int32 Index = Robot.Follower.GetSegment() + 1; Index < Points.Num(); ++Index)
			{
				const FVector Next = LayoutToWorld(Points[Index], 0.05);
				DrawDebugLine(World, Prev, Next, Color, false, -1.0f, 0, 4.0f);
				Prev = Next;
			}
		}
		if (Traffic.IsEnabled())
		{
			// Reserved nodes: rings in the robot colour. Waiting robots: red ring.
			for (const int32 Node : Traffic.GetRobot(Robot.Id).Nodes)
			{
				DrawDebugCircle(World, LayoutToWorld(Positions[Node], 0.06), 32.0f, 16, Color, false, -1.0f, 0, 7.0f,
					FVector(1, 0, 0), FVector(0, 1, 0), false);
			}
			if (Sim.IsWaiting(Robot))
			{
				DrawDebugCircle(World, LayoutToWorld(FVector2D(Robot.State.X, Robot.State.Y), 0.5), 55.0f, 24, FColor::Red, false, -1.0f, 0, 5.0f,
					FVector(1, 0, 0), FVector(0, 1, 0), false);
			}
		}
		if (bDrawSafety && Sim.IsSafetyOn() && Robot.Follower.IsActive())
		{
			const FTwinSafetyField& Field = Sim.GetSafetyFields().GetField(Robot.Safety.Band);
			const double Cos = FMath::Cos(Robot.State.Yaw);
			const double Sin = FMath::Sin(Robot.State.Yaw);
			auto DrawBox = [&](const FBox2D& Box, const FColor& BoxColor, float Thickness)
			{
				const FVector2D Corners[4] = {Box.Min, FVector2D(Box.Max.X, Box.Min.Y), Box.Max, FVector2D(Box.Min.X, Box.Max.Y)};
				for (int32 Index = 0; Index < 4; ++Index)
				{
					const FVector2D A = Corners[Index];
					const FVector2D B = Corners[(Index + 1) % 4];
					const FVector2D WA(Robot.State.X + A.X * Cos - A.Y * Sin, Robot.State.Y + A.X * Sin + A.Y * Cos);
					const FVector2D WB(Robot.State.X + B.X * Cos - B.Y * Sin, Robot.State.Y + B.X * Sin + B.Y * Cos);
					DrawDebugLine(World, LayoutToWorld(WA, 0.08), LayoutToWorld(WB, 0.08), BoxColor, false, -1.0f, 0, Thickness);
				}
			};
			const bool bStopped = Robot.Safety.State == ETwinSafetyState::Protective;
			const bool bSlowed = Robot.Safety.State == ETwinSafetyState::Warning;
			DrawBox(Field.Warning, bSlowed ? FColor(255, 200, 0) : FColor(200, 170, 60), bSlowed ? 4.0f : 1.5f);
			DrawBox(Field.Protective, bStopped ? FColor(255, 30, 30) : FColor(200, 90, 90), bStopped ? 5.0f : 1.5f);
		}
	}
}
