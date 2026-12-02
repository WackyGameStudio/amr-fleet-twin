#include "TwinFleetSubsystem.h"

#include "DrawDebugHelpers.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "TwinAmrActor.h"
#include "TwinWorkerActor.h"
#include "TwinFleetModule.h"
#include "TwinFrames.h"
#include "Engine/GameInstance.h"
#include "TwinBridgeSubsystem.h"
#include "TwinRelayHub.h"

void UTwinFleetSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	FParse::Value(FCommandLine::Get(), TEXT("AmrTimeScale="), TimeScale);
	TimeScale = FMath::Max(TimeScale, 0.0);
	bLinkEnabled = !FParse::Param(FCommandLine::Get(), TEXT("AmrNoLink"));
	bPublishScans = FParse::Param(FCommandLine::Get(), TEXT("AmrPublishScans"));
	bShowHeatmap = FParse::Param(FCommandLine::Get(), TEXT("AmrHeatmap"));
	bShowAvoidance = FParse::Param(FCommandLine::Get(), TEXT("AmrShowAvoidance"));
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
	FTwinFleetLink::FSettings LinkSettings;
	LinkSettings.bPublishScans = bPublishScans;
	LinkSettings.bEnableControlTopics = true;
	Link.Reset(LinkSettings);
	return Sim.Setup(LayoutPath, RobotSpecPath, Config, OutError);
}

bool UTwinFleetSubsystem::SetupScenario(const FTwinScenario& Scenario, TSubclassOf<AActor> VisualClass, FString& OutError)
{
	Visuals.Reset();
	TimeAccumulator = 0.0;
	FTwinFleetLink::FSettings LinkSettings;
	LinkSettings.bPublishScans = bPublishScans;
	LinkSettings.bEnableControlTopics = true;
	Link.Reset(LinkSettings);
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
		const FTwinRobotSpec& Spec = Sim.GetRobotSpec(RobotId);
		Amr->SetFootprint(Spec.Length, Spec.Width, Spec.Height);
		Amr->SetAccentColor(RobotColor(RobotId));
	}
	Visuals[RobotId] = Visual;
}

void UTwinFleetSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	const double T0 = FPlatformTime::Seconds();
	PumpLinkInbound();
	const double StepSeconds = Sim.GetStepSeconds();
	TimeAccumulator += (FixedTickSeconds > 0.0 ? FixedTickSeconds : DeltaTime) * TimeScale;
	const int32 Steps = FMath::Min(FMath::FloorToInt(TimeAccumulator / StepSeconds), MaxStepsPerTick);
	const double T1 = FPlatformTime::Seconds();
	double T2 = T1;
	if (Steps > 0)
	{
		Sim.StepN(Steps);
		T2 = FPlatformTime::Seconds();
		ApplyVisuals();
		TimeAccumulator -= Steps * StepSeconds;
		TimeAccumulator = FMath::Min(TimeAccumulator, StepSeconds); // drop backlog beyond one step
	}
	const double T3 = FPlatformTime::Seconds();
	PumpLinkOutbound();
	const double T4 = FPlatformTime::Seconds();
	if (bDrawPaths)
	{
		DrawDebug();
	}
	const double T5 = FPlatformTime::Seconds();
	LastTiming.LinkMs = (T1 - T0 + T4 - T3) * 1000.0;
	LastTiming.SimMs = (T2 - T1) * 1000.0;
	LastTiming.VisualsMs = (T3 - T2) * 1000.0;
	LastTiming.DebugMs = (T5 - T4) * 1000.0;
	LastTiming.Steps = Steps;
}

void UTwinFleetSubsystem::Advance(double SimSeconds)
{
	const int32 Steps = FMath::FloorToInt(SimSeconds / Sim.GetStepSeconds());
	if (Steps > 0)
	{
		Sim.StepN(Steps);
		ApplyVisuals();
	}
}

FTwinRelayHub* UTwinFleetSubsystem::GetRelay() const
{
	const UWorld* World = GetWorld();
	const UGameInstance* GameInstance = World ? World->GetGameInstance() : nullptr;
	const UTwinBridgeSubsystem* Bridge = GameInstance ? GameInstance->GetSubsystem<UTwinBridgeSubsystem>() : nullptr;
	return Bridge ? Bridge->GetRelay() : nullptr;
}

int32 UTwinFleetSubsystem::GetGatewayCount() const
{
	const FTwinRelayHub* Relay = GetRelay();
	return Relay ? Relay->GetGatewayCount() : 0;
}

void UTwinFleetSubsystem::PumpLinkInbound()
{
	FTwinRelayHub* Relay = bLinkEnabled && Sim.IsReady() ? GetRelay() : nullptr;
	if (!Relay)
	{
		return;
	}
	if (!bLinkSubscribed)
	{
		Relay->Subscribe(Link.SubscriptionFilters(), 1);
		bLinkSubscribed = true;
		UE_LOG(LogTwinFleet, Log, TEXT("link: subscribed to %s"), *FString::Join(Link.SubscriptionFilters(), TEXT(", ")));
	}
	TArray<FTwinRelayMessage> Inbound;
	if (Relay->Drain(Inbound) == 0)
	{
		return;
	}
	TArray<FTwinLinkMessage> Replies;
	for (const FTwinRelayMessage& Message : Inbound)
	{
		Link.HandleInbound(Sim, Message.Topic, Message.PayloadAsString(), Replies);
	}
	for (const FTwinLinkMessage& Reply : Replies)
	{
		Relay->Publish(Reply.Topic, Reply.Payload, Reply.QoS);
	}
}

void UTwinFleetSubsystem::PumpLinkOutbound()
{
	FTwinRelayHub* Relay = bLinkEnabled && Sim.IsReady() ? GetRelay() : nullptr;
	if (!Relay)
	{
		return;
	}
	TArray<FTwinLinkMessage> Out;
	Link.Collect(Sim, Out);
	for (const FTwinLinkMessage& Message : Out)
	{
		Relay->Publish(Message.Topic, Message.Payload, Message.QoS);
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
	TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_ApplyVisuals);
	const TArray<FTwinFleetRobot>& Robots = Sim.GetRobots();
	for (int32 Index = 0; Index < Robots.Num() && Index < Visuals.Num(); ++Index)
	{
		if (AActor* Visual = Visuals[Index].Get())
		{
			const FTransform World = RobotWorldTransform(Robots[Index]);
			Visual->SetActorLocationAndRotation(World.GetLocation(), World.GetRotation(), false, nullptr, ETeleportType::TeleportPhysics);
			if (ATwinAmrActor* Amr = Cast<ATwinAmrActor>(Visual))
			{
				Amr->SetCarrying(Robots[Index].bCarryingPayload);
				Amr->SetBatteryVisual(Robots[Index].BatterySoc,
					Robots[Index].Activity == ETwinRobotActivity::Charge,
					Robots[Index].bFaulted || Robots[Index].bPaused);
			}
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
	TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_DrawDebug);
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
		if (bShowAvoidance && Robot.bAvoiding)
		{
			const FVector Start = LayoutToWorld(FVector2D(Robot.State.X, Robot.State.Y), 0.45);
			const FVector End = LayoutToWorld(FVector2D(Robot.State.X, Robot.State.Y) + Robot.AvoidVector * 1.6, 0.45);
			DrawDebugDirectionalArrow(World, Start, End, 28.0f, FColor(0, 235, 255), false, -1.0f, 0, 5.0f);
			DrawDebugCircle(World, LayoutToWorld(FVector2D(Robot.State.X, Robot.State.Y), 0.12), 48.0f, 20, FColor(0, 235, 255), false, -1.0f, 0, 4.0f,
				FVector(1, 0, 0), FVector(0, 1, 0), false);
		}
	}
	if (bDrawZones)
	{
		const FTwinLayout& Layout = Sim.GetLayout();
		for (int32 ObsIdx = 0; ObsIdx < Layout.DynamicObstacles.Num(); ++ObsIdx)
		{
			if (!Sim.IsDynamicObstacleActive(ObsIdx))
			{
				continue;
			}
			const FTwinLayoutDynamicObstacle& Obs = Layout.DynamicObstacles[ObsIdx];
			const FVector Center = LayoutToWorld(Obs.Center, Obs.Height * 0.5);
			const FVector Extent(Obs.Size.X * 50.0, Obs.Size.Y * 50.0, Obs.Height * 50.0);
			DrawDebugSolidBox(World, Center, Extent, FQuat::Identity, FColor(205, 130, 55, 210), false, -1.0f);
			DrawDebugBox(World, Center, Extent + FVector(2.0), FColor(255, 190, 60), false, -1.0f, 0, 3.0f);
		}
		for (const FTwinDoorRuntime& Door : Sim.GetDoors())
		{
			const bool bOpen = Door.State == ETwinDoorState::Open;
			const double ClosedFrac = 1.0 - Door.Progress;
			const FVector FrameCenter = LayoutToWorld(Door.Center, 1.4);
			const FVector FrameExtent(Door.Size.X * 50.0, Door.Size.Y * 50.0, 140.0);
			DrawDebugBox(World, FrameCenter, FrameExtent, bOpen ? FColor(60, 220, 110) : FColor(245, 165, 35), false, -1.0f, 0, 3.5f);
			if (ClosedFrac > 0.05)
			{
				const double PanelHeightM = 2.6 * ClosedFrac;
				const FVector PanelCenter = LayoutToWorld(Door.Center, 0.5 * PanelHeightM + 2.6 * Door.Progress);
				const FVector PanelExtent(Door.Size.X * 45.0, Door.Size.Y * 45.0, PanelHeightM * 50.0);
				DrawDebugSolidBox(World, PanelCenter, PanelExtent, FQuat::Identity, FColor(225, 140, 30, 255), false, -1.0f);
			}
		}
		for (const FTwinLayoutSector& Sector : Layout.Sectors)
		{
			if (Sim.IsMaintenanceZoneActive(Sector.Id))
			{
				const FBox2D B = Sector.Bounds();
				const FVector Center = LayoutToWorld(B.GetCenter(), 0.25);
				const FVector Extent(B.GetSize().X * 50.0, B.GetSize().Y * 50.0, 25.0);
				DrawDebugBox(World, Center, Extent, FColor(235, 50, 50), false, -1.0f, 0, 5.0f);
			}
		}
		if (Sim.IsMaintenanceZoneActive(TEXT("maint_north")))
		{
			const FVector Center = LayoutToWorld(FVector2D(0.0, 6.0), 0.25);
			DrawDebugBox(World, Center, FVector(450.0, 450.0, 25.0), FColor(235, 50, 50), false, -1.0f, 0, 5.0f);
		}
	}
	if (bShowHeatmap)
	{
		const TArray<double>& WaitVec = Sim.GetKpi().NodeWaitSeconds;
		double MaxWait = 1.0;
		for (const double W : WaitVec)
		{
			MaxWait = FMath::Max(MaxWait, W);
		}
		for (int32 NodeIdx = 0; NodeIdx < WaitVec.Num() && NodeIdx < Positions.Num(); ++NodeIdx)
		{
			if (WaitVec[NodeIdx] < 0.2)
			{
				continue;
			}
			const double Alpha = FMath::Clamp(WaitVec[NodeIdx] / MaxWait, 0.0, 1.0);
			const uint8 Green = static_cast<uint8>(FMath::Lerp(220.0, 30.0, Alpha));
			const FColor HeatColor(245, Green, 20, 255);
			const FVector Center = LayoutToWorld(Positions[NodeIdx], 0.03);
			DrawDebugSolidBox(World, Center, FVector(55.0, 55.0, 1.5), FQuat::Identity, HeatColor, false, -1.0f);
			DrawDebugBox(World, Center, FVector(58.0, 58.0, 2.0), FColor(255, Green, 40), false, -1.0f, 0, 2.5f);
		}
	}
}
