#include "AmrControlPanel.h"

#include "AmrFleetGameMode.h"
#include "AmrPlayerController.h"
#include "Blueprint/WidgetTree.h"
#include "Components/Border.h"
#include "Components/BorderSlot.h"
#include "Components/Button.h"
#include "Components/CanvasPanel.h"
#include "Components/CanvasPanelSlot.h"
#include "Components/HorizontalBox.h"
#include "Components/HorizontalBoxSlot.h"
#include "Components/InvalidationBox.h"
#include "Components/ScrollBox.h"
#include "Components/SizeBox.h"
#include "Components/Spacer.h"
#include "Components/TextBlock.h"
#include "Components/UniformGridPanel.h"
#include "Components/UniformGridSlot.h"
#include "Components/VerticalBox.h"
#include "Components/VerticalBoxSlot.h"
#include "Algo/Count.h"
#include "Algo/StableSort.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Styling/CoreStyle.h"
#include "TwinFleetSubsystem.h"

namespace
{
	constexpr double RefreshSeconds = 0.2;
	constexpr int32 NumOrderRows = 8;
	constexpr int32 NumAlarmRows = 7;
	/** Robot table height before it scrolls (slate units, about 16 rows). */
	constexpr float MaxRobotListHeight = 300.0f;
	/** Repeats of the same alarm kind on the same robot within this time share one row (s, simulated). */
	constexpr double RepeatSeconds = 60.0;
	const FLinearColor BadgeDarkText(0.05f, 0.05f, 0.06f);

	const FLinearColor PanelColor(0.015f, 0.02f, 0.03f, 0.82f);
	const FLinearColor TileColor(0.06f, 0.075f, 0.10f, 0.95f);
	const FLinearColor TextColor(0.92f, 0.94f, 0.97f);
	const FLinearColor DimColor(0.55f, 0.60f, 0.68f);
	const FLinearColor AccentColor(0.35f, 0.75f, 1.0f);
	const FLinearColor RowSelected(0.16f, 0.30f, 0.48f, 0.9f);
	const FLinearColor RowNormal(0.0f, 0.0f, 0.0f, 0.0f);
	const FLinearColor RowHover(1.0f, 1.0f, 1.0f, 0.08f);

	FSlateBrush RoundedBrush(const FLinearColor& Color, float Radius)
	{
		FSlateBrush Brush;
		Brush.DrawAs = ESlateBrushDrawType::RoundedBox;
		Brush.TintColor = FSlateColor(Color);
		Brush.OutlineSettings = FSlateBrushOutlineSettings(FVector4(Radius, Radius, Radius, Radius));
		Brush.OutlineSettings.RoundingType = ESlateBrushRoundingType::FixedRadius;
		return Brush;
	}

	FString ClockText(double Seconds)
	{
		const int64 Total = FMath::FloorToInt64(FMath::Max(Seconds, 0.0));
		return FString::Printf(TEXT("%02lld:%02lld:%02lld"), Total / 3600, (Total / 60) % 60, Total % 60);
	}

	FString NodeName(const FTwinLayout& Layout, int32 Node)
	{
		return Layout.Nodes.IsValidIndex(Node) ? Layout.Nodes[Node].Id : FString(TEXT("-"));
	}

	/** Label and badge colour of a robot, traffic / safety states first (same rules as the map overlay). */
	void RobotState(const FTwinFleetSim& Sim, const FTwinFleetRobot& Robot, FString& OutLabel, FLinearColor& OutColor)
	{
		if (Sim.IsWaiting(Robot))
		{
			OutLabel = TEXT("WAIT");
			OutColor = FLinearColor(0.93f, 0.55f, 0.12f);
			return;
		}
		if (Robot.Follower.IsActive() && Robot.Safety.State == ETwinSafetyState::Protective)
		{
			OutLabel = TEXT("STOP");
			OutColor = FLinearColor(0.88f, 0.18f, 0.18f);
			return;
		}
		if (Robot.Follower.IsActive() && Robot.Safety.State == ETwinSafetyState::Warning)
		{
			OutLabel = TEXT("SLOW");
			OutColor = FLinearColor(0.80f, 0.68f, 0.10f);
			return;
		}
		switch (Robot.Activity)
		{
		case ETwinRobotActivity::Travel: OutLabel = TEXT("TRAVEL"); OutColor = FLinearColor(0.18f, 0.45f, 0.90f); return;
		case ETwinRobotActivity::Work: OutLabel = TEXT("WORK"); OutColor = FLinearColor(0.16f, 0.62f, 0.34f); return;
		case ETwinRobotActivity::Return: OutLabel = TEXT("RETURN"); OutColor = FLinearColor(0.16f, 0.52f, 0.58f); return;
		case ETwinRobotActivity::Recover: OutLabel = TEXT("RECOVER"); OutColor = FLinearColor(0.66f, 0.26f, 0.74f); return;
		default: OutLabel = TEXT("IDLE"); OutColor = FLinearColor(0.32f, 0.35f, 0.40f); return;
		}
	}

	FLinearColor SeverityColor(ETwinFleetSeverity Severity)
	{
		return Severity == ETwinFleetSeverity::Alarm ? FLinearColor(0.88f, 0.18f, 0.18f)
			: Severity == ETwinFleetSeverity::Warning ? FLinearColor(0.90f, 0.58f, 0.12f)
			: FLinearColor(0.32f, 0.35f, 0.40f);
	}
}

void UAmrRobotRowClick::HandleClicked()
{
	if (Panel)
	{
		Panel->FollowRobot(RobotId);
	}
}

UTextBlock* UAmrControlPanel::MakeText(const FString& Text, int32 Size, const FLinearColor& Color, bool bBold)
{
	UTextBlock* Block = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass());
	Block->SetText(FText::FromString(Text));
	Block->SetFont(FCoreStyle::GetDefaultFontStyle(bBold ? "Bold" : "Regular", Size));
	Block->SetColorAndOpacity(FSlateColor(Color));
	return Block;
}

UBorder* UAmrControlPanel::MakePanel(UWidget* Content, const FLinearColor& Color, const FMargin& InPadding, float Radius)
{
	UBorder* Border = WidgetTree->ConstructWidget<UBorder>(UBorder::StaticClass());
	Border->SetBrush(RoundedBrush(FLinearColor::White, Radius));
	Border->SetBrushColor(Color);
	Border->SetPadding(InPadding);
	if (Content)
	{
		Border->SetContent(Content);
	}
	return Border;
}

UWidget* UAmrControlPanel::MakeFixed(UWidget* Content, float Width, float Height)
{
	USizeBox* Box = WidgetTree->ConstructWidget<USizeBox>(USizeBox::StaticClass());
	if (Width > 0.0f)
	{
		Box->SetWidthOverride(Width);
	}
	if (Height > 0.0f)
	{
		Box->SetHeightOverride(Height);
	}
	Box->SetClipping(EWidgetClipping::ClipToBounds);
	Box->SetContent(Content);
	return Box;
}

UButton* UAmrControlPanel::MakeButton(const FString& Label, float Width)
{
	UButton* Button = WidgetTree->ConstructWidget<UAmrPanelButton>(UAmrPanelButton::StaticClass());
	FButtonStyle Style;
	Style.SetNormal(RoundedBrush(FLinearColor(0.12f, 0.15f, 0.20f), 4.0f));
	Style.SetHovered(RoundedBrush(FLinearColor(0.20f, 0.26f, 0.34f), 4.0f));
	Style.SetPressed(RoundedBrush(FLinearColor(0.10f, 0.35f, 0.55f), 4.0f));
	Style.SetNormalPadding(FMargin(8.0f, 3.0f));
	Style.SetPressedPadding(FMargin(8.0f, 4.0f, 8.0f, 2.0f));
	Button->SetStyle(Style);
	UTextBlock* Text = MakeText(Label, 10, TextColor, true);
	Text->SetJustification(ETextJustify::Center);
	Button->SetContent(Text);
	return Button;
}

UWidget* UAmrControlPanel::MakeTableRow(TArrayView<UWidget* const> Cells, TArrayView<const float> Widths)
{
	UHorizontalBox* Row = WidgetTree->ConstructWidget<UHorizontalBox>(UHorizontalBox::StaticClass());
	for (int32 Index = 0; Index < Cells.Num(); ++Index)
	{
		UHorizontalBoxSlot* PanelSlot = Row->AddChildToHorizontalBox(MakeFixed(Cells[Index], Widths[Index]));
		PanelSlot->SetVerticalAlignment(VAlign_Center);
		PanelSlot->SetPadding(FMargin(0.0f, 0.0f, 6.0f, 0.0f));
	}
	return Row;
}

UAmrControlPanel::FKpiTile UAmrControlPanel::AddKpiTile(UUniformGridPanel* Grid, const FString& Label, int32 Index)
{
	FKpiTile Tile;
	UVerticalBox* Box = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass());
	Tile.Value = MakeText(TEXT("-"), 16, TextColor, true);
	Tile.Label = MakeText(Label, 8, DimColor);
	Box->AddChildToVerticalBox(Tile.Value);
	Box->AddChildToVerticalBox(Tile.Label);
	UUniformGridSlot* PanelSlot = Grid->AddChildToUniformGrid(MakeFixed(MakePanel(Box, TileColor, FMargin(10.0f, 6.0f)), 132.0f), Index / 2, Index % 2);
	PanelSlot->SetHorizontalAlignment(HAlign_Fill);
	return Tile;
}

UWidget* UAmrControlPanel::Cached(UWidget* Content)
{
	// The panel changes at the refresh rate (5 Hz), not every frame: an invalidation box keeps the laid-out and
	// painted widgets and redoes them only when a child changes (SetText, colours, visibility). -AmrPanelNoCache
	// turns it off for A/B measurements (P1).
	static const bool bNoCache = FParse::Param(FCommandLine::Get(), TEXT("AmrPanelNoCache"));
	if (bNoCache)
	{
		return Content;
	}
	UInvalidationBox* Box = WidgetTree->ConstructWidget<UInvalidationBox>(UInvalidationBox::StaticClass());
	Box->SetCanCache(true);
	Box->SetContent(Content);
	return Box;
}

void UAmrControlPanel::NativeOnInitialized()
{
	Super::NativeOnInitialized();

	UCanvasPanel* Root = WidgetTree->ConstructWidget<UCanvasPanel>(UCanvasPanel::StaticClass(), TEXT("Root"));
	Root->SetVisibility(ESlateVisibility::SelfHitTestInvisible);
	WidgetTree->RootWidget = Root;

	// Top bar
	{
		UHorizontalBox* Bar = WidgetTree->ConstructWidget<UHorizontalBox>(UHorizontalBox::StaticClass());
		auto Add = [Bar](UWidget* Widget, float RightPadding, bool bFill = false)
		{
			UHorizontalBoxSlot* PanelSlot = Bar->AddChildToHorizontalBox(Widget);
			PanelSlot->SetVerticalAlignment(VAlign_Center);
			PanelSlot->SetPadding(FMargin(0.0f, 0.0f, RightPadding, 0.0f));
			if (bFill)
			{
				PanelSlot->SetSize(FSlateChildSize(ESlateSizeRule::Fill));
			}
		};
		Add(MakeText(TEXT("AMR FLEET TWIN"), 13, AccentColor, true), 18.0f);
		RunInfo = MakeText(TEXT("loading ..."), 10, DimColor);
		Add(RunInfo, 12.0f, true);
		Clock = MakeText(TEXT("00:00:00"), 13, TextColor, true);
		Add(Clock, 14.0f);

		UButton* Pause = MakeButton(TEXT("Pause"), 70.0f);
		PauseLabel = Cast<UTextBlock>(Pause->GetContent());
		Pause->OnClicked.AddDynamic(this, &UAmrControlPanel::HandlePause);
		Add(MakeFixed(Pause, 74.0f), 4.0f);
		UButton* Slower = MakeButton(TEXT("-"), 30.0f);
		Slower->OnClicked.AddDynamic(this, &UAmrControlPanel::HandleSlower);
		Add(MakeFixed(Slower, 32.0f), 4.0f);
		UButton* Faster = MakeButton(TEXT("+"), 30.0f);
		Faster->OnClicked.AddDynamic(this, &UAmrControlPanel::HandleFaster);
		Add(MakeFixed(Faster, 32.0f), 10.0f);
		UButton* View = MakeButton(TEXT("View: Top"), 96.0f);
		ViewLabel = Cast<UTextBlock>(View->GetContent());
		View->OnClicked.AddDynamic(this, &UAmrControlPanel::HandleView);
		Add(MakeFixed(View, 104.0f), 0.0f);

		UCanvasPanelSlot* PanelSlot = Root->AddChildToCanvas(Cached(MakePanel(Bar, PanelColor, FMargin(14.0f, 6.0f), 0.0f)));
		PanelSlot->SetAnchors(FAnchors(0.0f, 0.0f, 1.0f, 0.0f));
		PanelSlot->SetOffsets(FMargin(0.0f, 0.0f, 0.0f, 40.0f));
	}

	// KPI tiles (left)
	{
		UVerticalBox* Box = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass());
		Box->AddChildToVerticalBox(MakeText(TEXT("KPI  (after warm-up)"), 10, AccentColor, true))->SetPadding(FMargin(2.0f, 0.0f, 0.0f, 6.0f));
		UUniformGridPanel* Grid = WidgetTree->ConstructWidget<UUniformGridPanel>(UUniformGridPanel::StaticClass());
		Grid->SetSlotPadding(FMargin(3.0f));
		const TCHAR* Labels[] = {
			TEXT("throughput  orders/h"), TEXT("orders done / failed"),
			TEXT("queued orders"), TEXT("mean cycle  s"),
			TEXT("utilization"), TEXT("traffic wait share"),
			TEXT("protective stops"), TEXT("operator interventions"),
			TEXT("deadlocks (unresolved)"), TEXT("footprint overlaps"),
			TEXT("worker contacts"), TEXT("min worker gap  m")};
		for (int32 Index = 0; Index < UE_ARRAY_COUNT(Labels); ++Index)
		{
			Tiles.Add(AddKpiTile(Grid, Labels[Index], Index));
		}
		Box->AddChildToVerticalBox(Grid);
		Status = MakeText(FString(), 9, DimColor);
		Box->AddChildToVerticalBox(Status)->SetPadding(FMargin(2.0f, 6.0f, 0.0f, 0.0f));

		UCanvasPanelSlot* PanelSlot = Root->AddChildToCanvas(Cached(MakePanel(Box, PanelColor, FMargin(10.0f))));
		PanelSlot->SetAutoSize(true);
		PanelSlot->SetPosition(FVector2D(12.0f, 52.0f));
	}

	// Robots and order queue (right)
	{
		UVerticalBox* Box = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass());
		Box->AddChildToVerticalBox(MakeText(TEXT("ROBOTS  (click to follow)"), 10, AccentColor, true))->SetPadding(FMargin(2.0f, 0.0f, 0.0f, 4.0f));
		const float RobotWidths[] = {10.0f, 58.0f, 62.0f, 176.0f, 52.0f, 34.0f};
		{
			UWidget* Header[] = {MakeText(FString(), 8, DimColor), MakeText(TEXT("robot"), 8, DimColor), MakeText(TEXT("state"), 8, DimColor),
				MakeText(TEXT("task"), 8, DimColor), MakeText(TEXT("m/s"), 8, DimColor), MakeText(TEXT("done"), 8, DimColor)};
			Box->AddChildToVerticalBox(MakeTableRow(Header, RobotWidths))->SetPadding(FMargin(8.0f, 0.0f, 0.0f, 2.0f));
		}
		RobotList = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass());
		// Large fleets: the table scrolls instead of pushing the order queue off the screen.
		UScrollBox* Scroll = WidgetTree->ConstructWidget<UScrollBox>(UScrollBox::StaticClass());
		Scroll->AddChild(RobotList);
		USizeBox* ScrollLimit = WidgetTree->ConstructWidget<USizeBox>(USizeBox::StaticClass());
		ScrollLimit->SetMaxDesiredHeight(MaxRobotListHeight);
		ScrollLimit->SetContent(Scroll);
		Box->AddChildToVerticalBox(ScrollLimit);

		QueueHeader = MakeText(TEXT("ORDER QUEUE"), 10, AccentColor, true);
		Box->AddChildToVerticalBox(QueueHeader)->SetPadding(FMargin(2.0f, 12.0f, 0.0f, 4.0f));
		const float OrderWidths[] = {64.0f, 70.0f, 34.0f, 150.0f, 56.0f};
		{
			UWidget* Header[] = {MakeText(TEXT("order"), 8, DimColor), MakeText(TEXT("type"), 8, DimColor), MakeText(TEXT("prio"), 8, DimColor),
				MakeText(TEXT("route"), 8, DimColor), MakeText(TEXT("waiting"), 8, DimColor)};
			Box->AddChildToVerticalBox(MakeTableRow(Header, OrderWidths))->SetPadding(FMargin(8.0f, 0.0f, 0.0f, 2.0f));
		}
		for (int32 Index = 0; Index < NumOrderRows; ++Index)
		{
			FOrderRow Row;
			Row.Id = MakeText(FString(), 9, TextColor);
			Row.Kind = MakeText(FString(), 9, DimColor);
			Row.Priority = MakeText(FString(), 9, TextColor);
			Row.Route = MakeText(FString(), 9, TextColor);
			Row.Age = MakeText(FString(), 9, TextColor);
			UWidget* Cells[] = {Row.Id, Row.Kind, Row.Priority, Row.Route, Row.Age};
			Row.Root = MakeTableRow(Cells, OrderWidths);
			Box->AddChildToVerticalBox(Row.Root)->SetPadding(FMargin(8.0f, 1.0f, 0.0f, 1.0f));
			OrderRows.Add(Row);
		}

		UCanvasPanelSlot* PanelSlot = Root->AddChildToCanvas(Cached(MakePanel(Box, PanelColor, FMargin(10.0f))));
		PanelSlot->SetAutoSize(true);
		PanelSlot->SetAnchors(FAnchors(1.0f, 0.0f));
		PanelSlot->SetAlignment(FVector2D(1.0f, 0.0f));
		PanelSlot->SetPosition(FVector2D(-12.0f, 52.0f));
	}

	// Alarms (bottom left)
	{
		UVerticalBox* Box = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass());
		AlarmHeader = MakeText(TEXT("ALARMS & WARNINGS"), 10, AccentColor, true);
		Box->AddChildToVerticalBox(AlarmHeader)->SetPadding(FMargin(2.0f, 0.0f, 0.0f, 4.0f));
		const float AlarmWidths[] = {58.0f, 62.0f, 470.0f};
		for (int32 Index = 0; Index < NumAlarmRows; ++Index)
		{
			FAlarmRow Row;
			Row.Time = MakeText(FString(), 9, DimColor);
			Row.Severity = MakeText(FString(), 8, FLinearColor::White, true);
			Row.Severity->SetJustification(ETextJustify::Center);
			Row.Badge = MakePanel(Row.Severity, SeverityColor(ETwinFleetSeverity::Info), FMargin(4.0f, 1.0f), 3.0f);
			Row.Text = MakeText(FString(), 9, TextColor);
			UWidget* Cells[] = {Row.Time, Row.Badge, Row.Text};
			Row.Root = MakeTableRow(Cells, AlarmWidths);
			Row.Root->SetVisibility(ESlateVisibility::Collapsed);
			Box->AddChildToVerticalBox(Row.Root)->SetPadding(FMargin(2.0f, 1.0f));
			AlarmRows.Add(Row);
		}

		UCanvasPanelSlot* PanelSlot = Root->AddChildToCanvas(Cached(MakePanel(Box, PanelColor, FMargin(10.0f))));
		PanelSlot->SetAutoSize(true);
		PanelSlot->SetAnchors(FAnchors(0.0f, 1.0f));
		PanelSlot->SetAlignment(FVector2D(0.0f, 1.0f));
		PanelSlot->SetPosition(FVector2D(12.0f, -12.0f));
	}
}

void UAmrControlPanel::BuildRobotRows(const FTwinFleetSim& Sim)
{
	RobotList->ClearChildren();
	RobotRows.Reset();
	RowClicks.Reset();
	const float Widths[] = {10.0f, 58.0f, 62.0f, 176.0f, 52.0f, 34.0f};
	for (const FTwinFleetRobot& Robot : Sim.GetRobots())
	{
		FRobotRow Row;
		UWidget* Swatch = MakePanel(nullptr, UTwinFleetSubsystem::RobotColor(Robot.Id), FMargin(0.0f), 2.0f);
		UTextBlock* Name = MakeText(Robot.Name, 9, TextColor, true);
		Row.State = MakeText(TEXT("-"), 8, FLinearColor::White, true);
		Row.State->SetJustification(ETextJustify::Center);
		Row.Badge = MakePanel(Row.State, FLinearColor::Gray, FMargin(4.0f, 1.0f), 3.0f);
		Row.Task = MakeText(TEXT("-"), 9, TextColor);
		Row.Speed = MakeText(TEXT("-"), 9, TextColor);
		Row.Done = MakeText(TEXT("-"), 9, TextColor);
		UWidget* Cells[] = {MakeFixed(Swatch, 10.0f, 10.0f), Name, Row.Badge, Row.Task, Row.Speed, Row.Done};

		Row.Button = WidgetTree->ConstructWidget<UAmrPanelButton>(UAmrPanelButton::StaticClass());
		FButtonStyle Style;
		Style.SetNormal(RoundedBrush(FLinearColor::White, 4.0f));
		Style.SetHovered(RoundedBrush(FLinearColor::White, 4.0f));
		Style.SetPressed(RoundedBrush(FLinearColor::White, 4.0f));
		Style.SetNormalPadding(FMargin(8.0f, 2.0f));
		Style.SetPressedPadding(FMargin(8.0f, 2.0f));
		Row.Button->SetStyle(Style);
		Row.Button->SetBackgroundColor(RowNormal);
		Row.Button->SetContent(MakeTableRow(Cells, Widths));
		UAmrRobotRowClick* Click = NewObject<UAmrRobotRowClick>(this);
		Click->Panel = this;
		Click->RobotId = Robot.Id;
		Row.Button->OnClicked.AddDynamic(Click, &UAmrRobotRowClick::HandleClicked);
		RowClicks.Add(Click);
		RobotList->AddChildToVerticalBox(Row.Button)->SetPadding(FMargin(0.0f, 1.0f));
		RobotRows.Add(Row);
	}
}

void UAmrControlPanel::ReadEvents(const FTwinFleetSim& Sim)
{
	for (const FTwinFleetEvent& Event : Sim.GetEvents())
	{
		if (Event.Seq < NextSeq)
		{
			continue;
		}
		NextSeq = Event.Seq + 1;
		const ETwinFleetSeverity Severity = SeverityOf(Event.Kind);
		if (Severity == ETwinFleetSeverity::Info)
		{
			continue;
		}
		(Severity == ETwinFleetSeverity::Alarm ? Alarms : Warnings) += 1;
		if (RecentAlarms.Num() > 0)
		{
			FAlarmEntry& Last = RecentAlarms.Last();
			if (Last.Event.Kind == Event.Kind && Last.Event.Robot == Event.Robot && Event.Robot != INDEX_NONE && Event.Time - Last.Event.Time < RepeatSeconds)
			{
				Last.Event = Event;
				++Last.Repeats;
				continue;
			}
		}
		FAlarmEntry& Entry = RecentAlarms.AddDefaulted_GetRef();
		Entry.Event = Event;
		if (RecentAlarms.Num() > AlarmRows.Num())
		{
			RecentAlarms.RemoveAt(0);
		}
	}
}

void UAmrControlPanel::Refresh()
{
	TRACE_CPUPROFILER_EVENT_SCOPE(AmrPanel_Refresh);
	const UTwinFleetSubsystem* Fleet = GetWorld() ? GetWorld()->GetSubsystem<UTwinFleetSubsystem>() : nullptr;
	const AAmrFleetGameMode* GameMode = GetWorld() ? GetWorld()->GetAuthGameMode<AAmrFleetGameMode>() : nullptr;
	if (!Fleet || !Fleet->IsReady())
	{
		RunInfo->SetText(FText::FromString(GameMode && !GameMode->GetSetupError().IsEmpty() ? GameMode->GetSetupError() : TEXT("fleet not ready")));
		return;
	}
	const FTwinFleetSim& Sim = Fleet->GetSim();
	const FTwinLayout& Layout = Sim.GetLayout();
	const FTwinFleetKpi& Kpi = Sim.GetKpi();
	const TArray<FTwinFleetRobot>& Robots = Sim.GetRobots();
	const double Now = Sim.GetSimTime();

	// Top bar
	const FTwinFleetLink::FStats& LinkStats = Fleet->GetLink().GetStats();
	const FString LinkText = !Fleet->IsLinkEnabled() ? FString(TEXT("link off"))
		: FString::Printf(TEXT("link: %d gateway(s), WMS orders %d accepted / %d rejected"), Fleet->GetGatewayCount(), LinkStats.Accepted, LinkStats.Rejected);
	RunInfo->SetText(FText::FromString(FString::Printf(TEXT("layout %s    %d x %s    traffic control %s    safety %s    workers %d    seed %d    %s"),
		*Layout.Id, Robots.Num(), *Sim.GetRobotSpec().Id, Sim.GetTraffic().IsEnabled() ? TEXT("ON") : TEXT("OFF"),
		LexToString(Sim.GetConfig().SafetyMode), Sim.GetWorkers().Num(), Sim.GetConfig().Seed, *LinkText)));
	const bool bPaused = Fleet->TimeScale <= 0.0;
	Clock->SetText(FText::FromString(bPaused ? FString::Printf(TEXT("%s   PAUSED"), *ClockText(Now))
		: FString::Printf(TEXT("%s   x%g"), *ClockText(Now), Fleet->TimeScale)));
	PauseLabel->SetText(FText::FromString(bPaused ? TEXT("Resume") : TEXT("Pause")));
	const EAmrView View = GameMode ? GameMode->GetView() : EAmrView::Top;
	ViewLabel->SetText(FText::FromString(View == EAmrView::Chase ? TEXT("View: Chase") : View == EAmrView::Free ? TEXT("View: Free") : TEXT("View: Top")));

	// KPI tiles
	const double Hours = Kpi.MeasuredSeconds / 3600.0;
	const double RobotSeconds = Kpi.MeasuredSeconds * Robots.Num();
	const FString Values[] = {
		FString::Printf(TEXT("%.1f"), Hours > 0.0 ? Kpi.OrdersDone / Hours : 0.0),
		FString::Printf(TEXT("%d / %d"), Kpi.OrdersDone, Kpi.OrdersFailed),
		FString::Printf(TEXT("%d"), Sim.NumQueued()),
		Kpi.OrdersDone > 0 ? FString::Printf(TEXT("%.1f"), Kpi.CycleSecondsSum / Kpi.OrdersDone) : FString(TEXT("-")),
		RobotSeconds > 0.0 ? FString::Printf(TEXT("%.0f %%"), 100.0 * Kpi.BusySeconds / RobotSeconds) : FString(TEXT("-")),
		RobotSeconds > 0.0 ? FString::Printf(TEXT("%.1f %%"), 100.0 * Kpi.TrafficWaitSeconds / RobotSeconds) : FString(TEXT("-")),
		FString::Printf(TEXT("%d"), Kpi.ProtectiveStops),
		FString::Printf(TEXT("%d"), Kpi.Interventions),
		FString::Printf(TEXT("%d (%d)"), Kpi.Deadlocks, Kpi.DeadlocksUnresolved),
		FString::Printf(TEXT("%d"), Kpi.Collisions),
		FString::Printf(TEXT("%d"), Kpi.WorkerContacts),
		Kpi.MinWorkerGap < 1.0e30 ? FString::Printf(TEXT("%.2f"), Kpi.MinWorkerGap) : FString(TEXT("-"))};
	const bool bBad[] = {false, Kpi.OrdersFailed > 0, false, false, false, false, false, Kpi.Interventions > 0, Kpi.DeadlocksUnresolved > 0,
		Kpi.Collisions > 0, Kpi.WorkerContacts > 0, false};
	for (int32 Index = 0; Index < Tiles.Num(); ++Index)
	{
		Tiles[Index].Value->SetText(FText::FromString(Values[Index]));
		Tiles[Index].Value->SetColorAndOpacity(FSlateColor(bBad[Index] ? FLinearColor(1.0f, 0.42f, 0.38f) : TextColor));
	}
	Status->SetText(FText::FromString(Now < Sim.GetConfig().WarmupSeconds
		? FString::Printf(TEXT("warming up: %.0f s left"), Sim.GetConfig().WarmupSeconds - Now)
		: FString::Printf(TEXT("measured %.0f s   driven %.0f m"), Kpi.MeasuredSeconds, Kpi.DrivenMeters)));

	// Robots
	if (RobotRows.Num() != Robots.Num())
	{
		BuildRobotRows(Sim);
	}
	const int32 Followed = GameMode && View == EAmrView::Chase ? GameMode->GetChaseRobot() : INDEX_NONE;
	for (int32 Index = 0; Index < Robots.Num(); ++Index)
	{
		const FTwinFleetRobot& Robot = Robots[Index];
		FRobotRow& Row = RobotRows[Index];
		FString Label;
		FLinearColor Color;
		RobotState(Sim, Robot, Label, Color);
		Row.State->SetText(FText::FromString(Label));
		Row.Badge->SetBrushColor(Color);
		Row.State->SetColorAndOpacity(FSlateColor(Label == TEXT("WAIT") || Label == TEXT("SLOW") ? BadgeDarkText : FLinearColor::White));
		FString Task = TEXT("-");
		if (Robot.Order != INDEX_NONE)
		{
			const FTwinOrder& Order = Sim.GetOrders()[Robot.Order];
			const FTwinTask& Current = Order.Tasks[Robot.TaskIndex];
			Task = FString::Printf(TEXT("%s  %s %s"), *Order.Id, LexToString(Current.Kind), *NodeName(Layout, Current.Node));
		}
		else if (Robot.Activity == ETwinRobotActivity::Return || Robot.DetourNode != INDEX_NONE)
		{
			Task = FString::Printf(TEXT("-> %s"), *NodeName(Layout, Robot.DetourNode != INDEX_NONE ? Robot.DetourNode : Robot.GoalNode));
		}
		Row.Task->SetText(FText::FromString(Task));
		Row.Speed->SetText(FText::FromString(FString::Printf(TEXT("%.2f"), FMath::Abs(Robot.State.Speed))));
		Row.Done->SetText(FText::FromString(FString::Printf(TEXT("%d"), Robot.OrdersDone)));
		Row.Button->SetBackgroundColor(Robot.Id == Followed ? RowSelected : RowNormal);
	}

	// Order queue: waiting orders, highest priority first, then oldest
	TArray<int32> Waiting;
	const TArray<FTwinOrder>& Orders = Sim.GetOrders();
	for (int32 Index = 0; Index < Orders.Num(); ++Index)
	{
		if (Orders[Index].State == ETwinOrderState::Queued)
		{
			Waiting.Add(Index);
		}
	}
	Algo::StableSort(Waiting, [&Orders](int32 A, int32 B) { return Orders[A].Priority > Orders[B].Priority; });
	QueueHeader->SetText(FText::FromString(FString::Printf(TEXT("ORDER QUEUE  (%d waiting, %d in progress)"), Waiting.Num(),
		Algo::CountIf(Robots, [](const FTwinFleetRobot& R) { return R.Order != INDEX_NONE; }))));
	for (int32 Index = 0; Index < OrderRows.Num(); ++Index)
	{
		FOrderRow& Row = OrderRows[Index];
		if (!Waiting.IsValidIndex(Index))
		{
			for (UTextBlock* Cell : {Row.Id, Row.Kind, Row.Priority, Row.Route, Row.Age})
			{
				Cell->SetText(FText::GetEmpty());
			}
			if (Index == 0)
			{
				Row.Id->SetText(FText::FromString(TEXT("(empty)")));
			}
			continue;
		}
		const FTwinOrder& Order = Orders[Waiting[Index]];
		int32 From = INDEX_NONE;
		int32 To = INDEX_NONE;
		for (const FTwinTask& Task : Order.Tasks)
		{
			if (Task.Kind == ETwinTaskKind::Wait)
			{
				continue;
			}
			From = From == INDEX_NONE ? Task.Node : From;
			To = Task.Node;
		}
		Row.Id->SetText(FText::FromString(Order.Id));
		Row.Kind->SetText(FText::FromString(Order.Macro.IsEmpty() ? FString(TEXT("tasks")) : Order.Macro));
		Row.Priority->SetText(FText::FromString(FString::Printf(TEXT("%d"), Order.Priority)));
		Row.Route->SetText(FText::FromString(From == To ? NodeName(Layout, From)
			: FString::Printf(TEXT("%s -> %s"), *NodeName(Layout, From), *NodeName(Layout, To))));
		Row.Age->SetText(FText::FromString(FString::Printf(TEXT("%.0f s"), Now - Order.CreatedTime)));
	}

	// Alarms
	ReadEvents(Sim);
	AlarmHeader->SetText(FText::FromString(FString::Printf(TEXT("ALARMS & WARNINGS  (alarms %d, warnings %d, events %lld)"), Alarms, Warnings,
		Sim.GetNextEventSeq())));
	for (int32 Index = 0; Index < AlarmRows.Num(); ++Index)
	{
		FAlarmRow& Row = AlarmRows[Index];
		// Newest at the top
		const int32 EventIndex = RecentAlarms.Num() - 1 - Index;
		if (!RecentAlarms.IsValidIndex(EventIndex))
		{
			Row.Root->SetVisibility(Index == 0 ? ESlateVisibility::Visible : ESlateVisibility::Collapsed);
			if (Index == 0)
			{
				Row.Time->SetText(FText::GetEmpty());
				Row.Severity->SetText(FText::FromString(TEXT("OK")));
				Row.Severity->SetColorAndOpacity(FSlateColor(FLinearColor::White));
				Row.Badge->SetBrushColor(FLinearColor(0.16f, 0.52f, 0.30f));
				Row.Text->SetText(FText::FromString(TEXT("no alarms")));
			}
			continue;
		}
		const FAlarmEntry& Entry = RecentAlarms[EventIndex];
		const ETwinFleetSeverity Severity = SeverityOf(Entry.Event.Kind);
		Row.Root->SetVisibility(ESlateVisibility::Visible);
		Row.Time->SetText(FText::FromString(ClockText(Entry.Event.Time)));
		Row.Severity->SetText(FText::FromString(Severity == ETwinFleetSeverity::Alarm ? TEXT("ALARM") : TEXT("WARN")));
		Row.Severity->SetColorAndOpacity(FSlateColor(Severity == ETwinFleetSeverity::Alarm ? FLinearColor::White : BadgeDarkText));
		Row.Badge->SetBrushColor(SeverityColor(Severity));
		Row.Text->SetText(FText::FromString(Entry.Repeats > 1 ? FString::Printf(TEXT("%s   x%d"), *Entry.Event.Text, Entry.Repeats) : Entry.Event.Text));
	}
}

void UAmrControlPanel::NativeTick(const FGeometry& MyGeometry, float InDeltaTime)
{
	Super::NativeTick(MyGeometry, InDeltaTime);
	RefreshLeft -= InDeltaTime;
	if (RefreshLeft <= 0.0)
	{
		RefreshLeft = RefreshSeconds;
		Refresh();
	}
}

void UAmrControlPanel::FollowRobot(int32 RobotId)
{
	if (AAmrFleetGameMode* GameMode = GetWorld()->GetAuthGameMode<AAmrFleetGameMode>())
	{
		GameMode->FollowRobot(RobotId);
	}
	RefreshLeft = 0.0;
}

void UAmrControlPanel::HandlePause()
{
	if (AAmrPlayerController* Controller = Cast<AAmrPlayerController>(GetOwningPlayer()))
	{
		Controller->TogglePause();
	}
	RefreshLeft = 0.0;
}

void UAmrControlPanel::HandleSlower()
{
	if (AAmrPlayerController* Controller = Cast<AAmrPlayerController>(GetOwningPlayer()))
	{
		Controller->Slower();
	}
	RefreshLeft = 0.0;
}

void UAmrControlPanel::HandleFaster()
{
	if (AAmrPlayerController* Controller = Cast<AAmrPlayerController>(GetOwningPlayer()))
	{
		Controller->Faster();
	}
	RefreshLeft = 0.0;
}

void UAmrControlPanel::HandleView()
{
	if (AAmrPlayerController* Controller = Cast<AAmrPlayerController>(GetOwningPlayer()))
	{
		Controller->CycleView();
	}
	RefreshLeft = 0.0;
}
