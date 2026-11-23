#pragma once

#include "CoreMinimal.h"
#include "Blueprint/UserWidget.h"
#include "Components/Button.h"
#include "TwinFleetSim.h"

#include "AmrControlPanel.generated.h"

class UAmrControlPanel;
class UBorder;
class UButton;
class UPanelWidget;
class UTextBlock;
class UVerticalBox;
class UWidget;

/** Mouse-only button: never takes keyboard focus, so the C / P / + / - shortcuts keep reaching the player controller. */
UCLASS()
class UAmrPanelButton : public UButton
{
	GENERATED_BODY()

public:
	UAmrPanelButton(const FObjectInitializer& ObjectInitializer)
		: Super(ObjectInitializer)
	{
		InitIsFocusable(false);
	}
};

/** Click target of one robot row (UButton::OnClicked needs a UFUNCTION on a UObject). */
UCLASS()
class UAmrRobotRowClick : public UObject
{
	GENERATED_BODY()

public:
	UPROPERTY()
	TObjectPtr<UAmrControlPanel> Panel;

	int32 RobotId = INDEX_NONE;

	UFUNCTION()
	void HandleClicked();
};

/**
 * Fleet control panel, UMG built in C++ (no widget asset, so it diffs and reviews like code):
 *   - top bar: run settings, simulated clock, pause / slower / faster / view buttons
 *   - KPI tiles (measured after the warm-up, same numbers as the KPI report)
 *   - robot table: state, current task, speed, orders done; click a row to follow the robot in the chase view
 *   - order queue: waiting orders with priority, route and age
 *   - alarms: warning and alarm events from the fleet event log (protective stops, interventions, deadlocks ...)
 * Reads the fleet subsystem at 5 Hz. The only thing it changes is the view and the time scale (through the player
 * controller, the same path as the keyboard shortcuts).
 */
UCLASS()
class AMRFLEETTWIN_API UAmrControlPanel : public UUserWidget
{
	GENERATED_BODY()

public:
	void FollowRobot(int32 RobotId);

protected:
	virtual void NativeOnInitialized() override;
	virtual void NativeTick(const FGeometry& MyGeometry, float InDeltaTime) override;

private:
	struct FRobotRow
	{
		UButton* Button = nullptr;
		UBorder* Badge = nullptr;
		UTextBlock* State = nullptr;
		UTextBlock* Task = nullptr;
		UTextBlock* Speed = nullptr;
		UTextBlock* Done = nullptr;
	};

	struct FOrderRow
	{
		UWidget* Root = nullptr;
		UTextBlock* Id = nullptr;
		UTextBlock* Kind = nullptr;
		UTextBlock* Priority = nullptr;
		UTextBlock* Route = nullptr;
		UTextBlock* Age = nullptr;
	};

	struct FAlarmRow
	{
		UWidget* Root = nullptr;
		UTextBlock* Time = nullptr;
		UBorder* Badge = nullptr;
		UTextBlock* Severity = nullptr;
		UTextBlock* Text = nullptr;
	};

	struct FKpiTile
	{
		UTextBlock* Value = nullptr;
		UTextBlock* Label = nullptr;
	};

	UFUNCTION()
	void HandlePause();
	UFUNCTION()
	void HandleSlower();
	UFUNCTION()
	void HandleFaster();
	UFUNCTION()
	void HandleView();

	void Refresh();
	void BuildRobotRows(const FTwinFleetSim& Sim);
	void ReadEvents(const FTwinFleetSim& Sim);

	// Widget factories (all widgets are owned by the WidgetTree)
	UTextBlock* MakeText(const FString& Text, int32 Size, const FLinearColor& Color, bool bBold = false);
	UBorder* MakePanel(UWidget* Content, const FLinearColor& Color, const FMargin& Padding, float Radius = 6.0f);
	UWidget* MakeFixed(UWidget* Content, float Width, float Height = 0.0f);
	/** Wraps a top-level panel in an invalidation box (cached layout and paint between refreshes). */
	UWidget* Cached(UWidget* Content);
	UButton* MakeButton(const FString& Label, float Width);
	UWidget* MakeTableRow(TArrayView<UWidget* const> Cells, TArrayView<const float> Widths);
	FKpiTile AddKpiTile(class UUniformGridPanel* Grid, const FString& Label, int32 Index);

	UPROPERTY()
	TArray<TObjectPtr<UAmrRobotRowClick>> RowClicks;

	UTextBlock* RunInfo = nullptr;
	UTextBlock* Clock = nullptr;
	UTextBlock* PauseLabel = nullptr;
	UTextBlock* ViewLabel = nullptr;
	UTextBlock* QueueHeader = nullptr;
	UTextBlock* AlarmHeader = nullptr;
	UTextBlock* Status = nullptr;
	UVerticalBox* RobotList = nullptr;
	TArray<FRobotRow> RobotRows;
	TArray<FOrderRow> OrderRows;
	TArray<FAlarmRow> AlarmRows;
	TArray<FKpiTile> Tiles;

	struct FAlarmEntry
	{
		FTwinFleetEvent Event;
		/** Same kind and robot again within RepeatSeconds: one row with a count instead of a flood. */
		int32 Repeats = 1;
	};

	/** Warning / alarm events, newest last (at most AlarmRows.Num()). */
	TArray<FAlarmEntry> RecentAlarms;
	int64 NextSeq = 0;
	int32 Warnings = 0;
	int32 Alarms = 0;
	double RefreshLeft = 0.0;
};
