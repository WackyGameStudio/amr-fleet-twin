#include "TwinFleetOrders.h"

bool FTwinMacro::Expand(const TMap<FString, int32>& Slots, TArray<FTwinTask>& OutTasks, FString& OutError) const
{
	OutTasks.Reset();
	for (const FStep& Step : Steps)
	{
		FTwinTask Task;
		Task.Kind = Step.Kind;
		Task.Seconds = Step.Seconds;
		if (Step.Kind != ETwinTaskKind::Wait)
		{
			const int32* Node = Slots.Find(Step.Slot);
			if (!Node || *Node == INDEX_NONE)
			{
				OutError = FString::Printf(TEXT("macro %s: slot '%s' not bound"), *Name, *Step.Slot);
				return false;
			}
			Task.Node = *Node;
		}
		OutTasks.Add(Task);
	}
	return true;
}

FTwinMacro FTwinMacro::Transport()
{
	FTwinMacro Macro;
	Macro.Name = TEXT("transport");
	Macro.Steps.Add({ETwinTaskKind::Pickup, TEXT("from"), 0.0});
	Macro.Steps.Add({ETwinTaskKind::Drop, TEXT("to"), 0.0});
	return Macro;
}

const TCHAR* LexToString(ETwinTaskKind Kind)
{
	switch (Kind)
	{
	case ETwinTaskKind::Pickup: return TEXT("pickup");
	case ETwinTaskKind::Drop: return TEXT("drop");
	case ETwinTaskKind::Wait: return TEXT("wait");
	default: return TEXT("move");
	}
}

const TCHAR* LexToString(ETwinOrderState State)
{
	switch (State)
	{
	case ETwinOrderState::Assigned: return TEXT("assigned");
	case ETwinOrderState::Done: return TEXT("done");
	case ETwinOrderState::Failed: return TEXT("failed");
	default: return TEXT("queued");
	}
}
