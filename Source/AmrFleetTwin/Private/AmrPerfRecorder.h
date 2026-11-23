#pragma once

#include "CoreMinimal.h"

class UTwinFleetSubsystem;
class UWorld;

/**
 * Frame-time recorder for the performance runs (P1), driven by AAmrFleetGameMode:
 *   -AmrPerf=<seconds>          record this long after the warm-up, write the report and exit
 *   -AmrPerfWarmup=<seconds>    game time before recording (default 5)
 *   -AmrPerfOut=<path>          report path (default Saved/Perf/perf.json), format "amrtwin-perf" v1
 *
 * Per frame it keeps the frame time and the stat-unit thread times (game, render, GPU) plus the fleet subsystem's
 * tick breakdown (link, sim, visuals, debug draw). Frame rate limits are lifted for the run (t.MaxFPS 0, no vsync,
 * no smoothing) so the numbers measure cost, not the cap.
 */
class FAmrPerfRecorder
{
public:
	/** Reads the command line. False when no performance run was requested. */
	bool Configure();
	bool IsActive() const { return RecordSeconds > 0.0 && !bDone; }

	/** Call once per frame. Returns true when the run is complete and the report has been written. */
	bool Tick(const UWorld& World, const UTwinFleetSubsystem* Fleet, float DeltaSeconds);

private:
	struct FSeries
	{
		TArray<float> Values;
		void Add(double Value) { Values.Add(static_cast<float>(Value)); }
	};

	void Write(const UWorld& World, const UTwinFleetSubsystem* Fleet) const;

	double RecordSeconds = 0.0;
	double WarmupSeconds = 5.0;
	FString OutPath;
	bool bStarted = false;
	bool bDone = false;
	double StartGameTime = 0.0;
	double StartSimTime = 0.0;
	int32 StartOrdersDone = 0;
	double StartWall = 0.0;
	FSeries FrameMs;
	FSeries GameMs;
	FSeries RenderMs;
	FSeries GpuMs;
	FSeries LinkMs;
	FSeries SimMs;
	FSeries VisualsMs;
	FSeries DebugMs;
	FSeries Steps;
};
