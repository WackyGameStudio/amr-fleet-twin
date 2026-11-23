#include "TwinFleetModule.h"

#include "Modules/ModuleManager.h"

DEFINE_LOG_CATEGORY(LogTwinFleet);

void FTwinFleetModule::StartupModule()
{
	UE_LOG(LogTwinFleet, Log, TEXT("TwinFleet module started"));
}

void FTwinFleetModule::ShutdownModule()
{
}

IMPLEMENT_MODULE(FTwinFleetModule, TwinFleet)
