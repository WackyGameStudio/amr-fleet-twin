#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleInterface.h"

TWINFLEET_API DECLARE_LOG_CATEGORY_EXTERN(LogTwinFleet, Log, All);

class FTwinFleetModule : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;
};
