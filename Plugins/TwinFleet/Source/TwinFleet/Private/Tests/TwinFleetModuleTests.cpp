#include "Misc/AutomationTest.h"
#include "Modules/ModuleManager.h"

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinFleetModuleLoadedTest, "AmrFleetTwin.TwinFleet.ModuleLoaded",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinFleetModuleLoadedTest::RunTest(const FString& Parameters)
{
	TestTrue(TEXT("TwinFleet module is loaded"), FModuleManager::Get().IsModuleLoaded(TEXT("TwinFleet")));
	TestTrue(TEXT("TwinBridge module is loaded"), FModuleManager::Get().IsModuleLoaded(TEXT("TwinBridge")));
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
