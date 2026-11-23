#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"

#include "TwinMqttProbeCommandlet.generated.h"

/**
 * Measures an MQTT path from the engine side: connect/attach time, round-trip latency (self loop and through an
 * external echo client), burst delivery (loss, duplicates, ordering), retained delivery and UTF-8 integrity.
 * Writes a JSON report after every stage.
 *
 * Transports:
 *   -Transport=relay   (default) Twin Bridge Relay service + python -m twin_common.relay gateway (paho)
 *   -Transport=plugin  engine MQTT plugin (Experimental), kept to reproduce docs/mqtt_spike.md
 *
 *   UnrealEditor-Cmd.exe AmrFleetTwin.uproject -run=TwinMqttProbe [-Transport=relay|plugin]
 *       [-Host=127.0.0.1 -Port=1883] [-TwinBridgePort=50051] [-Count=200] [-Burst=1000] [-BurstHz=0]
 *       [-Bytes=256] [-Echo] [-Retained] [-NoBurst] [-Out=<report.json>]
 *
 * -Echo expects python/tools/mqtt_spike.py (or any client) to republish amrtwin/spike/ping to amrtwin/spike/pong.
 */
UCLASS()
class UTwinMqttProbeCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UTwinMqttProbeCommandlet();
	virtual int32 Main(const FString& Params) override;
};
