#pragma once

#include "CoreMinimal.h"
#include "Containers/Queue.h"
#include "MQTTShared.h"
#include "TwinRelayHub.h"

class IMQTTClient;
struct FMQTTClientMessage;

/**
 * Thin wrapper around the engine MQTT client (MQTTCore plugin, Experimental).
 *
 * Kept only as the evaluation path of the probe commandlet (-Transport=plugin): the plugin has receive-side defects
 * (docs/mqtt_spike.md), so Twin Fleet talks MQTT through the Twin Bridge relay and a gateway process instead.
 *
 * Why a wrapper:
 * - The plugin delivers messages on task-graph worker threads. The link copies them into a lock-free queue;
 *   game-thread code calls Drain() once per step, so fleet logic never runs off the game thread.
 * - FString publishing in the plugin sizes the payload by character count, not UTF-8 byte count, which truncates
 *   non-ASCII text. The link always converts to UTF-8 bytes itself.
 *
 * Plugin facts to keep in mind (checked against the UE 5.8 source, see docs/mqtt_spike.md):
 * - The client id is derived from the broker URL, so two processes using the same URL get the same id and the
 *   broker drops the older connection. Run one Twin process per broker URL (or add a username to the URL).
 * - The connection thread loops at UMQTTClientSettings::PublishRate Hz; each loop sends everything queued.
 */
class TWINFLEET_API FTwinMqttLink : public TSharedFromThis<FTwinMqttLink, ESPMode::ThreadSafe>
{
public:
	static TSharedRef<FTwinMqttLink, ESPMode::ThreadSafe> Create(const FString& Host, int32 Port);
	~FTwinMqttLink();

	/** Blocking connect for tools and tests. Returns false on timeout or refusal (reason in OutError). */
	bool ConnectBlocking(double TimeoutSeconds, FString& OutError);

	/** Blocking subscribe for tools and tests. All filters must be granted. */
	bool SubscribeBlocking(const TArray<TPair<FString, EMQTTQualityOfService>>& Filters, double TimeoutSeconds, FString& OutError);

	/** Queue a publish (UTF-8 payload). Returns immediately. */
	void Publish(const FString& Topic, const FString& Payload, EMQTTQualityOfService QoS, bool bRetain = false);
	void Publish(const FString& Topic, TArray<uint8> Payload, EMQTTQualityOfService QoS, bool bRetain = false);

	/** Move all received messages into Out (appends). Returns the number moved. Call from one thread only. */
	int32 Drain(TArray<FTwinRelayMessage>& Out);

	bool IsConnected() const;
	void Disconnect(double TimeoutSeconds = 2.0);

	const FMQTTURL& GetURL() const { return URL; }

private:
	explicit FTwinMqttLink(const FMQTTURL& InURL);
	void HandleMessage(const FMQTTClientMessage& Message);

	FMQTTURL URL;
	TSharedPtr<IMQTTClient, ESPMode::ThreadSafe> Client;
	FDelegateHandle MessageHandle;
	TQueue<FTwinRelayMessage, EQueueMode::Mpsc> Inbox;
};
