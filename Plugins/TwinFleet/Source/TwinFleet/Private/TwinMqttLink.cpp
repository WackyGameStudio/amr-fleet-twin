#include "TwinMqttLink.h"

#include "HAL/PlatformTime.h"
#include "IMQTTClient.h"
#include "IMQTTCoreModule.h"
#include "MQTTClientMessage.h"
#include "TwinFleetModule.h"

TSharedRef<FTwinMqttLink, ESPMode::ThreadSafe> FTwinMqttLink::Create(const FString& Host, int32 Port)
{
	TSharedRef<FTwinMqttLink, ESPMode::ThreadSafe> Link = MakeShareable(new FTwinMqttLink(FMQTTURL(Host, static_cast<uint32>(Port))));
	if (Link->Client.IsValid())
	{
		// Messages arrive on worker threads: a thread-safe weak binding never calls into a destroyed link.
		Link->MessageHandle = Link->Client->OnMessage().AddThreadSafeSP(Link, &FTwinMqttLink::HandleMessage);
	}
	return Link;
}

FTwinMqttLink::FTwinMqttLink(const FMQTTURL& InURL)
	: URL(InURL)
{
	// bForceNew: never share a client (and its message delegate) with another link in this process.
	Client = IMQTTCoreModule::Get().GetOrCreateClient(URL, /*bForceNew*/ true);
}

FTwinMqttLink::~FTwinMqttLink()
{
	if (Client.IsValid())
	{
		Client->OnMessage().Remove(MessageHandle);
	}
}

bool FTwinMqttLink::ConnectBlocking(double TimeoutSeconds, FString& OutError)
{
	if (!Client.IsValid())
	{
		OutError = TEXT("MQTT client could not be created (invalid URL?)");
		return false;
	}

	TFuture<EMQTTConnectReturnCode> Future = Client->Connect(/*bCleanSession*/ true);
	if (!Future.WaitFor(FTimespan::FromSeconds(TimeoutSeconds)))
	{
		OutError = FString::Printf(TEXT("no CONNACK from %s:%d within %.1f s (broker running?)"), *URL.Host, URL.Port, TimeoutSeconds);
		return false;
	}

	const EMQTTConnectReturnCode Code = Future.Get();
	if (Code != EMQTTConnectReturnCode::Accepted && Code != EMQTTConnectReturnCode::AlreadyConnected)
	{
		OutError = FString::Printf(TEXT("connect refused, return code %d"), static_cast<int32>(Code));
		return false;
	}
	return true;
}

bool FTwinMqttLink::SubscribeBlocking(const TArray<TPair<FString, EMQTTQualityOfService>>& Filters, double TimeoutSeconds, FString& OutError)
{
	if (!Client.IsValid())
	{
		OutError = TEXT("no MQTT client");
		return false;
	}

	TFuture<TArray<FMQTTSubscribeResult>> Future = Client->Subscribe(Filters);
	if (!Future.WaitFor(FTimespan::FromSeconds(TimeoutSeconds)))
	{
		OutError = FString::Printf(TEXT("no SUBACK within %.1f s"), TimeoutSeconds);
		return false;
	}

	const TArray<FMQTTSubscribeResult> Results = Future.Get();
	if (Results.Num() != Filters.Num())
	{
		OutError = FString::Printf(TEXT("SUBACK has %d results for %d filters"), Results.Num(), Filters.Num());
		return false;
	}
	for (int32 Index = 0; Index < Results.Num(); ++Index)
	{
		if (Results[Index].ReturnCode == EMQTTSubscribeReturnCode::Failure)
		{
			OutError = FString::Printf(TEXT("subscription refused: %s"), *Filters[Index].Key);
			return false;
		}
	}
	return true;
}

void FTwinMqttLink::Publish(const FString& Topic, const FString& Payload, EMQTTQualityOfService QoS, bool bRetain)
{
	const FTCHARToUTF8 Utf8(*Payload);
	Publish(Topic, TArray<uint8>(reinterpret_cast<const uint8*>(Utf8.Get()), Utf8.Length()), QoS, bRetain);
}

void FTwinMqttLink::Publish(const FString& Topic, TArray<uint8> Payload, EMQTTQualityOfService QoS, bool bRetain)
{
	if (Client.IsValid())
	{
		Client->Publish(Topic, Payload, QoS, bRetain);
	}
}

int32 FTwinMqttLink::Drain(TArray<FTwinRelayMessage>& Out)
{
	int32 Count = 0;
	FTwinRelayMessage Message;
	while (Inbox.Dequeue(Message))
	{
		Out.Add(MoveTemp(Message));
		++Count;
	}
	return Count;
}

bool FTwinMqttLink::IsConnected() const
{
	return Client.IsValid() && Client->IsConnected();
}

void FTwinMqttLink::Disconnect(double TimeoutSeconds)
{
	if (Client.IsValid() && Client->IsConnected())
	{
		Client->Disconnect().WaitFor(FTimespan::FromSeconds(TimeoutSeconds));
	}
}

void FTwinMqttLink::HandleMessage(const FMQTTClientMessage& Message)
{
	// Worker thread: copy only, no fleet logic here.
	FTwinRelayMessage Copy;
	Copy.AcceptedSeconds = FPlatformTime::Seconds();
	Copy.Topic = Message.Topic;
	Copy.Payload = Message.Payload;
	Copy.QoS = static_cast<uint8>(Message.QoS);
	Copy.bRetain = Message.bRetain;
	Inbox.Enqueue(MoveTemp(Copy));
}
