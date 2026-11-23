#include "TwinMqttProbeCommandlet.h"

#include "Dom/JsonObject.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "IMQTTClient.h"
#include "IMQTTCoreModule.h"
#include "MQTTClientSettings.h"
#include "Misc/App.h"
#include "Misc/EngineVersion.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "TwinBridgeProtocol.h"
#include "TwinBridgeServer.h"
#include "TwinFleetModule.h"
#include "TwinMqttLink.h"
#include "TwinRelayHub.h"

namespace TwinMqttProbe
{
	const TCHAR* Prefix = TEXT("amrtwin/spike/");

	FString Topic(const TCHAR* Name) { return FString(Prefix) + Name; }

	/** Payload "<seq>|xxxx..." padded to Bytes. */
	FString MakePayload(int32 Seq, int32 Bytes)
	{
		FString Payload = FString::Printf(TEXT("%d|"), Seq);
		if (Payload.Len() < Bytes)
		{
			Payload += FString::ChrN(Bytes - Payload.Len(), TEXT('x'));
		}
		return Payload;
	}

	int32 ParseSeq(const FTwinRelayMessage& Message)
	{
		const FString Text = Message.PayloadAsString();
		int32 Bar = INDEX_NONE;
		return Text.FindChar(TEXT('|'), Bar) ? FCString::Atoi(*Text.Left(Bar)) : INDEX_NONE;
	}

	/** Transport-independent view used by the measurements. */
	struct FProbeLink
	{
		TFunction<void(const FString& Topic, const FString& Payload, uint8 QoS, bool bRetain)> Publish;
		TFunction<int32(TArray<FTwinRelayMessage>& Out)> Drain;
	};

	struct FCollector
	{
		FProbeLink Link;
		TArray<FTwinRelayMessage> Pending;

		explicit FCollector(FProbeLink InLink) : Link(MoveTemp(InLink)) {}

		/** Wait until a message on Topic matches Pred (consumed) or timeout. Other messages stay pending. */
		bool WaitFor(const FString& InTopic, TFunctionRef<bool(const FTwinRelayMessage&)> Pred, double TimeoutSeconds, FTwinRelayMessage& Out)
		{
			const double Deadline = FPlatformTime::Seconds() + TimeoutSeconds;
			while (true)
			{
				Link.Drain(Pending);
				for (int32 Index = 0; Index < Pending.Num(); ++Index)
				{
					if (Pending[Index].Topic == InTopic && Pred(Pending[Index]))
					{
						Out = MoveTemp(Pending[Index]);
						Pending.RemoveAt(Index);
						return true;
					}
				}
				if (FPlatformTime::Seconds() > Deadline)
				{
					return false;
				}
				FPlatformProcess::SleepNoStats(0.0002f);
			}
		}

		void DropTopic(const FString& InTopic)
		{
			Link.Drain(Pending);
			Pending.RemoveAll([&InTopic](const FTwinRelayMessage& M) { return M.Topic == InTopic; });
		}
	};

	TSharedRef<FJsonObject> Stats(TArray<double> ValuesMs, int32 Sent)
	{
		TSharedRef<FJsonObject> Json = MakeShared<FJsonObject>();
		Json->SetNumberField(TEXT("sent"), Sent);
		Json->SetNumberField(TEXT("received"), ValuesMs.Num());
		if (ValuesMs.Num() > 0)
		{
			ValuesMs.Sort();
			auto Pct = [&ValuesMs](double P)
			{
				const int32 Index = FMath::Clamp(FMath::CeilToInt(P * ValuesMs.Num()) - 1, 0, ValuesMs.Num() - 1);
				return ValuesMs[Index];
			};
			double Sum = 0.0;
			for (double V : ValuesMs) { Sum += V; }
			Json->SetNumberField(TEXT("min_ms"), ValuesMs[0]);
			Json->SetNumberField(TEXT("p50_ms"), Pct(0.50));
			Json->SetNumberField(TEXT("p95_ms"), Pct(0.95));
			Json->SetNumberField(TEXT("max_ms"), ValuesMs.Last());
			Json->SetNumberField(TEXT("mean_ms"), Sum / ValuesMs.Num());
		}
		return Json;
	}

	/** Sequential request/reply: publish seq i, wait for seq i on ReplyTopic. */
	TSharedRef<FJsonObject> MeasureRtt(FCollector& C, const FString& SendTopic, const FString& ReplyTopic, uint8 QoS, int32 Count, int32 Bytes)
	{
		TArray<double> Rtt;
		for (int32 Seq = 0; Seq < Count; ++Seq)
		{
			const double Sent = FPlatformTime::Seconds();
			C.Link.Publish(SendTopic, MakePayload(Seq, Bytes), QoS, false);
			FTwinRelayMessage Reply;
			if (C.WaitFor(ReplyTopic, [Seq](const FTwinRelayMessage& M) { return ParseSeq(M) == Seq; }, 2.0, Reply))
			{
				Rtt.Add((Reply.AcceptedSeconds - Sent) * 1000.0);
			}
		}
		C.DropTopic(ReplyTopic);
		return Stats(MoveTemp(Rtt), Count);
	}

	/** Publish Count messages (back to back, or paced at RateHz), then collect them: loss, duplicates, order, span. */
	TSharedRef<FJsonObject> MeasureBurst(FCollector& C, const FString& InTopic, uint8 QoS, int32 Count, int32 Bytes, double RateHz)
	{
		const double Start = FPlatformTime::Seconds();
		for (int32 Seq = 0; Seq < Count; ++Seq)
		{
			C.Link.Publish(InTopic, MakePayload(Seq, Bytes), QoS, false);
			if (RateHz > 0.0)
			{
				const double Next = Start + (Seq + 1) / RateHz;
				while (FPlatformTime::Seconds() < Next) { FPlatformProcess::SleepNoStats(0.0005f); }
			}
		}
		const double Queued = FPlatformTime::Seconds();

		TSet<int32> Seen;
		int32 Received = 0, Duplicates = 0, OutOfOrder = 0, MaxSeq = -1;
		double Last = Start;
		const double Deadline = Queued + 15.0;
		while (Seen.Num() < Count && FPlatformTime::Seconds() < Deadline)
		{
			C.Link.Drain(C.Pending);
			TArray<FTwinRelayMessage> Mine;
			C.Pending.RemoveAll([&](FTwinRelayMessage& M)
			{
				if (M.Topic == InTopic) { Mine.Add(MoveTemp(M)); return true; }
				return false;
			});
			for (const FTwinRelayMessage& M : Mine)
			{
				const int32 Seq = ParseSeq(M);
				++Received;
				Last = FMath::Max(Last, M.AcceptedSeconds);
				if (Seen.Contains(Seq)) { ++Duplicates; continue; }
				Seen.Add(Seq);
				if (Seq < MaxSeq) { ++OutOfOrder; }
				MaxSeq = FMath::Max(MaxSeq, Seq);
			}
			FPlatformProcess::SleepNoStats(0.0005f);
		}

		TSharedRef<FJsonObject> Json = MakeShared<FJsonObject>();
		const double SpanS = Last - Start;
		Json->SetNumberField(TEXT("sent"), Count);
		Json->SetNumberField(TEXT("unique_received"), Seen.Num());
		Json->SetNumberField(TEXT("lost"), Count - Seen.Num());
		Json->SetNumberField(TEXT("duplicates"), Duplicates);
		Json->SetNumberField(TEXT("out_of_order"), OutOfOrder);
		Json->SetNumberField(TEXT("queue_ms"), (Queued - Start) * 1000.0);
		Json->SetNumberField(TEXT("delivery_span_ms"), SpanS * 1000.0);
		Json->SetNumberField(TEXT("msgs_per_s"), SpanS > 0.0 ? Seen.Num() / SpanS : 0.0);
		return Json;
	}
}

UTwinMqttProbeCommandlet::UTwinMqttProbeCommandlet()
{
	IsClient = false;
	IsServer = false;
	IsEditor = true;
	LogToConsole = true;
}

int32 UTwinMqttProbeCommandlet::Main(const FString& Params)
{
	using namespace TwinMqttProbe;

	FString Transport = TEXT("relay");
	FString Host = TEXT("127.0.0.1");
	int32 Port = 1883, BridgePort = TwinBridge::DefaultPort, Count = 200, Burst = 1000, Bytes = 256;
	double BurstHz = 0.0; // 0 = back to back
	FString OutPath;
	FParse::Value(*Params, TEXT("Transport="), Transport);
	FParse::Value(*Params, TEXT("Host="), Host);
	FParse::Value(*Params, TEXT("Port="), Port);
	FParse::Value(*Params, TEXT("TwinBridgePort="), BridgePort);
	FParse::Value(*Params, TEXT("Count="), Count);
	FParse::Value(*Params, TEXT("Burst="), Burst);
	FParse::Value(*Params, TEXT("BurstHz="), BurstHz);
	FParse::Value(*Params, TEXT("Bytes="), Bytes);
	FParse::Value(*Params, TEXT("Out="), OutPath);
	const bool bEcho = FParse::Param(*Params, TEXT("Echo"));
	const bool bRelay = Transport.Equals(TEXT("relay"), ESearchCase::IgnoreCase);

	TSharedRef<FJsonObject> Report = MakeShared<FJsonObject>();
	Report->SetStringField(TEXT("transport"), bRelay ? TEXT("relay") : TEXT("plugin"));
	Report->SetStringField(TEXT("broker"), FString::Printf(TEXT("%s:%d"), *Host, Port));
	Report->SetNumberField(TEXT("payload_bytes"), Bytes);
	Report->SetStringField(TEXT("engine"), FEngineVersion::Current().ToString());

	// Written after every stage so a crash still leaves the results measured so far.
	auto SaveReport = [&Report, &OutPath](const TCHAR* Stage)
	{
		Report->SetStringField(TEXT("stage_completed"), Stage);
		FString Text;
		TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Text);
		FJsonSerializer::Serialize(Report, Writer);
		UE_LOG(LogTwinFleet, Display, TEXT("MQTT_PROBE stage %s"), Stage);
		if (!OutPath.IsEmpty())
		{
			FFileHelper::SaveStringToFile(Text, *OutPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
		}
	};

	const TArray<FString> Topics = {
		Topic(TEXT("loop0")), Topic(TEXT("loop1")), Topic(TEXT("pong")),
		Topic(TEXT("burst0")), Topic(TEXT("burst1")), Topic(TEXT("utf8"))};
	// Retained deliveries crash the engine plugin; through the relay they are part of the normal run.
	const bool bRetained = bRelay || FParse::Param(*Params, TEXT("Retained"));

	FProbeLink Link;
	TUniquePtr<FTwinBridgeServer> Server;
	TSharedPtr<FTwinMqttLink, ESPMode::ThreadSafe> PluginLink;
	FString Error;
	const double SetupStart = FPlatformTime::Seconds();

	if (bRelay)
	{
		FTwinBridgeInfo Info;
		Info.EngineVersion = FEngineVersion::Current().ToString();
		Info.ProjectName = FApp::GetProjectName();
		Server = MakeUnique<FTwinBridgeServer>();
		if (!Server->Start(TwinBridge::DefaultAddress, BridgePort, Info))
		{
			UE_LOG(LogTwinFleet, Error, TEXT("MQTT_PROBE could not start Twin Bridge on port %d"), BridgePort);
			return 1;
		}
		FTwinRelayHub& Hub = Server->GetRelay();
		TArray<FString> Filters = Topics;
		if (bRetained)
		{
			Filters.Add(Topic(TEXT("retained")));
		}
		Hub.Subscribe(Filters, /*QoS*/ 1);
		Link.Publish = [&Hub](const FString& T, const FString& P, uint8 QoS, bool bRetain) { Hub.Publish(T, P, QoS, bRetain); };
		Link.Drain = [&Hub](TArray<FTwinRelayMessage>& Out) { return Hub.Drain(Out); };

		UE_LOG(LogTwinFleet, Display, TEXT("MQTT_PROBE waiting for a relay gateway on port %d (python -m twin_common.relay)"), Server->GetPort());
		const double Deadline = FPlatformTime::Seconds() + 30.0;
		while (Hub.GetGatewayCount() == 0 && FPlatformTime::Seconds() < Deadline)
		{
			FPlatformProcess::SleepNoStats(0.01f);
		}
		if (Hub.GetGatewayCount() == 0)
		{
			UE_LOG(LogTwinFleet, Error, TEXT("MQTT_PROBE no relay gateway connected within 30 s"));
			return 1;
		}
		Report->SetNumberField(TEXT("gateway_attach_ms"), (FPlatformTime::Seconds() - SetupStart) * 1000.0);
	}
	else
	{
		Report->SetNumberField(TEXT("publish_rate_hz"), GetDefault<UMQTTClientSettings>()->PublishRate);
		PluginLink = FTwinMqttLink::Create(Host, Port);
		if (!PluginLink->ConnectBlocking(5.0, Error))
		{
			UE_LOG(LogTwinFleet, Error, TEXT("MQTT_PROBE connect failed: %s"), *Error);
			return 1;
		}
		Report->SetNumberField(TEXT("connect_ms"), (FPlatformTime::Seconds() - SetupStart) * 1000.0);

		// Plugin defect: incoming PUBLISH with QoS >= 1 or retain asserts on the connection thread. Subscribing at
		// QoS 0 makes the broker downgrade deliveries; retained topics are opt-in (-Retained reproduces the crash).
		TArray<TPair<FString, EMQTTQualityOfService>> Filters;
		for (const FString& T : Topics)
		{
			Filters.Add({T, EMQTTQualityOfService::Once});
		}
		if (bRetained)
		{
			Filters.Add({Topic(TEXT("retained")), EMQTTQualityOfService::Once});
		}
		if (!PluginLink->SubscribeBlocking(Filters, 5.0, Error))
		{
			UE_LOG(LogTwinFleet, Error, TEXT("MQTT_PROBE subscribe failed: %s"), *Error);
			return 1;
		}
		Link.Publish = [PluginLink](const FString& T, const FString& P, uint8 QoS, bool bRetain)
		{
			PluginLink->Publish(T, P, static_cast<EMQTTQualityOfService>(QoS), bRetain);
		};
		Link.Drain = [PluginLink](TArray<FTwinRelayMessage>& Out) { return PluginLink->Drain(Out); };
	}

	FCollector C(Link);

	// Ready check: the first loop message proves the whole path (relay: gateway subscribed on the broker).
	{
		FTwinRelayMessage Got;
		bool bReady = false;
		const double ReadyStart = FPlatformTime::Seconds();
		for (int32 Attempt = 0; Attempt < 50 && !bReady; ++Attempt)
		{
			C.Link.Publish(Topic(TEXT("loop0")), MakePayload(-1 - Attempt, 16), 0, false);
			bReady = C.WaitFor(Topic(TEXT("loop0")), [](const FTwinRelayMessage&) { return true; }, 0.1, Got);
		}
		C.DropTopic(Topic(TEXT("loop0")));
		Report->SetNumberField(TEXT("ready_ms"), (FPlatformTime::Seconds() - ReadyStart) * 1000.0);
		if (!bReady)
		{
			UE_LOG(LogTwinFleet, Error, TEXT("MQTT_PROBE path not ready: no loop message came back within 5 s"));
			return 1;
		}
	}
	SaveReport(TEXT("ready"));

	// Retained: the echo helper publishes amrtwin/spike/retained (retain=1) at startup.
	if (bRetained)
	{
		FTwinRelayMessage Retained;
		const bool bGot = C.WaitFor(Topic(TEXT("retained")), [](const FTwinRelayMessage&) { return true; }, 2.0, Retained);
		Report->SetBoolField(TEXT("retained_received"), bGot);
		Report->SetBoolField(TEXT("retained_flag"), bGot && Retained.bRetain);
	}

	// UTF-8 integrity (payloads are converted to UTF-8 explicitly on both transports).
	{
		// "AMR-07 <arrived> | <conveyor> C2 <transfer done>" in Hangul (escaped: source stays ASCII)
		const FString Text = TEXT("AMR-07 \uB3C4\uCC29 | \uCEE8\uBCA0\uC774\uC5B4 C2 \uC774\uC1A1 \uC644\uB8CC");
		FTwinRelayMessage Got;
		C.Link.Publish(Topic(TEXT("utf8")), Text, 1, false);
		const bool bIntact = C.WaitFor(Topic(TEXT("utf8")), [](const FTwinRelayMessage&) { return true; }, 2.0, Got) && Got.PayloadAsString() == Text;
		Report->SetBoolField(TEXT("utf8_intact"), bIntact);
		Report->SetNumberField(TEXT("utf8_expected_bytes"), FTCHARToUTF8(*Text).Length());

		if (!bRelay)
		{
			// Same URL -> the module returns the link's client; its FString overload truncates non-ASCII payloads.
			TSharedPtr<IMQTTClient, ESPMode::ThreadSafe> Raw = IMQTTCoreModule::Get().GetOrCreateClient(PluginLink->GetURL(), false);
			int32 PluginBytes = -1;
			bool bPlugin = false;
			if (Raw.IsValid())
			{
				Raw->Publish(Topic(TEXT("utf8")), Text, EMQTTQualityOfService::AtLeastOnce, false);
				if (C.WaitFor(Topic(TEXT("utf8")), [](const FTwinRelayMessage&) { return true; }, 2.0, Got))
				{
					bPlugin = Got.PayloadAsString() == Text;
					PluginBytes = Got.Payload.Num();
				}
			}
			Report->SetBoolField(TEXT("utf8_plugin_fstring_intact"), bPlugin);
			Report->SetNumberField(TEXT("utf8_plugin_fstring_bytes"), PluginBytes);
		}
	}
	SaveReport(TEXT("utf8"));

	TSharedRef<FJsonObject> Rtt = MakeShared<FJsonObject>();
	Rtt->SetObjectField(TEXT("self_qos0"), MeasureRtt(C, Topic(TEXT("loop0")), Topic(TEXT("loop0")), 0, Count, Bytes));
	Rtt->SetObjectField(TEXT("self_qos1"), MeasureRtt(C, Topic(TEXT("loop1")), Topic(TEXT("loop1")), 1, Count, Bytes));
	if (bEcho)
	{
		Rtt->SetObjectField(TEXT("echo_qos1"), MeasureRtt(C, Topic(TEXT("ping")), Topic(TEXT("pong")), 1, Count, Bytes));
	}
	Report->SetObjectField(TEXT("rtt"), Rtt);
	SaveReport(TEXT("rtt"));

	if (!FParse::Param(*Params, TEXT("NoBurst")))
	{
		TSharedRef<FJsonObject> BurstJson = MakeShared<FJsonObject>();
		BurstJson->SetNumberField(TEXT("rate_hz"), BurstHz);
		Report->SetObjectField(TEXT("burst"), BurstJson);
		SaveReport(TEXT("burst_started"));
		BurstJson->SetObjectField(TEXT("qos0"), MeasureBurst(C, Topic(TEXT("burst0")), 0, Burst, Bytes, BurstHz));
		SaveReport(TEXT("burst_qos0"));
		BurstJson->SetObjectField(TEXT("qos1"), MeasureBurst(C, Topic(TEXT("burst1")), 1, Burst, Bytes, BurstHz));
		SaveReport(TEXT("burst_qos1"));
	}

	if (bRelay)
	{
		const FTwinRelayHub::FStats HubStats = Server->GetRelay().GetStats();
		Report->SetNumberField(TEXT("relay_published"), static_cast<double>(HubStats.Published));
		Report->SetNumberField(TEXT("relay_received"), static_cast<double>(HubStats.Received));
		Report->SetNumberField(TEXT("relay_dropped_no_gateway"), static_cast<double>(HubStats.DroppedNoGateway));
		Server->Stop();
	}
	else
	{
		PluginLink->Disconnect();
	}
	SaveReport(TEXT("done"));
	return 0;
}
