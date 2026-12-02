#pragma once

#include "CoreMinimal.h"

class FJsonObject;
class FTwinFleetSim;

/** Outbound message of the fleet link: topic, UTF-8 JSON text, MQTT QoS hint. */
struct TWINFLEET_API FTwinLinkMessage
{
	FString Topic;
	FString Payload;
	uint8 QoS = 0;
};

/**
 * External protocol of the fleet (topics under "amrtwin/v1"). Own design that borrows the VDA 5050 split into
 * order / state / events; it is not VDA 5050 compliant. Engine-free and transport-free: the caller feeds inbound
 * messages and publishes what comes out. UTwinFleetSubsystem does this over the Twin Bridge relay, so an MQTT broker
 * reaches it through the twin_common.relay gateway.
 *
 *   <prefix>/orders/submit            in   QoS 1  order from a WMS: {"order_id", "type": "transport"|"move", "from", "to",
 *                                                 "priority"?, "robot"?}
 *   <prefix>/orders/<order_id>/ack    out  QoS 1  "accepted" | "rejected" (+ reason). A repeated order_id gets the first
 *                                                 ack again and does not create a second order (safe sender retries)
 *   <prefix>/orders/<order_id>/status out  QoS 1  "queued" | "assigned" | "done" | "failed" with the robot and times
 *   <prefix>/fleet/state              out  QoS 0  robots (pose, speed, mode, order), queue length, at StateHz of sim time
 *   <prefix>/fleet/events             out  QoS 1  every fleet event (FTwinFleetEvent)
 *   <prefix>/alarms                   out  QoS 1  warning and alarm events
 *   <prefix>/fleet/kpi                out  QoS 0  running KPIs at KpiHz of sim time
 *
 * Every outbound message has the header {"schema_version": 1, "seq", "sim_time", "wall_time"}; seq counts all
 * messages of this link. Positions are layout metres (ROS convention: x east, y north, yaw counter-clockwise).
 */
class TWINFLEET_API FTwinFleetLink
{
public:
	struct FSettings
	{
		FString Prefix = TEXT("amrtwin/v1");
		/** Fleet state messages per simulated second. */
		double StateHz = 2.0;
		/** KPI messages per simulated second. */
		double KpiHz = 1.0;
		/** 2D laser scan messages per simulated second (when bPublishScans is true). */
		double ScanHz = 2.0;
		/** Publish every fleet event on <prefix>/fleet/events (alarms are published either way). */
		bool bPublishEvents = true;
		/** Opt-in: publish each robot's latest 2D laser scan on <prefix>/fleet/scans (read-only telemetry). */
		bool bPublishScans = false;
		/** Opt-in: subscribe to v2 ACS operator command, zone control, and VDA 5050 v2 topics. */
		bool bEnableControlTopics = false;
		/** Opt-in: emit VDA 5050 v2 state telemetry on vda5050/v2/twinfleet/<robot>/state. */
		bool bPublishVda5050 = false;
	};

	struct FStats
	{
		int32 Received = 0;
		int32 Accepted = 0;
		int32 Rejected = 0;
		/** Repeated order ids (ack sent again, no new order). */
		int32 Duplicates = 0;
		/** Not JSON or no order id: nothing to answer. */
		int32 Malformed = 0;
		int64 Published = 0;
	};

	static constexpr int32 SchemaVersion = 1;

	void Reset(const FSettings& InSettings);
	void Reset() { Reset(FSettings()); }

	/** Topic filters to subscribe to. */
	TArray<FString> SubscriptionFilters() const;

	/** Handle one inbound message (other topics are ignored). Orders go into Sim; replies are appended to Out. */
	void HandleInbound(FTwinFleetSim& Sim, const FString& Topic, const FString& Payload, TArray<FTwinLinkMessage>& Out);

	/** Call after stepping: order status and events from the event log, fleet state and KPIs when due. */
	void Collect(const FTwinFleetSim& Sim, TArray<FTwinLinkMessage>& Out);

	const FSettings& GetSettings() const { return Settings; }
	const FStats& GetStats() const { return Stats; }
	/** Number of orders that came over the link (accepted). */
	int32 NumExternalOrders() const { return External.Num(); }

private:
	TSharedRef<FJsonObject> Header(const FTwinFleetSim& Sim);
	void Emit(const FString& Topic, const TSharedRef<FJsonObject>& Body, uint8 QoS, TArray<FTwinLinkMessage>& Out);
	void Ack(const FTwinFleetSim& Sim, const FString& OrderId, const FString& Reason, TArray<FTwinLinkMessage>& Out);
	/** Status message for an order event: the state the event reports, with the times known at that state. */
	void Status(const FTwinFleetSim& Sim, const struct FTwinFleetEvent& Event, TArray<FTwinLinkMessage>& Out);

	FSettings Settings;
	FStats Stats;
	int64 NextSeq = 0;
	int64 NextEventSeq = 0;
	double NextStateTime = 0.0;
	double NextKpiTime = 0.0;
	double NextScanTime = 0.0;
	/** Order id -> ack payload sent for it (resent on duplicates). */
	TMap<FString, FTwinLinkMessage> Acks;
	/** Sim order index -> external order id, for accepted orders. */
	TMap<int32, FString> External;
};
