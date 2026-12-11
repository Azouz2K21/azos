// UDP side of the image generator: receives the host's CIGI messages, keeps FAzosHostState up to
// date and answers with Start of Frame and HAT/HOT responses (docs/icd/cigi-ig.md).
// Independent of the simulator's code: the codec is AzosCigi (Private/Cigi).
#pragma once

#include "AzosHostState.h"
#include "CigiCodec.h"
#include "CoreMinimal.h"

class FSocket;
class FInternetAddr;

/** A HAT/HOT request and the host frame it came in: its answer names that frame (HostFrameLsn). */
struct FAzosHotAsk
{
	AzosCigi::FHotReq Req {};
	uint32 HostFrame = 0;
};

class FAzosCigiLink
{
public:
	~FAzosCigiLink();

	/** Bind the UDP port the host sends to. Failure is logged; false when the port cannot be used. */
	bool Open(int32 Port);
	void Close();

	/**
	 * Read every waiting datagram. Decoded packets update State; HAT/HOT requests are appended to
	 * HotRequests. Returns the number of host messages accepted.
	 */
	int32 Poll(FAzosHostState& State, TArray<FAzosHotAsk>& HotRequests);

	/** Send one IG message to the host, if known: Start of Frame, the IG state and the start check
	 *  answer (Event Notifications), a contact of the hull with the scenery (Contact, or nullptr) and
	 *  the given HOT responses (each with the LSN of its request's host frame). */
	void SendFrame(uint32 IgFrame, const TArray<AzosCigi::FHotResp>& Responses, const AzosCigi::FEvent& State,
		const AzosCigi::FEvent& Spot, const AzosCigi::FCollSegNotif* Contact);

	bool IsOpen() const { return Socket != nullptr; }
	int32 GetPort() const { return BoundPort; }
	bool HasHost() const { return HostAddr.IsValid(); }
	FString GetHostText() const;
	/** The host's address without the port, empty when unknown. */
	FString GetHostIp() const;
	/** Host messages in the last second. */
	double GetHostRate() const { return HostRate; }
	uint32 GetErrorCount() const { return ErrorCount; }
	uint64 GetMessagesIn() const { return MessagesIn; }
	uint64 GetMessagesOut() const { return MessagesOut; }
	double GetLastMessageTime() const { return LastMessageTime; }
	uint32 GetLastHostFrame() const { return LastHostFrame; }
	/** Another host sending while the current one is live (ignored), "" when none lately. */
	FString GetIgnoredHostText() const;

private:
	enum class EFail : uint8
	{
		Receive,
		TooLarge,
		BadMessage,
		NotIgControl,
		BadPacket,
		Send,
		HostChanged,
		OtherHost,
		Count
	};
	/** Log a failure: the first of each kind and then every ReportEvery-th. */
	void Report(EFail Kind, const FString& Text);
	void Handle(const uint8* Data, int32 Length, const FInternetAddr& From, FAzosHostState& State,
		TArray<FAzosHotAsk>& HotRequests);
	void Apply(const AzosCigi::FPacket& P, FAzosHostState& State, TArray<FAzosHotAsk>& HotRequests, double Now);

	FSocket* Socket = nullptr;
	TSharedPtr<FInternetAddr> HostAddr;
	TSharedPtr<FInternetAddr> IgnoredAddr; // the last host ignored (one host at a time)
	double IgnoredTime = 0.0;
	int32 BoundPort = 0;
	uint32 FailCount[static_cast<int32>(EFail::Count)] = {};
	uint32 ErrorCount = 0;
	uint64 MessagesIn = 0;
	uint64 MessagesOut = 0;
	double LastMessageTime = 0.0;
	uint32 LastHostFrame = 0;
	double RateWindowStart = 0.0;
	uint32 RateWindowCount = 0;
	double HostRate = 0.0;
	TArray<uint8> RxBuffer;
	TArray<uint8> TxBuffer;
};
