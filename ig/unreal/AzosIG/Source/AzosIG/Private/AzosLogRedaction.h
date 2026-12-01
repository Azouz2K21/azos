// Keeps the Cesium ion token and the Google Map Tiles key out of everything the IG logs.
//
// Cesium (and Unreal's HTTP module) write request URLs into the log with the token or the key in
// them, e.g. cesium-native's "Successfully refreshed Cesium ion token for URL
// https://api.cesium.com/v1/assets/2/endpoint?access_token=...". A filter sits in front of the log
// file (Saved/Logs or -AbsLog) and the console window: every line has the secrets the IG read, and
// the value of any "access_token=" or "key=" URL parameter, "Bearer" token or JSON "accessToken"
// (the short-lived asset tokens ion hands out), replaced by <redacted> before it is written.
// It is installed when the first secret is read (after the engine's start-up log backlog is
// closed, so nothing is written twice) and removed when the module shuts down.
#pragma once

#include "CoreMinimal.h"

namespace AzosLogRedaction
{
	/** Hide this value from every log line from now on; installs the filter on first use. */
	void Hide(const FString& Secret);
	/** The line as the log gets it: true and Out set when something was redacted. */
	bool Redact(const TCHAR* Line, FString& Out);
	/** Puts the original log devices back (module shutdown). */
	void Uninstall();
}
