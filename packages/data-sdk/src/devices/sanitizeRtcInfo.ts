import type { RtcInfo } from "./device.types";

/**
 * Keeps only the `RtcInfo` values realtime-sdk understands. Its ICE server
 * filter uses these values without checks: a non-array
 * `rtcIceTransportPolicies` throws inside `connect`, and an unknown policy or
 * protocol filters out every server. Anything unrecognised becomes undefined,
 * meaning "no preference" for that field. An object with no usable field
 * becomes undefined, which filters the same as no rtcInfo.
 */
export function sanitizeRtcInfo(value: unknown): RtcInfo | undefined {
  if (typeof value !== "object" || value === null || Array.isArray(value)) {
    return undefined;
  }
  const { rtcIceTransportPolicies, rtcIceServerProtocol, useAllServers } =
    value as Record<string, unknown>;
  const rtcInfo: RtcInfo = {};

  const policies = Array.isArray(rtcIceTransportPolicies)
    ? rtcIceTransportPolicies.filter(
        (policy): policy is "stun" | "turn" =>
          policy === "stun" || policy === "turn"
      )
    : [];
  // An empty list would filter out every ICE server.
  if (policies.length > 0) rtcInfo.rtcIceTransportPolicies = policies;

  if (rtcIceServerProtocol === "udp" || rtcIceServerProtocol === "tcp") {
    rtcInfo.rtcIceServerProtocol = rtcIceServerProtocol;
  }
  if (typeof useAllServers === "boolean") rtcInfo.useAllServers = useAllServers;

  return Object.keys(rtcInfo).length > 0 ? rtcInfo : undefined;
}
