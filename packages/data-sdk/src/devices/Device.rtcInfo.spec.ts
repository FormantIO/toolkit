import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

const fakeClient = {
  isReady: () => true,
  getPeers: vi.fn(async () => [
    { id: "peer-1", deviceId: "device-1", capabilities: [], capabilitySet: {} },
  ]),
  connect: vi.fn(async () => "session-1"),
  getConnectionStatus: () => "connected",
  getConnections: () => [],
  disconnect: vi.fn(async () => {}),
  shutdown: vi.fn(async () => {}),
};

vi.mock("../AppRtcClientPools", () => ({
  getRtcClientPool: () => ({ get: () => fakeClient }),
}));

import { Device } from "./Device";
import type { ConfigurationDocument } from "./device.types";

const configuration = (rtcInfo?: unknown) =>
  ({ tags: {}, urdfFiles: [], rtcInfo } as ConfigurationDocument);

describe("Device.startRealtimeConnection rtcInfo", () => {
  let device: Device;

  beforeEach(() => {
    vi.clearAllMocks();
    device = new Device("device-1", "robot", "org-1");
  });

  afterEach(async () => {
    await device.stopRealtimeConnection().catch(() => {});
  });

  it("offers the ICE servers the device configuration asks for", async () => {
    vi.spyOn(device, "getConfiguration").mockResolvedValue(
      configuration({ useAllServers: true, rtcIceServerProtocol: "tcp" })
    );

    await device.startRealtimeConnection();

    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      { useAllServers: true, rtcIceServerProtocol: "tcp" },
      undefined
    );
  });

  it("prefers rtcInfo passed by the caller and skips the configuration fetch", async () => {
    const getConfiguration = vi.spyOn(device, "getConfiguration");

    await device.startRealtimeConnection({
      rtcInfo: { rtcIceTransportPolicies: ["turn"] },
      lockDevice: true,
    });

    expect(getConfiguration).not.toHaveBeenCalled();
    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      { rtcIceTransportPolicies: ["turn"] },
      { lockDevice: true }
    );
  });

  it("connects with no preferences when the configuration has no rtcInfo", async () => {
    const warn = vi.spyOn(console, "warn").mockImplementation(() => {});
    vi.spyOn(device, "getConfiguration").mockResolvedValue({
      tags: {},
      urdfFiles: [],
    } as ConfigurationDocument);

    await device.startRealtimeConnection();

    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      undefined,
      undefined
    );
    expect(warn).not.toHaveBeenCalled();
  });

  it("still connects, with no preferences, when the configuration can't be read", async () => {
    const warn = vi.spyOn(console, "warn").mockImplementation(() => {});
    vi.spyOn(device, "getConfiguration").mockRejectedValue(
      new Error("Device has no configuration version")
    );

    await device.startRealtimeConnection();

    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      undefined,
      undefined
    );
    expect(warn).toHaveBeenCalledTimes(1);
    expect(warn.mock.calls[0]?.[1]).toBe("Device has no configuration version");
  });

  it.each([
    ["a string", "turn"],
    ["an array", ["turn"]],
    ["null", null],
    [
      "values of the wrong type",
      {
        rtcIceTransportPolicies: "turn",
        rtcIceServerProtocol: 5349,
        useAllServers: "true",
      },
    ],
    [
      "unknown policies and protocol",
      { rtcIceTransportPolicies: ["relay"], rtcIceServerProtocol: "tls" },
    ],
    ["an empty policy list", { rtcIceTransportPolicies: [] }],
  ])("drops rtcInfo that is %s", async (_, rtcInfo) => {
    vi.spyOn(device, "getConfiguration").mockResolvedValue(
      configuration(rtcInfo)
    );

    await device.startRealtimeConnection();

    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      undefined,
      undefined
    );
  });

  it("keeps only the recognised rtcInfo values", async () => {
    vi.spyOn(device, "getConfiguration").mockResolvedValue(
      configuration({
        rtcIceTransportPolicies: ["turn", "relay", 3, "stun"],
        rtcIceServerProtocol: "tcp",
        useAllServers: 1,
        extra: "ignored",
      })
    );

    await device.startRealtimeConnection();

    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      {
        rtcIceTransportPolicies: ["turn", "stun"],
        rtcIceServerProtocol: "tcp",
      },
      undefined
    );
  });

  it("sanitises rtcInfo passed by the caller too", async () => {
    await device.startRealtimeConnection({
      rtcInfo: { useAllServers: false, rtcIceServerProtocol: "tls" as "tcp" },
    });

    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      { useAllServers: false },
      undefined
    );
  });
});
