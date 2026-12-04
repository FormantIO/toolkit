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

const configuration = (rtcInfo?: ConfigurationDocument["rtcInfo"]) =>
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

  it("still connects, with no preferences, when the configuration can't be read", async () => {
    vi.spyOn(device, "getConfiguration").mockRejectedValue(
      new Error("Device has no configuration version")
    );

    await device.startRealtimeConnection();

    expect(fakeClient.connect).toHaveBeenCalledWith(
      "peer-1",
      undefined,
      undefined
    );
  });
});
