import { afterEach, describe, expect, it, vi } from "vitest";

import { startChat } from "./startChat";

describe("startChat()", () => {
  afterEach(() => {
    vi.unstubAllGlobals();
    vi.useRealTimers();
  });

  it("posts a start_chat message to the parent and resolves when it starts", async () => {
    const listeners = new Set<(event: MessageEvent) => void>();
    const postMessage = vi.fn();
    const parent = { postMessage };
    vi.stubGlobal("window", {
      parent,
      addEventListener: (_type: string, cb: (event: MessageEvent) => void) => {
        listeners.add(cb);
      },
      removeEventListener: (
        _type: string,
        cb: (event: MessageEvent) => void
      ) => {
        listeners.delete(cb);
      },
    });
    const pending = startChat("Why is this robot idle?");
    expect(postMessage).toHaveBeenCalledWith(
      { type: "start_chat", prompt: "Why is this robot idle?" },
      "*"
    );
    for (const cb of listeners) {
      cb({
        source: parent,
        data: { type: "start_chat_started" },
      } as MessageEvent);
    }
    await expect(pending).resolves.toBeUndefined();
  });

  it("rejects when the viewer cancels", async () => {
    const listeners = new Set<(event: MessageEvent) => void>();
    const parent = { postMessage: vi.fn() };
    vi.stubGlobal("window", {
      parent,
      addEventListener: (_type: string, cb: (event: MessageEvent) => void) => {
        listeners.add(cb);
      },
      removeEventListener: () => {},
    });
    const pending = startChat("Why?");
    for (const cb of listeners) {
      cb({
        source: parent,
        data: {
          type: "start_chat_failed",
          reason: "user_cancelled",
          message: "The chat was not sent.",
        },
      } as MessageEvent);
    }
    await expect(pending).rejects.toThrow(/not sent/);
  });

  it("throws before posting an empty or oversized prompt", () => {
    const postMessage = vi.fn();
    vi.stubGlobal("window", { parent: { postMessage } });
    expect(() => startChat("   ")).toThrow(/empty/);
    expect(() => startChat("x".repeat(8001))).toThrow(/8000/);
    expect(postMessage).not.toHaveBeenCalled();
  });
});
