import { describe, expect, it, vi } from "vitest";

import { startChat } from "./startChat";

describe("startChat()", () => {
  it("posts a start_chat message to the parent", () => {
    const postMessage = vi.fn();
    vi.stubGlobal("window", { parent: { postMessage } });
    startChat("Why is this robot idle?");
    expect(postMessage).toHaveBeenCalledWith(
      { type: "start_chat", prompt: "Why is this robot idle?" },
      "*"
    );
    vi.unstubAllGlobals();
  });
});
