import { sendAppMessage } from "./sendAppMessage";

/** Same limit the host enforces. Longer prompts are refused, not truncated. */
export const startChatMaxLength = 8000;

/** How long to wait for the parent to confirm or refuse. */
export const startChatTimeoutMs = 20_000;

/**
 * Ask the parent app to open a new chat with `prompt`.
 *
 * The prompt runs as the viewing user's agent, with that user's tools. The
 * parent asks the viewer to confirm before it creates a thread or sends
 * anything. Call this from a user gesture (a click in the module), not from
 * page load.
 *
 * The message is posted to `*` (every parent frame), so do not put device
 * or user data in the prompt. On success the promise resolves. On refusal
 * (`start_chat_failed`, including `user_cancelled`, `rate_limited`, and
 * `invalid_prompt`) or if the parent never answers, it rejects.
 */
export function startChat(
  prompt: string,
  timeoutMs: number = startChatTimeoutMs
): Promise<void> {
  if (typeof prompt !== "string") {
    throw new Error("startChat prompt must be a string");
  }
  const text = prompt.trim();
  if (!text) {
    throw new Error("startChat prompt is empty");
  }
  if (text.length > startChatMaxLength) {
    throw new Error(
      `startChat prompt is longer than ${startChatMaxLength} characters`
    );
  }
  sendAppMessage({ type: "start_chat", prompt: text });
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => {
      done(new Error("startChat timed out waiting for the parent"));
    }, timeoutMs);
    const onMessage = (event: MessageEvent) => {
      if (event.source !== window.parent) {
        return;
      }
      const data = event.data as { type?: string; message?: string } | null;
      if (!data || typeof data !== "object") {
        return;
      }
      if (data.type === "start_chat_started") {
        done();
      } else if (data.type === "start_chat_failed") {
        done(new Error(data.message || "startChat was refused"));
      }
    };
    const done = (err?: Error) => {
      clearTimeout(timer);
      window.removeEventListener("message", onMessage);
      if (err) {
        reject(err);
      } else {
        resolve();
      }
    };
    window.addEventListener("message", onMessage);
  });
}
