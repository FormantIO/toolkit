import { sendAppMessage } from "./sendAppMessage";

/**
 * Ask the parent app to open a new chat and send `prompt` as its first
 * message. The parent decides whether chat is available and may answer with
 * `{ type: "start_chat_failed", reason, message }`.
 */
export function startChat(prompt: string) {
  sendAppMessage({ type: "start_chat", prompt });
}
