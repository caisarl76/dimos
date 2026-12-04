# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Local stand-in for the agent's chat model, to test the monitor's LLM_SLOW alert.

Answers ``POST <base>/chat/completions`` after ``--delay`` seconds with the text ``ok``.
With ``--tool NAME`` a turn that does not end in a tool result calls NAME once instead.
Start the agent with ``OPENAI_BASE_URL=http://127.0.0.1:<port>/v1``. The G1 agent models
(``openai:openai/gpt-6.2-astra``) use chat completions; a bare ``gpt-5*``/``gpt-6*`` name
makes the agent post to ``/responses`` instead, which this stub does not serve.
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import sys
import time
from typing import Any


def completion(tool: str | None, last_role: str, stream: bool) -> dict[str, Any]:
    """One chat-completion body, or its single stream chunk when *stream* is set."""
    message: dict[str, Any] = {"role": "assistant", "content": "ok"}
    finish = "stop"
    if tool and last_role != "tool":
        call = {"id": "call_1", "type": "function", "function": {"name": tool, "arguments": "{}"}}
        message = {"role": "assistant", "content": None, "tool_calls": [call]}
        finish = "tool_calls"
    body: dict[str, Any] = {
        "id": "chatcmpl-demo",
        "created": int(time.time()),
        "model": "demo",
        "object": "chat.completion.chunk" if stream else "chat.completion",
    }
    if stream:
        delta = {k: v for k, v in message.items() if v is not None}
        if "tool_calls" in delta:
            delta["tool_calls"] = [{"index": 0, **c} for c in delta["tool_calls"]]
        body["choices"] = [{"index": 0, "delta": delta, "finish_reason": finish}]
    else:
        body["choices"] = [{"index": 0, "message": message, "finish_reason": finish}]
        body["usage"] = {"prompt_tokens": 1, "completion_tokens": 1, "total_tokens": 2}
    return body


def make_handler(delay: float, tool: str | None) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            print(f"POST {self.path}", file=sys.stderr, flush=True)
            raw = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            try:
                request = json.loads(raw)
            except ValueError:
                request = {}
            messages = request.get("messages") or [{}]
            time.sleep(delay)
            if not self.path.endswith("/chat/completions"):
                self.send_error(404)
                return
            stream = bool(request.get("stream"))
            body = completion(tool, str(messages[-1].get("role", "")), stream)
            if stream:
                payload = f"data: {json.dumps(body)}\n\ndata: [DONE]\n\n".encode()
                content_type = "text/event-stream"
            else:
                payload, content_type = json.dumps(body).encode(), "application/json"
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, format: str, *args: Any) -> None:
            pass

    return Handler


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, required=True)
    p.add_argument("--delay", type=float, default=0.0)
    p.add_argument("--tool", default=None)
    args = p.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(args.delay, args.tool))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
