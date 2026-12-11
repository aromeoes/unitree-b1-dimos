"""B1Chat: the agent's conversation as JSON for the app.

DimOS's agent speaks on the streams `dimos humancli` uses: `human_input` (text in), `agent` (LangChain messages
out) and `agent_idle`. A browser cannot decode LangChain messages, so this module republishes each one as a JSON line
on `b1_chat` and forwards what the page sends on `b1_say` to `human_input`. humancli keeps working alongside.
"""

from __future__ import annotations

import json
import time
from typing import Any

from langchain_core.messages import BaseMessage
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.std_msgs.String import String


def _text(content: Any) -> str:
    if isinstance(content, str):
        return content
    if isinstance(content, list):
        return "".join(part.get("text", "") if isinstance(part, dict) else str(part) for part in content)
    return str(content)


class B1Chat(Module):
    agent: In[BaseMessage]  # the same type as the agent's Out, so autoconnect wires them
    agent_idle: In[bool]
    b1_say: In[String]

    human_input: Out[str]
    b1_chat: Out[String]  # JSON: {"role": "you" | "agent" | "tool" | "result" | "state", "text", "ts", ...}

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.agent.subscribe(self._on_agent)))
        self.register_disposable(Disposable(self.agent_idle.subscribe(self._on_idle)))
        self.register_disposable(Disposable(self.b1_say.subscribe(self._on_say)))

    def _emit(self, entry: dict[str, Any]) -> None:
        entry.setdefault("ts", time.time())
        self.b1_chat.publish(String(json.dumps(entry)))

    def _on_say(self, msg: String) -> None:
        text = (msg.data or "").strip()
        if not text:
            return
        self.human_input.publish(text)

    def _on_idle(self, idle: bool) -> None:
        self._emit({"role": "state", "text": "idle" if idle else "thinking"})

    def _on_agent(self, message: Any) -> None:
        kind = type(message).__name__
        if kind == "HumanMessage":
            self._emit({"role": "you", "text": _text(message.content)})
        elif kind == "AIMessage":
            text = _text(message.content).strip()
            if text:
                self._emit({"role": "agent", "text": text})
            for call in getattr(message, "tool_calls", None) or []:
                args = ", ".join(f"{k}={v!r}" for k, v in (call.get("args") or {}).items())
                self._emit({"role": "tool", "text": f"{call.get('name')}({args})"})
        elif kind == "ToolMessage":
            self._emit({"role": "result", "text": _text(message.content)[:600]})
