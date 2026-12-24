"""GLM OpenAI 兼容客户端（httpx 直连 /chat/completions，票据 08：Agent 直连真 API）。

Key 在 backend/.env（SIM2REAL_GLM_API_KEY，不入 git）。默认模型 = 2026-09 实测该
账户可用档：文本/工具 glm-4.5-flash（tools 两段调用已验证）、视觉 glm-4v-flash；
glm-5/4.5/4.6 等付费档该账户 429（余额不足），切换改 .env 即可。
"""
import httpx

from app.core.config import get_settings


class GlmError(RuntimeError):
    """GLM API 非 200（429 余额不足 / 400 模型名不对 / 网络超时等）。"""

    def __init__(self, status: int, message: str):
        super().__init__(f"GLM API {status}: {message}")
        self.status = status


def build_image_content(image_b64: str, text: str) -> list[dict]:
    """多模态 user content：data URL（裸 base64 自动补前缀）+ 文本（OpenAI 兼容格式）。"""
    url = image_b64 if image_b64.startswith("data:") else f"data:image/png;base64,{image_b64}"
    return [
        {"type": "image_url", "image_url": {"url": url}},
        {"type": "text", "text": text},
    ]


class GlmClient:
    def __init__(
        self,
        api_key: str,
        base_url: str,
        chat_model: str,
        vision_model: str,
        timeout: float = 120.0,
    ):
        self._base_url = base_url.rstrip("/")
        self._headers = {"Authorization": f"Bearer {api_key}"}
        self.chat_model = chat_model
        self.vision_model = vision_model
        self._client = httpx.AsyncClient(timeout=timeout)

    @classmethod
    def from_settings(cls) -> "GlmClient":
        s = get_settings()
        return cls(s.glm_api_key, s.glm_base_url, s.glm_chat_model, s.glm_vision_model)

    async def aclose(self) -> None:
        await self._client.aclose()

    async def chat(
        self,
        messages: list[dict],
        tools: list[dict] | None = None,
        model: str | None = None,
        temperature: float = 0.6,
        max_tokens: int = 2048,
    ) -> dict:
        """一轮 /chat/completions，返回 assistant message dict（content / tool_calls）。"""
        body: dict = {
            "model": model or self.chat_model,
            "messages": messages,
            "temperature": temperature,
            "max_tokens": max_tokens,
        }
        if tools:
            body["tools"] = tools
        resp = await self._client.post(
            f"{self._base_url}/chat/completions", headers=self._headers, json=body
        )
        if resp.status_code != 200:
            try:
                detail = resp.json().get("error", {}).get("message", resp.text[:200])
            except Exception:
                detail = resp.text[:200]
            raise GlmError(resp.status_code, detail)
        return resp.json()["choices"][0]["message"]
