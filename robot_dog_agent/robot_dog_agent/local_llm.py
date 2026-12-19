"""A local llama-server as the model of agent.Agent: the same send / reset / ask_image as gemini.GeminiClient.

llama-server speaks the OpenAI chat API (/v1/chat/completions) and keeps no conversation, so the history is kept here.
Plain REST with requests, like gemini.py. Meant for Ternary Bonsai 2.5 27B (see the agent README), but any
OpenAI-compatible server that takes tools and image_url parts works.
"""
import base64
import json
import time

import requests

from robot_dog_agent.agent import Call, Reply
from robot_dog_agent.gemini import GeminiError


class LocalModelError(GeminiError):
    """A request that failed for good; the message is for the user. A GeminiError too, so the handlers that show
    a model error to the user (chat, window, team) show this one as well."""


def error_message(response):
    """The server's own words for a failed response."""
    try:
        body = response.json()
    except ValueError:
        return (response.text or '').strip()[:200]
    error = body.get('error') if isinstance(body, dict) else None
    return str(error.get('message', error)) if isinstance(error, dict) else json.dumps(body, ensure_ascii=False)[:200]


def openai_tools(declarations):
    """tools.py declares {'type': 'function', 'name', 'description', 'parameters'}; the OpenAI form nests the last
    three under 'function'."""
    def convert(d):
        if 'function' in d:
            return d
        return {'type': 'function', 'function': {k: d[k] for k in ('name', 'description', 'parameters') if k in d}}
    return [convert(d) for d in declarations]


def decode_arguments(raw):
    """The arguments of a tool call as a dict: the server sends them as a JSON string; anything else becomes {}."""
    if isinstance(raw, dict):
        return raw
    try:
        value = json.loads(raw) if isinstance(raw, str) and raw.strip() else {}
    except ValueError:
        return {}
    return value if isinstance(value, dict) else {}


class LocalClient:
    RETRY_WAITS = (2, 5, 10)  # s, while the server is loading, busy or out of reach
    TIMEOUT = 180             # s per request: a local model shares the GPU with the simulator
    RETRY_STATUS = (502, 503, 504)

    def __init__(self, base_url, model, system_instruction, tools, post=requests.post, sleep=time.sleep, say=print,
                 thinking=False, temperature=0.6, max_tokens=1024):
        """base_url: e.g. http://127.0.0.1:8080/v1. thinking: False (answer at once) or a reasoning effort
        ('medium', 'xhigh'; the model's own chat template takes these)."""
        self.url = base_url.rstrip('/') + '/chat/completions'
        self.model, self.system_instruction, self.tools = model, system_instruction, openai_tools(tools)
        self.post, self.sleep, self.say = post, sleep, say
        self.thinking, self.temperature, self.max_tokens = thinking, temperature, max_tokens
        self.messages = []

    def reset(self):
        """Forget the conversation: the next send starts a new one."""
        self.messages = []

    def send(self, text=None, results=None):
        mark = len(self.messages)
        if results is None:
            self.messages.append({'role': 'user', 'content': text})
        else:
            self.messages += [{'role': 'tool', 'tool_call_id': call.id, 'content': json.dumps(result, ensure_ascii=False)}
                              for call, result in results]
        try:
            reply, message = self._chat(self._with_system(self.messages), self.tools)
        except BaseException:
            del self.messages[mark:]  # the conversation stays as it was before this send
            raise
        self.messages.append(message)
        return reply

    def ask_image(self, prompt, jpeg):
        """The model's text answer about one JPEG picture, outside the conversation (which it leaves as it is)."""
        url = 'data:image/jpeg;base64,' + base64.b64encode(jpeg).decode('ascii')
        image = {'type': 'image_url', 'image_url': {'url': url}}
        return self._chat([{'role': 'user', 'content': [{'type': 'text', 'text': prompt}, image]}], [])[0].text

    def _with_system(self, messages):
        return ([{'role': 'system', 'content': self.system_instruction}] if self.system_instruction else []) + messages

    def _body(self, messages, tools):
        body = {'model': self.model, 'messages': messages, 'temperature': self.temperature, 'top_p': 0.95, 'top_k': 20,
                'max_tokens': self.max_tokens,
                'chat_template_kwargs': {'reasoning_effort': self.thinking} if self.thinking else {'enable_thinking': False}}
        if tools:
            body['tools'] = tools
        return body

    def _chat(self, messages, tools):
        """(Reply, the assistant message to keep in the history) of one request."""
        response = self._post(self._body(messages, tools))
        if response.status_code != 200:
            raise LocalModelError('本機模型拒絕了請求（HTTP %d）：%s' % (response.status_code, error_message(response)))
        try:
            message = response.json()['choices'][0]['message']
            content = message.get('content') or ''
            calls = [Call(c.get('id') or 'call_%d' % i, c['function']['name'],
                          decode_arguments(c['function'].get('arguments')))
                     for i, c in enumerate(message.get('tool_calls') or [])]
        except (ValueError, KeyError, IndexError, TypeError, AttributeError):
            raise LocalModelError('看不懂本機模型的回應（HTTP 200，但不是預期的格式）') from None
        kept = {'role': 'assistant', 'content': content}
        if calls:  # the thinking (reasoning_content) is not sent back
            kept['tool_calls'] = [{'type': 'function', 'id': c.id,
                                   'function': {'name': c.name, 'arguments': json.dumps(c.args, ensure_ascii=False)}}
                                  for c in calls]
        return Reply(content, calls), kept

    def _post(self, body):
        """One request, retried while the server is loading, busy or out of reach. Returns the last response."""
        for wait in self.RETRY_WAITS + (None,):
            try:
                response = self.post(self.url, headers={'Content-Type': 'application/json'}, json=body,
                                     timeout=self.TIMEOUT)
            except (requests.ConnectionError, requests.Timeout) as e:
                problem = type(e).__name__
            else:
                if response.status_code not in self.RETRY_STATUS:
                    return response
                problem = 'HTTP %d：%s' % (response.status_code, error_message(response))
            if wait is None:
                raise LocalModelError('連不上本機模型（%s）。請確認 llama-server 已啟動，網址是 %s。' % (problem, self.url))
            self.say('本機模型沒有回應，等 %d 秒再試（%s）' % (wait, problem))
            self.sleep(wait)
