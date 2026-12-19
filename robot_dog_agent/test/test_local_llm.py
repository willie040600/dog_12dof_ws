"""LocalClient: a local llama-server (OpenAI-style /v1/chat/completions) as the model of agent.Agent."""
import base64
import json

import pytest
import requests

from robot_dog_agent import tools
from robot_dog_agent.agent import Call, Reply
from robot_dog_agent.gemini import GeminiClient, GeminiError
from robot_dog_agent.local_llm import LocalClient, LocalModelError

BASE = 'http://127.0.0.1:8080/v1'
INSTRUCTION = '你是機器狗的助手。'
ONE_TOOL = [{'type': 'function', 'name': 'go_to_place', 'description': 'Walk to a place.',
             'parameters': {'type': 'object', 'properties': {'place': {'type': 'string'}}, 'required': ['place']}}]


class Response:
    def __init__(self, status_code, body=None, text=None):
        self.status_code, self._body = status_code, body
        self.text = text if text is not None else json.dumps(body)
        self.headers = {}

    def json(self):
        if self._body is None:
            raise ValueError('not JSON')
        return self._body


def answer(content='', calls=(), reasoning=None):
    """A 200 reply as llama-server sends it: calls = [(id, name, arguments as a JSON string)]."""
    message = {'role': 'assistant', 'content': content}
    if reasoning:
        message['reasoning_content'] = reasoning
    if calls:
        message['tool_calls'] = [{'type': 'function', 'id': i, 'function': {'name': n, 'arguments': a}}
                                 for i, n, a in calls]
    return Response(200, {'choices': [{'index': 0, 'message': message, 'finish_reason': 'stop'}]})


class FakePost:
    def __init__(self, responses):
        self.responses, self.calls = list(responses), []

    def __call__(self, url, headers=None, json=None, timeout=None):
        self.calls.append({'url': url, 'headers': headers, 'json': json, 'timeout': timeout})
        response = self.responses.pop(0)
        if isinstance(response, BaseException):
            raise response
        return response


def client(responses, tools_=ONE_TOOL, **kw):
    post, sleeps, said = FakePost(responses), [], []
    c = LocalClient(BASE, 'bonsai', INSTRUCTION, tools_, post=post, sleep=sleeps.append, say=said.append, **kw)
    return c, post, sleeps, said


def test_a_text_goes_to_chat_completions_with_the_system_message_and_thinking_off():
    c, post, _, _ = client([answer('你好')])
    reply = c.send(text='去廚房')
    request = post.calls[0]
    assert request['url'] == BASE + '/chat/completions'
    assert request['json']['messages'] == [{'role': 'system', 'content': INSTRUCTION},
                                           {'role': 'user', 'content': '去廚房'}]
    assert request['json']['chat_template_kwargs'] == {'enable_thinking': False}
    assert request['json']['model'] == 'bonsai'
    assert reply == Reply('你好', [])


def test_tools_are_declared_in_the_openai_form_and_left_out_when_there_are_none():
    c, post, _, _ = client([answer('x')])
    c.send(text='hi')
    assert post.calls[0]['json']['tools'] == [{'type': 'function', 'function': {
        'name': 'go_to_place', 'description': 'Walk to a place.', 'parameters': ONE_TOOL[0]['parameters']}}]
    c, post, _, _ = client([answer('x')], tools_=[])
    c.send(text='hi')
    assert 'tools' not in post.calls[0]['json']


def test_every_real_declaration_converts():
    c, post, _, _ = client([answer('x')], tools_=tools.declarations(True))
    c.send(text='hi')
    sent = post.calls[0]['json']['tools']
    assert [t['function']['name'] for t in sent] == [d['name'] for d in tools.declarations(True)]
    assert all(t['type'] == 'function' and 'parameters' in t['function'] for t in sent)


def test_tool_calls_come_back_as_calls_with_decoded_arguments():
    c, _, _, _ = client([answer('', [('c1', 'go_to_place', '{"place": "kitchen"}')])])
    reply = c.send(text='去廚房')
    assert reply == Reply('', [Call('c1', 'go_to_place', {'place': 'kitchen'})])


@pytest.mark.parametrize('arguments', ['', 'not json', '[1, 2]', '"x"', 'null'])
def test_arguments_that_are_not_an_object_become_an_empty_dict(arguments):
    c, _, _, _ = client([answer('', [('c1', 'get_pose', arguments)])])
    assert c.send(text='x').calls == [Call('c1', 'get_pose', {})]


def test_results_follow_the_assistant_message_that_asked_for_them():
    c, post, _, _ = client([answer('', [('c1', 'go_to_place', '{"place": "kitchen"}')]), answer('到了')])
    first = c.send(text='去廚房')
    reply = c.send(results=[(first.calls[0], {'status': 'reached', 'distance_m': 0.05})])
    messages = post.calls[1]['json']['messages']
    assert messages[:2] == [{'role': 'system', 'content': INSTRUCTION}, {'role': 'user', 'content': '去廚房'}]
    assert messages[2]['role'] == 'assistant'
    assert messages[2]['tool_calls'][0]['id'] == 'c1'
    assert messages[2]['tool_calls'][0]['function'] == {'name': 'go_to_place', 'arguments': '{"place": "kitchen"}'}
    assert messages[3] == {'role': 'tool', 'tool_call_id': 'c1',
                           'content': json.dumps({'status': 'reached', 'distance_m': 0.05})}
    assert reply.text == '到了'


def test_two_calls_in_one_reply_get_two_tool_messages_in_order():
    c, post, _, _ = client([answer('', [('a', 'get_pose', '{}'), ('b', 'go_to_place', '{"place": "x"}')]), answer('ok')])
    first = c.send(text='x')
    c.send(results=[(first.calls[0], {'status': 'ok'}), (first.calls[1], {'status': 'failed'})])
    tool_messages = [m for m in post.calls[1]['json']['messages'] if m['role'] == 'tool']
    assert [m['tool_call_id'] for m in tool_messages] == ['a', 'b']


def test_the_thinking_of_the_model_is_not_sent_back():
    c, post, _, _ = client([answer('好', reasoning='想了很久'), answer('again')])
    c.send(text='one')
    c.send(text='two')
    assistant = post.calls[1]['json']['messages'][2]
    assert assistant == {'role': 'assistant', 'content': '好'}


def test_reset_forgets_the_conversation():
    c, post, _, _ = client([answer('a'), answer('b')])
    c.send(text='one')
    c.reset()
    c.send(text='two')
    assert post.calls[1]['json']['messages'] == [{'role': 'system', 'content': INSTRUCTION},
                                                 {'role': 'user', 'content': 'two'}]


def test_a_failed_send_leaves_the_conversation_as_it_was():
    c, post, _, _ = client([answer('a'), Response(400, {'error': {'message': 'bad'}}), answer('c')])
    c.send(text='one')
    with pytest.raises(LocalModelError):
        c.send(text='two')
    c.send(text='three')
    users = [m['content'] for m in post.calls[2]['json']['messages'] if m['role'] == 'user']
    assert users == ['one', 'three']


def test_no_system_message_when_the_instruction_is_empty():
    post = FakePost([answer('x')])
    LocalClient(BASE, 'bonsai', '', [], post=post, sleep=lambda s: None, say=print).send(text='hi')
    assert post.calls[0]['json']['messages'] == [{'role': 'user', 'content': 'hi'}]


def test_ask_image_is_a_one_off_request_with_the_picture_inline():
    c, post, _, _ = client([answer('x'), answer('[]'), answer('z')])
    c.send(text='hi')
    text = c.ask_image('what is there?', b'\xff\xd8jpeg')
    content = post.calls[1]['json']['messages'][-1]['content']
    assert post.calls[1]['json']['messages'] == [{'role': 'user', 'content': content}]  # no history, no system
    assert content[0] == {'type': 'text', 'text': 'what is there?'}
    assert content[1]['image_url']['url'] == 'data:image/jpeg;base64,' + base64.b64encode(b'\xff\xd8jpeg').decode()
    assert 'tools' not in post.calls[1]['json']
    assert text == '[]'
    c.send(text='again')  # the one-off picture did not enter the conversation
    assert [m['role'] for m in post.calls[2]['json']['messages']] == ['system', 'user', 'assistant', 'user']


def test_a_busy_or_unreachable_server_is_retried_with_waits():
    c, post, sleeps, said = client([requests.ConnectionError('down'), Response(503, {'error': {'message': 'Loading model'}}),
                                    answer('ok')])
    assert c.send(text='x').text == 'ok'
    assert sleeps == list(LocalClient.RETRY_WAITS[:2])
    assert len(post.calls) == 3 and len(said) == 2


def test_giving_up_says_what_to_check():
    c, _, sleeps, _ = client([requests.ConnectionError('down')] * (len(LocalClient.RETRY_WAITS) + 1))
    with pytest.raises(LocalModelError) as e:
        c.send(text='x')
    assert 'llama-server' in str(e.value)
    assert len(sleeps) == len(LocalClient.RETRY_WAITS)


def test_a_refused_request_carries_the_servers_words_and_is_not_retried():
    c, post, sleeps, _ = client([Response(400, {'error': {'message': 'context too long'}})])
    with pytest.raises(LocalModelError) as e:
        c.send(text='x')
    assert 'context too long' in str(e.value) and 'HTTP 400' in str(e.value)
    assert sleeps == [] and len(post.calls) == 1


@pytest.mark.parametrize('response', [Response(200, {'nothing': 1}), Response(200, {'choices': []}),
                                      Response(200, None, text='<html>')])
def test_a_reply_in_an_unexpected_shape_is_reported(response):
    c, _, _, _ = client([response])
    with pytest.raises(LocalModelError):
        c.send(text='x')


def test_an_answer_with_no_text_and_no_calls_is_an_empty_reply():
    c, _, _, _ = client([Response(200, {'choices': [{'message': {'role': 'assistant', 'content': None}}]})])
    assert c.send(text='x') == Reply('', [])


def test_errors_are_gemini_errors_too_so_the_existing_handlers_show_them():
    assert issubclass(LocalModelError, GeminiError)


def test_thinking_can_be_turned_on_with_an_effort():
    c, post, _, _ = client([answer('x')], thinking='medium')
    c.send(text='x')
    assert post.calls[0]['json']['chat_template_kwargs'] == {'reasoning_effort': 'medium'}


def test_the_same_three_calls_as_the_gemini_client():
    for name in ('send', 'reset', 'ask_image'):
        assert callable(getattr(LocalClient, name)) and callable(getattr(GeminiClient, name))
