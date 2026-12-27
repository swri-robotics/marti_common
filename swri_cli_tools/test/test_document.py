# Copyright (c) 2026, Southwest Research Institute® (SwRI®)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
#       names of its contributors may be used to endorse or promote products
#       derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
# DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

from argparse import Namespace
import threading
import time

import pytest
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.srv import ListParameters
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from swri_cli_tools.document import _document
from swri_cli_tools.document import document_system


class RosSystem:
    """Runs nodes in the background."""

    def __init__(self):
        self._context = Context()
        self._context.init()
        self._executor = SingleThreadedExecutor(context=self._context)
        self._nodes = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin)

    def _spin(self):
        while not self._stop.is_set():
            self._executor.spin_once(timeout_sec=0.05)

    def add_node(self, name, spin=True, **kwargs):
        node = Node(name, context=self._context, **kwargs)
        self._nodes.append(node)
        if spin:
            self._executor.add_node(node)
        return node

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join()
        self._executor.shutdown()
        for node in self._nodes:
            node.destroy_node()
        self._context.try_shutdown()


@pytest.fixture
def system():
    ros_system = RosSystem()
    yield ros_system
    ros_system.stop()


def document(system, names, capsys):
    """Return what is printed for each node, and the errors."""
    system.start()
    document_system(Namespace(nodes=names, hidden=False, no_daemon=True, spin_time=1.0))
    captured = capsys.readouterr()
    output = {}
    for section in ('\n' + captured.out).split('\n- ')[1:]:
        name, _, text = section.partition(':\n')
        output[name] = text.partition('    - Parameters:\n')[2].splitlines()
    return output, captured.err


def parameter_lines(name, param_type, value):
    return [f'        - {name}:', f'            - {param_type}', f'            - {value}']


def add_parameter_services(node, names, get_callback):
    def list_callback(request, response):
        response.result.names = names
        return response

    name = node.get_fully_qualified_name()
    node.create_service(ListParameters, name + '/list_parameters', list_callback)
    node.create_service(GetParameters, name + '/get_parameters', get_callback)


def test_nodes_without_parameter_services(system, capsys):
    missing = [f'/doc_missing_{i}' for i in range(5)]
    for name in missing:
        system.add_node(name[1:], start_parameter_services=False)
    system.add_node('doc_normal').declare_parameter('rate', 5)

    start = time.monotonic()
    output, errors = document(system, missing + ['/doc_normal'], capsys)
    elapsed = time.monotonic() - start

    for name in missing:
        assert output[name] == []
        assert name in errors
    lines = output['/doc_normal']
    index = lines.index('        - rate:')
    assert lines[index:index + 3] == parameter_lines('rate', 'integer', '5')
    assert '/doc_normal' not in errors
    # It should not wait separately for each of the nodes.
    assert elapsed < 3 * _document.DISCOVERY_TIMEOUT


def test_parameter_without_a_value(system, capsys):
    def get_callback(request, response):
        # rclcpp returns nothing if a parameter isn't available.
        if request.names == ['second']:
            response.values = [ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value='text')]
        return response

    node = system.add_node('doc_no_value', start_parameter_services=False)
    add_parameter_services(node, ['first', 'second'], get_callback)

    output, errors = document(system, ['/doc_no_value'], capsys)

    assert output['/doc_no_value'] == (
        parameter_lines('first', 'Not set', 'None') +
        parameter_lines('second', 'string', 'text')), errors


def test_list_request_fails(system, capsys, monkeypatch):
    monkeypatch.setattr(_document, 'RESPONSE_TIMEOUT', 2.0)
    # This has parameter services, but they never respond.
    system.add_node('doc_stuck', spin=False)
    system.add_node('doc_normal').declare_parameter('rate', 5)

    output, errors = document(system, ['/doc_stuck', '/doc_normal'], capsys)

    assert output['/doc_stuck'] == []
    assert '/doc_stuck' in errors
    assert '        - rate:' in output['/doc_normal'], errors


def test_get_request_fails(system, capsys, monkeypatch):
    monkeypatch.setattr(_document, 'RESPONSE_TIMEOUT', 2.0)
    names = [f'param_{i}' for i in range(20)]
    calls = []
    stop = threading.Event()

    def get_callback(request, response):
        calls.append(request.names)
        stop.wait(10.0)
        return response

    node = system.add_node('doc_slow', start_parameter_services=False)
    add_parameter_services(node, names, get_callback)

    output, errors = document(system, ['/doc_slow'], capsys)
    stop.set()

    # The names are still known, but it should not wait for each of the values.
    assert output['/doc_slow'] == sum(
        (parameter_lines(name, 'Unknown', 'Unknown') for name in names), []), errors
    assert '/doc_slow' in errors
    assert len(calls) == 1
