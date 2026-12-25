# Copyright (c) 2026, C1801SYQ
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

from unittest.mock import Mock
from unittest.mock import patch

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.srv import ListParameters
from ros2node.api import TopicInfo

from swri_cli_tools.api._node_info import NodeInfo
from swri_cli_tools.document import _document


def test_node_defaults_are_independent():
    first, second = NodeInfo(), NodeInfo()
    first.add_parameter('first only')
    assert second.parameters == []
    topics = [TopicInfo('/a', []), TopicInfo('/b', [])]
    first.add_subscribers(topics)
    assert first.subscribers == topics
    assert second.subscribers == []


def test_unavailable_parameter_service():
    node = Mock()
    client = node.create_client.return_value
    client.wait_for_service.return_value = False
    info = NodeInfo('/silent')
    _document._collect_parameters(node, info)
    assert info.parameters == []
    assert client.wait_for_service.call_args.kwargs['timeout_sec'] > 0
    client.call_async.assert_not_called()
    node.destroy_client.assert_called_once_with(client)


def test_partial_parameter_results():
    node = Mock()
    listing, getting = Mock(), Mock()
    node.create_client.side_effect = [listing, getting]
    names = ListParameters.Response()
    names.result.names = ['a', 'b', 'c', 'd']
    listing.call_async.return_value.exception.return_value = None
    listing.call_async.return_value.result.return_value = names
    timeout = Mock()
    timeout.done.return_value = False
    failed, empty, valid = Mock(), Mock(), Mock()
    failed.exception.return_value = ValueError('request failed')
    empty.exception.return_value = valid.exception.return_value = None
    empty.result.return_value = GetParameters.Response()
    value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=42)
    valid.result.return_value = GetParameters.Response(values=[value])
    getting.call_async.side_effect = [timeout, failed, empty, valid]
    info = NodeInfo('/partial')
    with patch.object(_document.rclpy, 'spin_until_future_complete') as spin:
        _document._collect_parameters(node, info)
    assert all(call.kwargs['timeout_sec'] > 0 for call in spin.call_args_list)
    timeout.cancel.assert_called_once_with()
    assert [(p.param_name, p.param_value) for p in info.parameters] == [('d', '42')]
    assert node.destroy_client.call_count == 2
