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

import pytest
from rcl_interfaces.msg import ParameterType
from ros2node.api import TopicInfo

from swri_cli_tools.api._node_info import NodeInfo
from swri_cli_tools.api._node_info import print_node_infos
from swri_cli_tools.api._parameter_info import ParameterInfo

LISTS = [
    'publishers',
    'subscribers',
    'service_servers',
    'service_clients',
    'action_servers',
    'action_clients',
    'parameters',
]

# There isn't a method to add more than one action server.
ADD_LISTS = [name for name in LISTS if name != 'action_servers']


@pytest.mark.parametrize('name', LISTS)
def test_nodes_do_not_share_lists(name):
    first = NodeInfo(name='/first')
    second = NodeInfo(name='/second')

    getattr(first, name).append('item')

    assert getattr(first, name) == ['item']
    assert getattr(second, name) == []
    assert getattr(NodeInfo(name='/third'), name) == []


@pytest.mark.parametrize('name', LISTS)
def test_add_one(name):
    node = NodeInfo(name='/node')
    add = getattr(node, 'add_' + name[:-1])

    add('a')
    add('b')

    assert getattr(node, name) == ['a', 'b']


@pytest.mark.parametrize('name', ADD_LISTS)
def test_add_list(name):
    original = ['a']
    node = NodeInfo(name='/node', **{name: original})

    getattr(node, 'add_' + name)(['b', 'c'])

    assert getattr(node, name) == ['a', 'b', 'c']
    assert original == ['a']


def test_print_node_infos(capsys):
    first = NodeInfo(name='/first')
    first.add_subscribers([TopicInfo('/chatter', ['std_msgs/msg/String'])])
    first.add_parameter(ParameterInfo('rate', ParameterType.PARAMETER_INTEGER, '5'))
    second = NodeInfo(name='/second')

    print_node_infos([first, second])

    first_output, second_output = capsys.readouterr().out.split('- /second:')
    assert '- /chatter:\n            std_msgs/msg/String\n' in first_output
    assert '- rate:\n            - integer\n            - 5\n' in first_output
    assert '/chatter' not in second_output
    assert 'rate' not in second_output
