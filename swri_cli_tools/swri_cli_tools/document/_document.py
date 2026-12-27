# Copyright (c) 2023-2026, Southwest Research Institute® (SwRI®)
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

import sys
import time

from natsort import natsorted
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.srv import ListParameters
import rclpy
from ros2cli.node.direct import DirectNode
from ros2cli.node.strategy import NodeStrategy
from ros2node.api import get_absolute_node_name
from ros2node.api import get_action_client_info
from ros2node.api import get_action_server_info
from ros2node.api import get_node_names
from ros2node.api import get_publisher_info
from ros2node.api import get_service_client_info
from ros2node.api import get_service_server_info
from ros2node.api import get_subscriber_info
from ros2param.api import get_value

from swri_cli_tools.api._node_info import NodeInfo
from swri_cli_tools.api._node_info import print_node_infos
from swri_cli_tools.api._parameter_info import ParameterInfo


# How long to wait to find the parameter services of all of the nodes, in seconds.
DISCOVERY_TIMEOUT = 5.0
# How long to wait for the response to each request, in seconds.
RESPONSE_TIMEOUT = 5.0


def call_service(node, client, request):
    """Return the response from a service, or None if it doesn't respond."""
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=RESPONSE_TIMEOUT)
    if not future.done():
        client.remove_pending_request(future)
        return None
    return future.result()


def get_parameters(node, target_node, list_client, get_client):
    """Return information about each of the parameters of a node."""
    response = call_service(node, list_client, ListParameters.Request())
    if response is None:
        print(f'Unable to list the parameters of {target_node}', file=sys.stderr)
        return []

    parameters = []
    responding = True
    for name in natsorted(response.result.names):
        # Get these one at a time, because one that isn't available can prevent a
        # node from returning any of the others.
        if responding:
            response = call_service(node, get_client, GetParameters.Request(names=[name]))
            if response is None:
                print(f'Unable to get the parameters of {target_node}', file=sys.stderr)
                responding = False

        if not responding:
            parameters.append(ParameterInfo(name, None, 'Unknown'))
        elif not response.values:
            parameters.append(ParameterInfo(name, ParameterType.PARAMETER_NOT_SET, 'None'))
        else:
            value = response.values[0]
            parameters.append(ParameterInfo(
                name, value.type, str(get_value(parameter_value=value))))
    return parameters


def document_system(args):
    """Document a running system."""
    nodes = {}
    names = ()
    with NodeStrategy(args) as node:
        if args.nodes is None:
            names = get_node_names(node=node, include_hidden_nodes=args.hidden)
            names = natsorted(get_absolute_node_name(name.full_name)
                              for name in names)
        else:
            names = natsorted(args.nodes)

        for name in names:
            subscribers = get_subscriber_info(
                node=node,
                remote_node_name=name,
                include_hidden=args.hidden)
            publishers = get_publisher_info(
                node=node,
                remote_node_name=name,
                include_hidden=args.hidden)
            service_servers = get_service_server_info(
                node=node,
                remote_node_name=name,
                include_hidden=args.hidden)
            service_clients = get_service_client_info(
                node=node,
                remote_node_name=name,
                include_hidden=args.hidden)
            action_servers = get_action_server_info(
                node=node,
                remote_node_name=name,
                include_hidden=args.hidden)
            action_clients = get_action_client_info(
                node=node,
                remote_node_name=name,
                include_hidden=args.hidden)

            nodes[name] = NodeInfo(name=name,
                                   publishers=publishers,
                                   subscribers=subscribers,
                                   service_servers=service_servers,
                                   service_clients=service_clients,
                                   action_servers=action_servers,
                                   action_clients=action_clients)

    with DirectNode(args) as node:
        # Look for all of the services at once, so that this only waits once if
        # several nodes don't have them.
        clients = {
            name: (node.create_client(ListParameters, f'{name}/list_parameters'),
                   node.create_client(GetParameters, f'{name}/get_parameters'))
            for name in names}
        deadline = time.monotonic() + DISCOVERY_TIMEOUT

        for name, (list_client, get_client) in clients.items():
            if not all(client.wait_for_service(max(0.0, deadline - time.monotonic()))
                       for client in (list_client, get_client)):
                print(f'{name} does not have parameter services', file=sys.stderr)
                continue
            nodes[name].add_parameters(
                get_parameters(node, name, list_client, get_client))

    print_node_infos(list(nodes.values()))
