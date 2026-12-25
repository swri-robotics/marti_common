# Copyright (c) 2023, Southwest Research Institute® (SwRI®)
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

from natsort import natsorted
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
        for info in nodes.values():
            _collect_parameters(node, info)
    print_node_infos(list(nodes.values()))


_TIMEOUT_SEC = 5.0


def _request(node, client, request):
    try:
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=_TIMEOUT_SEC)
        if not future.done():
            future.cancel()
            return None
        error = future.exception()
        if error is not None:
            node.get_logger().warning(str(error))
            return None
        return future.result()
    except RuntimeError as exc:
        node.get_logger().warning(str(exc))
        return None


def _collect_parameters(node, info):
    listing = node.create_client(ListParameters, f'{info.name}/list_parameters')
    try:
        if not listing.wait_for_service(timeout_sec=_TIMEOUT_SEC):
            return
        response = _request(node, listing, ListParameters.Request())
        if response is None or not response.result.names:
            return
        names = natsorted(response.result.names)
    finally:
        node.destroy_client(listing)

    getting = node.create_client(GetParameters, f'{info.name}/get_parameters')
    try:
        if not getting.wait_for_service(timeout_sec=_TIMEOUT_SEC):
            return
        for name in names:
            parameter = _request(node, getting, GetParameters.Request(names=[name]))
            if parameter is None or not parameter.values:
                continue
            value = parameter.values[0]
            info.add_parameter(ParameterInfo(
                name, value.type, str(get_value(parameter_value=value))))
    finally:
        node.destroy_client(getting)
