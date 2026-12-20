#!/usr/bin/env python3
# *****************************************************************************
#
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
#
# *****************************************************************************

"""initialize_origin.py exits with a clear error if its manual origin is invalid."""

import unittest

import launch
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import launch_testing
import pytest

# Values for local_xy_origins, and what the error has to say about them.
CASES = {
    'unset': (None, "'local_xy_origins' must be set"),
    'nan_in_list': ([29.45, float('nan'), 233.7, 0.0], 'The longitude must be finite'),
    'swapped_list': ([-98.61, 29.45, 233.7, 0.0], 'The latitude must be between'),
    'nan_in_yaml': (
        '[{name: swri, latitude: .nan, longitude: -98.61, altitude: 233.7}]',
        'The latitude must be finite'),
    'parser_error': ('[{name: swri', 'string value is malformed'),
    'scanner_error': ('[{name: "swri', 'string value is malformed'),
}


def origin_node(name, origins):
    parameters = {'local_xy_origin': 'swri'}
    if isinstance(origins, str):
        # Keep launch from reading the string as YAML itself.
        parameters['local_xy_origins'] = ParameterValue(origins, value_type=str)
    elif origins is not None:
        parameters['local_xy_origins'] = origins
    return Node(
        package='swri_transform_util',
        executable='initialize_origin.py',
        name=name,
        parameters=[parameters],
        output='screen',
    )


@pytest.mark.launch_test
def generate_test_description():
    nodes = {name: origin_node(name, origins) for name, (origins, _) in CASES.items()}
    return launch.LaunchDescription([
        *nodes.values(),
        launch_testing.util.KeepAliveProc(),
        launch_testing.actions.ReadyToTest(),
    ]), {'nodes': nodes}


class InvalidOriginTest(unittest.TestCase):

    def test_exits_with_a_clear_error(self, proc_info, proc_output, nodes):
        for name, (_, error) in CASES.items():
            with self.subTest(name=name):
                proc_info.assertWaitForShutdown(process=nodes[name], timeout=30)
                launch_testing.asserts.assertExitCodes(
                    proc_info, allowable_exit_codes=[1], process=nodes[name])
                proc_output.assertWaitFor(error, process=nodes[name], timeout=10, stream='stderr')
