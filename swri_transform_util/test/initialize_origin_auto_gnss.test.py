#!/usr/bin/env python3
# Software License Agreement (BSD License)
#
# Copyright (c) 2017-2026, Southwest Research Institute® (SwRI®)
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
import os
import unittest

import ament_index_python
import launch
from launch_ros.actions import Node
import launch_testing
import pytest

PKG = 'swri_transform_util'
NAME = 'test_initialize_origin'

ORIGIN_TOPIC = '/local_xy_origin'

# The course of the published GNSSFix, in degrees from north. Its ENU equivalent, 60 degrees,
# differs from the default heading of 0 and from the course itself.
COURSE = 30.0


def get_tests(*, args=[]):
    test_path = os.path.join(
            ament_index_python.get_package_prefix('swri_transform_util'),
            'share/swri_transform_util',
            'test/test_initialize_origin.py'
    )

    return launch.actions.ExecuteProcess(
            cmd=['python3', test_path, 'auto_gnss', *args],
            name='init_origin_auto_gnss_test',
            additional_env={'PYTHONBUFFERED': '1'},
            output='screen',
    )


@pytest.mark.launch_test
@launch_testing.parametrize('use_course, err_course, expected_heading', [
    # The course is ignored unless asked for.
    (False, 2.0, 0.0),
    (True, 2.0, 90.0 - COURSE),
    # A course of unknown uncertainty falls back to the default heading.
    (True, float('nan'), 0.0),
    (True, float('inf'), 0.0),
    # So does one whose uncertainty is not positive, which includes the 0 that
    # a driver leaves when it never fills the uncertainty in.
    (True, 0.0, 0.0),
    (True, -1.0, 0.0),
])
def generate_test_description(use_course, err_course, expected_heading):
    init_origin = Node(
        package='swri_transform_util',
        name='origin',
        executable='initialize_origin.py',
        parameters=[{
            'local_xy_frame': '/far_field',
            'local_xy_use_gpsfix_track': use_course,
        }]
    )

    # Not 'test_args', which launch_testing reserves for the launch arguments
    # given on its command line.
    return launch.LaunchDescription(
            [
                init_origin,
                launch_testing.util.KeepAliveProc(),
                launch_testing.actions.ReadyToTest(),
            ]
    ), {'script_args': [str(COURSE), str(err_course), str(expected_heading)]}


class AutoGnssTest(unittest.TestCase):

    def test_auto_gnss(self, launch_service, proc_info, proc_output, script_args):
        tests = get_tests(args=script_args)
        with launch_testing.tools.launch_process(
            launch_service, tests, proc_info, proc_output
        ):
            proc_info.assertWaitForStartup(process=tests, timeout=30)
            proc_info.assertWaitForShutdown(process=tests, timeout=600)
        launch_testing.asserts.assertExitCodes(proc_info, process=tests)
