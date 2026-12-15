#!/usr/bin/env python3

# Software License Agreement (BSD License)
#
# Copyright (c) 2018, PickNik Robotics
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# Author: Michael Lautman

import unittest


class TestMessageHelpers(unittest.TestCase):  # noqa: D101

    def test_get_message_class(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_message_class
        from rqt_py_common_test_interfaces.msg import Val
        self.assertEqual(get_message_class('rqt_py_common_test_interfaces/Val'), Val)

    def test_get_service_class(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_service_class
        from rqt_py_common_test_interfaces.srv import AddTwoInts
        self.assertEqual(get_service_class('rqt_py_common_test_interfaces/AddTwoInts'), AddTwoInts)

    def test_get_message_text_from_class(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_message_text_from_class
        from rqt_py_common_test_interfaces.msg import ArrayVal, Val
        text = get_message_text_from_class(ArrayVal)
        expected_text = 'rqt_py_common_test_interfaces/Val[5] vals\n'
        self.assertEqual(text, expected_text)

        text = get_message_text_from_class(Val)
        self.assertEqual(text, 'float64[5] floats\n')

    def test_get_msg_type_name(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_msg_type_name
        for idl_name, msg_name in [
            ('double', 'float64'),
            ('float', 'float32'),
            ('boolean', 'bool'),
            ('octet', 'byte'),
            ('int32', 'int32'),
            ('float32', 'float32'),
            ('string', 'string'),
            ('double[9]', 'float64[9]'),
            ('sequence<double>', 'sequence<float64>'),
            ('sequence<boolean, 3>', 'sequence<bool, 3>'),
            ('geometry_msgs/Point', 'geometry_msgs/Point'),
            ('sequence<double_msgs/Float>', 'sequence<double_msgs/Float>'),
        ]:
            self.assertEqual(get_msg_type_name(idl_name), msg_name)

    def test_get_service_text_from_class(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_service_text_from_class
        from rqt_py_common_test_interfaces.srv import AddTwoInts
        text = get_service_text_from_class(AddTwoInts)
        expected_text = \
            'int64 a\n' + \
            'int64 b\n' + \
            '---\n' + \
            'int64 sum\n'
        self.assertEqual(text, expected_text)

    def test_get_message_constants_from_class(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_message_constants_from_class
        from rqt_py_common_test_interfaces.msg import Constants, Val
        # The class and an instance of it give the same constants, in definition order
        for msg in (Constants, Constants()):
            constants = get_message_constants_from_class(msg)
            self.assertEqual(
                [(name, value) for _, name, value in constants],
                [('INT8_CONST', -5), ('STRING_CONST', 'hello')])
        # A message without constants
        self.assertEqual(get_message_constants_from_class(Val), [])

    def test_get_message_constants_types_from_idl(self):  # noqa: D102
        import os
        import pathlib
        import tempfile
        from unittest import mock

        from rosidl_adapter.msg import convert_msg_to_idl
        from rqt_py_common import message_helpers
        from rqt_py_common_test_interfaces.msg import Constants
        # The test interfaces are not installed, so the share directory is replaced by a
        # temporary one with the IDL file generated from the message next to this test
        test_directory = pathlib.Path(os.path.dirname(os.path.abspath(__file__)))
        with tempfile.TemporaryDirectory() as idl_directory:
            msg_directory = pathlib.Path(idl_directory) / 'msg'
            msg_directory.mkdir()
            convert_msg_to_idl(
                test_directory, 'rqt_py_common_test_interfaces', pathlib.Path('msg/Constants.msg'),
                msg_directory)
            message_helpers._get_constant_types.cache_clear()
            try:
                with mock.patch.object(
                        message_helpers, 'get_package_share_directory',
                        return_value=idl_directory):
                    constants = message_helpers.get_message_constants_from_class(Constants)
            finally:
                message_helpers._get_constant_types.cache_clear()
        self.assertEqual(
            constants,
            [('int8', 'INT8_CONST', -5), ('string', 'STRING_CONST', 'hello')])

    def test_get_constant_type_name(self):  # noqa: D102
        from rosidl_parser.definition import BasicType
        from rosidl_parser.definition import BoundedString
        from rosidl_parser.definition import BoundedWString
        from rosidl_parser.definition import UnboundedString
        from rosidl_parser.definition import UnboundedWString
        from rqt_py_common.message_helpers import _get_constant_type_name
        self.assertEqual(_get_constant_type_name(BasicType('int8')), 'int8')
        self.assertEqual(_get_constant_type_name(UnboundedString()), 'string')
        self.assertEqual(_get_constant_type_name(UnboundedWString()), 'wstring')
        # The parser bounds string constants by the length of their value
        self.assertEqual(_get_constant_type_name(BoundedString(12)), 'string')
        self.assertEqual(_get_constant_type_name(BoundedWString(5)), 'wstring')

    def test_get_all_message_types(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_all_message_types
        all_msgs = get_all_message_types()
        self.assertTrue('rqt_py_common_test_interfaces' in all_msgs.keys())
        self.assertTrue('ArrayVal' in all_msgs['rqt_py_common_test_interfaces'])

    def test_get_all_service_types(self):  # noqa: D102
        from rqt_py_common.message_helpers import get_all_service_types
        all_srvs = get_all_service_types()
        self.assertTrue('rqt_py_common_test_interfaces' in all_srvs.keys())
        self.assertTrue('AddTwoInts' in all_srvs['rqt_py_common_test_interfaces'])
