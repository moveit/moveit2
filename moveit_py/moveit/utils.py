# Software License Agreement (BSD License)
#
# Copyright (c) 2022, Peter David Fagan
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Willow Garage, Inc. nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Peter David Fagan

from typing import List, Optional

import sys
import traceback
import yaml

from tempfile import NamedTemporaryFile


def create_params_file_from_dict(params, node_name):
    with NamedTemporaryFile(mode="w", prefix="launch_params_", delete=False) as h:
        param_file_path = h.name
        param_dict = {node_name: {"ros__parameters": params}}
        yaml.dump(param_dict, h, default_flow_style=False)
        return param_file_path


def get_launch_params_filepaths(cli_args: Optional[List[str]] = None) -> List[str]:
    """
    Return the path values after --params-file arguments.

    Raise ValueError if an argument is missing its path.
    """
    if cli_args is None:
        cli_args = sys.argv

    paths = []
    for index, arg in enumerate(cli_args):
        if arg != "--params-file":
            continue
        if (
            index + 1 >= len(cli_args)
            or not cli_args[index + 1]
            or cli_args[index + 1].startswith("-")
        ):
            raise ValueError("--params-file requires a path")
        paths.append(cli_args[index + 1])
    return paths
