# Copyright 2021 PickNik Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice, this
#   list of conditions and the following disclaimer.
#
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
#
# * Neither the name of the PickNik Inc. nor the names of its contributors may
#   be used to endorse or promote products derived from this software without
#   specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

# Find the Qt major version that matches the installed rviz_common.
#
# Official Qt5Config.cmake requires COMPONENTS, but rviz_common binaries built
# with Qt5 export a bare find_package(Qt5). Some distro debs of rviz 15.1.14+
# (e.g. lyrical 15.3.0) were still built with Qt5 even though source rviz
# switched to Qt6 in 15.1.14 (https://github.com/ros2/rviz/pull/1635).
#
# Call after find_package(rviz2). Optionally pass COMPONENTS (default: Core
# Widgets). Sets QT_VERSION_MAJOR, QT_LIBRARIES, QT_VERSION_NAME, and QT_DIR
# when Qt6 is selected.
macro(moveit_find_qt_for_rviz)
  cmake_parse_arguments(_MOVEIT_QTFR "" "" "COMPONENTS" ${ARGN})
  if(NOT _MOVEIT_QTFR_COMPONENTS)
    set(_MOVEIT_QTFR_COMPONENTS Core Widgets)
  endif()
  find_package(rviz_common REQUIRED)

  if(Qt6_FOUND)
    set(QT_VERSION_MAJOR 6)
    # Hint for transitive deps that use find_package(QT NAMES Qt6 Qt5 ...) which
    # may incorrectly resolve to Qt5 due to CMake's ascending path order
    set(QT_DIR "${Qt6_DIR}")
  elseif(Qt5_FOUND)
    set(QT_VERSION_MAJOR 5)
  endif()
  find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS ${_MOVEIT_QTFR_COMPONENTS})
  set(QT_LIBRARIES Qt${QT_VERSION_MAJOR}::Widgets)
  set(QT_VERSION_NAME Qt${QT_VERSION_MAJOR})
endmacro()
