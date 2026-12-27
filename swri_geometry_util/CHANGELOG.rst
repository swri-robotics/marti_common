^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package swri_geometry_util
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.0.0 (2026-12-27)
------------------
* Linting CHANGELOG (`#1017 <https://github.com/swri-robotics/marti_common/issues/1017>`_)
* Fix crash for polygons with NaN coordinates (`#1008 <https://github.com/swri-robotics/marti_common/issues/1008>`_)
* Switch headers to .hpp (`#998 <https://github.com/swri-robotics/marti_common/issues/998>`_)
* Cleaning up copyrights, C++ target versions, and CMake target versions (`#997 <https://github.com/swri-robotics/marti_common/issues/997>`_)
* Fix a missed intersection and a memory leak in Polygon (`#981 <https://github.com/swri-robotics/marti_common/issues/981>`_)
* Fix parallel checks for short line segments (`#980 <https://github.com/swri-robotics/marti_common/issues/980>`_)
* Cubic spline edge cases (`#979 <https://github.com/swri-robotics/marti_common/issues/979>`_)
* Normalize the plane normal in ProjectPointToPlane (`#978 <https://github.com/swri-robotics/marti_common/issues/978>`_)
* Fix PointOnLineSegment (`#977 <https://github.com/swri-robotics/marti_common/issues/977>`_)
* Fixing issues identified by Include What You Use (`#853 <https://github.com/swri-robotics/marti_common/issues/853>`_)
* Updating documentation (`#838 <https://github.com/swri-robotics/marti_common/issues/838>`_)
* Standardize BSD license headers and enable ament_copyright (`#824 <https://github.com/swri-robotics/marti_common/issues/824>`_)
* Enable cppcheck (`#823 <https://github.com/swri-robotics/marti_common/issues/823>`_)
* Enable cpplint (`#822 <https://github.com/swri-robotics/marti_common/issues/822>`_)
* Reformat C++ with ament_uncrustify and enable uncrustify (`#821 <https://github.com/swri-robotics/marti_common/issues/821>`_)
* Enable flake8 and pep257 (`#820 <https://github.com/swri-robotics/marti_common/issues/820>`_)
* Add ament_lint_auto and pre-commit, enable xmllint and lint_cmake (`#819 <https://github.com/swri-robotics/marti_common/issues/819>`_)
* Contributors: David Anthony

3.12.0 (2026-09-20)
-------------------
* Clean up dependencies and narrow location where they are accessed (`#813 <https://github.com/swri-robotics/marti_common/issues/813>`_)
* Cleaning up CMake code by updating versions, standards, scope, and dead code (`#811 <https://github.com/swri-robotics/marti_common/issues/811>`_)
* Contributors: David Anthony

3.11.0 (2026-09-12)
-------------------

3.10.0 (2026-09-11)
-------------------

3.9.1 (2026-08-19)
------------------
* Removing unnecessary dependency on pkg-config (`#797 <https://github.com/swri-robotics/marti_common/issues/797>`_)
* Handling self-intersecting polygons (`#793 <https://github.com/swri-robotics/marti_common/issues/793>`_)
* Contributors: David Anthony

3.9.0 (2026-06-02)
------------------

3.8.8 (2026-05-06)
------------------

3.8.7 (2025-07-18)
------------------

3.8.6 (2025-07-17)
------------------

3.8.5 (2025-06-25)
------------------

3.8.4 (2025-06-10)
------------------
* Add dependency on libopencv-dev for pkgs directly using OpenCV (`#781 <https://github.com/swri-robotics/marti_common/issues/781>`_)
* Contributors: Christophe Bedard

3.8.3 (2025-06-03)
------------------

3.8.2 (2025-06-02)
------------------
* Dependency cleanup (`#774 <https://github.com/swri-robotics/marti_common/issues/774>`_)
* Contributors: DangitBen

3.8.1 (2025-05-29)
------------------

3.8.0 (2025-05-27)
------------------
* Updates for Rolling (`#771 <https://github.com/swri-robotics/marti_common/issues/771>`_)

  * Removed obsolete ament macros
  * Removed boost in favor of standard library functionality
  * Deprecated swri_system_util
* Contributors: David Anthony

3.7.6 (2025-05-22)
------------------
* Reverting changes back to 3.7.4 (`#770 <https://github.com/swri-robotics/marti_common/issues/770>`_)
* Contributors: David Anthony

3.7.5 (2025-05-20)
------------------
* Rolling Updates (`#767 <https://github.com/swri-robotics/marti_common/issues/767>`_)

  * Updating with new header file names
  * Removing deprecated ament calls

  Co-authored-by: David V. Lu!! <davidvlu@gmail.com>
* [kilted] Update deprecated calls to ament_target_dependencies (`#763 <https://github.com/swri-robotics/marti_common/issues/763>`_)
* Update geometry_util.h (`#766 <https://github.com/swri-robotics/marti_common/issues/766>`_)
  Using new .hpp files.
* Update cubic_spline.h (`#765 <https://github.com/swri-robotics/marti_common/issues/765>`_)
  Using new .hpp files.
* Contributors: David Anthony, David V. Lu!!

3.7.4 (2025-04-14)
------------------

3.7.3 (2024-09-18)
------------------

3.7.2 (2024-09-16)
------------------

3.7.1 (2024-09-06)
------------------

3.7.0 (2024-09-06)
------------------
* Cleaning up package maintainer (`#721 <https://github.com/swri-robotics/marti_common/issues/721>`_)
* Contributors: David Anthony

3.6.1 (2023-09-11)
------------------
* Fixing Buildfarm Issues (`#716 <https://github.com/swri-robotics/marti_common/issues/716>`_)

  * Cleaning up code to fix build farm errors
* Contributors: David Anthony

3.6.0 (2023-08-22)
------------------

3.5.4 (2023-08-14)
------------------

3.5.3 (2023-06-07)
------------------

3.5.2 (2023-05-30)
------------------

3.5.1 (2022-11-29)
------------------
* Fixing how the GEOS library is found (`#697 <https://github.com/swri-robotics/marti_common/issues/697>`_)
* Contributors: David Anthony

3.5.0 (2022-10-11)
------------------

3.4.2 (2022-10-10)
------------------
* Switch to C API (`#689 <https://github.com/swri-robotics/marti_common/issues/689>`_)

  * Switch to GEOS C API from C++ API
* Contributors: David Anthony

3.3.2 (2020-11-24)
------------------

3.3.1 (2020-08-19)
------------------

3.3.0 (2020-07-15)
------------------
* Add GitHub Actions for CI (ROS2) (`#586 <https://github.com/swri-robotics/marti_common/issues/586>`_)
* Contributors: P. J. Reed

3.2.1 (2020-06-10)
------------------
* ROS Foxy support (`#582 <https://github.com/swri-robotics/marti_common/issues/582>`_)
* Contributors: P. J. Reed

3.2.0 (2020-05-13)
------------------
* Fix build with GEOS 3.8 (`#576 <https://github.com/swri-robotics/marti_common/issues/576>`_) (`#577 <https://github.com/swri-robotics/marti_common/issues/577>`_)
  Co-authored-by: Ben Wolsieffer <benwolsieffer@gmail.com>
* Contributors: P. J. Reed

3.1.0 (2020-03-30)
------------------

3.0.5 (2020-03-10)
------------------

3.0.4 (2020-03-05)
------------------

3.0.3 (2019-11-11)
------------------

3.0.2 (2019-11-11)
------------------

3.0.1 (2019-11-11)
------------------

3.0.0 (2019-11-08)
------------------
* ROS2 Dashing conversion (`#549 <https://github.com/swri-robotics/marti_common/issues/549>`_)
* Contributors: P. J. Reed

2.10.0 (2019-09-04)
-------------------

2.9.0 (2019-05-23)
------------------

2.8.0 (2019-02-06)
------------------

2.7.3 (2019-01-03)
------------------

2.7.2 (2018-12-20)
------------------

2.7.1 (2018-12-14)
------------------

2.7.0 (2018-12-04)
------------------

2.6.0 (2018-11-03)
------------------
* Check for valid polygons before calculating intersection area. (`#529 <https://github.com/swri-robotics/marti_common/issues/529>`_)
* Add polygon utility functions. (`#526 <https://github.com/swri-robotics/marti_common/issues/526>`_)
* Add function to test if two line segments intersect. (`#525 <https://github.com/swri-robotics/marti_common/issues/525>`_)
* Contributors: Marc Alban, P. J. Reed

2.5.0 (2018-10-12)
------------------

2.4.0 (2018-10-09)
------------------
* Add function for projecting a point onto a plane. (`#521 <https://github.com/swri-robotics/marti_common/issues/521>`_)
* Contributors: Marc Alban

2.3.0 (2018-05-25)
------------------

2.2.1 (2018-05-11)
------------------

2.2.0 (2018-02-12)
------------------

2.1.0 (2018-01-26)
------------------

2.0.0 (2017-12-18)
------------------

1.2.0 (2017-10-13)
------------------

1.1.0 (2017-08-31)
------------------
* Add function for closest point to lines in 3d. (`#478 <https://github.com/swri-robotics/marti_common/issues/478>`_)
* Add line intersection function. (`#473 <https://github.com/swri-robotics/marti_common/issues/473>`_)
* Contributors: Edward Venator, Marc Alban, P. J. Reed

1.0.0 (2017-08-02)
------------------

0.3.0 (2017-06-20)
------------------
* Merge together the indigo, jade, and kinetic branches (`#443 <https://github.com/swri-robotics/marti_common/issues/443>`_)
* Add OpenCV dependency
* Contributors: P. J. Reed

0.2.4 (2017-04-11)
------------------

0.2.3 (2016-12-09)
------------------
* Fix OpenCV dependencies for Kinetic build (`#400 <https://github.com/swri-robotics/marti_common/issues/400>`_)
* Contributors: P. J. Reed

0.2.2 (2016-12-07)
------------------

0.2.1 (2016-10-23)
------------------

0.2.0 (2016-06-21)
------------------
* Update FindGEOS to generate linker flags correctly in Ubuntu 16.04 (`#348 <https://github.com/swri-robotics/marti_common/issues/348>`_).
  The regexes to find the link directory and library name from the
  output of geos-config were too liberal, so the library name
  regex would match on the ``-linux`` portion of the link directory,
  resulting in broken linker flags. This tightens up those regexes
  a bit to yield the correct library directory and name.
* Fix a typedef conflict in Ubuntu 16.04 (`#347 <https://github.com/swri-robotics/marti_common/issues/347>`_)
  Wrapping geos includes in #define statements forces geos to typedef
  int64 to int64_t so that it matches opencv's typedef.
* Add cubic spline interface for tf::Vector3 type.
* Contributors: Ed Venator, Marc Alban

0.1.5 (2016-05-13)
------------------
* Add an explicit dependency on pkg-config
* Contributors: P. J. Reed

0.1.4 (2016-05-12)
------------------
* Fixing Jade compilation issues
* Fixed compile error when ros-indigo-opencv3 is installed (`#307 <https://github.com/swri-robotics/marti_common/issues/307>`_)
* Contributors: Kim Mathiassen

0.1.3 (2016-03-04)
------------------

0.1.2 (2016-01-06)
------------------

0.1.1 (2015-11-17)
------------------

0.1.0 (2015-09-29)
------------------
* Removes deprecated Eigen cmake module. (Issue `#245 <https://github.com/swri-robotics/marti_common/issues/245>`_)
* Contributors: Edward Venator

0.0.14 (2017-04-11)
-------------------

0.0.13 (2016-10-23)
-------------------

0.0.12 (2016-08-14)
-------------------
* Adds cubic spline interface for tf::Vector3 type.
* Contributors: Marc Alban

0.0.11 (2016-05-13)
-------------------
* Adds explicit dependency on pkg-config
* Contributors: P. J. Reed

0.0.10 (2016-05-12)
-------------------

0.0.9 (2016-03-04)
------------------

0.0.8 (2016-01-06)
------------------

0.0.7 (2015-11-18)
------------------

0.0.6 (2015-11-17)
------------------
* Contributors: Kim Mathiassen, P. J. Reed

0.0.5 (2015-09-27)
------------------

0.0.4 (2015-09-27)
------------------
* Adds missing tf dependency to swri_geometry_util.
* Contributors: Ed Venator

0.0.3 (2015-09-26)
------------------
* Format package files
* Clean up dependencies
  Remove unneeded ones, add required ones not specified
* Contributors: Jerry Towler

0.0.2 (2015-09-25)
------------------
* Renames geometry_util package to swri_geometry_util. Refs `#231 <https://github.com/swri-robotics/marti_common/issues/231>`_.
* Contributors: Edward Venator

0.0.1 (2015-09-25)
------------------
