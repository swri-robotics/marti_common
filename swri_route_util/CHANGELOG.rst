^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package swri_route_util
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.0.0 (2026-12-27)
------------------
* Linting CHANGELOG (`#1017 <https://github.com/swri-robotics/marti_common/issues/1017>`_)
* Switch headers to .hpp (`#998 <https://github.com/swri-robotics/marti_common/issues/998>`_)
* Cleaning up copyrights, C++ target versions, and CMake target versions (`#997 <https://github.com/swri-robotics/marti_common/issues/997>`_)
* Fix loading Interpolation1D from parameters (`#982 <https://github.com/swri-robotics/marti_common/issues/982>`_)
* Handle failed interpolation when estimating curvature (`#951 <https://github.com/swri-robotics/marti_common/issues/951>`_)
* Clear old points from reused outputs (`#950 <https://github.com/swri-robotics/marti_common/issues/950>`_)
* Respect the window when choosing a segment in projectOntoRouteWindow (`#949 <https://github.com/swri-robotics/marti_common/issues/949>`_)
* Initialize RoutePoint and DistanceReport (`#948 <https://github.com/swri-robotics/marti_common/issues/948>`_)
* Fix the generateObstacleData declaration for obstacle arrays (`#946 <https://github.com/swri-robotics/marti_common/issues/946>`_)
* Keep the distance when projecting onto the last route segment (`#944 <https://github.com/swri-robotics/marti_common/issues/944>`_)
* Include obstacles with fewer than two polygon points (`#942 <https://github.com/swri-robotics/marti_common/issues/942>`_)
* Fix the types and defaults of the obstacle speed parameters (`#941 <https://github.com/swri-robotics/marti_common/issues/941>`_)
* Correcting vehicle dimensions for obstacle collision check (`#869 <https://github.com/swri-robotics/marti_common/issues/869>`_)
* Making the fillOrientation() call more efficient (`#867 <https://github.com/swri-robotics/marti_common/issues/867>`_)
* Fixing interpolation bug with last route position (`#857 <https://github.com/swri-robotics/marti_common/issues/857>`_)
* Fixing issues identified by Include What You Use (`#853 <https://github.com/swri-robotics/marti_common/issues/853>`_)
* Removing obsolete header (`#850 <https://github.com/swri-robotics/marti_common/issues/850>`_)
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
* Adding obstacle marker to marker array conversion node (`#809 <https://github.com/swri-robotics/marti_common/issues/809>`_)
* Contributors: David Anthony

3.10.0 (2026-09-11)
-------------------

3.9.1 (2026-08-19)
------------------
* Handling improper normalization in projectOntoRoute when a point is past the end of the route (`#794 <https://github.com/swri-robotics/marti_common/issues/794>`_)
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

3.8.3 (2025-06-03)
------------------

3.8.2 (2025-06-02)
------------------
* Dependency cleanup (`#774 <https://github.com/swri-robotics/marti_common/issues/774>`_)
* Contributors: DangitBen

3.8.1 (2025-05-29)
------------------
* Modernize cmake targets and exporting (`#772 <https://github.com/swri-robotics/marti_common/issues/772>`_)
* Contributors: David Anthony, Ben Andrew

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
* Rolling updates (`#715 <https://github.com/swri-robotics/marti_common/issues/715>`_)

  - Updating code for Rolling.
  - Removing conditional compilation code related to EOL distributions.
* Contributors: David Anthony

3.5.4 (2023-08-14)
------------------

3.5.3 (2023-06-07)
------------------

3.5.2 (2023-05-30)
------------------

3.5.1 (2022-11-29)
------------------

3.5.0 (2022-10-11)
------------------
* Fix ament exports (`#693 <https://github.com/swri-robotics/marti_common/issues/693>`_)

  * Fix ament exports
* Contributors: P. J. Reed

3.4.2 (2022-10-10)
------------------
* Add Humble Support (`#691 <https://github.com/swri-robotics/marti_common/issues/691>`_)

  * Adding Humble support based on @shrijitsingh99 PR in https://github.com/swri-robotics/marti_common/pull/685
* Contributors: David Anthony, Shrijit Singh

3.3.2 (2020-11-24)
------------------

3.3.1 (2020-08-19)
------------------

3.3.0 (2020-07-15)
------------------

3.2.1 (2020-06-10)
------------------
* ROS Foxy support (`#582 <https://github.com/swri-robotics/marti_common/issues/582>`_)
* Contributors: P. J. Reed

3.2.0 (2020-05-13)
------------------
* Add overload of generateObstacleData for tracked objects (Dashing) (`#579 <https://github.com/swri-robotics/marti_common/issues/579>`_)
* Contributors: Matthew Bries

3.1.0 (2020-03-30)
------------------

3.0.5 (2020-03-10)
------------------
* Fix linking bugs (`#569 <https://github.com/swri-robotics/marti_common/issues/569>`_)
* Contributors: P. J. Reed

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
* Remove incorrect translation of object geometry (`#527 <https://github.com/swri-robotics/marti_common/issues/527>`_)
* Contributors: agyoungs

2.5.0 (2018-10-12)
------------------

2.4.0 (2018-10-09)
------------------
* Update package maintainers (`#520 <https://github.com/swri-robotics/marti_common/issues/520>`_)
* Contributors: P. J. Reed

2.3.0 (2018-05-25)
------------------
* Fill in route id of route positions when possible. (`#517 <https://github.com/swri-robotics/marti_common/issues/517>`_)
* Contributors: Marc Alban

2.2.1 (2018-05-11)
------------------
* Catch and fix NaNs in the fillOrientations function (`#513 <https://github.com/swri-robotics/marti_common/issues/513>`_)
* Contributors: kriskozak

2.2.0 (2018-02-12)
------------------

2.1.0 (2018-01-26)
------------------

2.0.0 (2017-12-18)
------------------
* Accept '1' or 'true' for stop points. (`#489 <https://github.com/swri-robotics/marti_common/issues/489>`_)
* Contributors: Marc Alban

1.2.0 (2017-10-13)
------------------
* Add support for vehicle_width_override property on route (`#485 <https://github.com/swri-robotics/marti_common/issues/485>`_)
* Add bounds checking to extractSubroute. (`#486 <https://github.com/swri-robotics/marti_common/issues/486>`_)
* Contributors: Marc Alban, Matthew Bries

1.1.0 (2017-08-31)
------------------

1.0.0 (2017-08-02)
------------------
* Add route speed functions (`#466 <https://github.com/swri-robotics/marti_common/issues/466>`_)

  * Add visualization function for swri_route_util.
  * Add code to calculate max speeds based on curvature to swri_route_util.
  * Add speed/obstacle functionality to swri_route_util.
* Add extractSubroute function.
* Contributors: Elliot Johnson, elliotjo

0.3.0 (2017-06-20)
------------------
* Merge together the indigo, jade, and kinetic branches (`#443 <https://github.com/swri-robotics/marti_common/issues/443>`_)
* Contributors: P. J. Reed

0.2.4 (2017-04-11)
------------------

0.2.3 (2016-12-09)
------------------

0.2.2 (2016-12-07)
------------------
* Add support for stop point metadata.
* Add helper method to find files within a directory and subdirectories based on regular expression matching for the filename.
* Add sru::projectOntoRouteWindow (`#393 <https://github.com/swri-robotics/marti_common/issues/393>`_)
  This is a utility function to project a point onto a window of the
  route.
* Contributors: P. J. Reed

0.2.1 (2016-10-23)
------------------
* Changing the order of include dirs
  "${catkin_INCLUDE_DIRS}" needs to be listed after "include", otherwise gcc may
  try to compile this component's cpp files using headers from a system-installed
  version of swri_route_util.
* Contributors: P. J. Reed

0.2.0 (2016-06-21)
------------------
* Add error message for non-unique route point IDs.
* Contributors: Elliot Johnson, P. J. Reed

0.1.5 (2016-05-13)
------------------

0.1.4 (2016-05-12)
------------------
* Fix distances in routeDistances for points before start point.
  There were two bugs in routeDistances that were causing the incorrect
  distance to be calculated for points before the start point.  An error
  in the iteration bounds was causing the distance of the first point to
  be 0.0.  Secondly, the arc length for the other points was just the
  relative distance between two points instead of the cummulative
  distance.
* Merge pull request `#331 <https://github.com/swri-robotics/marti_common/issues/331>`_ from elliotjo/sru-add-distance-functions-jade
  Add util functions to calculate distances between route points. (jade)
* Remove commented out code in swri_route_util.
* Add util functions to calculate distances between route points.
  This commit adds two utility functions to calculate the distances (in
  terms of arc length) between route points.  One function calculates
  the distance between two points, the other calculates the distance
  between one point and many other points and should provide much better
  performance for that common need.
* Add native-ish ROS serialization support to sru::Route.
  This commit adds native(-ish) ROS serialization support so that
  swri_route_util::Route can be used directly with publishers and
  subscribers. This is purely for convenience rather than performance
  (although you will get improved performance in nodelets that
  publish/subscribe by avoiding serialization).  Under the hood, the
  implementation does serialization with the native type and then
  converts it to/from the swri_route_util::Route type.
  This commit also fixes a missing special case in
  interpolateRouteSegment (0 < distance < 1) and reorganized the if/else
  blocks to be clearer.
* Add swri_route_util package.
  This commit adds a new package called swri_route_util that provides a
  more user-friendly interface to the marti_nav_msgs Route and RoutPoint
  classes, and a set of useful utilities.  At this point, most of the
  code (except the properties) has been well tested on bag files.
* Fix distances in routeDistances for points before start point.
  There were two bugs in routeDistances that were causing the incorrect
  distance to be calculated for points before the start point.  An error
  in the iteration bounds was causing the distance of the first point to
  be 0.0.  Secondly, the arc length for the other points was just the
  relative distance between two points instead of the cummulative
  distance.
* Merge pull request `#330 <https://github.com/swri-robotics/marti_common/issues/330>`_ from elliotjo/sru-add-distance-functions-indigo
  Add util functions to calculate distances between route points. (indigo)
* Remove commented out code in swri_route_util.
* Add util functions to calculate distances between route points.
  This commit adds two utility functions to calculate the distances (in
  terms of arc length) between route points.  One function calculates
  the distance between two points, the other calculates the distance
  between one point and many other points and should provide much better
  performance for that common need.
* Add native-ish ROS serialization support to sru::Route.
  This commit adds native(-ish) ROS serialization support so that
  swri_route_util::Route can be used directly with publishers and
  subscribers. This is purely for convenience rather than performance
  (although you will get improved performance in nodelets that
  publish/subscribe by avoiding serialization).  Under the hood, the
  implementation does serialization with the native type and then
  converts it to/from the swri_route_util::Route type.
  This commit also fixes a missing special case in
  interpolateRouteSegment (0 < distance < 1) and reorganized the if/else
  blocks to be clearer.
* Add swri_route_util package.
  Adds a new package called swri_route_util that provides a
  more user-friendly interface to the marti_nav_msgs Route and RoutPoint
  classes, and a set of useful utilities.  At this point, most of the
  code (except the properties) has been well tested on bag files.
* Contributors: Elliot Johnson, Marc Alban

0.1.3 (2016-03-04)
------------------

0.1.2 (2016-01-06)
------------------

0.1.1 (2015-11-17)
------------------

0.1.0 (2015-09-29)
------------------

0.0.14 (2017-04-11)
-------------------

0.0.13 (2016-10-23)
-------------------

0.0.12 (2016-08-14)
-------------------
* Changes the order of include dirs
  "${catkin_INCLUDE_DIRS}" needs to be listed after "include", otherwise gcc may
  try to compile this component's cpp files using headers from a system-installed
  version of swri_route_util.
* Adds support for stop point metadata.
* Adds sru::projectOntoRouteWindow, a utility function to project a point onto a
  window of the route.
* Fixes projectOntoRoute to return a normalized route coordinate
  when the point is past the end of the route.
* Fixes a major bug in nearestDistanceToLineSegment that was
  affecting projectOntoRoute.  A misnamed variable v_len was actually
  the square of v_len and caused the reported distance along the route
  segment to be the square of the desired answer.  Chanes the code to take the
  appropriate square root and changes the variable name to avoid
  confusion in the future.
* Adds an error check when a sru::Route rebuilds its point

0.0.11 (2016-05-13)
-------------------

0.0.10 (2016-05-12)
-------------------
* Contributors: Elliot Johnson

0.0.9 (2016-03-04)
------------------

0.0.8 (2016-01-06)
------------------

0.0.7 (2015-11-18)
------------------

0.0.6 (2015-11-17)
------------------

0.0.5 (2015-09-27 15:27)
------------------------

0.0.4 (2015-09-27 11:35)
------------------------

0.0.3 (2015-09-26)
------------------

0.0.2 (2015-09-25 15:00)
------------------------

0.0.1 (2015-09-25 09:06)
------------------------
