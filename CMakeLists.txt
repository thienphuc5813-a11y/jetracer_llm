cmake_minimum_required(VERSION 2.8.3)
project(jetracer_llm)
find_package(catkin REQUIRED COMPONENTS rospy sensor_msgs geometry_msgs std_msgs)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS
  scripts/verifier_node.py
  scripts/sim_world_node.py
  scripts/scan_bridge_node.py
  tools/calib_fisheye.py
  tools/measure_braking.py
  tools/sim_scenarios.py
  tools/make_sim_images.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
