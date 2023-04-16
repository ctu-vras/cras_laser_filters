cmake_minimum_required(VERSION 3.10.2)
project(cras_laser_filters)

set(THIS_PACKAGE_DEPS
    cras_cpp_common
    filters
    nodelet
    roscpp
    sensor_msgs
)

find_package(catkin REQUIRED COMPONENTS ${THIS_PACKAGE_DEPS} pluginlib)

find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES cras_laser_filters
  CATKIN_DEPENDS ${THIS_PACKAGE_DEPS}
)

###########
## Build ##
###########

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

add_library(cras_laser_filters
    src/LostRaysFilter.cpp src/LostRaysCloudFilter.cpp)
target_link_libraries(cras_laser_filters ${catkin_LIBRARIES})

add_library(scan_to_scan_filter_chain_cras
  src/nodelets/scan_to_scan_filter_chain.cpp)
add_dependencies(scan_to_scan_filter_chain_cras ${catkin_EXPORTED_TARGETS})
target_link_libraries(scan_to_scan_filter_chain_cras ${catkin_LIBRARIES})

add_library(cloud_to_cloud_filter_chain_cras
  src/nodelets/cloud_to_cloud_filter_chain.cpp)
add_dependencies(cloud_to_cloud_filter_chain_cras ${catkin_EXPORTED_TARGETS})
target_link_libraries(cloud_to_cloud_filter_chain_cras ${catkin_LIBRARIES})

#############
## Install ##
#############

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING REGEX ".*\\.hp?p?$"
)

install(TARGETS cras_laser_filters scan_to_scan_filter_chain_cras cloud_to_cloud_filter_chain_cras
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES
  nodelets.xml
  cras_laser_filters.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
