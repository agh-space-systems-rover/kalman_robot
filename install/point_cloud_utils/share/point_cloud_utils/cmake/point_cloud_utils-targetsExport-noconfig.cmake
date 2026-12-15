#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "point_cloud_utils::cloud_sync_node" for configuration ""
set_property(TARGET point_cloud_utils::cloud_sync_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(point_cloud_utils::cloud_sync_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libcloud_sync_node.so"
  IMPORTED_SONAME_NOCONFIG "libcloud_sync_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS point_cloud_utils::cloud_sync_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_point_cloud_utils::cloud_sync_node "${_IMPORT_PREFIX}/lib/libcloud_sync_node.so" )

# Import target "point_cloud_utils::obstacle_detection_node" for configuration ""
set_property(TARGET point_cloud_utils::obstacle_detection_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(point_cloud_utils::obstacle_detection_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libobstacle_detection_node.so"
  IMPORTED_SONAME_NOCONFIG "libobstacle_detection_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS point_cloud_utils::obstacle_detection_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_point_cloud_utils::obstacle_detection_node "${_IMPORT_PREFIX}/lib/libobstacle_detection_node.so" )

# Import target "point_cloud_utils::radius_outlier_removal_node" for configuration ""
set_property(TARGET point_cloud_utils::radius_outlier_removal_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(point_cloud_utils::radius_outlier_removal_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libradius_outlier_removal_node.so"
  IMPORTED_SONAME_NOCONFIG "libradius_outlier_removal_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS point_cloud_utils::radius_outlier_removal_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_point_cloud_utils::radius_outlier_removal_node "${_IMPORT_PREFIX}/lib/libradius_outlier_removal_node.so" )

# Import target "point_cloud_utils::rgbd_cloud_node" for configuration ""
set_property(TARGET point_cloud_utils::rgbd_cloud_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(point_cloud_utils::rgbd_cloud_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/librgbd_cloud_node.so"
  IMPORTED_SONAME_NOCONFIG "librgbd_cloud_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS point_cloud_utils::rgbd_cloud_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_point_cloud_utils::rgbd_cloud_node "${_IMPORT_PREFIX}/lib/librgbd_cloud_node.so" )

# Import target "point_cloud_utils::statistical_outlier_removal_node" for configuration ""
set_property(TARGET point_cloud_utils::statistical_outlier_removal_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(point_cloud_utils::statistical_outlier_removal_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libstatistical_outlier_removal_node.so"
  IMPORTED_SONAME_NOCONFIG "libstatistical_outlier_removal_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS point_cloud_utils::statistical_outlier_removal_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_point_cloud_utils::statistical_outlier_removal_node "${_IMPORT_PREFIX}/lib/libstatistical_outlier_removal_node.so" )

# Import target "point_cloud_utils::voxel_grid_node" for configuration ""
set_property(TARGET point_cloud_utils::voxel_grid_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(point_cloud_utils::voxel_grid_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libvoxel_grid_node.so"
  IMPORTED_SONAME_NOCONFIG "libvoxel_grid_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS point_cloud_utils::voxel_grid_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_point_cloud_utils::voxel_grid_node "${_IMPORT_PREFIX}/lib/libvoxel_grid_node.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
