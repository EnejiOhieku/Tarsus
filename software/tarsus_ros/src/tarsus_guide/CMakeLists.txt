cmake_minimum_required(VERSION 3.10)
project(tarsus_guide)

find_package(ament_cmake REQUIRED)

# the node loads these from beside itself. They belong to the app, which runs the same files
get_filename_component(HERE ${CMAKE_CURRENT_SOURCE_DIR} REALPATH)            # also when this package is linked into a workspace
set(LAIR ${HERE}/../../../tarsus_lair)
install(PROGRAMS scripts/guide DESTINATION lib/${PROJECT_NAME})
install(FILES ${LAIR}/guide.py ${LAIR}/free.py ${LAIR}/places.py ${LAIR}/sight.py ${LAIR}/agent.py ${LAIR}/tools.py ${LAIR}/script.py ${LAIR}/shapes.py ${LAIR}/nose.py ${LAIR}/report.py ${LAIR}/sight.onnx DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ${LAIR}/fonts DESTINATION lib/${PROJECT_NAME} FILES_MATCHING PATTERN "*.ttf")          # for the report

ament_package()
