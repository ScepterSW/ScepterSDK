project(AINNSingleReportMode)
add_executable( ${PROJECT_NAME} AINNSingleReportMode.cpp)
target_link_libraries(${PROJECT_NAME} Scepter_api Scepter_ai_api)