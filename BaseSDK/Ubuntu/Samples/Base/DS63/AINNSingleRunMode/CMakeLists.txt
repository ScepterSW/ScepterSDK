project(AINNSingleRunMode)
add_executable( ${PROJECT_NAME} AINNSingleRunMode.cpp)
target_link_libraries(${PROJECT_NAME} Scepter_api Scepter_ai_api)