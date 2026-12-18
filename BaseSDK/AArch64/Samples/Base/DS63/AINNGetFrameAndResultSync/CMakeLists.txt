project(AINNGetFrameAndResultSync)
add_executable( ${PROJECT_NAME} AINNGetFrameAndResultSync.cpp)
target_link_libraries(${PROJECT_NAME} Scepter_api Scepter_ai_api pthread)