add_library(glider_sim src/aircraft.cpp)
target_include_directories(glider_sim PUBLIC include)
target_link_libraries(glider_sim PRIVATE glider_warnings)

add_executable(glide src/glide.cpp)
target_link_libraries(glide PRIVATE glider_sim glider_warnings)

add_executable(aircraft_test tests/aircraft_test.cpp)
target_link_libraries(aircraft_test PRIVATE glider_sim glider_warnings)
add_test(NAME aircraft_test COMMAND aircraft_test)
