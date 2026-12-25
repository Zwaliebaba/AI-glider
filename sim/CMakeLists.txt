add_library(glider_sim src/aircraft.c)
target_include_directories(glider_sim PUBLIC include)
target_link_libraries(glider_sim PRIVATE glider_warnings)
if(NOT MSVC)
  target_link_libraries(glider_sim PUBLIC m)
endif()

add_executable(glide src/glide.c)
target_link_libraries(glide PRIVATE glider_sim glider_warnings)

add_executable(aircraft_test tests/aircraft_test.c)
target_link_libraries(aircraft_test PRIVATE glider_sim glider_warnings)
add_test(NAME aircraft_test COMMAND aircraft_test)
