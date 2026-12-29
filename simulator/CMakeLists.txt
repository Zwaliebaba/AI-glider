add_library(glider_flight STATIC src/camera.cpp src/flight.cpp src/obstacle.cpp src/pilot_screen.cpp src/recorder.cpp src/sensors.cpp)
target_include_directories(glider_flight PUBLIC src)
if(MSVC)
  # Its replacements for functions such as localtime do not exist elsewhere.
  target_compile_definitions(glider_flight PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()
target_link_libraries(glider_flight PUBLIC glider_sim supervisor_logic flight_software vision_software PRIVATE glider_warnings)

add_executable(flight_test tests/flight_test.cpp)
target_link_libraries(flight_test PRIVATE glider_flight glider_warnings)
add_test(NAME flight_test COMMAND flight_test)

add_executable(autopilot_test tests/autopilot_test.cpp)
target_link_libraries(autopilot_test PRIVATE glider_flight glider_warnings)
add_test(NAME autopilot_test COMMAND autopilot_test)

add_executable(battery_test tests/battery_test.cpp)
target_link_libraries(battery_test PRIVATE glider_flight glider_warnings)
add_test(NAME battery_test COMMAND battery_test)

add_executable(recorder_test tests/recorder_test.cpp)
target_link_libraries(recorder_test PRIVATE glider_flight glider_warnings)
add_test(NAME recorder_test COMMAND recorder_test)

add_executable(screen_test tests/screen_test.cpp)
target_link_libraries(screen_test PRIVATE glider_flight glider_warnings)
add_test(NAME screen_test COMMAND screen_test)

add_executable(mission_test tests/mission_test.cpp)
target_link_libraries(mission_test PRIVATE glider_flight glider_warnings)
add_test(NAME mission_test COMMAND mission_test)

add_executable(obstacle_test tests/obstacle_test.cpp)
target_link_libraries(obstacle_test PRIVATE glider_flight glider_warnings)
add_test(NAME obstacle_test COMMAND obstacle_test)

# Takes minutes, so it is no test.
find_package(Threads REQUIRED)
add_executable(obstacle_study tests/obstacle_study.cpp)
target_link_libraries(obstacle_study PRIVATE glider_flight glider_warnings Threads::Threads)

if(WIN32)
  add_executable(simulator WIN32 src/main.cpp src/ranger.cpp src/renderer.cpp src/scene.cpp src/transmitter.cpp)
  target_compile_definitions(simulator PRIVATE UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN
    _WIN32_WINNT=0x0A00 WINVER=0x0A00)
  target_link_libraries(simulator PRIVATE glider_flight glider_warnings
    d3d12 dxgi d3dcompiler dinput8 dxguid user32 gdi32 shell32 ole32)
  if(MINGW)
    target_link_options(simulator PRIVATE -municode -static)
  endif()
endif()
