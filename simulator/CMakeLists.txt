add_library(glider_flight STATIC src/flight.cpp src/sensors.cpp)
target_include_directories(glider_flight PUBLIC src)
target_link_libraries(glider_flight PUBLIC glider_sim supervisor_logic flight_software PRIVATE glider_warnings)

add_executable(flight_test tests/flight_test.cpp)
target_link_libraries(flight_test PRIVATE glider_flight glider_warnings)
add_test(NAME flight_test COMMAND flight_test)

add_executable(autopilot_test tests/autopilot_test.cpp)
target_link_libraries(autopilot_test PRIVATE glider_flight glider_warnings)
add_test(NAME autopilot_test COMMAND autopilot_test)

if(WIN32)
  add_executable(simulator WIN32 src/main.cpp src/renderer.cpp src/scene.cpp src/transmitter.cpp)
  target_compile_definitions(simulator PRIVATE UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN
    _WIN32_WINNT=0x0A00 WINVER=0x0A00)
  target_link_libraries(simulator PRIVATE glider_flight glider_warnings
    d3d12 dxgi d3dcompiler dinput8 dxguid user32 gdi32 shell32)
  if(MINGW)
    target_link_options(simulator PRIVATE -municode -static)
  endif()
endif()
