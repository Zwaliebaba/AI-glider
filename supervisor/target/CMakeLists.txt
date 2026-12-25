add_executable(supervisor main.c hardware.c startup.c)
set_target_properties(supervisor PROPERTIES SUFFIX .elf)
target_link_libraries(supervisor PRIVATE supervisor_logic glider_warnings)
target_link_options(supervisor PRIVATE -T${CMAKE_CURRENT_SOURCE_DIR}/stm32g0b1kb.ld -nostartfiles
  --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,--fatal-warnings)
set_target_properties(supervisor PROPERTIES LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/stm32g0b1kb.ld)
add_custom_command(TARGET supervisor POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:supervisor> ${CMAKE_BINARY_DIR}/supervisor.bin
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:supervisor>)
