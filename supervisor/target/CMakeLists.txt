# One program for each kind of supply: board 1 gets 5 V, board 2 and the small board hang on one lithium cell.
function(add_firmware name)
  add_executable(${name} main.c hardware.c startup.c)
  set_target_properties(${name} PROPERTIES SUFFIX .elf)
  target_link_libraries(${name} PRIVATE supervisor_logic glider_warnings)
  target_link_options(${name} PRIVATE -T${CMAKE_CURRENT_SOURCE_DIR}/stm32g0b1kb.ld -nostartfiles
    --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,--fatal-warnings)
  set_target_properties(${name} PROPERTIES LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/stm32g0b1kb.ld)
  add_custom_command(TARGET ${name} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}> ${CMAKE_BINARY_DIR}/${name}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${name}>)
endfunction()

add_firmware(supervisor)
add_firmware(supervisor_one_cell)
target_compile_definitions(supervisor_one_cell PRIVATE SUPERVISOR_ONE_CELL)
