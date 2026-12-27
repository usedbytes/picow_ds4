set(CONTROL_SOURCE "DS4" CACHE STRING
	"What drives the outputs: DS4 (Bluetooth controller) or SBUS (FrSky XM+ receiver)")
set_property(CACHE CONTROL_SOURCE PROPERTY STRINGS DS4 SBUS)
message(STATUS "Control source (CONTROL_SOURCE): ${CONTROL_SOURCE}")

if (CONTROL_SOURCE STREQUAL "DS4")
	set(PICOW_DS4_SOURCES main.c control_ds4.c bt_hid.c)
elseif (CONTROL_SOURCE STREQUAL "SBUS")
	set(PICOW_DS4_SOURCES main.c control_sbus.c sbus_frame.c sbus_link.c)
else()
	message(FATAL_ERROR "CONTROL_SOURCE='${CONTROL_SOURCE}' is not DS4 or SBUS")
endif()

add_executable(picow_ds4 ${PICOW_DS4_SOURCES})

if (CONTROL_SOURCE STREQUAL "DS4")
	set(DS4_MAC "A4:AE:11:8C:7B:9C" CACHE STRING
		"Bluetooth address of the controller to connect to (XX:XX:XX:XX:XX:XX)")
	if (NOT DS4_MAC MATCHES "^([0-9A-Fa-f][0-9A-Fa-f]:)*[0-9A-Fa-f][0-9A-Fa-f]$"
	    OR NOT DS4_MAC MATCHES "^.................$")
		message(FATAL_ERROR "DS4_MAC='${DS4_MAC}' is not a XX:XX:XX:XX:XX:XX address")
	endif()
	set_source_files_properties(bt_hid.c PROPERTIES
		COMPILE_DEFINITIONS "DS4_MAC=\"${DS4_MAC}\""
	)
	message(STATUS "Controller address (DS4_MAC): ${DS4_MAC}")
endif()

# Extra warnings for this project's own sources only (the SDK and btstack
# sources are compiled into this target too, so don't use target options).
option(PICOW_DS4_WERROR "Treat warnings in picow_ds4 sources as errors" OFF)
set(PICOW_DS4_WARNINGS -Wall -Wextra)
if (PICOW_DS4_WERROR)
	list(APPEND PICOW_DS4_WARNINGS -Werror)
endif()
set_source_files_properties(${PICOW_DS4_SOURCES} PROPERTIES
	COMPILE_OPTIONS "${PICOW_DS4_WARNINGS}"
)

pico_enable_stdio_uart(picow_ds4 1)
pico_enable_stdio_semihosting(picow_ds4 0)

target_include_directories(picow_ds4 PRIVATE
	${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(picow_ds4
	hardware_pwm
	hardware_watchdog
	hardware_gpio
	pico_stdlib
)

if (CONTROL_SOURCE STREQUAL "DS4")
	target_link_libraries(picow_ds4
		pico_cyw43_arch_none
		pico_btstack_classic
		pico_btstack_cyw43
		pico_flash
		pico_multicore
	)
else()
	target_link_libraries(picow_ds4
		hardware_irq
		hardware_sync
		hardware_uart
	)
endif()

option(PICOW_DS4_BT_LOG "Dump HCI traffic and btstack info logs to stdio" OFF)
if (PICOW_DS4_BT_LOG)
	target_compile_definitions(picow_ds4 PRIVATE WANT_HCI_DUMP=1 ENABLE_LOG_INFO=1)
endif()

pico_add_extra_outputs(picow_ds4)
