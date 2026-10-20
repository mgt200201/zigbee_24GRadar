# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# ── 固件版本 (唯一真源 = main/product/product.h 的 PRODUCT_FW_VERSION_STRING) ──
# 升级时只改 product.h 里那 4 个宏; 此处自动解析并写入镜像 esp_app_desc。
# OTA 打包脚本 gen_zigbee_ota.py 也读取同一个宏, 无需 git tag。
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/main/product/product.h" FW_VERSION_LINE
     REGEX "#define[ \t]+PRODUCT_FW_VERSION_STRING[ \t]+\"[0-9]+\\.[0-9]+\\.[0-9]+\"")
if(FW_VERSION_LINE MATCHES "\"([0-9]+\\.[0-9]+\\.[0-9]+)\"")
    set(FW_VERSION "${CMAKE_MATCH_1}")
    set(PROJECT_VER "${FW_VERSION}")
else()
    message(FATAL_ERROR "product.h: PRODUCT_FW_VERSION_STRING must be \"X.Y.Z\"")
endif()

# 让 CMake 在 product.h 变化时重新 configure, 否则改版本后 PROJECT_VER(镜像内嵌版本)
# 不会更新, 造成 OTA 头版本与 app 自报版本不一致。
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             "${CMAKE_CURRENT_SOURCE_DIR}/main/product/product.h")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(radar_sensor)

# ── 修复 IDF 的坑: 应用镜像 radar_sensor.bin 未被 ninja 跟踪 ──────────────────
# IDF 的 elf2image 规则 OUTPUT 只有 build/.bin_timestamp, radar_sensor.bin 只是该命令
# 的副作用产物。只删 bin(保留时间戳)会让 ninja 跳过重新生成, 导致 IDF 自身的
# app_check_size 报 "can't open radar_sensor.bin"。
if(TARGET app AND DEFINED esptool_elf2image_args AND DEFINED ESPTOOLPY)
    add_custom_command(OUTPUT "${CMAKE_BINARY_DIR}/radar_sensor.bin"
        COMMAND ${ESPTOOLPY} elf2image ${esptool_elf2image_args}
                -o "${CMAKE_BINARY_DIR}/radar_sensor.bin"
                "$<TARGET_FILE:$<GENEX_EVAL:${elf}>>"
        DEPENDS "${CMAKE_BINARY_DIR}/.bin_timestamp"
        COMMENT "Regenerating app binary image (auto-repair: radar_sensor.bin was missing)"
        VERBATIM
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        )
    add_custom_target(zb_app_bin ALL DEPENDS "${CMAKE_BINARY_DIR}/radar_sensor.bin")
    if(TARGET app_check_size)
        add_dependencies(app_check_size zb_app_bin)
    endif()

    # ── 构建后自动打包 Zigbee OTA 镜像(文件名带版本号) ──────────────────────
    if(DEFINED python)
        add_custom_command(OUTPUT "${CMAKE_BINARY_DIR}/radar_sensor-${FW_VERSION}.zigbee"
            COMMAND ${python} "${CMAKE_SOURCE_DIR}/.trae/skills/zigbee-ota-deploy/scripts/gen_zigbee_ota.py"
            DEPENDS "${CMAKE_BINARY_DIR}/radar_sensor.bin"
            COMMENT "Packaging Zigbee OTA image -> build/radar_sensor-${FW_VERSION}.zigbee"
            VERBATIM
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            )
        add_custom_target(zb_ota_zigbee ALL DEPENDS "${CMAKE_BINARY_DIR}/radar_sensor-${FW_VERSION}.zigbee")
    else()
        message(STATUS "Zigbee OTA auto-packaging skipped (python var unavailable)")
    endif()
else()
    message(STATUS "radar_sensor.bin auto-repair disabled (esptool vars unavailable)")
endif()
