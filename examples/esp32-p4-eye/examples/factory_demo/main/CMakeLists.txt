set(APP_DIR app)

# Collect app core source files
file(GLOB APP_CORE_C_SOURCES ${APP_DIR}/*.c)

# Collect Video module source files  
file(GLOB APP_VIDEO_C_SOURCES ${APP_DIR}/Video/*.c)

# Combine all app source files
set(APP_ALL_SOURCES 
    ${APP_CORE_C_SOURCES}
    ${APP_VIDEO_C_SOURCES}
)

set(LV_UI_DIR ui)
file(GLOB_RECURSE LV_UI_SOURCES ${LV_UI_DIR}/*.c)

idf_component_register(SRCS "main.c" ${LV_UI_SOURCES} ${APP_ALL_SOURCES}
                    INCLUDE_DIRS "." ${LV_UI_DIR} ${APP_DIR} ${APP_DIR}/Video
                    REQUIRES esp_driver_ppa esp_driver_spi esp_adc nvs_flash esp_app_format console bt esp_http_server)