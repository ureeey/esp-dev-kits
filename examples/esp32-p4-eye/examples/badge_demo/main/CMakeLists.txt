set(APP_DIR app)
set(IMAGE_DIR images)
set(FONT_DIR fonts)

file(GLOB APP_C_SOURCES ${APP_DIR}/*.c)
file(GLOB IMAGE_C_SOURCES ${IMAGE_DIR}/*.c)
file(GLOB FONT_C_SOURCES ${FONT_DIR}/*.c)

idf_component_register(
    SRCS "main.c" ${APP_C_SOURCES} ${IMAGE_C_SOURCES} ${FONT_C_SOURCES}
    INCLUDE_DIRS "." ${APP_DIR} ${IMAGE_DIR} ${FONT_DIR}
    REQUIRES esp_driver_spi esp_driver_usb_serial_jtag esp_adc nvs_flash esp_app_format console bt
)
