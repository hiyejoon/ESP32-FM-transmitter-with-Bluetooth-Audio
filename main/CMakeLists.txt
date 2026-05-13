## This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

idf_component_register(SRCS main.c fm_tx.c bt_app_core.c bt_app_av.c
                       INCLUDE_DIRS .
                       REQUIRES bt driver esp_timer nvs_flash)
