# No mbedtls: the image's SHA-256 is computed in TR_Sha256.cpp, not on the
# chip's hasher (the header says why).
idf_component_register(
    SRCS "TR_OTA_Receiver.cpp" "TR_OTA_Backend_esp.cpp" "TR_Sha256.cpp"
    INCLUDE_DIRS "include"
    REQUIRES app_update esp_partition
)
